#!/usr/bin/env python3
"""Display Dracomancer sticks and calibrate one live stick at a time."""
import argparse
from bisect import bisect_right
import math
from pathlib import Path
import sys
from threading import Thread
import time

import rosbag
import rospy
from python_qt_binding.QtCore import QPointF, QRectF, Qt, QTimer, Signal
from python_qt_binding.QtGui import QColor, QPainter, QPen
from python_qt_binding.QtWidgets import (QApplication, QComboBox, QHBoxLayout, QLabel,
                                         QMessageBox, QPushButton, QSlider, QVBoxLayout, QWidget)
from sensor_msgs.msg import Joy
from std_msgs.msg import Int16MultiArray


SIDES = ('left', 'right')
TIMEOUT = 0.5
MIN_TRAVEL = 16000  # Require roughly half of the Joystick2's signed range in each direction.


def decode(message):
    if len(message.axes) < 2 or not all(math.isfinite(v) for v in message.axes[:2]):
        return None
    # Both grippers report positive left and forward. Keep the axes independent
    # so diagonal deflections beyond the unit circle retain their full range.
    left, forward = (max(-1., min(1., v)) for v in message.axes[:2])
    pressed = bool(message.buttons[0]) if message.buttons else None
    return -left or 0., forward or 0., pressed


class Calibration:
    """Collect raw samples; never derive endpoints from clipped Joy axes."""

    def __init__(self, deadzone):
        self.deadzone = deadzone
        self.phase = 'center'
        self.samples = []
        self.last = None
        self.center = None

    def feed(self, stamp, raw):
        if self.last is not None and stamp - self.last > TIMEOUT:
            raise ValueError('Signal interrupted. Start again.')
        self.last = stamp
        self.xy = raw[:2]
        self.pressed = raw[2] == 0
        if self.phase == 'center':
            self.samples.append((stamp, self.xy))
            self.elapsed = stamp - self.samples[0][0]
            if self.pressed:
                raise ValueError('Button pressed. Release the stick and start again.')
            if self.elapsed >= 2.:
                axes = list(zip(*(xy for _, xy in self.samples)))
                if len(self.samples) < 40 or any(max(a) - min(a) > 1000 for a in axes):
                    raise ValueError('Unstable center. Release the stick and start again.')
                self.center = [sum(a) / len(a) for a in axes]
                self.low = list(self.xy)
                self.high = list(self.xy)
                self.phase = 'range'
        elif self.phase == 'range':
            self.low = list(map(min, self.low, self.xy))
            self.high = list(map(max, self.high, self.xy))

    def coverage(self):
        x, y = self.center
        return [x - self.low[0], self.high[0] - x, self.high[1] - y, y - self.low[1]]

    def preview(self):
        # Same asymmetric scaling as the ROS decoder, then the viewer's X convention.
        axes = []
        for v, c, lo, hi in zip(self.xy, self.center, self.low, self.high):
            value = (v - c) / (hi - c if v >= c else c - lo)
            axes.append(0. if abs(value) < self.deadzone else max(-1., min(1., value)))
        return -axes[0], axes[1], self.pressed


class Stick(QWidget):
    def __init__(self, side):
        super().__init__()
        self.side = side
        self.setMinimumSize(230, 320)
        self.state = None
        self.status = 'WAITING'

    def show_sample(self, sample, now):
        state, status = None, 'WAITING'
        if sample is not None:
            stamp, value = sample
            if now - stamp > TIMEOUT:
                status = 'NO SIGNAL'
            elif value is None:
                status = 'INVALID'
            else:
                state = value
                status = {None: 'NO BUTTON', False: 'RELEASED', True: 'PRESSED'}[value[2]]
        if (state, status) != (self.state, self.status):
            self.state, self.status = state, status
            self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#152233'))
        # Isotropic coordinates even when the window is resized.
        p.translate(self.width() / 2, self.height() / 2)
        scale = min(self.width() / 280, self.height() / 380)
        p.scale(scale, scale)

        def label(y, text, color, size):
            font = p.font()
            font.setPixelSize(size)
            font.setBold(True)
            p.setFont(font)
            p.setPen(QColor(color))
            p.drawText(QRectF(-140, y - 14, 280, 28), Qt.AlignCenter, text)

        label(-162, self.side.upper(), '#f1f5f9', 20)
        label(-130, '↑  FWD', '#a3b8cf', 13)
        p.setPen(QPen(QColor('#344b63'), 1))
        p.drawRoundedRect(QRectF(-100, -100, 200, 200), 3, 3)
        for radius in (50, 100):
            p.drawEllipse(QPointF(), radius, radius)
        for y in (-100, 0, 100):
            p.drawLine(-100, -y, 100, y)
        p.drawLine(0, -100, 0, 100)

        color = QColor('#a3b8cf')
        if self.state is not None:
            x, y, pressed = self.state
            color = QColor('#ffbf47' if pressed else '#51d6cf')
            point = QPointF(100 * x, -100 * y)
            p.setPen(QPen(color, 4))
            p.drawLine(QPointF(), point)
            if pressed:
                p.drawEllipse(point, 15, 15)
            p.setBrush(color)
            p.drawEllipse(point, 7, 7)
            label(132, f'X {x:+.3f}     Y {y:+.3f}', '#e2eaf4', 16)
        label(163, self.status, color, 17)


class Viewer(QWidget):
    def __init__(self, title):
        super().__init__()
        self.setWindowTitle('Dracomancer — ' + title)
        self.resize(620, 450)
        layout = QVBoxLayout(self)
        row = QHBoxLayout()
        layout.addLayout(row)
        self.sticks = [Stick(side) for side in SIDES]
        for stick in self.sticks:
            row.addWidget(stick)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.setInterval(16)


class LiveView(Viewer):
    raw_received = Signal(int, float, object)
    response = Signal(int, bool, object, str)

    def __init__(self, topics, raw_topics):
        super().__init__('Live')
        self.resize(680, 545)
        self.latest = [None, None]
        self.raw = [None, None]
        self.raw_topics = raw_topics
        self.selected = None
        self.pending = False
        self.raw_received.connect(self.receive_raw)
        self.response.connect(self.handle_response)
        self.subscribers = []
        self.buttons = []
        self.setStyleSheet("""
            QWidget { background: #152233; color: #e2eaf4; }
            QLabel { background: #20344a; border-radius: 6px; padding: 8px 12px; }
            QPushButton { background: #29435e; border-radius: 5px; padding: 9px; font-weight: bold; }
            QPushButton:hover { background: #386185; }
            QPushButton#apply { background: #51d6cf; color: #102334; }
            QPushButton:disabled, QPushButton#apply:disabled { background: #223448; color: #8da5bd; }
        """)
        self.layout().setStretch(0, 1)
        self.status = QLabel('Stop teleoperation, release the stick, then select a side to calibrate.')
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(42)
        self.layout().addWidget(self.status)
        controls = QHBoxLayout()
        self.layout().addLayout(controls)
        for i, topic in enumerate(topics):
            self.subscribers.append(rospy.Subscriber(topic, Joy, self.receive, callback_args=i, queue_size=1))
            self.subscribers.append(rospy.Subscriber(raw_topics[i], Int16MultiArray, self.queue_raw,
                                                     callback_args=i, queue_size=50))
            button = QPushButton('Calibrate ' + SIDES[i])
            button.clicked.connect(lambda checked, index=i: self.request(index))
            button.setEnabled(False)
            button.setToolTip('Waiting for ' + raw_topics[i])
            controls.addWidget(button)
            self.buttons.append(button)
        self.cancel = QPushButton('Cancel')
        self.cancel.clicked.connect(lambda: self.finish('Canceled. Calibration unchanged.'))
        self.action = QPushButton('Review')
        self.action.setObjectName('apply')
        self.action.clicked.connect(self.advance)
        for button in (self.cancel, self.action):
            controls.addWidget(button)
            button.hide()
        self.timer.start()

    def queue_raw(self, message, index):
        raw = tuple(message.data)
        valid = len(raw) == 3 and raw[2] in (0, 1)
        self.raw_received.emit(index, time.monotonic(), raw if valid else None)

    def receive_raw(self, index, stamp, raw):
        self.raw[index] = (stamp, raw) if raw else None
        if index != self.selected or self.pending:
            return
        if raw is None:
            self.finish('Invalid raw input. Start again.')
            return
        try:
            self.cal.feed(stamp, raw)
        except ValueError as error:
            self.finish(str(error))

    def request(self, index, cal=None):
        # Network calls must not block painting or raw-signal timeout detection.
        self.pending = True
        self.status.setText('Saving on decoder…' if cal else 'Connecting to decoder…')
        self.cancel.setEnabled(False)
        self.action.setEnabled(False)
        for button in self.buttons:
            button.setEnabled(False)
        service = self.raw_topics[index] + '/calibrate'

        def call():
            try:
                from dracomancer.srv import CalibrateStick, CalibrateStickRequest
                rospy.wait_for_service(service, timeout=2.)
                req = CalibrateStickRequest()
                if cal:
                    req.apply, req.center, req.low, req.high = True, cal.center, cal.low, cal.high
                reply = rospy.ServiceProxy(service, CalibrateStick)(req)
                self.response.emit(index, bool(cal), reply, '' if reply.success else reply.message)
            except (ImportError, rospy.ROSException, rospy.ServiceException, OSError) as error:
                self.response.emit(index, bool(cal), None, str(error))

        Thread(target=call, daemon=True).start()

    def handle_response(self, index, saving, reply, error):
        self.pending = False
        self.cancel.setEnabled(True)
        if error or reply is None:
            self.finish('Calibration error: ' + (error or 'Decoder unavailable.'))
        elif saving:
            self.finish(f'{SIDES[index].upper()} saved and applied on decoder.\n{reply.path}')
        else:
            self.path = reply.path
            self.start_calibration(index, reply.deadzone)

    def start_calibration(self, index, deadzone):
        self.selected = index
        self.cal = Calibration(deadzone)
        self.cal.last = time.monotonic()
        for button in self.buttons:
            button.hide()
        self.cancel.show()
        self.action.setText('Review')
        self.action.setEnabled(False)
        self.action.show()
        self.status.setText('Release the stick and keep it still.')

    def finish(self, message):
        self.selected = None
        self.cancel.hide()
        self.action.hide()
        for button in self.buttons:
            button.show()
        self.status.setText(message)

    def advance(self):
        if self.cal.phase == 'range':
            self.cal.phase = 'preview'
            self.action.setText('Save and apply…')
            self.action.setEnabled(False)
        elif self.cal.phase == 'preview':
            i, cal = self.selected, self.cal
            text = (f'Apply {SIDES[i]} calibration immediately and write the decoder file?\n'
                    f'{self.path}\n\nCenter: {cal.center[0]:.1f}, {cal.center[1]:.1f}\n'
                    f'Min: {cal.low}    Max: {cal.high}')
            if QMessageBox.question(self, 'Save calibration', text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) == QMessageBox.Yes:
                # The modal dialog runs the Qt event loop, including signal loss.
                if self.selected == i and time.monotonic() - cal.last <= TIMEOUT and not any(cal.preview()):
                    self.request(i, cal)

    def calibration_tick(self, now):
        i, cal = self.selected, self.cal
        if now - cal.last > TIMEOUT:
            self.finish('Raw signal lost. Check the cable and start again.')
            return
        if not cal.samples:
            return
        prefix = f'{SIDES[i].upper()}   ·   Raw  {cal.xy[0]:+d}  {cal.xy[1]:+d}'
        if cal.phase == 'center':
            hint = f'1 / 3    Keep the stick released for {2 - cal.elapsed:.1f} s.'
        elif cal.phase == 'range':
            coverage = cal.coverage()
            directions = ['→', '←', '↑', '↓']
            missing = [d for d, value in zip(directions, coverage) if value < MIN_TRAVEL]
            hint = ('2 / 3    Move to each stop. Remaining    ' + '    '.join(missing) if missing
                    else '2 / 3    Sweep the full rim, then select Review.')
            self.action.setEnabled(not missing)
        else:
            result = cal.preview()
            self.sticks[i].show_sample((cal.last, result), now)
            hint = '3 / 3    Preview only. Check all directions, then release to save.'
            self.action.setEnabled(not any(result))
        if cal.phase != 'preview':
            # Keep calibration usable even before the first YAML exists.
            x, y = cal.xy
            self.sticks[i].show_sample((cal.last, (-x / 32768., y / 32768., cal.pressed)), now)
        self.status.setText(prefix + '\n' + hint)

    def receive(self, message, index):
        # ROS callbacks only replace whole samples. Only Qt's thread paints.
        self.latest[index] = time.monotonic(), decode(message)

    def tick(self):
        if rospy.is_shutdown():
            self.close()
        now = time.monotonic()
        for i, (stick, sample) in enumerate(zip(self.sticks, self.latest)):
            if i != self.selected:
                stick.show_sample(sample, now)
            ready = self.raw[i] is not None and now - self.raw[i][0] <= TIMEOUT
            self.buttons[i].setEnabled(ready and not self.pending)
            self.buttons[i].setToolTip(self.raw_topics[i] if ready else 'Waiting for ' + self.raw_topics[i])
        if self.selected is not None and not self.pending:
            self.calibration_tick(now)


def read_bag(path, topics):
    # Use record times on a common timeline, including when Joy headers are zero.
    # Retain only the display data, so seeking never needs to rescan the bag.
    tracks = {topic: ([], []) for topic in topics}
    start = None
    with rosbag.Bag(path, 'r') as bag:
        for topic, msg, stamp in bag.read_messages(topics=topics):
            if msg._type != Joy._type:
                continue
            if start is None:
                start = stamp
            times, values = tracks[rospy.names.canonicalize_name(topic)]
            times.append((stamp - start).to_sec())
            values.append(decode(msg))
    if start is None:
        raise ValueError('No sensor_msgs/Joy recorded on ' + ' or '.join(topics))
    return list(tracks.values())


class BagView(Viewer):
    def __init__(self, path, tracks):
        super().__init__(Path(path).name)
        self.tracks = tracks
        for stick, (times, _) in zip(self.sticks, tracks):
            if not times:
                stick.status = 'NOT RECORDED'
        self.duration = max(times[-1] for times, _ in tracks if times)
        self.position = 0.
        controls = QHBoxLayout()
        self.layout().addLayout(controls)
        self.play = QPushButton('Play')
        self.play.clicked.connect(self.toggle)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, math.ceil(self.duration * 1000))
        self.slider.valueChanged.connect(self.seek)
        self.clock = QLabel()
        self.speed = QComboBox()
        for speed in (0.25, 0.5, 1, 2):
            self.speed.addItem(f'{speed}×', speed)
        self.speed.setCurrentIndex(2)
        self.speed.setToolTip('Playback speed (×)')
        for widget in (self.play, self.slider, self.clock, self.speed):
            controls.addWidget(widget)
        self.render_at(0.)
        if self.duration:
            self.toggle()
        else:
            self.play.setEnabled(False)

    def toggle(self):
        if self.timer.isActive():
            self.timer.stop()
            self.play.setText('Play')
        else:
            if self.position >= self.duration:
                self.render_at(0.)
            self.last_tick = time.monotonic()
            self.timer.start()
            self.play.setText('Pause')

    def seek(self, milliseconds):
        self.last_tick = time.monotonic()
        self.render_at(milliseconds / 1000.)

    def tick(self):
        now = time.monotonic()
        elapsed = now - self.last_tick
        self.last_tick = now
        if not self.slider.isSliderDown():
            self.render_at(self.position + elapsed * self.speed.currentData())
            if self.position >= self.duration:
                self.toggle()

    def render_at(self, position):
        self.position = min(position, self.duration)
        self.slider.blockSignals(True)
        self.slider.setValue(self.slider.maximum() if self.position == self.duration else int(self.position * 1000))
        self.slider.blockSignals(False)
        self.clock.setText(f'{self.position:.3f} / {self.duration:.3f} s')
        for stick, (times, values) in zip(self.sticks, self.tracks):
            if not times:
                continue
            # Hold the latest actual sample, never interpolate across button edges.
            i = bisect_right(times, self.position) - 1
            stick.show_sample((times[i], values[i]) if i >= 0 else None, self.position)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', nargs='?', help='ROS1 bag to replay instead of subscribing live')
    parser.add_argument('--input-ns', default='/dracomancer', help='Device namespace')
    args = parser.parse_args(rospy.myargv()[1:])
    topics = [rospy.names.canonicalize_name(f"/{args.input_ns}/joystick/scaled/{side}") for side in SIDES]
    if args.bag:
        try:
            tracks = read_bag(args.bag, topics)
        except (OSError, rosbag.ROSBagException, ValueError) as exc:
            parser.error(str(exc))
    app = QApplication([sys.argv[0]])
    if args.bag:
        view = BagView(args.bag, tracks)
    else:
        rospy.init_node('joystick_view', anonymous=True)
        raw_topics = [rospy.names.canonicalize_name(f"/{args.input_ns}/joystick/raw/{side}") for side in SIDES]
        view = LiveView(topics, raw_topics)
    view.show()
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
