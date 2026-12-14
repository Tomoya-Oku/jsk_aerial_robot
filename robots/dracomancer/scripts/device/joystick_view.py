#!/usr/bin/env python3
"""Read-only display of Dracomancer's two calibrated sticks."""
import argparse
from bisect import bisect_right
import math
from pathlib import Path
import sys
import time

import rosbag
import rospy
from python_qt_binding.QtCore import QPointF, QRectF, Qt, QTimer
from python_qt_binding.QtGui import QColor, QPainter, QPen
from python_qt_binding.QtWidgets import (QApplication, QComboBox, QHBoxLayout, QLabel,
                                         QPushButton, QSlider, QVBoxLayout, QWidget)
from sensor_msgs.msg import Joy


SIDES = ('left', 'right')
TIMEOUT = 0.5


def decode(message):
    if len(message.axes) < 2 or not all(math.isfinite(v) for v in message.axes[:2]):
        return None
    # Both grippers report positive left and forward. Keep the axes independent
    # so diagonal deflections beyond the unit circle retain their full range.
    left, forward = (max(-1., min(1., v)) for v in message.axes[:2])
    pressed = bool(message.buttons[0]) if message.buttons else None
    return -left or 0., forward or 0., pressed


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
    def __init__(self, topics):
        super().__init__('Live')
        self.latest = [None, None]
        self.subscribers = []
        for i, topic in enumerate(topics):
            self.subscribers.append(rospy.Subscriber(topic, Joy, self.receive, callback_args=i, queue_size=1))
        self.timer.start()

    def receive(self, message, index):
        # ROS callbacks only replace whole samples. Only Qt's thread paints.
        self.latest[index] = time.monotonic(), decode(message)

    def tick(self):
        if rospy.is_shutdown():
            self.close()
        now = time.monotonic()
        for stick, sample in zip(self.sticks, self.latest):
            stick.show_sample(sample, now)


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
        view = LiveView(topics)
    view.show()
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
