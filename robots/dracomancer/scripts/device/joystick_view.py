#!/usr/bin/env python3
"""Read-only display of Dracomancer's two calibrated sticks."""
import argparse
import math
import sys
import time

import rospy
from python_qt_binding.QtCore import QPointF, QRectF, Qt, QTimer
from python_qt_binding.QtGui import QColor, QPainter, QPen
from python_qt_binding.QtWidgets import QApplication, QHBoxLayout, QWidget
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


class LiveView(QWidget):
    def __init__(self, topics):
        super().__init__()
        self.setWindowTitle('Dracomancer — Live')
        self.resize(620, 420)
        layout = QHBoxLayout(self)
        self.sticks = [Stick(side) for side in SIDES]
        self.latest = [None, None]
        self.subscribers = []
        for i, (stick, topic) in enumerate(zip(self.sticks, topics)):
            layout.addWidget(stick)
            self.subscribers.append(rospy.Subscriber(topic, Joy, self.receive, callback_args=i, queue_size=1))
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(16)

    def receive(self, message, index):
        # ROS callbacks only replace whole samples. Only Qt's thread paints.
        self.latest[index] = time.monotonic(), decode(message)

    def tick(self):
        if rospy.is_shutdown():
            self.close()
        now = time.monotonic()
        for stick, sample in zip(self.sticks, self.latest):
            stick.show_sample(sample, now)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input-ns', default='/dracomancer', help='Device namespace')
    args = parser.parse_args(rospy.myargv()[1:])
    topics = [rospy.names.canonicalize_name(f"/{args.input_ns}/joystick/scaled/{side}") for side in SIDES]
    app = QApplication([sys.argv[0]])
    rospy.init_node('joystick_view', anonymous=True)
    view = LiveView(topics)
    view.show()
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
