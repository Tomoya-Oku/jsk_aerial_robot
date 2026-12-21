#!/usr/bin/env python3
"""Static two-arm wrench and servo torque simulator. No actuator interfaces."""
import sys

import numpy as np
import rospy
from python_qt_binding.QtCore import Qt, QTimer, Signal
from python_qt_binding.QtGui import QColor, QPainter
from python_qt_binding.QtWidgets import (QApplication, QDoubleSpinBox, QFrame, QGridLayout,
                                         QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget)
from sensor_msgs.msg import JointState

from retarget.shape import UrdfModel, joint_rotation


def hand_torques(chain, point, angles, wrench):
    """J(q)^T w at the hand point, with both force and free moment in world axes."""
    pose = np.eye(4)
    origins, axes = [], []
    angles = iter(angles)
    for joint in chain:
        pose = pose @ joint['origin']
        if joint['kind'] == 'fixed':
            continue
        origins.append(pose[:3, 3])
        axis = joint['axis']
        axes.append(pose[:3, :3] @ (axis / np.linalg.norm(axis)))
        pose[:3, :3] = pose[:3, :3] @ joint_rotation(joint, next(angles))
    hand = pose[:3, :3] @ point + pose[:3, 3]
    linear = np.cross(axes, hand - origins)
    return linear @ wrench[:3] + np.asarray(axes) @ wrench[3:]


STYLE = """
QWidget { color: #22354c; font-size: 14px; }
QWidget#window { background: #edf2f7; }
QFrame#arm { background: white; border: 1px solid #d7e0ea; border-radius: 12px; }
QLabel#title { font-size: 23px; font-weight: bold; }
QLabel#side { font-size: 18px; font-weight: bold; }
QLabel#caption { font-size: 13px; color: #51667d; }
QLabel#sim { color: #086654; background: #d3f2e8; border-radius: 13px;
             padding: 6px 13px; font-weight: bold; font-size: 12px; }
QPushButton { border-radius: 6px; padding: 7px 13px; background: white;
              border: 1px solid #c7d4e1; font-weight: bold; }
QPushButton:hover { background: #e3edf6; border-color: #90a5bb; }
QPushButton:pressed { background: #c9d9e9; }
QPushButton#zero { background: #20374e; color: white; border-color: #20374e; }
QPushButton#zero:hover { background: #32516e; }
QDoubleSpinBox { background: #f8fafc; border: 1px solid #cdd9e5; border-radius: 5px;
                 padding: 4px 6px; font-family: monospace; font-size: 14px; }
QDoubleSpinBox:focus { background: white; border-color: #3572c1; }
QDoubleSpinBox:disabled { background: #f4f6f9; color: #93a1b1; border-color: #edf1f5; }
QDoubleSpinBox:read-only { background: white; border-color: transparent; font-weight: bold; }
QLabel:disabled { color: #93a1b1; }
"""


def label(text, style='caption'):
    widget = QLabel(text)
    widget.setObjectName(style)
    return widget


def number(limit, step, digits):
    box = QDoubleSpinBox()
    box.setButtonSymbols(QDoubleSpinBox.NoButtons)
    box.setDecimals(digits)
    box.setRange(-limit, limit)
    box.setSingleStep(step)
    box.setAlignment(Qt.AlignRight)
    box.setKeyboardTracking(False)
    return box


class Meter(QWidget):
    """Signed torque relative to the configured simulation limit."""
    def __init__(self, color, box):
        super().__init__()
        self.box = box
        self.color = QColor(color)
        self.ratio = 0.
        self.setMinimumSize(132, 22)

    def mousePressEvent(self, event):
        if not self.box.isReadOnly() and event.buttons() & Qt.LeftButton:
            ratio = 2 * event.x() / self.width() - 1
            self.box.setValue(round(ratio * self.box.maximum(), 2))

    mouseMoveEvent = mousePressEvent

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        x, y = self.width() // 2, self.height() // 2
        width = round(x * min(abs(self.ratio), 1.))
        painter.fillRect(0, y-4, self.width(), 8, QColor('#e6ecf3'))
        painter.fillRect(x-width if self.ratio < 0 else x, y-4, width, 8,
                         QColor('#c0352e') if abs(self.ratio) > 1 else self.color)
        painter.fillRect(x, y-8, 1, 16, QColor('#77899f'))
        if not self.box.isReadOnly():
            center = max(6, min(self.width()-6, x + (-width if self.ratio < 0 else width)))
            painter.setBrush(self.color)
            painter.setPen(Qt.NoPen)
            painter.drawEllipse(center-6, y-6, 12, 12)


class Arm(QFrame):
    changed = Signal()

    def __init__(self, side, color, model, tip, ids, limit):
        super().__init__()
        self.chain = model.chain('world', tip['link'])
        self.point = np.asarray(tip['xyz'])
        self.names = [j['name'] for j in self.chain if j['kind'] != 'fixed']
        self.limit = limit
        self.setObjectName('arm')
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(12)
        header = QHBoxLayout()
        title = label(side + ' arm', 'side')
        title.setStyleSheet('color: ' + color)
        header.addWidget(title)
        header.addStretch()
        self.status = label('')
        header.addWidget(self.status)
        layout.addLayout(header)

        modes = QHBoxLayout()
        self.hand = QPushButton('Hand wrench')
        self.direct = QPushButton('Servo torque')
        for button in (self.hand, self.direct):
            button.setCheckable(True)
            button.setAutoExclusive(True)
            button.setStyleSheet('QPushButton:checked { background: %s; border-color: %s; color: white; }'
                                 % (color, color))
            modes.addWidget(button, 1)
        self.hand.setChecked(True)
        layout.addLayout(modes)

        self.inputs = QWidget()
        grid = QGridLayout(self.inputs)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(9)
        self.wrench = []
        for col, (title, prefix, cap, step) in enumerate(
                [('Force  (N)', 'F', 100., .1), ('Moment  (N·m)', 'M', 10., .01)]):
            grid.addWidget(label(title), 0, 3*col, 1, 2)
            for row, axis in enumerate('xyz', 1):
                grid.addWidget(label(prefix + axis, 'axis'), row, 3*col)
                box = number(cap, step, 2)
                grid.addWidget(box, row, 3*col+1)
                self.wrench.append(box)
            grid.setColumnStretch(3*col+1, 1)
        grid.setColumnMinimumWidth(2, 10)
        layout.addWidget(self.inputs)

        line = QFrame()
        line.setFixedHeight(1)
        line.setStyleSheet('background: #dfe6ee')
        layout.addWidget(line)
        servos = QGridLayout()
        servos.setHorizontalSpacing(11)
        servos.setVerticalSpacing(10)
        servos.addWidget(label('ID'), 0, 0)
        servos.addWidget(label('Angle (°)'), 0, 1, Qt.AlignCenter)
        scale = QHBoxLayout()
        for text, align in (('−%g' % limit, Qt.AlignLeft), ('0', Qt.AlignCenter), ('+%g' % limit, Qt.AlignRight)):
            scale.addWidget(label(text), 1, align)
        servos.addLayout(scale, 0, 2)
        servos.addWidget(label('Torque (N·m)'), 0, 3, Qt.AlignCenter)
        servos.setColumnStretch(2, 1)
        self.angles, self.outputs, self.meters = [], [], []
        for row, name in enumerate(self.names, 1):
            servo = label('%02d' % ids[name], 'id')
            servo.setToolTip(name)
            angle = number(180., 1., 1)
            torque = number(limit, .01, 3)
            meter = Meter(color, torque)
            self.angles.append(angle)
            self.outputs.append(torque)
            self.meters.append(meter)
            for col, widget in enumerate((servo, angle, meter, torque)):
                servos.addWidget(widget, row, col)
        layout.addLayout(servos, 1)
        for box in self.wrench + self.angles + self.outputs:
            box.valueChanged.connect(self.refresh)
        self.direct.toggled.connect(self.switch)
        self.switch(False)

    def switch(self, direct):
        # Start manual editing at the current bounded output, without a step.
        self.inputs.setEnabled(not direct)
        for box, meter in zip(self.outputs, self.meters):
            box.setReadOnly(not direct)
            meter.setCursor(Qt.SizeHorCursor if direct else Qt.ArrowCursor)
        self.refresh()

    def refresh(self):
        self.position = np.deg2rad([box.value() for box in self.angles])
        if self.direct.isChecked():
            raw = np.array([box.value() for box in self.outputs])
        else:
            raw = hand_torques(self.chain, self.point, self.position,
                               [box.value() for box in self.wrench])
        self.effort = np.clip(raw, -self.limit, self.limit)
        for box, meter, requested, output in zip(self.outputs, self.meters, raw, self.effort):
            box.blockSignals(True)
            box.setValue(float(output))
            box.blockSignals(False)
            meter.ratio = requested / self.limit
            meter.setToolTip('Requested: %+.4f N·m' % requested)
            meter.update()
        clipped = np.count_nonzero(raw != self.effort)
        self.status.setStyleSheet('color: #c0352e' if clipped else '')
        self.status.setText('%d at limit' % clipped if clipped else
                            'Peak  %.3f N·m' % np.max(np.abs(self.effort)))
        self.changed.emit()


class Haptics(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Dracomancer — Haptics test')
        self.setObjectName('window')
        self.setStyleSheet(STYLE)
        model = UrdfModel(rospy.get_param('~robot_description'))
        ids = rospy.get_param('~servo_ids')
        limit = rospy.get_param('~max_torque')
        self.arms = [Arm('Left', '#b65021', model, rospy.get_param('~shape/left_human_points')[-1], ids, limit),
                     Arm('Right', '#2266ad', model, rospy.get_param('~shape/human_points')[-1], ids, limit)]
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 16, 20, 16)
        layout.setSpacing(14)
        header = QHBoxLayout()
        header.addWidget(label('Dracomancer   /   Haptics test', 'title'))
        header.addStretch()
        header.addWidget(label('●   SIMULATION ONLY', 'sim'), 0, Qt.AlignVCenter)
        layout.addLayout(header)
        panels = QHBoxLayout()
        panels.setSpacing(16)
        for arm in self.arms:
            panels.addWidget(arm, 1)
            arm.changed.connect(self.publish)
        layout.addLayout(panels, 1)
        footer = QHBoxLayout()
        footer.addWidget(label('World axes     +X right     +Y forward     +Z up'))
        footer.addStretch()
        reset = QPushButton('Reset angles')
        reset.clicked.connect(lambda: self.clear(True))
        footer.addWidget(reset)
        zero = QPushButton('Zero all loads')
        zero.setObjectName('zero')
        zero.clicked.connect(lambda: self.clear(False))
        footer.addWidget(zero)
        layout.addLayout(footer)
        self.resize(1040, 700)

        # Private, event-driven preview only. Never send commands to a driver.
        self.pub = rospy.Publisher('~joint_states', JointState, queue_size=1, latch=True)
        self.publish()

    def clear(self, angles):
        for arm in self.arms:
            arm.blockSignals(True)
            for box in (arm.angles if angles else arm.wrench + arm.outputs):
                box.blockSignals(True)
                box.setValue(0.)
                box.blockSignals(False)
            arm.refresh()
            arm.blockSignals(False)
        self.publish()

    def publish(self):
        state = JointState()
        state.header.stamp = rospy.Time.now()
        for arm in self.arms:
            state.name.extend(arm.names)
            state.position.extend(arm.position)
            state.effort.extend(arm.effort)
        self.pub.publish(state)


if __name__ == '__main__':
    rospy.init_node('haptics')
    app = QApplication(rospy.myargv(argv=sys.argv))
    app.setStyle('Fusion')
    window = Haptics()
    window.show()
    timer = QTimer()
    timer.timeout.connect(lambda: app.quit() if rospy.is_shutdown() else None)
    timer.start(100)
    sys.exit(app.exec_())
