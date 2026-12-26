The firmware about the d_boad flight controller, which is based on STM32F7. The main project is Keil uvision and TrueStudio

## Dracomancer dual RS485 calibration

The H7 V2 firmware serves a `CalibrateServo` request on each arm. Each request
identifies the DYNAMIXEL by physical ID and specifies the position in ticks to
report at the current joint pose. The firmware rejects active control sessions,
torque ON, and unsupported devices or offsets. It reads back the resulting
position and saved offset. The Servo Monitor in rqt routes `joint calib` to the
selected arm. See the [Dracomancer setup](../../robots/dracomancer/README.md).

## H7 V2 magnetometer

The ICM-20948 driver aligns the magnetometer Y and Z axes with the gyroscope
and accelerometer. The firmware keeps the original Flash layout and converts
the Y bias automatically. Do not negate the stored bias manually. If importing
an old ROS calibration export through `imu_calib`, negate only the magnetometer
Y bias (`data[7]` in the 12-value readout) once. The scale factors stay positive.
