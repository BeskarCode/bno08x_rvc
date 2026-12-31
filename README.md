# bno08x_rvc

[![build](https://github.com/BeskarCode/bno08x_rvc/actions/workflows/build.yaml/badge.svg)](https://github.com/BeskarCode/bno08x_rvc/actions/workflows/build.yaml)

*En castellano: [README_es.md](README_es.md)*

A small ROS 2 driver, in C++, for the **BNO080 / BNO085 / BNO086** IMU in **UART-RVC** mode. The chip fuses the
sensors itself and sends the finished orientation 100 times a second over a single wire; this node reads it and
publishes `sensor_msgs/Imu`. No I2C, no configuration of the sensor.

We needed it for our R2-D2: it comes from the IMU node that [ROS2D2](https://github.com/BeskarCode/ROS2D2) runs inside
the droid, with the parts that only make sense in R2 taken out. We share it in case it helps someone else. We are new
to ROS, so advice and corrections are very welcome.

**Contents**

- [Is it the right one for you?](#is-it-the-right-one-for-you)
- [Supported devices](#supported-devices)
- [Wiring](#wiring)
- [Build and run](#build-and-run)
- [The node](#the-node)
- [Examples](#examples)
- [If nothing arrives](#if-nothing-arrives)
- [What has been tested](#what-has-been-tested)
- [Help and contributing](#help-and-contributing)
- [License](#license)

## Is it the right one for you?

- **In RVC mode the chip sends** orientation (yaw, pitch, roll) and acceleration, and nothing else: that is a limit of
  the mode, not of this driver, and the chip cannot be asked for more.
- **What this driver works out from that**: the turn rate, the acceleration without gravity, and heading 0 wherever you
  ask for it.
- **What it cannot give**: real gyroscope or magnetometer readings, or north. Yaw starts at 0 when the chip powers up
  and drifts slowly; to correct that you need another source, such as wheel odometry or a lidar.
- If you need those, or a faster rate, look at [`bno08x_driver`](https://github.com/bnbhat/bno08x_ros2_driver), which
  speaks the chip's full protocol (it does not support RVC).
- There is also a Python node for this same mode, for Humble:
  [`bno085-ros2-uart-rvc`](https://github.com/alcad1us/bno085-ros2-uart-rvc).

## Supported devices

| Sensor | State |
|---|---|
| BNO085 | Tried, on Adafruit's board (4754) |
| BNO080, BNO086 | Should work, as they have the same RVC mode; not tried |

ROS 2 Jazzy and Lyrical, on Linux.

## Wiring

One data wire: the sensor only talks, nothing is sent to it.

```
 BNO085 (Adafruit 4754)            Computer
 ----------------------            ------------------------------
 VIN ----------------------------- 3.3 V
 GND ----------------------------- GND
 SDA (its TX in this mode) ------- RX of the UART or USB adapter
 P0  (PS0) ----------------------- 3.3 V
```

The mode is read when the chip starts: after wiring P0, power it off and on. Your user must be in the `dialout` group.

## Build and run

```
cd ~/ros2_ws/src && git clone https://github.com/BeskarCode/bno08x_rvc.git
cd ~/ros2_ws && rosdep install --from-paths src --ignore-src -y
colcon build --packages-select bno08x_rvc && source install/setup.bash
ros2 launch bno08x_rvc bno08x_rvc.launch.py port:=/dev/ttyUSB0
```

## The node

### Published topic

It publishes `imu/data` (`sensor_msgs/Imu`): orientation, and acceleration in m/s² with gravity in it.

This is the message for the example frame in the chip's datasheet (yaw 0.01°, pitch -1.10°, roll 20.85°), without its stamp:

```yaml
header:
  frame_id: imu_link
orientation:
  x: -0.0095
  y: 0.1809
  z: -0.0017
  w: 0.9834
orientation_covariance: [0.0001, 0, 0, 0, 0.0001, 0, 0, 0, 0.0001]
angular_velocity: {x: 0.0, y: 0.0, z: 0.0}
angular_velocity_covariance: [-1, 0, 0, 0, 0, 0, 0, 0, 0]
linear_acceleration:
  x: -3.638
  y: -0.196
  z: 9.581
linear_acceleration_covariance: [0.0025, 0, 0, 0, 0.0025, 0, 0, 0, 0.0025]
```

The orientation is published in the sensor's own axes. In RVC mode what the chip calls pitch is the turn about its x
axis, and roll the one about y; the node takes that into account, so it agrees with the acceleration.

Before you trust it, turn the board by hand and check that each angle grows the way your robot expects; how it is
mounted goes in your URDF or a static transform.

### Service

`ros2 service call /imu/zero_heading std_srvs/srv/Trigger` makes the current heading 0, until the node restarts.

### Parameters

| Parameter | Default | What it is |
|---|---|---|
| `port` | `/dev/ttyUSB0` | The serial port (115200 baud, fixed by the chip) |
| `frame_id` | `imu_link` | The frame of the message |
| `publish_hz` | `100.0` | Messages a second: the chip sends 100, and this keeps one of every so many |
| `estimate_angular_velocity` | `false` | `false`: no angular velocity, its covariance starts with -1. `true`: worked out from two orientations in a row; it is **not** a gyroscope reading |
| `remove_gravity` | `false` | `true`: acceleration without gravity, taken away with the orientation |
| `orientation_stddev`, `angular_velocity_stddev`, `linear_acceleration_stddev` | `0.01`, `0.02`, `0.05` | For the covariances: rough values, measure your own |
| `reconnect_sec` | `5.0` | How often it tries again when the port cannot be opened or is lost |

## Examples

```
# the sensor on a Raspberry Pi UART
ros2 launch bno08x_rvc bno08x_rvc.launch.py port:=/dev/ttyAMA3

# 50 messages a second, with the estimated turn rate and without gravity
ros2 run bno08x_rvc bno08x_rvc_node --ros-args -p port:=/dev/ttyUSB0 \
  -p publish_hz:=50.0 -p estimate_angular_velocity:=true -p remove_gravity:=true

# your own settings in a file (port: always as an argument, it wins over the file)
cp $(ros2 pkg prefix --share bno08x_rvc)/config/bno08x_rvc.yaml my_imu.yaml
ros2 launch bno08x_rvc bno08x_rvc.launch.py params_file:=my_imu.yaml port:=/dev/ttyUSB0

# where the sensor sits on the robot: here, 30 cm above base_link
ros2 run tf2_ros static_transform_publisher --z 0.30 --frame-id base_link --child-frame-id imu_link

# is it arriving? about 100 a second
ros2 topic hz /imu/data
```

## If nothing arrives

- `cannot open ...`: the port's name, or your user is not in the `dialout` group (log in again after adding it).
- `no frames for ...`: P0 must be at 3.3 V **when the chip starts**, and the sensor's SDA on the port's RX, not on TX.
- `frames with a wrong checksum`: a loose wire, or something else using the same port (a Linux console, for instance).

## What has been tested

- **With a real BNO085**, on a Raspberry Pi 4 with **Lyrical** (Ubuntu 26.04), 2026-12-31: 100 messages a second, heading 0
  on request, and 0.02 to 0.04 m/s² left at rest with `remove_gravity`. The board was still, upside down.
- The unit tests and a test of the whole node with a pretend serial port pass there, and on **Jazzy** (Raspberry Pi 5):
  `colcon test --packages-select bno08x_rvc`.
- The ROS2D2 node it comes from, with the same frame parser and almost the same serial reader, runs in our R2-D2 on
  Lyrical and has also run on **Jazzy** (Raspberry Pi 5). It takes about 2 % of one core of a Pi 4, against 10 % for our
  own Python version. On Jazzy, this package on its own has not been run with the real sensor yet.

## Help and contributing

Questions, faults and ideas: [open an issue](https://github.com/BeskarCode/bno08x_rvc/issues). Pull requests are welcome; the
tests run by themselves on Jazzy and Lyrical. If you try it with a BNO080 or a BNO086, tell us how it went. What changed
in each version: [CHANGELOG.rst](CHANGELOG.rst).

## License

MIT license. As is, with no warranty.
