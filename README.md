# bno08x_rvc

*En castellano: [README_es.md](README_es.md)*

A small ROS 2 driver, in C++, for the **BNO080 / BNO085 / BNO086** IMU in **UART-RVC** mode. The chip fuses the
sensors itself and sends the finished orientation 100 times a second over a single wire; this node reads it and
publishes `sensor_msgs/Imu`. No I2C, no configuration of the sensor.

We needed it for our R2-D2: it comes from the IMU node that [ROS2D2](https://github.com/BeskarCode/ROS2D2) runs inside
the droid, with the parts that only make sense in R2 taken out. We share it in case it helps someone else. We are new
to ROS, so advice and corrections are very welcome.

## Is it the right one for you?

- **RVC mode gives** orientation (yaw, pitch, roll) and acceleration. **It does not give** the gyroscope, the
  magnetometer or a calibrated heading: yaw starts at 0 when the chip powers up, and drifts slowly.
- If you need those, or a faster rate, look at [`bno08x_driver`](https://github.com/bnbhat/bno08x_ros2_driver), which
  speaks the chip's full protocol (it does not support RVC).
- There is also a Python node for this same mode, for Humble:
  [`bno085-ros2-uart-rvc`](https://github.com/alcad1us/bno085-ros2-uart-rvc).

## Wiring

| Sensor (Adafruit 4754) | Computer |
|---|---|
| VIN | 3.3 V |
| GND | GND |
| SDA (its TX in this mode) | RX of a UART, or of a 3.3 V USB-serial adapter |
| P0 (PS0) | 3.3 V: selects UART-RVC (P1 stays at GND) |

The mode is read when the chip starts: after wiring P0, power it off and on. Your user must be in the `dialout` group.

## Build and run

```
cd ~/ros2_ws/src && git clone https://github.com/BeskarCode/bno08x_rvc.git
cd ~/ros2_ws && rosdep install --from-paths src --ignore-src -y
colcon build --packages-select bno08x_rvc && source install/setup.bash
ros2 launch bno08x_rvc bno08x_rvc.launch.py port:=/dev/ttyUSB0
```

## Topic and parameters

It publishes `imu/data` (`sensor_msgs/Imu`): orientation, and acceleration in m/s² with gravity in it.

| Parameter | Default | What it is |
|---|---|---|
| `port` | `/dev/ttyUSB0` | The serial port (115200 baud, fixed by the chip) |
| `frame_id` | `imu_link` | The frame of the message |
| `publish_hz` | `100.0` | Messages a second: the chip sends 100, and this keeps one of every so many |
| `estimate_angular_velocity` | `false` | `false`: no angular velocity, its covariance starts with -1. `true`: worked out from two orientations in a row; it is **not** a gyroscope reading |
| `orientation_stddev`, `angular_velocity_stddev`, `linear_acceleration_stddev` | `0.01`, `0.02`, `0.05` | For the covariances: rough values, measure your own |
| `reconnect_sec` | `5.0` | How often it tries again when the port cannot be opened or is lost |

The orientation is published in the sensor's own axes, as the chip sends it. Before you trust it, turn the board by hand
and check that each angle grows the way your robot expects; how it is mounted goes in your URDF or a static transform.

## What has been tested

- The unit tests (frames, checksums, maths) and a test of the whole node with a pretend serial port pass on
  **Lyrical** (Raspberry Pi 4, Ubuntu 26.04): `colcon test --packages-select bno08x_rvc`.
- With a real BNO085, what runs every day is the ROS2D2 node this one comes from, with the same frame parser and
  almost the same serial reader. **This package itself has not been run with the sensor yet**, nor on other ROS versions.
- That node takes about 2 % of one core of a Pi 4, against 10 % for our own Python version of it.

MIT license. As is, with no warranty.
