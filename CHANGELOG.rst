^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package bno08x_rvc
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* README with contents, supported devices, examples and help; this changelog.
* Built and tested on Jazzy and Lyrical with every change (GitHub Actions).

0.2.0 (2026-12-31)
------------------
* Fix the axes: in RVC mode the chip's pitch is the turn about x and its roll the one about y.
* Add the ``imu/zero_heading`` service.
* Add the ``remove_gravity`` parameter.
* Tried with a real BNO085.

0.1.0 (2026-12-31)
------------------
* First version: orientation and acceleration as ``sensor_msgs/Imu``, and an optional estimated angular velocity.
