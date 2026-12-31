"""The node from outside: a pseudo-terminal plays the sensor."""
import math
import os
import pty
import struct
import subprocess
import time

import rclpy
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger


def frame(i, yaw, pitch=0, roll=0, acc=(0, 0, 1000)):
    body = struct.pack("<B6h3x", i % 256, yaw, pitch, roll, *acc)
    return b"\xaa\xaa" + body + bytes([sum(body) & 0xFF])


def run(args, seconds=2.0, zero_at=None):
    """Turn at 100 degrees a second for a while (zero_at: ask for heading 0 at that second); the messages."""
    master, slave = pty.openpty()
    cmd = [os.environ["BNO08X_RVC_NODE"], "--ros-args", "-p", f"port:={os.ttyname(slave)}"]
    for a in args:
        cmd += ["-p", a]
    rclpy.init()
    node = rclpy.create_node("test_bno08x_rvc")
    got = []
    node.create_subscription(Imu, "imu/data", got.append, 50)
    zero = node.create_client(Trigger, "imu/zero_heading")
    asked = None
    proc = subprocess.Popen(cmd)
    try:
        end = time.time() + 15
        while not node.count_publishers("imu/data") and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert zero.wait_for_service(timeout_sec=10)
        i, t0 = 0, time.time()
        while time.time() - t0 < seconds:
            os.write(master, frame(i, (i * 100) % 18000))
            i += 1
            if zero_at is not None and asked is None and time.time() - t0 > zero_at:
                asked = zero.call_async(Trigger.Request())
            while time.time() < t0 + i * 0.01:
                rclpy.spin_once(node, timeout_sec=0.001)
        assert proc.poll() is None
        assert asked is None or asked.result().success
    finally:
        proc.terminate()
        code = proc.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)
    return got, i, code


def test_publishes_every_frame_and_says_there_is_no_gyroscope():
    got, sent, code = run([])
    assert code in (0, -15)
    assert len(got) > sent * 0.8
    m = got[-1]
    assert m.header.frame_id == "imu_link"
    assert abs(m.linear_acceleration.z - 9.80665) < 1e-6
    assert m.angular_velocity_covariance[0] == -1.0
    assert abs(math.hypot(m.orientation.z, m.orientation.w) - 1) < 1e-9


def test_half_the_rate_and_the_estimated_turn_rate():
    got, sent, _ = run(["publish_hz:=50.0", "estimate_angular_velocity:=true"])
    assert sent * 0.35 < len(got) < sent * 0.55
    assert abs(got[-1].angular_velocity.z - math.radians(100)) < 1e-6
    assert got[-1].angular_velocity_covariance[0] > 0


def test_heading_zero_and_no_gravity():
    got, _, _ = run(["remove_gravity:=true", "estimate_angular_velocity:=true"], seconds=1.5, zero_at=1.0)
    yaw = [math.degrees(2 * math.atan2(m.orientation.z, m.orientation.w)) for m in got]
    assert max(yaw) > 80                   # before asking
    assert 30 < yaw[-1] < 65               # half a second later, counted from there
    assert abs(got[-1].linear_acceleration.z) < 1e-6
    assert max(abs(m.angular_velocity.z) for m in got[1:]) < math.radians(101)      # the new 0 is no turn
