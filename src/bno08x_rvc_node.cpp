// Copyright (c) 2026 NandoMadrid (BeskarCode). MIT License.
// A BNO080/085/086 in UART-RVC mode, published as sensor_msgs/Imu.
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "bno08x_rvc/rvc.hpp"
#include "serial_reader.hpp"

using namespace std::chrono_literals;

namespace bno08x_rvc
{

constexpr double FRAME_HZ = 100.0;          // fixed by the chip in RVC mode

class Node : public rclcpp::Node
{
public:
  Node()
  : rclcpp::Node("bno08x_rvc")
  {
    port_ = declare_parameter("port", std::string("/dev/ttyUSB0"));
    frame_id_ = declare_parameter("frame_id", std::string("imu_link"));
    const double publish_hz = declare_parameter("publish_hz", FRAME_HZ);
    estimate_rate_ = declare_parameter("estimate_angular_velocity", false);
    remove_gravity_ = declare_parameter("remove_gravity", false);
    const double orientation_sd = declare_parameter("orientation_stddev", 0.01);
    const double rate_sd = declare_parameter("angular_velocity_stddev", 0.02);
    const double accel_sd = declare_parameter("linear_acceleration_stddev", 0.05);
    const double reconnect_sec = declare_parameter("reconnect_sec", 5.0);
    if (!(publish_hz > 0.0 && publish_hz <= FRAME_HZ)) {
      throw std::invalid_argument("publish_hz must be above 0 and at most 100");
    }
    every_ = std::max(1L, std::lround(FRAME_HZ / publish_hz));

    msg_.header.frame_id = frame_id_;
    for (int i = 0; i < 3; ++i) {
      msg_.orientation_covariance[i * 4] = orientation_sd * orientation_sd;
      msg_.linear_acceleration_covariance[i * 4] = accel_sd * accel_sd;
      msg_.angular_velocity_covariance[i * 4] = estimate_rate_ ? rate_sd * rate_sd : 0.0;
    }
    if (!estimate_rate_) {
      msg_.angular_velocity_covariance[0] = -1.0;     // sensor_msgs/Imu: "no data for this"
    }
    pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", rclcpp::SensorDataQoS().reliable());

    using Trigger = std_srvs::srv::Trigger;
    zero_ = create_service<Trigger>("imu/zero_heading",
        [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> r) {
          std::lock_guard<std::mutex> g(lock_);
          const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - last_).count();
          r->success = yaw_.has_value() && age < 1.0;
          if (r->success) {
            yaw0_ = *yaw_;
          }
          r->message = r->success ? "heading 0 is where it points now" : "no frames from the sensor";
        });

    reader_ = std::make_unique<SerialReader>(port_, reconnect_sec,
        [this](const uint8_t * b, size_t n) {on_bytes(b, n);},
        [this](bool ok, const std::string & why) {
          if (ok) {
            std::lock_guard<std::mutex> g(lock_);
            parser_ = RvcParser();
            bad_logged_ = 0;
            prev_.reset();
            last_ = std::chrono::steady_clock::now();
            RCLCPP_INFO(get_logger(), "listening on %s", port_.c_str());
          } else {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 60000, "cannot open %s (%s), trying again",
              port_.c_str(), why.c_str());
          }
        },
        [this](const std::string & why) {
          RCLCPP_ERROR(get_logger(), "lost %s: %s", port_.c_str(), why.c_str());
        });
    reader_->start();
    watch_ = create_wall_timer(1s, [this] {watch();});
  }

  ~Node() override {stop();}

  void stop()
  {
    if (reader_) {
      reader_->stop();
    }
  }

private:
  // in the reader's thread
  void on_bytes(const uint8_t * b, size_t n)
  {
    if (!rclcpp::ok()) {
      return;
    }
    std::lock_guard<std::mutex> g(lock_);
    for (const auto & s : parser_.feed(b, n)) {
      last_ = std::chrono::steady_clock::now();
      frame(s);
    }
    if (parser_.bad_frames() > bad_logged_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%d frames with a wrong checksum so far",
        parser_.bad_frames());
      bad_logged_ = parser_.bad_frames();
    }
  }

  void frame(const Sample & s)
  {
    yaw_ = s.yaw;
    const auto raw = quaternion(s.yaw, s.pitch, s.roll);     // as the chip sends it: the rate ignores the new 0
    if (estimate_rate_) {
      std::array<double, 3> w{0.0, 0.0, 0.0};
      if (prev_) {
        // the time comes from the chip's frame counter (0..255), not from when the bytes arrived
        w = body_rate(*prev_, raw, ((s.index - prev_index_ + 256) % 256) / FRAME_HZ);
      }
      msg_.angular_velocity.x = w[0];
      msg_.angular_velocity.y = w[1];
      msg_.angular_velocity.z = w[2];
      prev_ = raw;
      prev_index_ = s.index;
    }
    if (++count_ % every_ != 0) {
      return;
    }
    const auto q = quaternion(s.yaw - yaw0_, s.pitch, s.roll);
    const auto g = remove_gravity_ ? gravity(q) : std::array<double, 3>{0.0, 0.0, 0.0};
    msg_.header.stamp = now();
    msg_.orientation.x = q[0];
    msg_.orientation.y = q[1];
    msg_.orientation.z = q[2];
    msg_.orientation.w = q[3];
    msg_.linear_acceleration.x = s.accel[0] - g[0];
    msg_.linear_acceleration.y = s.accel[1] - g[1];
    msg_.linear_acceleration.z = s.accel[2] - g[2];
    pub_->publish(msg_);
  }

  void watch()
  {
    std::lock_guard<std::mutex> g(lock_);
    const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - last_).count();
    if (reader_->connected() && age > 1.0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
        "no frames for %.0f s: is PS0 at 3.3 V (RVC mode), and the sensor's SDA on the port's RX?", age);
    }
  }

  std::string port_, frame_id_;
  bool estimate_rate_ = false, remove_gravity_ = false;
  long every_ = 1, count_ = 0;

  std::mutex lock_;                         // shared by the reader's thread and the timer
  RvcParser parser_;
  std::optional<std::array<double, 4>> prev_;
  std::optional<double> yaw_;               // the last one, degrees, as the chip sends it
  double yaw0_ = 0.0;
  int prev_index_ = 0, bad_logged_ = 0;
  std::chrono::steady_clock::time_point last_ = std::chrono::steady_clock::now();
  sensor_msgs::msg::Imu msg_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_;
  rclcpp::TimerBase::SharedPtr watch_;
  std::unique_ptr<SerialReader> reader_;
};

}  // namespace bno08x_rvc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<bno08x_rvc::Node>();
  rclcpp::spin(node);
  node->stop();
  rclcpp::shutdown();
  return 0;
}
