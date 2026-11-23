#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

class ToolControlNode : public rclcpp::Node {
 public:
  ToolControlNode() : Node("tool_control") {
    robot_mode_ = declare_parameter<std::string>("robot_mode", "fake");
    if (robot_mode_ != "fake" && robot_mode_ != "real") {
      throw std::invalid_argument("robot_mode must be fake or real");
    }

    serial_port_ = declare_parameter<std::string>("serial_port", "/dev/ttyACM0");

    if (robot_mode_ == "real") {
      if (!openSerialPort(serial_port_)) {
        RCLCPP_ERROR(get_logger(), "Failed to open Teensy serial port: %s",
                     serial_port_.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "Connected to Teensy on %s", serial_port_.c_str());
      }
    }

    cmd_sub_ = create_subscription<std_msgs::msg::String>(
        "/dental/end_effector/cmd", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          handleCommand(msg->data);
        });

    detected_pub_ =
        create_publisher<std_msgs::msg::Bool>("/dental/end_effector/brush_detected", 10);

    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
      publishDetectionState();
    });

    RCLCPP_INFO(get_logger(), "tool_control started in %s mode", robot_mode_.c_str());
  }

  ~ToolControlNode() override {
    if (serial_fd_ >= 0) {
      close(serial_fd_);
    }
  }

 private:
  std::string robot_mode_;
  std::string serial_port_;
  int serial_fd_ = -1;
  bool brush_detected_ = false;
  std::string rx_buffer_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr detected_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool openSerialPort(const std::string & port) {
    // Open non-blocking so reading never freezes the ROS 2 node
    serial_fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (serial_fd_ < 0) {
      return false;
    }

    struct termios tty;
    std::memset(&tty, 0, sizeof(tty));
    if (tcgetattr(serial_fd_, &tty) != 0) {
      close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }

    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;  // 8-bit chars
    tty.c_cflag |= (CLOCAL | CREAD);             // Enable receiver, ignore modem controls
    tty.c_cflag &= ~(PARENB | PARODD | CSTOPB);  // No parity, 1 stop bit
    tty.c_lflag = 0;                             // Raw mode (no echo, no canonical)
    tty.c_oflag = 0;                             // Raw output
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);      // No software flow control

    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
      close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }

    return true;
  }

  void sendSerial(const std::string & text) {
    if (serial_fd_ < 0) {
      RCLCPP_WARN(get_logger(), "Serial port not open. Cannot send: %s", text.c_str());
      return;
    }
    ssize_t written = write(serial_fd_, text.c_str(), text.size());
    if (written < 0) {
      RCLCPP_ERROR(get_logger(), "Failed writing to Teensy serial port.");
    }
  }

  void readSerialFeedback() {
    if (serial_fd_ < 0) {
      return;
    }

    char buf[64];
    ssize_t n = read(serial_fd_, buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      rx_buffer_ += buf;

      // Process complete lines ending in '\n'
      size_t pos = 0;
      while ((pos = rx_buffer_.find('\n')) != std::string::npos) {
        std::string line = rx_buffer_.substr(0, pos);
        rx_buffer_.erase(0, pos + 1);

        if (!line.empty() && line.back() == '\r') {
          line.pop_back();
        }

        if (line == "1" || line == "BRUSH_DETECTED") {
          brush_detected_ = true;
        } else if (line == "0" || line == "NO_BRUSH") {
          brush_detected_ = false;
        }
      }
    }
  }

  void handleCommand(const std::string & cmd) {
    if (cmd == "LOCK_BRUSH") {
      RCLCPP_INFO(get_logger(), "Command received: LOCK_BRUSH");
      if (robot_mode_ == "fake") {
        brush_detected_ = true;
      } else {
        sendSerial("LOCK\n");
      }
    } else if (cmd == "UNLOCK_BRUSH") {
      RCLCPP_INFO(get_logger(), "Command received: UNLOCK_BRUSH");
      if (robot_mode_ == "fake") {
        brush_detected_ = false;
      } else {
        sendSerial("UNLOCK\n");
      }
    } else {
      RCLCPP_WARN(get_logger(), "Unknown end-effector command: '%s'", cmd.c_str());
    }
  }

  void publishDetectionState() {
    if (robot_mode_ == "real") {
      readSerialFeedback();
    }

    std_msgs::msg::Bool msg;
    msg.data = brush_detected_;
    detected_pub_->publish(msg);
  }
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ToolControlNode>());
  rclcpp::shutdown();
  return 0;
}