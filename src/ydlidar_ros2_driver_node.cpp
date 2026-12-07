/*
 *  YDLIDAR SYSTEM
 *  YDLIDAR ROS 2 Node
 *
 *  Copyright 2017 - 2020 EAI TEAM
 *  http://www.eaibot.com
 *
 */

#ifdef _MSC_VER
#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif
#endif

#include "src/CYdLidar.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_srvs/srv/empty.hpp"

#define ROS2Verision "1.0.1"

namespace ydlidar_ros2_driver {

class YdlidarDriverNode : public rclcpp::Node {
public:
  explicit YdlidarDriverNode(const rclcpp::NodeOptions &options)
      : Node("ydlidar_ros2_driver_node", options) {
    RCLCPP_INFO(this->get_logger(),
                "[YDLIDAR INFO] Current ROS Driver Version: %s\n",
                ((std::string)ROS2Verision).c_str());

    std::string str_optvalue = "/dev/ydlidar";
    this->declare_parameter("port", str_optvalue);
    this->get_parameter("port", str_optvalue);
    m_laser.setlidaropt(LidarPropSerialPort, str_optvalue.c_str(),
                        str_optvalue.size());

    str_optvalue = "";
    this->declare_parameter("ignore_array", str_optvalue);
    this->get_parameter("ignore_array", str_optvalue);
    m_laser.setlidaropt(LidarPropIgnoreArray, str_optvalue.c_str(),
                        str_optvalue.size());

    this->declare_parameter("frame_id", m_frame_id);
    this->get_parameter("frame_id", m_frame_id);

    // int properties
    int optval = 230400;
    this->declare_parameter("baudrate", optval);
    this->get_parameter("baudrate", optval);
    m_laser.setlidaropt(LidarPropSerialBaudrate, &optval, sizeof(int));

    optval = TYPE_TRIANGLE;
    this->declare_parameter("lidar_type", optval);
    this->get_parameter("lidar_type", optval);
    m_laser.setlidaropt(LidarPropLidarType, &optval, sizeof(int));
    const int lidar_type = optval;

    optval = YDLIDAR_TYPE_SERIAL;
    this->declare_parameter("device_type", optval);
    this->get_parameter("device_type", optval);
    m_laser.setlidaropt(LidarPropDeviceType, &optval, sizeof(int));

    optval = 9;
    this->declare_parameter("sample_rate", optval);
    this->get_parameter("sample_rate", optval);
    m_laser.setlidaropt(LidarPropSampleRate, &optval, sizeof(int));

    optval = 4;
    this->declare_parameter("abnormal_check_count", optval);
    this->get_parameter("abnormal_check_count", optval);
    m_laser.setlidaropt(LidarPropAbnormalCheckCount, &optval, sizeof(int));

    optval = 0;
    this->declare_parameter("intensity_bit", optval);
    this->get_parameter("intensity_bit", optval);
    m_laser.setlidaropt(LidarPropIntenstiyBit, &optval, sizeof(int));

    // bool properties
    bool b_optvalue = false;
    this->declare_parameter("fixed_resolution", b_optvalue);
    this->get_parameter("fixed_resolution", b_optvalue);
    m_laser.setlidaropt(LidarPropFixedResolution, &b_optvalue, sizeof(bool));

    b_optvalue = true;
    this->declare_parameter("reversion", b_optvalue);
    this->get_parameter("reversion", b_optvalue);
    m_laser.setlidaropt(LidarPropReversion, &b_optvalue, sizeof(bool));

    b_optvalue = true;
    this->declare_parameter("inverted", b_optvalue);
    this->get_parameter("inverted", b_optvalue);
    m_laser.setlidaropt(LidarPropInverted, &b_optvalue, sizeof(bool));

    b_optvalue = true;
    this->declare_parameter("auto_reconnect", b_optvalue);
    this->get_parameter("auto_reconnect", b_optvalue);
    m_laser.setlidaropt(LidarPropAutoReconnect, &b_optvalue, sizeof(bool));

    b_optvalue = false;
    this->declare_parameter("isSingleChannel", b_optvalue);
    this->get_parameter("isSingleChannel", b_optvalue);
    m_laser.setlidaropt(LidarPropSingleChannel, &b_optvalue, sizeof(bool));

    b_optvalue = false;
    this->declare_parameter("intensity", b_optvalue);
    this->get_parameter("intensity", b_optvalue);
    m_laser.setlidaropt(LidarPropIntenstiy, &b_optvalue, sizeof(bool));

    b_optvalue = false;
    this->declare_parameter("support_motor_dtr", b_optvalue);
    this->get_parameter("support_motor_dtr", b_optvalue);
    m_laser.setlidaropt(LidarPropSupportMotorDtrCtrl, &b_optvalue,
                        sizeof(bool));

    b_optvalue = false;
    this->declare_parameter("debug", b_optvalue);
    this->get_parameter("debug", b_optvalue);
    m_laser.setEnableDebug(b_optvalue);

    // float properties
    float f_optvalue = 180.0f;
    this->declare_parameter("angle_max", f_optvalue);
    this->get_parameter("angle_max", f_optvalue);
    m_laser.setlidaropt(LidarPropMaxAngle, &f_optvalue, sizeof(float));

    f_optvalue = -180.0f;
    this->declare_parameter("angle_min", f_optvalue);
    this->get_parameter("angle_min", f_optvalue);
    m_laser.setlidaropt(LidarPropMinAngle, &f_optvalue, sizeof(float));

    f_optvalue = 64.f;
    this->declare_parameter("range_max", f_optvalue);
    this->get_parameter("range_max", f_optvalue);
    m_laser.setlidaropt(LidarPropMaxRange, &f_optvalue, sizeof(float));

    f_optvalue = 0.1f;
    this->declare_parameter("range_min", f_optvalue);
    this->get_parameter("range_min", f_optvalue);
    m_laser.setlidaropt(LidarPropMinRange, &f_optvalue, sizeof(float));

    f_optvalue = 10.f;
    this->declare_parameter("frequency", f_optvalue);
    this->get_parameter("frequency", f_optvalue);
    m_laser.setlidaropt(LidarPropScanFrequency, &f_optvalue, sizeof(float));

    this->declare_parameter("invalid_range_is_inf", m_invalid_range_is_inf);
    this->get_parameter("invalid_range_is_inf", m_invalid_range_is_inf);

    bool ret = m_laser.initialize();
    if (ret) {
      if (TYPE_GS == lidar_type) {
        int i_v = 0;
        this->declare_parameter("m1_mode", i_v);
        this->get_parameter("m1_mode", i_v);
        m_laser.setWorkMode(i_v, 0x01);

        i_v = 0;
        this->declare_parameter("m2_mode", i_v);
        this->get_parameter("m2_mode", i_v);
        m_laser.setWorkMode(i_v, 0x02);

        i_v = 1;
        this->declare_parameter("m3_mode", i_v);
        this->get_parameter("m3_mode", i_v);
        m_laser.setWorkMode(i_v, 0x04);
      }

      ret = m_laser.turnOn();
    } else {
      RCLCPP_ERROR(this->get_logger(), "%s\n", m_laser.DescribeError());
    }

    m_laser_pub = this->create_publisher<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS());

    m_stop_service = this->create_service<std_srvs::srv::Empty>(
        "stop_scan",
        [this](const std::shared_ptr<std_srvs::srv::Empty::Request>,
               std::shared_ptr<std_srvs::srv::Empty::Response>) {
          m_laser.turnOff();
        });

    m_start_service = this->create_service<std_srvs::srv::Empty>(
        "start_scan",
        [this](const std::shared_ptr<std_srvs::srv::Empty::Request>,
               std::shared_ptr<std_srvs::srv::Empty::Response>) {
          m_laser.turnOn();
        });

    if (ret) {
      m_running.store(true);
      m_scan_thread = std::thread(&YdlidarDriverNode::ScanLoop, this);
    }
  }

  ~YdlidarDriverNode() override {
    m_running.store(false);
    if (m_scan_thread.joinable()) {
      m_scan_thread.join();
    }
    RCLCPP_INFO(this->get_logger(),
                "[YDLIDAR INFO] Now YDLIDAR is stopping .......");
    m_laser.turnOff();
    m_laser.disconnecting();
  }

private:
  void ScanLoop() {
    rclcpp::WallRate loop_rate(20);
    while (m_running.load() && rclcpp::ok()) {
      LaserScan scan;
      if (m_laser.doProcessSimple(scan)) {
        auto scan_msg = std::make_unique<sensor_msgs::msg::LaserScan>();

        scan_msg->header.stamp.sec = RCL_NS_TO_S(scan.stamp);
        scan_msg->header.stamp.nanosec =
            scan.stamp - RCL_S_TO_NS(scan_msg->header.stamp.sec);
        scan_msg->header.frame_id = m_frame_id;
        scan_msg->angle_min = scan.config.min_angle;
        scan_msg->angle_max = scan.config.max_angle;
        scan_msg->angle_increment = scan.config.angle_increment;
        scan_msg->scan_time = scan.config.scan_time;
        scan_msg->time_increment = scan.config.time_increment;
        scan_msg->range_min = scan.config.min_range;
        scan_msg->range_max = scan.config.max_range;

        int size = (scan.config.max_angle - scan.config.min_angle) /
                       scan.config.angle_increment +
                   1;
        scan_msg->intensities.resize(size);

        // https://www.ros.org/reps/rep-0117.html
        const float invalid_value =
            m_invalid_range_is_inf ? std::numeric_limits<float>::infinity()
                                   : (scan.config.max_range + 1.0f);
        scan_msg->ranges.assign(size, invalid_value);

        for (size_t i = 0; i < scan.points.size(); i++) {
          int index = std::ceil((scan.points[i].angle - scan.config.min_angle) /
                                scan.config.angle_increment);
          if (index >= 0 && index < size) {
            if (scan.points[i].range >= scan.config.min_range) {
              scan_msg->ranges[index] = scan.points[i].range;
              scan_msg->intensities[index] = scan.points[i].intensity;
            } else {
              // https://www.ros.org/reps/rep-0117.html
              scan_msg->ranges[index] =
                  -std::numeric_limits<float>::infinity();
              scan_msg->intensities[index] = 0.0f;
            }
          }
        }

        m_laser_pub->publish(std::move(scan_msg));
      } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to get scan");
      }

      loop_rate.sleep();
    }
  }

  CYdLidar m_laser;
  std::string m_frame_id {"laser_frame"};
  bool m_invalid_range_is_inf {false};
  std::atomic<bool> m_running {false};
  std::thread m_scan_thread;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr m_laser_pub;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr m_stop_service;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr m_start_service;
};

} // namespace ydlidar_ros2_driver

RCLCPP_COMPONENTS_REGISTER_NODE(ydlidar_ros2_driver::YdlidarDriverNode)
