#ifndef __force_sensor_HPP__
#define __force_sensor_HPP__

// Linux can
#include <linux/can/raw.h>

// Toolkit for talk to the internet or hardware without "freezing" while it waits for a response.
#include <boost/asio.hpp>

#include <atomic>

// ROS2 include
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"

// Eigen
#include <Eigen/Geometry>

#include <cmath>

/**
 * @brief The force_sensor connect foot force sensor from PhysicalAI class at FIBO 2025 by canbus.
 * @details This node is provided canbus bridge to ros2 to collect raw force data from foot force sensor and publish into WrenchStamped topic.
 */
class ForceSensor : public rclcpp::Node
{
public:
  /**
   * @brief constructor for ForceSensor class
   */
  ForceSensor();

  /**
   * @brief destructor
   */
  ~ForceSensor();

private:
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr publisher_;

  /**
   * @brief The can_listen listens to CAN BUS
   * @details The can_listener method is Called by the .async_read_some when a Message is received on the Can Socket then extract canbus data into 3 force sensor axises and calibrate.
   * @param rec_frame is can frame that get from can socket
   * @param stream    is socket stream from boost::asio
   */
  void can_listen(struct can_frame &rec_frame, boost::asio::posix::basic_stream_descriptor<> &stream);

  /**
   * @brief The Stop method is needed as the interuped handler must be configered to the asio libary.
   */
  void stop();

  /**
   * @brief
   */
  Eigen::Vector3d compute_force(double vx, double vy, double vz);

  boost::asio::io_service ios;
  boost::asio::posix::basic_stream_descriptor<> stream;
  boost::asio::signal_set signals;

  struct sockaddr_can addr;
  struct can_frame frame;
  struct can_frame rec_frame;
  struct ifreq ifr;
  uint32_t can_id;

  int natsock = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  std::string topicname;
  std::string sensor_link;

  std::atomic<double> latest_force_x{0.0f};
  std::atomic<double> latest_force_y{0.0f};
  std::atomic<double> latest_force_z{0.0f};

  Eigen::Matrix3d rotation_135_;
};

#endif // __force_sensor_HPP__