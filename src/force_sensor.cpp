#include "force_sensor/force_sensor.hpp"

/**
 * @remark namespace should be foot side e.g. left/leg_1; 1 - 4 orderby front to back
 */
ForceSensor::ForceSensor() : Node("force_sensor"), stream(ios), signals(ios, SIGINT, SIGTERM)
{
  /**
   * @brief Parameters declaration.
   */
  this->declare_parameter("can_interface", "can0");
  std::string can_socket = this->get_parameter("can_interface").as_string();
  this->declare_parameter<int>("can_id", 0x127);
  can_id = this->get_parameter("can_id").as_int();
  this->declare_parameter("sensor_link", "base_link");
  sensor_link = this->get_parameter("sensor_link").as_string();

  RCLCPP_INFO_STREAM_ONCE(this->get_logger(), "can_interface: " << can_socket.c_str());
  RCLCPP_INFO_STREAM_ONCE(this->get_logger(), "can_id: " << can_id);
  topicname = "wrench";

  double radians = 135.0 * (M_PI / 180.0);
  rotation_135_ = Eigen::AngleAxisd(radians, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  publisher_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>(topicname, 10);

  strcpy(ifr.ifr_name, can_socket.c_str());
  ioctl(natsock, SIOCGIFINDEX, &ifr);

  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(natsock, (struct sockaddr *)&addr, sizeof(addr)) < 0)
  {
    RCLCPP_ERROR(this->get_logger(), "Error in socket bind");
  }

  stream.assign(natsock);

  RCLCPP_INFO_STREAM_ONCE(this->get_logger(), "Force Sensor topic: " << publisher_->get_topic_name());

  stream.async_read_some(boost::asio::buffer(&rec_frame, sizeof(rec_frame)), std::bind(&ForceSensor::can_listen, this, std::ref(rec_frame), std::ref(stream)));
  signals.async_wait(std::bind(&ForceSensor::stop, this));

  std::size_t (boost::asio::io_service::*run)() = &boost::asio::io_service::run;
  std::thread bt(std::bind(run, &ios));
  RCLCPP_DEBUG_ONCE(this->get_logger(), "Thread started");
  bt.detach();

  RCLCPP_INFO_STREAM_ONCE(this->get_logger(), "Successfullly connected to " << this->get_namespace() << "'s force sensor. via " << can_socket << ".");
  RCLCPP_INFO_STREAM_ONCE(this->get_logger(), this->get_fully_qualified_name() << "node was successfully started.");
}

ForceSensor::~ForceSensor()
{
  RCLCPP_INFO(this->get_logger(), "End of Publisher Thread. \n");
}

void ForceSensor::stop()
{
  RCLCPP_INFO(this->get_logger(), "End of Listener Thread. Please press strg+c again to stop the whole program.\n");
  ios.stop();
  signals.clear();
}

void ForceSensor::can_listen(struct can_frame &rec_frame, boost::asio::posix::basic_stream_descriptor<> &stream)
{
  if (rec_frame.can_id == can_id && rec_frame.can_dlc == 8)
  {
    uint64_t p;
    std::memcpy(&p, rec_frame.data, 8);

    auto unpack21 = [](uint64_t src, int shift) -> int32_t
    {
      uint32_t val = (src >> shift) & 0x1FFFFF;
      return (val & 0x100000) ? (int32_t)(val | 0xFFE00000) : (int32_t)val;
    };
    auto to_volt = [](int32_t raw_val) -> double
    {
      return (static_cast<double>(raw_val) * 5.0) / 8388607.0;
    };

    double vx = to_volt(unpack21(p, 0) << 3);
    double vy = to_volt(unpack21(p, 21) << 3);
    double vz = to_volt(unpack21(p, 42) << 3);
    auto force = compute_force(vx, vy, vz);

    this->latest_force_x.store(force.x(), std::memory_order_relaxed);
    this->latest_force_y.store(force.y(), std::memory_order_relaxed);
    this->latest_force_z.store(force.z(), std::memory_order_relaxed);

    auto msg = geometry_msgs::msg::WrenchStamped();
    msg.header.stamp = this->get_clock()->now();
    msg.header.frame_id = this->sensor_link;

    msg.wrench.force.x = this->latest_force_x.load(std::memory_order_relaxed);
    msg.wrench.force.y = this->latest_force_y.load(std::memory_order_relaxed);
    msg.wrench.force.z = this->latest_force_z.load(std::memory_order_relaxed);

    publisher_->publish(msg);
  }

  stream.async_read_some(boost::asio::buffer(&rec_frame, sizeof(rec_frame)),
                         std::bind(&ForceSensor::can_listen, this, std::ref(rec_frame), std::ref(stream)));
}

Eigen::Vector3d ForceSensor::compute_force(double vx, double vy, double vz)
{
  return rotation_135_ * Eigen::Vector3d(vx, vy, vz);
}

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ForceSensor>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}