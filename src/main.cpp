#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <fstream>
#include <iomanip>
#include <string>

class PoseToTumNode : public rclcpp::Node
{
public:
  PoseToTumNode() : Node("pose_to_tum")
  {
    // Declare/get params
    output_file_ = this->declare_parameter<std::string>("output_file", "trajectory.tum");
    bool append = this->declare_parameter<bool>("append", true);

    // Open stream
    std::ios_base::openmode mode = std::ios::out;
    if (append) mode |= std::ios::app; else mode |= std::ios::trunc;
    ofs_.open(output_file_, mode);
    if (!ofs_.is_open()) {
      RCLCPP_FATAL(get_logger(), "Failed to open output file: %s", output_file_.c_str());
      rclcpp::shutdown();
      return;
    }

    // Optional header comment (ignored by TUM tools, but nice for humans)
    if (!append) {
      ofs_ << "# TUM format: timestamp tx ty tz qx qy qz qw\n";
    }

    // Subscriber
    std::string topic = this->declare_parameter<std::string>("topic", "/gt");
    auto qos = rclcpp::SensorDataQoS();  // reasonable default for stamped sensor-like data
    sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      topic, qos,
      std::bind(&PoseToTumNode::poseCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Writing poses to %s (topic: %s)", output_file_.c_str(), topic.c_str());
  }

  ~PoseToTumNode() override
  {
    if (ofs_.is_open()) ofs_.close();
  }

private:
  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    // Convert ROS time to floating seconds (TUM expects seconds since epoch or monotonic sequence)
    const rclcpp::Time t(msg->header.stamp);
    double ts = static_cast<double>(t.seconds()); // sec + nsec*1e-9

    const auto & p = msg->pose.position;
    const auto & q = msg->pose.orientation;

    // TUM: timestamp tx ty tz qx qy qz qw
    ofs_ << std::fixed << std::setprecision(9)
         << ts << " "
         << p.x << " " << p.y << " " << p.z << " "
         << q.x << " " << q.y << " " << q.z << " " << q.w << "\n";

    // Ensure data hits disk promptly (optional)
    ofs_.flush();
  }

  std::string output_file_;
  std::ofstream ofs_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PoseToTumNode>());
  rclcpp::shutdown();
  return 0;
}