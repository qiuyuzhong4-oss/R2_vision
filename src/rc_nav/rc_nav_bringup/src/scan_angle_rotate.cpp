#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <cmath>

class ScanAngleRotateNode : public rclcpp::Node
{
public:
    ScanAngleRotateNode()
        : Node("scan_angle_rotate")
    {
        this->declare_parameter<std::string>("input_scan", "/scan");
        this->declare_parameter<std::string>("output_scan", "/scan_corrected");

        const auto input_scan = this->get_parameter("input_scan").as_string();
        const auto output_scan = this->get_parameter("output_scan").as_string();

        auto qos = rclcpp::SensorDataQoS();
        pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(output_scan, qos);
        sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            input_scan, qos,
            [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
                pub_->publish(rotate_scan(msg));
            });

        RCLCPP_INFO(
            this->get_logger(),
            "Rotating LaserScan angles: %s -> %s",
            input_scan.c_str(),
            output_scan.c_str());
    }

private:
    sensor_msgs::msg::LaserScan rotate_scan(const sensor_msgs::msg::LaserScan::SharedPtr& msg) const
    {
        sensor_msgs::msg::LaserScan out = *msg;
        out.angle_min += M_PI;
        out.angle_max += M_PI;
        return out;
    }

    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ScanAngleRotateNode>());
    rclcpp::shutdown();
    return 0;
}
