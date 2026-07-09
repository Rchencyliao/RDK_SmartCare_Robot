#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include <cmath>

using namespace std::chrono_literals;

class ImuProcessor : public rclcpp::Node
{
public:
    ImuProcessor() : Node("imu_processor")
    {
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "imu_raw", 10, std::bind(&ImuProcessor::imuCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "ImuProcessor Node Started");
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        // Process IMU data (quaternion to Euler)
        if (msg->orientation.x == 0 && msg->orientation.y == 0 &&
            msg->orientation.z == 0 && msg->orientation.w == 0) {
            // Invalid quaternion
            return;
        }

        tf2::Quaternion q(
            msg->orientation.x,
            msg->orientation.y,
            msg->orientation.z,
            msg->orientation.w);

        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);

        RCLCPP_INFO(this->get_logger(), "IMU RPY: roll=%.1f, pitch=%.1f, yaw=%.1f",
                    roll * 180.0 / M_PI,
                    pitch * 180.0 / M_PI,
                    yaw * 180.0 / M_PI);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImuProcessor>());
    rclcpp::shutdown();
    return 0;
}
