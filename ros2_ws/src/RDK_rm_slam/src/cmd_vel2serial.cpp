#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include "rdk_rm_slam/msg/navigation_msg.hpp"

class CmdVel2Serial : public rclcpp::Node {
public:
    CmdVel2Serial() : Node("cmd_vel2serial") {
        sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel_nav", 10, std::bind(&CmdVel2Serial::callback, this, std::placeholders::_1));

        pub_ = this->create_publisher<rdk_rm_slam::msg::NavigationMsg>("/nav/control", 10);
    }

private:
    void callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        rdk_rm_slam::msg::NavigationMsg nav_msg;
        nav_msg.linear_velocity_x = msg->linear.x;
        nav_msg.angular_velocity_z = msg->angular.z;
        pub_->publish(nav_msg);
    }

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
    rclcpp::Publisher<rdk_rm_slam::msg::NavigationMsg>::SharedPtr pub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CmdVel2Serial>());
    rclcpp::shutdown();
    return 0;
}
