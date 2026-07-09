#include <iostream>
#include <cstring>
#include "rclcpp/rclcpp.hpp"
#include "rdk_rm_slam/msg/odo_msg.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

class OdoNode : public rclcpp::Node
{
public:
    float x = 0.0, y = 0.0, theta = 0.0;
    double last_time = 0.0;

    OdoNode(const char *nodeName) : Node(nodeName)
    {
        sub_ = this->create_subscription<rdk_rm_slam::msg::OdoMsg>(
            "/nav/odo", 10, std::bind(&OdoNode::callback, this, std::placeholders::_1));
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom_raw", 10);
        last_time = this->get_clock()->now().seconds();
    }

    void publishTransform(float x, float y, float theta)
    {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = this->get_clock()->now();
        transform.header.frame_id = "odom";
        transform.child_frame_id = "base_link";
        transform.transform.translation.x = x;
        transform.transform.translation.y = y;
        transform.transform.translation.z = 0.0;
        tf2::Quaternion quat;
        quat.setRPY(0, 0, theta);
        transform.transform.rotation = tf2::toMsg(quat);
        tf_broadcaster_->sendTransform(transform);
    }

    void publishOdometry(float vx, float angular_z, float theta)
    {
        auto odom = nav_msgs::msg::Odometry();
        odom.header.stamp = this->get_clock()->now();
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";
        odom.pose.pose.position.x = x;
        odom.pose.pose.position.y = y;
        odom.pose.pose.position.z = 0.0;
        tf2::Quaternion quat;
        quat.setRPY(0, 0, theta);
        odom.pose.pose.orientation = tf2::toMsg(quat);
        odom.twist.twist.linear.x = vx;
        odom.twist.twist.linear.y = 0.0;
        odom.twist.twist.angular.z = angular_z;
        odom_pub_->publish(odom);
    }

private:
    void callback(const rdk_rm_slam::msg::OdoMsg::SharedPtr msg)
    {
        double now = this->get_clock()->now().seconds();
        double dt = now - last_time;

        if (dt > 0.001 && dt < 0.1 && std::abs(msg->vx) < 10.0 && std::abs(msg->angular_z) < 10.0) {
            float vx = msg->vx;
            float angular_z = msg->angular_z;
            float yaw_from_imu = msg->yaw;

            // 差速运动学积分
            theta = yaw_from_imu;
            x += vx * std::cos(theta) * dt;
            y += vx * std::sin(theta) * dt;

            publishTransform(x, y, theta);
            publishOdometry(vx, angular_z, theta);
        }
        last_time = now;
    }

    rclcpp::Subscription<rdk_rm_slam::msg::OdoMsg>::SharedPtr sub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto odo_node = std::make_shared<OdoNode>("odo_node");
    while (rclcpp::ok()) {
        if (odo_node->get_clock()->now().seconds() - odo_node->last_time > 0.5) {
            odo_node->publishTransform(odo_node->x, odo_node->y, odo_node->theta);
            odo_node->publishOdometry(0.0, 0.0, odo_node->theta);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        rclcpp::spin_some(odo_node);
    }
    rclcpp::shutdown();
    return 0;
}
