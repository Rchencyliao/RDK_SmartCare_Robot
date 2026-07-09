#include <rclcpp/rclcpp.hpp>
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include <mutex>

class ClearCostMapNode : public rclcpp::Node
{
public:
    ClearCostMapNode() : Node("clear_cost_map_node")
    {
        local_client_ = this->create_client<nav2_msgs::srv::ClearEntireCostmap>(
            "local_costmap/clear_entirely_local_costmap");
        global_client_ = this->create_client<nav2_msgs::srv::ClearEntireCostmap>(
            "global_costmap/clear_entirely_global_costmap");

        RCLCPP_INFO(this->get_logger(), "Waiting for clear costmap services...");
        local_client_->wait_for_service();
        global_client_->wait_for_service();
        RCLCPP_INFO(this->get_logger(), "Clear costmap services ready.");

        timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&ClearCostMapNode::clearCallback, this));
    }

private:
    void clearCallback()
    {
        if (is_request_in_progress_) return;
        is_request_in_progress_ = true;

        auto local_request = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
        local_client_->async_send_request(local_request,
            [this](rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedFuture) {
                is_request_in_progress_ = false;
            });

        auto global_request = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
        global_client_->async_send_request(global_request);
    }

    rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr local_client_;
    rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr global_client_;
    rclcpp::TimerBase::SharedPtr timer_;
    bool is_request_in_progress_ = false;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ClearCostMapNode>());
    rclcpp::shutdown();
    return 0;
}
