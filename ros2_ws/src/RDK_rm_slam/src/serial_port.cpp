#include <iostream>
#include <vector>
#include <cstring>
#include <atomic>
#include "rclcpp/rclcpp.hpp"
#include <serial/serial.h>
#include "rdk_rm_slam/msg/odo_msg.hpp"
#include "rdk_rm_slam/msg/navigation_msg.hpp"

#define BAUDRATE 115200

std::atomic_bool receive_thread_running;
std::atomic_bool send_thread_running;

class SerialDriverNode : public rclcpp::Node
{
public:
    SerialDriverNode(const char *nodeName) : Node(nodeName)
    {
        sub_nav = this->create_subscription<rdk_rm_slam::msg::NavigationMsg>(
            "/nav/control", 10, std::bind(&SerialDriverNode::navCallback, this, std::placeholders::_1));

        pub_odo_ = this->create_publisher<rdk_rm_slam::msg::OdoMsg>("/nav/odo", 10);

        _port_name = this->declare_parameter("port_name", "/dev/ttyUSB0");
        _baudrate = this->declare_parameter("baudrate", BAUDRATE);

        try {
            serial_port_.setPort(_port_name);
            serial_port_.setBaudrate(_baudrate);
            serial::Timeout timeout = serial::Timeout::simpleTimeout(500);
            serial_port_.setTimeout(timeout);
            serial_port_.open();
            RCLCPP_INFO(this->get_logger(), "Serial port %s opened successfully.", _port_name.c_str());
        } catch (const serial::IOException &e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open serial port %s: %s", _port_name.c_str(), e.what());
            return;
        }

        serial_port_.flush();
        receive_thread_ = std::thread(&SerialDriverNode::receiveThread, this);
        send_thread_ = std::thread(&SerialDriverNode::sendThread, this);
    }

    ~SerialDriverNode()
    {
        receive_thread_running.store(false);
        send_thread_running.store(false);
        if (receive_thread_.joinable()) receive_thread_.join();
        if (send_thread_.joinable()) send_thread_.join();
        if (serial_port_.isOpen()) serial_port_.close();
    }

private:
    void sendThread()
    {
        send_thread_running.store(true);

        while (rclcpp::ok() && send_thread_running.load()) {
            send_timeout_counter_++;
            if (send_timeout_counter_ > 200) {
                send_vx_ = 0.0f;
                send_angular_z_ = 0.0f;
            }

            // ====== 用户定制区域：发送帧格式 ======
            control_.clear();
            control_.push_back(0xA4);
            floatToHexBytes(send_vx_, control_);
            floatToHexBytes(send_angular_z_, control_);
            control_.push_back(0x2B);
            // ====== 用户定制区域结束 ======

            sendCommand();
            std::this_thread::sleep_for(std::chrono::milliseconds(10)); // 100Hz
        }
    }

    void receiveThread()
    {
        receive_thread_running.store(true);
        std::vector<uint8_t> buffer;

        while (rclcpp::ok() && receive_thread_running.load()) {
            if (serial_port_.available()) {
                uint8_t data;
                serial_port_.read(&data, 1);
                buffer.push_back(data);

                // ====== 用户定制区域：接收帧格式 ======
                const size_t EXPECTED_LEN = 14;
                if (buffer.size() >= EXPECTED_LEN && buffer[0] == 0x4A && buffer[EXPECTED_LEN - 1] == 0x2B) {
                    std::vector<uint8_t> packet(buffer.begin(), buffer.begin() + EXPECTED_LEN - 1);
                    processPacket(packet);
                    buffer.clear();
                } else if (buffer[0] != 0x4A) {
                    buffer.clear();
                } else if (buffer.size() >= EXPECTED_LEN && buffer[EXPECTED_LEN - 1] != 0x2B) {
                    buffer.clear();
                }
                // ====== 用户定制区域结束 ======
            }
        }
    }

    // ====== 用户定制区域：接收数据解析 ======
    void processPacket(const std::vector<uint8_t> &packet)
    {
        float parsed_vx, parsed_angular_z, parsed_yaw;
        uint8_t bytes[4];

        std::memcpy(bytes, &packet[1], 4);
        std::memcpy(&parsed_vx, bytes, sizeof(float));

        std::memcpy(bytes, &packet[5], 4);
        std::memcpy(&parsed_angular_z, bytes, sizeof(float));

        std::memcpy(bytes, &packet[9], 4);
        std::memcpy(&parsed_yaw, bytes, sizeof(float));

        rdk_rm_slam::msg::OdoMsg odo_msg;
        odo_msg.vx = parsed_vx;
        odo_msg.angular_z = parsed_angular_z;
        odo_msg.yaw = parsed_yaw;
        pub_odo_->publish(odo_msg);
    }
    // ====== 用户定制区域结束 ======

    void navCallback(const rdk_rm_slam::msg::NavigationMsg::SharedPtr msg)
    {
        send_timeout_counter_ = 0;
        send_vx_ = msg->linear_velocity_x;
        send_angular_z_ = msg->angular_velocity_z;
    }

    void sendCommand()
    {
        try {
            serial_port_.write(control_);
        } catch (const serial::IOException &e) {
            RCLCPP_WARN(this->get_logger(), "Failed to send serial command.");
        }
        control_.clear();
    }

    void floatToHexBytes(float input, std::vector<uint8_t> &output)
    {
        uint8_t bytes[sizeof(float)];
        std::memcpy(bytes, &input, sizeof(float));
        for (size_t i = 0; i < sizeof(float); ++i) {
            output.push_back(bytes[i]);
        }
    }

    uint16_t calculateCRC16(const std::vector<uint8_t> &data)
    {
        uint16_t crc = 0xFFFF;
        for (auto byte : data) {
            crc ^= byte;
            for (int i = 0; i < 8; i++) {
                if (crc & 0x0001) {
                    crc = (crc >> 1) ^ 0xA001;
                } else {
                    crc >>= 1;
                }
            }
        }
        return crc;
    }

    rclcpp::Subscription<rdk_rm_slam::msg::NavigationMsg>::SharedPtr sub_nav;
    rclcpp::Publisher<rdk_rm_slam::msg::OdoMsg>::SharedPtr pub_odo_;
    serial::Serial serial_port_;
    std::string _port_name;
    int _baudrate;
    std::vector<uint8_t> control_;
    std::thread receive_thread_;
    std::thread send_thread_;
    volatile long send_timeout_counter_ = 0;
    float send_vx_ = 0.0f;
    float send_angular_z_ = 0.0f;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto serial_node = std::make_shared<SerialDriverNode>("serial_driver_node");
    rclcpp::spin(serial_node);
    rclcpp::shutdown();
    return 0;
}
