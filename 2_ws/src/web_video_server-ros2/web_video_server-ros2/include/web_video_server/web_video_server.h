#ifndef WEB_VIDEO_SERVER_H_
#define WEB_VIDEO_SERVER_H_

#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <atomic>
#include <vector>
#include <string>
#include <map>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32.hpp>
#include "web_video_server/image_streamer.h"
#include "web_video_server/template_cache.h"
#include "async_web_server_cpp/http_server.hpp"
#include "async_web_server_cpp/http_request.hpp"
#include "async_web_server_cpp/http_connection.hpp"

namespace web_video_server
{

class WebVideoServer
{
public:
  WebVideoServer(rclcpp::Node::SharedPtr &nh, rclcpp::Node::SharedPtr &private_nh);
  virtual ~WebVideoServer();
  void spin();
  void setup_cleanup_inactive_streams();

  bool handle_stream(const async_web_server_cpp::HttpRequest &request,
                     async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_stream_viewer(const async_web_server_cpp::HttpRequest &request,
                            async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_snapshot(const async_web_server_cpp::HttpRequest &request,
                       async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_list_streams(const async_web_server_cpp::HttpRequest &request,
                           async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_robot_control(const async_web_server_cpp::HttpRequest &request,
                            async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_control_joystick(const async_web_server_cpp::HttpRequest &request,
                               async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_get_voltage(const async_web_server_cpp::HttpRequest &request,
                          async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_main_dashboard(const async_web_server_cpp::HttpRequest &request,
                             async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_fall_alert(const async_web_server_cpp::HttpRequest &request,
                         async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_fall_images(const async_web_server_cpp::HttpRequest &request,
                          async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_fall_image(const async_web_server_cpp::HttpRequest &request,
                         async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_delete_all_fall_images(const async_web_server_cpp::HttpRequest &request,
                                     async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_system_control(const async_web_server_cpp::HttpRequest &request,
                             async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_slam(const async_web_server_cpp::HttpRequest &request,
                   async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_slam_action(const async_web_server_cpp::HttpRequest &request,
                          async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_map_viewer(const async_web_server_cpp::HttpRequest &request,
                         async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);
  bool handle_map_image(const async_web_server_cpp::HttpRequest &request,
                        async_web_server_cpp::HttpConnectionPtr connection, const char* begin, const char* end);

  void voltageCallback(const std_msgs::msg::Float32::SharedPtr msg);

private:
  // Resolves stream type, falling back to mjpeg if compressed topic not found
  std::string resolveStreamType(const std::string& requested_type, const std::string& topic);

  void restreamFrames(double max_age);
  void cleanup_inactive_streams();
  void sync_process_status();

  rclcpp::Node::SharedPtr nh_;
  rclcpp::TimerBase::SharedPtr cleanup_timer_;
  int ros_threads_;
  double publish_rate_;
  int port_;
  std::string address_;
  std::string www_path_;
  std::string fall_images_dir_;
  boost::shared_ptr<async_web_server_cpp::HttpServer> server_;
  async_web_server_cpp::HttpRequestHandlerGroup handler_group_;

  std::vector<boost::shared_ptr<ImageStreamer> > image_subscribers_;
  std::map<std::string, boost::shared_ptr<ImageStreamerType> > stream_types_;
  boost::mutex subscriber_mutex_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr voltage_sub_;
  double current_voltage_;

  // Thread-safe: written by timer thread, read by HTTP handler thread
  std::atomic<bool> astra_running_;
  std::atomic<bool> track_people_running_;
  std::atomic<bool> robot_base_running_;

  rclcpp::TimerBase::SharedPtr node_status_timer_;

  TemplateCache template_cache_;
};

}  // namespace web_video_server

#endif  // WEB_VIDEO_SERVER_H_
