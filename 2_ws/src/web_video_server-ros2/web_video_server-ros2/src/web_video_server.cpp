#include <boost/foreach.hpp>
#include <boost/lexical_cast.hpp>
#include <boost/algorithm/string/predicate.hpp>
#include <chrono>
#include <vector>
#include <tuple>
#include <sensor_msgs/image_encodings.hpp>
#include <opencv2/opencv.hpp>
#include <filesystem>
#include <random>
#include <sstream>
#include <iomanip>
#include <thread>
#include <mutex>
#include <netinet/tcp.h>

#include "web_video_server/web_video_server.h"
#include "web_video_server/ros_compressed_streamer.h"
#include "web_video_server/jpeg_streamers.h"
#include "web_video_server/png_streamers.h"
#include "web_video_server/vp8_streamer.h"
#include "web_video_server/h264_streamer.h"
#include "web_video_server/vp9_streamer.h"
#include "async_web_server_cpp/http_reply.hpp"

using namespace std::chrono_literals;
using namespace boost::placeholders;

namespace web_video_server
{

static bool __verbose;
static std::string __default_stream_type;

// ── Connection logger with re-enabled RCLCPP logging ──────────────────────
static bool ros_connection_logger(async_web_server_cpp::HttpServerRequestHandler forward,
                                  const async_web_server_cpp::HttpRequest &request,
                                  async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                  const char* end)
{
  if (__verbose)
  {
    RCLCPP_INFO(rclcpp::get_logger("web_video_server"), "Handling Request: %s", request.uri.c_str());
  }
  try
  {
    forward(request, connection, begin, end);
    return true;
  }
  catch (std::exception &e)
  {
    RCLCPP_WARN(rclcpp::get_logger("web_video_server"), "Error Handling Request: %s", e.what());
    return false;
  }
  return false;
}

// ── Helper: check if a ROS topic exists ───────────────────────────────────
static bool topicExists(rclcpp::Node::SharedPtr nh, const std::string& topic_name)
{
  auto tnat = nh->get_topic_names_and_types();
  for (auto& [name, types] : tnat)
  {
    if (types.size() > 1) continue;  // skip ambiguous topics
    if (name == topic_name || (name.size() > 1 && name[0] == '/' && name.substr(1) == topic_name))
      return true;
  }
  return false;
}

// ── Constructor ───────────────────────────────────────────────────────────
WebVideoServer::WebVideoServer(rclcpp::Node::SharedPtr &nh, rclcpp::Node::SharedPtr &private_nh) :
    nh_(nh), handler_group_(
        async_web_server_cpp::HttpReply::stock_reply(async_web_server_cpp::HttpReply::not_found))
{
  rclcpp::Parameter parameter;

  // ── Parameters ────────────────────────────────────────────────────────
  if (private_nh->get_parameter("port", parameter)) {
    port_ = parameter.as_int();
  } else if (nh_->get_parameter("port", parameter)) {
    port_ = parameter.as_int();
  } else {
    port_ = 8080;
  }

  __verbose = private_nh->get_parameter("verbose", parameter) ? parameter.as_bool() : true;

  address_ = private_nh->get_parameter("address", parameter)
                 ? parameter.as_string()
                 : "0.0.0.0";

  int server_threads = private_nh->get_parameter("server_threads", parameter)
                           ? parameter.as_int()
                           : 4;

  ros_threads_ = private_nh->get_parameter("ros_threads", parameter)
                     ? parameter.as_int()
                     : 2;

  publish_rate_ = private_nh->get_parameter("publish_rate", parameter)
                      ? parameter.as_double()
                      : 5.0;

  __default_stream_type = private_nh->get_parameter("default_stream_type", parameter)
                              ? parameter.as_string()
                              : "mjpeg";

  www_path_ = private_nh->get_parameter("www_path", parameter)
                  ? parameter.as_string()
                  : "www";

  fall_images_dir_ = private_nh->get_parameter("fall_images_dir", parameter)
                         ? parameter.as_string()
                         : "/home/sunrise/fall_images";

  // ── Load HTML templates ────────────────────────────────────────────────
  template_cache_.load(www_path_);

  // ── Register stream types ──────────────────────────────────────────────
  stream_types_["mjpeg"]          = boost::shared_ptr<MjpegStreamerType>(new MjpegStreamerType());
  stream_types_["png"]            = boost::shared_ptr<PngStreamerType>(new PngStreamerType());
  stream_types_["ros_compressed"] = boost::shared_ptr<RosCompressedStreamerType>(new RosCompressedStreamerType());
  stream_types_["vp8"]            = boost::shared_ptr<Vp8StreamerType>(new Vp8StreamerType());
  stream_types_["h264"]           = boost::shared_ptr<H264StreamerType>(new H264StreamerType());
  stream_types_["vp9"]            = boost::shared_ptr<Vp9StreamerType>(new Vp9StreamerType());

  // ── Route handlers ─────────────────────────────────────────────────────
  handler_group_.addHandlerForPath("/", boost::bind(&WebVideoServer::handle_main_dashboard, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/stream", boost::bind(&WebVideoServer::handle_stream, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/stream_viewer", boost::bind(&WebVideoServer::handle_stream_viewer, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/snapshot", boost::bind(&WebVideoServer::handle_snapshot, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/robot_control", boost::bind(&WebVideoServer::handle_robot_control, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/control_joystick", boost::bind(&WebVideoServer::handle_control_joystick, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/get_voltage", boost::bind(&WebVideoServer::handle_get_voltage, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/fall_alert", boost::bind(&WebVideoServer::handle_fall_alert, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/fall_images", boost::bind(&WebVideoServer::handle_fall_images, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/fall_image/.*", boost::bind(&WebVideoServer::handle_fall_image, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/delete_all_fall_images", boost::bind(&WebVideoServer::handle_delete_all_fall_images, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/system_control", boost::bind(&WebVideoServer::handle_system_control, this, _1, _2, _3, _4));
  handler_group_.addHandlerForPath("/slam", boost::bind(&WebVideoServer::handle_slam, this, _1, _2, _3, _4));
    handler_group_.addHandlerForPath("/slam_action", boost::bind(&WebVideoServer::handle_slam_action, this, _1, _2, _3, _4));
    handler_group_.addHandlerForPath("/map_viewer", boost::bind(&WebVideoServer::handle_map_viewer, this, _1, _2, _3, _4));
    handler_group_.addHandlerForPath("/map_image/.*", boost::bind(&WebVideoServer::handle_map_image, this, _1, _2, _3, _4));

  // ── Publishers & Subscribers ───────────────────────────────────────────
  cmd_vel_publisher_ = nh_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  voltage_sub_ = nh_->create_subscription<std_msgs::msg::Float32>(
      "/PowerVoltage", 10, [this](const std_msgs::msg::Float32::SharedPtr msg) { voltageCallback(msg); });
  current_voltage_ = 0.0;

  // ── Initialize atomic flags ────────────────────────────────────────────
  astra_running_ = false;
  track_people_running_ = false;
  robot_base_running_ = false;

  // ── System status polling ──────────────────────────────────────────────
  node_status_timer_ = nh_->create_wall_timer(10000ms, [this]() { sync_process_status(); });
  sync_process_status();

  // ── Start HTTP server ──────────────────────────────────────────────────
  try
  {
    server_.reset(
        new async_web_server_cpp::HttpServer(address_, boost::lexical_cast<std::string>(port_),
                                             boost::bind(ros_connection_logger, handler_group_, _1, _2, _3, _4),
                                             server_threads));
  }
  catch (boost::exception& e)
  {
    RCLCPP_ERROR(nh_->get_logger(), "Exception when creating the web server! %s:%d", address_.c_str(), port_);
    throw;
  }
}

WebVideoServer::~WebVideoServer() = default;

// ── Public API ────────────────────────────────────────────────────────────

void WebVideoServer::setup_cleanup_inactive_streams()
{
  cleanup_timer_ = nh_->create_wall_timer(500ms, [this]() { cleanup_inactive_streams(); });
}

void WebVideoServer::spin()
{
  server_->run();
  RCLCPP_INFO(nh_->get_logger(), "Waiting for connections on %s:%d", address_.c_str(), port_);
  rclcpp::executors::MultiThreadedExecutor spinner(rclcpp::ExecutorOptions(), ros_threads_);
  spinner.add_node(nh_);
  if (publish_rate_ > 0)
  {
    nh_->create_wall_timer(1s / publish_rate_, [this]() { restreamFrames(1.0 / publish_rate_); });
  }
  spinner.spin();
  server_->stop();
}

// ── Stream type resolution (shared by stream & stream_viewer) ─────────────

std::string WebVideoServer::resolveStreamType(const std::string& requested_type, const std::string& topic)
{
  if (requested_type != "ros_compressed") return requested_type;

  std::string compressed_topic = topic + "/compressed";
  if (topicExists(nh_, compressed_topic)) return requested_type;

  RCLCPP_WARN(nh_->get_logger(),
              "Could not find compressed image topic for %s, falling back to mjpeg", topic.c_str());
  return "mjpeg";
}

// ── Frame restream & cleanup ──────────────────────────────────────────────

void WebVideoServer::restreamFrames(double max_age)
{
  boost::mutex::scoped_lock lock(subscriber_mutex_);
  for (auto& streamer : image_subscribers_)
    streamer->restreamFrame(max_age);
}

void WebVideoServer::cleanup_inactive_streams()
{
  boost::mutex::scoped_lock lock(subscriber_mutex_, boost::try_to_lock);
  if (!lock) return;

  auto new_end = std::partition(image_subscribers_.begin(), image_subscribers_.end(),
                                [](const boost::shared_ptr<ImageStreamer>& s) { return !s->isInactive(); });

  if (__verbose)
  {
    for (auto itr = new_end; itr != image_subscribers_.end(); ++itr)
      RCLCPP_INFO(nh_->get_logger(), "Removed Stream: %s", (*itr)->getTopic().c_str());
  }
  image_subscribers_.erase(new_end, image_subscribers_.end());
}

// ── Stream handlers ───────────────────────────────────────────────────────

bool WebVideoServer::handle_stream(const async_web_server_cpp::HttpRequest &request,
                                   async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                   const char* end)
{
  std::string type = request.get_query_param_value_or_default("type", __default_stream_type);
  std::string topic = request.get_query_param_value_or_default("topic", "");
  type = resolveStreamType(type, topic);

  if (stream_types_.find(type) == stream_types_.end())
  {
    async_web_server_cpp::HttpReply::stock_reply(async_web_server_cpp::HttpReply::not_found)(
        request, connection, begin, end);
    return true;
  }

  auto streamer = stream_types_[type]->create_streamer(request, connection, nh_);
  streamer->start();
  boost::mutex::scoped_lock lock(subscriber_mutex_);
  // Enable TCP keepalive to quickly detect dead mobile client connections
  try {
    boost::asio::ip::tcp::socket& sock = connection->socket();
    sock.set_option(boost::asio::socket_base::keep_alive(true));
    sock.set_option(boost::asio::ip::tcp::no_delay(true));
    int fd = sock.native_handle();
    int idle = 10;
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    int intvl = 3;
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
    int cnt = 3;
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
  } catch (...) { /* best-effort */ }
  image_subscribers_.push_back(streamer);
  return true;
}

bool WebVideoServer::handle_snapshot(const async_web_server_cpp::HttpRequest &request,
                                     async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                     const char* end)
{
  auto streamer = boost::shared_ptr<JpegSnapshotStreamer>(new JpegSnapshotStreamer(request, connection, nh_));
  streamer->start();
  boost::mutex::scoped_lock lock(subscriber_mutex_);
  image_subscribers_.push_back(streamer);
  return true;
}

bool WebVideoServer::handle_stream_viewer(const async_web_server_cpp::HttpRequest &request,
                                          async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                          const char* end)
{
  std::string type = request.get_query_param_value_or_default("type", __default_stream_type);
  std::string topic = request.get_query_param_value_or_default("topic", "");
  type = resolveStreamType(type, topic);

  if (stream_types_.find(type) == stream_types_.end())
  {
    async_web_server_cpp::HttpReply::stock_reply(async_web_server_cpp::HttpReply::not_found)(
        request, connection, begin, end);
    return true;
  }

  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "text/html;")
      .write(connection);

  std::string viewer_html = stream_types_[type]->create_viewer(request);
  std::string page = template_cache_.render("stream_viewer", {
      {"title", topic},
      {"viewer", viewer_html}
  });

  connection->write(page);
  return true;
}

// ── Robot control page (uses HTML template) ─────────────────────────────
// ── Dashboard (uses embedded HTML template) ────────────────────────────

bool WebVideoServer::handle_main_dashboard(const async_web_server_cpp::HttpRequest &request,
                                           async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                           const char* end)
{
  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "text/html;")
      .write(connection);

  std::string page = template_cache_.render("dashboard");
  connection->write(page);
  return true;
}

// ── List streams (dynamic HTML, no template) ────────────────────────────

bool WebVideoServer::handle_list_streams(const async_web_server_cpp::HttpRequest &request,
                                         async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                         const char* end)
{
  std::vector<std::string> image_topics, camera_info_topics;
  auto tnat = nh_->get_topic_names_and_types();
  for (auto& [topic_name, topic_types] : tnat)
  {
    if (topic_types.size() > 1) continue;
    const auto& topic_type = topic_types[0];
    if (topic_type == "sensor_msgs/msg/Image")
      image_topics.push_back(topic_name);
    else if (topic_type == "sensor_msgs/msg/CameraInfo")
      camera_info_topics.push_back(topic_name);
  }

  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Cache-Control", "no-cache, no-store, must-revalidate, pre-check=0, post-check=0, max-age=0")
      .header("Pragma", "no-cache")
      .header("Content-type", "text/html;")
      .write(connection);

  connection->write("<html><head><title>ROS Image Topic List</title></head>"
                    "<body><h1>Available ROS Image Topics:</h1><ul>");

  BOOST_FOREACH(std::string & camera_info_topic, camera_info_topics)
  {
    if (!boost::algorithm::ends_with(camera_info_topic, "/camera_info")) continue;
    std::string base_topic = camera_info_topic.substr(0, camera_info_topic.size() - strlen("camera_info"));
    connection->write("<li>" + base_topic + "<ul>");
    for (auto itr = image_topics.begin(); itr != image_topics.end();)
    {
      if (boost::starts_with(*itr, base_topic))
      {
        connection->write("<li><a href=\"/stream_viewer?topic=" + *itr + "\">" +
                          itr->substr(base_topic.size()) + "</a> "
                          "(<a href=\"/snapshot?topic=" + *itr + "\">Snapshot</a>)</li>");
        itr = image_topics.erase(itr);
      }
      else { ++itr; }
    }
    connection->write("</ul></li>");
  }

  connection->write("<ul>");
  for (auto itr = image_topics.begin(); itr != image_topics.end();)
  {
    connection->write("<li><a href=\"/stream_viewer?topic=" + *itr + "\">" + *itr + "</a> "
                      "(<a href=\"/snapshot?topic=" + *itr + "\">Snapshot</a>)</li>");
    itr = image_topics.erase(itr);
  }
  connection->write("</ul></ul></body></html>");
  return true;
}


bool WebVideoServer::handle_robot_control(const async_web_server_cpp::HttpRequest &request,
                                          async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                          const char* end)
{
  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "text/html;")
      .write(connection);

  std::string page = template_cache_.render("robot_control");
  connection->write(page);

  return true;
}

bool WebVideoServer::handle_slam(const async_web_server_cpp::HttpRequest &request,
                                 async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                 const char* end)
{
  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "text/html;")
      .write(connection);

  std::string page = template_cache_.render("slam");
  connection->write(page);

  return true;
}

bool WebVideoServer::handle_map_viewer(const async_web_server_cpp::HttpRequest &request,
                                       async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                       const char* end)
{
  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "text/html;")
      .write(connection);

  std::stringstream cards;
  std::vector<std::string> map_files;

  try
  {
    std::filesystem::path map_dir = "/home/sunrise/maps";
    if (!std::filesystem::exists(map_dir)) {
      std::filesystem::create_directories(map_dir);
    }

    for (const auto& entry : std::filesystem::directory_iterator(map_dir))
    {
      if (entry.is_regular_file())
      {
        std::string filename = entry.path().filename().string();
        if (filename.size() > 4 &&
            filename.substr(filename.find_last_of(".") + 1) == "pgm")
        {
          map_files.push_back(filename);
        }
      }
    }
    std::sort(map_files.begin(), map_files.end(), std::greater<std::string>());

    if (!map_files.empty())
    {
      for (const auto& filename : map_files)
      {
        std::string map_name = filename.substr(0, filename.find_last_of("."));
        cards << "<div class=\"image-card\" onclick=\"openModal('/map_image/" << filename << "', '" << map_name << "')\">"
              << "<div class=\"image-container\">"
              << "<img src=\"/map_image/" << filename << "\" alt=\"Map Image\" style=\"cursor: pointer;\">"
              << "</div>"
              << "<div class=\"image-info\">"
              << "<h3>" << map_name << "</h3>"
              << "<p>SLAM map saved on disk</p>"
              << "</div></div>";
      }
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(nh_->get_logger(), "Error reading map files: %s", e.what());
  }

  std::string no_maps_html =
      "<div class=\"no-images\">"
      "<h3>No maps found</h3>"
      "<p>Use SLAM to create and save maps.</p>"
      "</div>";

  std::string page = template_cache_.render("map_viewer", {
      {"map_cards", map_files.empty() ? no_maps_html : cards.str()}
  });

  connection->write(page);
  return true;
}

bool WebVideoServer::handle_slam_action(const async_web_server_cpp::HttpRequest &request,
                                        async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                        const char* end)
{
  std::string action = request.get_query_param_value_or_default("action", "");

  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "application/json")
      .write(connection);

  if (action == "start") {
    const char* cmd = "nohup /home/sunrise/rdk_slam.sh >/tmp/rdk_slam.log 2>&1 &";
    pid_t child = fork();
    if (child == 0) {
      int fd = open("/dev/null", O_RDONLY);
      if (fd >= 0) { dup2(fd, STDIN_FILENO); close(fd); }
      execl("/bin/bash", "bash", "-c", cmd, (char*)nullptr);
      _exit(1);
    }
    RCLCPP_INFO(nh_->get_logger(), "Started SLAM mapping via rdk_slam.sh");
    connection->write("{\"status\":\"success\",\"message\":\"SLAM mapping started\"}");
  }
  else if (action == "save") {
    const char* cmd = "/home/sunrise/save_map.sh";
    int result = system(cmd);
    if (result == 0) {
      RCLCPP_INFO(nh_->get_logger(), "Saved map via save_map.sh");
      connection->write("{\"status\":\"success\",\"message\":\"Map saved successfully\"}");
    } else {
      RCLCPP_ERROR(nh_->get_logger(), "Failed to save map: %d", result);
      connection->write("{\"status\":\"error\",\"message\":\"Failed to save map\"}");
    }
  }
  else if (action == "stop") {
    const char* cmd = "/home/sunrise/stop_slam.sh";
    int result = system(cmd);
    if (result == 0) {
      RCLCPP_INFO(nh_->get_logger(), "Stopped SLAM mapping via stop_slam.sh");
      connection->write("{\"status\":\"success\",\"message\":\"SLAM mapping stopped\"}");
    } else {
      RCLCPP_ERROR(nh_->get_logger(), "Failed to stop SLAM: %d", result);
      connection->write("{\"status\":\"error\",\"message\":\"Failed to stop SLAM\"}");
    }
  }
  else {
    connection->write("{\"status\":\"error\",\"message\":\"Invalid action parameter\"}");
  }

  return true;
}

bool WebVideoServer::handle_map_image(const async_web_server_cpp::HttpRequest &request,
                                      async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                      const char* end)
{
  std::string path = request.uri;
  size_t pos = path.find("/map_image/");
  if (pos == std::string::npos)
  {
    async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::not_found).write(connection);
    return true;
  }

  std::string filename = path.substr(pos + 11);
  std::string image_path = "/home/sunrise/maps/" + filename;

  if (!std::filesystem::exists(image_path) || !std::filesystem::is_regular_file(image_path))
  {
    async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::not_found).write(connection);
    return true;
  }

  cv::Mat img = cv::imread(image_path, cv::IMREAD_GRAYSCALE);
  if (img.empty())
  {
    async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::internal_server_error).write(connection);
    return true;
  }

  std::vector<uchar> png_buffer;
  cv::imencode(".png", img, png_buffer);

  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "image/png")
      .header("Content-length", std::to_string(png_buffer.size()))
      .write(connection);

  std::string image_data(png_buffer.begin(), png_buffer.end());
  connection->write(image_data);
  return true;
}

// ── Joystick control ────────────────────────────────────────────────────

bool WebVideoServer::handle_control_joystick(const async_web_server_cpp::HttpRequest &request,
                                             async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                             const char* end)
{
  try
  {
    std::string linear_str = request.get_query_param_value_or_default("linear", "0.0");
    std::string angular_z_str = request.get_query_param_value_or_default("angular_z", "0.0");
    double linear = std::stod(linear_str);
    double angular_z = std::stod(angular_z_str);

    auto twist = std::make_shared<geometry_msgs::msg::Twist>();
    twist->linear.x = linear;
    twist->linear.y = 0.0;
    twist->linear.z = 0.0;
    twist->angular.x = 0.0;
    twist->angular.y = 0.0;
    twist->angular.z = angular_z;

    cmd_vel_publisher_->publish(*twist);

    async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
        .header("Connection", "close")
        .header("Server", "web_video_server")
        .header("Content-type", "text/plain;")
        .write(connection);
    connection->write("Command sent: linear=" + linear_str + ", angular_z=" + angular_z_str);

    RCLCPP_INFO(nh_->get_logger(), "Control command: linear=%.2f, angular_z=%.2f", linear, angular_z);
  }
  catch (const std::exception &e)
  {
    RCLCPP_ERROR(nh_->get_logger(), "Error handling control command: %s", e.what());
    async_web_server_cpp::HttpReply::stock_reply(async_web_server_cpp::HttpReply::internal_server_error)(
        request, connection, begin, end);
  }
  return true;
}

// ── Voltage ─────────────────────────────────────────────────────────────

void WebVideoServer::voltageCallback(const std_msgs::msg::Float32::SharedPtr msg)
{
  current_voltage_ = msg->data;
}

bool WebVideoServer::handle_get_voltage(const async_web_server_cpp::HttpRequest &request,
                                        async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                        const char* end)
{
  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "application/json;")
      .header("Access-Control-Allow-Origin", "*")
      .write(connection);

  std::stringstream ss;
  ss << "{\"voltage\": " << current_voltage_ << "}";
  connection->write(ss.str());
  return true;
}

// ── Fall alert (JSON endpoint) ──────────────────────────────────────────

bool WebVideoServer::handle_fall_alert(const async_web_server_cpp::HttpRequest &request,
                                       async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                       const char* end)
{
  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "application/json;")
      .write(connection);

  std::string json_data(begin, end);
  RCLCPP_INFO(nh_->get_logger(), "Received fall alert: %s", json_data.c_str());
  connection->write("{\"status\": \"success\", \"message\": \"Fall alert received\"}");
  return true;
}

// ── Fall images gallery (uses HTML template) ────────────────────────────

bool WebVideoServer::handle_fall_images(const async_web_server_cpp::HttpRequest &request,
                                        async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                        const char* end)
{
  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "text/html;")
      .write(connection);

  // Build image cards HTML dynamically
  std::stringstream cards;
  std::vector<std::string> image_files;

  try
  {
    for (const auto& entry : std::filesystem::directory_iterator(fall_images_dir_))
    {
      if (entry.is_regular_file())
      {
        std::string filename = entry.path().filename().string();
        if (filename.size() > 4 &&
            filename.substr(filename.find_last_of(".") + 1) == "jpg")
        {
          image_files.push_back(filename);
        }
      }
    }
    std::sort(image_files.begin(), image_files.end(), std::greater<std::string>());

    if (!image_files.empty())
    {
      for (const auto& filename : image_files)
      {
        cards << "<div class=\"image-card\">"
              << "<div class=\"image-container\">"
              << "<img src=\"/fall_image/" << filename << "\" alt=\"Fall Detection Image\">"
              << "</div>"
              << "<div class=\"image-info\">"
              << "<h3>" << filename << "</h3>"
              << "<p>Fall detection image captured by the system</p>"
              << "</div></div>";
      }
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(nh_->get_logger(), "Error reading fall images: %s", e.what());
  }

  std::string no_images_html =
      "<div class=\"no-images\">"
      "<h3>No fall detection images found</h3>"
      "<p>When a fall is detected, images will be saved here.</p>"
      "</div>";

  std::string page = template_cache_.render("fall_images", {
      {"image_cards", image_files.empty() ? no_images_html : cards.str()}
  });

  connection->write(page);

  return true;
}
// ── Serve single fall image ─────────────────────────────────────────────

bool WebVideoServer::handle_fall_image(const async_web_server_cpp::HttpRequest &request,
                                       async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                       const char* end)
{
  std::string path = request.uri;
  size_t pos = path.find("/fall_image/");
  if (pos == std::string::npos)
  {
    async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::not_found).write(connection);
    return true;
  }

  std::string filename = path.substr(pos + 12);
  std::string image_path = fall_images_dir_ + "/" + filename;

  if (!std::filesystem::exists(image_path) || !std::filesystem::is_regular_file(image_path))
  {
    async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::not_found).write(connection);
    return true;
  }

  std::ifstream file(image_path, std::ios::binary);
  if (!file)
  {
    async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::internal_server_error).write(connection);
    return true;
  }

  std::vector<char> buffer((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());

  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "image/jpeg")
      .header("Content-length", std::to_string(buffer.size()))
      .write(connection);

  std::string image_data(buffer.begin(), buffer.end());
  connection->write(image_data);
  return true;
}

// ── Delete all fall images ──────────────────────────────────────────────

bool WebVideoServer::handle_delete_all_fall_images(const async_web_server_cpp::HttpRequest &request,
                                                   async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                                   const char* end)
{
  if (request.method != "POST")
  {
    async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::not_found).write(connection);
    return true;
  }

  int deleted_count = 0, error_count = 0;

  try
  {
    for (const auto& entry : std::filesystem::directory_iterator(fall_images_dir_))
    {
      if (!entry.is_regular_file()) continue;
      std::string filename = entry.path().filename().string();
      std::string ext = filename.substr(filename.find_last_of(".") + 1);
      if (ext == "jpg" || ext == "jpeg" || ext == "png")
      {
        if (std::filesystem::remove(entry.path()))
          ++deleted_count;
        else
          ++error_count;
      }
    }

    RCLCPP_INFO(nh_->get_logger(), "Deleted %d fall detection images, %d errors", deleted_count, error_count);

    async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
        .header("Content-type", "application/json")
        .write(connection);

    connection->write("{\"status\":\"success\",\"deleted_count\":" +
                      std::to_string(deleted_count) + ",\"error_count\":" +
                      std::to_string(error_count) + "}");
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(nh_->get_logger(), "Error deleting fall images: %s", e.what());
    async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
        .header("Content-type", "application/json")
        .write(connection);
    connection->write("{\"status\":\"error\",\"message\":\"" + std::string(e.what()) + "\"}");
  }
  return true;
}

// ── System control ──────────────────────────────────────────────────────

bool WebVideoServer::handle_system_control(const async_web_server_cpp::HttpRequest &request,
                                           async_web_server_cpp::HttpConnectionPtr connection, const char* begin,
                                           const char* end)
{
  std::string action = request.get_query_param_value_or_default("action", "");
  std::string target = request.get_query_param_value_or_default("target", "");

  async_web_server_cpp::HttpReply::builder(async_web_server_cpp::HttpReply::ok)
      .header("Connection", "close")
      .header("Server", "web_video_server")
      .header("Content-type", "application/json")
      .write(connection);

  if (target.empty())
  {
    connection->write("{\"status\":\"error\",\"message\":\"Missing target parameter\"}");
    return true;
  }

  // Status query — read atomic flags
  if (target == "all_status")
  {
    sync_process_status();
    std::stringstream ss;
    ss << "{\"status\":\"success\""
       << ",\"astra_running\":" << (astra_running_.load() ? "true" : "false")
       << ",\"track_people_running\":" << (track_people_running_.load() ? "true" : "false")
       << ",\"robot_base_running\":" << (robot_base_running_.load() ? "true" : "false")
       << "}";
    connection->write(ss.str());
    return true;
  }

  bool enable = (action == "start");
  const char* kill_name = nullptr;

  if (target == "astra")
  {
    kill_name = "astra_camera_node";
    if (enable)
    {
      const char* cmd = "nohup bash -c 'source /opt/ros/humble/setup.bash && "
          "source /home/sunrise/project/2_ws/install/setup.bash && "
          "ros2 launch astra_camera astra_pro.launch.xml' "
          ">/tmp/astra.log 2>&1 &";
      pid_t child = fork();
      if (child == 0) {
        int fd = open("/dev/null", O_RDONLY);
        if (fd >= 0) { dup2(fd, STDIN_FILENO); close(fd); }
        execl("/bin/bash", "bash", "-c", cmd, (char*)nullptr);
        _exit(1);
      }
      astra_running_ = true;
      RCLCPP_INFO(nh_->get_logger(), "Started astra_camera");
    }
    else
    {
      std::string k = std::string("pkill -f ") + kill_name;
      std::ignore = system(k.c_str());
      astra_running_ = false;
      RCLCPP_INFO(nh_->get_logger(), "Stopped astra_camera");
    }
  }
  else if (target == "track_people")
  {
    kill_name = "track_people_node";
    if (enable)
    {
      const char* cmd = "nohup bash -c 'source /opt/ros/humble/setup.bash && "
          "source /home/sunrise/project/2_ws/install/setup.bash && "
          "ros2 run track_people track_people_node' "
          ">/tmp/track_people.log 2>&1 &";
      pid_t child = fork();
      if (child == 0) {
        int fd = open("/dev/null", O_RDONLY);
        if (fd >= 0) { dup2(fd, STDIN_FILENO); close(fd); }
        execl("/bin/bash", "bash", "-c", cmd, (char*)nullptr);
        _exit(1);
      }
      track_people_running_ = true;
      RCLCPP_INFO(nh_->get_logger(), "Started track_people");
    }
    else
    {
      std::string k = std::string("pkill -f ") + kill_name;
      std::ignore = system(k.c_str());
      track_people_running_ = false;
      RCLCPP_INFO(nh_->get_logger(), "Stopped track_people");
    }
  }
  else if (target == "robot_base")
  {
    kill_name = "wheeltec_robot";
    if (enable)
    {
      const char* cmd = "nohup bash -c 'source /opt/ros/humble/setup.bash && "
          "source /home/sunrise/project/2_ws/install/setup.bash && "
          "ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py' "
          ">/tmp/wheeltec.log 2>&1 &";
      pid_t child = fork();
      if (child == 0) {
        int fd = open("/dev/null", O_RDONLY);
        if (fd >= 0) { dup2(fd, STDIN_FILENO); close(fd); }
        execl("/bin/bash", "bash", "-c", cmd, (char*)nullptr);
        _exit(1);
      }
      robot_base_running_ = true;
      RCLCPP_INFO(nh_->get_logger(), "Started wheeltec_robot");
    }
    else
    {
      std::string k = std::string("pkill -f ") + kill_name;
      std::ignore = system(k.c_str());
      robot_base_running_ = false;
      RCLCPP_INFO(nh_->get_logger(), "Stopped wheeltec_robot");
    }
  }
  else
  {
    connection->write("{\"status\":\"error\",\"message\":\"Unknown target: " + target + "\"}");
    return true;
  }

  bool running;
  if (target == "astra") running = astra_running_;
  else if (target == "track_people") running = track_people_running_;
  else running = robot_base_running_;

  connection->write("{\"status\":\"success\",\"target\":\"" + target + "\",\"running\":" +
                    std::string(running ? "true" : "false") + "}");
  return true;
}

// ── Process status sync ─────────────────────────────────────────────────

void WebVideoServer::sync_process_status()
{
  FILE* f = popen("pgrep -fl 'astra_camera_node|track_people_node|wheeltec_robot' 2>/dev/null", "r");
  if (!f) return;

  bool astra = false, track = false, base = false;

  char line[512];
  while (fgets(line, sizeof(line), f))
  {
    if (strstr(line, "astra_camera"))   astra = true;
    if (strstr(line, "track_people"))   track = true;
    if (strstr(line, "wheeltec_robot")) base = true;
  }
  pclose(f);

  astra_running_ = astra;
  track_people_running_ = track;
  robot_base_running_ = base;
}

}  // namespace web_video_server

// ── Main ──────────────────────────────────────────────────────────────────

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto nh = std::make_shared<rclcpp::Node>("web_video_server");
  auto private_nh = std::make_shared<rclcpp::Node>("_web_video_server");

  web_video_server::WebVideoServer server(nh, private_nh);
  server.setup_cleanup_inactive_streams();
  server.spin();

  rclcpp::shutdown();
  return 0;
}
