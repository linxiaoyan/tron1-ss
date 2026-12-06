// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#include <velocity_smoother_ema/velocity_smoother_ema.hpp>
#include <iostream>
#include <cmath>
#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include <chrono>
#include <websocketpp/client.hpp>
#include <websocketpp/config/asio.hpp> 
#include <nlohmann/json.hpp>
#include <boost/uuid/uuid.hpp>
#include <boost/uuid/uuid_generators.hpp>
#include <boost/uuid/uuid_io.hpp>

using json = nlohmann::json;
using websocketpp::client;
using websocketpp::connection_hdl;

// Replace this ACCID value with your robot's actual serial number (SN)
static const std::string ACCID = "WF_TRON1A_301";

// WebSocket client instance
static client<websocketpp::config::asio> ws_client;

// Atomic flag for graceful exit
static std::atomic<bool> should_exit(false);

// WebSocket 连接状态标志与发送互斥锁（防止未建连时发送崩溃以及多线程并发发送冲突）
static std::atomic<bool> ws_connected(false);
static std::mutex ws_send_mutex;

// Connection handle for sending messages
static connection_hdl current_hdl;

// Generate dynamic GUID
static std::string generate_guid() {
    boost::uuids::random_generator gen;
    boost::uuids::uuid u = gen();
    return boost::uuids::to_string(u);
}

// Send WebSocket request with title and data
static void send_request(const std::string& title, const json& data = json::object()) {
    if (!ws_connected.load()) {
        return;
    }

    json message;
    
    // Adding necessary fields to the message
    message["accid"] = ACCID;
    message["title"] = title;
    message["timestamp"] = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::system_clock::now().time_since_epoch()).count();
    message["guid"] = generate_guid();
    message["data"] = data;

    std::string message_str = message.dump();
    
    // 加锁安全发送，避免 twist_callback 与 scan_callback 多线程同时调用 ws_client.send
    try {
        std::lock_guard<std::mutex> lock(ws_send_mutex);
        ws_client.send(current_hdl, message_str, websocketpp::frame::opcode::text);
    } catch (const websocketpp::exception& e) {
        ROS_WARN_THROTTLE(2.0, "[WebSocket] send_request failed: %s", e.what());
    }
}

// Handle user commands
static void handle_commands() {
    while (!should_exit) {
        std::string command;
        std::cout << "Enter command ('stand', 'walk', 'twist', 'sit', 'stair', 'stop', 'imu') or 'exit' to quit:" << std::endl;
        std::getline(std::cin, command);  // Read user input

        if (command == "exit") {
            should_exit = true;  // Exit flag to stop the loop
            break;
        } else if (command == "stand") {
            send_request("request_stand_mode");  // Send stand mode request
        } else if (command == "walk") {
            send_request("request_walk_mode");  // Send walk mode request
        } else if (command == "twist") {
            float x, y, z;
            std::cout << "Enter x, y, z values:" << std::endl;
            std::cin >> x >> y >> z;  // Get twist values from user
            send_request("request_twist", {{"x", x}, {"y", y}, {"z", z}});
        } else if (command == "sit") {
            send_request("request_sitdown");  // Send sit down request
        } else if (command == "stair") {
            bool enable;
            std::cout << "Enable stair mode (true/false):" << std::endl;
            std::cin >> enable;  // Get stair mode enable flag from user
            send_request("request_stair_mode", {{"enable", enable}});
        } else if (command == "stop") {
            send_request("request_emgy_stop");  // Send emergency stop request
        } else if (command == "imu") {
            std::string enable;
            std::cout << "Enable IMU (true/false):" << std::endl;
            std::cin >> enable;  // Get IMU enable flag from user
            send_request("request_enable_imu", {{"enable", enable == "true" ? true : false}});
        }
    }
}

// WebSocket open callback
static void on_open(connection_hdl hdl) {
    std::cout << "Connected!" << std::endl;
    
    // Save connection handle for sending messages later
    {
        std::lock_guard<std::mutex> lock(ws_send_mutex);
        current_hdl = hdl;
    }
    ws_connected.store(true);

    // Start handling commands in a separate thread
    // std::thread(handle_commands).detach();
}

// WebSocket message callback
static void on_message(connection_hdl hdl, client<websocketpp::config::asio>::message_ptr msg) {
    //std::cout << "Received: " << msg->get_payload() << std::endl;  // Print received message
}

// WebSocket close callback
static void on_close(connection_hdl hdl) {
    ws_connected.store(false);
    std::cout << "Connection closed." << std::endl;
}

// Close WebSocket connection
static void close_connection(connection_hdl hdl) {
    ws_client.close(hdl, websocketpp::close::status::normal, "Normal closure");  // Close connection normally
}

VelocitySmootherEma::VelocitySmootherEma(ros::NodeHandle* nh):nh_(*nh)
{
    nh_.param<double>("/alpha_v", alpha_v, 0.4);
    nh_.param<double>("/alpha_w", alpha_w, 0.4);
    nh_.param<std::string>("/raw_cmd_topic", raw_cmd_topic, "raw_cmd_vel");
    nh_.param<std::string>("/cmd_topic", cmd_topic, "cmd_vel");
    nh_.param<double>("/cmd_rate", cmd_rate, 30.0);
    nh_.param<bool>("/enable_ema_to_robot", enable_ema_to_robot_, false);

    // 加载前向矩形安全框停障参数（有障碍只停不绕，障碍移开自动恢复）
    nh_.param<bool>("/obstacle_stop_enable", obstacle_stop_enable_, true);
    nh_.param<std::string>("/scan_topic", scan_topic_, "/scan");
    nh_.param<double>("/stop_min_x", stop_min_x_, 0.15);
    nh_.param<double>("/stop_max_x", stop_max_x_, 0.85);
    nh_.param<double>("/stop_half_width_y", stop_half_width_y_, 0.32);
    nh_.param<int>("/stop_min_points", stop_min_points_, 5);
    nh_.param<double>("/obstacle_clear_delay", obstacle_clear_delay_, 0.5);
    nh_.param<bool>("/stop_rotation_on_obstacle", stop_rotation_on_obstacle_, false);

    velocity_sub_ = nh_.subscribe(raw_cmd_topic, 10, &VelocitySmootherEma::twist_callback, this);
    if (obstacle_stop_enable_)
    {
        scan_sub_ = nh_.subscribe(scan_topic_, 10, &VelocitySmootherEma::scan_callback, this);
        ROS_INFO("[ObstacleStop] Enabled on %s | box: x=[%.2f, %.2f]m, |y|<=%.2fm, min_pts=%d, clear_delay=%.2fs, stop_rot=%s",
                 scan_topic_.c_str(), stop_min_x_, stop_max_x_, stop_half_width_y_,
                 stop_min_points_, obstacle_clear_delay_, stop_rotation_on_obstacle_ ? "true" : "false");
    }
    velocity_pub_ = nh_.advertise<geometry_msgs::Twist>(cmd_topic, 10, true);
    timer = nh_.createTimer(ros::Duration(1.0 / cmd_rate), &VelocitySmootherEma::update, this);

    previous_x_vel = 0.0;
    previous_y_vel = 0.0;
    previous_w_vel = 0.0;
    x_vel = 0.0;
    y_vel = 0.0;
    w_vel = 0.0;
    smoothed_x_vel = 0.0;
    smoothed_y_vel = 0.0;
    smoothed_w_vel = 0.0;
}

VelocitySmootherEma::~VelocitySmootherEma()
{
    ros::shutdown();
}

void VelocitySmootherEma::scan_callback(const sensor_msgs::LaserScan::ConstPtr& msg)
{
    if (!obstacle_stop_enable_ || msg == nullptr)
    {
        return;
    }

    // 遍历 2D 激光点，统计落入机器人正前方矩形安全框 x∈[stop_min_x_, stop_max_x_], |y|<=stop_half_width_y_ 内的点数
    // 注：/scan 来自 pointcloud_to_laserscan（body 坐标系，+X 为机器人正前方，+Y 为左侧），
    // 采用矩形框而非圆形半径，可精准匹配车宽，避免窄通道两侧货堆误触发停障。
    int hit_count = 0;
    const size_t num_ranges = msg->ranges.size();
    for (size_t i = 0; i < num_ranges; ++i)
    {
        const float r = msg->ranges[i];
        if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max)
        {
            continue;
        }
        // 粗筛：距离小于最近边界或大于安全框对角线最大半径时直接跳过，减少三角函数计算
        if (r < stop_min_x_)
        {
            continue;
        }

        const double angle = static_cast<double>(msg->angle_min) + static_cast<double>(i) * static_cast<double>(msg->angle_increment);
        const double px = static_cast<double>(r) * std::cos(angle);
        if (px < stop_min_x_ || px > stop_max_x_)
        {
            continue;
        }
        const double py = static_cast<double>(r) * std::sin(angle);
        if (std::abs(py) <= stop_half_width_y_)
        {
            hit_count++;
            if (hit_count >= stop_min_points_)
            {
                break; // 已达到障碍物点数阈值，无需继续扫描剩余激光点
            }
        }
    }

    bool trigger_immediate_stop = false;
    const ros::Time now = ros::Time::now();
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (hit_count >= stop_min_points_)
        {
            last_obstacle_time_ = now;
            has_obstacle_time_ = true;
            if (!obstacle_blocking_)
            {
                obstacle_blocking_ = true;
                // 若障碍物突然出现在正在前进的机器人前方，不等下一帧 /cmd_vel，立刻触发急停指令
                if (last_cmd_moving_forward_ || stop_rotation_on_obstacle_)
                {
                    trigger_immediate_stop = true;
                    cmd_vel_msg_ = geometry_msgs::Twist();
                    previous_x_vel = 0.0f;
                    previous_y_vel = 0.0f;
                    previous_w_vel = 0.0f;
                    smoothed_x_vel = 0.0f;
                    smoothed_y_vel = 0.0f;
                    smoothed_w_vel = 0.0f;
                    last_cmd_moving_forward_ = false;
                }
            }
        }
        else if (obstacle_blocking_)
        {
            // 防抖恢复：只有持续无障碍超过 obstacle_clear_delay_ 秒后才解除停障锁定，避免边缘噪点闪烁导致频繁启停
            if (!has_obstacle_time_ || now < last_obstacle_time_ ||
                (now - last_obstacle_time_).toSec() >= obstacle_clear_delay_)
            {
                obstacle_blocking_ = false;
                ROS_INFO("[ObstacleStop] Forward safety box cleared for %.2fs, resuming motion.", obstacle_clear_delay_);
            }
        }
    }

    if (trigger_immediate_stop)
    {
        send_request("request_twist", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}});
        ROS_WARN("[ObstacleStop] Obstacle detected in forward box (%d pts)! Immediate stop sent.", hit_count);
    }
}

void VelocitySmootherEma::twist_callback(const geometry_msgs::Twist::ConstPtr msg)
{
    double out_x = 0.0;
    double out_y = 0.0;
    double out_z = 0.0;
    bool blocked_now = false;

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        // 仅当指令要求前进（linear.x > 0.01）时拦截；
        // 当 stop_rotation_on_obstacle_ == false 时，允许在死胡同底部面对墙体/货物时原地掉头或后退离开
        const bool want_forward = (msg->linear.x > 0.01);
        const bool should_stop = obstacle_stop_enable_ && obstacle_blocking_ &&
                                 (want_forward || stop_rotation_on_obstacle_);

        if (should_stop)
        {
            blocked_now = true;
            cmd_vel_msg_ = geometry_msgs::Twist();
            previous_x_vel = 0.0f;
            previous_y_vel = 0.0f;
            previous_w_vel = 0.0f;
            smoothed_x_vel = 0.0f;
            smoothed_y_vel = 0.0f;
            smoothed_w_vel = 0.0f;
            last_cmd_moving_forward_ = false;
            out_x = 0.0;
            out_y = 0.0;
            out_z = 0.0;
        }
        else
        {
            cmd_vel_msg_ = *msg;
            last_cmd_moving_forward_ = want_forward;
            const bool is_zero_cmd = (std::abs(msg->linear.x) < 1e-4 &&
                                      std::abs(msg->linear.y) < 1e-4 &&
                                      std::abs(msg->angular.z) < 1e-4);
            if (is_zero_cmd)
            {
                // 收到全零停车指令（如到达目标点或取消导航）时直接清零下发，避免 EMA 残留速度导致溜车
                previous_x_vel = 0.0f;
                previous_y_vel = 0.0f;
                previous_w_vel = 0.0f;
                smoothed_x_vel = 0.0f;
                smoothed_y_vel = 0.0f;
                smoothed_w_vel = 0.0f;
                out_x = 0.0;
                out_y = 0.0;
                out_z = 0.0;
            }
            else if (enable_ema_to_robot_)
            {
                // 可选：实时应用 EMA 平滑后下发机器人，减轻速度阶跃带来的机身抖动
                out_x = alpha_v * msg->linear.x + (1.0 - alpha_v) * previous_x_vel;
                out_y = alpha_v * msg->linear.y + (1.0 - alpha_v) * previous_y_vel;
                out_z = alpha_w * msg->angular.z + (1.0 - alpha_w) * previous_w_vel;
                smoothed_x_vel = static_cast<float>(out_x);
                smoothed_y_vel = static_cast<float>(out_y);
                smoothed_w_vel = static_cast<float>(out_z);
                previous_x_vel = smoothed_x_vel;
                previous_y_vel = smoothed_y_vel;
                previous_w_vel = smoothed_w_vel;
            }
            else
            {
                out_x = msg->linear.x;
                out_y = msg->linear.y;
                out_z = msg->angular.z;
            }
        }
    }

    if (blocked_now)
    {
        ROS_WARN_THROTTLE(1.0, "[ObstacleStop] Holding stop (forward obstacle detected). Waiting for path to clear...");
    }

    send_request("request_twist", {{"x", out_x}, {"y", 0}, {"z", out_z}});
    std::cout << "request_twist : x = " << out_x << " ; y = " << out_y << " ; z = " << out_z << std::endl;
}

void VelocitySmootherEma::update(const ros::TimerEvent&)
{
    geometry_msgs::Twist smooth_msg;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        x_vel = cmd_vel_msg_.linear.x;
        y_vel = cmd_vel_msg_.linear.y;
        w_vel = cmd_vel_msg_.angular.z;

        smoothed_x_vel = alpha_v * x_vel + (1.0 - alpha_v) * previous_x_vel;
        smoothed_y_vel = alpha_v * y_vel + (1.0 - alpha_v) * previous_y_vel;
        smoothed_w_vel = alpha_w * w_vel + (1.0 - alpha_w) * previous_w_vel;

        smooth_msg.linear.x = smoothed_x_vel;
        smooth_msg.linear.y = smoothed_y_vel;
        smooth_msg.angular.z = smoothed_w_vel;

        previous_x_vel = smoothed_x_vel;
        previous_y_vel = smoothed_y_vel;
        previous_w_vel = smoothed_w_vel;
    }

    velocity_pub_.publish(smooth_msg);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "velocity_smoother_ema");

    ros::NodeHandle nh;

    VelocitySmootherEma vse(&nh);
    ws_client.init_asio();  // Initialize ASIO for WebSocket client
    
    // Set WebSocket event handlers
    ws_client.set_open_handler(&on_open);  // Set open handler
    ws_client.set_message_handler(&on_message);  // Set message handler
    ws_client.set_close_handler(&on_close);  // Set close handler

    std::string server_uri = "ws://10.192.1.2:5000";  // WebSocket server URI

    websocketpp::lib::error_code ec;
    client<websocketpp::config::asio>::connection_ptr con = ws_client.get_connection(server_uri, ec);  // Get connection pointer

    if (ec) {
        std::cout << "Error: " << ec.message() << std::endl;
        return 1;  // Exit if connection error occurs
    }

    connection_hdl hdl = con->get_handle();  // Get connection handle
    ws_client.connect(con);  // Connect to server
    std::cout << "Press Ctrl+C to exit." << std::endl;
    
    // Run the WebSocket client loop
     // 启动异步的 ROS Spinner（4个线程）
    ros::AsyncSpinner spinner(4); // 线程数可根据需要调整
    spinner.start(); // 非阻塞

    std::cout << "ROS和WebSocket已启动，输入命令或Ctrl+C退出..." << std::endl;

    // 主线程继续运行（例如处理用户输入或WebSocket事件）
    while (ros::ok() && !should_exit) {
        ws_client.run(); // 处理WebSocket事件（非阻塞，需配合事件循环）
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // 清理
    ws_client.stop();
    spinner.stop();
    return 0;
    

    return 0;
}
