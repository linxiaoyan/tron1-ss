#ifndef VELOCITY_SMOOTHER_EMA_H
#define VELOCITY_SMOOTHER_EMA_H

#include <mutex>
#include <string>
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/LaserScan.h>

class VelocitySmootherEma
{
    public:
        VelocitySmootherEma(ros::NodeHandle* nh);
        ~VelocitySmootherEma();
        void twist_callback(const geometry_msgs::Twist::ConstPtr msg);
        // 订阅 2D 激光雷达 /scan，执行前向矩形安全框停障检测（有障碍只停不绕）
        void scan_callback(const sensor_msgs::LaserScan::ConstPtr& msg);
        void update(const ros::TimerEvent&);

    private:
        ros::NodeHandle nh_;
        ros::Subscriber velocity_sub_;
        ros::Subscriber scan_sub_;
        ros::Publisher velocity_pub_;
        ros::Timer timer;
        std::mutex state_mutex_; // 保护速度指令与停障状态，避免 AsyncSpinner 多线程数据竞争

        // 速度平滑参数
        double alpha_v, alpha_w;
        double cmd_rate;
        bool enable_ema_to_robot_ = false;
        std::string raw_cmd_topic = "raw_cmd_topic";
        std::string cmd_topic = "cmd_topic";
        float previous_x_vel, previous_y_vel, previous_w_vel;
        float x_vel, y_vel, w_vel;
        float smoothed_x_vel, smoothed_y_vel, smoothed_w_vel;
        geometry_msgs::Twist cmd_vel_msg_;

        // 前向矩形安全框停障参数与运行状态
        bool obstacle_stop_enable_ = true;
        std::string scan_topic_ = "/scan";
        double stop_min_x_ = 0.15;
        double stop_max_x_ = 0.85;
        double stop_half_width_y_ = 0.32;
        int stop_min_points_ = 5;
        double obstacle_clear_delay_ = 0.5;
        bool stop_rotation_on_obstacle_ = false;
        bool obstacle_blocking_ = false;       // 当前是否处于停障锁定状态
        bool last_cmd_moving_forward_ = false; // 上一帧指令是否在前进（用于障碍突现时立刻急停）
        bool has_obstacle_time_ = false;
        ros::Time last_obstacle_time_;         // 最近一次检测到障碍的时间戳（用于恢复延时防抖）
};

#endif