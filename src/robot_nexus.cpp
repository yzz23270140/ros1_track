/**
 * @file robot_nexus.cpp
 * @brief ROS1机器人中枢控制节点
 *
 * 功能：
 * - 订阅激光雷达数据，追踪目标
 * - 通过UDP发送雷达数据到Android App
 * - 接收Android App的控制指令
 * - Web可视化显示
 * - 可选的OpenCV可视化显示（调试用）
 */

#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/String.h>
#include <thread>
#include <chrono>
#include <locale>

#include "common_types.hpp"
#include "lidar_tracker.hpp"
#include "direct_control.hpp"
#include "web_comm.hpp"
#include "android_comm.hpp"

/**
 * @class RobotNexusNode
 * @brief 机器人中枢控制ROS1节点
 */
class RobotNexusNode
{
public:
    RobotNexusNode()
        : nh_(),
          private_nh_("~"),
          lidar_tracker_(shared_state_),
          direct_controller_(shared_state_),
          web_comm_(shared_state_),
          android_comm_(shared_state_)
    {
        // 获取参数
        bool active = false;
        bool enable_opencv = false;
        bool enable_web = true;
        bool enable_kalman = false;
        std::string web_root;

        private_nh_.param("active", active, false);
        private_nh_.param("enable_opencv", enable_opencv, false);
        private_nh_.param("enable_web", enable_web, true);
        private_nh_.param("enable_kalman", enable_kalman, false);
        private_nh_.param("web_root", web_root, std::string(""));

        shared_state_.active.store(active);

        ROS_INFO("节点启动 - 跟随: %s, OpenCV: %s, Web: %s, 卡尔曼: %s",
                 shared_state_.active.load() ? "开启" : "关闭",
                 enable_opencv ? "开启" : "关闭",
                 enable_web ? "开启" : "关闭",
                 enable_kalman ? "开启" : "关闭");

        // 发布/订阅
        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        action_cmd_pub_ = nh_.advertise<std_msgs::String>("/d1_cmd", 10);
        scan_sub_ = nh_.subscribe("/scan", 1, &RobotNexusNode::scanCallback, this);

        // 日志回调
        auto log_cb = [this](const std::string &msg) {
            ROS_INFO("%s", msg.c_str());
        };

        // 速度发布回调
        auto vel_cb = [this](const geometry_msgs::Twist &cmd) {
            cmd_vel_pub_.publish(cmd);
        };

        // 配置雷达追踪器
        lidar_tracker_.setOpenCVEnabled(enable_opencv);
        lidar_tracker_.setKalmanEnabled(enable_kalman);
        lidar_tracker_.setVelocityCallback(vel_cb);
        lidar_tracker_.setDataBroadcastCallback([this]() {
            android_comm_.sendScanData();
            web_comm_.broadcastData();
        });

        // 配置直接控制器
        direct_controller_.setVelocityCallback(vel_cb);

        // 配置Web通讯
        if (enable_web) {
            web_comm_.setLogCallback(log_cb);
            web_comm_.setWebRoot(web_root);
            web_comm_.autoDetectWebRoot({
                "./web",
                "../share/ros1_track/web"
            });
            web_comm_.setDirectCmdCallback([this](double x, double y, double z) {
                direct_controller_.processDirectCmd(x, y, z);
                ROS_INFO("收到direct_cmd: vx=%.2f, vy=%.2f, wz=%.2f", x, y, z);
            });
            web_comm_.setActionCmdCallback([this](const std::string &action) {
                std_msgs::String msg;
                msg.data = action;
                action_cmd_pub_.publish(msg);
                ROS_INFO("发布动作指令: %s", action.c_str());

                if (action == "liedown") {
                    std::thread([this]() {
                        std::this_thread::sleep_for(std::chrono::seconds(5));
                        std_msgs::String passive_msg;
                        passive_msg.data = "passive";
                        if (ros::ok()) {
                            action_cmd_pub_.publish(passive_msg);
                            ROS_INFO("延迟发布动作指令: passive");
                        }
                    }).detach();
                }
            });
            web_comm_.start();

            std::string local_ip = web_comm_.getLocalIP();
            ROS_INFO("Web界面: http://%s:%d", local_ip.c_str(), HTTP_PORT);
        }

        // 配置Android通讯
        android_comm_.setLogCallback(log_cb);
        android_comm_.start();

        // 定时器（10Hz）
        direct_control_timer_ = nh_.createTimer(
            ros::Duration(0.1),
            &RobotNexusNode::directControlTimerCb,
            this
        );

        ROS_INFO("机器人中枢节点 'robot_nexus' 已启动");
    }

    ~RobotNexusNode()
    {
        lidar_tracker_.destroyWindows();
    }

private:
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;

    SharedState shared_state_;

    LidarTracker lidar_tracker_;
    DirectController direct_controller_;
    WebCommManager web_comm_;
    AndroidCommManager android_comm_;

    ros::Publisher cmd_vel_pub_;
    ros::Publisher action_cmd_pub_;
    ros::Subscriber scan_sub_;
    ros::Timer direct_control_timer_;

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan_msg)
    {
        lidar_tracker_.processScan(scan_msg);
    }

    void directControlTimerCb(const ros::TimerEvent &)
    {
        direct_controller_.timerCallback();
    }
};

int main(int argc, char **argv)
{
    setlocale(LC_ALL, "");
    ros::init(argc, argv, "robot_nexus");

    RobotNexusNode node;
    ros::spin();

    return 0;
}