/**
 * @file direct_control.hpp
 * @brief 直接控制模块 - 处理直接速度指令
 */

#ifndef DIRECT_CONTROL_HPP
#define DIRECT_CONTROL_HPP

#include "common_types.hpp"
#include <geometry_msgs/Twist.h>
#include <functional>

/**
 * @class DirectController
 * @brief 直接控制处理器
 */
class DirectController {
public:
    using VelocityCallback = std::function<void(const geometry_msgs::Twist&)>;

    DirectController(SharedState& state) : state_(state) {}

    void setVelocityCallback(VelocityCallback cb) {
        velocity_callback_ = std::move(cb);
    }

    void timerCallback() {
        if (state_.control_mode.load() != MODE_DIRECT) {
            return;
        }

        geometry_msgs::Twist cmd_vel_msg;
        double vx, vy, wz;
        state_.getDirectCmd(vx, vy, wz);
        cmd_vel_msg.linear.x = vx;
        cmd_vel_msg.linear.y = vy;
        cmd_vel_msg.angular.z = wz;

        state_.setVelocity(vx, vy, wz);

        if (velocity_callback_) {
            velocity_callback_(cmd_vel_msg);
        }
    }

    void processDirectCmd(double vx, double vy, double wz) {
        state_.setDirectCmd(vx, vy, wz);
        if (state_.control_mode.load() != MODE_DIRECT) {
            state_.control_mode.store(MODE_DIRECT);
        }
    }

private:
    SharedState& state_;
    VelocityCallback velocity_callback_;
};

#endif // DIRECT_CONTROL_HPP