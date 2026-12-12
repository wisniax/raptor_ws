#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "rclcpp/rclcpp.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <string>
#include <memory>
#include <array>

#include "can_bridge/VescInterop.hpp"
#include "ros_constants/RosCanConstants.hpp"

#include <can_msgs/msg/frame.hpp>
#include "rex_interfaces/msg/wheels.hpp"
#include "rex_interfaces/msg/vesc_motor_command.hpp"
#include "rex_interfaces/msg/rover_status.hpp"
#include "rex_interfaces/msg/black_mushroom.hpp"

extern "C"
{
#include <libVescCan/VESC.h>
}

using VescMotorMsg = rex_interfaces::msg::VescMotorCommand;
using WheelsMsg = rex_interfaces::msg::Wheels;
using RoverStatusMsg = rex_interfaces::msg::RoverStatus;
using BlackMushroomMsg = rex_interfaces::msg::BlackMushroom;
using CanFrame = can_msgs::msg::Frame;

/**
 * @brief Class for interfacing ROS with CAN bus.
 */
class ConfigControl : public rclcpp::Node
{
public:
    ConfigControl(const rclcpp::NodeOptions & options);

private:
    void handleCalibrationMotorCommand(const VescMotorMsg::ConstSharedPtr &msg);
    void handleRoverStatus(const RoverStatusMsg::ConstSharedPtr &msg);
    void handleBlackMushroom(const BlackMushroomMsg::ConstSharedPtr &msg);

    bool isConfigMode(const RoverStatusMsg::ConstSharedPtr &msg);
    void stopMotors();

    void sendMotorVel(const WheelsMsg::ConstSharedPtr &msg);
    CanFrame encodeMotorVel(const VescMotorMsg &vescMotorCommand, const VESC_Id_t vescId);

    rclcpp::Publisher<CanFrame>::SharedPtr mRawCanPub;				  /**< ROS2 publisher for raw CAN messages. */
    rclcpp::Subscription<VescMotorMsg>::SharedPtr mCalibrationMotorCommandSub;
	rclcpp::Subscription<RoverStatusMsg>::SharedPtr mRoverStatusSub;
    rclcpp::Subscription<BlackMushroomMsg>::SharedPtr mBlackMushroomSub;

    RoverStatusMsg::ConstSharedPtr mLastRoverStatus;
    bool mBlackMushroomPressed = false;
};

#endif // MOTOR_CONTROL_H
