#ifndef ManipulatorControl_h_
#define ManipulatorControl_h_

#include "rclcpp/rclcpp.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <string>
#include <array>

#include <can_bridge/VescInterop.hpp>
#include "ros_constants/RosCanConstants.hpp"

#include "can_msgs/msg/frame.hpp"
#include "rex_interfaces/msg/manipulator_control.hpp"
#include "rex_interfaces/msg/rover_status.hpp"
#include "rex_interfaces/msg/black_mushroom.hpp"

extern "C"
{
#include <libVescCan/VESC.h>
}

using ManipulatorControlMsg = rex_interfaces::msg::ManipulatorControl;
using RoverStatusMsg = rex_interfaces::msg::RoverStatus;
using BlackMushroomMsg = rex_interfaces::msg::BlackMushroom;
using CanFrame = can_msgs::msg::Frame;

class ManipulatorControl : public rclcpp::Node
{
public:
	ManipulatorControl(const rclcpp::NodeOptions & options);

private:
    void handleManipulatorCtl(const ManipulatorControlMsg::ConstSharedPtr &manipulatorCtlMsg);
    void handleRoverStatus(const RoverStatusMsg::ConstSharedPtr &roverStatusMsg);
    void handleBlackMushroom(const BlackMushroomMsg::ConstSharedPtr &msg);

    bool isManipulatorMode(const RoverStatusMsg::ConstSharedPtr &msg);
    void stopManipulator();

    CanFrame encodeStepper(const rex_interfaces::msg::VescMotorCommand &stepper, const VESC_Id_t vescId);

	rclcpp::Publisher<CanFrame>::SharedPtr mRawCanPub;							 /**< ROS publisher for raw CAN messages. */
	rclcpp::Subscription<ManipulatorControlMsg>::SharedPtr mManipulatorCtlSub; /**< ROS subscriber for motor velocity messages. */
    rclcpp::Subscription<RoverStatusMsg>::SharedPtr mRoverStatusSub;   /**< ROS subscriber for SamplerControl messages. */
    rclcpp::Subscription<BlackMushroomMsg>::SharedPtr mBlackMushroomSub;

    RoverStatusMsg::ConstSharedPtr mLastRoverStatus;
    bool mBlackMushroomPressed = false;
};

#endif // ManipulatorControl_h_
