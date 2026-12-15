#include <can_bridge/ImuOrientationForwarder.hpp>
#include <libVescCan/VESC_Convert.h>
#include <libVescCan/VESC_Defines.h>
#include <rclcpp/logging.hpp>
#include <ros_constants/RosCanConstants.hpp>


ImuOrientationForwarder::ImuOrientationForwarder(const rclcpp::NodeOptions & options) : Node("imu_orientation_forwarder", options)
{
    const rclcpp::QoS qos = rclcpp::QoS(rclcpp::KeepLast(256));

    mRawCanSub = this->create_subscription<can_msgs::msg::Frame>(
		RosCanConstants::RosTopics::can_raw_RX, qos,
		std::bind(&ImuOrientationForwarder::handleCanFrame, this, std::placeholders::_1));
	
    mImuOrientationPub = this->create_publisher<rex_interfaces::msg::ImuOrientation>(
        RosCanConstants::RosTopics::can_imu_orientation, qos);
}

void ImuOrientationForwarder::handleCanFrame(const can_msgs::msg::Frame::ConstSharedPtr &frame)
{
    auto rf = VescInterop::rosToVesc(*frame);

    if (rf.command != VESC_COMMAND_STATUS_12) return;

    VESC_Status_12 status_12;
    VESC_ZeroMemory(&status_12, sizeof(status_12));
    
    if (!VESC_convertRawToStatus12(&status_12, &rf))
    {
		RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 30, "Invalid incoming imu orientation frame!");
        return;
    }

    forwardImuOrientation(status_12);
}

void ImuOrientationForwarder::forwardImuOrientation(const VESC_Status_12 &status)
{
    rex_interfaces::msg::ImuOrientation msg;

    msg.header.stamp = this->now();
    msg.id = status.vescID;
    msg.orientation.w = status.w;
    msg.orientation.x = status.x;
    msg.orientation.y = status.y;
    msg.orientation.z = status.z;
    
    mImuOrientationPub->publish(msg);
}

RCLCPP_COMPONENTS_REGISTER_NODE(ImuOrientationForwarder)