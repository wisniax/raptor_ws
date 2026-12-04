#include "rex_interfaces/msg/black_mushroom.hpp"
#include "rex_interfaces/msg/hotswap_info.hpp"
#include <can_bridge/BatteryHotswapForwarder.hpp>
#include <libVescCan/VESC_Convert.h>
#include <libVescCan/VESC_Defines.h>
#include <rclcpp/logging.hpp>
#include <ros_constants/RosCanConstants.hpp>

BatteryHotswapForwarder::BatteryHotswapForwarder(const rclcpp::NodeOptions & options) : Node("battery_hotswap_forwarder", options)
{
	const rclcpp::QoS qos = rclcpp::QoS(rclcpp::KeepLast(256));

    mRawCanSub = this->create_subscription<can_msgs::msg::Frame>(
		RosCanConstants::RosTopics::can_raw_RX, qos,
		std::bind(&BatteryHotswapForwarder::handleCanFrame, this, std::placeholders::_1));
	mBatteryInfoPub = this->create_publisher<rex_interfaces::msg::BatteryInfo>(
		RosCanConstants::RosTopics::can_battery_info, qos);
	mHotswapInfoPub = this->create_publisher<rex_interfaces::msg::HotswapInfo>(
		RosCanConstants::RosTopics::can_hotswap_info, qos);
	mBlackMushroomPub = this->create_publisher<rex_interfaces::msg::BlackMushroom>(
		RosCanConstants::RosTopics::can_black_mushroom, qos);
}

void BatteryHotswapForwarder::handleCanFrame(const can_msgs::msg::Frame::ConstSharedPtr &frame)
{
	auto rf = VescInterop::rosToVesc(*frame);

	switch (rf.command)
	{
	case VESC_COMMAND_STATUS_9:
		VESC_Status_9 status9;
		VESC_ZeroMemory(&status9, sizeof(status9));
		if (!VESC_convertRawToStatus9(&status9, &rf)) {
			RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 30, "Invalid incoming battery info frame!");
			break;
		}
		sendBatteryInfo(status9);
		break;
	case VESC_COMMAND_STATUS_13:
		VESC_Status_13 status13;
		VESC_ZeroMemory(&status13, sizeof(status13));
		if (!VESC_convertRawToStatus13(&status13, &rf)) {
			RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 30, "Invalid incoming hotswap info frame!");
			break;
		}
		sendHotswapInfo(status13);
		break;
	default:
		return;
	};
}

void BatteryHotswapForwarder::sendBatteryInfo(const VESC_Status_9 &status9)
{
	rex_interfaces::msg::BatteryInfo msg;

	msg.header.stamp = this->now();

	msg.slot = status9.vescID & 0xF;
	msg.voltage = status9.voltage;
	msg.current = status9.current * BATTERY_CURRENT_SCALE;
	msg.temperature = status9.temperature;
	msg.charge_percent = status9.charge;
	msg.minutes_to_target = status9.minutesToTarget;
	msg.battery_status = status9.batteryStatus;
	msg.safety_status = status9.safetyStatus;

	mBatteryInfoPub->publish(msg);
}

void BatteryHotswapForwarder::sendHotswapInfo(const VESC_Status_13 &status13) {
	rex_interfaces::msg::HotswapInfo msg;
	rex_interfaces::msg::BlackMushroom msg_mushroom;

	auto now = this->now();
	msg.header.stamp = now;
	msg_mushroom.header.stamp = now;

	msg.hotswap_status = status13.hsStatus;
	msg.efuse_status = status13.efuseStatus;
	msg.resistor_temperature = status13.resistorTemperature;
	msg.left_battery_number = status13.leftBatteryNumber;
	msg.center_battery_number = status13.centerBatteryNumber;
	msg.right_battery_number = status13.rightBatteryNumber;
	msg.controller_state = status13.controllerState;
	msg.left_battery_state = status13.leftBatteryState;
	msg.center_battery_state = status13.centerBatteryState;
	msg.right_battery_state = status13.rightBatteryState;

	msg_mushroom.pressed = status13.hsStatus & VESC_HOTSWAP_STATUS_MASK_S1;

	mHotswapInfoPub->publish(msg);
	mBlackMushroomPub->publish(msg_mushroom);
}

RCLCPP_COMPONENTS_REGISTER_NODE(BatteryHotswapForwarder)
