#ifndef BatteryHotswapForwarder_h_
#define BatteryHotswapForwarder_h_

#include <rclcpp_components/register_node_macro.hpp>
#include <boost/shared_ptr.hpp>

#include <ros_constants/RosCanConstants.hpp>
#include <can_bridge/VescInterop.hpp>

#include <can_msgs/msg/frame.hpp>
#include <rex_interfaces/msg/battery_info.hpp>
#include <rex_interfaces/msg/hotswap_info.hpp>
#include <rex_interfaces/msg/black_mushroom.hpp>

extern "C"
{
#include <libVescCan/VESC.h>
}

// Used due to actual data range being larger than transport range
#define BATTERY_CURRENT_SCALE 4

class BatteryHotswapForwarder : public rclcpp::Node
{
public:
    BatteryHotswapForwarder(const rclcpp::NodeOptions & options);

private:
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr mRawCanSub;
    rclcpp::Publisher<rex_interfaces::msg::BatteryInfo>::SharedPtr mBatteryInfoPub;
    rclcpp::Publisher<rex_interfaces::msg::HotswapInfo>::SharedPtr mHotswapInfoPub;
    rclcpp::Publisher<rex_interfaces::msg::BlackMushroom>::SharedPtr mBlackMushroomPub;

    void handleCanFrame(const can_msgs::msg::Frame::ConstSharedPtr &frame);

    void sendBatteryInfo(const VESC_Status_9 &status9);
    void sendHotswapInfo(const VESC_Status_13 &status13);
};

#endif // BatteryHotswapForwarder_h_
