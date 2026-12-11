#ifndef ImuOrientationForwarder_h_
#define ImuOrientationForwarder_h_

#include <rclcpp_components/register_node_macro.hpp>
#include <boost/shared_ptr.hpp>

#include <ros_constants/RosCanConstants.hpp>
#include <can_bridge/VescInterop.hpp>

#include <can_msgs/msg/frame.hpp>
#include <rex_interfaces/msg/imu_orientation.hpp>

extern "C"
{
#include <libVescCan/VESC.h>
}

class ImuOrientationForwarder : public rclcpp::Node
{
public:
    ImuOrientationForwarder(const rclcpp::NodeOptions & options);

private:
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr mRawCanSub;
    rclcpp::Publisher<rex_interfaces::msg::ImuOrientation>::SharedPtr mImuOrientationPub;

    void handleCanFrame(const can_msgs::msg::Frame::ConstSharedPtr &frame);
    void forwardImuOrientation(const VESC_Status_12 &status);
};

#endif // ImuOrientationForwarder_h_