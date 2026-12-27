#pragma once

#include "fdrone_camera/ipm.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <image_transport/image_transport.hpp>

#include <memory>

namespace fdrone_camera
{

    class IPMNode : public rclcpp::Node
    {
    public:
        IPMNode();

    private:
        void cameraCallback(
            const sensor_msgs::msg::Image::ConstSharedPtr& image_msg,
            const sensor_msgs::msg::CameraInfo::ConstSharedPtr& info_msg
        );

        std::unique_ptr<IPM> ipm_;

        double camera_height_;
        double camera_pitch_deg_;

        image_transport::CameraSubscriber camera_sub_;

        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr bev_pub_;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr mask_pub_;
    };

} // namespace fdrone_camera