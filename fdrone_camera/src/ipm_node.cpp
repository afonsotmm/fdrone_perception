#include "fdrone_camera/ipm_node.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <cmath>

namespace fdrone_camera
{

IPMNode::IPMNode() : Node("ipm_node")
{
    // IPM configuration
    IPMConfig config;

    config.x_min = declare_parameter<double>("x_min", 0.6);
    config.x_max = declare_parameter<double>("x_max", 4.5);
    config.y_min = declare_parameter<double>("y_min", -2.0);
    config.y_max = declare_parameter<double>("y_max", 2.0);

    config.meters_per_pixel =
        declare_parameter<double>("meters_per_pixel", 0.01);

    // Camera parameters
    camera_height_ =
        declare_parameter<double>("camera_height", 2.0);

    camera_pitch_deg_ =
        declare_parameter<double>("camera_pitch_deg", 45.0);

    // Initialize IPM algorithm
    ipm_ = std::make_unique<IPM>(config);

    // Publishers
    bev_pub_ =
        create_publisher<sensor_msgs::msg::Image>("image_bev", 10);

    mask_pub_ =
        create_publisher<sensor_msgs::msg::Image>("bev_valid_mask", 10);

    // Camera subscription
    camera_sub_ = image_transport::create_camera_subscription(
        this,
        "image_rect",
        [this](
            const sensor_msgs::msg::Image::ConstSharedPtr& image,
            const sensor_msgs::msg::CameraInfo::ConstSharedPtr& info)
        {
            cameraCallback(image, info);
        },
        "raw",
        rmw_qos_profile_sensor_data
    );

    RCLCPP_INFO(get_logger(), "IPM node started");
}

void IPMNode::cameraCallback(
    const sensor_msgs::msg::Image::ConstSharedPtr& image_msg,
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr& info_msg)
{
    try
    {
        // Convert ROS image to OpenCV
        const auto cv_image =
            cv_bridge::toCvShare(image_msg, "bgr8");

        // Rectified camera intrinsic matrix
        const auto& P = info_msg->p;

        const cv::Matx33d K(
            P[0], P[1], P[2],
            P[4], P[5], P[6],
            P[8], P[9], P[10]
        );

        // Camera orientation
        constexpr double pi = 3.14159265358979323846;

        const double theta = camera_pitch_deg_ * pi / 180.0;

        const double c = std::cos(theta);
        const double s = std::sin(theta);

        const cv::Matx33d R_gc(
             0.0, -s,    c,
            -1.0,  0.0,  0.0,
             0.0, -c,   -s
        );

        // Compute IPM
        const IPMResult result = ipm_->project(
            cv_image->image,
            K,
            R_gc,
            camera_height_
        );

        // Output header
        auto header = image_msg->header;
        header.frame_id = "front_camera_ground";

        // Publish BEV image
        const auto bev_msg = cv_bridge::CvImage(
            header,
            "bgr8",
            result.bev_img
        ).toImageMsg();

        bev_pub_->publish(*bev_msg);

        // Publish validity mask
        const auto mask_msg = cv_bridge::CvImage(
            header,
            "mono8",
            result.valid_mask
        ).toImageMsg();

        mask_pub_->publish(*mask_msg);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(get_logger(), "IPM error: %s", e.what());
    }
}

} // namespace fdrone_camera