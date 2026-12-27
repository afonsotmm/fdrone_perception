#include "fdrone_camera/ipm.hpp"

#include <opencv2/imgproc.hpp>
#include <cmath>
#include <stdexcept>

namespace fdrone_camera
{

IPM::IPM(const IPMConfig& config) : config_(config)
{
    if (!(config_.meters_per_pixel > 0.0 &&
          config_.x_max > config_.x_min &&
          config_.y_max > config_.y_min))
    {
        throw std::invalid_argument("Invalid IPM configuration");
    }
}

IPMResult IPM::project(
    const cv::Mat& image,
    const cv::Matx33d& K,
    const cv::Matx33d& R_gc,
    double camera_height) const
{
    if (image.empty())
    {
        throw std::invalid_argument("Empty input image");
    }

    if (!(camera_height > 0.0 && K(0, 0) > 0.0 && K(1, 1) > 0.0))
    {
        throw std::invalid_argument("Invalid camera parameters");
    }

    // BEV dimensions
    const double s = config_.meters_per_pixel;

    const int width = static_cast<int>(
        std::lround((config_.y_max - config_.y_min) / s));

    const int height = static_cast<int>(
        std::lround((config_.x_max - config_.x_min) / s));

    if (width <= 0 || height <= 0)
    {
        throw std::invalid_argument("Invalid BEV dimensions");
    }

    // Transformation from BEV pixels to ground coordinates
    const cv::Matx33d A(
        0.0, -s, config_.x_max - s / 2.0,
        -s, 0.0, config_.y_max - s / 2.0,
        0.0, 0.0, 1.0
    );

    // Transformation from ground to camera frame
    const cv::Vec3d C_g(0.0, 0.0, camera_height);
    const cv::Matx33d R_cg = R_gc.t();
    const cv::Vec3d t = -R_cg * C_g;

    const cv::Matx33d B(
        R_cg(0, 0), R_cg(0, 1), t[0],
        R_cg(1, 0), R_cg(1, 1), t[1],
        R_cg(2, 0), R_cg(2, 1), t[2]
    );

    // Homography from BEV pixels to original image pixels
    const cv::Matx33d H = K * B * A;

    IPMResult result;

    // Generate BEV image
    cv::warpPerspective(
        image,
        result.bev_img,
        H,
        cv::Size(width, height),
        cv::INTER_LINEAR | cv::WARP_INVERSE_MAP,
        cv::BORDER_CONSTANT,
        cv::Scalar(0)
    );

    // Generate validity mask
    const cv::Mat source_mask(
        image.size(),
        CV_8UC1,
        cv::Scalar(255)
    );

    cv::warpPerspective(
        source_mask,
        result.valid_mask,
        H,
        cv::Size(width, height),
        cv::INTER_NEAREST | cv::WARP_INVERSE_MAP,
        cv::BORDER_CONSTANT,
        cv::Scalar(0)
    );

    // Reject points behind the camera
    const cv::Matx33d T = B * A;

    for (int v = 0; v < height; ++v)
    {
        for (int u = 0; u < width; ++u)
        {
            const double z =
                T(2, 0) * u + T(2, 1) * v + T(2, 2);

            if (z <= 0.0)
            {
                result.valid_mask.at<uchar>(v, u) = 0;
            }
        }
    }

    result.bev_img.setTo(0, result.valid_mask == 0);

    return result;
}

} // namespace fdrone_camera