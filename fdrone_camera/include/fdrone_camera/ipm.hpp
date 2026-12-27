#pragma once

#include <opencv2/core.hpp>

namespace fdrone_camera
{
    
    struct IPMConfig
    {
        double x_min = 0.6;
        double x_max = 4.5;
        double y_min = -2.0;
        double y_max = 2.0;

        double meters_per_pixel = 0.01;
    };

    struct IPMResult
    {
        cv::Mat bev_img;
        cv::Mat valid_mask;
    };

    class IPM
    {
    public:
        IPM(const IPMConfig& config);

        IPMResult project(
            const cv::Mat& image,
            const cv::Matx33d& K,
            const cv::Matx33d& R_gc,
            double camera_height) const;

    private:
        IPMConfig config_;
    };

} // namespace fdrone_camera