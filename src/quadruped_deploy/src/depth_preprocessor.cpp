#include "quadruped_deploy/depth_preprocessor.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace quadruped_deploy
{
namespace
{

constexpr int kRawHeight = 27;
constexpr int kRawWidth = 48;
constexpr int kCropPixels = 2;
constexpr double kDepthFrameSeparationSeconds = 0.1;
constexpr float kDepthMinimumMeters = 0.1F;
constexpr float kDepthMaximumMeters = 2.0F;

void setError(std::string* error, const std::string& message)
{
    if (error != nullptr) {
        *error = message;
    }
}

bool decodeDepth(const sensor_msgs::msg::Image& message, cv::Mat& depth,
                 std::string& error)
{
    if (message.width == 0U || message.height == 0U || message.step == 0U ||
        message.data.size() <
            static_cast<std::size_t>(message.step) * message.height) {
        error = "depth image dimensions or storage are invalid";
        return false;
    }
    if (message.encoding == "16UC1" || message.encoding == "mono16") {
        const cv::Mat raw(static_cast<int>(message.height),
                          static_cast<int>(message.width), CV_16UC1,
                          const_cast<std::uint8_t*>(message.data.data()),
                          message.step);
        raw.convertTo(depth, CV_32FC1, 0.001);
        return true;
    }
    if (message.encoding == "32FC1") {
        const cv::Mat raw(static_cast<int>(message.height),
                          static_cast<int>(message.width), CV_32FC1,
                          const_cast<std::uint8_t*>(message.data.data()),
                          message.step);
        raw.copyTo(depth);
        return true;
    }
    error = "unsupported depth encoding: " + message.encoding;
    return false;
}

}  // namespace

bool DepthPreprocessor::update(const sensor_msgs::msg::Image& message,
                               const double received_monotonic_seconds,
                               std::string* error)
{
    if (!std::isfinite(received_monotonic_seconds) ||
        received_monotonic_seconds <= 0.0) {
        setError(error, "depth receive time is invalid");
        return false;
    }
    cv::Mat decoded;
    std::string local_error;
    if (!decodeDepth(message, decoded, local_error)) {
        setError(error, local_error);
        return false;
    }
    for (int row = 0; row < decoded.rows; ++row) {
        float* values = decoded.ptr<float>(row);
        for (int column = 0; column < decoded.cols; ++column) {
            if (!std::isfinite(values[column]) || values[column] <= 0.0F) {
                values[column] = kDepthMaximumMeters;
            }
        }
    }
    cv::Mat resized;
    cv::resize(decoded, resized, cv::Size(kRawWidth, kRawHeight),
               0.0, 0.0, cv::INTER_AREA);
    const cv::Rect crop(kCropPixels, kCropPixels,
                        kRawWidth - 2 * kCropPixels,
                        kRawHeight - 2 * kCropPixels);
    cv::Mat blurred;
    cv::GaussianBlur(resized(crop), blurred, cv::Size(3, 3), 1.0, 1.0,
                     cv::BORDER_REFLECT_101);

    Frame frame{};
    for (int row = 0; row < blurred.rows; ++row) {
        const float* values = blurred.ptr<float>(row);
        for (int column = 0; column < blurred.cols; ++column) {
            const float clipped = std::clamp(
                values[column], kDepthMinimumMeters, kDepthMaximumMeters);
            frame[static_cast<std::size_t>(row) * blurred.cols + column] =
                (clipped - kDepthMinimumMeters) /
                (kDepthMaximumMeters - kDepthMinimumMeters);
        }
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        frames_.fill(frame);
        frame_times_.fill(received_monotonic_seconds);
        head_ = 0U;
        initialized_ = true;
    } else {
        head_ = (head_ + 1U) % frames_.size();
        frames_[head_] = frame;
        frame_times_[head_] = received_monotonic_seconds;
    }
    updated_at_ = received_monotonic_seconds;
    if (error != nullptr) {
        error->clear();
    }
    return true;
}

bool DepthPreprocessor::sample(
    const double now_monotonic_seconds, const double max_age_seconds,
    quadruped_policy::VisionDepthInput& depth, double* age_seconds,
    std::string* error) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        setError(error, "depth history is not initialized");
        return false;
    }
    const double age = now_monotonic_seconds - updated_at_;
    if (!std::isfinite(age) || age < -0.05 || age > max_age_seconds) {
        setError(error, "depth frame timed out");
        return false;
    }
    if (age_seconds != nullptr) {
        *age_seconds = age;
    }
    const double target_time = updated_at_ - kDepthFrameSeparationSeconds;
    std::size_t older = head_;
    double smallest_time_error = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0U; index < frame_times_.size(); ++index) {
        const double time_error = std::abs(frame_times_[index] - target_time);
        if (time_error < smallest_time_error) {
            smallest_time_error = time_error;
            older = index;
        }
    }
    std::copy(frames_[older].begin(), frames_[older].end(), depth.begin());
    std::copy(frames_[head_].begin(), frames_[head_].end(),
              depth.begin() + frames_[older].size());
    if (error != nullptr) {
        error->clear();
    }
    return true;
}

void DepthPreprocessor::clear() noexcept
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& frame : frames_) {
        frame.fill(0.0F);
    }
    frame_times_.fill(0.0);
    head_ = 0U;
    initialized_ = false;
    updated_at_ = 0.0;
}

}  // namespace quadruped_deploy
