#ifndef QUADRUPED_DEPLOY_DEPTH_PREPROCESSOR_H_
#define QUADRUPED_DEPLOY_DEPTH_PREPROCESSOR_H_

#include <array>
#include <cstdint>
#include <mutex>
#include <string>

#include <sensor_msgs/msg/image.hpp>

#include "quadruped_policy/vision_policy_runner.h"

namespace quadruped_deploy
{

class DepthPreprocessor
{
public:
    /**
     * @brief	解码并预处理一帧 D435i 深度图。
     * @param[in]	message ROS 深度图，支持 16UC1 毫米与 32FC1 米。
     * @param[in]	received_monotonic_seconds 接收时的单调时钟秒数。
     * @param[out]	error 可选错误说明。
     * @retval	true 图像有效并已写入 20 Hz 历史。
     * @retval	false 编码、尺寸或像素数据无效。
     */
    bool update(const sensor_msgs::msg::Image& message,
                double received_monotonic_seconds,
                std::string* error = nullptr);

    /**
     * @brief	获取视觉策略要求的两帧 10 Hz 深度输入。
     * @param[in]	now_monotonic_seconds 当前单调时钟秒数。
     * @param[in]	max_age_seconds 允许的最新深度帧最大年龄。
     * @param[out]	depth 输出旧帧优先的两帧 23x44 深度。
     * @param[out]	age_seconds 可选最新帧年龄。
     * @param[out]	error 可选错误说明。
     * @retval	true 历史已初始化且最新帧未超时。
     * @retval	false 无有效历史或深度超时。
     */
    bool sample(double now_monotonic_seconds,
                double max_age_seconds,
                quadruped_policy::VisionDepthInput& depth,
                double* age_seconds = nullptr,
                std::string* error = nullptr) const;

    /**
     * @brief	清空深度历史与时间戳。
     * @return	none
     */
    void clear() noexcept;

private:
    using Frame = std::array<float,
        quadruped_policy::kVisionDepthHeight *
        quadruped_policy::kVisionDepthWidth>;

    mutable std::mutex mutex_;
    std::array<Frame, 8U> frames_{};
    std::array<double, 8U> frame_times_{};
    std::size_t head_{0U};
    bool initialized_{false};
    double updated_at_{0.0};
};

}  // namespace quadruped_deploy

#endif  // QUADRUPED_DEPLOY_DEPTH_PREPROCESSOR_H_
