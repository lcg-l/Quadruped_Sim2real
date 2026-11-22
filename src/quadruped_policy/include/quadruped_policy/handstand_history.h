#ifndef QUADRUPED_POLICY_HANDSTAND_HISTORY_H_
#define QUADRUPED_POLICY_HANDSTAND_HISTORY_H_

#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

class HandstandHistory
{
public:
    /**
     * @brief	重置相位和历史；下一帧将填满六帧。
     * @return	无。
     */
    void clear() noexcept;

    /**
     * @brief	加入一个 50 Hz 观测步，返回当前帧在前的 HIM 输入。
     * @param[in]	input 同步机身及关节观测、水平前后速度和世界竖轴转速指令、上一帧 ONNX 输出。
     * @param[in]	default_position 训练契约中的关节默认位置。
     * @return	318 维历史，引用有效至对象销毁，内容随下一步更新。
     */
    const PolicyInput& push(const ObservationInput& input, const JointArray& default_position) noexcept;

private:
    PolicyInput history_ = PolicyInput(kHandstandInputSize);
    std::uint64_t step_{0U};
};

}  // namespace quadruped_policy

#endif
