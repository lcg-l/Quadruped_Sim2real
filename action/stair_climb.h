#pragma once
#include <ros/ros.h>
#include <atomic>
#include <mutex>
#include <vector>

namespace action {

// 上楼梯辅助动作序列（在 RUN 状态下覆盖目标角度，不阻塞 RL 推理）
//
// 关节顺序: FL=0,1,2  FR=3,4,5  RL=6,7,8  RR=9,10,11  (hip, thigh, calf)
// 默认站立角: hip=0, thigh=0.9, calf=-1.8
// URDF 坐标系: thigh 减小 = 大腿前摆（向前迈步方向）
//
// 阶段:
//   0 (0.20s): 右前腿伸直顶起身体
//   1 (0.15s): 左前小腿收起（避免撞楼梯）
//   2 (0.30s): 左前大腿前摆（thigh 负方向）
//   3 (0.25s): 左前小腿恢复落下
//   4 (0.20s): 左前腿回默认 + 右前腿恢复默认
//   5 (0.15s): 右前小腿收起
//   6 (0.30s): 右前大腿前摆
//   7 (0.25s): 右前小腿恢复落下
//   8 (0.20s): 右前腿整体回默认
class StairClimb {
public:
    void trigger() {
        if (phase_.load() >= 0) return;
        std::lock_guard<std::mutex> lk(mtx_);
        t0_ = ros::Time::now();
        phase_.store(0);
        ROS_INFO("[StairClimb] started");
    }

    void apply(std::vector<double>& tgt) {
        int phase = phase_.load();
        if (phase < 0) return;

        static constexpr double DUR[9] = {0.20, 0.15, 0.30, 0.25, 0.20, 0.15, 0.30, 0.25, 0.20};
        static constexpr int N_PHASES = 9;

        double elapsed;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            elapsed = (ros::Time::now() - t0_).toSec();
        }

        if (elapsed >= DUR[phase]) {
            int next = phase + 1;
            if (next >= N_PHASES) {
                phase_.store(-1);
                ROS_INFO("[StairClimb] done");
                return;
            }
            {
                std::lock_guard<std::mutex> lk(mtx_);
                t0_ = ros::Time::now();
            }
            phase_.store(next);
            phase = next;
            elapsed = 0.0;
        }

        const double s = smoothStep(elapsed / DUR[phase]);

        // 默认站立角 (URDF): hip=0, thigh=0.9, calf=-1.8
        // 关节限位: hip[-0.6,0.6], thigh[-1.57,3.49], calf[-2.5,-1.5]
        // 外展方向: FL/RL hip 正值外展, FR/RR hip 负值外展
        static constexpr double DEF_THIGH =  0.9;
        static constexpr double DEF_CALF  = -1.8;
        static constexpr double DEF_HIP   =  0.0;
        static constexpr double CALF_TUCK    = -2.5;   // 小腿收起 (下限-2.5)
        static constexpr double SWING_THIGH  = -0.6;   // 大腿前摆 (负方向=向前)
        static constexpr double SWING_HIP    =  0.0;   // FL 髋关节前摆+外展
        static constexpr double FR_THIGH_PUSH =  1.2;  // 右前腿伸直
        static constexpr double FR_CALF_PUSH  = -1.5;  // 右前腿伸直 (上限-1.5)
        static constexpr double RL_THIGH_PUSH =  1.4;  // 左后腿伸直撑体
        static constexpr double RL_CALF_PUSH  = -1.5;  // 左后腿伸直撑体
        static constexpr double ABDUCT        =  0.05;  // 外展偏移量 (hip 限位±0.6)

        // 全程保持所有腿外展以增加稳定性
        // FL/RL: hip 正值外展; FR/RR: hip 负值外展
        tgt[0]  += ABDUCT;   // FL hip
        tgt[3]  -= ABDUCT;   // FR hip
        tgt[6]  += ABDUCT;   // RL hip
        tgt[9]  -= ABDUCT;   // RR hip

        switch (phase) {
            case 0:
                tgt[4] = lerp(DEF_THIGH, FR_THIGH_PUSH, s);  // FR thigh 伸直
                tgt[5] = lerp(DEF_CALF,  FR_CALF_PUSH,  s);  // FR calf 伸直
                break;
            case 1:
                tgt[4] = FR_THIGH_PUSH;
                tgt[5] = FR_CALF_PUSH;
                tgt[2] = lerp(DEF_CALF, CALF_TUCK, s);  // FL calf 收起
                tgt[7] = lerp(DEF_THIGH, RL_THIGH_PUSH, s);  // RL thigh 伸直撑体
                tgt[8] = lerp(DEF_CALF,  RL_CALF_PUSH,  s);  // RL calf 伸直撑体
                break;
            case 2:
                tgt[4] = FR_THIGH_PUSH;
                tgt[5] = FR_CALF_PUSH;
                tgt[2] = CALF_TUCK;
                tgt[7] = RL_THIGH_PUSH;  // RL 保持伸直
                tgt[8] = RL_CALF_PUSH;
                tgt[0] = lerp(DEF_HIP,   SWING_HIP,   s);  // FL hip 前摆 (+ABDUCT已在上方叠加)
                tgt[1] = lerp(DEF_THIGH, SWING_THIGH, s);  // FL thigh 前摆
                break;
            case 3:
                tgt[4] = FR_THIGH_PUSH;
                tgt[5] = FR_CALF_PUSH;
                tgt[0] = SWING_HIP;
                tgt[1] = SWING_THIGH;
                tgt[2] = lerp(CALF_TUCK, DEF_CALF, s);  // FL calf 落下
                tgt[7] = RL_THIGH_PUSH;  // RL 保持伸直
                tgt[8] = RL_CALF_PUSH;
                break;
            case 4:
                tgt[0] = lerp(SWING_HIP,    DEF_HIP,   s);  // FL hip 回默认
                tgt[1] = lerp(SWING_THIGH,  DEF_THIGH, s);  // FL thigh 回默认
                tgt[4] = lerp(FR_THIGH_PUSH, DEF_THIGH, s); // FR thigh 回默认
                tgt[5] = lerp(FR_CALF_PUSH,  DEF_CALF,  s); // FR calf 回默认
                tgt[7] = lerp(RL_THIGH_PUSH, DEF_THIGH, s); // RL thigh 回默认
                tgt[8] = lerp(RL_CALF_PUSH,  DEF_CALF,  s); // RL calf 回默认
                break;
            case 5:
                tgt[5] = lerp(DEF_CALF, CALF_TUCK, s);  // FR calf 收起
                break;
            case 6:
                tgt[5] = CALF_TUCK;
                tgt[3] = lerp(DEF_HIP,   -SWING_HIP,  s);  // FR hip 前摆 (-ABDUCT已在上方叠加)
                tgt[4] = lerp(DEF_THIGH, SWING_THIGH, s);  // FR thigh 前摆
                break;
            case 7:
                tgt[3] = -SWING_HIP;
                tgt[4] = SWING_THIGH;
                tgt[5] = lerp(CALF_TUCK, DEF_CALF, s);  // FR calf 落下
                break;
            case 8:
                tgt[3] = lerp(-SWING_HIP, DEF_HIP,   s);  // FR hip 回默认
                tgt[4] = lerp(SWING_THIGH, DEF_THIGH, s); // FR thigh 回默认
                break;
        }
    }

    bool isActive() const { return phase_.load() >= 0; }

private:
    static double smoothStep(double t) {
        t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
        return t * t * (3.0 - 2.0 * t);
    }
    static double lerp(double a, double b, double t) { return a + (b - a) * t; }

    std::atomic<int> phase_{-1};
    ros::Time t0_;
    std::mutex mtx_;
};

}  // namespace action
