#ifndef QUADRUPED_DEPLOY_TEST_MOCK_ROBOT_BACKEND_H_
#define QUADRUPED_DEPLOY_TEST_MOCK_ROBOT_BACKEND_H_

#include <array>
#include <cstddef>

#include <quadruped_fsm/fsm_types.h>

namespace quadruped_deploy_test
{

// 集成测试使用的无传输依赖替身，模拟部署协调器负责的两种副作用：有效目标帧和同步停止请求。不需要 ROS 或 ARM RKNN 符号。
class MockRobotBackend
{
public:
    bool read_ok{true};
    bool send_ok{true};
    bool stop_ok{true};
    unsigned int stop_calls{0U};
    unsigned int target_calls{0U};
    quadruped_fsm::JointArray current{};
    quadruped_fsm::JointArray last_target{};

    bool readJointState(quadruped_fsm::JointArray& position,
                        quadruped_fsm::JointArray& velocity)
    {
        if (!read_ok) {
            return false;
        }
        position = current;
        velocity.fill(0.0);
        return true;
    }

    bool sendTargets(const quadruped_fsm::JointArray& target)
    {
        if (!send_ok) {
            return false;
        }
        ++target_calls;
        last_target = target;
        return true;
    }

    bool stopAndFlush()
    {
        ++stop_calls;
        return stop_ok;
    }
};

}  // 命名空间结束：quadruped_deploy_test

#endif  // 头文件保护结束：QUADRUPED_DEPLOY_TEST_MOCK_ROBOT_BACKEND_H_。
