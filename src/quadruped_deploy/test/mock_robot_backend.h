#ifndef QUADRUPED_DEPLOY_TEST_MOCK_ROBOT_BACKEND_H_
#define QUADRUPED_DEPLOY_TEST_MOCK_ROBOT_BACKEND_H_

#include <array>
#include <cstddef>

#include <quadruped_fsm/fsm_types.h>

namespace quadruped_deploy_test
{

// Small transport-free double used by the integration tests. It models the
// two side effects the deploy coordinator must own: a valid target frame and
// a synchronous stop request. No ROS or ARM RKNN symbols are needed here.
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

}  // namespace quadruped_deploy_test

#endif  // QUADRUPED_DEPLOY_TEST_MOCK_ROBOT_BACKEND_H_
