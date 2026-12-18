// The full upstream policy runner, called directly without ROS transport.
#include <exception>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <utility>
#include "s10_policy_runner.hpp"

extern "C" {
S10PolicyRunner* create_policy(const char* path) {
    try {
        auto* policy = new S10PolicyRunner("S10",path);
        policy->OnEnter();
        return policy;
    } catch (const std::exception& error) {
        std::fprintf(stderr,"model initialization: %s\n",error.what());
        return nullptr;
    }
}
void destroy_policy(S10PolicyRunner* policy) { delete policy; }
void reset_policy(S10PolicyRunner* policy) { policy->OnEnter(); }

int policy_step(S10PolicyRunner* policy, const double* q, const double* dq,
                const double* input, double* result) {
    try {
        RobotBasicState robot;
        UserCommand request{};
        request.forward_vel_scale = input[0];
        request.side_vel_scale = input[1];
        request.turnning_vel_scale = input[2];
        robot.base_rot_mat = Eigen::Quaternionf(q[3],q[4],q[5],q[6]).normalized().toRotationMatrix();
        for(int i = 0; i < 3; ++i) robot.base_omega[i] = dq[3+i];
        for(int i = 0; i < 16; ++i) {
            robot.joint_pos[i] = q[7+i];
            robot.joint_vel[i] = dq[6+i];
        }
        const auto a = policy->getRobotAction(robot, request);
        for(int i = 0; i < 16; ++i) {
            result[i] = a.goal_joint_pos[i];
            result[16+i] = a.goal_joint_vel[i];
            result[32+i] = a.kp[i];
            result[48+i] = a.kd[i];
            result[64+i] = a.tau_ff[i];
        }
#ifdef S10_PRECISION_GAIT
        return policy->precisionMode();
#else
        return -1;
#endif
    } catch(const std::exception& e) {
        std::fprintf(stderr,"policy_step: %s\n",e.what());
        return -99;
    }
}
}
