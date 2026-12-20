// Compile in a disposable Linux workspace only. The SDK constructors publish
// reset messages. Never construct the transport outside this isolated fixture.
#include <chrono>
#include <climits>
#include <filesystem>
#include <stdexcept>
#include <thread>
#include <vector>
#include "basic_function.hpp"
#include "robot_interface.h"
using namespace interface;
#include "hardware/s10_interface.hpp"
#include "dds_command_interface.hpp"
#include "s10_policy_runner.hpp"

namespace fs = std::filesystem;
using namespace std::chrono_literals;

namespace {
void require(bool condition, const std::string &why) {
    if (!condition) throw std::runtime_error(why);
}
void near(double a, double b, const std::string &field) {
    require(std::isfinite(a) && std::abs(a-b) < 0.00001, "decoded field mismatch: "+field);
}

struct Case {
    float x, y, yaw;
    int mode;
};
constexpr Case cases[] = {
    {0,0,0,-1}, {.05f,0,0,0}, {0,.05f,0,1}, {0,0,.05f,2},
    {-.05f,0,0,-1}, {.05f,.05f,0,-1}, {.35f,0,0,-1}
};

void run(const char *model) {
    MotionStateFeedback feedback;
    S10Interface robot("S10");
    DdsCommandInterface input(types::RobotName::S10);
    input.SetMotionStateFeedback(&feedback);
    input.SetNode(robot.get_node());
    input.Start();
    S10PolicyRunner policy("S10",model);
    // Publisher and subscriber use independent processes and languages.
    // The Python side echoes no expected outputs to the controller.
    for(int k=0; k<int(std::size(cases)); ++k) {
        const auto c = cases[k];
        const std::string prefix = std::to_string(k);
        std::ofstream(prefix+".request").close();
        if(k==0) robot.Start();
        const auto limit = std::chrono::steady_clock::now()+15s;
        for(;;) {
            rclcpp::spin_some(robot.get_node());
            const auto &cmd = *input.GetUserCommand();
            if (robot.GetInterfaceTimeStamp()==(k+1) && robot.GetImuTimestamp()==(k+1)
                && cmd.forward_vel_scale==c.x && cmd.side_vel_scale==c.y && cmd.turnning_vel_scale==c.yaw
                && cmd.target_mode==uint8_t(types::RobotMotionState::StandingUp)
                && robot.GetBatteryData().at(0)==uint16_t(80+k)) break;
            require(std::chrono::steady_clock::now()<limit, "input timeout, case "+prefix);
            std::this_thread::sleep_for(3ms);
        }
        RobotBasicState state;
        state.joint_pos=robot.GetJointPosition();
        state.joint_vel=robot.GetJointVelocity();
        state.joint_tau=robot.GetJointTorque();
        state.base_rpy=robot.GetImuRpy();
        state.base_rot_mat=RpyToRm(state.base_rpy);
        state.base_omega=robot.GetImuOmega();
        state.base_acc=robot.GetImuAcc();
        for (int i=0; i<16; ++i) {
            const float initial[] = {.05f,-.35f,.65f,0, -.05f,-.35f,.65f,0,
                                     .05f,.35f,-.65f,0, -.05f,.35f,-.65f,0};
            near(state.joint_pos(i),initial[i]+.0001*(i+1), "position");
            near(state.joint_vel(i),.001*(i+1), "velocity");
            near(state.joint_tau(i),-.01*(i+1), "torque");
            near(robot.GetMotorTemperture()(i),31+i,"motor temperature");
            near(robot.GetDriverTemperture()(i),24+i,"driver temperature");
            require(robot.GetDriverStatusWord()[i]==unsigned(120+i),"status");
        }
        near(state.base_rpy[0],Deg2Rad(.05f),"roll");
        near(state.base_rpy[1],Deg2Rad(-.06f),"pitch");
        near(state.base_rpy[2],Deg2Rad(.12f),"yaw");
        near(state.base_omega[2],.003,"omega");
        near(state.base_acc[2],9.81,"acceleration");

        policy.OnEnter();
        RobotAction out;
        const auto cmd = *input.GetUserCommand();
        for(int tick=0;tick<182;++tick) {
            out=policy.getRobotAction(state,cmd);
            require(policy.precisionMode()==(tick<150 ? -1 : c.mode),
                "mode mismatch at "+prefix+"/"+std::to_string(tick));
        }
        const auto a=out.ConvertToMat();
        require(a.rows()==16 && a.cols()==5 && a.allFinite(),"invalid command");
        std::ofstream proof(prefix+".tmp");
        proof<<std::setprecision(10);
        for(int i=0;i<16;++i)
            proof<<a(i,0)<<" "<<a(i,1)<<" "<<a(i,2)<<" "<<a(i,3)<<" "<<a(i,4)<<"\n";
        proof.close();
        require(proof.good(),"failed to write input to the wire check");
        fs::rename(prefix+".tmp",prefix+".matrix");
        while(!fs::exists(prefix+".ok")) {
            require(std::chrono::steady_clock::now()<limit,"output timeout, case "+prefix);
            robot.SetJointCommand(a);
            std::this_thread::sleep_for(25ms);
        }
        std::cout<<"verified case "<<k<<", precision mode "<<policy.precisionMode()<<std::endl;
    }
    input.Stop();
    robot.Stop();
}
} // namespace

int main(int argc,char** argv) {
    try {
        require(argc==2 && fs::is_regular_file(argv[1]),"expected a policy path");
        require(fs::exists("/.dockerenv"),"use Docker --network none");
        for(const auto &n:fs::directory_iterator("/sys/class/net"))
            require(n.path().filename()=="lo","loopback-only network required");
        const char *args[]={"s10_fixture","--ros-args",
            "-r","/JOINTS_DATA:=/fixture/joints","-r","/IMU_DATA:=/fixture/imu",
            "-r","/BATTERY_DATA:=/fixture/battery","-r","/JOINTS_CMD:=/fixture/output",
            "-r","/STEER:=/fixture/steer","-r","/GAMEPAD_KEY:=/fixture/button"};
        rclcpp::init(int(std::size(args)),args);
        run(argv[1]);
        rclcpp::shutdown();
        return 0;
    } catch(const std::exception &e) {
        std::cerr<<e.what()<<std::endl;
        if (rclcpp::ok()) rclcpp::shutdown();
        return 1;
    }
}
