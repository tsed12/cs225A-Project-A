/**
 * @file simviz.cpp
 * @brief Debugged simulation and visualization for basketball throwing
 */








#include <math.h>
#include <signal.h>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include "SaiGraphics.h"
#include "SaiModel.h"
#include "SaiSimulation.h"
#include "SaiPrimitives.h"
#include "redis/RedisClient.h"
#include "timer/LoopTimer.h"








bool fSimulationRunning = true;
void sighandler(int) { fSimulationRunning = false; }








#include "redis_keys.h"








using namespace Eigen;
using namespace std;








// Globals
static const string robot_name = "rizon4";
static const string camera_name = "camera_fixed";
const vector<std::string> object_names = {"Ball"};
vector<Affine3d> object_poses;
mutex mutex_update, mutex_torques;
VectorXd ui_torques;








void simulation(std::shared_ptr<SaiSimulation::SaiSimulation> sim);
string home_dir = getenv("HOME");








int main() {
    static const string robot_file = home_dir + "/OpenSai/config_folder/robot_files/Rizon4.urdf";
    static const string world_file = home_dir + "/OpenSai/config_folder/world_files/world_single_rizon.urdf";








    auto redis_client = SaiCommon::RedisClient();
    redis_client.connect("127.0.0.1", 6379);
    redis_client.set("sai2::basketball::release", "0");








    signal(SIGABRT, &sighandler);
    signal(SIGTERM, &sighandler);
    signal(SIGINT, &sighandler);








    auto graphics = std::make_shared<SaiGraphics::SaiGraphics>(world_file, camera_name, false);
    auto robot = std::make_shared<SaiModel::SaiModel>(robot_file, false);
    robot->updateModel();
    ui_torques = VectorXd::Zero(robot->dof());
    graphics->addUIForceInteraction(robot_name);








    auto sim = std::make_shared<SaiSimulation::SaiSimulation>(world_file, false);
    sim->setJointPositions(robot_name, robot->q());
   
    for (auto& name : object_names) object_poses.push_back(sim->getObjectPose(name));








    thread sim_thread(simulation, sim);








    while (graphics->isWindowOpen() && fSimulationRunning) {
        //graphics->updateRobotGraphics(robot_name, redis_client.getEigen(JOINT_ANGLES_KEY));
        VectorXd q;








try {
    q = redis_client.getEigen(JOINT_ANGLES_KEY);
} catch (...) {
    // robot not initialized yet → skip frame
    continue;
}
cout << redis_client.getEigen(JOINT_ANGLES_KEY).size() << endl;




graphics->updateRobotGraphics(robot_name, q);
        {
            lock_guard<mutex> lock(mutex_update);
            for (int i = 0; i < object_names.size(); ++i) {
                graphics->updateObjectGraphics(object_names[i], object_poses[i]);
            }
        }
        graphics->renderGraphicsWorld();
        {
            lock_guard<mutex> lock(mutex_torques);
            ui_torques = graphics->getUITorques(robot_name);
        }
    }








    fSimulationRunning = false;
    sim_thread.join();
    return 0;
}








void simulation(std::shared_ptr<SaiSimulation::SaiSimulation> sim) {
    auto redis_client = SaiCommon::RedisClient();
    redis_client.connect();








    auto robot_model = std::make_shared<SaiModel::SaiModel>(home_dir + "/OpenSai/config_folder/robot_files/Rizon4.urdf", false);
   
    double sim_freq = 2000;
    SaiCommon::LoopTimer timer(sim_freq);




    sim->setTimestep(1.0 / sim_freq);
    sim->enableGravityCompensation(true);








    bool ball_released = false;
    bool controller_connected = false;
    const double MAX_TORQUE = 50.0;








    while (fSimulationRunning) {
        timer.waitForNextLoop();








        // 1. Controller Heartbeat and Torque Acquisition
        bool controller_alive = false;
        if (redis_client.exists("sai2::basketball::heartbeat")) {
            try {
                string heartbeat_str = redis_client.get("sai2::basketball::heartbeat");
                long long current_time = std::chrono::system_clock::now().time_since_epoch().count();
                if ((current_time - stoll(heartbeat_str)) < 200000000) { controller_alive = true; }
            } catch (...) {}
        }








        VectorXd control_torques = VectorXd::Zero(robot_model->dof());
        if (controller_alive) {
            try {
                control_torques = redis_client.getEigen(JOINT_TORQUES_COMMANDED_KEY);
                // SAFETY: Clamp control input before applying
                control_torques = control_torques.cwiseMax(-MAX_TORQUE).cwiseMin(MAX_TORQUE);
            } catch(...) {}
        }








        // 2. Physics Input: Apply forces with saturation
        {
            lock_guard<mutex> lock(mutex_torques);
            VectorXd total_torques = (controller_alive ? control_torques : -0.5 * sim->getJointVelocities(robot_name)) + ui_torques;
           
            // Final saturation check to prevent NaN in integration
            total_torques = total_torques.cwiseMax(-MAX_TORQUE).cwiseMin(MAX_TORQUE);
            sim->setJointTorques(robot_name, total_torques);
        }








        // 3. Physics Step: Integrate exactly once
        sim->integrate();








        // 4. Update Model state for control/logic
        robot_model->setQ(sim->getJointPositions(robot_name));
        robot_model->setDq(sim->getJointVelocities(robot_name));
        robot_model->updateModel();








        VectorXd q = sim->getJointPositions(robot_name);
VectorXd dq = sim->getJointVelocities(robot_name);
        // 3. SANITY CHECK: Stop the infection
        /*
if (!q.allFinite() || !dq.allFinite()) {
    cout << "SIMVIZ ERROR: NaN in physics! Resetting simulation state." << endl;
    // Potentially re-initialize simulation here if it's too far gone
    return;
}
    */
//cout <<"q:" << q << endl;
//cout << "dq" << dq << endl;
        // 5. Redis Output: Update state keys
        redis_client.setEigen(JOINT_ANGLES_KEY, sim->getJointPositions(robot_name));
        redis_client.setEigen(JOINT_VELOCITIES_KEY, sim->getJointVelocities(robot_name));
       
        Vector3d ball_pos =
    sim->getObjectPose("Ball").translation();








//cout << "[SIM] Ball position = " << ball_pos.transpose() << endl;








redis_client.setEigen(
    "sai2::basketball::pos",
    ball_pos
);








//cout << "control_torques = "<< control_torques.transpose() << endl;








        // 6. Basketball Logic: Handle release mechanics
        string release_cmd = redis_client.get("sai2::basketball::release");
        if (release_cmd == "0") ball_released = false;
















        if (!ball_released) {
    // Phase 1: Kinematic Lock (Grip)
    Affine3d hand_pose = robot_model->transform("link7");
    Vector3d ball_offset(0.0, 0.0, 0.10); // Use 0.18-0.20 to avoid overlap
    hand_pose.translation() += hand_pose.linear() * ball_offset;








    sim->setObjectPose("Ball", hand_pose);
    sim->setObjectVelocity("Ball", Vector3d::Zero(), Vector3d::Zero());
   
    lock_guard<mutex> lock(mutex_update);
    object_poses[0] = hand_pose;
} else {
    // Phase 2: Physics-based Flight
    lock_guard<mutex> lock(mutex_update);
    object_poses[0] = sim->getObjectPose("Ball");
}














        if (release_cmd == "1" && !ball_released) {
// 1. Get current positions
    Vector3d ball_start_pos = sim->getObjectPose("Ball").translation();
    //Vector3d target_pos(0.0, -2.0, 1.5); // Hoop coordinates
    Vector3d target_hoop;
    target_hoop = redis_client.getEigen("sai2::basketball::target_pos");
   
    // 2. Define flight time (Increase T for a higher arc, lower for a flatter shot)
    double T = 0.95;
    double g = 9.81;
   
    // 3. Calculate lateral shift (The "Move to left" requirement)
    // Positive bias = move ball to the left (assuming +Y is left)
    //double lateral_bias = 1.3;
    //double horizontal_bias = 0.8;
   
    // 4. Calculate displacements
    double dx = target_hoop(0) - ball_start_pos(0);
    double dy = (target_hoop(1) - ball_start_pos(1));
    double dz = target_hoop(2) - ball_start_pos(2);
   
    // 5. Calculate required velocities
    Vector3d v_required;
    v_required(0) = dx / T ;
    v_required(1) = (dy / T);
    v_required(2) = (dz + 0.5 * g * T * T) / T;


    sim->setObjectVelocity("Ball", v_required, Vector3d::Zero());
    ball_released = true;
   
    cout << "[SUCCESS] Launching to: " << target_hoop.transpose() << endl;
    cout << "[SUCCESS] Calculated Velocity: " << v_required.transpose() << endl;
 }
































        lock_guard<mutex> lock(mutex_update);
object_poses[0] = sim->getObjectPose("Ball");
cout << "ui_torques: " << ui_torques.transpose() << endl;
    }
  
}








