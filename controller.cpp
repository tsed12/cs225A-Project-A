#include <SaiModel.h>
#include "redis/RedisClient.h"
#include "timer/LoopTimer.h"
#include <iostream>
#include <vector>
#include <Eigen/Dense>
#include <chrono>


using namespace std;
using namespace Eigen;


#include "redis_keys.h"


enum State { MOVE, HOLD, THROW, RETURN, NEXT, LOCOMOTION};


int main() {

     int target_idx = 0;
    string home_dir = getenv("HOME");


    auto robot = make_shared<SaiModel::SaiModel>(
        home_dir + "/OpenSai/config_folder/robot_files/Rizon4.urdf",
        false
    );


    auto redis_client = SaiCommon::RedisClient();
    redis_client.connect("127.0.0.1", 6379);


    // --- INTERACTIVE PROMPT ---
    cout << "******************************************" << endl;
    cout << "   WELCOME TO THE ROBOT BASKETBALL SIM!   " << endl;
    cout << "******************************************" << endl;
    cout << "Please select a hoop (1-5): ";
    
    int hoop_choice;
    cin >> hoop_choice;
    
    // Validate and set target index (0-indexed)
    if (hoop_choice >= 1 && hoop_choice <= 5) {
        target_idx = hoop_choice - 1;
        cout << "[INIT] Selected Hoop: " << hoop_choice << endl;
    } else {
        target_idx = 0;
        cout << "[WARN] Invalid selection. Defaulting to Hoop 1." << endl;
    }


    SaiCommon::LoopTimer timer(1000.0);


    // -----------------------------
    // Hoops
    // -----------------------------
    vector<Vector3d> hoops = {
        {2.5, -0.6, 1.5},
        {2.5,  0.6, 1.5},
        {3.5, -0.7, 1.5},
        {0.0, -2.0, 1.5},
        {-2.6, -0.3, 1.5}
    };


   


    // -----------------------------
    // State variables
    // -----------------------------
    State state = MOVE;


    VectorXd q_home = VectorXd::Zero(7);
    VectorXd q_throw = VectorXd::Zero(7);


    bool home_set = false;
    double state_time = 0.0;


    cout << "[INIT] Controller started" << endl;


    while (true) {


        timer.waitForNextLoop();
        state_time += 0.001;


        // -----------------------------
        // HEARTBEAT (CRITICAL FIX)
        // -----------------------------
        auto now = chrono::system_clock::now().time_since_epoch().count();
        redis_client.set("sai2::basketball::heartbeat", to_string(now));


        // -----------------------------
        // Read state
        // -----------------------------
        if (!redis_client.exists(JOINT_ANGLES_KEY)) continue;


        VectorXd q = redis_client.getEigen(JOINT_ANGLES_KEY);
        VectorXd dq = redis_client.getEigen(JOINT_VELOCITIES_KEY);


        if (q.size() != 7) continue;


        robot->setQ(q);
        robot->setDq(dq);
        robot->updateModel();


        // -----------------------------
        // Capture home once
        // -----------------------------
        if (!home_set) {
            q_home = q;
            home_set = true;


            q_throw = q_home;


            // tuned throw posture (important for Rizon4)
            q_throw(1) -= 0.8;
            q_throw(2) += 0.4;
            q_throw(3) -= 1.0;
            q_throw(5) += 0.6;


            cout << "[INIT] Home + throw pose set" << endl;
        }


        VectorXd tau = VectorXd::Zero(7);


        // -----------------------------
        // Gains
        // -----------------------------
        VectorXd kp = VectorXd::Constant(7, 200.0);
        VectorXd kv = VectorXd::Constant(7, 30.0);


        // =====================================================
        // STATE MACHINE
        // =====================================================


        switch(state) {


        // -----------------------------
        // MOVE TO THROW POSE
        // -----------------------------

        case MOVE:
        {
            tau = kp.asDiagonal() * (q_throw - q)
                - kv.asDiagonal() * dq;

            
            if ((q_throw - q).norm() < 0.1) {
                cout << "[MOVE] Reached throw pose" << endl;
                state = LOCOMOTION;
                state_time = 0;
            }
            break;
        }

           case RETURN:
        {
            VectorXd kp_return = VectorXd::Constant(7, 400.0); 
    tau = kp_return.asDiagonal() * (q_home - q) - kv.asDiagonal() * dq;


            if ((q_home - q).norm() < 0.1) {
                cout << "[RETURN] Home reached" << endl;
                state = HOLD;
            }
            break;
        }


        case HOLD: {
   // Command the robot to stay at q_throw with PD gains
    // This actively resists movement and gravity
    tau = kp.asDiagonal() * (q_throw - q) - kv.asDiagonal() * dq;
    //tau = VectorXd::Zero(7);

    redis_client.set("sai::sim::rizon4s::gripper", "1"); 
    //cout <<"tau_norm =" << tau.norm() <<endl;
    // Debug
    static int hold_timer = 0;
    if (hold_timer++ % 1000 == 0) {
        cout << "[STATE] Actively holding at target." << endl;
    }
    break;
}
case LOCOMOTION: {
    // 1. Time-based phase (adjust 2.0 to change the speed of the wave)
    double phase = state_time * 2.0; 
    
    // 2. Define a target offset for the joints
    // We oscillate joints 2, 4, and 6 to create a forward "creeping" motion
    VectorXd q_offset = VectorXd::Zero(7);
    q_offset(1) = 0.5 * sin(phase);       // Joint 2
    q_offset(3) = 0.3 * sin(phase - 1.0); // Joint 4 (with phase shift)
    q_offset(5) = 0.2 * cos(phase);       // Joint 6

    // 3. Set the target position relative to home
    VectorXd q_des = q_home + q_offset;

    // 4. PD Control with Gravity Compensation
    // This allows the robot to move while maintaining its balance
    tau = robot->jointGravityVector() + kp.asDiagonal() * (q_des - q) - kv.asDiagonal() * dq;

    // Optional: Switch back to HOLD after 10 seconds of locomotion
    if (state_time > 10.0) {
        state = THROW;
        state_time = 0;
    }
    break;
}

case THROW: {
    // 1. Define the target hoop and release parameters
    redis_client.setEigen("sai2::basketball::target_pos", hoops[target_idx]);
    double release_speed_multiplier = 1.8; // Boost to overcome sim damping

    // 2. Define a "Launch Pose" - angled forward and up
    VectorXd q_launch = q_home;
    q_launch(1) = -0.5; // Shoulder pitch forward
    q_launch(3) = -1.2; // Elbow flex
    q_launch(5) = 0.5;  // Wrist flick

    // 3. Move rapidly to launch pose using high gains
    double duration = 0.4; // Fast strike
    double t = min(state_time / duration, 1.0);
    VectorXd q_des = q_home + (q_launch - q_home) * (3*t*t - 2*t*t*t);
    
    // High gains for the throw phase
    VectorXd kp_throw = VectorXd::Constant(7, 600.0);
    VectorXd kv_throw = VectorXd::Constant(7, 50.0);

    tau = robot->jointGravityVector() + kp_throw.asDiagonal() * (q_des - q) - kv_throw.asDiagonal() * dq;

    // 4. Release Trigger: Release at 80% of the movement (peak velocity)
    if (t > 0.8) {
        redis_client.set("sai2::basketball::release", "1");
        cout << "[THROW] Ball Released!" << endl;
    }

    if (t >= 1.0) {
        state = HOLD;
        state_time = 0;
        // Set q_throw to current q so HOLD keeps it at the finish line
        q_throw = q; 
    }
    break;
}


}
 redis_client.setEigen(JOINT_TORQUES_COMMANDED_KEY, tau);
    }

    return 0;
}
