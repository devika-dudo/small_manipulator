#ifndef ROS2_CONTROL_DEMO_EXAMPLE_7__JOINT_HPP_
#define ROS2_CONTROL_DEMO_EXAMPLE_7__JOINT_HPP_

#define _USE_MATH_DEFINES
#include <cmath>
#include <string>

class Joint {
public:
    std::string name = "";
    double cmd_position = 0;
    double cmd_velocity = 0;
    double cmd_effort = 0;
    double position = 0;
    double velocity = 0;
    double effort = 0;
    int enc = 0;
    double rads_per_count = 0;
    
    Joint() = default;
    
    Joint(const std::string &joint_name, int counts_per_rev)
    {
        setup(joint_name, counts_per_rev);
    }
    
    void setup(const std::string &joint_name, int counts_per_rev)
    {
        name = joint_name;
        rads_per_count = (2 * M_PI) / counts_per_rev;
    }
    
    void update_from_encoder(int enc_val)
    {
        enc = enc_val;
        position = enc * rads_per_count;
    }
};

#endif  // ROS2_CONTROL_DEMO_EXAMPLE_7__JOINT_HPP_
