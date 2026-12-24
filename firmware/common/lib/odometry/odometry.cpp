// Copyright (c) 2021 Juan Miguel Jimeno
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "odometry.h"

Odometry::Odometry():
    x_pos_(0.0),
    y_pos_(0.0),
    heading_(0.0)
{
    odom_msg_.header.frame_id = micro_ros_string_utilities_set(odom_msg_.header.frame_id, "odom");
    odom_msg_.child_frame_id = micro_ros_string_utilities_set(odom_msg_.child_frame_id, "base_footprint");
}

// Both of these are called from setup(), NOT from the constructor.
// `Odometry odometry;` was a global in main.cpp, built during static
// initialisation -- which runs before the flash partition API is usable,
// exactly as initSyslog() documents. Reading the env there silently returned
// nothing, and the board published the compiled-in 1e-4 while its env said
// 0.011. Caught on a Pico 2, 2026-09-21.

// The robot's namespace, onto the frames. The constructor stamps the plain
// names, which are right for a robot without a prefix; this replaces them once
// the env is readable. A namespaced robot that kept stamping "odom" would name
// a frame absent from its own TF tree -- robot_state_publisher has published
// "<prefix>/odom" -- and its EKF would ignore every message it sent, silently.
// Found on the two-robot bench, 2026-09-21.
void Odometry::applyEnvFrames()
{
    odom_msg_.header.frame_id =
        micro_ros_string_utilities_set(odom_msg_.header.frame_id, envPrefixed("odom"));
    odom_msg_.child_frame_id =
        micro_ros_string_utilities_set(odom_msg_.child_frame_id, envPrefixed("base_footprint"));
}

// The covariances, for the same timing reason.
void Odometry::applyEnvCovariance()
{
    // Wheel odometry's uncertainty is a property of THIS robot's encoders,
    // wheels and floor, so it belongs in the env with the rest of the
    // configuration rather than baked into the image.
    envFloatVec("pose_cov", pose_cov_, 6);
    envFloatVec("twist_cov", twist_cov_, 6);
}

void Odometry::update(float vel_dt, float linear_vel_x, float linear_vel_y, float angular_vel_z)
{
    float delta_heading = angular_vel_z * vel_dt; //radians
    float cos_h = cosf(heading_);
    float sin_h = sinf(heading_);
    float delta_x = (linear_vel_x * cos_h - linear_vel_y * sin_h) * vel_dt; //m
    float delta_y = (linear_vel_x * sin_h + linear_vel_y * cos_h) * vel_dt; //m

    //calculate current position of the robot
    x_pos_ += delta_x;
    y_pos_ += delta_y;
    heading_ += delta_heading;

    //calculate robot's heading in quaternion angle
    //ROS has a function to calculate yaw in quaternion angle
    float q[4];
    euler_to_quat(0, 0, heading_, q);

    //robot's position in x,y, and z
    odom_msg_.pose.pose.position.x = x_pos_;
    odom_msg_.pose.pose.position.y = y_pos_;
    odom_msg_.pose.pose.position.z = 0.0;

    //robot's heading in quaternion
    odom_msg_.pose.pose.orientation.x = (double) q[1];
    odom_msg_.pose.pose.orientation.y = (double) q[2];
    odom_msg_.pose.pose.orientation.z = (double) q[3];
    odom_msg_.pose.pose.orientation.w = (double) q[0];

    odom_msg_.pose.covariance[0] = pose_cov_[0];
    odom_msg_.pose.covariance[7] = pose_cov_[1];
    odom_msg_.pose.covariance[14] = pose_cov_[2];
    odom_msg_.pose.covariance[21] = pose_cov_[3];
    odom_msg_.pose.covariance[28] = pose_cov_[4];
    odom_msg_.pose.covariance[35] = pose_cov_[5];

    //linear speed from encoders
    odom_msg_.twist.twist.linear.x = linear_vel_x;
    odom_msg_.twist.twist.linear.y = linear_vel_y;
    odom_msg_.twist.twist.linear.z = 0.0;

    //angular speed from encoders
    odom_msg_.twist.twist.angular.x = 0.0;
    odom_msg_.twist.twist.angular.y = 0.0;
    odom_msg_.twist.twist.angular.z = angular_vel_z;

    odom_msg_.twist.covariance[0] = twist_cov_[0];
    odom_msg_.twist.covariance[7] = twist_cov_[1];
    odom_msg_.twist.covariance[14] = twist_cov_[2];
    odom_msg_.twist.covariance[21] = twist_cov_[3];
    odom_msg_.twist.covariance[28] = twist_cov_[4];
    odom_msg_.twist.covariance[35] = twist_cov_[5];
}

nav_msgs__msg__Odometry Odometry::getData()
{
    return odom_msg_;
}

const void Odometry::euler_to_quat(float roll, float pitch, float yaw, float* q)
{
    if (roll == 0.0f && pitch == 0.0f) {
        // Yaw only: the general formula below reduces to this, and the
        // sole caller (update()) always passes roll=pitch=0. Two float
        // trig calls instead of six double ones (software FP on
        // RP2040); moveBase 696 -> 610 us on bench hardware, pico ctrl 5 ms.
        q[0] = cosf(yaw * 0.5f);
        q[1] = 0.0f;
        q[2] = 0.0f;
        q[3] = sinf(yaw * 0.5f);
        return;
    }
    float cy = cosf(yaw * 0.5f);
    float sy = sinf(yaw * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);

    q[0] = cy * cp * cr + sy * sp * sr;
    q[1] = cy * cp * sr - sy * sp * cr;
    q[2] = sy * cp * sr + cy * sp * cr;
    q[3] = sy * cp * cr - cy * sp * sr;
}
