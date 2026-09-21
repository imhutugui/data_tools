// SPDX-License-Identifier: MIT
// @file kinematics.h
// @brief Kinematic processing (ROS-independent, for KILO mode).
#ifndef STANDALONE_KINEMATICS_H_
#define STANDALONE_KINEMATICS_H_

#include <cmath>
#include <memory>

#include <glog/logging.h>

#include "common/math_utils.hpp"
#include "common/sensor_types.hpp"

namespace legkilo {

class ContactDetector {
   public:
    ContactDetector() = default;
    explicit ContactDetector(double T_on, double T_off) : T_on_(T_on), T_off_(T_off) {}
    bool update(double foot_force) {
        if (foot_force > T_on_) {
            contact_ = true;
        } else if (foot_force < T_off_) {
            contact_ = false;
        }
        return contact_;
    }

   private:
    double T_on_ = 1.0;
    double T_off_ = 0.0;
    bool contact_ = true;
};

struct KinematicsConfig {
    double leg_offset_x = 0.0;
    double leg_offset_y = 0.0;
    double leg_calf_length = 0.0;
    double leg_thigh_length = 0.0;
    double leg_thigh_offset = 0.0;
    double contact_force_threshold_up = 10.0;
    double contact_force_threshold_down = 5.0;
};

class Kinematics {
   public:
    explicit Kinematics(const KinematicsConfig& config)
        : ox_(config.leg_offset_x),
          oy_(config.leg_offset_y),
          lc_(config.leg_calf_length),
          lt_(config.leg_thigh_length),
          d_(config.leg_thigh_offset) {
        const double T_on = config.contact_force_threshold_up;
        const double T_off = config.contact_force_threshold_down;
        for (int i = 0; i < 4; ++i) { contacts_[i] = ContactDetector(T_on, T_off); }
    }

    // Process high state data (standalone version, takes direct kinematic data)
    void processKinImu(double timestamp, const double acc[3], const double gyr[3],
                       const double foot_force[4], const double (&motor_q)[12],
                       const double (&motor_dq)[12], common::KinImuMeas& kin_imu_meas);

   private:
    void caculateFootPosVel(const double (&foot_angle)[4][3], const double (&foot_angle_vel)[4][3],
                            double (&foot_pos)[4][3], double (&foot_vel)[4][3]);

    double ox_;  // leg offset x
    double oy_;  // leg offset y
    double lc_;  // calf length
    double lt_;  // thigh length
    double d_;   // thigh offset
    ContactDetector contacts_[4];
};

}  // namespace legkilo

#endif  // STANDALONE_KINEMATICS_H_
