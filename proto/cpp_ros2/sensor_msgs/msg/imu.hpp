// ROS2-style wrapper for sensor_msgs::msg::pb::Imu
#pragma once
#include "Imu.pb.h"

namespace sensor_msgs {
namespace msg {
using pb::Imu;
using pb::ImuConstSharedPtr = Imu::ConstSharedPtr;
}}
