// ROS2-style wrapper for nav_msgs::msg::pb::Odometry
#pragma once
#include "Odometry.pb.h"

namespace nav_msgs {
namespace msg {
using pb::Odometry;
using pb::OdometryConstSharedPtr = Odometry::ConstSharedPtr;
}}
