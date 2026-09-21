// SPDX-License-Identifier: MIT
// @file viewer_stub.cc
// @brief Stub ViewerSlamInterface implementation (no-op when viewer is disabled).
#include "viewer/viewer_slam_interface.h"

namespace legkilo {

ViewerSlamInterface::ViewerSlamInterface(const std::string& config_file) {
    (void)config_file;
}

ViewerSlamInterface::~ViewerSlamInterface() = default;

void ViewerSlamInterface::start() {}
void ViewerSlamInterface::stop() {}
bool ViewerSlamInterface::shouldTerminate() { return false; }
bool ViewerSlamInterface::consumeSLAMTerminateRequest() { return false; }

void ViewerSlamInterface::insertCurrentKeyframe(int64_t submap_id, const Eigen::Isometry3d& pose,
                                                const CloudVecPtr& cloud,
                                                const std::shared_ptr<std::vector<LidarMatchType>>& match_types) {
    (void)submap_id; (void)pose; (void)cloud; (void)match_types;
}

void ViewerSlamInterface::refreshDrawables() {}

void ViewerSlamInterface::insertFinishedSubmap(int64_t submap_id, const SubmapViewInfo& info) {
    (void)submap_id; (void)info;
}

void ViewerSlamInterface::updateFinishedSubmapPose(const IDPosesPtr& optimized_poses) {
    (void)optimized_poses;
}

void ViewerSlamInterface::insertEdge(int64_t i, int64_t j) {
    (void)i; (void)j;
}

}  // namespace legkilo
