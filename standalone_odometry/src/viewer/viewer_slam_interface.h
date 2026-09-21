// SPDX-License-Identifier: MIT
// @file viewer_stub.h
// @brief Stub ViewerSlamInterface for when IRIDESCENCE is not available.
#ifndef STANDALONE_VIEWER_INTERFACE_STUB_H_
#define STANDALONE_VIEWER_INTERFACE_STUB_H_

#include <memory>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "common/pcl_types.h"

namespace legkilo {

using IDPoses = std::vector<std::pair<int64_t, Eigen::Isometry3d>>;
using IDPosesPtr = std::shared_ptr<IDPoses>;
using CloudVec = std::vector<Eigen::Vector3f>;
using CloudVecPtr = std::shared_ptr<CloudVec>;

// Forward declare types used by the viewer interface
struct SubmapViewInfo {
    Eigen::Isometry3d origin;
    std::vector<Eigen::Isometry3d, Eigen::aligned_allocator<Eigen::Isometry3d>> frame_poses;
    CloudVecPtr cloud;
};

class ViewerSlamInterface {
   public:
    ViewerSlamInterface(const std::string& config_file);
    ~ViewerSlamInterface();

    void start();
    void stop();
    bool shouldTerminate();
    bool consumeSLAMTerminateRequest();

    // Called from backend
    void insertCurrentKeyframe(int64_t submap_id, const Eigen::Isometry3d& pose,
                               const CloudVecPtr& cloud,
                               const std::shared_ptr<std::vector<LidarMatchType>>& match_types);
    void refreshDrawables();
    void insertFinishedSubmap(int64_t submap_id, const SubmapViewInfo& info);
    void updateFinishedSubmapPose(const IDPosesPtr& optimized_poses);
    void insertEdge(int64_t i, int64_t j);
};

}  // namespace legkilo

#endif  // STANDALONE_VIEWER_STUB_H_
