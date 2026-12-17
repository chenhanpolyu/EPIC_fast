#ifndef _UNIT_SPHERE_H
#define _UNIT_SPHERE_H
#include "std_msgs/Empty.h"
#include "lidar_map/ikd_Tree.h"
#include <Eigen/Eigen>
#include <Eigen/StdVector>
#include <geometry_msgs/PoseStamped.h>
#include <memory>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/Odometry.h>
#include <omp.h>
#include <opencv2/opencv.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/range_image/range_image.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Float32.h>
#include <cmath>
#include <cstdint>
#include <shared_mutex>
#include <unordered_set>
using PointType = pcl::PointXYZ;
using PointVector = KD_TREE<PointType>::PointVector;
using namespace std;

template <typename PointType> class KD_TREE;

namespace fast_planner {
struct LIOInterfaceParam;
struct LIOInterfaceData;

// 调试日志总开关: 由参数 ~debug_log / /debug_log (默认 false) 控制。
// 仿真调试时把它设为 true 可以看到详细的诊断信息; 部署时保持 false 即可,
// 代码里所有详细诊断日志都用 if (debugLogEnabled()) 包起来。
inline bool debugLogEnabled() {
  static const bool enabled = []() {
    bool v = false;
    ros::param::param<bool>("~debug_log", v, false);
    if (!v)
      ros::param::param<bool>("/debug_log", v, false);
    return v;
  }();
  return enabled;
}

// 可视化总开关: 由参数 ~enable_viz / /enable_viz (默认 false) 控制。
// 仿真/调试时设为 true 才能在 RViz 看到虚拟门、坐标轴、拓扑图、飞行走廊等;
// 真机部署保持 false, 可以省掉每帧构造/序列化 MarkerArray 的算力。
inline bool vizEnabled() {
  static const bool enabled = []() {
    bool v = false;
    ros::param::param<bool>("~enable_viz", v, false);
    if (!v)
      ros::param::param<bool>("/enable_viz", v, false);
    return v;
  }();
  return enabled;
}

class LocalSphere {
public:
  Eigen::Vector3f PreSphereCenter;
  std::vector<double> PreSphere;

  LocalSphere() {};
  ~LocalSphere() {};
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// A virtual door is a circular planar patch (a disk) defined by its center, its
// radius and the unit normal of its plane. During exploration the global path is
// not allowed to cross any of these disks, which keeps the vehicle inside a
// tunnel / underground roadway and prevents it from flying out of the entrance.
struct VirtualDoor {
  Eigen::Vector3f center_;
  float radius_;
  Eigen::Vector3f normal_; // unit normal of the disk plane
};

class LIOInterface {
public:
  typedef std::shared_ptr<LIOInterface> Ptr;
  LIOInterface();
  ~LIOInterface();
  void init(ros::NodeHandle &nh);
  bool IsInBox(const Eigen::Vector3f &pos);
  bool IsInBox(const PointType &pos);
  bool IsInMap(const Eigen::Vector3f &pos);
  bool IsInMap(const PointType &pos);

  // When set to false the virtual door constraint is temporarily ignored (used
  // while the vehicle flies to the preset exploration start point, which may
  // require passing through a door from outside the tunnel).
  bool enable_virtual_door_check_ = true;
  // True if the segment p1->p2 crosses any configured virtual door disk.
  bool isSegmentCrossDoor(const Eigen::Vector3f &p1,
                          const Eigen::Vector3f &p2) const;
  // True if any segment of the polyline path crosses a virtual door disk.
  bool isPathCrossDoor(const std::vector<Eigen::Vector3f> &path) const;
  // True if there are observed obstacle/floor points directly below pt.
  bool hasObservedFloorBelow(const Eigen::Vector3f &pt, float xy_half = 0.35f,
                             float min_below = 0.15f, float max_below = 2.4f,
                             int min_pts = 2);
  // True if moving p1->p2 descends steeper than max_descent_angle_deg_ (+margin)
  // with vertical drop exceeding min_dz AND no observed floor below p2.
  // Directed: upward motion is allowed.
  bool isSegmentSteepDescent(const Eigen::Vector3f &p1,
                             const Eigen::Vector3f &p2,
                             float min_dz = 0.30f,
                             float angle_margin_deg = 0.0f);
  // True if any consecutive segment or monotonic-descent run descends too steeply
  // into space with no observed floor below the target.
  bool isPathSteepDescent(const std::vector<Eigen::Vector3f> &path,
                          float min_dz = 0.30f,
                          float angle_margin_deg = 0.0f);

  double getDisToOcc(const PointType &pt);
  double getDisToOcc(const Eigen::Vector3f &pt);
  double getDisToOcc(const Eigen::Vector3d &pt);
  void KNN(const PointType &pt, int k, PointVector &pts, vector<float> &dis, double max_dist = 10.0);
  void boxSearch(const Eigen::Vector3f &min, const Eigen::Vector3f &max,
                 PointVector &pts);
  void updateCloudMapOdometry(const sensor_msgs::PointCloud2ConstPtr &msg,
                              const nav_msgs::Odometry::ConstPtr &odom_);
  unique_ptr<LIOInterfaceParam> lp_;
  unique_ptr<LIOInterfaceData> ld_;

private:
  typedef message_filters::sync_policies::ApproximateTime<
      sensor_msgs::PointCloud2, nav_msgs::Odometry>
      SyncPolicyCloudOdom;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyCloudOdom>>
      SynchronizerCloudOdom;
  shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> cloud_sub_;
  shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> odom_sub_;
  SynchronizerCloudOdom sync_cloud_odom_;
  ros::Publisher update_trigger_puber_;

  KD_TREE<PointType> ikd_Tree_map;

  mutable std::shared_timed_mutex floor_cache_mtx_;
  std::unordered_set<uint64_t> observed_floor_voxels_;
  static inline uint64_t packFloorVoxelKey(const Eigen::Vector3f &pt) {
    const int64_t gx = static_cast<int64_t>(std::floor(pt.x() * 4.0f));
    const int64_t gy = static_cast<int64_t>(std::floor(pt.y() * 4.0f));
    const int64_t gz = static_cast<int64_t>(std::floor(pt.z() * 4.0f));
    const uint64_t ux = static_cast<uint64_t>(gx & 0x1FFFFF);
    const uint64_t uy = static_cast<uint64_t>(gy & 0x1FFFFF);
    const uint64_t uz = static_cast<uint64_t>(gz & 0x1FFFFF);
    return (ux << 42) | (uy << 21) | uz;
  }

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// constant
struct LIOInterfaceParam {
  Eigen::Vector3f global_box_min_boundary_, global_box_max_boundary_;
  Eigen::Vector3f global_map_min_boundary_, global_map_max_boundary_;
  int box_num_;
  int dead_area_num_;
  vector<Eigen::Vector3f> global_box_min_boundary_vec_;
  vector<Eigen::Vector3f> global_box_max_boundary_vec_;
  vector<Eigen::Vector3f> dead_area_min_boundary_vec_;
  vector<Eigen::Vector3f> dead_area_max_boundary_vec_;
  double lidar_pitch_;

  double max_ray_length_;
  double fov_up, fov_down;
  double fov_vp_up, fov_vp_down;
  double max_descent_angle_deg_ = 30.0;
  float max_descent_tan_ = 0.57735f; // tan(30 deg), <=0 disables

  // virtual doors (circular patches) that the global path must not cross
  int virtual_door_num_ = 0;
  // safety margin added to the door radius when testing a crossing
  float virtual_door_margin_ = 0.0f;
  std::vector<VirtualDoor> virtual_doors_;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// variable
struct LIOInterfaceData {
  bool map_update;
  bool first_map_flag_;
  Eigen::Vector3f lidar_pose_;
  Eigen::Quaternionf lidar_q_;
  Eigen::Vector3f lidar_vel_;
  pcl::PointCloud<pcl::PointXYZ> lidar_cloud_;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

inline bool LIOInterface::IsInBox(const Eigen::Vector3f &pos) {
  auto inbox = [&](const Eigen::Vector3f &pt, const Eigen::Vector3f &min,
                   const Eigen::Vector3f &max) -> bool {
    for (int i = 0; i < 3; i++) {
      if (pt(i) < min(i) || pt(i) > max(i))
        return false;
    }
    return true;
  };

  for (int i = 0; i < lp_->dead_area_num_; i++) {
    Eigen::Vector3f min_ = lp_->dead_area_min_boundary_vec_[i];
    Eigen::Vector3f max_ = lp_->dead_area_max_boundary_vec_[i];
    if (inbox(pos, min_, max_))
      return false;
  }

  for (int i = 0; i < lp_->box_num_; i++) {
    Eigen::Vector3f min_ = lp_->global_box_min_boundary_vec_[i];
    Eigen::Vector3f max_ = lp_->global_box_max_boundary_vec_[i];
    if (inbox(pos, min_, max_))
      return true;
  }
  return false;
}
inline bool LIOInterface::IsInMap(const Eigen::Vector3f &pos) {
  if (pos(0) < lp_->global_map_min_boundary_(0) + 1e-4 ||
      pos(1) < lp_->global_map_min_boundary_(1) + 1e-4 ||
      pos(2) < lp_->global_map_min_boundary_(2) + 1e-4)
    return false;
  if (pos(0) > lp_->global_map_max_boundary_(0) - 1e-4 ||
      pos(1) > lp_->global_map_max_boundary_(1) - 1e-4 ||
      pos(2) > lp_->global_map_max_boundary_(2) - 1e-4)
    return false;
  return true;
}

inline bool LIOInterface::IsInBox(const PointType &pos) {
  Eigen::Vector3f p(pos.x, pos.y, pos.z);
  return IsInBox(p);
}

inline bool LIOInterface::IsInMap(const PointType &pos) {
  if (pos.x < lp_->global_map_min_boundary_(0) + 1e-4 ||
      pos.y < lp_->global_map_min_boundary_(1) + 1e-4 ||
      pos.z < lp_->global_map_min_boundary_(2) + 1e-4)
    return false;
  if (pos.x > lp_->global_map_max_boundary_(0) - 1e-4 ||
      pos.y > lp_->global_map_max_boundary_(1) - 1e-4 ||
      pos.z > lp_->global_map_max_boundary_(2) - 1e-4)
    return false;
  return true;
}

inline bool LIOInterface::isSegmentCrossDoor(const Eigen::Vector3f &p1,
                                             const Eigen::Vector3f &p2) const {
  if (!enable_virtual_door_check_ || !lp_ || lp_->virtual_doors_.empty())
    return false;
  for (const auto &door : lp_->virtual_doors_) {
    // signed distance of the two endpoints to the door plane
    const float d1 = door.normal_.dot(p1 - door.center_);
    const float d2 = door.normal_.dot(p2 - door.center_);
    // both endpoints strictly on the same side -> the segment cannot cross
    if ((d1 > 1e-6f && d2 > 1e-6f) || (d1 < -1e-6f && d2 < -1e-6f))
      continue;
    const float denom = d1 - d2;
    if (std::fabs(denom) < 1e-9f) // (anti-)parallel to the door plane
      continue;
    float t = d1 / denom;
    if (t < 0.0f)
      t = 0.0f;
    if (t > 1.0f)
      t = 1.0f;
    const Eigen::Vector3f q = p1 + t * (p2 - p1); // intersection with the plane
    if ((q - door.center_).norm() <=
        door.radius_ + lp_->virtual_door_margin_ + 1e-6f)
      return true;
  }
  return false;
}

inline bool
LIOInterface::isPathCrossDoor(const std::vector<Eigen::Vector3f> &path) const {
  if (!enable_virtual_door_check_ || !lp_ || lp_->virtual_doors_.empty())
    return false;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    if (isSegmentCrossDoor(path[i], path[i + 1]))
      return true;
  }
  return false;
}

inline bool LIOInterface::isSegmentSteepDescent(
    const Eigen::Vector3f &p1, const Eigen::Vector3f &p2, float min_dz,
    float angle_margin_deg) {
  if (!lp_ || lp_->max_descent_angle_deg_ <= 0.0)
    return false;
  const float dz = p2.z() - p1.z();
  if (dz >= -min_dz)
    return false;
  const float max_tan =
      (angle_margin_deg <= 0.0f)
          ? lp_->max_descent_tan_
          : static_cast<float>(std::tan(
                (lp_->max_descent_angle_deg_ + angle_margin_deg) * M_PI / 180.0));
  if (max_tan <= 0.0f)
    return false;
  const float dxy = (p2.head<2>() - p1.head<2>()).norm();
  if ((-dz) <= dxy * max_tan)
    return false;
  // Descending above an already-observed floor is safe (e.g. backing out of a
  // dead end); only block steep dives into unscanned blind space.
  return !hasObservedFloorBelow(p2);
}

inline bool LIOInterface::isPathSteepDescent(
    const std::vector<Eigen::Vector3f> &path, float min_dz,
    float angle_margin_deg) {
  if (!lp_ || lp_->max_descent_angle_deg_ <= 0.0 || path.size() < 2)
    return false;
  size_t desc_start = 0;
  for (size_t i = 1; i < path.size(); ++i) {
    if (isSegmentSteepDescent(path[i - 1], path[i], min_dz, angle_margin_deg))
      return true;
    if (path[i].z() >= path[i - 1].z()) {
      desc_start = i;
    } else if (isSegmentSteepDescent(path[desc_start], path[i], min_dz,
                                     angle_margin_deg)) {
      return true;
    }
  }
  return false;
}

} // namespace fast_planner
#endif
