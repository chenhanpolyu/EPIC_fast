/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2023-12-21 21:31:51
 * @LastEditTime: 2024-03-10 11:39:33
 * @Description:
 * @
 * @Copyright (c) 2023 by ning-zelin, All Rights Reserved.
 */

#ifndef _EXPLORATION_MANAGER_H_
#define _EXPLORATION_MANAGER_H_

#include <Eigen/Eigen>
#include <atomic>
#include <frontier_manager/frontier_manager.h>
#include <memory>
#include <mutex>
#include <omp.h>
#include <opencv2/opencv.hpp>
#include <pointcloud_topo/graph.h>
#include <plan_manage/planner_manager.h>
#include <ros/ros.h>
#include <unordered_map>
#include <vector>
using Eigen::Vector3d;
using std::shared_ptr;
using std::unique_ptr;
using std::vector;

namespace fast_planner {
class EDTEnvironment;
class SDFMap;
class FastPlannerManager;
struct ExplorationParam;
struct ExplorationData;

enum EXPL_RESULT { NO_FRONTIER, FAIL, START_FAIL, SUCCEED };

class FastExplorationManager {
public:
  typedef shared_ptr<FastExplorationManager> Ptr;
  FastExplorationManager();
  ~FastExplorationManager();
  shared_ptr<ExplorationData> ed_;
  shared_ptr<ExplorationParam> ep_;
  ros::Timer frontier_timer_;
  FrontierManager::Ptr frontier_manager_ptr_;
  double goal_yaw;

  shared_ptr<FastPlannerManager> planner_manager_;
  // ViewpointForest::Ptr vps_forest_;
  double getPathCost(TopoNode::Ptr &n1, Eigen::Vector3d v1, float &yaw1, TopoNode::Ptr &n2, float &yaw2);
  double getPathCostWithoutTopo(TopoNode::Ptr &n1, Eigen::Vector3d v1, float &yaw1, TopoNode::Ptr &n2, float &yaw2);
  void initialize(ros::NodeHandle &nh, FrontierManager::Ptr frt_manager,
                  FastPlannerManager::Ptr planner_manager);
  int planGlobalPath(const Vector3d &pos, const Vector3d &vel, const Eigen::Vector3d &home, bool task_time_out);
  void solveLHK(Eigen::MatrixXd &cost_mat, vector<int> &indices);

  void surfaceFrtCalllback(const ros::TimerEvent &e);
  void goalCallback(const geometry_msgs::PoseStampedConstPtr &msg);
  void updateGoalNode();
  bool adoptGoalNodeEdges(const TopoNode::Ptr &src_node);
  void markGoalFailed(const Eigen::Vector3f &goal, double ttl_sec = 45.0);
  bool isGoalFailed(const Eigen::Vector3f &goal, const ros::Time &now) const;

private:
  struct PathCacheKey {
    Eigen::Vector3i a;
    Eigen::Vector3i b;
    bool operator==(const PathCacheKey &o) const {
      return a == o.a && b == o.b;
    }
  };
  struct PathCacheKeyHash {
    std::size_t operator()(const PathCacheKey &k) const {
      std::size_t h = 0;
      auto mix = [&](int v) {
        h ^= std::hash<int>{}(v) + 0x9e3779b9 + (h << 6) + (h >> 2);
      };
      mix(k.a.x()); mix(k.a.y()); mix(k.a.z());
      mix(k.b.x()); mix(k.b.y()); mix(k.b.z());
      return h;
    }
  };
  struct PathCacheEntry {
    std::vector<Eigen::Vector3f> path; // stored in canonical a -> b order
    double length = 0.0;               // weighted topological path length
    ros::Time stamp;
    bool reachable = true;
  };
  std::mutex path_cache_mtx_;
  std::unordered_map<PathCacheKey, PathCacheEntry, PathCacheKeyHash> path_cache_;
  std::atomic<uint64_t> cache_hits_{0};
  std::atomic<uint64_t> cache_misses_{0};
  double path_cache_res_ = 0.25;
  double path_cache_ttl_ = 15.0;
  double path_cache_neg_ttl_ = 1.0;
  size_t path_cache_max_entries_ = 4096;
  struct FailedGoalEntry {
    Eigen::Vector3f pos;
    ros::Time stamp;
    double ttl = 45.0;
  };
  std::vector<FailedGoalEntry> failed_goals_;
};

} // namespace fast_planner

#endif