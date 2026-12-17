/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2024-02-25 15:00:51
 * @LastEditTime: 2024-03-12 22:15:11
 * @Description:
 * @
 * @Copyright (c) 2024 by ning-zelin, All Rights Reserved.
 */

#include <boost/lexical_cast.hpp>
#include <epic_planner/expl_data.h>
#include <epic_planner/fast_exploration_manager.h>
#include <fstream>
#include <iostream>
#include <lkh_tsp_solver/lkh_interface.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <plan_manage/planner_manager.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <visualization_msgs/Marker.h>
using namespace std;
using namespace Eigen;

namespace fast_planner {
// SECTION interfaces for setup and query

FastExplorationManager::FastExplorationManager() {}

FastExplorationManager::~FastExplorationManager() {}

void FastExplorationManager::initialize(
    ros::NodeHandle &nh, FrontierManager::Ptr frt_manager,
    FastPlannerManager::Ptr planner_manager) {

  frontier_manager_ptr_ = frt_manager;
  planner_manager_ = planner_manager;

  ed_.reset(new ExplorationData);
  ep_.reset(new ExplorationParam);
  ed_->next_goal_node_ = make_shared<TopoNode>();

  ep_->a_avg_ = tan(planner_manager_->gcopter_config_->maxTiltAngle) *
                planner_manager_->gcopter_config_->gravAcc;
  ep_->v_max_ = planner_manager_->gcopter_config_->maxVelMag;
  ep_->yaw_v_max_ = planner_manager_->gcopter_config_->yaw_max_vel;
  nh.param("exploration/tsp_dir", ep_->tsp_dir_, string("null"));
  nh.getParam("viewpoint_param/global_viewpoint_num",
              ep_->global_viewpoint_num_);
  nh.getParam("view_graph", ep_->view_graph_);
  nh.getParam("viewpoint_param/local_viewpoint_num", ep_->local_viewpoint_num_);
  nh.getParam("global_planning/w_vdir", ep_->w_vdir_);
  nh.getParam("global_planning/w_yawdir", ep_->w_yawdir_);
  Eigen::Vector3d origin, size;
  ofstream par_file(ep_->tsp_dir_ + "/single.par");
  par_file << "PROBLEM_FILE = " << ep_->tsp_dir_ << "/single.tsp\n";
  par_file << "GAIN23 = NO\n";
  par_file << "MOVE_TYPE = 2\n";
  par_file << "OUTPUT_TOUR_FILE =" << ep_->tsp_dir_ << "/single.txt\n";
  par_file << "RUNS = 10\n";
  ros::Duration(1.0).sleep();
}

void FastExplorationManager::goalCallback(
    const geometry_msgs::PoseStampedConstPtr &msg) {
  // 提取四元数
  double roll, pitch;
  tf::Quaternion quat;
  tf::quaternionMsgToTF(msg->pose.orientation, quat);

  // 将四元数转换为Euler角
  tf::Matrix3x3(quat).getRPY(roll, pitch, goal_yaw);
}

double FastExplorationManager::getPathCost(TopoNode::Ptr &n1,
                                           Eigen::Vector3d v1, float &yaw1,
                                           TopoNode::Ptr &n2, float &yaw2) {
  auto estimateCost = [&](TopoNode::Ptr &n1, Eigen::Vector3d v1, float &yaw1,
                          TopoNode::Ptr &n2, float &yaw2, int res,
                          vector<Eigen::Vector3f> &path) -> double {
    double len_cost, yaw_cost, dir_cost;
    len_cost = yaw_cost = dir_cost = 0.0;
    if (res == BubbleAstar::NO_PATH)
      return 2e3 + (n1->center_ - n2->center_)
                       .norm(); // 使用一个大的时间值表示无法到达
    if (res == BubbleAstar::START_FAIL || res == BubbleAstar::END_FAIL)
      return 2e3 +
             (n1->center_ - n2->center_).norm(); // 同上，用于不同的错误情况

    len_cost = 0.0;
    for (int i = 0; i < path.size() - 1; ++i)
      len_cost += ((path[i + 1] - path[i]).norm() +
                   0.5 * fabs(path[i + 1].z() - path[i].z()));
    len_cost /= (ep_->v_max_ / 2.0);

    if (v1.norm() > 1e-3) {
      Eigen::Vector3f dir = n2->center_ - n1->center_;
      if (path.size() >= 2) {
        for (size_t k = 1; k < path.size(); ++k) {
          Eigen::Vector3f seg = path[k] - path[0];
          if (seg.norm() >= 0.5f) {
            dir = seg;
            break;
          }
        }
      }
      double lenNext = (n2->center_ - n1->center_).norm();
      float yaw1 = atan2(dir.y(), dir.x());
      float yaw2 = atan2(v1.y(), v1.x());
      float diff = yaw1 - yaw2;
      while (diff > M_PI)
        diff -= 2.0 * M_PI;
      while (diff < -M_PI)
        diff += 2.0 * M_PI;
      double dxy = dir.head(2).norm();
      double vertical_angle =
          dxy > 1e-3 ? pcl::rad2deg(atan(dir.z() / dxy))
                     : (dir.z() < 0 ? -90.0 : 90.0);
      dir_cost = ep_->w_vdir_ * (std::max(1.0, v1.norm()) * fabs(diff) +
      (fabs(diff) / planner_manager_->gcopter_config_->yaw_max_vel)) +
      (lenNext < 0.15 ? 1e3 : 0.0) +
      (vertical_angle < (-32.0) ? 1e3 : 0.0);
    }

    // if (path.size() >= 2) {
    //   planner_manager_->calculateTimelb(path, yaw1, yaw2, yaw_cost);
    //   yaw_cost *= ep_->w_yawdir_;
    // }

    return len_cost + dir_cost;
    // return len_cost + dir_cost;
  };
  auto quantize = [&](const Eigen::Vector3f &p) -> Eigen::Vector3i {
    return Eigen::Vector3i(
        static_cast<int>(std::floor(p.x() / path_cache_res_)),
        static_cast<int>(std::floor(p.y() / path_cache_res_)),
        static_cast<int>(std::floor(p.z() / path_cache_res_)));
  };
  auto lessVec = [](const Eigen::Vector3i &a, const Eigen::Vector3i &b) {
    if (a.x() != b.x()) return a.x() < b.x();
    if (a.y() != b.y()) return a.y() < b.y();
    return a.z() < b.z();
  };

  Eigen::Vector3i k1 = quantize(n1->center_);
  Eigen::Vector3i k2 = quantize(n2->center_);
  bool reversed = false;
  PathCacheKey key{k1, k2};
  if (lessVec(k2, k1)) {
    key = PathCacheKey{k2, k1};
    reversed = true;
  }

  vector<Eigen::Vector3f> path;
  int res = BubbleAstar::NO_PATH;
  bool hit = false;
  const ros::Time now = ros::Time::now();
  const double safe_d = planner_manager_->parallel_path_finder_->safe_distance_;

  if (k1 != k2) {
    PathCacheEntry cached;
    bool found = false;
    {
      std::lock_guard<std::mutex> lk(path_cache_mtx_);
      auto it = path_cache_.find(key);
      if (it != path_cache_.end()) {
        const double entry_ttl =
            it->second.reachable ? path_cache_ttl_ : path_cache_neg_ttl_;
        if ((now - it->second.stamp).toSec() <= entry_ttl) {
          cached = it->second;
          found = true;
        } else {
          path_cache_.erase(it);
        }
      }
    }
    if (found) {
      if (!cached.reachable) {
        hit = true;
        cache_hits_++;
        res = BubbleAstar::NO_PATH;
      } else {
        bool clear = true;
        for (const auto &pt : cached.path) {
          if (planner_manager_->lidar_map_interface_->getDisToOcc(pt) < safe_d) {
            clear = false;
            break;
          }
        }
        if (!clear) {
          std::lock_guard<std::mutex> lk(path_cache_mtx_);
          path_cache_.erase(key);
        } else {
          hit = true;
          cache_hits_++;
          path = cached.path;
          if (reversed) {
            std::reverse(path.begin(), path.end());
          }
          res = BubbleAstar::REACH_END;
          if (planner_manager_->lidar_map_interface_->isPathCrossDoor(path) ||
              planner_manager_->lidar_map_interface_->isPathSteepDescent(path, 0.30f)) {
            res = BubbleAstar::NO_PATH;
          }
        }
      }
    }
  }

  if (!hit) {
    cache_misses_++;
    res = planner_manager_->fast_searcher_->topoSearch(n1, n2, 1e-2, path);
    if (res == BubbleAstar::REACH_END &&
        planner_manager_->lidar_map_interface_->isPathCrossDoor(path)) {
      res = BubbleAstar::NO_PATH;
    }
    if (res == BubbleAstar::REACH_END &&
        planner_manager_->lidar_map_interface_->isPathSteepDescent(path, 0.30f)) {
      res = BubbleAstar::NO_PATH;
    }
    if (res == BubbleAstar::REACH_END && k1 != k2 && path.size() >= 2) {
      double wlen = 0.0;
      for (size_t i = 0; i + 1 < path.size(); ++i) {
        wlen += (path[i + 1] - path[i]).norm() +
                0.5 * std::fabs(path[i + 1].z() - path[i].z());
      }
      vector<Eigen::Vector3f> stored_path = path;
      if (reversed) {
        std::reverse(stored_path.begin(), stored_path.end());
      }
      std::lock_guard<std::mutex> lk(path_cache_mtx_);
      if (path_cache_.size() >= path_cache_max_entries_) {
        for (auto it = path_cache_.begin(); it != path_cache_.end();) {
          const double entry_ttl =
              it->second.reachable ? path_cache_ttl_ : path_cache_neg_ttl_;
          if ((now - it->second.stamp).toSec() > entry_ttl) {
            it = path_cache_.erase(it);
          } else {
            ++it;
          }
        }
        if (path_cache_.size() >= path_cache_max_entries_) {
          path_cache_.clear();
        }
      }
      path_cache_[key] =
          PathCacheEntry{std::move(stored_path), wlen, now, true};
    } else if (res == BubbleAstar::NO_PATH && k1 != k2) {
      std::lock_guard<std::mutex> lk(path_cache_mtx_);
      if (path_cache_.size() < path_cache_max_entries_) {
        path_cache_[key] = PathCacheEntry{{}, 0.0, now, false};
      }
    }
  }
  return estimateCost(n1, v1, yaw1, n2, yaw2, res, path);
}

double FastExplorationManager::getPathCostWithoutTopo(TopoNode::Ptr &n1,
                                                      Eigen::Vector3d v1,
                                                      float &yaw1,
                                                      TopoNode::Ptr &n2,
                                                      float &yaw2) {
  vector<Eigen::Vector3f> path;
  int res = planner_manager_->parallel_path_finder_->search(
      n1->center_, n2->center_, path, 1.0, false);
  if (res != ParallelBubbleAstar::REACH_END)
    return 2e3;
  double cost;
  planner_manager_->parallel_path_finder_->calculatePathCost(path, cost);
  return cost;
}

int FastExplorationManager::planGlobalPath(const Eigen::Vector3d &pos,
                                           const Eigen::Vector3d &vel,
                                           const Eigen::Vector3d &home,
                                           bool task_time_out) {
  bool bm_without_topo = false;
  auto estimiateVdirCost = [&](const TopoNode::Ptr &n1,
                               const Eigen::Vector3d &v1,
                               const TopoNode::Ptr &n2) -> double {
    Eigen::Vector3f dir = n2->center_ - n1->center_;
    dir.normalize();
    Eigen::Vector3f v_dir = v1.normalized().cast<float>();
    float yaw1 = atan2(dir.y(), dir.x());
    float yaw2 = atan2(v_dir.y(), v_dir.x());
    float diff = yaw1 - yaw2;
    while (diff > M_PI)
      diff -= 2.0 * M_PI;
    while (diff < -M_PI)
      diff += 2.0 * M_PI;
    return ep_->w_vdir_ *
           (fabs(diff) / planner_manager_->gcopter_config_->yaw_max_vel);
  };
  ros::Time start = ros::Time::now();
  vector<TopoNode::Ptr> viewpoints;
  frontier_manager_ptr_->generateTSPViewpoints(
      planner_manager_->topo_graph_->odom_node_->center_, viewpoints);

  const double home_reach_thresh = 0.35;
  double distToHome = (home - pos).norm();
  if (viewpoints.empty()) {
    if (debugLogEnabled())
      ROS_WARN_THROTTLE(
          2.0,
          "[planGlobalPath] 没有可用 viewpoint(frontier): distToHome=%.2f m -> %s",
          distToHome,
          distToHome > home_reach_thresh ? "返航 home" : "判定探索完成 (NO_FRONTIER)");
    planner_manager_->topo_graph_->removeNodes(viewpoints);
    if (distToHome > home_reach_thresh) {
      ed_->global_tour_.clear();
      ed_->global_tour_.emplace_back(pos.cast<float>());
      ed_->global_tour_.emplace_back(home.cast<float>());
      planner_manager_->local_data_.end_yaw_ = 0.0;
      if (vizEnabled())
        planner_manager_->graph_visualizer_->vizTour(ed_->global_tour_,
                                                     VizColor::RED, "global");
      updateGoalNode();
      return SUCCEED;
    } else {
      if (vizEnabled())
        planner_manager_->graph_visualizer_->vizTour({}, VizColor::RED,
                                                     "global");
      return NO_FRONTIER;
    }
  }

  ros::Time t1 = ros::Time::now();
  TopoNode::Ptr home_node = make_shared<TopoNode>();
  home_node->is_viewpoint_ = true;
  home_node->center_ = home.cast<float>();
  home_node->yaw_ = 0.0f;
  vector<TopoNode::Ptr> nodes_to_insert = viewpoints;
  Eigen::Vector3i home_idx;
  planner_manager_->topo_graph_->getIndex(home_node->center_, home_idx);
  bool home_node_inserted =
      (planner_manager_->topo_graph_->getRegionNode(home_idx) != nullptr);
  if (home_node_inserted) {
    nodes_to_insert.push_back(home_node);
  }
  planner_manager_->topo_graph_->insertNodes(nodes_to_insert, true);
  vector<TopoNode::Ptr> fallback_nodes;
  for (auto &nd : nodes_to_insert) {
    if (nd && nd->neighbors_.size() < 2) {
      fallback_nodes.push_back(nd);
    }
  }
  if (!fallback_nodes.empty()) {
    planner_manager_->topo_graph_->removeNodes(fallback_nodes);
    planner_manager_->topo_graph_->insertNodes(fallback_nodes, false);
  }
  if (home_node_inserted && home_node->neighbors_.empty() &&
      !planner_manager_->topo_graph_->history_odom_nodes_.empty()) {
    TopoNode::Ptr best_hodom = nullptr;
    float best_d = 3.0f;
    for (auto &hodom : planner_manager_->topo_graph_->history_odom_nodes_) {
      if (!hodom) continue;
      float d = (hodom->center_ - home_node->center_).norm();
      if (d < best_d &&
          !planner_manager_->lidar_map_interface_->isSegmentCrossDoor(
              home_node->center_, hodom->center_)) {
        best_d = d;
        best_hodom = hodom;
      }
    }
    if (best_hodom) {
      vector<Eigen::Vector3f> hpath{home_node->center_, best_hodom->center_};
      home_node->neighbors_.insert(best_hodom);
      best_hodom->neighbors_.insert(home_node);
      home_node->paths_[best_hodom] = hpath;
      home_node->weight_[best_hodom] = best_d;
      std::reverse(hpath.begin(), hpath.end());
      best_hodom->paths_[home_node] = hpath;
      best_hodom->weight_[home_node] = best_d;
    }
  }
  auto cleanup_nodes = [&]() {
    planner_manager_->topo_graph_->removeNodes(nodes_to_insert);
  };
  if (ed_->global_tour_.size() > 1 &&
      ed_->next_goal_node_->neighbors_.size() < 2) {
    updateGoalNode();
  }
  ros::Time t2 = ros::Time::now();
  cout << "insert viewpoint to graph time: " << (t2 - t1).toSec() * 1000
       << " ms" << endl;
  float curr_yaw = (float)planner_manager_->local_data_.curr_yaw_;
  vector<double> distance_odom2vp(viewpoints.size(), 0);
  vector<double> distance_lastgoal2vp(viewpoints.size(), 0);
  double dis2last_goal = 5e3;
  if (planner_manager_->lidar_map_interface_->getDisToOcc(
          ed_->next_goal_node_->center_) >
      planner_manager_->parallel_path_finder_->safe_distance_ + 0.1) {
    dis2last_goal = getPathCost(planner_manager_->topo_graph_->odom_node_,
                                Eigen::Vector3d::Zero(), curr_yaw,
                                ed_->next_goal_node_, curr_yaw);
  }
  static double last_frame_value = dis2last_goal;
  bool last_goal_reachable = dis2last_goal < 2e3;
  // last_goal_reachable = false;

  if (last_goal_reachable && (dis2last_goal < 1.5 * last_frame_value)) {
    last_frame_value = dis2last_goal;
  } else {
    last_goal_reachable = false;
  }

  ros::Time t_start_cvp_1 = ros::Time::now();
  omp_set_num_threads(8);
  // clang-format off
  #pragma omp parallel for schedule(dynamic, 1)
  // clang-format on
  for (int i = 0; i < viewpoints.size(); ++i) {
    distance_odom2vp[i] =
        getPathCost(planner_manager_->topo_graph_->odom_node_, vel, curr_yaw,
                    viewpoints[i], viewpoints[i]->yaw_);
    distance_lastgoal2vp[i] = distance_odom2vp[i];
  }
  ros::Time t_end_cvp_1 = ros::Time::now();
  if (bm_without_topo) {
    omp_set_num_threads(4);
    // clang-format off
    #pragma omp parallel for
    // clang-format on
    for (int i = 0; i < viewpoints.size(); ++i) {
      if (last_goal_reachable) {
        distance_lastgoal2vp[i] = getPathCostWithoutTopo(
            ed_->next_goal_node_, Eigen::Vector3d::Zero(), viewpoints[i]->yaw_,
            viewpoints[i], viewpoints[i]->yaw_);
        distance_odom2vp[i] = getPathCostWithoutTopo(
            planner_manager_->topo_graph_->odom_node_, vel, curr_yaw,
            viewpoints[i], viewpoints[i]->yaw_);

      } else {
        distance_lastgoal2vp[i] = getPathCostWithoutTopo(
            planner_manager_->topo_graph_->odom_node_, vel, curr_yaw,
            viewpoints[i], viewpoints[i]->yaw_);
        distance_odom2vp[i] = distance_lastgoal2vp[i];
      }
    }
    ros::Time t_end_cvp_2 = ros::Time::now();
    double cost_mat_with_topo = (t_end_cvp_1 - t_start_cvp_1).toSec() * 1000;
    double cost_mat_without_topo = (t_end_cvp_2 - t_end_cvp_1).toSec() * 1000;
    cout << "cost mat topo: " << cost_mat_with_topo << "ms" << endl;
    cout << "cost mat point cloud: " << cost_mat_without_topo << "ms" << endl;
  }

  const ros::Time now_fg = ros::Time::now();
  failed_goals_.erase(
      std::remove_if(failed_goals_.begin(), failed_goals_.end(),
                     [&](const FailedGoalEntry &e) {
                       return (now_fg - e.stamp).toSec() >= e.ttl;
                     }),
      failed_goals_.end());

  vector<TopoNode::Ptr> viewpoint_reachable;
  vector<double> viewpoint_reachable_distance, viewpoint_reachable_distance2;
  for (int i = 0; i < viewpoints.size(); ++i) {
    if (distance_odom2vp[i] > 2e3)
      continue;
    if (isGoalFailed(viewpoints[i]->center_, now_fg))
      continue;
    viewpoint_reachable_distance.emplace_back(distance_odom2vp[i]);
    viewpoint_reachable_distance2.emplace_back(distance_odom2vp[i]);
    viewpoint_reachable.emplace_back(viewpoints[i]);
  }

  if (task_time_out ||
      (viewpoint_reachable.empty() && distToHome > home_reach_thresh)) {
    ed_->global_tour_.clear();
    ed_->global_tour_.emplace_back(pos.cast<float>());
    ed_->global_tour_.emplace_back(home.cast<float>());
    planner_manager_->local_data_.end_yaw_ = 0.0;
    cleanup_nodes();
    if (vizEnabled())
      planner_manager_->graph_visualizer_->vizTour(ed_->global_tour_,
                                                   VizColor::RED, "global");
    if (task_time_out) {
        ROS_INFO("Task time out, return home: (%f, %f, %f)",
             home.x(), home.y(), home.z());
    } else {
        ROS_INFO("No reachable viewpoints, return home: (%f, %f, %f)",
             home.x(), home.y(), home.z());
    }
    updateGoalNode();
    return distToHome > home_reach_thresh ? SUCCEED : NO_FRONTIER;
  }

  if (viewpoint_reachable.empty()) {
    cleanup_nodes();
    if (vizEnabled())
      planner_manager_->graph_visualizer_->vizTour({}, VizColor::RED, "global");
    ROS_INFO("distance to home: %f, no reachable viewpoints",
             distToHome);
    return NO_FRONTIER;
  }

  if (viewpoint_reachable.size() == 1) {
    ed_->global_tour_.clear();
    ed_->global_tour_.emplace_back(pos.cast<float>());
    ed_->global_tour_.emplace_back(viewpoint_reachable.front()->center_);
    ed_->global_tour_.emplace_back(home.cast<float>());
    planner_manager_->local_data_.end_yaw_ = viewpoint_reachable.front()->yaw_;
    const bool adopted = adoptGoalNodeEdges(viewpoint_reachable.front());
    cleanup_nodes();
    if (vizEnabled())
      planner_manager_->graph_visualizer_->vizTour(ed_->global_tour_,
                                                   VizColor::RED, "global");
    if (!adopted)
      updateGoalNode();
    return SUCCEED;
  }

  int dim = viewpoint_reachable.size() + 1;
  Eigen::MatrixXd mat;
  mat.resize(dim, dim);
  mat.setZero();
  const bool apply_goal_hysteresis =
      last_goal_reachable ||
      (ed_->next_goal_node_->center_ - home.cast<float>()).norm() > 0.5f;
  for (int i = 1; i < dim; ++i) {
    double c = viewpoint_reachable_distance[i - 1];
    if (apply_goal_hysteresis &&
        (viewpoint_reachable[i - 1]->center_ - ed_->next_goal_node_->center_)
                .norm() < 2.0f) {
      c *= 0.85;
    }
    mat(0, i) = c;
  }

  const bool has_home_topo = home_node_inserted && !home_node->neighbors_.empty();
  if (!has_home_topo) {
    for (int i = 1; i < dim; ++i) {
      mat(i, 0) =
          (viewpoint_reachable[i - 1]->center_ - home.cast<float>()).norm() /
          (ep_->v_max_ / 2.0);
    }
  }
  vector<pair<int, int>> cost_tasks;
  cost_tasks.reserve((dim * (dim - 1)) / 2 + dim);
  for (int i = 1; i < dim; ++i) {
    for (int j = i + 1; j < dim; ++j) {
      cost_tasks.emplace_back(i, j);
    }
    if (has_home_topo) {
      cost_tasks.emplace_back(i, 0);
    }
  }
  omp_set_num_threads(8);
  // clang-format off
  #pragma omp parallel for schedule(dynamic, 2)
  // clang-format on
  for (size_t k = 0; k < cost_tasks.size(); ++k) {
    const int i = cost_tasks[k].first;
    const int j = cost_tasks[k].second;
    if (j > 0) {
      mat(i, j) = mat(j, i) = getPathCost(
          viewpoint_reachable[i - 1], Eigen::Vector3d(0, 0, 0),
          viewpoint_reachable[i - 1]->yaw_, viewpoint_reachable[j - 1],
          viewpoint_reachable[j - 1]->yaw_);
    } else {
      mat(i, 0) = getPathCost(viewpoint_reachable[i - 1],
                              Eigen::Vector3d::Zero(),
                              viewpoint_reachable[i - 1]->yaw_,
                              home_node, home_node->yaw_);
    }
  }

  for (int i = 0; i < dim; ++i) {
    for (int j = 0; j < dim; ++j) {
      if (i == j || (i == 0 && j == 0)) continue;
      for (int k = 1; k < dim; ++k) {
        if (mat(i, j) > mat(i, k) + mat(k, j)) {
          mat(i, j) = mat(i, k) + mat(k, j) + 1e-2;
        }
      }
    }
  }
  vector<int> indices;
  indices.reserve(dim);
  ros::Time start_tsp = ros::Time::now();
  uint64_t ch = cache_hits_.load();
  uint64_t cm = cache_misses_.load();
  double hit_rate = (ch + cm) > 0 ? (100.0 * ch / (ch + cm)) : 0.0;
  size_t cache_sz = 0;
  {
    std::lock_guard<std::mutex> lk(path_cache_mtx_);
    cache_sz = path_cache_.size();
  }
  cout << "calculate tsp cost matrix cost " << (start_tsp - t2).toSec() * 1000
       << "ms | cache hits=" << ch << " misses=" << cm
       << " hit_rate=" << hit_rate << "% size=" << cache_sz << endl;
  solveLHK(mat, indices);
  ros::Time end_tsp = ros::Time::now();
  cout << "lkh solver cost: " << (end_tsp - start_tsp).toSec() * 1000 << "ms"
       << endl;
  // if ((end_tsp - start_tsp).toSec() * 1000 > 100)
  //   exit(0);
  ed_->global_tour_.clear();
  for (auto &i : indices) {
    if (i == 0) {
      ed_->global_tour_.push_back(
          planner_manager_->topo_graph_->odom_node_->center_);
    } else {
      ed_->global_tour_.emplace_back(viewpoint_reachable[i - 1]->center_);
    }
  }
  // always go back home
  ed_->global_tour_.emplace_back(home.cast<float>());
  if (!last_goal_reachable && indices.size() > 1 && indices[1] >= 1 &&
      indices[1] - 1 < static_cast<int>(viewpoint_reachable_distance.size())) {
    last_frame_value = viewpoint_reachable_distance[indices[1] - 1];
  }

  ros::Time end = ros::Time::now();
  const TopoNode::Ptr next_vp = viewpoint_reachable[indices[1] - 1];
  planner_manager_->local_data_.end_yaw_ = next_vp->yaw_;
  const bool adopted = adoptGoalNodeEdges(next_vp);
  cleanup_nodes();
  if (vizEnabled())
    planner_manager_->graph_visualizer_->vizTour(ed_->global_tour_, VizColor::RED,
                                                 "global");
  if (!adopted)
    updateGoalNode();
  return SUCCEED;
}

void FastExplorationManager::solveLHK(Eigen::MatrixXd &cost_mat,
                                      vector<int> &indices) {
  // Solve linear homogeneous kernel
  // Write params and cost matrix to problem file
  int dimension = cost_mat.rows();
  if (dimension < 3)
    return;
  ofstream prob_file(ep_->tsp_dir_ + "/single.tsp");
  // Problem specification part, follow the format of TSPLIB

  string prob_spec =
      "NAME : single\nTYPE : ATSP\nDIMENSION : " + to_string(dimension) +
      "\nEDGE_WEIGHT_TYPE : "
      "EXPLICIT\nEDGE_WEIGHT_FORMAT : FULL_MATRIX\nEDGE_WEIGHT_SECTION\n";

  // string prob_spec = "NAME : single\nTYPE : TSP\nDIMENSION : " +
  // to_string(dimension) +
  //     "\nEDGE_WEIGHT_TYPE : "
  //     "EXPLICIT\nEDGE_WEIGHT_FORMAT : LOWER_ROW\nEDGE_WEIGHT_SECTION\n";

  prob_file << prob_spec;
  // prob_file << "TYPE : TSP\n";
  // prob_file << "EDGE_WEIGHT_FORMAT : LOWER_ROW\n";
  // Problem data part
  const int scale = 100;

  // Use Asymmetric TSP
  for (int i = 0; i < dimension; ++i) {
    for (int j = 0; j < dimension; ++j) {
      int int_cost = cost_mat(i, j) * scale;
      prob_file << int_cost << " ";
    }
    prob_file << "\n";
  }

  prob_file << "EOF";
  prob_file.close();

  // Call LKH TSP solver
  solveTSPLKH((ep_->tsp_dir_ + "/single.par").c_str());

  // Read optimal tour from the tour section of result file
  ifstream res_file(ep_->tsp_dir_ + "/single.txt");
  string res;
  while (getline(res_file, res)) {
    // Go to tour section
    if (res.compare("TOUR_SECTION") == 0)
      break;
  }

  // Read path for ATSP formulation
  while (getline(res_file, res)) {

    // Read indices of frontiers in optimal tour
    int id = stoi(res);
    if (id == -1)
      break;
    indices.push_back(id - 1); // Idx of solver-2 == Idx of frontier
  }

  res_file.close();
}

void FastExplorationManager::markGoalFailed(const Eigen::Vector3f &goal,
                                            double ttl_sec) {
  const ros::Time now = ros::Time::now();
  failed_goals_.erase(
      std::remove_if(failed_goals_.begin(), failed_goals_.end(),
                     [&](const FailedGoalEntry &e) {
                       return (now - e.stamp).toSec() >= e.ttl;
                     }),
      failed_goals_.end());
  for (auto &e : failed_goals_) {
    if ((e.pos - goal).norm() < 0.8f) {
      e.pos = goal;
      e.stamp = now;
      e.ttl = ttl_sec;
      return;
    }
  }
  failed_goals_.push_back(FailedGoalEntry{goal, now, ttl_sec});
}

bool FastExplorationManager::isGoalFailed(const Eigen::Vector3f &goal,
                                          const ros::Time &now) const {
  for (const auto &e : failed_goals_) {
    if ((now - e.stamp).toSec() < e.ttl && (e.pos - goal).norm() < 1.2f) {
      return true;
    }
  }
  return false;
}

static void detachGoalNode(const TopoNode::Ptr &goal_node) {
  if (!goal_node)
    return;
  for (auto &nbr : goal_node->neighbors_) {
    if (!nbr)
      continue;
    nbr->neighbors_.erase(goal_node);
    nbr->paths_.erase(goal_node);
    nbr->weight_.erase(goal_node);
    nbr->unreachable_nbrs_.erase(goal_node);
  }
  goal_node->unreachable_nbrs_.clear();
  goal_node->neighbors_.clear();
  goal_node->weight_.clear();
  goal_node->paths_.clear();
}

bool FastExplorationManager::adoptGoalNodeEdges(const TopoNode::Ptr &src_node) {
  if (!src_node || !ed_ || !ed_->next_goal_node_)
    return false;
  vector<TopoNode::Ptr> valid_nbrs;
  valid_nbrs.reserve(src_node->neighbors_.size());
  for (const auto &nbr : src_node->neighbors_) {
    if (nbr && !nbr->is_viewpoint_ && nbr != ed_->next_goal_node_) {
      valid_nbrs.push_back(nbr);
    }
  }
  if (valid_nbrs.empty())
    return false;

  detachGoalNode(ed_->next_goal_node_);
  ed_->next_goal_node_->center_ = src_node->center_;
  ed_->next_goal_node_->is_viewpoint_ = true;

  for (const auto &nbr : valid_nbrs) {
    auto p_it = src_node->paths_.find(nbr);
    auto w_it = src_node->weight_.find(nbr);
    if (p_it == src_node->paths_.end() || w_it == src_node->weight_.end())
      continue;
    const double cost = w_it->second;
    ed_->next_goal_node_->neighbors_.insert(nbr);
    ed_->next_goal_node_->paths_[nbr] = p_it->second;
    ed_->next_goal_node_->weight_[nbr] = cost;

    nbr->neighbors_.insert(ed_->next_goal_node_);
    nbr->weight_[ed_->next_goal_node_] = cost;
    auto rev_it = nbr->paths_.find(src_node);
    if (rev_it != nbr->paths_.end()) {
      nbr->paths_[ed_->next_goal_node_] = rev_it->second;
    } else {
      vector<Eigen::Vector3f> rev_path = p_it->second;
      std::reverse(rev_path.begin(), rev_path.end());
      nbr->paths_[ed_->next_goal_node_] = std::move(rev_path);
    }
  }
  return !ed_->next_goal_node_->neighbors_.empty();
}

void FastExplorationManager::updateGoalNode() {
  if (ed_->global_tour_.size() < 2)
    return;
  Eigen::Vector3f goal = ed_->global_tour_[1];

  Eigen::Vector3i idx;
  planner_manager_->topo_graph_->getIndex(goal, idx);
  const double max_d =
      planner_manager_->topo_graph_->max_test_nbr_distance_ > 0
          ? planner_manager_->topo_graph_->max_test_nbr_distance_ * 2.5
          : 0.0;
  const float max_d2 = static_cast<float>(max_d * max_d);
  vector<std::pair<float, TopoNode::Ptr>> candidates;
  candidates.reserve(64);
  for (int i = -1; i <= 1; i++)
    for (int j = -1; j <= 1; j++)
      for (int k = -1; k <= 1; k++) {
        Eigen::Vector3i tmp_idx(idx(0) + i, idx(1) + j, idx(2) + k);
        auto region = planner_manager_->topo_graph_->getRegionNode(tmp_idx);
        if (region) {
          for (auto &topo : region->topo_nodes_) {
            if (!topo || topo == ed_->next_goal_node_ || topo->is_viewpoint_)
              continue;
            const float d2 = (topo->center_ - goal).squaredNorm();
            if (max_d > 0.0 && d2 > max_d2)
              continue;
            candidates.emplace_back(d2, topo);
          }
        }
      }
  if (candidates.size() > 12) {
    std::partial_sort(
        candidates.begin(), candidates.begin() + 12, candidates.end(),
        [](const auto &a, const auto &b) { return a.first < b.first; });
    candidates.resize(12);
  }
  vector<TopoNode::Ptr> pre_nbrs;
  pre_nbrs.reserve(candidates.size());
  for (const auto &c : candidates)
    pre_nbrs.push_back(c.second);

  vector<vector<Eigen::Vector3f>> found_paths(pre_nbrs.size());
  vector<uint8_t> found_ok(pre_nbrs.size(), 0);
  auto *pba = planner_manager_->topo_graph_->parallel_bubble_astar_.get();
  auto *lmi = planner_manager_->lidar_map_interface_.get();

  omp_set_num_threads(8);
  // clang-format off
  #pragma omp parallel for schedule(dynamic, 2)
  // clang-format on
  for (size_t i = 0; i < pre_nbrs.size(); ++i) {
    vector<Eigen::Vector3f> path;
    int res = pba->search(goal, pre_nbrs[i]->center_, path, 2e-3, false, true);
    if (res == ParallelBubbleAstar::REACH_END && !lmi->isPathCrossDoor(path)) {
      found_paths[i].swap(path);
      found_ok[i] = 1;
    }
  }
  int connected_cnt = 0;
  for (uint8_t ok : found_ok)
    connected_cnt += ok;
  if (connected_cnt < 2 && !pre_nbrs.empty()) {
    omp_set_num_threads(8);
    // clang-format off
    #pragma omp parallel for schedule(dynamic, 2)
    // clang-format on
    for (size_t i = 0; i < pre_nbrs.size(); ++i) {
      if (found_ok[i])
        continue;
      vector<Eigen::Vector3f> path;
      int res =
          pba->search(goal, pre_nbrs[i]->center_, path, 3e-3, false, false);
      if (res == ParallelBubbleAstar::REACH_END &&
          pba->collisionCheck_shortenPath(path) &&
          !lmi->isPathCrossDoor(path)) {
        found_paths[i].swap(path);
        found_ok[i] = 1;
      }
    }
  }

  // 更新goal节点
  ed_->next_goal_node_->center_ = goal;
  ed_->next_goal_node_->is_viewpoint_ = true;
  bool any_ok = false;
  for (uint8_t ok : found_ok) {
    if (ok) {
      any_ok = true;
      break;
    }
  }
  if (any_ok) {
    detachGoalNode(ed_->next_goal_node_);
    for (size_t i = 0; i < pre_nbrs.size(); ++i) {
      if (!found_ok[i])
        continue;
      auto &nbr = pre_nbrs[i];
      const auto &path = found_paths[i];
      ed_->next_goal_node_->neighbors_.insert(nbr);
      ed_->next_goal_node_->paths_.insert({nbr, path});
      double cost;
      pba->calculatePathCost(path, cost);
      ed_->next_goal_node_->weight_[nbr] = cost;
      nbr->neighbors_.insert(ed_->next_goal_node_);
      nbr->weight_[ed_->next_goal_node_] = cost;
      vector<Eigen::Vector3f> rev_path = path;
      std::reverse(rev_path.begin(), rev_path.end());
      nbr->paths_[ed_->next_goal_node_] = std::move(rev_path);
    }
  }
}
} // namespace fast_planner
