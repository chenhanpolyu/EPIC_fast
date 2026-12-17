/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2024-02-29 16:54:46
 * @LastEditTime: 2024-03-11 13:22:44
 * @Description:
 * @
 * @Copyright (c) 2024 by ning-zelin, All Rights Reserved.
 */

#include <epic_planner/expl_data.h>
#include <epic_planner/fast_exploration_fsm.h>
#include <epic_planner/fast_exploration_manager.h>
#include <plan_manage/planner_manager.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Int32.h>
#include <traj_utils/planning_visualization.h>
#include <visualization_msgs/MarkerArray.h>
using Eigen::Vector3d;
using Eigen::Vector4d;
bool debug_planner;
typedef visualization_msgs::Marker Marker;
typedef visualization_msgs::MarkerArray MarkerArray;

void FastExplorationFSM::FSMCallback(const ros::TimerEvent &e) {
  pubState();
  // 虚拟门/坐标轴参考: 纯 RViz 可视化, 真机部署时由 enable_viz 关掉以省算力
  if (vizEnabled()) {
    static ros::Time last_door_viz(0);
    if ((ros::Time::now() - last_door_viz).toSec() > 1.0) {
      vizVirtualDoors();
      vizOdomAxes();
      last_door_viz = ros::Time::now();
    }
  }
  switch (state_) {
  case INIT: {
    if (!fd_->have_odom_) {
      ROS_WARN_THROTTLE(1.0, "no odom.");
      return;
    }
    // 开机自检：把无人机当前位置、探索起始点的净空与判定阈值打印出来，
    // 便于判断“找不到路”是不是起始点落在障碍膨胀区内。
    static bool printed_start_diag = false;
    if (!printed_start_diag && debugLogEnabled()) {
      printed_start_diag = true;
      const double need =
          planner_manager_->parallel_path_finder_->safe_distance_ + 0.1;
      const double cur_dis =
          planner_manager_->lidar_map_interface_->getDisToOcc(fd_->odom_pos_);
      ROS_INFO(
          "[STARTUP] drone=(%.2f, %.2f, %.2f) clearance=%.2f m %s "
          "(need > %.2f m = safe_distance %.2f + 0.1)",
          fd_->odom_pos_.x(), fd_->odom_pos_.y(), fd_->odom_pos_.z(),
          cur_dis, cur_dis > need ? "[OK]" : "[UNSAFE]", need,
          planner_manager_->parallel_path_finder_->safe_distance_);
      if (fd_->has_exploration_start_) {
        const double goal_dis = planner_manager_->lidar_map_interface_
                                    ->getDisToOcc(fd_->exploration_start_);
        ROS_INFO(
            "[STARTUP] exploration_start=(%.2f, %.2f, %.2f) clearance=%.2f m "
            "%s",
            fd_->exploration_start_.x(), fd_->exploration_start_.y(),
            fd_->exploration_start_.z(), goal_dis,
            goal_dis > need ? "[OK]" : "[UNSAFE]");
      }
    }
    if (!fd_->has_exploration_start_) {
      transitState(WAIT_TRIGGER, "FSM");
      break;
    }
    if ((fd_->odom_pos_ - fd_->exploration_start_).norm() >
        fp_->start_reach_dis_) {
      // We have to leave the current position and fly to the preset
      // exploration start point. A virtual door (e.g. the tunnel entrance) is
      // allowed to be crossed during this leg.
      planner_manager_->lidar_map_interface_->enable_virtual_door_check_ = false;
      ROS_INFO("Preset exploration start: (%f, %f, %f), fly to it first.",
               fd_->exploration_start_.x(), fd_->exploration_start_.y(),
               fd_->exploration_start_.z());
      transitState(GO_TO_START, "FSM");
    } else {
      // Already at the preset exploration start point, start immediately.
      planner_manager_->lidar_map_interface_->enable_virtual_door_check_ = true;
      planner_manager_->topo_graph_->pruneCrossDoorEdges();
      ROS_INFO("Already at exploration start point, begin exploration.");
      fd_->trigger_ = true;
      task_start_time_ = ros::Time::now();
      total_time_ = task_start_time_.toSec();
      transitState(PLAN_TRAJ, "FSM: at exploration start");
    }
    break;
  }

  case GO_TO_START: {
    if (!fd_->have_odom_)
      return;
    double dis = (fd_->odom_pos_ - fd_->exploration_start_).norm();
    if (dis < fp_->start_reach_dis_) {
      stopTraj();
      // Virtual doors take effect only once the exploration starts.
      planner_manager_->lidar_map_interface_->enable_virtual_door_check_ = true;
      planner_manager_->topo_graph_->pruneCrossDoorEdges();
      ROS_INFO("\033[32mReached exploration start point, begin "
               "exploration.\033[0m");
      fd_->trigger_ = true;
      task_start_time_ = ros::Time::now();
      total_time_ = task_start_time_.toSec();
      transitState(PLAN_TRAJ, "GO_TO_START: reached start");
      break;
    }
    // Keep executing the current trajectory while it is still safe and valid.
    if (planner_manager_->local_data_.traj_id_ > 0 && !fd_->static_state_) {
      double curr_time =
          (ros::Time::now() - planner_manager_->local_data_.start_time_)
              .toSec();
      double time2end = planner_manager_->local_data_.duration_ - curr_time;
      double ctime;
      bool safe = planner_manager_->checkTrajCollision(ctime);
      if (safe && time2end > fp_->replan_time_before_traj_end_)
        break;
    }
    vector<Eigen::Vector3f> path;
    int res = planner_manager_->parallel_path_finder_->search(
        fd_->odom_pos_, fd_->exploration_start_, path, 0.05, false);
    if (res != ParallelBubbleAstar::REACH_END || path.size() < 2) {
      const char *res_str = "UNKNOWN";
      const char *res_hint = "";
      switch (res) {
      case ParallelBubbleAstar::NO_PATH:
        res_str = "NO_PATH";
        res_hint = "no route found (or the found path failed the safety shrunk-check)";
        break;
      case ParallelBubbleAstar::START_FAIL:
        res_str = "START_FAIL";
        res_hint = "current drone position is inside the inflated obstacle -> move the INIT point";
        break;
      case ParallelBubbleAstar::END_FAIL:
        res_str = "END_FAIL";
        res_hint = "exploration start is inside the inflated obstacle -> move exploration_start";
        break;
      case ParallelBubbleAstar::TIME_OUT:
        res_str = "TIME_OUT";
        res_hint = "search did not finish within 0.05s";
        break;
      case ParallelBubbleAstar::REACH_END:
        res_str = "REACH_END_BUT_PATH_TOO_SHORT";
        res_hint = "a path was returned but it has less than 2 points";
        break;
      default:
        break;
      }
      const double safe_d =
          planner_manager_->parallel_path_finder_->safe_distance_;
      const double cur_dis =
          planner_manager_->lidar_map_interface_->getDisToOcc(fd_->odom_pos_);
      const double goal_dis = planner_manager_->lidar_map_interface_->getDisToOcc(
          fd_->exploration_start_);
      const double need = safe_d + 0.1;
      if (debugLogEnabled()) {
        ROS_WARN_THROTTLE(
            1.0,
            "\n[GO_TO_START] PLAN FAILED: %s  (%s)\n"
            "    drone position  : (%.2f, %.2f, %.2f)  clearance = %.2f m  %s\n"
            "    exploration start: (%.2f, %.2f, %.2f)  clearance = %.2f m  %s\n"
            "    safety threshold: need clearance > safe_distance(%.2f) + 0.1 = %.2f m\n"
            "    virtual door check: %s  (this leg never checks virtual doors)\n"
            "    distance to start: %.2f m, path points returned = %zu, retrying...",
            res_str, res_hint, fd_->odom_pos_.x(), fd_->odom_pos_.y(),
            fd_->odom_pos_.z(), cur_dis,
            cur_dis > need ? "[OK]" : "[UNSAFE - this is the cause]",
            fd_->exploration_start_.x(), fd_->exploration_start_.y(),
            fd_->exploration_start_.z(), goal_dis,
            goal_dis > need ? "[OK]" : "[UNSAFE - this is the cause]",
            safe_d, need,
            planner_manager_->lidar_map_interface_->enable_virtual_door_check_
                ? "ENABLED"
                : "DISABLED",
            (fd_->odom_pos_ - fd_->exploration_start_).norm(), path.size());
      } else {
        ROS_WARN_THROTTLE(1.0,
                          "GO_TO_START: cannot find a path to the exploration "
                          "start point (%s), retrying...",
                          res_str);
      }
      break;
    }
    ROS_INFO("[GO_TO_START] plan ok, %zu path points", path.size());
    Eigen::Vector3f velVec = Eigen::Vector3f::Zero();
    if (planner_manager_->planExploreTraj(path, velVec, fd_->static_state_)) {
      auto info = &planner_manager_->local_data_;
      traj_utils::PolyTraj poly_traj_msg;
      planner_manager_->polyTraj2ROSMsg(poly_traj_msg, info->start_time_);
      fd_->newest_traj_ = poly_traj_msg;
      poly_traj_pub_.publish(fd_->newest_traj_);
      // 偏航角轨迹规划已注释，不再发布 yaw 轨迹
      // traj_utils::PolyTraj poly_yaw_traj_msg;
      // planner_manager_->polyYawTraj2ROSMsg(poly_yaw_traj_msg, info->start_time_);
      // fd_->newest_yaw_traj_ = poly_yaw_traj_msg;
      // poly_yaw_traj_pub_.publish(fd_->newest_yaw_traj_);
      fd_->static_state_ = false;
      transitState(GO_TO_START, "new traj to exploration start pub");
    } else {
      stopTraj();
      ROS_WARN_THROTTLE(1.0, "GO_TO_START: local trajectory planning failed, "
                             "retrying...");
    }
    break;
  }

  case WAIT_TRIGGER: {
    ROS_WARN_THROTTLE(1.0, "wait for trigger.");
    break;
  }

  case FINISH: {
    if (!finish_initiated_) {
      finish_initiated_ = true;
      finish_enter_time_ = ros::Time::now();
      global_path_update_timer_.stop();
      stopTraj();
      if (vizEnabled())
        planner_manager_->graph_visualizer_->vizTour({}, VizColor::RED,
                                                     "global");
      ROS_INFO("[FINISH] Reached exploration_start (%.2f, %.2f, %.2f), current pos=(%.2f, %.2f, %.2f), stopping drone before exit.",
               home_pos_.x(), home_pos_.y(), home_pos_.z(),
               fd_->odom_pos_.x(), fd_->odom_pos_.y(), fd_->odom_pos_.z());
    }
    const double elapsed = (ros::Time::now() - finish_enter_time_).toSec();
    if ((fd_->odom_vel_.norm() < 0.15f && elapsed > 0.5) || elapsed > 2.0) {
      finish_pub_.publish(std_msgs::Empty());
      pubState();
      exec_timer_.stop();
      const double task_elapsed =
          fd_->trigger_ ? (ros::Time::now() - task_start_time_).toSec() : 0.0;
      ROS_INFO("\033[32m[FINISH] Exploration task completed! final_pos=(%.2f, %.2f, %.2f), target=(%.2f, %.2f, %.2f), elapsed=%.1fs. Shutting down exploration_node.\033[0m",
               fd_->odom_pos_.x(), fd_->odom_pos_.y(), fd_->odom_pos_.z(),
               home_pos_.x(), home_pos_.y(), home_pos_.z(), task_elapsed);
      ros::Duration(0.1).sleep();
      ros::shutdown();
    }
    break;
  }

  case PLAN_TRAJ: {
    if (!fd_->trigger_)
      return;
    if (planner_manager_->topo_graph_->odom_node_->neighbors_.empty())
      return;
    ros::Time start = ros::Time::now();
    // 要报min-step的case
    LocalTrajData *info = &planner_manager_->local_data_;
    double t_cur = (ros::Time::now() - info->start_time_).toSec();
    double time_to_end = info->duration_ - t_cur;
    if (expl_manager_->ed_->global_tour_.size() == 2) {
      Eigen::Vector3f goal = expl_manager_->ed_->global_tour_[1];
      Eigen::Vector3f home_f = home_pos_.cast<float>();
      ROS_INFO("goal: (%f, %f, %f), odom: (%f, %f, %f), dis: %.3f",
               goal.x(), goal.y(), goal.z(),
               fd_->odom_pos_.x(), fd_->odom_pos_.y(), fd_->odom_pos_.z(),
               (goal - fd_->odom_pos_).norm());
      if ((goal - home_f).norm() < 0.25f &&
          (goal - fd_->odom_pos_).norm() < 0.35f) {
        transitState(FINISH, "PLAN_TRAJ: reached exploration_start");
        return;
      }
    }
    ros::Time tplan = ros::Time::now();
    exec_timer_.stop();
    int res = callExplorationPlanner();
    exec_timer_.start();
    ROS_INFO("\033[31m call planner(ms) \033[0m: %.3f",
             (ros::Time::now() - tplan).toSec() * 1000.0);

    if (res == SUCCEED) {
      consecutive_plan_fail_cnt_ = 0;
      // 偏航角轨迹规划已注释，不再发布 yaw 轨迹
      // poly_yaw_traj_pub_.publish(fd_->newest_yaw_traj_);
      poly_traj_pub_.publish(fd_->newest_traj_);
      fd_->static_state_ = false;
      if (fd_->use_bubble_a_star_) {
        transitState(EXEC_TRAJ,
                     "ParallelBubbleAstar plan success: new traj pub");
      } else {
        transitState(EXEC_TRAJ, "plan success: new traj pub");
      }
      fd_->use_bubble_a_star_ = false;
      fd_->half_resolution = false;

    } else if (res == NO_FRONTIER) {
      consecutive_plan_fail_cnt_ = 0;
      // if (planner_manager_->topo_graph_->global_view_points_.empty())
      transitState(FINISH, "PLAN_TRAJ: no frontier");
      fd_->static_state_ = true;
    } else if (res == FAIL) {
      // Still in PLAN_TRAJ state, keep replanning
      stopTraj();
      transitState(PLAN_TRAJ, "PLAN_TRAJ: plan failed", true);
      if (expl_manager_->ed_->global_tour_.size() >= 2) {
        const Eigen::Vector3f cur_goal = expl_manager_->ed_->global_tour_[1];
        if (consecutive_plan_fail_cnt_ == 0 ||
            (cur_goal - last_failed_goal_).norm() > 0.5f) {
          consecutive_plan_fail_cnt_ = 1;
          last_failed_goal_ = cur_goal;
        } else {
          consecutive_plan_fail_cnt_++;
        }
        if (consecutive_plan_fail_cnt_ >= 20) {
          consecutive_plan_fail_cnt_ = 0;
          if ((cur_goal - home_pos_.cast<float>()).norm() > 0.5f) {
            expl_manager_->markGoalFailed(cur_goal, 45.0);
            ROS_WARN("[PLAN_TRAJ] Goal (%.2f, %.2f, %.2f) failed local planning "
                     "20 times consecutively; blacklisting 45s and replanning "
                     "global path",
                     cur_goal.x(), cur_goal.y(), cur_goal.z());
            updateTopoAndGlobalPath();
          } else {
            ROS_WARN("[PLAN_TRAJ] Repeated local planning failures while "
                     "returning home; entering CAUTION to recover");
            transitState(CAUTION, "PLAN_TRAJ: repeated fail returning home",
                         true);
          }
        }
      }

    } else if (res == START_FAIL) {
      transitState(CAUTION, "PLAN_TRAJ: start failed", true);
    } else {
      cout << "330?" << endl;
    }
    break;
  }

  case EXEC_TRAJ: {
    if (expl_manager_->ed_->global_tour_.size() == 2 &&
        (expl_manager_->ed_->global_tour_[1] - home_pos_.cast<float>()).norm() <
            0.25f &&
        (home_pos_.cast<float>() - fd_->odom_pos_).norm() < 0.35f) {
      transitState(FINISH, "EXEC_TRAJ: reached exploration_start");
      break;
    }
    // collision check
    double collision_time;
    bool safe = planner_manager_->checkTrajCollision(collision_time);
    if (!safe) {
      transitState(
          PLAN_TRAJ,
          "safetyCallback: not safe, time:" + to_string(collision_time), true);
      if (collision_time < fp_->replan_time_ + 0.2)
        stopTraj();
    } else if (!planner_manager_->checkTrajVelocity()) {
      transitState(PLAN_TRAJ, "velocity too fast", true);
    }

    break;
  }

  case CAUTION: {
    stopTraj();
    exec_timer_.stop();
    bool success = planner_manager_->flyToSafeRegion(fd_->static_state_);
    if (success) {
      traj_utils::PolyTraj poly_traj_msg;
      auto info = &planner_manager_->local_data_;
      planner_manager_->polyTraj2ROSMsg(poly_traj_msg, info->start_time_);
      fd_->newest_traj_ = poly_traj_msg;
      poly_traj_pub_.publish(fd_->newest_traj_);
      ros::Duration(0.2).sleep();
    }
    exec_timer_.start();
    double dis2occ =
        planner_manager_->lidar_map_interface_->getDisToOcc(fd_->odom_pos_);
    if (dis2occ > planner_manager_->gcopter_config_->dilateRadiusSoft)
      transitState(PLAN_TRAJ, "safe now");
    break;
  }
  case LAND: {
    stopTraj();
    exec_timer_.stop();
    global_path_update_timer_.stop();
    // 没电了！！再飞就会炸鸡，降落！！！
    while (1) {
      quadrotor_msgs::TakeoffLand land_msg;
      land_msg.takeoff_land_cmd = land_msg.LAND;
      land_pub_.publish(land_msg);
      ros::Duration(0.2).sleep();
      ROS_WARN_THROTTLE(1.0, "NO POWER. LAND!!");
    }

    break;
  }
  }
}

void FastExplorationFSM::init(ros::NodeHandle &nh,
                              FastExplorationManager::Ptr &explorer) {
  fp_.reset(new FSMParam);
  fd_.reset(new FSMData);

  /*  Fsm param  */
  nh.param("fsm/thresh_replan", fp_->replan_thresh_, -1.0);
  nh.param("fsm/replan_time", fp_->replan_time_, -1.0);
  nh.param("bubble_astar/resolution_astar", fp_->bubble_a_star_resolution, 0.1);
  nh.param("fsm/debug_planner", debug_planner, false);
  nh.param("fsm/emergency_replan_control_error",
           fp_->emergency_replan_control_error, 0.3);
  nh.param("fsm/replan_time_after_traj_start",
           fp_->replan_time_after_traj_start_, 0.5);
  nh.param("fsm/replan_time_before_traj_end", fp_->replan_time_before_traj_end_,
           0.5);
  std::vector<double> home_pos_vec;
  nh.getParam("home", home_pos_vec);
  task_max_duration_ = 600.0; // default, in case the config does not set it
  nh.getParam("task_max_duration", task_max_duration_);
  nh.param("exploration_start_reach_dis", fp_->start_reach_dis_, 1.0);
  std::vector<double> exploration_start_vec;
  if (nh.getParam("exploration_start", exploration_start_vec) &&
      exploration_start_vec.size() == 3) {
    fd_->exploration_start_ =
        Eigen::Vector3f(exploration_start_vec[0], exploration_start_vec[1],
                        exploration_start_vec[2]);
    fd_->has_exploration_start_ = true;
    ROS_INFO("Preset exploration start point: (%f, %f, %f)",
             fd_->exploration_start_.x(), fd_->exploration_start_.y(),
             fd_->exploration_start_.z());
  } else {
    fd_->has_exploration_start_ = false;
  }
  if (fd_->has_exploration_start_) {
    home_pos_ = fd_->exploration_start_.cast<double>();
    ROS_INFO("Return target aligned with exploration_start: (%f, %f, %f)",
             home_pos_.x(), home_pos_.y(), home_pos_.z());
  } else if (home_pos_vec.size() == 3) {
    home_pos_ = Eigen::Vector3d(home_pos_vec[0], home_pos_vec[1],
                                home_pos_vec[2]);
    ROS_INFO("Home pos: (%f, %f, %f)", home_pos_.x(), home_pos_.y(), home_pos_.z());
  } else {  
    ROS_ERROR("home pos size is not 3, use default home pos (0,0,1)");
    home_pos_ = Eigen::Vector3d(0.0, 0.0, 1.0);
  }
  /* Initialize main modules */
  // expl_manager_.reset(new FastExplorationManager);
  // expl_manager_->initialize(nh);
  expl_manager_ = explorer;
  planner_manager_ = expl_manager_->planner_manager_;

  state_ = EXPL_STATE::INIT;
  fd_->have_odom_ = false;
  fd_->state_str_ = {"INIT",       "GO_TO_START", "WAIT_TRIGGER", "PLAN_TRAJ",
                     "CAUTION",    "EXEC_TRAJ",   "FINISH",       "LAND"};
  fd_->static_state_ = true;
  fd_->trigger_ = false;
  fd_->use_bubble_a_star_ = false;
  battary_sub_ =
      nh.subscribe("/mavros/battery", 10, &FastExplorationFSM::battaryCallback,
                   this, ros::TransportHints().tcpNoDelay());

  /* Ros sub, pub and timer */
  // if (debug_planner) {
  //   exec_timer_ = nh.createTimer(ros::Duration(0.01),
  //   &FastExplorationFSM::PlannerDebugFSMCallback, this);
  // } else {
  exec_timer_ = nh.createTimer(ros::Duration(0.01),
                               &FastExplorationFSM::FSMCallback, this);
  // }
  global_path_update_timer_ = nh.createTimer(
      ros::Duration(0.2), &FastExplorationFSM::globalPathUpdateCallback, this);
  trigger_sub_ = nh.subscribe("/waypoint_generator/waypoints", 1,
                              &FastExplorationFSM::triggerCallback, this);
  replan_pub_ = nh.advertise<std_msgs::Empty>("/planning/replan", 10);

  heartbeat_pub_ = nh.advertise<std_msgs::Empty>("/planning/heartbeat", 10);
  land_pub_ =
      nh.advertise<quadrotor_msgs::TakeoffLand>("/px4ctrl/takeoff_land", 10);
  finish_pub_ =
      nh.advertise<std_msgs::Empty>("/planning/finish", 1, true);

  poly_traj_pub_ =
      nh.advertise<traj_utils::PolyTraj>("/planning/trajectory", 10);
  poly_yaw_traj_pub_ =
      nh.advertise<traj_utils::PolyTraj>("/planning/yaw_trajectory", 10);
  time_cost_pub_ = nh.advertise<std_msgs::Float32>("/time_cost", 10);
  static_pub_ = nh.advertise<std_msgs::Bool>("/planning/static", 10);
  state_pub_ = nh.advertise<visualization_msgs::Marker>("/planning/state", 10);
  virtual_door_pub_ =
      nh.advertise<visualization_msgs::MarkerArray>("/planning/virtual_doors",
                                                    1, true);
  odom_axes_pub_ = nh.advertise<visualization_msgs::MarkerArray>(
      "/planning/odom_axes", 1, true);

  string odom_topic, cloud_topic;
  nh.getParam("odometry_topic", odom_topic);
  nh.getParam("cloud_topic", cloud_topic);
  // NOTE: the odometry stream is published much faster than the LiDAR cloud
  // (e.g. 200Hz vs 3-10Hz). With small queues ApproximateTime keeps marking the
  // fast topic as "dropped" and never emits a synced pair, so use generous
  // queue sizes.
  cloud_sub_.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(
      nh, cloud_topic, 10));
  odom_sub_.reset(
      new message_filters::Subscriber<nav_msgs::Odometry>(nh, odom_topic, 1000));
  sync_cloud_odom_.reset(new message_filters::Synchronizer<SyncPolicyCloudOdom>(
      SyncPolicyCloudOdom(1000), *cloud_sub_, *odom_sub_));
  sync_cloud_odom_->registerCallback(
      boost::bind(&FastExplorationFSM::CloudOdomCallback, this, _1, _2));

  // Visualize the configured virtual doors (latched). 仅仿真调试需要
  if (vizEnabled()) {
    vizVirtualDoors();
    vizOdomAxes();
  }
}

void FastExplorationFSM::battaryCallback(
    const sensor_msgs::BatteryStateConstPtr &msg) {
  // if(msg->voltage < 21.0){
  //   transitState(LAND, "battary low");
  // }
}

void FastExplorationFSM::updateTopoAndGlobalPath() {
  if (state_ == FINISH || state_ == LAND) {
    global_path_update_timer_.stop();
    return;
  }
  if (!(state_ == WAIT_TRIGGER || state_ == PLAN_TRAJ || state_ == EXEC_TRAJ)) {
    global_path_update_timer_.stop();
    // expl_manager_->frontier_manager_ptr_->viz_pocc();
    expl_manager_->frontier_manager_ptr_->visfrtcluster();
    global_path_update_timer_.start();
    return;
  }
  static int cnt = 0;
  cnt++;

  global_path_update_timer_.stop();
  ros::Time t2 = ros::Time::now();
  planner_manager_->topo_graph_->getRegionsToUpdate();
  // cout << "getRegionsToUpdate time cost:" << (ros::Time::now() - t2).toSec()
  // * 1000 << "ms" << endl;
  planner_manager_->topo_graph_->updateSkeleton();

  ros::Time t3 = ros::Time::now();
  planner_manager_->topo_graph_->updateOdomNode(fd_->odom_pos_, fd_->odom_yaw_);
  planner_manager_->topo_graph_->updateHistoricalOdoms();

  if (planner_manager_->topo_graph_->odom_node_->neighbors_.empty()) {
    double time;
    if (planner_manager_->local_data_.traj_id_ > 1) {
      bool safe = planner_manager_->checkTrajCollision(time);
      if (!safe) {
        transitState(CAUTION, "odom_node no nbrs");
      } else {
        global_path_update_timer_.start();

        return;
      }
    } else {
      transitState(CAUTION, "odom_node no nbrs");
    }
    global_path_update_timer_.start();
    return;
  }
  if (planner_manager_->local_data_.traj_id_ > 1) {

    double curr_time =
        (ros::Time::now() - planner_manager_->local_data_.start_time_).toSec();
    double time;
    bool safe = planner_manager_->checkTrajCollision(time);
    double total_time = planner_manager_->local_data_.duration_;
    double time2end = total_time - curr_time;

    if (safe && curr_time < fp_->replan_time_after_traj_start_ &&
        time2end > fp_->replan_time_before_traj_end_) {
      global_path_update_timer_.start();
      return;
    }
  }
  cout << endl << endl;
  cout << "\033[1;33m------------- <" << cnt
       << "> Plan Global Path start---------------" << "\033[0m" << endl;
  planner_manager_->topo_graph_->log << "<" << cnt << ">" << endl;
  ros::Time t4 = ros::Time::now();
  // cout << "updateSkeleton time cost:" << (t3 - t2).toSec() * 1000 << "ms" <<
  // endl; if( (t3 - t1).toSec() * 1000 > 100){
  //   ROS_ERROR("time too long");
  //   exit(0);
  // }
  ROS_INFO("update topo skeleton cost: %fms, update odom vertex cost:%fms ",
           (t3 - t2).toSec() * 1000, (t4 - t3).toSec() * 1000);
  Eigen::Vector3d vel = fd_->odom_vel_.cast<double>();
  Eigen::Vector3d odom = fd_->odom_pos_.cast<double>();
  int res = expl_manager_->planGlobalPath(odom, vel, home_pos_, fd_->trigger_ &&
    (ros::Time::now() - task_start_time_).toSec() > task_max_duration_);
  ros::Time t5 = ros::Time::now();

  cout << "\033[1;33m-------------Plan Global Path end-----------------"
       << "\033[0m" << endl
       << endl;

  if (vizEnabled()) {
    planner_manager_->graph_visualizer_->vizBox(planner_manager_->topo_graph_);
    if (expl_manager_->ep_->view_graph_)
      planner_manager_->graph_visualizer_->vizGraph(
          planner_manager_->topo_graph_);
  }
  std_msgs::Float32 time_cost;
  double time_cost_now = (t5 - t2).toSec() * 1000;
  time_cost.data = time_cost_now;
  time_cost_pub_.publish(time_cost);

  cout << "total time cost: " << time_cost_now << "ms" << endl;
  if (state_ == FINISH || state_ == LAND) {
    return;
  }
  if (res == NO_FRONTIER && state_ != WAIT_TRIGGER) {
    transitState(FINISH, "planGlobalPath: no frontier");
  } else if (res == SUCCEED && state_ != WAIT_TRIGGER) {
    transitState(PLAN_TRAJ, "planGlobalPath: succeed");
  }

  if (vizEnabled()) {
    expl_manager_->frontier_manager_ptr_->viz_pocc();
    expl_manager_->frontier_manager_ptr_->visfrtcluster();
  }
  static ros::Time t_p = ros::Time::now();
  if ((ros::Time::now() - t_p).toSec() > 5.0) {
    expl_manager_->frontier_manager_ptr_->printMemoryCost();
    t_p = ros::Time::now();
  }
  global_path_update_timer_.start();
  cout << "viz&&print cost:" << (ros::Time::now() - t5).toSec() * 1000 << "ms"
       << endl;
}

void FastExplorationFSM::globalPathUpdateCallback(const ros::TimerEvent &e) {
  updateTopoAndGlobalPath();
}
