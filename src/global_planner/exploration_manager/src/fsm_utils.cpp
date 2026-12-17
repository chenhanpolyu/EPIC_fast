#include <epic_planner/expl_data.h>
#include <epic_planner/fast_exploration_fsm.h>
#include <visualization_msgs/MarkerArray.h>

void FastExplorationFSM::vizVirtualDoors() {
  const auto &doors = planner_manager_->lidar_map_interface_->lp_->virtual_doors_;
  visualization_msgs::MarkerArray arr;
  for (size_t i = 0; i < doors.size(); i++) {
    const auto &door = doors[i];
    // rotation that maps +Z to the door normal (used by the disk cylinder)
    Eigen::Quaternionf q_z =
        Eigen::Quaternionf::FromTwoVectors(Eigen::Vector3f::UnitZ(),
                                           door.normal_);
    // rotation that maps +X to the door normal (used by the arrow)
    Eigen::Quaternionf q_x =
        Eigen::Quaternionf::FromTwoVectors(Eigen::Vector3f::UnitX(),
                                           door.normal_);
    // two orthogonal in-plane basis vectors
    Eigen::Vector3f tmp = std::fabs(door.normal_.x()) < 0.9
                              ? Eigen::Vector3f::UnitX()
                              : Eigen::Vector3f::UnitY();
    Eigen::Vector3f e1 = door.normal_.cross(tmp).normalized();
    Eigen::Vector3f e2 = door.normal_.cross(e1).normalized();

    // disk surface (thin cylinder oriented along the normal)
    visualization_msgs::Marker disk;
    disk.header.frame_id = "world";
    disk.header.stamp = ros::Time::now();
    disk.ns = "virtual_door_surface";
    disk.id = i;
    disk.type = visualization_msgs::Marker::CYLINDER;
    disk.action = visualization_msgs::Marker::ADD;
    disk.pose.position.x = door.center_.x();
    disk.pose.position.y = door.center_.y();
    disk.pose.position.z = door.center_.z();
    disk.pose.orientation.x = q_z.x();
    disk.pose.orientation.y = q_z.y();
    disk.pose.orientation.z = q_z.z();
    disk.pose.orientation.w = q_z.w();
    disk.scale.x = disk.scale.y = 2.0 * door.radius_;
    disk.scale.z = 0.05;
    disk.color.r = 1.0f;
    disk.color.g = 0.2f;
    disk.color.b = 0.2f;
    disk.color.a = 0.4f;
    arr.markers.push_back(disk);

    // circle outline: points are given in world coordinates, so keep the
    // marker pose at the origin with an identity orientation.
    visualization_msgs::Marker circle;
    circle.header = disk.header;
    circle.ns = "virtual_door_edge";
    circle.id = i;
    circle.type = visualization_msgs::Marker::LINE_STRIP;
    circle.action = visualization_msgs::Marker::ADD;
    circle.pose.orientation.w = 1.0;
    circle.scale.x = 0.05;
    circle.color.r = 1.0f;
    circle.color.g = 0.0f;
    circle.color.b = 0.0f;
    circle.color.a = 1.0f;
    const int seg = 64;
    for (int k = 0; k <= seg; k++) {
      double a = 2.0 * M_PI * k / seg;
      Eigen::Vector3f p =
          door.center_ + door.radius_ * (cos(a) * e1 + sin(a) * e2);
      geometry_msgs::Point gp;
      gp.x = p.x();
      gp.y = p.y();
      gp.z = p.z();
      circle.points.push_back(gp);
    }
    arr.markers.push_back(circle);

    // normal arrow
    visualization_msgs::Marker arrow;
    arrow.header = disk.header;
    arrow.ns = "virtual_door_normal";
    arrow.id = i;
    arrow.type = visualization_msgs::Marker::ARROW;
    arrow.action = visualization_msgs::Marker::ADD;
    arrow.pose.position.x = door.center_.x();
    arrow.pose.position.y = door.center_.y();
    arrow.pose.position.z = door.center_.z();
    arrow.pose.orientation.x = q_x.x();
    arrow.pose.orientation.y = q_x.y();
    arrow.pose.orientation.z = q_x.z();
    arrow.pose.orientation.w = q_x.w();
    arrow.scale.x = 0.6;
    arrow.scale.y = 0.12;
    arrow.scale.z = 0.12;
    arrow.color.r = 0.1f;
    arrow.color.g = 0.1f;
    arrow.color.b = 1.0f;
    arrow.color.a = 1.0f;
    arr.markers.push_back(arrow);

    // text label with the door index
    visualization_msgs::Marker text;
    text.header = disk.header;
    text.ns = "virtual_door_text";
    text.id = i;
    text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::Marker::ADD;
    text.pose.position.x = door.center_.x();
    text.pose.position.y = door.center_.y();
    text.pose.position.z =
        door.center_.z() + door.radius_ + 0.5f;
    text.pose.orientation.w = 1.0;
    text.scale.z = 0.6;
    text.color.r = 1.0f;
    text.color.g = 1.0f;
    text.color.b = 0.0f;
    text.color.a = 1.0f;
    text.text = "door " + std::to_string(i) + " (r=" +
                std::to_string(door.radius_).substr(0, 4) + ")";
    arr.markers.push_back(text);
  }
  virtual_door_pub_.publish(arr);
}

// 在 RViz 中绘制里程计坐标系参考：以飞机当前位置为中心，每 5m 一个小坐标轴
// (x红/y绿/z蓝) 并标注 (x, y) 坐标，另标出里程计原点、飞机当前位置和探索起始点，
// 方便手动挑选一个合理的起始点。
void FastExplorationFSM::vizOdomAxes() {
  const double half = 25.0; // 覆盖范围 ±25m
  const double step = 5.0;  // 网格间距
  const double axis_len = 1.0;
  Eigen::Vector3f c = fd_->have_odom_ ? fd_->odom_pos_ : Eigen::Vector3f::Zero();
  c.z() = 0.0f;

  visualization_msgs::MarkerArray arr;

  // 所有小坐标轴合成一个 LINE_LIST（带逐顶点颜色），省 marker 数量
  visualization_msgs::Marker axes;
  axes.header.frame_id = "world";
  axes.header.stamp = ros::Time::now();
  axes.ns = "coord_axes";
  axes.id = 0;
  axes.type = visualization_msgs::Marker::LINE_LIST;
  axes.action = visualization_msgs::Marker::ADD;
  axes.pose.orientation.w = 1.0;
  axes.scale.x = 0.06;

  visualization_msgs::Marker texts;
  texts.header = axes.header;
  texts.ns = "coord_text";
  texts.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  texts.action = visualization_msgs::Marker::ADD;
  texts.pose.orientation.w = 1.0;
  texts.scale.z = 0.45;
  texts.color.r = 1.0f;
  texts.color.g = 1.0f;
  texts.color.b = 0.2f;
  texts.color.a = 1.0f;

  auto addAxis = [&](const Eigen::Vector3f &o, float len) {
    const float cols[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0.4f, 1}};
    for (int a = 0; a < 3; ++a) {
      Eigen::Vector3f e = o;
      e(a) += len;
      geometry_msgs::Point p0, p1;
      p0.x = o.x(); p0.y = o.y(); p0.z = o.z();
      p1.x = e.x(); p1.y = e.y(); p1.z = e.z();
      axes.points.push_back(p0);
      axes.points.push_back(p1);
      std_msgs::ColorRGBA col;
      col.r = cols[a][0]; col.g = cols[a][1]; col.b = cols[a][2]; col.a = 1.0f;
      axes.colors.push_back(col);
      axes.colors.push_back(col);
    }
  };

  int id = 0;
  for (double x = std::floor((c.x() - half) / step) * step; x <= c.x() + half;
       x += step) {
    for (double y = std::floor((c.y() - half) / step) * step; y <= c.y() + half;
         y += step) {
      addAxis(Eigen::Vector3f(x, y, 0.0f), axis_len);
      visualization_msgs::Marker t = texts;
      t.id = id++;
      t.pose.position.x = x;
      t.pose.position.y = y;
      t.pose.position.z = 0.4;
      char buf[64];
      snprintf(buf, sizeof(buf), "%.0f, %.0f", x, y);
      t.text = buf;
      arr.markers.push_back(t);
    }
  }
  arr.markers.push_back(axes);

  // 里程计坐标系原点
  visualization_msgs::Marker origin;
  origin.header = axes.header;
  origin.ns = "odom_origin";
  origin.id = 0;
  origin.type = visualization_msgs::Marker::ARROW;
  origin.action = visualization_msgs::Marker::ADD;
  origin.pose.orientation.w = 1.0;
  origin.scale.x = 2.0; origin.scale.y = 0.25; origin.scale.z = 0.25;
  origin.color.r = 1.0f; origin.color.g = 1.0f; origin.color.b = 1.0f;
  origin.color.a = 1.0f;
  arr.markers.push_back(origin);

  visualization_msgs::Marker origin_txt = texts;
  origin_txt.id = 100000;
  origin_txt.pose.position.z = 1.0;
  origin_txt.scale.z = 0.7;
  origin_txt.color.r = origin_txt.color.g = origin_txt.color.b = 1.0f;
  origin_txt.text = "odom origin (0, 0, 0)";
  arr.markers.push_back(origin_txt);

  // 飞机当前位置
  if (fd_->have_odom_) {
    visualization_msgs::Marker cur;
    cur.header = axes.header;
    cur.ns = "drone_pos";
    cur.id = 0;
    cur.type = visualization_msgs::Marker::SPHERE;
    cur.action = visualization_msgs::Marker::ADD;
    cur.pose.position.x = fd_->odom_pos_.x();
    cur.pose.position.y = fd_->odom_pos_.y();
    cur.pose.position.z = fd_->odom_pos_.z();
    cur.pose.orientation.w = 1.0;
    cur.scale.x = cur.scale.y = cur.scale.z = 0.6;
    cur.color.g = 1.0f; cur.color.a = 1.0f;
    arr.markers.push_back(cur);

    visualization_msgs::Marker ct = texts;
    ct.id = 100001;
    ct.pose.position.x = fd_->odom_pos_.x();
    ct.pose.position.y = fd_->odom_pos_.y();
    ct.pose.position.z = fd_->odom_pos_.z() + 1.2;
    ct.scale.z = 0.8;
    ct.color.r = 0.2f; ct.color.g = 1.0f; ct.color.b = 0.2f;
    char buf[128];
    snprintf(buf, sizeof(buf), "drone (%.2f, %.2f, %.2f)", fd_->odom_pos_.x(),
             fd_->odom_pos_.y(), fd_->odom_pos_.z());
    ct.text = buf;
    arr.markers.push_back(ct);
  }

  // 预设探索起始点
  if (fd_->has_exploration_start_) {
    visualization_msgs::Marker st;
    st.header = axes.header;
    st.ns = "exploration_start";
    st.id = 0;
    st.type = visualization_msgs::Marker::SPHERE;
    st.action = visualization_msgs::Marker::ADD;
    st.pose.position.x = fd_->exploration_start_.x();
    st.pose.position.y = fd_->exploration_start_.y();
    st.pose.position.z = fd_->exploration_start_.z();
    st.pose.orientation.w = 1.0;
    st.scale.x = st.scale.y = st.scale.z = 0.7;
    st.color.r = 1.0f; st.color.g = 0.6f; st.color.a = 1.0f;
    arr.markers.push_back(st);

    visualization_msgs::Marker tt = texts;
    tt.id = 100002;
    tt.pose.position.x = fd_->exploration_start_.x();
    tt.pose.position.y = fd_->exploration_start_.y();
    tt.pose.position.z = fd_->exploration_start_.z() + 1.2;
    tt.scale.z = 0.8;
    tt.color.r = 1.0f; tt.color.g = 0.6f; tt.color.b = 0.0f;
    char buf[128];
    snprintf(buf, sizeof(buf), "exploration_start (%.2f, %.2f, %.2f)",
             fd_->exploration_start_.x(), fd_->exploration_start_.y(),
             fd_->exploration_start_.z());
    tt.text = buf;
    arr.markers.push_back(tt);
  }

  odom_axes_pub_.publish(arr);
}

void FastExplorationFSM::pubState() {

  std_msgs::Empty heartbeat_msg;
  heartbeat_pub_.publish(heartbeat_msg);
  std_msgs::Bool msg;
  msg.data = fd_->static_state_;
  static_pub_.publish(msg);
  if (!vizEnabled())
    return; // 真机部署时不需要每帧发状态文字 marker(100Hz)
  Marker state_marker;
  state_marker.type = Marker::TEXT_VIEW_FACING;
  state_marker.pose.position.x = fd_->odom_pos_.x();
  state_marker.pose.position.y = fd_->odom_pos_.y();
  state_marker.pose.position.z = fd_->odom_pos_.z();
  state_marker.pose.orientation.w = 1.0;
  state_marker.scale.x = state_marker.scale.y = state_marker.scale.z = 0.5;
  state_marker.action = Marker::ADD;
  state_marker.color.r = 1.0;
  state_marker.color.a = 1.0;
  state_marker.text = fd_->state_str_[int(state_)];
  state_marker.header.frame_id = "world";
  state_marker.header.stamp = ros::Time::now();

  state_pub_.publish(state_marker);
}

int FastExplorationFSM::callExplorationPlanner() {
  // if (planner_manager_->lidar_map_interface_->getDisToOcc(fd_->odom_pos_) < planner_manager_->gcopter_config_->dilateRadiusHard)
  //   return START_FAIL;
  if (planner_manager_->topo_graph_->odom_node_->neighbors_.empty())
    return START_FAIL;
  if (expl_manager_->ed_->global_tour_.size() < 2) {
    if ((home_pos_.cast<float>() - fd_->odom_pos_).norm() < 0.35f)
      return NO_FRONTIER;
    updateTopoAndGlobalPath();
    return FAIL;
  }
  if (expl_manager_->ed_->global_tour_.size() == 2 &&
      (expl_manager_->ed_->global_tour_[1] - home_pos_.cast<float>()).norm() <
          0.25f &&
      (expl_manager_->ed_->global_tour_[1] - fd_->odom_pos_).norm() < 0.35f) {
    return NO_FRONTIER;
  }

  // debug
  if (planner_manager_->lidar_map_interface_->getDisToOcc(expl_manager_->ed_->next_goal_node_->center_) <
      planner_manager_->topo_graph_->bubble_min_radius_) { // TODO:
    cout << "410:  next goal in occ, update it" << endl;
    updateTopoAndGlobalPath();
    return FAIL;
  }
  vector<Eigen::Vector3f> path_next_goal;

  int res = planner_manager_->fast_searcher_->search(planner_manager_->topo_graph_->odom_node_, fd_->odom_vel_,
                                                     expl_manager_->ed_->next_goal_node_,
                                                     0.2, path_next_goal);
  if (res == ParallelBubbleAstar::NO_PATH) {
    ROS_ERROR("ExplorationPlanner: No path to goal");
    return FAIL;

  } else if (res == ParallelBubbleAstar::START_FAIL) {
    ROS_ERROR("ExplorationPlanner: Start point in occ");
    return START_FAIL;
  } else if (res == ParallelBubbleAstar::END_FAIL) {
    ROS_ERROR("ExplorationPlanner: End point in occ");
    return FAIL;
  } else if (res == ParallelBubbleAstar::TIME_OUT) {
    ROS_ERROR("ExplorationPlanner: Time out");
    return FAIL;
  }

  // Final safeguard: the path to the next goal must not cross a virtual door.
  if (planner_manager_->lidar_map_interface_->isPathCrossDoor(path_next_goal)) {
    ROS_WARN("ExplorationPlanner: path to next goal crosses a virtual door, "
             "re-plan the global path");
    updateTopoAndGlobalPath();
    return FAIL;
  }
  if (planner_manager_->lidar_map_interface_->isPathSteepDescent(
          path_next_goal, 0.35f, 3.0f)) {
    ROS_WARN_THROTTLE(
        1.0,
        "ExplorationPlanner: path to next goal descends too steeply into "
        "LiDAR blind cone, re-plan global path");
    updateTopoAndGlobalPath();
    return FAIL;
  }

  auto info = &planner_manager_->local_data_;

  if (!fd_->static_state_) {
    double plan_finish_time_exp = (ros::Time::now() - info->start_time_).toSec() + fp_->replan_time_;
    plan_finish_time_exp = std::max(0.0, std::min(plan_finish_time_exp, info->duration_));
    Eigen::Vector3d start_exp = info->minco_traj_.getPos(plan_finish_time_exp);
    path_next_goal.insert(path_next_goal.begin(), start_exp.cast<float>());
  }
  vector<Eigen::Vector3f> path_next_goal_tmp;
  path_next_goal_tmp.push_back(path_next_goal[0]);

  for (int i = 1; i < path_next_goal.size();) {
    Eigen::Vector3f end_pt = path_next_goal_tmp.back();
    if ((path_next_goal[i] - end_pt).norm() > 1.0) {
      Eigen::Vector3f dir = (path_next_goal[i] - end_pt).normalized();
      path_next_goal_tmp.push_back(end_pt + 1.0 * dir);
    } else if ((path_next_goal[i] - end_pt).norm() < 0.01) {
      i++;
    } else {
      path_next_goal_tmp.push_back(path_next_goal[i]);
      i++;
    }
  }
  expl_manager_->ed_->path_next_goal_.swap(path_next_goal_tmp);
  Eigen::Vector3f velVec = Eigen::Vector3f::Zero();
  if (expl_manager_->ed_->global_tour_.size() > 2) {
     velVec = expl_manager_->ed_->global_tour_[2] - expl_manager_->ed_->global_tour_[1];
  }
  if (planner_manager_->planExploreTraj(expl_manager_->ed_->path_next_goal_, velVec,
    fd_->static_state_)) {
    traj_utils::PolyTraj poly_traj_msg;
    planner_manager_->polyTraj2ROSMsg(poly_traj_msg, info->start_time_);
    fd_->newest_traj_ = poly_traj_msg;
    // 偏航角轨迹规划已注释，不再生成/发布 yaw 轨迹
    // traj_utils::PolyTraj poly_yaw_traj_msg;
    // planner_manager_->polyYawTraj2ROSMsg(poly_yaw_traj_msg, info->start_time_);
    // fd_->newest_yaw_traj_ = poly_yaw_traj_msg;
    return SUCCEED;
  } else {
    return FAIL;
  }
}

void FastExplorationFSM::triggerCallback(const nav_msgs::PathConstPtr &msg) {
  if (msg->poses[0].pose.position.z < -0.1)
    return;

  if (state_ != WAIT_TRIGGER)
    return;
  fd_->trigger_ = true;
  cout << "Triggered!" << endl;
  total_time_ = ros::Time::now().toSec();
  task_start_time_ = ros::Time::now();
  transitState(PLAN_TRAJ, "triggerCallback");
}

void FastExplorationFSM::CloudOdomCallback(const sensor_msgs::PointCloud2ConstPtr &msg,
      const nav_msgs::Odometry::ConstPtr &odom_) {
  ros::Time t1 = ros::Time::now();
  planner_manager_->lidar_map_interface_->updateCloudMapOdometry(msg, odom_);
  double collision_time;
  bool safe = planner_manager_->checkTrajCollision(collision_time);
  if (!safe && (state_ == GO_TO_START || state_ == PLAN_TRAJ ||
                state_ == EXEC_TRAJ)) {
    EXPL_STATE replan_state =
        (state_ == GO_TO_START) ? GO_TO_START : PLAN_TRAJ;
    transitState(replan_state,
                 "safetyCallback: not safe, time:" + to_string(collision_time),
                 true);
    if (collision_time < fp_->replan_time_ + 0.2)
      stopTraj();
  }
  ros::Time t2 = ros::Time::now();
  ros::Time t3 = ros::Time::now();

  if (planner_manager_->lidar_map_interface_->ld_->lidar_cloud_.points.empty())
    return;
  auto& ld = planner_manager_->lidar_map_interface_->ld_;
  fd_->odom_pos_ = ld->lidar_pose_;
  fd_->odom_vel_ = ld->lidar_vel_;

  fd_->odom_yaw_ = (float)tf::getYaw(odom_->pose.pose.orientation);
  planner_manager_->local_data_.curr_pos_ = fd_->odom_pos_.cast<double>();
  planner_manager_->local_data_.curr_vel_ = fd_->odom_vel_.cast<double>();
  planner_manager_->topo_graph_->odom_node_->center_ = fd_->odom_pos_;
  fd_->have_odom_ = true;
  vector<ClusterInfo::Ptr> new_clusters;
  vector<int> cluster_removed;
  expl_manager_->frontier_manager_ptr_->updateFrontierClusters(new_clusters, cluster_removed);
  for (auto &cls : new_clusters) {
    cls->odom_id_ = planner_manager_->topo_graph_->history_odom_nodes_.size() - 1;
  }
  ros::Time t4 = ros::Time::now();

  ROS_INFO_STREAM_THROTTLE(1.0, "cloud odom callback cost: " << "ikd-tree insert:" << (t2 - t1).toSec() * 1000 << "ms  "
                                                             << "update frontier clusters: " << (t4 - t3).toSec() * 1000 << "ms  "
                                                             << "total: " << (t4 - t1).toSec() * 1000 << "ms" << endl);
}

void FastExplorationFSM::transitState(EXPL_STATE new_state, string pos_call, bool red) {
  int pre_s = int(state_);
  state_ = new_state;
  if (!red) {
    cout << "\033[32m[" + pos_call + "]\033[0m: from " + fd_->state_str_[pre_s] + " to " + fd_->state_str_[int(new_state)] << endl;
  } else {
    cout << "\033[31m[" + pos_call + "]\033[0m: from " + fd_->state_str_[pre_s] + " to " + fd_->state_str_[int(new_state)] << endl;
  }
}

void FastExplorationFSM::stopTraj() {
  replan_pub_.publish(std_msgs::Empty());
  ros::Time time_now = ros::Time::now();
  ros::Time start_time = planner_manager_->local_data_.start_time_;
  double curr_dur = planner_manager_->local_data_.duration_;
  planner_manager_->local_data_.duration_ = min(curr_dur, (time_now - start_time).toSec() + fp_->replan_time_);
  if (planner_manager_->local_data_.duration_ <= (time_now - start_time).toSec())
    fd_->static_state_ = true;
}
