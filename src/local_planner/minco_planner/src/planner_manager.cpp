/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2023-12-28 14:48:50
 * @LastEditTime: 2023-12-30 15:02:15
 * @Description:
 * @
 * @Copyright (c) 2023 by ning-zelin, All Rights Reserved.
 */
// #include <fstream>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <plan_manage/planner_manager.h>
#include <std_msgs/Int32.h>
#include <thread>
#include <visualization_msgs/Marker.h>

namespace fast_planner {
// SECTION interfaces for setup and query

FastPlannerManager::FastPlannerManager() {}

FastPlannerManager::~FastPlannerManager() {
  lidar_map_interface_.reset();
  gcopter_viz_.reset();
  std::cout << "des manager" << std::endl;
}

void FastPlannerManager::printTimeCost(double time_threhold, double time_cost,
                                       string printInfo) {
  if (time_cost > time_threhold) {
    std::cout << "\033[31m " << printInfo << time_cost << " ms" << "\033[0m"
              << std::endl;
  } else {
    std::cout << "\033[32m " << printInfo << time_cost << " ms" << "\033[0m"
              << std::endl;
  }
}

void FastPlannerManager::initPlanModules(
    ros::NodeHandle &nh, ParallelBubbleAstar::Ptr &parallel_path_finder,
    TopoGraph::Ptr &graph) {

  local_data_.traj_id_ = 0;

  lidar_map_interface_ = graph->lidar_map_interface_;
  nh.getParam("max_traj_len", max_traj_len_);
  nh.getParam("lidar_perception/max_ray_length", max_ray_length);
  nh.getParam("lidar_perception/fov_up", fov_up);
  nh.getParam("lidar_perception/fov_down", fov_down);
  nh.getParam("lidar_perception/lidar_pitch", lidar_pitch);
 
  double lidar_pitch_rad = pcl::deg2rad(lidar_pitch);
  
  // 创建绕y轴旋转的四元数
  // 注意：tf::Quaternion的参数是(滚转, 俯仰, 偏航)，顺序是x, y, z轴
  tf::Quaternion rotation;
  rotation.setRPY(0.0, lidar_pitch_rad, 0.0);  // 只绕y轴旋转
  
  // 创建变换：旋转为上述四元数，平移为零向量
  body_to_lidar.setOrigin(tf::Vector3(0, 0, 0));
  body_to_lidar.setRotation(rotation);

  gcopter_viz_.reset(new Visualizer);
  gcopter_viz_->init(nh);
  gcopter_config_.reset(new GcopterConfig);
  gcopter_config_->init(nh);

  graph_visualizer_.reset(new GraphVisualizer);
  graph_visualizer_->init(nh);
  bubble_path_finder_.reset(new BubbleAstar);
  bubble_path_finder_->init(nh, lidar_map_interface_);
  topo_graph_ = graph;

  parallel_path_finder_ = parallel_path_finder;
  fast_searcher_.reset(new FastSearcher);
  fast_searcher_->init(topo_graph_, bubble_path_finder_);

  pos_sub = nh.subscribe("/quad_0/lidar_slam/odom", 10,
                         &FastPlannerManager::posCallback, this);
  goal_sub = nh.subscribe("/move_base_simple/goal", 10,
                          &FastPlannerManager::goalCallback, this);
  yaw_state_pub = nh.advertise<std_msgs::Int32>("/quad_0/yaw_state", 10);
}

// test_gs
void FastPlannerManager::posCallback(const nav_msgs::OdometryConstPtr &msg) {

  // 提取四元数
  double roll, pitch;
  tf::Quaternion quat;
  tf::quaternionMsgToTF(msg->pose.pose.orientation, quat);
  world_to_base_trans = tf::Vector3(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
// 创建从世界到机体的变换
  // tf::Transform base_to_world(tf::Quaternion(0, 0, 0, 1), world_to_base_trans);
  // world_to_base = base_to_world.inverse();
  // 将四元数转换为Euler角
  tf::Matrix3x3(quat).getRPY(roll, pitch, local_data_.curr_yaw_);

}

void FastPlannerManager::goalCallback(
    const geometry_msgs::PoseStampedConstPtr &msg) {
  // 提取四元数
  double roll, pitch;
  tf::Quaternion quat;
  tf::quaternionMsgToTF(msg->pose.orientation, quat);

  // 将四元数转换为Euler角
  tf::Matrix3x3(quat).getRPY(roll, pitch, local_data_.end_yaw_);
}

bool FastPlannerManager::checkTrajVelocity() {
  auto traj = local_data_.minco_traj_;
  double duration = local_data_.duration_;
  if (traj.getPieceNum() <= 0 || !std::isfinite(duration) || duration <= 0.0) {
    return true;
  }
  double curr_time = (ros::Time::now() - local_data_.start_time_).toSec();
  while (curr_time < duration) {
    Vector3d curr_vel = traj.getVel(curr_time);
    if (curr_vel.norm() > gcopter_config_->maxVelMag + 1.0) {
      return false;
    }
    curr_time += 0.3;
  }
  return true;
}

bool FastPlannerManager::checkTrajCollision(double &collision_time) {
  PointType target;
  PointVector nearest_point;
  vector<float> PointDist;

  auto traj = local_data_.minco_traj_;
  double duration = local_data_.duration_;
  if (traj.getPieceNum() <= 0 || !std::isfinite(duration) || duration <= 0.0) {
    collision_time = 0.0;
    return true;
  }
  double curr_time = (ros::Time::now() - local_data_.start_time_).toSec();
  Vector3d last_sphere_cen_;
  if (curr_time > duration) {
    collision_time = duration;
    return true;
  }

  // Virtual doors act as hard constraints: the executed trajectory must not
  // cross any of them. Treat a crossing as an immediate collision so the
  // trajectory is rejected / replanned.
  if (lidar_map_interface_->enable_virtual_door_check_ &&
      !lidar_map_interface_->lp_->virtual_doors_.empty()) {
    double t = curr_time > 0.0 ? curr_time : 0.0;
    Eigen::Vector3f prev = traj.getPos(t).cast<float>();
    while (t < duration) {
      t = std::min(duration, t + 0.05);
      Eigen::Vector3f cur = traj.getPos(t).cast<float>();
      if (lidar_map_interface_->isSegmentCrossDoor(prev, cur)) {
        collision_time = 0.0;
        return false;
      }
      prev = cur;
    }
  }
  if (lidar_map_interface_->lp_ &&
      lidar_map_interface_->lp_->max_descent_angle_deg_ > 0.0) {
    double t = curr_time > 0.0 ? curr_time : 0.0;
    Eigen::Vector3f prev = traj.getPos(t).cast<float>();
    Eigen::Vector3f desc_start = prev;
    while (t < duration) {
      t = std::min(duration, t + 0.05);
      Eigen::Vector3f cur = traj.getPos(t).cast<float>();
      if (cur.z() >= prev.z()) {
        desc_start = cur;
      } else if (lidar_map_interface_->isSegmentSteepDescent(
                     desc_start, cur, 0.35f, 5.0f)) {
        if (debugLogEnabled())
          ROS_WARN_THROTTLE(
              1.0,
              "[checkTrajCollision] steep blind dive rejected: "
              "(%.2f,%.2f,%.2f)->(%.2f,%.2f,%.2f)",
              desc_start.x(), desc_start.y(), desc_start.z(),
              cur.x(), cur.y(), cur.z());
        collision_time = 0.0;
        return false;
      }
      prev = cur;
    }
  }

  if (curr_time < 0.0) {
    curr_time = 0.0;
  }
  double d0 = lidar_map_interface_->getDisToOcc(traj.getPos(curr_time));
  if (d0 < gcopter_config_->dilateRadiusHard) {
    double escape_end = std::min(duration, curr_time + 0.4);
    double t_esc = curr_time;
    bool escaped = false;
    double d_best = d0;
    double d_last = d0;
    while (t_esc < escape_end) {
      t_esc = std::min(escape_end, t_esc + 0.05);
      double d = lidar_map_interface_->getDisToOcc(traj.getPos(t_esc));
      d_last = d;
      if (d >= gcopter_config_->dilateRadiusHard) {
        curr_time = t_esc;
        escaped = true;
        break;
      }
      if (d < 0.06 || d < d_best - 0.005) {
        collision_time = t_esc;
        return false;
      }
      if (d > d_best) {
        d_best = d;
      }
    }
    if (!escaped) {
      if (escape_end >= duration - 1e-3 && d_last > d0 + 0.02) {
        collision_time = duration;
        return true;
      }
      collision_time = escape_end;
      return false;
    }
  }
  last_sphere_cen_ = traj.getPos(curr_time);
  double last_radius_ = lidar_map_interface_->getDisToOcc(last_sphere_cen_) -
                        gcopter_config_->dilateRadiusHard;
  while (curr_time < duration) {
    Vector3d curr_pos = traj.getPos(curr_time);
    if ((curr_pos - last_sphere_cen_).norm() < last_radius_) {
      curr_time += 0.05;
      continue;
    }
    // 超出了上一个球的范围, 更新一个球
    last_radius_ = lidar_map_interface_->getDisToOcc(curr_pos) -
                   gcopter_config_->dilateRadiusHard;
    last_sphere_cen_ = curr_pos;
    if (last_radius_ < 0) {
      if (debugLogEnabled())
        ROS_WARN_THROTTLE(
            1.0,
            "[checkTrajCollision] 轨迹不安全: t=%.2fs pos=(%.2f, %.2f, %.2f) "
            "净空=%.2f m < DilateRadiusHard=%.2f m (可调小 DilateRadiusHard "
            "或换更宽的位置)",
            curr_time, curr_pos.x(), curr_pos.y(), curr_pos.z(),
            lidar_map_interface_->getDisToOcc(curr_pos),
            gcopter_config_->dilateRadiusHard);
      collision_time = curr_time;
      return false;
    }
  }
  return true;
}

bool FastPlannerManager::planExploreTraj(const vector<Eigen::Vector3f> &path,
                                         const Eigen::Vector3f& endVel,
                                         bool& is_static) {

  ros::Time start = ros::Time::now();

  vector<Eigen::Vector3d> path_shorten;
  bool use_shorten_path = false;
  int i = 0;
  int j = 0;
  for (j = path.size() - 1; j > 0; j--) {
    if ((path[j] - path[0]).norm() <= max_traj_len_ / 2.0)
      break;
  }
  j = std::min(int(path.size()) - 1, j+1);
  double len = 0.0;
  for (i = 1; i < path.size();) {
    len += (path[i] - path[i - 1]).norm();
    if (len > max_traj_len_ || i == path.size() - 1) {
      break;
    }
    i++;
  }
  int end_idx = max(i, j);
  if (end_idx < path.size() - 1) {
    use_shorten_path = true;
  } else {
    use_shorten_path = false;
  }
  for (int k = 0; k <= end_idx; k++) {
    path_shorten.emplace_back(path[k].cast<double>());
  }

  // 偏航角规划已注释掉，这里改成用路径前向方向直接给定期望机头朝向：
  // 无论路径是否被截断，都用规划段末尾的前进方向作为 end_yaw_，
  // 让机头跟随轨迹前进方向（不再做 FOV 可见性优化）。
  {
    Eigen::Vector3f fwd_dir = path[end_idx] - path[end_idx - 1];
    if (fwd_dir.x() * fwd_dir.x() + fwd_dir.y() * fwd_dir.y() >
        fwd_dir.z() * fwd_dir.z()) {
      local_data_.end_yaw_ = atan2(fwd_dir.y(), fwd_dir.x());
    }
  }
  // 从小到大
  Eigen::Vector3f min_bd, max_bd;
  for (int i = 0; i < 3; i++) {
    min_bd[i] = path_shorten[0][i];
    max_bd[i] = path_shorten[0][i];
  }
  for (const Eigen::Vector3d &waypoint : path_shorten) {
    for (int i = 0; i < 3; i++) {
      if (waypoint[i] < min_bd[i]) {
        min_bd[i] = waypoint[i];
      }
      if (waypoint[i] > max_bd[i]) {
        max_bd[i] = waypoint[i];
      }
    }
  }
  for (int i = 0; i < 2; i++) {
    min_bd[i] = (min_bd[i] - 3.0); // range
    max_bd[i] = (max_bd[i] + 3.0);
  }
  min_bd[2] -= 1.0;
  max_bd[2] += 1.0;

  PointVector Searched_Points;
  lidar_map_interface_->boxSearch(min_bd, max_bd, Searched_Points);

  // 降采样
  std::vector<Eigen::Vector3d> surf_points;
  pcl::VoxelGrid<pcl::PointXYZ> sor;
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_origin(
      new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_tmp(
      new pcl::PointCloud<pcl::PointXYZ>);
  cloud_origin->points = Searched_Points;
  sor.setInputCloud(cloud_origin);
  sor.setLeafSize(0.15, 0.15, 0.15);
  sor.filter(*cloud_tmp);

  surf_points.reserve(cloud_tmp->points.size());
  for (const pcl::PointXYZ &point : cloud_tmp->points) {
    surf_points.emplace_back(point.x, point.y, point.z);
  }

  ros::Time point_process_end_stamp = ros::Time::now();

  std::vector<Eigen::MatrixX4d> hPolys; // 多面体飞行走廊

  sfc_gen::convexCover(gcopter_viz_, path_shorten, surf_points,
                       min_bd.cast<double>(), max_bd.cast<double>(), 7.0,
                       gcopter_config_->corridor_size, hPolys, 1e-6,
                       gcopter_config_->dilateRadiusSoft);
  Eigen::Matrix<double, 3, 4> iniState;
  Eigen::Matrix<double, 3, 4> finState;
  double time_now = (ros::Time::now() - local_data_.start_time_).toSec();
  if (is_static) {
    // TSP、更新地图等会阻塞里程计回调函数，导致这里的数据不准，所以只有static才用
    iniState << local_data_.curr_pos_, Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero();
  } else {
    time_now = std::max(0.0, std::min(time_now, local_data_.duration_));
    Eigen::Vector3d current_pose = local_data_.minco_traj_.getPos(time_now);
    Eigen::Vector3d curr_vel = local_data_.minco_traj_.getVel(time_now);
    Eigen::Vector3d curr_acc = local_data_.minco_traj_.getAcc(time_now);
    Eigen::Vector3d curr_jerk = local_data_.minco_traj_.getJer(time_now);
    iniState << current_pose, curr_vel, curr_acc, curr_jerk;
  }

  Eigen::Vector4d bh;
  bh << iniState.topLeftCorner<3, 1>(), 1.0;
  int start_idx = -1;
  for (int i = hPolys.size() - 1; i >= 0; i--) {
    Eigen::MatrixX4d hp = hPolys[i];
    if ((((hp * bh).array() > -1.0e-6).cast<int>().sum() <= 0)) {
      start_idx = i;
      break;
    }
  }
  if (start_idx == -1) {
    // 当前位置不在任何一条走廊里: 无法确定参考点。
    // 注意: 这里必须直接返回, 否则会用 start_idx = -1 去做
    // hPolys.erase(begin(), begin()+(-1)), 迭代器越界写坏堆 -> cfree 段错误。
    ROS_ERROR("[planExploreTraj] current position not in corridor -> replan");
    double time;
    bool safe =
        local_data_.traj_id_ >= 1 && checkTrajCollision(time) && time > 2.0;
    if (!safe)
      return flyToSafeRegion(is_static);
    return false;
  }
  if (start_idx != 0) {
    hPolys.erase(hPolys.begin(), hPolys.begin() + start_idx);
  }
  sfc_gen::shortCut(hPolys);

  // ros::Duration(1.0).sleep();

  ros::Time hpoly_gen_end = ros::Time::now();

  if (hPolys.size() < 2) {
    cout << "hPolys size < 2" << endl;
    return false;
  }
  int front = 0;
  int back = 1;
  while (back < hPolys.size() - 1) {
    bool overlap = overlap =
        geo_utils::overlap(hPolys[front], hPolys[back], 1e-2);
    if (overlap) {
      front += 1;
      back += 1;
    } else {
      break;
    }
  }
  Eigen::Vector3d finalVel = Eigen::Vector3d::Zero();
  if (!use_shorten_path) {
     double seg12Norm = endVel.norm();
     finalVel = seg12Norm < 1e-3 ? finalVel :
     (std::min(1.0, seg12Norm / max_traj_len_) *
     gcopter_config_->maxVelMag * 0.2 * endVel.cast<double>() / seg12Norm);
     std::cout<<"finalVel: "<<finalVel.transpose()<<std::endl;
  }
        
  if (front != hPolys.size() - 2) {
    ROS_ERROR("front != hPolys.size() - 2");
    Eigen::Vector3d inner;
    geo_utils::findInterior(hPolys[front], inner);
    finState << inner, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero();
    hPolys.resize(front + 1);
    if (vizEnabled())
      gcopter_viz_->visualizePolytope(hPolys, true);
  } else {
    finState << path_shorten.back(),
        finalVel,
        // Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero();
    if (vizEnabled())
      gcopter_viz_->visualizePolytope(hPolys);
  }
  if (vizEnabled())
    gcopter_viz_->visualizeRoute(path);

  gcopter::GCOPTER_PolytopeSFC gcopter;
  Eigen::VectorXd magnitudeBounds(5);
  Eigen::VectorXd penaltyWeights(5);
  Eigen::VectorXd physicalParams(6);
  magnitudeBounds(0) = gcopter_config_->maxVelMag;
  magnitudeBounds(1) = gcopter_config_->maxBdrMag;
  magnitudeBounds(2) = gcopter_config_->maxTiltAngle;
  magnitudeBounds(3) = gcopter_config_->minThrust;
  magnitudeBounds(4) = gcopter_config_->maxThrust;
  penaltyWeights(0) = (gcopter_config_->chiVec)[0];
  penaltyWeights(1) = (gcopter_config_->chiVec)[1];
  penaltyWeights(2) = (gcopter_config_->chiVec)[2];
  penaltyWeights(3) = (gcopter_config_->chiVec)[3];
  penaltyWeights(4) = (gcopter_config_->chiVec)[4];
  physicalParams(0) = gcopter_config_->vehicleMass;
  physicalParams(1) = gcopter_config_->gravAcc;
  physicalParams(2) = gcopter_config_->horizDrag;
  physicalParams(3) = gcopter_config_->vertDrag;
  physicalParams(4) = gcopter_config_->parasDrag;
  physicalParams(5) = gcopter_config_->speedEps;
  const int quadratureRes = gcopter_config_->integralIntervs;

  if (!gcopter.setup(
          gcopter_config_->weightT, gcopter_config_->dilateRadiusSoft, iniState,
          finState, hPolys, INFINITY, gcopter_config_->smoothingEps,
          quadratureRes, magnitudeBounds, penaltyWeights, physicalParams)) {
    std::cout << "\n\n\n\n\n\n\n\nsetup failed!" << std::endl;

    return false;
  }
  auto local_data_backup = local_data_;
  local_data_.minco_traj_.clear();
  double time_lb;
  calculateTimelb(path_shorten, local_data_.curr_yaw_, local_data_.end_yaw_,
                  time_lb);
  cout << "lower_bd = " << time_lb << endl;
  if (std::isinf(gcopter.optimize(local_data_.minco_traj_,
                                  gcopter_config_->relCostTol, time_lb))) {
    std::cout << "optimize failed!" << std::endl;
    for (int i = 0; i < path_shorten.size(); i++) {
      std::cout << "path_shorten[" << i << "] = "
                << path_shorten[i].transpose() << std::endl;
    }

    for (int i = 0; i < path.size(); i++) {
      std::cout << "path[" << i << "] = "
                << path[i].transpose() << std::endl;
    }
    std::cout<<"init state: "<<iniState.transpose()<<std::endl;
    std::cout<<"final state: "<<finState.transpose()<<std::endl;
    std::cout<<"i, j, path.size() = "<<i<<", "<<j<<", "<<path.size()<<std::endl;
    local_data_ = local_data_backup;
    is_static = true;
    return false;
  } else {
    local_data_.duration_ = local_data_.minco_traj_.getTotalDuration();
    local_data_.start_time_ = hpoly_gen_end;
  }
  double time = 10.0;
  if (!checkTrajCollision(time) && time < 1.0) {
    std::cout << "check traj collision failed" << std::endl;
    local_data_ = local_data_backup;
    if (lidar_map_interface_->getDisToOcc(
            Eigen::Vector3d(iniState.topLeftCorner<3, 1>())) <
        gcopter_config_->dilateRadiusSoft) {
      return flyToSafeRegion(is_static);
    }
    return false;
  }
  if (!checkTrajVelocity()) {
    std::cout << "check traj velocity failed" << std::endl;
    local_data_ = local_data_backup;
    return false;
  }
  if (local_data_.minco_traj_.getPieceNum() > 0) {
    // ==================== 偏航角(yaw)轨迹规划已注释 ====================
    // 不再对 yaw 做前视 + FOV 采样优化，也不再生成 minco_yaw_traj_。
    // if (!YawTrajOpt(local_data_.curr_yaw_, local_data_.end_yaw_, is_static,
    //                 use_shorten_path)) {
    //   cout << "yaw_traj_opt failed!" << endl;
    //   local_data_ = local_data_backup;
    //   return false;
    // }
    // ====================================================================
    if (vizEnabled())
      gcopter_viz_->visualize(local_data_.minco_traj_,
                              gcopter_config_->maxVelMag);
  } else {
    local_data_ = local_data_backup;
    std::cout << "traj empty!" << std::endl;
    return false;
  }
  ros::Time optimize_end_stamp = ros::Time::now();
  double trajOptimize_time =
      (optimize_end_stamp - hpoly_gen_end).toSec() * 1000;
  local_data_.traj_id_ += 1;
  local_data_.start_time_ = hpoly_gen_end;
  local_data_.start_pos_ = path_shorten.front();
  local_data_.duration_ = local_data_.minco_traj_.getTotalDuration();
  return true;
}

void FastPlannerManager::angleLimite(double &angle) {
  while (angle > M_PI) {
    angle -= (M_PI * 2);
  }
  while (angle < -M_PI) {
    angle += (M_PI * 2);
  }
}

// ==================== 偏航角(yaw)轨迹规划已整体注释 ====================
// 该函数包含：搜索轨迹附近点云 -> 前视生成 yaw 航点 -> 采样 yaw 并统计
// FOV 内点数（tmp_yaw / points in fov 日志）-> 优化出 minco_yaw_traj_。
// 需要恢复时把下面的 #if 0 / #endif 去掉即可。
#if 0
bool FastPlannerManager::YawTrajOpt(double &start_yaw, double &end_yaw,
                                    bool is_static, bool use_shorten_path) {
  Eigen::Matrix3d iniStateYaw, finStateYaw;
  Eigen::MatrixXd wpsYaw;
  Eigen::VectorXd opt_times_Yaw;
  // double end_yaw_temp;
  // double init_yaw;
  double time_now = (ros::Time::now() - local_data_.start_time_).toSec();
  double yaw_sp, yaw_sv(0.0), yaw_sa(0.0), yaw_ep(end_yaw);

  if (is_static) {
    yaw_sp = start_yaw;
  } else {
    time_now = std::max(0.0, std::min(time_now, local_data_.minco_yaw_traj_.getTotalDuration()));
    yaw_sp = local_data_.minco_yaw_traj_.getPos(time_now).x();
    yaw_sv = local_data_.minco_yaw_traj_.getVel(time_now).x();
    yaw_sa = local_data_.minco_yaw_traj_.getAcc(time_now).x();
  }
  angleLimite(yaw_sp);
  static double yaw_dur = 1.0;
  // double yaw_dur = local_data_.duration_ / 12.0;
  double fwd_time = gcopter_config_->yaw_time_fwd;
  vector<double> look_fwd_wp;
  look_fwd_wp.push_back(yaw_sp);
  
  // 获取无人机附近的地图点
  PointVector Around_Points;
  std::vector<float> dists;
  // PointType dronePos;

  // dronePos.x = posVec.x();
  // dronePos.y = posVec.y();
  // dronePos.z = posVec.z();
  auto t1 = ros::Time::now();

  Eigen::Vector3f min_bd(INFINITY, INFINITY, INFINITY);
  Eigen::Vector3f max_bd = -min_bd;
  for (double t = 0; t < local_data_.duration_ * 0.3 + yaw_dur; t += yaw_dur) {
      t = std::min(t, local_data_.duration_ * 0.3);
      auto posVec = local_data_.minco_traj_.getPos(t).cast<float>();
      min_bd(0) = std::min(min_bd(0), posVec(0));
      min_bd(1) = std::min(min_bd(1), posVec(1));
      min_bd(2) = std::min(min_bd(2), posVec(2));
      max_bd(0) = std::max(max_bd(0), posVec(0));
      max_bd(1) = std::max(max_bd(1), posVec(1));
      max_bd(2) = std::max(max_bd(2), posVec(2));
  }
  // min_bd = posVec.cast<float>() + Eigen::Vector3f(-10.0, -10.0, -3.0);
  // max_bd = posVec.cast<float>() + Eigen::Vector3f(10.0, 10.0, 3.0);
  Eigen::Vector3f bound_extend_ratio(1.0, 1.0, 0.6);
  lidar_map_interface_->boxSearch(min_bd + bound_extend_ratio * -12.0,
                                  max_bd + bound_extend_ratio * 12.0, Around_Points);


  // 降采样
  std::vector<Eigen::Vector3d> surf_points;
  pcl::VoxelGrid<pcl::PointXYZ> sor;
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_origin(
      new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_tmp(
      new pcl::PointCloud<pcl::PointXYZ>);
  cloud_origin->points.swap(Around_Points);
  sor.setInputCloud(cloud_origin);
  sor.setLeafSize(2.0, 2.0, 2.0);
  sor.filter(*cloud_tmp);
  std::cout<<"raw neighbor pcl: "<<cloud_origin->points.size()<<" after filter: "<<cloud_tmp->points.size()<<std::endl;
  auto t2 = ros::Time::now();
  time_cost_ += (t2 - t1).toSec() * 1000;
  count_n_++;

  std::cout << "boxSearch and downsample average time: " << (time_cost_ / count_n_) << " ms" << std::endl;
  for (double t = yaw_dur; t < local_data_.duration_ + yaw_dur; t += yaw_dur) {
    if (t > local_data_.duration_) {
      double delta = local_data_.end_yaw_ - look_fwd_wp.back();
      angleLimite(delta);
      look_fwd_wp.push_back(look_fwd_wp.back() + delta);
      break;
    }
    Eigen::Vector3d p_c = local_data_.minco_traj_.getPos(t);
    double t_fwd = t + fwd_time;
    Eigen::Vector3d p_f =
        local_data_.minco_traj_.getPos(min(t_fwd, local_data_.duration_));
    Eigen::Vector2d dir = p_f.head(2) - p_c.head(2);
    if (dir.norm() < fabs(p_f.z() - p_c.z()) || dir.norm() < 0.05) {
      // if (p_f.z() - p_c.z() > 0) {
      //   look_fwd_wp.push_back(look_fwd_wp.back());
      // } else
      // if (dir.norm() > 0.1) {
      //   double yaw = atan2(dir.y(), dir.x()) + min(M_PI, yaw_dur *
      //   gcopter_config_->yaw_max_vel); double delta_yaw = yaw -
      //   look_fwd_wp.back(); angleLimite(delta_yaw);
      //   look_fwd_wp.push_back(look_fwd_wp.back() + delta_yaw);
      // } else
      look_fwd_wp.push_back(
          look_fwd_wp.back() +
          min(M_PI, yaw_dur * gcopter_config_->yaw_max_vel * 0.6));
    } else {
      double yaw = atan2(dir.y(), dir.x());
      bool find_yaw = false;
      double chose_yaw = yaw;
      int max_ptc_in_fov = -1;
      for (double sample_yaw = 0; sample_yaw <= 1.6 && t < local_data_.duration_ * 0.3; sample_yaw += 0.75) {
        for (int sign = -1; sign <=1; sign += 2) {
          double tmp_yaw = sign * sample_yaw + yaw;
          angleLimite(tmp_yaw);
          int in_fov = 0;
          for (const pcl::PointXYZ &point : cloud_tmp->points) {
            tf::Vector3 point_in_world(point.x, point.y, point.z);
            world_to_base.setOrigin({-p_c.x(), -p_c.y(), -p_c.z()});
            tf::Quaternion rotation;
            rotation.setRPY(0.0, 0.0, tmp_yaw);  // 只绕z轴旋转
            world_to_base.setRotation(rotation);
            tf::Vector3 point_in_lidar = body_to_lidar * world_to_base * point_in_world;
            
            Eigen::Vector2d dir(point_in_lidar.x(), point_in_lidar.y());
            double vertical_angle = pcl::rad2deg(
              std::atan(point_in_lidar.z() / double(dir.norm())));
            if (vertical_angle < 52.0 && vertical_angle > -7.0) {
                ++in_fov;
            }
          }
          std::cout<<"tmp_yaw: "<<tmp_yaw<<" yaw: "<<yaw<<" sample yaw: "<<sample_yaw * sign<<" points in fov: "<<in_fov<<std::endl;
          if ((float(in_fov) / cloud_tmp->points.size()) > 0.5) {
            chose_yaw = tmp_yaw;
            find_yaw = true;
            break;
          }
          if (in_fov > max_ptc_in_fov) {
              max_ptc_in_fov = in_fov;
              chose_yaw = tmp_yaw;
          }
          if (fabs(sample_yaw) < 1e-6) { // only evaluate situation for "plan-direction-yaw" once
            break;
          }
      }
        if (find_yaw) {
          break;
        }
      }
      double delta_yaw = chose_yaw - look_fwd_wp.back();
      
      angleLimite(delta_yaw);
      look_fwd_wp.push_back(look_fwd_wp.back() + delta_yaw);
      if (fabs(chose_yaw - yaw) > 0.1) {
        std::cout<<"plan yaw towards map features, traj yaw: "<<yaw<<" map yaw: "<<chose_yaw<<std::endl;
      }
    }
  }

  vector<double> wp;
  double delta_yaw_max = gcopter_config_->yaw_max_vel * yaw_dur;
  std::random_device rd;
  std::mt19937 gen(rd()); // 使用Mersenne Twister作为随机数引擎

  std::normal_distribution<double> dist(0, 2e-3);
  // bool turn2end = false;

  for (int i = 0; i < look_fwd_wp.size(); i++) {
    if (i == 0) {
      wp.push_back(look_fwd_wp[i]);
      continue;
    }
    double last_yaw = wp.back();
    double diff2end_yaw = local_data_.end_yaw_ - last_yaw;
    angleLimite(diff2end_yaw);
    double time2end_yaw = abs(diff2end_yaw) / gcopter_config_->yaw_max_vel;
    double time_last = local_data_.duration_ - i * yaw_dur;
    double next_yaw;
    if (time_last <= time2end_yaw)
      next_yaw = local_data_.end_yaw_ + dist(gen);
    else
      next_yaw = look_fwd_wp[i] + dist(gen);

    double delta_yaw = next_yaw - last_yaw;
    angleLimite(delta_yaw);
    if (delta_yaw < 0 && delta_yaw < -delta_yaw_max) {
      delta_yaw = -delta_yaw_max;
    } else if (delta_yaw > 0 && delta_yaw > delta_yaw_max) {
      delta_yaw = delta_yaw_max;
    }
    wp.push_back(wp.back() + delta_yaw);
  }
  double delta2end = local_data_.end_yaw_ - wp.back();
  angleLimite(delta2end);
  local_data_.end_yaw_ = wp.back() + delta2end;
  yaw_ep = local_data_.end_yaw_;
  iniStateYaw << Eigen::Vector3d(yaw_sp, 0.0, 0.0),
      Eigen::Vector3d(yaw_sv, 0.0, 0.0), Eigen::Vector3d(yaw_sa, 0.0, 0.0);
  finStateYaw << Eigen::Vector3d(yaw_ep, 0.0, 0.0), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero();

  gcopter::GCOPTER_PolytopeSFC gcopter_yaw;
  if (!gcopter_yaw.setup_yaw(gcopter_config_->yaw_rho_vis,
                             gcopter_config_->integralIntervs)) {
    cout << "setup_yaw failed!" << endl;
    return false;
  }
  int pieceNUM = wp.size() - 2;
  if (pieceNUM <= 1) {
    opt_times_Yaw.resize(2);
    opt_times_Yaw[0] = local_data_.duration_ / 2.0;
    opt_times_Yaw[1] = local_data_.duration_ / 2.0;
    wpsYaw.resize(3, 1);
    wpsYaw(0, 0) = (wp[0] + wp[1]) / 2.0;
    wpsYaw(1, 0) = 0.0;
    wpsYaw(2, 0) = 0.0;
    pieceNUM = 2;
  } else {
    // 干掉最后一个值
    opt_times_Yaw.resize(wp.size() - 2);
    for (int i = 0; i < wp.size() - 3; i++) {
      opt_times_Yaw[i] = yaw_dur;
    }
    opt_times_Yaw[wp.size() - 3] =
        local_data_.duration_ - (wp.size() - 3) * yaw_dur;
    wpsYaw.resize(3, wp.size() - 3);
    for (int i = 1; i < wp.size() - 2; i++) {
      wpsYaw(0, i - 1) = wp[i];
      wpsYaw(1, i - 1) = 0.0;
      wpsYaw(2, i - 1) = 0.0;
    }
  }
  // double dur_yaw = 0.0;
  // for (int i = 0; i < opt_times_Yaw.size(); i++) {
  //   dur_yaw += opt_times_Yaw[i];
  // }
  // cout << "dur_p= " << local_data_.duration_ << " dur_yaw= " << dur_yaw <<
  // endl; cout << "start yaw = " << iniStateYaw.col(0).transpose() << endl;
  // cout << "end yaw = " << finStateYaw.col(0).transpose() << endl;
  // cout << "wpsYaw = " << endl;
  // for (int i = 0; i < wpsYaw.cols(); i++) {
  //   cout << wpsYaw.col(i).transpose()(0) << " ";
  // }
  // cout << endl;

  local_data_.minco_yaw_traj_.clear();
  if (std::isinf(gcopter_yaw.optimize_yaw(iniStateYaw, finStateYaw, pieceNUM,
                                          wpsYaw, opt_times_Yaw,
                                          local_data_.minco_yaw_traj_))) {
    std::cout << "optimize yaw failed!" << std::endl;
    return false;
  }
  return true;
}
#endif
// ======================================================================

bool FastPlannerManager::flyToSafeRegion(bool is_static) {
  double time_now = (ros::Time::now() - local_data_.start_time_).toSec();
  Eigen::Vector3d start_pos;
  if (is_static || local_data_.traj_id_ < 1) {
    start_pos = local_data_.curr_pos_;
  } else {
    time_now = std::max(0.0, std::min(time_now, local_data_.duration_));
    start_pos = local_data_.minco_traj_.getPos(time_now);
  }
  Eigen::Vector3f start_pos_f = start_pos.cast<float>();

  Eigen::Vector3f min_bd, max_bd;
  for (int i = 0; i < 3; i++) {
    min_bd[i] = start_pos_f[i] - 2.0f;
    max_bd[i] = start_pos_f[i] + 2.0f;
  }
  PointVector Searched_Points;
  lidar_map_interface_->boxSearch(min_bd, max_bd, Searched_Points);
  std::vector<Eigen::Vector3d> surf_points;
  pcl::VoxelGrid<pcl::PointXYZ> sor;
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_origin(
      new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_tmp(
      new pcl::PointCloud<pcl::PointXYZ>);
  cloud_origin->points = Searched_Points;
  sor.setInputCloud(cloud_origin);
  sor.setLeafSize(0.2, 0.2, 0.2);
  sor.filter(*cloud_tmp);

  surf_points.reserve(cloud_tmp->points.size());
  for (const pcl::PointXYZ &point : cloud_tmp->points) {
    Eigen::Vector3d p(point.x, point.y, point.z);
    if ((p - start_pos).norm() < 0.05)
      continue;
    surf_points.push_back(p);
  }

  double x_max = std::max(
      start_pos(0) + 0.2,
      (double)std::min(start_pos_f(0) + 2.0f,
                       lidar_map_interface_->lp_->global_map_max_boundary_[0]));
  double x_min = std::min(
      start_pos(0) - 0.2,
      (double)std::max(start_pos_f(0) - 2.0f,
                       lidar_map_interface_->lp_->global_box_min_boundary_[0]));
  double y_max = std::max(
      start_pos(1) + 0.2,
      (double)std::min(start_pos_f(1) + 2.0f,
                       lidar_map_interface_->lp_->global_map_max_boundary_[1]));
  double y_min = std::min(
      start_pos(1) - 0.2,
      (double)std::max(start_pos_f(1) - 2.0f,
                       lidar_map_interface_->lp_->global_box_min_boundary_[1]));
  double z_max = std::max(
      start_pos(2) + 0.2,
      (double)std::min(start_pos_f(2) + 1.0f,
                       lidar_map_interface_->lp_->global_map_max_boundary_[2]));
  double z_min = std::min(
      start_pos(2) - 0.2,
      (double)std::max(start_pos_f(2) - 1.0f,
                       lidar_map_interface_->lp_->global_box_min_boundary_[2]));

  Eigen::Matrix<double, 6, 4> bd = Eigen::Matrix<double, 6, 4>::Zero();
  bd(0, 0) = 1.0;
  bd(1, 0) = -1.0;
  bd(2, 1) = 1.0;
  bd(3, 1) = -1.0;
  bd(4, 2) = 1.0;
  bd(5, 2) = -1.0;
  bd(0, 3) = -x_max;
  bd(1, 3) = x_min;
  bd(2, 3) = -y_max;
  bd(3, 3) = y_min;
  bd(4, 3) = -z_max;
  bd(5, 3) = z_min;

  Eigen::MatrixX4d hp;
  if (surf_points.empty()) {
    hp = bd;
  } else {
    Eigen::Map<const Eigen::Matrix<double, 3, -1, Eigen::ColMajor>> pc(
        surf_points[0].data(), 3, surf_points.size());
    firi::firi(bd, pc, start_pos, start_pos, hp);
  }
  Eigen::Vector3d inner;
  geo_utils::findInterior(hp, inner);
  if ((inner - start_pos).norm() < 1e-3) {
    inner = topo_graph_->odom_node_->center_.cast<double>();
  }
  Eigen::Vector3d dir = ((inner - start_pos).norm() > 1e-3)
                            ? (inner - start_pos).normalized()
                            : Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 3, 4> iniState;
  iniState << start_pos, dir * 0.2, Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 3, 4> finState;
  ros::Time hpoly_gen_end = ros::Time::now();
  finState << inner, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero();

  Eigen::Vector4d bh;
  bh << start_pos, 1.0;
  if (((hp * bh).array() > 1.0e-3).cast<int>().sum() > 0) {
    ROS_ERROR("[flyToSafeRegion] current position not in corridor");
    return false;
  }
  std::vector<Eigen::MatrixX4d> hPolys;
  hPolys.push_back(hp);
  hPolys.push_back(hp);
  if (vizEnabled())
    gcopter_viz_->visualizePolytope(hPolys);
  gcopter::GCOPTER_PolytopeSFC gcopter;
  Eigen::VectorXd magnitudeBounds(5);
  Eigen::VectorXd penaltyWeights(5);
  Eigen::VectorXd physicalParams(6);
  magnitudeBounds(0) = gcopter_config_->maxVelMag;
  magnitudeBounds(1) = gcopter_config_->maxBdrMag;
  magnitudeBounds(2) = gcopter_config_->maxTiltAngle;
  magnitudeBounds(3) = gcopter_config_->minThrust;
  magnitudeBounds(4) = gcopter_config_->maxThrust;
  penaltyWeights(0) = (gcopter_config_->chiVec)[0] * 2.0;
  penaltyWeights(1) = (gcopter_config_->chiVec)[1] / 2.0;
  penaltyWeights(2) = (gcopter_config_->chiVec)[2] / 2.0;
  penaltyWeights(3) = (gcopter_config_->chiVec)[3] / 2.0;
  penaltyWeights(4) = (gcopter_config_->chiVec)[4] / 2.0;
  physicalParams(0) = gcopter_config_->vehicleMass;
  physicalParams(1) = gcopter_config_->gravAcc;
  physicalParams(2) = gcopter_config_->horizDrag;
  physicalParams(3) = gcopter_config_->vertDrag;
  physicalParams(4) = gcopter_config_->parasDrag;
  physicalParams(5) = gcopter_config_->speedEps;
  const int quadratureRes = gcopter_config_->integralIntervs;

  if (!gcopter.setup(
          gcopter_config_->WeightSafeT, 0.0,
          iniState, finState, hPolys, INFINITY, gcopter_config_->smoothingEps,
          quadratureRes, magnitudeBounds, penaltyWeights, physicalParams)) {
    std::cout << "\n\n\n\n\n\n\n\nsetup failed!" << std::endl;

    return false;
  }
  auto local_data_backup = local_data_;
  local_data_.minco_traj_.clear();
  if (std::isinf(gcopter.optimize(local_data_.minco_traj_,
                                  gcopter_config_->relCostTol, 0.0))) {
    std::cout << "optimize failed!" << std::endl;
    local_data_ = local_data_backup;
    return false;
  }
  if (local_data_.minco_traj_.getPieceNum() > 0) {
    if (lidar_map_interface_->enable_virtual_door_check_ &&
        !lidar_map_interface_->lp_->virtual_doors_.empty()) {
      const double esc_dur = local_data_.minco_traj_.getTotalDuration();
      double t = 0.0;
      Eigen::Vector3f prev = local_data_.minco_traj_.getPos(0.0).cast<float>();
      while (t < esc_dur) {
        t = std::min(esc_dur, t + 0.05);
        Eigen::Vector3f cur = local_data_.minco_traj_.getPos(t).cast<float>();
        if (lidar_map_interface_->isSegmentCrossDoor(prev, cur)) {
          ROS_WARN("[flyToSafeRegion] escape trajectory crosses virtual door, rejecting");
          local_data_ = local_data_backup;
          return false;
        }
        prev = cur;
      }
    }
    if (lidar_map_interface_->lp_ &&
        lidar_map_interface_->lp_->max_descent_angle_deg_ > 0.0) {
      const double esc_dur = local_data_.minco_traj_.getTotalDuration();
      double t = 0.0;
      Eigen::Vector3f prev = local_data_.minco_traj_.getPos(0.0).cast<float>();
      Eigen::Vector3f desc_start = prev;
      while (t < esc_dur) {
        t = std::min(esc_dur, t + 0.05);
        Eigen::Vector3f cur = local_data_.minco_traj_.getPos(t).cast<float>();
        if (cur.z() >= prev.z()) {
          desc_start = cur;
        } else if (lidar_map_interface_->isSegmentSteepDescent(
                       desc_start, cur, 0.35f, 5.0f)) {
          ROS_WARN("[flyToSafeRegion] escape trajectory descends too steeply, rejecting");
          local_data_ = local_data_backup;
          return false;
        }
        prev = cur;
      }
    }
    // ROS_INFO_STREAM(
    // "local_data_.minco_traj_.getPieceNum(): " <<
    // local_data_.minco_traj_.getPieceNum());
    if (vizEnabled())
      gcopter_viz_->visualize(local_data_.minco_traj_,
                              gcopter_config_->maxVelMag);
  } else {
    local_data_ = local_data_backup;
    std::cout << "traj empty!" << std::endl;
    return false;
  }
  ros::Time optimize_end_stamp = ros::Time::now();
  local_data_.traj_id_ += 1;
  local_data_.start_time_ = hpoly_gen_end;
  local_data_.start_pos_ = start_pos;
  local_data_.duration_ = local_data_.minco_traj_.getTotalDuration();
  return true;
}

void FastPlannerManager::polyTraj2ROSMsg(traj_utils::PolyTraj &poly_msg,
                                         const ros::Time &start_time) {
  Eigen::VectorXd durs = local_data_.minco_traj_.getDurations();
  int piece_num = local_data_.minco_traj_.getPieceNum();
  poly_msg.drone_id = 0;
  poly_msg.traj_id = local_data_.traj_id_;
  poly_msg.start_time = start_time;
  poly_msg.order = 7;
  poly_msg.duration.resize(piece_num);
  poly_msg.coef_x.resize(8 * piece_num);
  poly_msg.coef_y.resize(8 * piece_num);
  poly_msg.coef_z.resize(8 * piece_num);
  for (int i = 0; i < piece_num; ++i) {
    poly_msg.duration[i] = durs(i);
    Eigen::Matrix<double, 3, 8> cMat =
        local_data_.minco_traj_.pieces[i].getCoeffMat();
    int i6 = i * 8;
    for (int j = 0; j < 8; j++) {
      poly_msg.coef_x[i6 + j] = cMat(0, j);
      poly_msg.coef_y[i6 + j] = cMat(1, j);
      poly_msg.coef_z[i6 + j] = cMat(2, j);
    }
  }
}

void FastPlannerManager::polyYawTraj2ROSMsg(traj_utils::PolyTraj &poly_msg,
                                            const ros::Time &start_time) {
  Eigen::VectorXd durs = local_data_.minco_yaw_traj_.getDurations();
  int piece_num = local_data_.minco_yaw_traj_.getPieceNum();
  poly_msg.drone_id = 0;
  poly_msg.traj_id = local_data_.traj_id_;
  poly_msg.start_time = start_time;
  poly_msg.order = 5;
  poly_msg.duration.resize(piece_num);
  poly_msg.coef_x.resize(6 * piece_num);
  poly_msg.coef_y.resize(6 * piece_num);
  poly_msg.coef_z.resize(6 * piece_num);
  for (int i = 0; i < piece_num; ++i) {
    poly_msg.duration[i] = durs(i);
    Eigen::Matrix<double, 3, 6> cMat =
        local_data_.minco_yaw_traj_.pieces[i].getCoeffMat();
    int i6 = i * 6;
    for (int j = 0; j < 6; j++) {
      poly_msg.coef_x[i6 + j] = cMat(0, j);
      poly_msg.coef_y[i6 + j] = cMat(1, j);
      poly_msg.coef_z[i6 + j] = cMat(2, j);
    }
  }
}

void FastPlannerManager::calculateTimelb(
    const vector<Eigen::Vector3d> &path2next_goal, const double &current_yaw,
    const double &goal_yaw, double &time_lb) {
  double start2fwd = 0.0, fwd2end = 0.0;
  if (path2next_goal.size() == 2) {
    Eigen::Vector3d diff = path2next_goal.back() - path2next_goal.front();
    if (pow(diff.x(), 2) + pow(diff.y(), 2) >= pow(diff.z(), 2) &&
        (diff.squaredNorm() - pow(diff.z(), 2) > 0.01)) {
      double fwd_yaw = atan2(diff.y(), diff.x());
      start2fwd = fwd_yaw - current_yaw;
      angleLimite(start2fwd);
      fwd2end = goal_yaw - fwd_yaw;
      angleLimite(fwd2end);

    } else {
      double diff = goal_yaw - current_yaw;
      angleLimite(diff);
      time_lb = fabs(diff) / gcopter_config_->yaw_max_vel;
      return;
    }
  } else {
    Eigen::Vector3d diff = path2next_goal[1] - path2next_goal[0];
    if (pow(diff.x(), 2) + pow(diff.y(), 2) >= pow(diff.z(), 2)) {
      double fwd_yaw = atan2(diff.y(), diff.x());
      start2fwd = fwd_yaw - current_yaw;
      angleLimite(start2fwd);
    } else {
      start2fwd = 0.0;
    }
    diff = path2next_goal[path2next_goal.size() - 1] -
           path2next_goal[path2next_goal.size() - 2];
    if (pow(diff.x(), 2) + pow(diff.y(), 2) >= pow(diff.z(), 2)) {
      double fwd_yaw = atan2(diff.y(), diff.x());
      fwd2end = fwd_yaw - goal_yaw;
      angleLimite(fwd2end);
    } else {
      fwd2end = 0.0;
    }
  }

  time_lb = fabs(start2fwd) / gcopter_config_->yaw_max_vel +
            fabs(fwd2end) / gcopter_config_->yaw_max_vel;
  return;
}
} // namespace fast_planner
