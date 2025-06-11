// //
// // Created by weijian on 17/11/23.
// //

// #ifndef SRC_formation_planner_ROS_H
// #define SRC_formation_planner_ROS_H

// // abstract class from which our plugin inherits
// #include <nav_core/base_local_planner.h>
// #include <nav_core/base_global_planner.h>
// #include <ros/ros.h>
// #include <tf2_ros/buffer.h>
// #include <costmap_2d/costmap_2d_ros.h>
// #include <base_local_planner/odometry_helper_ros.h>
// #include <geometry_msgs/PoseStamped.h>
// #include <geometry_msgs/Twist.h>

// #include "formation_planner.h"

// using namespace std;

// namespace formation_planner {

// struct FormationPlannerROSConfig {
//   double goal_xy_tolerance = 0.5;
//   double goal_yaw_tolerance = 0.2;

//   std::string odom_topic = "odom";
//   std::string global_frame = "map";
// };

// class FormationPlannerROS : public nav_core::BaseLocalPlanner {
// public:

//   FormationPlannerROS();
//   FormationPlannerROS(std::string name, tf2_ros::Buffer* tf,
//                       costmap_2d::Costmap2DROS* costmap_ros);

//   ~FormationPlannerROS();

//   void initialize(std::string name, tf2_ros::Buffer* tf,
//                   costmap_2d::Costmap2DROS* costmap_ros);

//   bool setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan);

//   bool computeVelocityCommands(geometry_msgs::Twist& cmd_vel);

//   bool isGoalReached();
// private:
//   costmap_2d::Costmap2DROS* costmap_ros_;
//   base_local_planner::OdometryHelperRos odom_helper_;
//   tf2_ros::Buffer* tf_;
//   bool initialized_;
//   std::string name_;

//   FormationPlannerROSConfig config_;

//   std::shared_ptr<formation_planner::PlannerConfig> planner_config_;
//   std::shared_ptr<formation_planner::Environment> env_;
//   std::shared_ptr<formation_planner::FormationPlanner> planner_;
//   TrajectoryPoint start_state_, goal_state_;
//   ros::Publisher path_pub_;
//   FullStates solution_;
//   bool goal_reached_ = false;

//   void ReadParameters(const ros::NodeHandle &nh);
// };
// };

// #endif //SRC_formation_planner_ROS_H
//
// Created by weijian on 17/11/23.
//

// 这个头文件定义了一个 ROS 插件 FormationPlannerROS，
// 它集成了整个多机器人协同搬运系统的路径规划流程，特别用于与 ROS move_base 或导航栈结合。
// 1. 接收目标点 makePlan(...)
// 2. 构建障碍物环境
// 3. coarse PRM 路径规划（topo_prm）
// 4. 生成 corridor 安全管道（IRIS）
// 5. 使用 forward kinematics 计算合理的高度约束
// 6. 求解 OCP → 得到轨迹
// 7. 返回全局轨迹 plan

#ifndef SRC_formation_planner_ROS_H
#define SRC_formation_planner_ROS_H

// abstract class from which our plugin inherits
#include <nav_core/base_local_planner.h>
#include <nav_core/base_global_planner.h>
#include <ros/ros.h>
#include <tf2_ros/buffer.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <base_local_planner/odometry_helper_ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>

#include "formation_planner.h"

using namespace std;

namespace formation_planner {

struct FormationPlannerROSConfig {
  double goal_xy_tolerance = 0.5;
  double goal_yaw_tolerance = 0.2;

  std::string odom_topic = "odom";
  std::string global_frame = "map";
};

// 实现了一个 nav_core::BaseGlobalPlanner 接口，
// 目标是将基于柔性布料搬运系统的编队路径规划器集成到 ROS 中。
class FormationPlannerROS : public nav_core::BaseGlobalPlanner {
public:

  FormationPlannerROS();
  FormationPlannerROS(std::string name,
                      costmap_2d::Costmap2DROS* costmap_ros);

  ~FormationPlannerROS();

  void initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros);

  bool makePlan(const geometry_msgs::PoseStamped& start, 
          const geometry_msgs::PoseStamped& goal, std::vector<geometry_msgs::PoseStamped>& plan);

          // costmap_ros_: 用于访问 ROS 成本地图障碍物信息。
          // planner_config_: 包含了车辆模型、轨迹优化参数等。
          // env_: 用于存储环境中的多边形障碍物、点、区域等。          
          // planner_: 是核心类 FormationPlanner 的实例，负责完成路径规划。         
          // solution_: 保存最终的完整状态序列（含 tf 和各时刻轨迹点）用于执行。
private:
  costmap_2d::Costmap2DROS* costmap_ros_;
  base_local_planner::OdometryHelperRos odom_helper_;
  tf2_ros::Buffer* tf_;
  bool initialized_;
  std::string name_;

  FormationPlannerROSConfig config_;

  std::shared_ptr<formation_planner::PlannerConfig> planner_config_;
  std::shared_ptr<formation_planner::Environment> env_;
  std::shared_ptr<formation_planner::FormationPlanner> planner_;
  TrajectoryPoint start_state_, goal_state_;
  ros::Publisher path_pub_;
  FullStates solution_;
  bool goal_reached_ = false;

  void ReadParameters(const ros::NodeHandle &nh);
};
};

#endif //SRC_formation_planner_ROS_H
