// Created by weijian on 17/11/23.
// planner_config.h 是参数配置类，用于集中管理多机器人路径规划系
// 统中的各种关键参数。这种设计便于开发者在不同模块中共享配置，同时也方便参数调试和算法对比实验。

// PlannerConfig
// ├─ 路径采样参数：xy_resolution, theta_resolution
// ├─ 代价惩罚参数：forward_penalty, steering_penalty 等 
// ├─ 最优化设置：  opti_w_phi, opti_t, penalty 等
// ├─ corridor生成设置：corridor_max_iter, incremental_limit
// ├─ 控制模型参数：vehicle
// └─ 编队模型参数：formation
#pragma once
#include "vehicle_model.h"

namespace formation_planner {

struct PlannerConfig {
   double xy_resolution = 0.5;           // 路径采样点之间的空间分辨率（单位 m）。
   double theta_resolution = 0.1;        // 角度分辨率（单位 rad）。
   double step_size = 0.2;               //控制状态推进时的一步长度。
   int next_node_num = 6;                //RRT 等算法中当前节点扩展的候选节点数。
   double grid_xy_resolution = 1.0;      //用于栅格地图或PRM中使用的空间分辨率（单位 m）。
   double forward_penalty = 0.5;         //前进惩罚（越小越偏好）
   double backward_penalty = 1.0;        //倒车惩罚（通常大于前进）。
   double gear_change_penalty = 5.0;     //前进与倒车切换的代价。
   double steering_penalty = 0.5;        // 转向角惩罚。
   double steering_change_penalty = 1.0; //转向角变化惩罚，惩罚急转弯。

  /**
   * Minimum number of finite elements used to discretize an OCP
   * min_nfe：最小有限元个数，用于将轨迹离散为优化问题的变量数。
   * 这个参数决定了轨迹的分辨率和优化精度，通常需要根据车辆模型和任务复杂度调整。
   */
  int min_nfe = 20;

  /**
   *time_step：轨迹的时间步长。
   */
  double time_step = 0.5;

  /**
   * maximum iteration count for corridor expansion
   * 膨胀生成可行通道的最大迭代次数。
   */
  int corridor_max_iter = 1000;

  /**
   * increment limit for corridor expansion
   * 最大增长距离
   */
  double corridor_incremental_limit = 20.0;

  /**
   * Weighting parameter for control input acceleration
   * 优化器中目标函数的权重项
   */
  double opti_w_phi = 1.0;  //舵角的权重。
  double opti_w_a = 1.0;    //加速度权重。
  double opti_t = 1.0;      //总时间的权重。
  double factor_a = 0.9;
  double factor_b = 1.1;    //优化调整系数，用于在不可行时逐步调整权重
  
  /**
   * weighting parameter for control input omega
   * 角速度的权重。
   */
  double opti_w_omega = 1.0;
  
  /**
   * weighting parameter for control input for diff-drive robot
   * 差速机器人特有控制项的权重。
   */
  double opti_w_diff_drive = 0.05;

  // opti_w_x/y/theta：位置和姿态误差的惩罚项;opti_w_err：整体误差的统一权重。
  double opti_w_x = 1.0;
  double opti_w_y = 1.0;
  double opti_w_err = 1.0;
  double opti_w_theta = 1.0;

  // 优化器内部最大迭代次数。
  int opti_inner_iter_max = 100;

  /**
   * Initial value of weighting parameter w_penalty
   * 罚函数初始权重，越大约束被“压”得越紧。
   */
  double opti_w_penalty0 = 1e4;

  /**
   * Violation tolerance w.r.t. the softened nonlinear constraints
   * 容许的不等式松弛误差容差，越小表示约束必须更严格满足。
   */
  double opti_varepsilon_tol = 1e-4;

  VehicleModel vehicle;//vehicle：使用 vehicle_model.h 中定义的结构体，封装了机器人几何属性（用于碰撞检测和 box 生成等）。
  FormationConfig formation;
};

}