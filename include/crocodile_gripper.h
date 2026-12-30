#pragma once

#include "damiao.h"

#include <jsoncpp/json/json.h>

#include <memory>
#include <mutex>
#include <utility>

/**
 * @brief 鳄式夹爪 (Crocodile / Jaw Gripper)
 *
 * 单电机直接驱动颚片开合，支持单边(crocodile_kinematics，开合角度范围 [0, 1.533] rad)
 * 与双边(dual_crocodile_kinematics，总开合角度范围 [0, 1.7666] rad)两种配置。
 * 模组零点设置在完全打开位置，因此映射关系为：
 *   - 电机角度 0 对应完全打开(单边 1.533 rad / 双边 1.7666 rad)
 *   - 电机完全闭合位置(单边 1.533 rad / 双边 0.8833 rad)对应开合角度 0(完全闭合)
 * 运动学与齿轮齿条夹爪一致：
 *
 *   正运动学: angle = (theta_m + bias_theta) * (2 * gear_radius) + bias_distance
 *   逆运动学: theta = (angle - bias_distance) / (2 * gear_radius) - bias_theta
 *   正运动学: force = tau_m / (2 * gear_radius)
 *   逆运动学: tau_m = force * (2 * gear_radius)
 *
 * 说明: gear_radius=-0.5(单边) 时雅可比 J=2*gear_radius=-1；
 * gear_radius=-1.0(双边) 时雅可比 J=-2，两片对称开合总角及电机力矩均为单边的 2 倍；
 * bias_theta 为电机角度参考点(rad)，单边默认 -1.533、双边默认 -0.8833，
 * 闭合(angle = 0)时满足 theta_m + bias_theta = 0；
 * bias_distance 为开合角度零位偏移(rad)，默认 0.0；
 * 与 arm_control 中 gripper_grack 运动学的参数模型保持一致。
 */
class carm_crocodile_gripper {
private:
  std::shared_ptr<damiao::Motor> M1_;
  std::shared_ptr<SerialPort> serial_;
  std::shared_ptr<damiao::Motor_Control> dm_;

  /*#########夹爪建模数据##########*/
  Json::Value kinematics_;

  // 夹爪开合角度范围( 单位: 弧度 )
  double pos_lower_ = 0.0;
  double pos_upper_ = 1.533;

  // (0-Max_tau) -> (0-10000) I_des = tau_ratio_ * Nm
  double tau_ratio_ = 1000;

  // 啮合/等效半径: 雅可比 J = 2 * gear_radius
  // 齿轮齿条夹爪取正值，鳄式夹爪取 -0.5，使 J = -1
  double gear_radius_ = -0.5;

  // 待标定量: 电机角度参考点( radians)
  // 闭合(开合角度=0)时满足 theta_m + bias_theta = 0
  double bias_theta_ = -1.533;

  // 待标定量: 夹爪开合角度零位偏移( 单位: 弧度 )
  double bias_distance_ = 0.0;

  // 常量: 夹爪开合角度范围( 单位: 弧度 )
  std::pair<double, double> global_limit_ = {0.0, 1.533};

  // 齿轮背隙闭合补偿(可选配置，默认 0 关闭；双边配置启用):
  // 控制指令处于闭合侧 threshold 比例量程内时，额外向闭合方向多给 extra 比例行程
  double close_backlash_threshold_ratio_ = 0.0;
  double close_backlash_extra_ratio_ = 0.0;

  // cmd
  bool drag_mode = false;
  std::mutex data_mtx_;
  double gripper_angle_ = 0.0;
  double gripper_tau_ = 0.0;
  uint16_t max_vel_ = 10000; // 固定最快

  // get data
  double cur_motor_angle_ = 0.0;
  double cur_gripper_tau_ = 0.0;
  int8_t gripper_status = 0;

  void gripper_inverse(const double &angle, const double &force,
                       double &motor_angle, double &motor_tau);

  void gripper_forward(const double &motor_angle, const double &motor_tau,
                       double &angle, double &force);

  bool gripper_mark_zero(const double &actual_theta);

public:
  explicit carm_crocodile_gripper(const Json::Value &kinematics);
  ~carm_crocodile_gripper();

  bool loadKinematics(const Json::Value &kinematics);

  /*初始化*/
  bool set_ready();
  /*下使能*/
  void set_disable();
  /*更新函数*/
  void update();
  /*拖动*/
  bool set_drag(bool drag);
  /*驱动夹爪*/
  void set_gripper(double angle, double tau);
  /*获取当前角度和力矩*/
  void get_gripper(double &angle, double &force);
  /*设置零点*/
  bool set_zero();
  bool mark_zero();
  Json::Value getKinematics() const { return kinematics_; }
  /*查看ID是否正确*/
  bool check_ID();
};
