#pragma once

#include "damiao.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring> // 添加这个头文件用于strcmp
#include <iomanip>
#include <iostream>
#include <jsoncpp/json/json.h>
#include <mutex>
#include <signal.h>
#include <unistd.h>
#include <utility>

// 夹爪公共基类（与 arm_control::kine::CarmAbstractTool 架构对齐）：
// 统一管理总行程 global_limit_、闭合预压 applyCloseOvertravel() 与电机端摩擦补偿 computeMotorFriction()
class carm_gripper_base {
protected:
  std::pair<double, double> global_limit_ = {0.0, 0.1};
  double close_threshold_ratio_ = 0.02;
  double close_overtravel_ratio_ = 0.05;
  std::array<double, 10> friction_param_{};

  void loadCommonParams(const Json::Value &kinematics) {
    if (kinematics.isMember("global_limit") &&
        kinematics["global_limit"].size() >= 2) {
      global_limit_ = {kinematics["global_limit"][0].asDouble(),
                       kinematics["global_limit"][1].asDouble()};
    }
    close_threshold_ratio_ = std::max(
        0.0,
        kinematics.isMember("close_threshold_ratio")
            ? kinematics["close_threshold_ratio"].asDouble()
            : kinematics.get("close_backlash_threshold_ratio", 0.02)
                  .asDouble());
    close_overtravel_ratio_ = std::max(
        0.0,
        kinematics.isMember("close_overtravel_ratio")
            ? kinematics["close_overtravel_ratio"].asDouble()
            : kinematics.get("close_backlash_extra_ratio", 0.05).asDouble());

    friction_param_.fill(0.0);
    if (kinematics.isMember("gripper_friction_params") &&
        kinematics["gripper_friction_params"].isArray()) {
      const auto &params = kinematics["gripper_friction_params"];
      for (Json::ArrayIndex i = 0;
           i < params.size() && i < friction_param_.size(); ++i) {
        friction_param_[i] = params[i].asDouble();
      }
    }
  }

  // 闭合预压：当目标开合量 <= global_limit 起始 + close_threshold_ratio_ * 总行程 时，
  // 电机目标向闭合方向额外压入 close_overtravel_ratio_ * 总行程 对应的电机转角
  double applyCloseOvertravel(double cpos, double motor_angle, double J) const {
    const double stroke = global_limit_.second - global_limit_.first;
    if (stroke > 0.0 && close_overtravel_ratio_ > 0.0 && std::fabs(J) > 1e-9 &&
        cpos <= global_limit_.first + close_threshold_ratio_ * stroke) {
      return motor_angle - (close_overtravel_ratio_ * stroke) / J;
    }
    return motor_angle;
  }

  // 电机端摩擦补偿（Stribeck + 黏滞多项式模型，输入为模组角速度 rad/s）
  double computeMotorFriction(double motor_vel) const {
    constexpr double vel_threshold = 0.008;
    if (std::fabs(motor_vel) < vel_threshold) motor_vel = 0.0;
    const double fric_coulomb = friction_param_[0];
    const double fric_static = friction_param_[1];
    const double fric_viscous = friction_param_[5];
    const double exp_term =
        (std::fabs(friction_param_[2]) > 1e-9)
            ? std::exp(-std::pow(std::fabs(motor_vel / friction_param_[2]),
                                 friction_param_[3]))
            : 0.0;
    return ((motor_vel >= 0.0) ? 1.0 : -1.0) *
               (fric_coulomb + (fric_static - fric_coulomb) * exp_term) +
           friction_param_[4] + fric_viscous * motor_vel -
           friction_param_[6] * std::fabs(motor_vel) * motor_vel +
           friction_param_[7] * std::pow(motor_vel, 3);
  }
};

class carm_gripper : public carm_gripper_base {
private:
  std::shared_ptr<damiao::Motor> M1_;
  std::shared_ptr<SerialPort> serial_;
  std::shared_ptr<damiao::Motor_Control> dm_;

  /*#########夹爪建模数据##########*/
  Json::Value kinematics_;

  // 夹爪位置范围( 单位: 米 )
  double pos_lower_ = 0.0;
  double pos_upper_ = 0.077;

  // (0-Max_tau) -> (0-10000) I_des = tau_ratio_ * Nm
  double tau_ratio_ = 1000;

  // 常量: 连杆与电机的安装点到电机轴心距离( 单位: 米 )
  double gripper_radius_ = 0.022;

  // 常量: 连杆长度( 单位: 米 )
  double gripper_link_ = 0.032;

  // 常量,滑块偏移量( 单位: 米 )
  double slider_offset_ = 0.0;

  // 待标定量: 电机角度参考点( radians)
  // 夹爪滑轨轴线与电机0点的夹角，右手坐标系
  double bias_theta_ = 0.501084;

  // 待标定量: 夹爪初始距离偏移量
  // 默认闭合为0点，闭合的时候连接点之间的距离
  double bias_distance_ = -0.023;

  // cmd
  bool drag_mode = false;
  std::mutex data_mtx_;
  double gripper_pos_;
  double gripper_tau_;
  uint16_t max_vel_ = 10000; // 固定最快

  // get data
  double cur_gripper_pos_ = 0;
  double cur_gripper_tau_ = 0;
  int8_t gripper_status;

  double compute_angle(double a, double b, double c) const;
  double jacobian(double theta) const;

  void gripper_inverse(const double &gap, const double &force,
                       const double &actual_theta, double &angle, double &tau);

  void gripper_forward(const double &angle, const double &tau, double &gap,
                       double &force);

  bool gripper_mark_zero(const double &actual_theta);

public:
  explicit carm_gripper(const Json::Value &kinematics);
  ~carm_gripper();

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
  void set_gripper(double pos, double tau);
  /*获取当前位置*/
  void get_gripper(double &gap, double &force);
  /*设置零点*/
  bool set_zero();
  bool mark_zero();
  Json::Value getKinematics() const { return kinematics_; }
  /*查看ID是否正确*/
  bool check_ID();
};

class carm_screwdriver {
private:
  std::shared_ptr<damiao::Motor> M1_;
  std::shared_ptr<SerialPort> serial_;
  std::shared_ptr<damiao::Motor_Control> dm_;

  // cmd
  bool drag_mode = false;
  std::mutex data_mtx_;
  double screwdriver_vel_ = 0.0;
  double screwdriver_tau_ = 0.0;

  // get data
  double cur_screwdriver_vel_ = 0.0;
  double cur_screwdriver_tau_ = 0.0;
  int8_t screwdriver_status;

  // 过渡
  double ratio_ = 1;

public:
  carm_screwdriver();
  ~carm_screwdriver();

  /*初始化*/
  bool set_ready();
  /*下使能*/
  void set_disable();
  /*更新函数*/
  void update();
  /*拖动*/
  bool set_drag(bool drag);
  /*驱动夹爪*/
  void set_screwdriver(double pos, double tau);
  /*获取当前*/
  void get_screwdriver(double &vel, double &tau);
  /*查看ID是否正确*/
  bool check_ID();
};
