#pragma once

#include "damiao.h"

#include <jsoncpp/json/json.h>

#include <memory>
#include <mutex>
#include <utility>

/**
 * @brief 齿轮齿条夹爪 (Rack and Pinion Gripper)
 *
 * 电机驱动小齿轮(节圆半径 gear_radius)，齿轮与齿条啮合，将旋转运动转换为
 * 直线开合运动。位置与力的运动学均为线性关系：
 *
 *   正运动学: gap   = (theta_m + bias_theta) * (2 * gear_radius) + bias_distance
 *   逆运动学: theta = (gap - bias_distance) / (2 * gear_radius) - bias_theta
 *   正运动学: force = tau_m / (2 * gear_radius)
 *   逆运动学: tau   = force * (2 * gear_radius)
 *
 * 注意: gear_radius 为小齿轮啮合半径(m)，对于双颚对称结构两个颚片相对运动，
 * 故开口距离随电机角度的变化率(雅可比 J = d(gap)/dθ) 恒为 2 * gear_radius。
 */
class carm_rack_pinion_gripper {
private:
  std::shared_ptr<damiao::Motor> M1_;
  std::shared_ptr<SerialPort> serial_;
  std::shared_ptr<damiao::Motor_Control> dm_;

  /*#########夹爪建模数据##########*/
  Json::Value kinematics_;

  // 夹爪位置范围( 单位: 米 )
  double pos_lower_ = 0.0;
  double pos_upper_ = 0.1;

  // (0-Max_tau) -> (0-10000) I_des = tau_ratio_ * Nm
  double tau_ratio_ = 1000;

  // 小齿轮啮合半径，行程 = 2 * gear_radius * 角度，力矩 = 力 * 2 * gear_radius( 单位: 米 )
  double gear_radius_ = 0.009955;

  // 待标定量: 电机角度参考点( radians)
  // 闭合(开口距离=0)时满足 theta_m + bias_theta = 0
  double bias_theta_ = 4.99;

  // 待标定量: 夹爪开口距离零位偏移( 单位: 米 )
  double bias_distance_ = 0.0;

  // 常量: 夹爪开口距离范围( 单位: 米 )
  std::pair<double, double> global_limit_ = {0.0, 0.1};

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

  // 多圈解算: 单圈绝对编码器范围为 [-π, π], 而夹爪工作行程跨越 -π 边界(> π)。
  // 上电后编码器丢失多圈信息, 需要把卷绕后的单圈值还原为连续多圈值。
  double pos_offset_ = 0.0;      // 累计多圈偏移(2π 的整数倍)
  bool pos_unwrapped_ = false;   // 是否已初始化多圈参考
  double last_raw_pos_ = 0.0;    // 上一次原始编码器值, 用于检测 ±π 卷绕跳变

  // 将单圈编码器位置解算为连续多圈位置
  double unwrap_position(double raw);

  // 将连续多圈位置换算为单圈 [-π, π] 下发值
  double wrap_position(double pos);

  void gripper_inverse(const double &gap, const double &force, double &angle,
                       double &tau);

  void gripper_forward(const double &angle, const double &tau, double &gap,
                       double &force);

  bool gripper_mark_zero(const double &actual_theta);

public:
  explicit carm_rack_pinion_gripper(const Json::Value &kinematics);
  ~carm_rack_pinion_gripper();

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
