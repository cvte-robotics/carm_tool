#include "crocodile_gripper.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <typeinfo>
#include <unistd.h>

double carm_crocodile_gripper::jacobian() const {
  return static_cast<double>(moving_jaws_) / gear_ratio_;
}

void carm_crocodile_gripper::gripper_inverse(const double &angle,
                                             const double &force,
                                             double &motor_angle,
                                             double &motor_tau) {
  const double J = jacobian();
  // 根据目标开合角度，计算目标电机角度，并叠加闭合预压
  motor_angle =
      applyCloseOvertravel(angle, (angle - bias_angle_) / J - bias_theta_, J);

  // 虚功原理：tau_m = -T_clamp * J（闭合夹持 force > 0，J < 0 时 motor_tau > 0）
  motor_tau = -force * J;
}

void carm_crocodile_gripper::gripper_forward(const double &motor_angle,
                                             const double &motor_tau,
                                             double &angle, double &force) {
  const double J = jacobian();
  // 根据当前电机角度，计算当前开合角度
  angle = (motor_angle + bias_theta_) * J + bias_angle_;

  // 根据当前电机力矩，计算当前夹持力矩：T_clamp = -tau_m / J
  force = -motor_tau / J;
}

bool carm_crocodile_gripper::gripper_mark_zero(const double &actual_theta) {
  // 将当前电机角度对应的开合角度标定为闭合零位。
  const double J = jacobian();
  const double current_angle = (actual_theta + bias_theta_) * J + bias_angle_;
  const double new_bias_angle = bias_angle_ - current_angle;
  const double new_pos_upper = global_limit_.second + new_bias_angle;

  // 先校验新位置上限是否合法，再写入，避免标定出非法零位参数。
  if (new_pos_upper > pos_lower_) {
    bias_angle_ = new_bias_angle;
    pos_upper_ = new_pos_upper;
    kinematics_["bias_angle"] = bias_angle_;
    kinematics_["pos_upper"] = pos_upper_;
    printf("mark_zero success, new_bias_angle: %lf, new_limit: %lf\n",
           bias_angle_, new_pos_upper);
    return true;
  } else {
    printf("mark_zero failed, new_limit <= limit_lower, new_limit: %lf, "
           "limit_lower: %lf\n",
           new_pos_upper, pos_lower_);
    return false;
  }
}

bool carm_crocodile_gripper::mark_zero() {
  std::lock_guard<std::mutex> lock(data_mtx_);
  return gripper_mark_zero(cur_motor_angle_);
}

carm_crocodile_gripper::carm_crocodile_gripper(const Json::Value &kinematics) {
  loadKinematics(kinematics);
  M1_ = std::make_shared<damiao::Motor>(damiao::DM4310, 0x07, 0x87);
  // 初始化串口和电机控制
  serial_ = std::make_shared<SerialPort>("/dev/ttyACM0", B921600);
  dm_ = std::make_shared<damiao::Motor_Control>(serial_);

  dm_->addMotor(M1_.get());
  dm_->disable(*M1_);
  sleep(1);

  dm_->save_motor_param(*M1_);
  dm_->enable(*M1_);
  sleep(1);
}

carm_crocodile_gripper::~carm_crocodile_gripper() { dm_->disable(*M1_); }

bool carm_crocodile_gripper::loadKinematics(const Json::Value &kinematics) {
  try {
    std::cout << "load crocodile kinematics config:\n"
              << kinematics.toStyledString() << std::endl;

    if (!kinematics.isObject()) {
      std::cout << "[WARN] 鳄式夹爪运动学配置不是 JSON 对象，将使用默认参数"
                << std::endl;
      return false;
    }

    pos_lower_ = kinematics["pos_lower"].asDouble();
    pos_upper_ = kinematics["pos_upper"].asDouble();
    gear_ratio_ = kinematics.get("gear_ratio", -1.0).asDouble();
    if (std::fabs(gear_ratio_) < 1e-9) {
      std::cout << "[WARN] 无效 gear_ratio，回退为 -1.0" << std::endl;
      gear_ratio_ = -1.0;
    }
    moving_jaws_ = kinematics.get("moving_jaws", 1).asInt();
    if (moving_jaws_ < 1) {
      std::cout << "[WARN] 无效 moving_jaws，回退为 1" << std::endl;
      moving_jaws_ = 1;
    }
    bias_theta_ = kinematics.get("bias_theta", 0.0).asDouble();
    bias_angle_ = kinematics.isMember("bias_angle")
                      ? kinematics["bias_angle"].asDouble()
                      : kinematics.get("bias_distance", 0.0).asDouble();
    loadCommonParams(kinematics);
    kinematics_ = kinematics;
    printf("load crocodile kine: pos_lower: %lf, pos_upper: %lf, "
           "gear_ratio: %lf, moving_jaws: %d, J: %lf, "
           "bias_theta: %lf, bias_angle: %lf, global_limit: [%lf, %lf], "
           "close_overtravel: [threshold=%lf, extra=%lf] \n",
           pos_lower_, pos_upper_, gear_ratio_, moving_jaws_, jacobian(),
           bias_theta_, bias_angle_, global_limit_.first, global_limit_.second,
           close_threshold_ratio_, close_overtravel_ratio_);
  } catch (const std::exception &e) {
    std::cerr << "[ERROR] 加载运动学参数时发生异常: " << e.what() << std::endl;
    std::cerr << "异常类型: " << typeid(e).name() << std::endl;
    return false;
  } catch (...) {
    std::cerr << "[ERROR] 加载运动学参数时发生未知异常" << std::endl;
    return false;
  }
  return true;
}

/*初始化*/
bool carm_crocodile_gripper::set_ready() {
  dm_->enable(*M1_);
  drag_mode = false;
  return dm_->switchControlMode(*M1_, damiao::Control_Mode::POS_FORCE_MODE);
}

/*下使能*/
void carm_crocodile_gripper::set_disable() { dm_->disable(*M1_); }

/*更新函数*/
void carm_crocodile_gripper::update() {
  gripper_status = M1_->Get_status();
  if (gripper_status > 1) {
    std::string err_str = "";
    switch (gripper_status) {
    case 8:
      err_str = "over voltage";
      break;
    case 9:
      err_str = "under voltage";
      break;
    case 0xa:
      err_str = "over current";
      break;
    case 0xb:
      err_str = "mos over temperature";
      break;
    case 0xc:
      err_str = "motor over temperature";
      break;
    case 0xe:
      err_str = "overload";
      break;
    }
    std::cout << "motor error: " << err_str << std::endl;
    dm_->clearError(*M1_);
    return;
  }

  if (gripper_status == 1) {
    std::lock_guard<std::mutex> lock(data_mtx_);

    cur_motor_angle_ = M1_->Get_Position();
    cur_gripper_tau_ = M1_->Get_tau();
    if (drag_mode) {
      dm_->control_mit(*M1_, 0, 0, 0, 0, 0);
      double angle, force;
      gripper_forward(cur_motor_angle_, 0.0, angle, force);
      gripper_angle_ = angle;
      gripper_tau_ = 0.0;
    } else {
      double motor_angle, motor_tau;
      gripper_inverse(gripper_angle_, gripper_tau_, motor_angle, motor_tau);

      const double fric_tau = computeMotorFriction(M1_->Get_Velocity());
      const double total_tau = std::fabs(motor_tau) + std::fabs(fric_tau);
      const double tau_scaled = std::min(total_tau * tau_ratio_, 10000.0);
      uint16_t tau_int = static_cast<uint16_t>(tau_scaled);
      dm_->control_pos_force(*M1_, motor_angle, max_vel_, tau_int);
    }
  } else {
    dm_->refresh_motor_status(*M1_);
    cur_motor_angle_ = M1_->Get_Position();
    cur_gripper_tau_ = M1_->Get_tau();
    double angle, force;
    gripper_forward(cur_motor_angle_, 0.0, angle, force);
    gripper_angle_ = angle;
    gripper_tau_ = 0.0;
  }
}

/*拖动*/
bool carm_crocodile_gripper::set_drag(bool drag) {
  drag_mode = drag;
  if (drag) {
    return dm_->switchControlMode(*M1_, damiao::Control_Mode::MIT_MODE);
  } else {
    return dm_->switchControlMode(*M1_, damiao::Control_Mode::POS_FORCE_MODE);
  }
}

/*驱动夹爪*/
void carm_crocodile_gripper::set_gripper(double angle, double tau) {
  std::lock_guard<std::mutex> lock(data_mtx_);
  const double lower = global_limit_.first;
  const double upper = global_limit_.second + bias_angle_;

  gripper_angle_ = std::max(std::min(angle, upper), lower);
  gripper_tau_ = tau;
}

/*获取当前角度和力矩*/
void carm_crocodile_gripper::get_gripper(double &angle, double &force) {
  double motor_angle, motor_tau;
  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    motor_angle = cur_motor_angle_;
    motor_tau = cur_gripper_tau_;
  }
  gripper_forward(motor_angle, motor_tau, angle, force);
}

/*设置零点*/
bool carm_crocodile_gripper::set_zero() {
  gripper_status = M1_->Get_status();
  if (gripper_status == 1) {
    std::cout << "setGripperZeroPosition failed, 零位设置需要电机下使能"
              << std::endl;
    return false;
  } else {
    dm_->set_zero_position(*M1_);
    return true;
  }
}

/*查看ID是否正确*/
bool carm_crocodile_gripper::check_ID() {
  return !(gripper_status == 1 && cur_motor_angle_ == 0);
}
