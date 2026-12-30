#include "rack_pinion_gripper.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <typeinfo>
#include <unistd.h>

double carm_rack_pinion_gripper::jacobian() const {
  return 2.0 * gear_radius_;
}

void carm_rack_pinion_gripper::gripper_inverse(const double &gap,
                                               const double &force,
                                               double &angle, double &tau) {
  const double J = jacobian();
  // 根据目标开口距离，计算目标电机角度，并叠加闭合预压
  angle = applyCloseOvertravel(gap, (gap - bias_distance_) / J - bias_theta_, J);

  // 根据目标夹持力，计算目标电机力矩
  tau = force * J;
}

void carm_rack_pinion_gripper::gripper_forward(const double &angle,
                                               const double &tau, double &gap,
                                               double &force) {
  const double J = jacobian();
  // 根据当前电机角度，计算当前开口距离
  gap = (angle + bias_theta_) * J + bias_distance_;

  // 根据当前电机力矩，计算实际夹持力
  force = tau / J;
}

bool carm_rack_pinion_gripper::gripper_mark_zero(const double &actual_theta) {
  // 将当前电机角度对应的开口距离标定为闭合零位。
  const double J = jacobian();
  const double current_gap = (actual_theta + bias_theta_) * J + bias_distance_;
  const double new_bias_distance = bias_distance_ - current_gap;
  const double new_pos_upper = global_limit_.second + new_bias_distance;

  // 先校验新位置上限是否合法，再写入，避免标定出非法零位参数。
  if (new_pos_upper > pos_lower_) {
    bias_distance_ = new_bias_distance;
    pos_upper_ = new_pos_upper;
    kinematics_["bias_distance"] = bias_distance_;
    kinematics_["pos_upper"] = pos_upper_;
    printf("mark_zero success, new_bias_distance: %lf, new_limit: %lf\n",
           bias_distance_, new_pos_upper);
    return true;
  } else {
    printf("mark_zero failed, new_limit <= limit_lower, new_limit: %lf, "
           "limit_lower: %lf\n",
           new_pos_upper, pos_lower_);
    return false;
  }
}

bool carm_rack_pinion_gripper::mark_zero() {
  std::lock_guard<std::mutex> lock(data_mtx_);
  return gripper_mark_zero(cur_gripper_pos_);
}

carm_rack_pinion_gripper::carm_rack_pinion_gripper(
    const Json::Value &kinematics) {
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

carm_rack_pinion_gripper::~carm_rack_pinion_gripper() { dm_->disable(*M1_); }

bool carm_rack_pinion_gripper::loadKinematics(const Json::Value &kinematics) {
  try {
    std::cout << "load rack pinion kinematics config:\n"
              << kinematics.toStyledString() << std::endl;

    if (!kinematics.isObject()) {
      std::cout << "[WARN] 齿轮齿条夹爪运动学配置不是 JSON 对象，将使用默认参数"
                << std::endl;
      return false;
    }

    pos_lower_ = kinematics["pos_lower"].asDouble();
    pos_upper_ = kinematics["pos_upper"].asDouble();
    gear_radius_ = kinematics["gear_radius"].asDouble();
    if (std::fabs(gear_radius_) < 1e-9) {
      std::cout << "[WARN] 无效 gear_radius，回退为 0.009955" << std::endl;
      gear_radius_ = 0.009955;
    }
    bias_theta_ = kinematics.get("bias_theta", 0.0).asDouble();
    bias_distance_ = kinematics.get("bias_distance", 0.0).asDouble();
    loadCommonParams(kinematics);
    kinematics_ = kinematics;
    printf("load rack pinion kine: pos_lower: %lf, pos_upper: %lf, "
           "gear_radius: %lf, "
           "bias_theta: %lf, bias_distance: %lf, global_limit: [%lf, %lf], "
           "close_overtravel: [threshold=%lf, extra=%lf] \n",
           pos_lower_, pos_upper_, gear_radius_, bias_theta_, bias_distance_,
           global_limit_.first, global_limit_.second, close_threshold_ratio_,
           close_overtravel_ratio_);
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
bool carm_rack_pinion_gripper::set_ready() {
  dm_->enable(*M1_);
  drag_mode = false;
  return dm_->switchControlMode(*M1_, damiao::Control_Mode::POS_FORCE_MODE);
}

/*下使能*/
void carm_rack_pinion_gripper::set_disable() { dm_->disable(*M1_); }

/*更新函数*/
void carm_rack_pinion_gripper::update() {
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

    double pos = M1_->Get_Position();
    if (pos > 1)
      pos -= 2 * M_PI;

    cur_gripper_pos_ = pos;

    // cur_gripper_pos_ = M1_->Get_Position();
    cur_gripper_tau_ = M1_->Get_tau();
    if (drag_mode) {
      dm_->control_mit(*M1_, 0, 0, 0, 0, 0);
      double gap, force;
      gripper_forward(cur_gripper_pos_, 0.0, gap, force);
      gripper_pos_ = gap;
      gripper_tau_ = 0.0;
    } else {
      double pos, tau;
      gripper_inverse(gripper_pos_, gripper_tau_, pos, tau);

      if (M1_->Get_Position() > 1)
        pos += 2 * M_PI;
      // pos = wrap_position(pos);

      const double fric_tau = computeMotorFriction(M1_->Get_Velocity());
      const double total_tau = std::fabs(tau) + std::fabs(fric_tau);
      const double tau_scaled = std::min(total_tau * tau_ratio_, 10000.0);
      uint16_t tau_int = static_cast<uint16_t>(tau_scaled);
      dm_->control_pos_force(*M1_, pos, max_vel_, tau_int);
    }
  } else {
    dm_->refresh_motor_status(*M1_);
    std::lock_guard<std::mutex> lock(data_mtx_);
    cur_gripper_pos_ = M1_->Get_Position();
    cur_gripper_tau_ = M1_->Get_tau();
    double gap, force;
    gripper_forward(cur_gripper_pos_, 0.0, gap, force);
    gripper_pos_ = gap;
    gripper_tau_ = 0.0;
  }
}

/*拖动*/
bool carm_rack_pinion_gripper::set_drag(bool drag) {
  drag_mode = drag;
  if (drag) {
    return dm_->switchControlMode(*M1_, damiao::Control_Mode::MIT_MODE);
  } else {
    return dm_->switchControlMode(*M1_, damiao::Control_Mode::POS_FORCE_MODE);
  }
}

/*驱动夹爪*/
void carm_rack_pinion_gripper::set_gripper(double pos, double tau) {
  std::lock_guard<std::mutex> lock(data_mtx_);
  gripper_pos_ = std::max(std::min(pos, global_limit_.second + bias_distance_),
                          global_limit_.first);
  gripper_tau_ = tau;
}

/*获取当前位置*/
void carm_rack_pinion_gripper::get_gripper(double &gap, double &force) {
  double pos, tau;
  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    printf("motor pos is %.6f\n", cur_gripper_pos_);
    pos = cur_gripper_pos_;
    tau = cur_gripper_tau_;
  }
  gripper_forward(pos, tau, gap, force);
}

/*设置零点*/
bool carm_rack_pinion_gripper::set_zero() {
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
bool carm_rack_pinion_gripper::check_ID() {
  return !(gripper_status == 1 && cur_gripper_pos_ == 0);
}
