#include "crocodile_gripper.h"
#include <atomic>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <istream>
#include <limits.h>
#include <map>
#include <signal.h>
#include <thread>
#include <unistd.h>

std::string findToolModel() {
  std::filesystem::path base;

  char exe_buf[PATH_MAX];
  ssize_t n = readlink("/proc/self/exe", exe_buf, sizeof(exe_buf) - 1);
  if (n > 0) {
    exe_buf[n] = '\0';
    base = std::filesystem::path(exe_buf).parent_path();
    for (int i = 0; i < 6; i++) {
      auto p = base / "tool_model.json";
      if (std::filesystem::exists(p))
        return p.string();
      base = base.parent_path();
    }
  }

  base = std::filesystem::current_path();
  for (int i = 0; i < 6; i++) {
    auto p = base / "tool_model.json";
    if (std::filesystem::exists(p))
      return p.string();
    base = base.parent_path();
  }
  return "tool_model.json";
}

Json::Value loadKinematics(const std::string &path, const std::string &name) {
  std::ifstream file(path);
  Json::Value root;
  Json::CharReaderBuilder reader;
  std::string errors;
  if (!file.is_open() || !Json::parseFromStream(reader, file, &root, &errors)) {
    std::cerr << "[ERROR] 无法读取配置文件 " << path << ": " << errors
              << std::endl;
    return {};
  }
  return root[name];
}

bool saveKinematics(const std::string &path, const std::string &name,
                    const Json::Value &kinematics) {
  std::ifstream input(path);
  Json::Value root;
  Json::CharReaderBuilder reader;
  std::string errors;
  if (!input.is_open() ||
      !Json::parseFromStream(reader, input, &root, &errors) ||
      !root[name].isObject())
    return false;
  root[name] = kinematics;
  std::ofstream output(path);
  if (!output.is_open())
    return false;
  Json::StreamWriterBuilder writer;
  writer["indentation"] = "    ";
  output << Json::writeString(writer, root) << '\n';
  return output.good();
}

#ifndef DEFAULT_KINEMATICS_NAME
#define DEFAULT_KINEMATICS_NAME "crocodile_kinematics"
#endif

std::string kinematics_name_ = DEFAULT_KINEMATICS_NAME;
std::unique_ptr<carm_crocodile_gripper> gripper_;
std::atomic<bool> running_{false};

void print_help() {
  std::cout << R"(
========== 鳄式夹爪测试指令 ==========
  r                     上使能
  dis                   下使能
  dg <0|1>              设置拖动模式：0 关闭，1 开启
  s <angle> <force>     设置开合角度(rad)和夹持力(N)
  p                     读取当前开合角度(rad)和夹持力(N)
  sz                    设置当前位置为零点
  mz                    标定零点并保存运动学参数
  cycle                 循环开合测试
  c                     检查电机 ID 和通信状态
  h / help              显示本帮助
  q                     退出程序
======================================
)";
}

void set_ready() {
  printf("[CMD] 上使能\n");
  gripper_->set_ready();
}
void set_disable() {
  printf("[CMD] 下使能\n");
  gripper_->set_disable();
}
void set_drag() {
  int flag = 0;
  printf("请输入0或者1: ");
  std::cin >> flag;
  printf("[CMD] 拖动模式: %s\n", flag ? "开启" : "关闭");
  gripper_->set_drag(flag);
}
void set_gripper() {
  std::array<double, 2> data;
  for (size_t i = 0; i < 2; i++) {
    if (i == 0)
      printf("开合角度(rad)： ");
    else
      printf("夹持力(N)： ");
    std::cin >> data[i];
  }
  printf("[CMD] 设置开合角度: %.6f rad, 夹持力: %.6f N\n", data[0], data[1]);
  gripper_->set_gripper(data[0], data[1]);
}
void get_gripper() {
  double angle;
  double force;
  gripper_->get_gripper(angle, force);
  printf("[STATE] 开合角度: %.6f rad, 夹持力: %.6f N\n", angle, force);
}
void set_zero() {
  printf("[CMD] 设置模组零点\n");
  gripper_->set_zero();
}

void mark_zero() {
  const std::string path = findToolModel();
  if (gripper_->mark_zero() &&
      saveKinematics(path, kinematics_name_, gripper_->getKinematics()))
    printf("[CMD] 零点标定完成，配置已保存 (%s)\n", kinematics_name_.c_str());
  else
    printf("[ERROR] 零点标定或配置保存失败\n");
}

void check_ID() {
  std::cout << "[STATE] 电机 ID 和通信状态: "
            << (gripper_->check_ID() ? "正常" : "异常") << std::endl;
}

void cycle() {
  int times = 0;
  double tau = 0.0;
  std::cout << "输出循环次数...\n";
  std::cin >> times;
  std::cout << "输入夹持力...\n";
  std::cin >> tau;
  const Json::Value kine = gripper_->getKinematics();
  const double open_angle = kine.isMember("pos_upper")
                                ? kine["pos_upper"].asDouble()
                                : kine["global_limit"][1].asDouble();
  for (int i = 0; i < times; i++) {
    gripper_->set_gripper(0.0, tau);
    sleep(3);
    gripper_->set_gripper(open_angle, tau);
    sleep(3);
  }
}

int main(int argc, char const *argv[]) {
  if (argc > 1) {
    std::string arg = argv[1];
    if (arg == "-h" || arg == "--help") {
      std::cout << "用法: " << argv[0]
                << " [single|dual|<kinematics_name>]\n"
                << "  默认配置: " << DEFAULT_KINEMATICS_NAME << "\n";
      return 0;
    } else if (arg == "single") {
      kinematics_name_ = "crocodile_kinematics";
    } else if (arg == "dual") {
      kinematics_name_ = "dual_crocodile_kinematics";
    } else {
      kinematics_name_ = arg;
    }
  }

  const std::string config_path = findToolModel();
  const Json::Value kinematics = loadKinematics(config_path, kinematics_name_);
  if (!kinematics.isObject()) {
    std::cerr << "[ERROR] 配置文件 " << config_path << " 中未找到有效配置: "
              << kinematics_name_ << std::endl;
    return 1;
  }

  gripper_ = std::make_unique<carm_crocodile_gripper>(kinematics);

  running_.store(true);
  std::thread carm_([]() {
    while (running_) {
      gripper_->update();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  });

  printf("鳄式夹爪初始化完成 (配置: %s)。\n", kinematics_name_.c_str());
  print_help();

  std::string cmd;
  const std::map<std::string, void (*)()> cmd_handle = {
      {"r", &set_ready},     {"dis", &set_disable}, {"dg", &set_drag},
      {"s", &set_gripper},   {"p", &get_gripper},   {"sz", &set_zero},
      {"mz", &mark_zero},    {"c", &check_ID},      {"h", &print_help},
      {"help", &print_help}, {"cycle", &cycle}};
  while (std::cin >> cmd) {
    try {
      if (cmd == "q")
        break;
      else if (auto h = cmd_handle.find(cmd); h != cmd_handle.end())
        h->second();
      else
        printf("未知指令: %s，输入 h 查看帮助。\n", cmd.c_str());
    } catch (const std::exception &e) {
      printf("catch an exception, what = %s\n", e.what());
    } catch (...) {
      printf("catch an exception\n");
    }
  }

  running_.store(false);
  if (carm_.joinable())
    carm_.join();
  gripper_.reset();
  return 0;
}
