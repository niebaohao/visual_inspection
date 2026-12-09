// sim_mpc: 用 rm_aim_sim 的帧/状态驱动 JNU_vision 的 auto_aim 流水线。
// 只做 detect + 瞄准 + 射击；不接相机、电控、CAN、串口、ROS。
// Linux only：仿真共享内存 IPC 仅支持 Linux 同机同用户。
//
// 用法：
//   ./build_sim/sim_mpc configs/sim.yaml [--channel=default] [--no-fire]
//                                       [--max-obs-age=0.2] [--send-period-ms=20]
//                                       [--duration=0]
// Ctrl+C 退出；退出前会发 control=false / fire=false。

#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>

#include "sim_client.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"

namespace
{
using Clock = std::chrono::steady_clock;
using Json = nlohmann::json;

// 仿真时间 -> steady_clock 合成时间点；只用于相对 dt（Tracker/Target 都只做差值）。
struct SimClock
{
  Clock::time_point base{};
  double base_sim = 0.0;
  bool initialized = false;

  void rebase(double sim_time)
  {
    base = Clock::now();
    base_sim = sim_time;
    initialized = true;
  }

  Clock::time_point at(double sim_time) const
  {
    const auto delta = std::chrono::duration<double>(sim_time - base_sim);
    return base + std::chrono::duration_cast<Clock::duration>(delta);
  }
};

std::string team_to_color(const Json & metadata)
{
  if (!metadata.contains("appearance")) return "blue";
  const auto & appearance = metadata.at("appearance");
  if (!appearance.contains("team")) return "blue";
  return appearance.at("team").get<std::string>();
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    std::string config_path;
    std::string channel = "default";
    bool auto_fire = true;
    bool debug_draw = false;
    double max_obs_age = 0.2;
    int send_period_ms = 20;
    double duration = 0.0;

    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help" || arg == "-h") {
        std::cout << "sim_mpc <config.yaml> [--channel=default] [--no-fire]\n"
                     "        [--max-obs-age=0.2] [--send-period-ms=20] [--duration=0] [--debug-draw]\n"
                     "Ctrl+C to stop. Angles are world absolute; pitch down is positive.\n";
        return 0;
      }
      if (arg == "--no-fire") {
        auto_fire = false;
        continue;
      }
      if (arg == "--debug-draw") {
        debug_draw = true;
        continue;
      }
      const auto equals = arg.find('=');
      if (equals == std::string::npos) {
        if (config_path.empty()) config_path = arg;
        else throw std::runtime_error("Unknown argument: " + arg);
        continue;
      }
      const auto key = arg.substr(0, equals);
      const auto value = arg.substr(equals + 1);
      if (key == "--channel") {
        channel = value;
      } else if (key == "--max-obs-age") {
        max_obs_age = std::stod(value);
      } else if (key == "--send-period-ms") {
        send_period_ms = std::stoi(value);
      } else if (key == "--duration") {
        duration = std::stod(value);
      } else {
        throw std::runtime_error("Unknown option: " + arg);
      }
    }

    if (config_path.empty()) throw std::runtime_error("Missing config path, e.g. configs/sim.yaml");
    if (send_period_ms < 5 || send_period_ms > 200)
      throw std::runtime_error("--send-period-ms must be in [5, 200]");

    const auto yaml = YAML::LoadFile(config_path);
    if (yaml["auto_fire"]) auto_fire = yaml["auto_fire"].as<bool>();
    if (yaml["sim"]) {
      const auto & sim = yaml["sim"];
      if (sim["channel"]) channel = sim["channel"].as<std::string>();
      if (sim["max_observation_age"]) max_obs_age = sim["max_observation_age"].as<double>();
      if (sim["send_period_ms"]) send_period_ms = sim["send_period_ms"].as<int>();
    }
    if (!(max_obs_age > 0.0 && max_obs_age <= 1.0))
      throw std::runtime_error("max_observation_age must be in (0, 1]");

    tools::logger()->info(
      "[sim_mpc] config={} channel={} auto_fire={} max_obs_age={:.2f}s send_period={}ms",
      config_path, channel, auto_fire, max_obs_age, send_period_ms);

    auto_aim::YOLO yolo(config_path, false);
    auto_aim::Solver solver(config_path);
    auto_aim::Planner planner(config_path);
    auto tracker = std::make_unique<auto_aim::Tracker>(config_path, solver, true);
    sim::LocalSimClient client(channel);
    tools::Exiter exiter;

    SimClock sim_clock;
    std::string publisher_id;
    std::string session_id;
    auto_aim::Target last_target;
    bool has_target = false;
    double last_obs_sim = -1e9;

    uint64_t frames = 0;
    uint64_t detections = 0;
    uint64_t commands = 0;
    auto begin = Clock::now();
    auto next_send = begin;
    auto next_report = begin + std::chrono::seconds(1);

    while (!exiter.exit()) {
      if (duration > 0.0 && std::chrono::duration<double>(Clock::now() - begin).count() > duration)
        break;

      bool new_state = client.poll_state();
      const bool fresh = client.fresh();
      const bool paused = !fresh || client.state().value("paused", true);
      const bool enabled =
        fresh && client.state().contains("ipc") && client.state()["ipc"].value("enabled", false);
      const bool alive =
        fresh && client.state().contains("health") && client.state()["health"].value("alive", false);

      if (new_state) {
        const auto & state = client.state();
        const auto next_publisher = state.value("publisher_id", std::string{});
        const auto next_session = state.value("session_id", std::string{});
        if (next_publisher != publisher_id || next_session != session_id) {
          publisher_id = next_publisher;
          session_id = next_session;
          tracker = std::make_unique<auto_aim::Tracker>(config_path, solver, true);
          sim_clock.initialized = false;
          has_target = false;
          last_obs_sim = -1e9;
          tools::logger()->info("[sim_mpc] new session {} / publisher {}", session_id, publisher_id);
        }
      }

      if (paused || !enabled || !alive) {
        has_target = false;
      }

      // 取图 + 检测 + 跟踪。一次只挂一个请求。
      if (!paused && enabled && alive && fresh) {
        client.request_frame();
        sim::SimImage sample;
        if (client.try_frame(sample)) {
          ++frames;
          const double sim_time = sample.metadata.at("sim_time").get<double>();
          if (!sim_clock.initialized) sim_clock.rebase(sim_time);
          const auto t_obs = sim_clock.at(sim_time);

          const auto & gimbal = sample.metadata.at("gimbal");
          const auto & quaternion = gimbal.at("quaternion_wxyz").get<std::vector<double>>();
          if (quaternion.size() != 4)
            throw std::runtime_error("gimbal.quaternion_wxyz must have 4 elements");
          solver.set_R_gimbal2world(
            Eigen::Quaterniond(quaternion[0], quaternion[1], quaternion[2], quaternion[3]));

          tracker->set_enemy_color(
            team_to_color(sample.metadata) == "red" ? auto_aim::Color::red : auto_aim::Color::blue);

          auto armors = yolo.detect(sample.bgr);
          detections += armors.size();

          if (debug_draw) {
            for (const auto & armor : armors)
              for (const auto & point : armor.points)
                cv::circle(sample.bgr, point, 3, cv::Scalar(0, 255, 0), -1);
            cv::imshow("sim_mpc", sample.bgr);
            const auto key = cv::waitKey(1);
            if (key == 'q' || key == 27) break;
          }

          auto targets = tracker->track(armors, t_obs);
          if (!targets.empty()) {
            last_target = targets.front();
            has_target = true;
            last_obs_sim = sim_time;
          } else if (sim_time - last_obs_sim > max_obs_age) {
            has_target = false;
          }
        }
      }

      // 周期下发：不依赖新帧，保证 >=10 Hz，远高于 250 ms 看门狗。
      if (Clock::now() >= next_send) {
        next_send = Clock::now() + std::chrono::milliseconds(send_period_ms);

        const bool state_ok =
          client.fresh() && client.state().contains("ipc") &&
          client.state()["ipc"].value("enabled", false) &&
          !client.state().value("paused", true) &&
          client.state().contains("health") && client.state()["health"].value("alive", false) &&
          sim_clock.initialized;

        if (state_ok && has_target) {
          const double sim_now = client.state().at("sim_time").get<double>();
          if (sim_now - last_obs_sim <= max_obs_age) {
            auto target = last_target;  // 拷贝：predict/plan 会改变内部时间戳
            target.predict(sim_clock.at(sim_now));
            const double bullet_speed = client.state().at("weapon").value("speed", 23.0);
            try {
              const auto plan = planner.plan(target, bullet_speed);
              const bool fire = auto_fire && plan.control && plan.fire;
              client.send(
                plan.control, fire, plan.yaw, plan.pitch, plan.yaw_vel, plan.pitch_vel,
                plan.yaw_acc, plan.pitch_acc);
              ++commands;
            } catch (const std::exception & error) {
              tools::logger()->warn("[sim_mpc] plan failed: {}", error.what());
              client.send(false, false, 0, 0);
            }
          } else {
            client.send(false, false, 0, 0);
          }
        } else {
          client.send(false, false, 0, 0);
        }
      }

      if (Clock::now() >= next_report) {
        next_report = Clock::now() + std::chrono::seconds(1);
        Json report{{"type", "sim_mpc"},
                    {"frames", frames},
                    {"detections", detections},
                    {"commands", commands},
                    {"has_target", has_target},
                    {"tracker", tracker->state()},
                    {"session", session_id}};
        if (client.fresh()) {
          const auto & state = client.state();
          report["sim_time"] = state.value("sim_time", 0.0);
          report["paused"] = state.value("paused", true);
          if (state.contains("stats")) {
            report["stats"] = state["stats"];
          }
          if (state.contains("gimbal")) {
            report["gimbal"] = {{"yaw", state["gimbal"].value("yaw", 0.0)},
                                {"pitch", state["gimbal"].value("pitch", 0.0)}};
          }
        }
        std::cout << report.dump() << std::endl;
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    client.send(false, false, 0, 0);
    if (debug_draw) cv::destroyAllWindows();
    tools::logger()->info("[sim_mpc] exit: frames={} detections={}", frames, detections);
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "sim_mpc error: " << error.what() << std::endl;
    return 1;
  }
}
