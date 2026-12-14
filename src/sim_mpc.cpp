// sim_mpc: 用 rm_aim_sim 的帧/状态驱动 JNU_vision 的 auto_aim 流水线。
// 支持从仿真 UI 实时控制瞄准开关 (jnu_aim)、发射模式 (off/auto/force)、手动点射与开火角度门限，并回传实时遥测。

#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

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
constexpr double kPi = 3.14159265358979323846;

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
    double max_obs_age = 0.5;
    int send_period_ms = 20;
    double duration = 0.0;

    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help" || arg == "-h") {
        std::cout << "sim_mpc <config.yaml> [--channel=default] [--no-fire]\n"
                     "        [--max-obs-age=0.5] [--send-period-ms=20] [--duration=0] [--debug-draw]\n";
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
    if (yaml["auto_fire"]) {
      // CLI --no-fire overrides config true
      if (auto_fire) auto_fire = yaml["auto_fire"].as<bool>();
    }
    if (yaml["sim"]) {
      const auto & sim = yaml["sim"];
      if (sim["channel"] && channel == "default") channel = sim["channel"].as<std::string>();
      if (sim["max_observation_age"]) max_obs_age = sim["max_observation_age"].as<double>();
      if (sim["send_period_ms"]) send_period_ms = sim["send_period_ms"].as<int>();
    }
    if (!(max_obs_age > 0.0 && max_obs_age <= 2.0))
      throw std::runtime_error("max_observation_age must be in (0, 2]");

    tools::logger()->info(
      "[sim_mpc] connecting channel={} config={} auto_fire={} max_obs_age={:.2f}s",
      channel, config_path, auto_fire, max_obs_age);

    // 先连接 IPC 并在加载/构建 TensorRT 引擎期间回传心跳，避免仿真 UI 显示“未响应”
    sim::LocalSimClient client(channel);
    std::atomic<bool> loading{true};
    std::thread warmup([&]() {
      while (loading.load()) {
        try {
          client.poll_state();
          if (client.fresh()) {
            client.send(
              false, false, 0, 0, 0, 0, 0, 0,
              Json{{"status", "loading_engine"}, {"fps", 0.0}, {"frames", 0}, {"detections", 0}});
          }
        } catch (...) {
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    });

    std::unique_ptr<auto_aim::YOLO> yolo;
    std::unique_ptr<auto_aim::Solver> solver;
    std::unique_ptr<auto_aim::Planner> planner;
    std::unique_ptr<auto_aim::Tracker> tracker;
    try {
      yolo = std::make_unique<auto_aim::YOLO>(config_path, false);
      solver = std::make_unique<auto_aim::Solver>(config_path);
      planner = std::make_unique<auto_aim::Planner>(config_path);
      tracker = std::make_unique<auto_aim::Tracker>(config_path, *solver, true);
    } catch (...) {
      loading.store(false);
      if (warmup.joinable()) warmup.join();
      throw;
    }
    loading.store(false);
    if (warmup.joinable()) warmup.join();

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
    uint64_t last_det_count = 0;
    uint64_t fps_frames = 0;
    double current_fps = 0.0;
    auto fps_tick = Clock::now();
    auto begin = Clock::now();
    auto next_send = begin;
    auto next_report = begin + std::chrono::seconds(1);

    while (!exiter.exit()) {
      if (duration > 0.0 && std::chrono::duration<double>(Clock::now() - begin).count() > duration)
        break;

      const bool new_state = client.poll_state();
      const bool fresh = client.fresh();
      const auto & st = client.state();
      const bool paused = !fresh || st.value("paused", true);
      const Json ipc_obj = (fresh && st.contains("ipc") && st["ipc"].is_object())
                             ? st["ipc"]
                             : Json::object();
      const bool enabled = fresh && ipc_obj.value("enabled", false);
      const bool alive =
        fresh && st.contains("health") && st["health"].value("alive", false);

      // 读取仿真 UI 下发的实时瞄准/发射控制指令
      const bool aim_enabled = ipc_obj.value("jnu_aim", true);
      const std::string default_mode = auto_fire ? "auto" : "off";
      const std::string fire_mode = ipc_obj.value("jnu_fire_mode", default_mode);
      const bool manual_fire = ipc_obj.value("jnu_manual_fire", false);
      const double fire_gate_deg = ipc_obj.value("jnu_fire_gate_deg", 1.5);

      if (new_state) {
        const auto next_publisher = st.value("publisher_id", std::string{});
        const auto next_session = st.value("session_id", std::string{});
        if (next_publisher != publisher_id || next_session != session_id) {
          publisher_id = next_publisher;
          session_id = next_session;
          tracker = std::make_unique<auto_aim::Tracker>(config_path, *solver, true);
          sim_clock.initialized = false;
          has_target = false;
          last_obs_sim = -1e9;
          tools::logger()->info("[sim_mpc] new session {} / publisher {}", session_id, publisher_id);
        }
      }

      if (paused || !enabled || !alive) {
        has_target = false;
      }

      // 流水线取图 + 检测 + 跟踪（取到当前帧后立即请求下一帧，使渲染回读与 GPU 推理并行）
      if (!paused && enabled && alive && fresh) {
        client.request_frame();
        sim::SimImage sample;
        if (client.try_frame(sample)) {
          client.request_frame();
          ++frames;
          ++fps_frames;
          const auto now_tp = Clock::now();
          const double fps_dt = std::chrono::duration<double>(now_tp - fps_tick).count();
          if (fps_dt >= 0.5) {
            current_fps = static_cast<double>(fps_frames) / fps_dt;
            fps_frames = 0;
            fps_tick = now_tp;
          }

          const double sim_time = sample.metadata.at("sim_time").get<double>();
          if (!sim_clock.initialized || sim_time < sim_clock.base_sim) {
            sim_clock.rebase(sim_time);
          }
          const auto t_obs = sim_clock.at(sim_time);

          const auto & gimbal = sample.metadata.at("gimbal");
          const auto & quaternion = gimbal.at("quaternion_wxyz").get<std::vector<double>>();
          if (quaternion.size() == 4) {
            solver->set_R_gimbal2world(
              Eigen::Quaterniond(quaternion[0], quaternion[1], quaternion[2], quaternion[3]));
          }

          tracker->set_enemy_color(
            team_to_color(sample.metadata) == "red" ? auto_aim::Color::red : auto_aim::Color::blue);

          auto armors = yolo->detect(sample.bgr);
          last_det_count = armors.size();
          detections += last_det_count;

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
          } else if (tracker->state() == "lost" || sim_time - last_obs_sim > max_obs_age) {
            has_target = false;
          }
        }
      }

      // 20 ms 周期控制与遥测回传
      if (Clock::now() >= next_send) {
        next_send = Clock::now() + std::chrono::milliseconds(send_period_ms);

        const bool state_ok =
          fresh && enabled && !paused && alive && sim_clock.initialized;

        bool do_control = false;
        bool do_fire = false;
        bool plan_fire = false;
        double cmd_yaw = 0.0, cmd_pitch = 0.0;
        double cmd_yaw_vel = 0.0, cmd_pitch_vel = 0.0;
        double cmd_yaw_acc = 0.0, cmd_pitch_acc = 0.0;
        double err_deg = 999.0;

        if (state_ok && has_target) {
          const double sim_now = st.value("sim_time", last_obs_sim);
          if (sim_now - last_obs_sim <= max_obs_age) {
            auto target = last_target;
            target.predict(sim_clock.at(sim_now));
            const double bullet_speed =
              st.contains("weapon") ? st["weapon"].value("speed", 23.0) : 23.0;
            try {
              const auto plan = planner->plan(target, bullet_speed);
              plan_fire = plan.fire;
              if (plan.control) {
                cmd_yaw = plan.yaw;
                cmd_pitch = plan.pitch;
                cmd_yaw_vel = plan.yaw_vel;
                cmd_pitch_vel = plan.pitch_vel;
                cmd_yaw_acc = plan.yaw_acc;
                cmd_pitch_acc = plan.pitch_acc;

                const double g_yaw = st.contains("gimbal") ? st["gimbal"].value("yaw", 0.0) : 0.0;
                const double g_pitch =
                  st.contains("gimbal") ? st["gimbal"].value("pitch", 0.0) : 0.0;
                const double dyaw = std::remainder(plan.yaw - g_yaw, 2.0 * kPi);
                const double dpitch = plan.pitch - g_pitch;
                const double err_rad = std::hypot(dyaw, dpitch);
                const double target_dyaw = std::remainder(plan.target_yaw - g_yaw, 2.0 * kPi);
                const double target_dpitch = plan.target_pitch - g_pitch;
                const double target_err_rad = std::hypot(target_dyaw, target_dpitch);
                err_deg = target_err_rad * 180.0 / kPi;

                do_control = aim_enabled;
                if (do_control) {
                  if (manual_fire || fire_mode == "force") {
                    do_fire = true;
                  } else if (fire_mode == "auto") {
                    const auto t_state = tracker->state();
                    const bool tracked = (t_state == "tracking" || t_state == "temp_lost");
                    // Gate by the physical half-width of a small armor plate at the
                    // target's horizontal distance; far targets stop firing across gaps.
                    const Eigen::VectorXd x = target.ekf_x();
                    const double horizontal_dist = std::max(0.5, std::hypot(x[0], x[2]));
                    const double physical_half_width = std::atan(0.068 / horizontal_dist) + 0.003;
                    const double gate_rad =
                      std::min(std::max(0.1, fire_gate_deg) * (kPi / 180.0), physical_half_width);
                    // Require actual barrel alignment with the target shooting trajectory
                    // (or MPC fire approval) so plate-switch slews do not fire into empty air.
                    do_fire = tracked &&
                              (target_err_rad <= gate_rad ||
                               (plan.fire && err_rad <= gate_rad * 1.25 &&
                                target_err_rad <= gate_rad * 1.5));
                  }
                }
              }
            } catch (const std::exception & error) {
              tools::logger()->warn("[sim_mpc] plan failed: {}", error.what());
            }
          } else {
            has_target = false;
          }
        }

        const auto fit = tracker->spin_fit_info();
        Json telemetry{
          {"status", tracker->state()},
          {"model", tracker->spin_optimization_enabled() ? "ekf13_opt" : "ekf13_analytic"},
          {"state_dim", has_target ? static_cast<int>(last_target.ekf_x().size()) : 0},
          {"fit", {{"period", fit[0]}, {"lock_time", fit[1]},
                   {"confirmations", fit[2]}, {"residual", fit[3]},
                   {"uncertainty", fit[4]}, {"amplitude", fit[5]}, {"generation", fit[6]}}},
          {"fps", current_fps},
          {"frames", frames},
          {"detections", detections},
          {"last_det", last_det_count},
          {"has_target", has_target},
          {"aim_enabled", aim_enabled},
          {"fire_mode", fire_mode},
          {"control", do_control},
          {"fire", do_fire},
          {"plan_fire", plan_fire},
          {"err_deg", err_deg}};

        client.send(
          do_control, do_fire, cmd_yaw, cmd_pitch, cmd_yaw_vel, cmd_pitch_vel,
          cmd_yaw_acc, cmd_pitch_acc, telemetry);
        if (do_control) ++commands;
      }

      if (Clock::now() >= next_report) {
        next_report = Clock::now() + std::chrono::seconds(1);
        Json report{{"type", "sim_mpc"},
                    {"fps", current_fps},
                    {"frames", frames},
                    {"detections", detections},
                    {"commands", commands},
                    {"has_target", has_target},
                    {"tracker", tracker->state()},
                    {"aim", aim_enabled},
                    {"fire_mode", fire_mode},
                    {"session", session_id}};
        if (fresh && st.contains("stats")) {
          report["stats"] = st["stats"];
        }
        std::cout << report.dump() << std::endl;
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(1));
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
