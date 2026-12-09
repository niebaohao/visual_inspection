#ifndef SIM__SIM_CLIENT_HPP
#define SIM__SIM_CLIENT_HPP

// rm_aim_sim v2 本机共享内存客户端。
// 基于 rm_aim_sim/examples/cpp/sim_client_demo.cpp（MIT），增加 fire 与显式停控。
// 仅支持 Linux 同机、同用户；一个客户端独占一个 channel。

#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>

#include <chrono>
#include <cstdint>
#include <string>

namespace sim
{
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;

struct SimImage
{
  cv::Mat bgr;
  Json metadata;
  Clock::time_point received;
};

class LocalSimClient
{
public:
  explicit LocalSimClient(const std::string & channel);
  ~LocalSimClient();

  LocalSimClient(const LocalSimClient &) = delete;
  LocalSimClient & operator=(const LocalSimClient &) = delete;

  // 读取新状态；同一 publication 只返回一次。
  bool poll_state();
  bool fresh() const;

  const Json & state() const { return state_; }

  // control/fire 都是持续许可，20~50 ms 重发一次。
  // control 会被 fresh/paused/ipc.enabled 再校验一次。
  void send(
    bool control, bool fire, double yaw, double pitch, double yaw_vel = 0, double pitch_vel = 0,
    double yaw_acc = 0, double pitch_acc = 0);

  void request_frame();
  bool try_frame(SimImage & result);

private:
  int directory_ = -1;
  int lock_ = -1;
  Json state_ = Json::object();
  std::string request_;
  std::string token_;
  std::string sequence_session_;
  int64_t sequence_ = 0;
  uint64_t request_count_ = 0;
  Clock::time_point last_state_{};
  Clock::time_point requested_{};

  static Json context(const Json & packet);
  static void read_all(int fd, void * output, size_t bytes);
  Json read_json(const char * filename) const;
  void write_json(const char * filename, const Json & value) const;
};

}  // namespace sim

#endif  // SIM__SIM_CLIENT_HPP
