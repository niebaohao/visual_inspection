#ifndef SIM__SIM_CLIENT_HPP
#define SIM__SIM_CLIENT_HPP

// rm_aim_sim v2 本机共享内存客户端（Linux 同机同用户）。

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
  explicit LocalSimClient(const std::string & channel, double wait_timeout_sec = 8.0);
  ~LocalSimClient();

  LocalSimClient(const LocalSimClient &) = delete;
  LocalSimClient & operator=(const LocalSimClient &) = delete;

  bool poll_state();
  bool fresh() const;

  const Json & state() const { return state_; }

  void send(
    bool control, bool fire, double yaw, double pitch, double yaw_vel = 0, double pitch_vel = 0,
    double yaw_acc = 0, double pitch_acc = 0, const Json & telemetry = Json::object());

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
  static bool read_all(int fd, void * output, size_t bytes);
  Json read_json(const char * filename) const;
  void write_json(const char * filename, const Json & value) const;
};

}  // namespace sim

#endif  // SIM__SIM_CLIENT_HPP
