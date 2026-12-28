#include "gimbal.hpp"

#include <algorithm>
#include <iterator>

#include "tools/crc.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto com_port = tools::read<std::string>(yaml, "com_port");

  try {
    serial_.setPort(com_port);
    serial_.setBaudrate(921600);  // 设置波特率为921600
    serial_.setFlowcontrol(serial::flowcontrol_none);
    serial_.setParity(serial::parity_none);
    serial_.setStopbits(serial::stopbits_one);
    serial_.setBytesize(serial::eightbits);
    serial::Timeout time_out = serial::Timeout::simpleTimeout(10);  // 1000Hz频率，设置2ms超时
    serial_.setTimeout(time_out);
    serial_.open();
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
    exit(1);
  }

  thread_ = std::thread(&Gimbal::read_thread, this);

  {
    std::unique_lock<std::mutex> lock(q_mutex_);
    q_cv_.wait(lock, [this] { return !q_buffer_.empty() || quit_.load(); });
  }
  tools::logger()->info("[Gimbal] First q received.");
}

Gimbal::~Gimbal()
{
  quit_ = true;
  q_cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  serial_.close();
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string Gimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE:
      return "IDLE";
    case GimbalMode::AUTO_AIM:
      return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF:
      return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF:
      return "BIG_BUFF";
    default:
      return "INVALID";
  }
}

Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  std::unique_lock<std::mutex> lock(q_mutex_);
  q_cv_.wait_for(lock, std::chrono::milliseconds(20), [this, t] {
    return quit_.load() || (!q_buffer_.empty() && q_buffer_.back().second >= t);
  });

  if (q_buffer_.empty()) return last_q_;
  if (t <= q_buffer_.front().second) return q_buffer_.front().first;
  if (t >= q_buffer_.back().second) return q_buffer_.back().first;

  const auto it = std::lower_bound(
    q_buffer_.begin(), q_buffer_.end(), t,
    [](const auto & entry, const auto & target_t) { return entry.second < target_t; });
  const auto prev = std::prev(it);
  const double dt_ab = tools::delta_time(it->second, prev->second);
  if (dt_ab <= 1e-6) return it->first;

  const double k = std::clamp(tools::delta_time(t, prev->second) / dt_ab, 0.0, 1.0);
  return prev->first.slerp(k, it->first).normalized();
}

void Gimbal::send(io::VisionToGimbal VisionToGimbal)
{
  tx_data_.mode = VisionToGimbal.mode;
  tx_data_.target_id = VisionToGimbal.target_id;
  tx_data_.yaw = VisionToGimbal.yaw;
  tx_data_.yaw_vel = VisionToGimbal.yaw_vel;
  tx_data_.yaw_acc = VisionToGimbal.yaw_acc;
  tx_data_.pitch = VisionToGimbal.pitch;
  tx_data_.pitch_vel = VisionToGimbal.pitch_vel;
  tx_data_.pitch_acc = VisionToGimbal.pitch_acc;
  tx_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  const auto t = std::chrono::steady_clock::now();
  uint8_t status = SerialRecorder::STATUS_HEAD;
  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
    status |= SerialRecorder::STATUS_OK;
  } catch (const std::exception & e) {
    status |= SerialRecorder::STATUS_ERR;
    tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
  recorder_.record(
    SerialRecorder::DIR_TX, reinterpret_cast<const uint8_t *>(&tx_data_), sizeof(tx_data_), t,
    status);
}

void Gimbal::send(
  bool control, bool fire, int target_id, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  tx_data_.mode = control ? (fire ? 2 : 1) : 0;
  tx_data_.target_id = static_cast<uint8_t>(target_id);
  tx_data_.yaw = yaw;
  tx_data_.yaw_vel = yaw_vel;
  tx_data_.yaw_acc = yaw_acc;
  tx_data_.pitch = pitch;
  tx_data_.pitch_vel = pitch_vel;
  tx_data_.pitch_acc = pitch_acc;
  tx_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  const auto t = std::chrono::steady_clock::now();
  uint8_t status = SerialRecorder::STATUS_HEAD;
  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
    status |= SerialRecorder::STATUS_OK;
  } catch (const std::exception & e) {
    status |= SerialRecorder::STATUS_ERR;
    tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
  recorder_.record(
    SerialRecorder::DIR_TX, reinterpret_cast<const uint8_t *>(&tx_data_), sizeof(tx_data_), t,
    status);
}

bool Gimbal::read(uint8_t * buffer, size_t size)
{
  try {
    return serial_.read(buffer, size) == size;
  } catch (const std::exception & e) {
    // tools::logger()->warn("[Gimbal] Failed to read serial: {}", e.what());
    return false;
  }
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] read_thread started.");
  int error_count = 0;

  while (!quit_) {
    if (error_count > 5000) {
      error_count = 0;
      tools::logger()->warn("[Gimbal] Too many errors, attempting to reconnect...");
      reconnect();
      continue;
    }

    if (!read(reinterpret_cast<uint8_t *>(&rx_data_), sizeof(rx_data_.head))) {
      error_count++;
      continue;
    }

    if (rx_data_.head[0] != 'S' || rx_data_.head[1] != 'P') continue;

    auto t = std::chrono::steady_clock::now();

    if (!read(
          reinterpret_cast<uint8_t *>(&rx_data_) + sizeof(rx_data_.head),
          sizeof(rx_data_) - sizeof(rx_data_.head))) {
      error_count++;
      continue;
    }

    if (!tools::check_crc16(reinterpret_cast<uint8_t *>(&rx_data_), sizeof(rx_data_))) {
      // CRC 错误的完整帧也保留下来，便于离线统计错帧率
      recorder_.record(
        SerialRecorder::DIR_RX, reinterpret_cast<const uint8_t *>(&rx_data_), sizeof(rx_data_), t,
        SerialRecorder::STATUS_HEAD);
      tools::logger()->debug("[Gimbal] CRC16 check failed.");
      continue;
    }

    recorder_.record(
      SerialRecorder::DIR_RX, reinterpret_cast<const uint8_t *>(&rx_data_), sizeof(rx_data_), t,
      SerialRecorder::STATUS_HEAD | SerialRecorder::STATUS_OK);

    error_count = 0;
    Eigen::Quaterniond q(rx_data_.q[0], rx_data_.q[1], rx_data_.q[2], rx_data_.q[3]);
    if (q.coeffs().allFinite() && q.squaredNorm() > 1e-8) {
      q.normalize();
      {
        std::lock_guard<std::mutex> q_lock(q_mutex_);
        if (q_buffer_.size() >= kMaxQBufferSize) q_buffer_.pop_front();
        q_buffer_.emplace_back(q, t);
        last_q_ = q;
      }
      q_cv_.notify_all();
    }

    std::lock_guard<std::mutex> lock(mutex_);

    state_.yaw = rx_data_.yaw;
    state_.yaw_vel = rx_data_.yaw_vel;
    state_.pitch = rx_data_.pitch;
    state_.pitch_vel = rx_data_.pitch_vel;
    state_.bullet_speed = rx_data_.bullet_speed;
    state_.bullet_count = rx_data_.bullet_count;
    state_.enemy_color = rx_data_.enemy_color;

    switch (rx_data_.mode) {
      case 0:
        mode_ = GimbalMode::IDLE;
        break;
      case 1:
        mode_ = GimbalMode::AUTO_AIM;
        break;
      case 2:
        mode_ = GimbalMode::SMALL_BUFF;
        break;
      case 3:
        mode_ = GimbalMode::BIG_BUFF;
        break;
      default:
        mode_ = GimbalMode::IDLE;
        tools::logger()->warn("[Gimbal] Invalid mode: {}", rx_data_.mode);
        break;
    }
  }

  tools::logger()->info("[Gimbal] read_thread stopped.");
}

void Gimbal::reconnect()
{
  int max_retry_count = 10;
  for (int i = 0; i < max_retry_count && !quit_; ++i) {
    tools::logger()->warn("[Gimbal] Reconnecting serial, attempt {}/{}...", i + 1, max_retry_count);
    try {
      serial_.close();
      std::this_thread::sleep_for(std::chrono::seconds(1));
    } catch (...) {
    }

    try {
      // 重新配置串口参数
      serial_.setBaudrate(921600);
      serial_.setFlowcontrol(serial::flowcontrol_none);
      serial_.setParity(serial::parity_none);
      serial_.setStopbits(serial::stopbits_one);
      serial_.setBytesize(serial::eightbits);
      serial::Timeout time_out = serial::Timeout::simpleTimeout(2);
      serial_.setTimeout(time_out);
      serial_.open();  // 尝试重新打开
      {
        std::lock_guard<std::mutex> q_lock(q_mutex_);
        q_buffer_.clear();
      }
      q_cv_.notify_all();
      tools::logger()->info("[Gimbal] Reconnected serial successfully.");
      break;
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] Reconnect failed: {}", e.what());
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
}

}  // namespace io