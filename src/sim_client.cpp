#include "sim_client.hpp"

#include <opencv2/imgproc.hpp>

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <regex>
#include <stdexcept>
#include <thread>

namespace sim
{
LocalSimClient::LocalSimClient(const std::string & channel, double wait_timeout_sec)
{
  if (!std::regex_match(channel, std::regex("[A-Za-z0-9_-]{1,80}")))
    throw std::runtime_error("Invalid channel: " + channel);

  const auto path = "/dev/shm/rm_aim_sim_" + channel;
  const auto deadline = Clock::now() + std::chrono::duration<double>(wait_timeout_sec);
  while (true) {
    directory_ = ::open(path.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | O_NOFOLLOW);
    if (directory_ >= 0) break;
    if (Clock::now() >= deadline)
      throw std::runtime_error("Start the simulator first; cannot open " + path);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  struct stat info{};
  if (
    ::fstat(directory_, &info) != 0 || info.st_uid != ::getuid() || (info.st_mode & 0777) != 0700) {
    ::close(directory_);
    throw std::runtime_error("IPC directory must belong to this UID with mode 0700");
  }

  lock_ = ::openat(directory_, "client.lock", O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
  if (lock_ < 0 || ::flock(lock_, LOCK_EX | LOCK_NB) != 0) {
    if (lock_ >= 0) ::close(lock_);
    ::close(directory_);
    throw std::runtime_error("Cannot lock client.lock; another client may own this channel");
  }
  token_ = std::to_string(::getpid()) + "-" + std::to_string(Clock::now().time_since_epoch().count());
}

LocalSimClient::~LocalSimClient()
{
  try {
    send(false, false, 0, 0);
  } catch (...) {
  }
  if (lock_ >= 0) ::close(lock_);
  if (directory_ >= 0) ::close(directory_);
}

bool LocalSimClient::poll_state()
{
  auto value = read_json("state.json");
  if (value.value("protocol", "") != "rm_aim_sim/2" || value.value("type", "") != "state")
    return false;
  if (!value.contains("wall_unix_sec") || !value.contains("publisher_id") || !value.contains("publication"))
    return false;

  const double wall =
    std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  const double age = wall - value.at("wall_unix_sec").get<double>();
  if (!std::isfinite(age) || age < -0.5 || age > 0.8) return false;

  if (
    !state_.empty() && value.at("publisher_id") == state_.at("publisher_id") &&
    value.at("publication") == state_.at("publication"))
    return false;

  if (state_.empty() || context(value) != context(state_)) request_.clear();
  state_ = std::move(value);
  last_state_ = Clock::now();
  return true;
}

bool LocalSimClient::fresh() const
{
  return !state_.empty() && Clock::now() - last_state_ <= std::chrono::milliseconds(600);
}

void LocalSimClient::send(
  bool control, bool fire, double yaw, double pitch, double yaw_vel, double pitch_vel,
  double yaw_acc, double pitch_acc, const Json & telemetry)
{
  if (state_.empty()) return;

  for (double number : {yaw, pitch, yaw_vel, pitch_vel, yaw_acc, pitch_acc}) {
    if (!std::isfinite(number) || std::abs(number) > 1000.0) {
      control = false;
      fire = false;
      yaw = 0.0;
      pitch = 0.0;
      yaw_vel = 0.0;
      pitch_vel = 0.0;
      yaw_acc = 0.0;
      pitch_acc = 0.0;
      break;
    }
  }

  if (sequence_session_ != state_.at("session_id")) {
    sequence_session_ = state_.at("session_id").get<std::string>();
    sequence_ = 0;
  }
  sequence_ = std::max(sequence_, state_.at("ipc").at("last_seq").get<int64_t>() + 1);
  if (sequence_ > 9007199254740991LL) sequence_ = 0;

  control = control && fresh() && !state_.at("paused").get<bool>() &&
            state_.at("ipc").at("enabled").get<bool>();
  fire = fire && control;

  Json packet = {
    {"protocol", "rm_aim_sim/2"},
    {"type", "command"},
    {"publisher_id", state_.at("publisher_id")},
    {"session_id", state_.at("session_id")},
    {"seq", sequence_++},
    {"control", control},
    {"fire", fire},
    {"yaw", yaw},
    {"pitch", pitch},
    {"yaw_vel", yaw_vel},
    {"pitch_vel", pitch_vel},
    {"yaw_acc", yaw_acc},
    {"pitch_acc", pitch_acc}};
  if (!telemetry.empty()) {
    packet["telemetry"] = telemetry;
  }
  write_json("command.json", packet);
}

void LocalSimClient::request_frame()
{
  if (!request_.empty() || !fresh()) return;
  request_ = token_ + "-" + std::to_string(request_count_++);
  requested_ = Clock::now();
  write_json(
    "request.json", {{"publisher_id", state_.at("publisher_id")}, {"request_id", request_}});
}

bool LocalSimClient::try_frame(SimImage & result)
{
  if (request_.empty()) return false;

  if (Clock::now() - requested_ > std::chrono::seconds(2)) {
    request_.clear();
    return false;
  }

  auto frame = read_json("frame.json");
  if (frame.value("request_id", "") != request_) return false;

  if (
    !fresh() || frame.value("protocol", "") != "rm_aim_sim/2" ||
    frame.value("type", "") != "frame" || context(frame) != context(state_)) {
    request_.clear();
    return false;
  }

  const double age = state_.at("sim_time").get<double>() - frame.at("sim_time").get<double>();
  if (!std::isfinite(age) || age > 0.6 || age < -0.2) {
    request_.clear();
    return false;
  }

  const int width = frame.at("camera").at("width").get<int>();
  const int height = frame.at("camera").at("height").get<int>();
  const auto encoding = frame.at("encoding").get<std::string>();
  const int channels = encoding == "rgb8" ? 3 : encoding == "rgba8" ? 4 : 0;
  const std::string filename = "frame-" + request_ + ".raw";

  if (
    !channels || width < 160 || width > 3840 || height < 120 || height > 2160 ||
    frame.value("frame_file", "") != filename) {
    request_.clear();
    return false;
  }

  const size_t bytes = size_t(width) * height * channels;
  if (frame.value("image_bytes", size_t(0)) != bytes) {
    request_.clear();
    return false;
  }

  int fd = ::openat(directory_, filename.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
  if (fd < 0) {
    request_.clear();
    return false;
  }

  struct stat info{};
  cv::Mat rgb;
  if (
    ::fstat(fd, &info) != 0 || !S_ISREG(info.st_mode) ||
    info.st_size != static_cast<off_t>(bytes)) {
    ::close(fd);
    request_.clear();
    return false;
  }
  rgb.create(height, width, CV_MAKETYPE(CV_8U, channels));
  const bool ok = read_all(fd, rgb.data, bytes);
  ::close(fd);
  if (!ok) {
    request_.clear();
    return false;
  }

  cv::cvtColor(rgb, result.bgr, channels == 3 ? cv::COLOR_RGB2BGR : cv::COLOR_RGBA2BGR);
  result.metadata = std::move(frame);
  result.received = Clock::now();
  request_.clear();
  return true;
}

Json LocalSimClient::context(const Json & packet)
{
  const auto & camera = packet.at("camera");
  return Json::array(
    {packet.at("publisher_id"), packet.at("session_id"), packet.at("appearance"),
     packet.at("paused"), packet.at("ipc").at("enabled"), camera.at("width"), camera.at("height"),
     camera.at("K"), camera.at("distortion"), camera.at("R_camera2gimbal"),
     camera.at("t_camera2gimbal")});
}

bool LocalSimClient::read_all(int fd, void * output, size_t bytes)
{
  auto data = static_cast<char *>(output);
  while (bytes) {
    const auto count = ::read(fd, data, bytes);
    if (count < 0 && errno == EINTR) continue;
    if (count <= 0) return false;
    data += count;
    bytes -= count;
  }
  return true;
}

Json LocalSimClient::read_json(const char * filename) const
{
  int fd = ::openat(directory_, filename, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
  if (fd < 0) return Json::object();

  struct stat info{};
  if (
    ::fstat(fd, &info) != 0 || !S_ISREG(info.st_mode) || info.st_size <= 0 ||
    info.st_size > 1048576) {
    ::close(fd);
    return Json::object();
  }

  std::string data(static_cast<size_t>(info.st_size), '\0');
  const bool ok = read_all(fd, data.data(), data.size());
  ::close(fd);
  if (!ok) return Json::object();

  auto value = Json::parse(data, nullptr, false);
  return value.is_object() ? value : Json::object();
}

void LocalSimClient::write_json(const char * filename, const Json & value) const
{
  const std::string temporary = std::string(filename) + ".client.tmp";
  int fd = ::openat(
    directory_, temporary.c_str(), O_CREAT | O_TRUNC | O_WRONLY | O_CLOEXEC | O_NOFOLLOW, 0600);
  if (fd < 0) return;

  const auto data = value.dump();
  size_t written = 0;
  bool ok = true;
  while (written < data.size()) {
    const auto count = ::write(fd, data.data() + written, data.size() - written);
    if (count < 0 && errno == EINTR) continue;
    if (count <= 0) {
      ok = false;
      break;
    }
    written += count;
  }
  ::close(fd);
  if (!ok) {
    ::unlinkat(directory_, temporary.c_str(), 0);
    return;
  }
  if (::renameat(directory_, temporary.c_str(), directory_, filename) != 0) {
    ::unlinkat(directory_, temporary.c_str(), 0);
  }
}

}  // namespace sim
