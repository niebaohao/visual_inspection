#include "plotter.hpp"

#include <arpa/inet.h>   // htons, inet_addr
#include <cstdlib>       // getenv
#include <sys/socket.h>  // socket, sendto
#include <unistd.h>      // close

namespace tools
{
Plotter::Plotter(std::string host, uint16_t port)
{
  if (const char * env = std::getenv("SP_PLOTTER_UDP"); env != nullptr && env[0]) {
    std::string spec(env);
    auto sep = spec.rfind(':');
    if (sep != std::string::npos && sep > 0 && sep + 1 < spec.size()) {
      try {
        int parsed = std::stoi(spec.substr(sep + 1));
        if (parsed >= 1 && parsed <= 65535) {
          host = spec.substr(0, sep);
          port = static_cast<uint16_t>(parsed);
        }
      } catch (...) {
      }
    }
  }

  socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);

  destination_.sin_family = AF_INET;
  destination_.sin_port = ::htons(port);
  destination_.sin_addr.s_addr = ::inet_addr(host.c_str());
}

Plotter::~Plotter() { ::close(socket_); }

void Plotter::plot(const nlohmann::json & json)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto data = json.dump();
  ::sendto(
    socket_, data.c_str(), data.length(), 0, reinterpret_cast<sockaddr *>(&destination_),
    sizeof(destination_));
}

}  // namespace tools