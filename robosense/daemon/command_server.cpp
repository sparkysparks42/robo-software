// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "daemon/command_server.hpp"

#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <vector>

#include "core/log.hpp"

namespace robosense {
namespace {

sockaddr_un make_addr(const std::string& path) {
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  if (path.size() >= sizeof(addr.sun_path)) {
    throw std::runtime_error("socket path too long: " + path);
  }
  std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
  return addr;
}

std::string frame(const msgpack::Value& v) {
  std::string body = msgpack::encode(v);
  const auto n = static_cast<uint32_t>(body.size());
  std::string out{static_cast<char>(n >> 24), static_cast<char>(n >> 16), static_cast<char>(n >> 8),
                  static_cast<char>(n)};
  return out + body;
}

bool write_all(int fd, const std::string& data) {
  size_t off = 0;
  while (off < data.size()) {
    const ssize_t n = ::send(fd, data.data() + off, data.size() - off, MSG_NOSIGNAL);
    if (n < 0 && errno == EINTR) {
      continue;
    }
    if (n <= 0) {
      return false;
    }
    off += static_cast<size_t>(n);
  }
  return true;
}

struct Client {
  UniqueFd fd;
  std::string buf;
};

// Pops one complete framed message off `buf`. Returns false when more bytes are needed;
// throws when the length is out of bounds (the connection is then dropped).
bool take_message(std::string& buf, std::string& body) {
  if (buf.size() < 4) {
    return false;
  }
  const uint32_t n = (static_cast<uint32_t>(static_cast<uint8_t>(buf[0])) << 24) |
                     (static_cast<uint32_t>(static_cast<uint8_t>(buf[1])) << 16) |
                     (static_cast<uint32_t>(static_cast<uint8_t>(buf[2])) << 8) |
                     static_cast<uint32_t>(static_cast<uint8_t>(buf[3]));
  if (n > kMaxMessageBytes) {
    throw std::runtime_error("message too large");
  }
  if (buf.size() < 4 + n) {
    return false;
  }
  body = buf.substr(4, n);
  buf.erase(0, 4 + n);
  return true;
}

}  // namespace

std::string default_socket_path() {
  if (const char* p = std::getenv("ROBOSENSE_SOCKET"); p != nullptr && *p != '\0') {
    return p;
  }
  if (const char* x = std::getenv("XDG_RUNTIME_DIR"); x != nullptr && *x != '\0') {
    return std::string(x) + "/robosense.sock";
  }
  return "/run/robosense/cmd.sock";
}

CommandServer::CommandServer(std::string path, Handler handler)
    : path_(std::move(path)), handler_(std::move(handler)), wake_(::eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK)) {}

CommandServer::~CommandServer() { stop(); }

void CommandServer::start() {
  const sockaddr_un addr = make_addr(path_);
  listen_ = UniqueFd(::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0));
  if (!listen_) {
    throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
  }
  ::unlink(path_.c_str());  // a stale socket from a previous run
  const mode_t old = ::umask(0077);
  const int rc = ::bind(listen_.get(), reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
  ::umask(old);
  if (rc != 0 || ::listen(listen_.get(), 8) != 0) {
    throw std::runtime_error("bind " + path_ + ": " + std::strerror(errno));
  }
  running_ = true;
  thread_ = std::thread([this] { loop(); });
  RS_INFO("command socket %s", path_.c_str());
}

void CommandServer::stop() {
  if (!running_.exchange(false)) {
    return;
  }
  const uint64_t one = 1;
  [[maybe_unused]] auto r = ::write(wake_.get(), &one, sizeof(one));
  if (thread_.joinable()) {
    thread_.join();
  }
  ::unlink(path_.c_str());
}

void CommandServer::loop() {
  std::vector<Client> clients;
  std::vector<pollfd> pfds;
  while (running_) {
    pfds.clear();
    pfds.push_back({wake_.get(), POLLIN, 0});
    pfds.push_back({listen_.get(), POLLIN, 0});
    for (const auto& c : clients) {
      pfds.push_back({c.fd.get(), POLLIN, 0});
    }
    if (::poll(pfds.data(), pfds.size(), -1) < 0) {
      if (errno == EINTR) {
        continue;
      }
      RS_ERROR("command poll: %s", std::strerror(errno));
      return;
    }
    if (pfds[0].revents != 0) {
      continue;  // stop() woke us; the loop condition decides
    }
    if ((pfds[1].revents & POLLIN) != 0) {
      UniqueFd fd(::accept4(listen_.get(), nullptr, nullptr, SOCK_CLOEXEC));
      if (fd) {
        clients.push_back(Client{std::move(fd), {}});
      }
    }
    // Walk the client pfds (offset 2) against the clients that existed when poll() was set up.
    std::vector<bool> drop(clients.size(), false);
    for (size_t i = 0; i + 2 < pfds.size(); ++i) {
      if (pfds[i + 2].revents == 0) {
        continue;
      }
      Client& c = clients[i];
      char tmp[4096];
      const ssize_t n = ::recv(c.fd.get(), tmp, sizeof(tmp), 0);
      if (n <= 0) {
        drop[i] = true;
        continue;
      }
      c.buf.append(tmp, static_cast<size_t>(n));
      try {
        std::string body;
        while (take_message(c.buf, body)) {
          msgpack::Value reply;
          const msgpack::Value* id = nullptr;
          msgpack::Value req;
          try {
            req = msgpack::decode(body);
            id = req.get("id");
            reply = handler_(req);
          } catch (const msgpack::DecodeError& err) {
            reply = msgpack::Map{{"ok", false}, {"error", std::string("bad request: ") + err.what()}};
          }
          if (id != nullptr) {
            if (auto* m = std::get_if<msgpack::Map>(&reply.v)) {
              m->push_back({"id", *id});
            }
          }
          if (!write_all(c.fd.get(), frame(reply))) {
            drop[i] = true;
            break;
          }
        }
      } catch (const std::exception& err) {
        RS_WARN("command client dropped: %s", err.what());
        drop[i] = true;
      }
    }
    for (size_t i = drop.size(); i-- > 0;) {
      if (drop[i]) {
        clients.erase(clients.begin() + static_cast<std::ptrdiff_t>(i));
      }
    }
  }
}

msgpack::Value command_call(const std::string& path, const msgpack::Value& request) {
  const sockaddr_un addr = make_addr(path);
  UniqueFd fd(::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0));
  if (!fd || ::connect(fd.get(), reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
    throw std::runtime_error("connect " + path + ": " + std::strerror(errno));
  }
  timeval tv{5, 0};
  ::setsockopt(fd.get(), SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  if (!write_all(fd.get(), frame(request))) {
    throw std::runtime_error("send failed");
  }
  std::string buf;
  std::string body;
  char tmp[4096];
  while (!take_message(buf, body)) {
    const ssize_t n = ::recv(fd.get(), tmp, sizeof(tmp), 0);
    if (n <= 0) {
      throw std::runtime_error("no reply from " + path);
    }
    buf.append(tmp, static_cast<size_t>(n));
  }
  return msgpack::decode(body);
}

}  // namespace robosense
