// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Unix-domain command socket. Each message is a 4-byte big-endian length then a msgpack map;
// every request gets exactly one reply map, with the request's "id" echoed back.
#pragma once

#include <atomic>
#include <functional>
#include <string>
#include <thread>

#include "core/msgpack.hpp"
#include "core/unique_fd.hpp"

namespace robosense {

inline constexpr uint32_t kMaxMessageBytes = 1U << 16;

// $ROBOSENSE_SOCKET, else $XDG_RUNTIME_DIR/robosense.sock, else /run/robosense/cmd.sock.
std::string default_socket_path();

class CommandServer {
 public:
  using Handler = std::function<msgpack::Value(const msgpack::Value&)>;

  CommandServer(std::string path, Handler handler);
  ~CommandServer();
  CommandServer(const CommandServer&) = delete;
  CommandServer& operator=(const CommandServer&) = delete;

  void start();
  void stop();
  [[nodiscard]] const std::string& path() const { return path_; }

 private:
  void loop();

  std::string path_;
  Handler handler_;
  UniqueFd listen_;
  UniqueFd wake_;
  std::thread thread_;
  std::atomic<bool> running_{false};
};

// Client side, used by `robosense --stats`. Throws std::runtime_error on any failure.
msgpack::Value command_call(const std::string& path, const msgpack::Value& request);

}  // namespace robosense
