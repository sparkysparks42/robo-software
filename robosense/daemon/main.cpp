// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// robosense: native sensor daemon.
//
//   robosense [--config PATH]                            run the daemon (default <repo>/local/robosense.toml)
//   robosense --stats [--reset] [--socket PATH]          print per-sensor rate and jitter
//   robosense --check-config PATH                        parse a config and exit
#include <csignal>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "core/config.hpp"
#include "core/cpu_placement.hpp"
#include "core/log.hpp"
#include "daemon/command_server.hpp"
#include "daemon/daemon.hpp"
#include "drivers/i2c_bus.hpp"

namespace {

// The robot's private settings in the repo's local/ folder: this binary is <repo>/robosense/build/robosense.
std::string default_config_path() {
  std::error_code ec;
  const std::filesystem::path exe = std::filesystem::read_symlink("/proc/self/exe", ec);
  if (ec) {
    return "local/robosense.toml";
  }
  return (exe.parent_path().parent_path().parent_path() / "local" / "robosense.toml").string();
}

void usage() {
  (void)std::fputs(
      "usage: robosense [--config PATH] [--log-level debug|info|warn|error]\n"
      "       robosense --stats [--reset] [--socket PATH]\n"
      "       robosense --check-config PATH\n",
      stderr);
}

int print_stats(const std::string& socket, bool reset) {
  using robosense::msgpack::Map;
  using robosense::msgpack::Value;
  const Value reply = robosense::command_call(socket, Map{{"cmd", "stats"}, {"reset", reset}});
  const Value* ok = reply.get("ok");
  if (ok == nullptr || !ok->as_bool().value_or(false)) {
    const Value* e = reply.get("error");
    (void)std::fprintf(stderr, "stats failed: %s\n", e != nullptr ? e->as_string().value_or("?").c_str() : "?");
    return 1;
  }
  std::printf("%-14s %9s %9s %8s %8s %10s %10s %10s %10s %10s\n", "stream", "conf_hz", "got_hz", "runs",
              "overrun", "late_p50us", "late_p99us", "late_maxus", "dur_p50us", "dur_p99us");
  const auto* tasks = std::get_if<robosense::msgpack::Array>(&reply.get("tasks")->v);
  for (const auto& t : *tasks) {
    auto num = [&t](const char* k) { return t.get(k)->as_number().value_or(0.0); };
    if (num("configured_hz") == 0.0 && num("runs") == 0.0) {
      continue;  // disabled, or the interrupt-driven IMU (reported below)
    }
    std::printf("%-14s %9.2f %9.2f %8.0f %8.0f %10.1f %10.1f %10.1f %10.1f %10.1f\n",
                t.get("name")->as_string().value_or("?").c_str(), num("configured_hz"), num("achieved_hz"),
                num("runs"), num("overruns"), num("late_p50_us"), num("late_p99_us"), num("late_max_us"),
                num("dur_p50_us"), num("dur_p99_us"));
  }
  if (!tasks->empty()) {
    std::printf("window %.1f s\n", tasks->front().get("window_sec")->as_number().value_or(0.0));
  }
  if (const Value* imu = reply.get("imu"); imu != nullptr && !imu->is_nil()) {
    auto num = [imu](const char* k) { return imu->get(k)->as_number().value_or(0.0); };
    std::printf(
        "imu (%s): %.2f of %.2f Hz, samples %.0f, edges %.0f, coalesced %.0f, not_ready %.0f, gaps>=2x %.0f\n"
        "  interval p50/p99/max %.0f/%.0f/%.0f us, edge->read p50/p99/max %.0f/%.0f/%.0f us, "
        "read p50/p99/max %.0f/%.0f/%.0f us, bias %s, window %.1f s\n",
        imu->get("mode")->as_string().value_or("?").c_str(), num("achieved_hz"), num("configured_hz"),
        num("samples"), num("edges"), num("coalesced"), num("not_ready"), num("gaps_ge_2x"),
        num("interval_p50_us"), num("interval_p99_us"), num("interval_max_us"), num("latency_p50_us"),
        num("latency_p99_us"), num("latency_max_us"), num("read_p50_us"), num("read_p99_us"),
        num("read_max_us"), imu->get("bias_converged")->as_bool().value_or(false) ? "converged" : "calibrating",
        num("window_sec"));
  }
  if (const Value* cam = reply.get("camera"); cam != nullptr && !cam->is_nil()) {
    auto num = [cam](const char* k) { return cam->get(k)->as_number().value_or(0.0); };
    std::printf(
        "camera (%s): %.2f of %.2f fps, frames %.0f, dropped %.0f\n"
        "  interval p50/p99/max %.0f/%.0f/%.0f us, exposure start->ring p50/p99/max %.0f/%.0f/%.0f us, "
        "copy p50/p99 %.0f/%.0f us\n",
        cam->get("backend")->as_string().value_or("?").c_str(), num("achieved_fps"), num("configured_fps"),
        num("frames"), num("dropped"), num("interval_p50_us"), num("interval_p99_us"), num("interval_max_us"),
        num("latency_p50_us"), num("latency_p99_us"), num("latency_max_us"), num("copy_p50_us"),
        num("copy_p99_us"));
  }
  if (const Value* da = reply.get("distance_array"); da != nullptr && !da->is_nil()) {
    auto num = [da](const char* k) { return da->get(k)->as_number().value_or(0.0); };
    std::printf(
        "distance_array: %.2f of %.0f Hz, frames %.0f (%.0f B), empty checks %.0f, gaps>=2x %.0f, recoveries %.0f\n"
        "  interval p50/p99/max %.0f/%.0f/%.0f us, read mean/max %.0f/%.0f us, check mean/max %.0f/%.0f us\n",
        num("achieved_hz"), num("configured_hz"), num("frames"), num("frame_bytes"), num("checks"),
        num("gaps_ge_2x"), num("recoveries"), num("interval_p50_us"), num("interval_p99_us"),
        num("interval_max_us"), num("read_mean_us"), num("read_max_us"), num("check_mean_us"),
        num("check_max_us"));
  }
  if (const Value* px = reply.get("proximity"); px != nullptr && !px->is_nil()) {
    for (const auto& e : std::get<Map>(px->v)) {
      const Value& sd = e.value;
      auto num = [&sd](const char* k) { return sd.get(k)->as_number().value_or(0.0); };
      std::printf("proximity %-5s %s: readings %.0f, not ready %.0f, errors %.0f, recoveries %.0f, "
                  "read mean/p99/max %.0f/%.0f/%.0f us\n",
                  e.key.c_str(), sd.get("running")->as_bool().value_or(false) ? "up  " : "down", num("readings"),
                  num("not_ready"), num("errors"), num("recoveries"), num("read_mean_us"), num("read_p99_us"),
                  num("read_max_us"));
    }
  }
  if (const Value* errs = reply.get("errors")) {
    std::printf("read errors:");
    for (const auto& e : std::get<Map>(errs->v)) {
      std::printf(" %s=%lld", e.key.c_str(), static_cast<long long>(e.value.as_int().value_or(0)));
    }
    std::printf("\n");
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  std::string config_path = default_config_path();
  std::string socket;
  bool stats = false;
  bool reset = false;
  bool check_only = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        usage();
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--config") {
      config_path = next();
    } else if (a == "--check-config") {
      config_path = next();
      check_only = true;
    } else if (a == "--stats") {
      stats = true;
    } else if (a == "--reset") {
      reset = true;
    } else if (a == "--socket") {
      socket = next();
    } else if (a == "--log-level") {
      const std::string l = next();
      using robosense::log::Level;
      robosense::log::threshold() = l == "debug" ? Level::kDebug
                                    : l == "warn"  ? Level::kWarn
                                    : l == "error" ? Level::kError
                                                   : Level::kInfo;
    } else {
      usage();
      return 2;
    }
  }

  try {
    if (stats) {
      return print_stats(socket.empty() ? robosense::default_socket_path() : socket, reset);
    }
    robosense::Config cfg = robosense::load_config_file(config_path);
    if (check_only) {
      std::printf("%s: ok\n", config_path.c_str());
      return 0;
    }
    if (socket.empty()) {
      socket = cfg.daemon.socket_path.empty() ? robosense::default_socket_path() : cfg.daemon.socket_path;
    }

    // Block the stop signals in every thread; main waits for them synchronously below.
    sigset_t sigs;
    sigemptyset(&sigs);
    sigaddset(&sigs, SIGINT);
    sigaddset(&sigs, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &sigs, nullptr);

    RS_INFO("robosense starting: config %s, schema %u", config_path.c_str(), robosense::shm::kSchemaVersion);
    robosense::LinuxCpuPlacement cpu;
    // Threads inherit this; the bus thread then moves itself to its own core.
    cpu.place_current_thread("robosense", cfg.daemon.other_cpus, 0);

    auto bus = std::make_unique<robosense::LinuxI2cBus>(cfg.daemon.i2c_bus);
    robosense::Daemon daemon(cfg, std::move(bus), cpu);
    daemon.start();
    robosense::CommandServer server(socket, [&daemon](const robosense::msgpack::Value& req) {
      return daemon.handle(req);
    });
    server.start();

    int sig = 0;
    sigwait(&sigs, &sig);
    RS_INFO("robosense stopping on signal %d", sig);
    server.stop();
    daemon.stop();
    return 0;
  } catch (const std::exception& err) {
    RS_ERROR("%s", err.what());
    return 1;
  }
}
