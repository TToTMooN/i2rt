/// dm_sim_server — standalone DM motor simulator on vcan.
///
/// Usage:
///   dm_sim_server --channel vcan0 --motors 7
///   dm_sim_server --channel vcan0 --mujoco-xml /path/to/yam.xml --directions 1,1,1,1,1,1
///
/// Without --mujoco-xml: uses simple per-motor dynamics (Phase 1).
/// With --mujoco-xml:    uses MuJoCo full-robot simulation (Phase 2).

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <csignal>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "i2rt_rt/sim_backend.hpp"
#include "i2rt_rt/socketcan_transport.hpp"
#include "i2rt_rt/types.hpp"

using namespace i2rt_rt;

static std::atomic<bool> g_running{true};

static void signal_handler(int) {
  g_running = false;
}

static void print_usage(const char* prog) {
  std::printf("Usage: %s [OPTIONS]\n\n", prog);
  std::printf("Simple motor sim (Phase 1):\n");
  std::printf("  --channel IFACE       CAN interface (default: vcan0)\n");
  std::printf("  --motors N            Number of motors (default: 7)\n");
  std::printf("  --motor-type TYPE     DM4310|DM4340|DM6248|DM3507 (default: DM4310)\n");
  std::printf("  --sim-hz FREQ         Simulation frequency (default: 1000)\n");
  std::printf("\nMuJoCo sim (Phase 2):\n");
  std::printf("  --mujoco-xml PATH     MJCF XML path (enables MuJoCo backend)\n");
  std::printf("  --motor-types T1,T2   Comma-separated motor types per joint\n");
  std::printf("  --directions D1,D2    Comma-separated directions (+1/-1) per joint\n");
  std::printf("  --offsets O1,O2       Comma-separated position offsets per joint\n");
  std::printf("  --substeps N          MuJoCo substeps per servo step (default: 4)\n");
  std::printf("\n  -h, --help            Show this help\n");
}

static MotorType parse_motor_type(const std::string& s) {
  if (s == "DM4310") return MotorType::kDM4310;
  if (s == "DM4340") return MotorType::kDM4340;
  if (s == "DM6248") return MotorType::kDM6248;
  if (s == "DM3507") return MotorType::kDM3507;
  if (s == "DM8009") return MotorType::kDM8009;
  std::fprintf(stderr, "Unknown motor type: %s\n", s.c_str());
  std::exit(1);
}

static std::vector<std::string> split_csv(const std::string& s) {
  std::vector<std::string> result;
  std::istringstream ss(s);
  std::string token;
  while (std::getline(ss, token, ',')) {
    result.push_back(token);
  }
  return result;
}

int main(int argc, char* argv[]) {
  std::string channel = "vcan0";
  int n_motors = 7;
  double sim_hz = 1000.0;
  MotorType default_motor_type = MotorType::kDM4310;

  // MuJoCo options.
  std::string mujoco_xml;
  std::string motor_types_csv;
  std::string directions_csv;
  std::string offsets_csv;
  int substeps = 4;

  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--channel") == 0 && i + 1 < argc) {
      channel = argv[++i];
    } else if (std::strcmp(argv[i], "--motors") == 0 && i + 1 < argc) {
      n_motors = std::atoi(argv[++i]);
    } else if (std::strcmp(argv[i], "--sim-hz") == 0 && i + 1 < argc) {
      sim_hz = std::atof(argv[++i]);
    } else if (std::strcmp(argv[i], "--motor-type") == 0 && i + 1 < argc) {
      default_motor_type = parse_motor_type(argv[++i]);
    } else if (std::strcmp(argv[i], "--mujoco-xml") == 0 && i + 1 < argc) {
      mujoco_xml = argv[++i];
    } else if (std::strcmp(argv[i], "--motor-types") == 0 && i + 1 < argc) {
      motor_types_csv = argv[++i];
    } else if (std::strcmp(argv[i], "--directions") == 0 && i + 1 < argc) {
      directions_csv = argv[++i];
    } else if (std::strcmp(argv[i], "--offsets") == 0 && i + 1 < argc) {
      offsets_csv = argv[++i];
    } else if (std::strcmp(argv[i], "--substeps") == 0 && i + 1 < argc) {
      substeps = std::atoi(argv[++i]);
    } else if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
      print_usage(argv[0]);
      return 0;
    } else {
      std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
      print_usage(argv[0]);
      return 1;
    }
  }

  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);

  // Build CAN ID and motor type lists.
  std::vector<uint8_t> can_ids;
  std::vector<MotorType> types;

  if (!motor_types_csv.empty()) {
    auto parts = split_csv(motor_types_csv);
    n_motors = static_cast<int>(parts.size());
    for (auto& p : parts) types.push_back(parse_motor_type(p));
  } else {
    types.assign(n_motors, default_motor_type);
  }

  for (int i = 0; i < n_motors; ++i) {
    can_ids.push_back(static_cast<uint8_t>(i + 1));
  }

  // Create backend.
  std::unique_ptr<SimMotorBackend> backend;

  if (!mujoco_xml.empty()) {
    // MuJoCo backend.
    std::vector<TransmissionParams> transmission(n_motors);

    if (!directions_csv.empty()) {
      auto parts = split_csv(directions_csv);
      for (size_t i = 0; i < parts.size() && i < transmission.size(); ++i) {
        transmission[i].direction = std::atof(parts[i].c_str());
      }
    }

    if (!offsets_csv.empty()) {
      auto parts = split_csv(offsets_csv);
      for (size_t i = 0; i < parts.size() && i < transmission.size(); ++i) {
        transmission[i].offset = std::atof(parts[i].c_str());
      }
    }

    backend = std::make_unique<MujocoSimBackend>(
        mujoco_xml, can_ids, types, transmission, substeps);

    std::printf("dm_sim_server: MuJoCo backend, %d motors on %s @ %.0f Hz\n",
                n_motors, channel.c_str(), sim_hz);
    std::printf("  MJCF: %s\n", mujoco_xml.c_str());
    std::printf("  Substeps: %d\n", substeps);
  } else {
    // Simple backend.
    backend = std::make_unique<SimpleSimBackend>(can_ids, types);
    std::printf("dm_sim_server: simple backend, %d motors on %s @ %.0f Hz\n",
                n_motors, channel.c_str(), sim_hz);
  }

  // Open transport.
  SocketCanTransport transport(channel);
  auto result = transport.open();
  if (!result.ok()) {
    std::fprintf(stderr, "Failed to open %s: %s\n", channel.c_str(), result.detail.c_str());
    return 1;
  }

  std::printf("Press Ctrl+C to stop.\n");

  double dt = 1.0 / sim_hz;
  uint64_t frame_count = 0;
  auto last_report = std::chrono::steady_clock::now();

  while (g_running) {
    // Process all available CAN frames.
    while (true) {
      auto frame = transport.receive(0.0005);
      if (!frame.has_value()) break;

      uint32_t can_id_recv = frame->id;

      for (uint32_t i = 0; i < backend->n_motors(); ++i) {
        if (backend->can_id(i) == can_id_recv) {
          uint8_t response[8] = {};
          uint16_t response_id = 0;
          if (backend->process_command(i, frame->data.data(), frame->dlc,
                                       response, response_id)) {
            CanFrame resp;
            resp.id = response_id;
            resp.dlc = 8;
            std::memcpy(resp.data.data(), response, 8);
            transport.send(resp);
            ++frame_count;
          }
          break;
        }
      }
    }

    // Step simulation.
    backend->step(dt);

    // Periodic report.
    auto now = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(now - last_report).count();
    if (elapsed >= 10.0) {
      std::printf("[dm_sim_server] %lu frames in %.1fs (%.1f/s)\n",
                  frame_count, elapsed, frame_count / elapsed);
      frame_count = 0;
      last_report = now;
    }

    std::this_thread::sleep_for(std::chrono::duration<double>(dt * 0.8));
  }

  std::printf("\ndm_sim_server: shutting down.\n");
  transport.close();
  return 0;
}
