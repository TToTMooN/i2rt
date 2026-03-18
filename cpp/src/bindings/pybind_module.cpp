#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <stdexcept>

#include "i2rt_rt/diagnostics.hpp"
#include "i2rt_rt/dm_frame_codec.hpp"
#include "i2rt_rt/model_provider.hpp"
#include "i2rt_rt/runtime.hpp"
#include "i2rt_rt/simulated_transport.hpp"
#include "i2rt_rt/socketcan_transport.hpp"
#include "i2rt_rt/types.hpp"
#include "i2rt_rt/version.hpp"

#ifdef I2RT_HAS_MUJOCO
#include "i2rt_rt/mujoco_model_provider.hpp"
#include "i2rt_rt/mujoco_sim_responder.hpp"
#include "i2rt_rt/sim_backend.hpp"
#endif

namespace nb = nanobind;
using namespace nb::literals;
using namespace i2rt_rt;

// Helper: numpy array -> std::array<double, kMaxJoints>
template <size_t N>
static void copy_array_from_numpy(
    std::array<double, N>& dst,
    nb::ndarray<nb::numpy, const double, nb::ndim<1>> src,
    uint32_t n) {
  auto view = src.view();
  for (uint32_t i = 0; i < n && i < N; ++i) {
    dst[i] = view(i);
  }
}

NB_MODULE(i2rt_rt, m) {
  m.doc() = "i2rt C++ real-time runtime extension";

  m.def("version", []() -> std::string {
    return std::string(i2rt_rt::version());
  }, "Return the i2rt_rt native extension version.");

  // --- Enums ---
  nb::enum_<ControlMode>(m, "ControlMode")
    .value("ZERO_TORQUE", ControlMode::kZeroTorque)
    .value("GRAVITY_COMP", ControlMode::kGravityComp)
    .value("JOINT_HOLD", ControlMode::kJointHold)
    .value("JOINT_IMPEDANCE", ControlMode::kJointImpedance)
    .value("MIT_PASSTHROUGH", ControlMode::kMitPassthrough);

  nb::enum_<MotorType>(m, "MotorType")
    .value("DM4310", MotorType::kDM4310)
    .value("DM4310V", MotorType::kDM4310V)
    .value("DM4340", MotorType::kDM4340)
    .value("DM6248", MotorType::kDM6248)
    .value("DM3507", MotorType::kDM3507)
    .value("DM8009", MotorType::kDM8009);

  // --- JointState ---
  nb::class_<JointState>(m, "JointState")
    .def(nb::init<>())
    .def_ro("seq", &JointState::seq)
    .def_ro("monotonic_time_sec", &JointState::monotonic_time_sec)
    .def_ro("n_joints", &JointState::n_joints)
    .def("get_q", [](const JointState& s) {
      return std::vector<double>(s.q.begin(), s.q.begin() + s.n_joints);
    })
    .def("get_dq", [](const JointState& s) {
      return std::vector<double>(s.dq.begin(), s.dq.begin() + s.n_joints);
    })
    .def("get_tau_meas", [](const JointState& s) {
      return std::vector<double>(s.tau_meas.begin(), s.tau_meas.begin() + s.n_joints);
    })
    .def("get_temp_mos", [](const JointState& s) {
      return std::vector<double>(s.temp_mos.begin(), s.temp_mos.begin() + s.n_joints);
    })
    .def("get_temp_rotor", [](const JointState& s) {
      return std::vector<double>(s.temp_rotor.begin(), s.temp_rotor.begin() + s.n_joints);
    });

  // --- DiagnosticsSnapshot ---
  nb::class_<DiagnosticsSnapshot>(m, "DiagnosticsSnapshot")
    .def_ro("loop_count", &DiagnosticsSnapshot::loop_count)
    .def_ro("command_count", &DiagnosticsSnapshot::command_count)
    .def_ro("state_count", &DiagnosticsSnapshot::state_count)
    .def_ro("timeout_count", &DiagnosticsSnapshot::timeout_count)
    .def_ro("overrun_count", &DiagnosticsSnapshot::overrun_count)
    .def_ro("stale_cmd_count", &DiagnosticsSnapshot::stale_cmd_count)
    .def_ro("last_loop_ms", &DiagnosticsSnapshot::last_loop_ms)
    .def_ro("max_loop_ms", &DiagnosticsSnapshot::max_loop_ms)
    .def_ro("mean_loop_ms", &DiagnosticsSnapshot::mean_loop_ms);

  // --- RuntimeConfig ---
  nb::class_<RuntimeConfig>(m, "RuntimeConfig")
    .def(nb::init<>())
    .def_rw("servo_hz", &RuntimeConfig::servo_hz)
    .def_rw("gravity_enabled", &RuntimeConfig::gravity_enabled)
    .def_rw("gravity_scale", &RuntimeConfig::gravity_scale)
    .def_rw("torque_clip", &RuntimeConfig::torque_clip)
    .def_rw("enforce_joint_limits", &RuntimeConfig::enforce_joint_limits)
    .def_rw("enable_thermal_checks", &RuntimeConfig::enable_thermal_checks)
    .def_rw("stale_command_timeout_s", &RuntimeConfig::stale_command_timeout_s);

  // --- MotorDescriptor ---
  nb::class_<MotorDescriptor>(m, "MotorDescriptor")
    .def(nb::init<>())
    .def_rw("can_id", &MotorDescriptor::can_id)
    .def_rw("type", &MotorDescriptor::type)
    .def_rw("offset", &MotorDescriptor::offset)
    .def_rw("direction", &MotorDescriptor::direction);

  // --- Runtime factory ---
  // Runtime is non-copyable/non-movable, so we use a static factory method.
  nb::class_<Runtime>(m, "Runtime")
    .def("__init__", [](Runtime* self,
        const std::string& channel,
        std::vector<MotorDescriptor> motors,
        RuntimeConfig config,
        std::vector<std::vector<double>> joint_limits,
        const std::string& model_xml_path) {

      // Create transport.
      std::unique_ptr<Transport> transport;
      if (channel == "sim" || channel == "simulated") {
        auto n = static_cast<uint32_t>(motors.size());

#ifdef I2RT_HAS_MUJOCO
        if (!model_xml_path.empty()) {
          // MuJoCo-backed sim: full robot physics in-process.
          std::vector<uint8_t> can_ids;
          std::vector<MotorType> motor_types;
          std::vector<TransmissionParams> transmission;
          for (auto& m : motors) {
            can_ids.push_back(m.can_id);
            motor_types.push_back(m.type);
            transmission.push_back({m.direction, m.offset});
          }
          auto responder = make_mujoco_responder(
              model_xml_path, can_ids, motor_types, transmission,
              config.servo_hz > 0 ? 1.0 / config.servo_hz : 0.004);
          transport = std::make_unique<SimulatedTransport>(responder);
        } else
#endif
        {
          // Simple echo sim (no physics).
          std::vector<MotorType> motor_types;
          for (auto& m : motors) motor_types.push_back(m.type);
          auto positions = std::make_shared<std::vector<double>>(n, 0.0);
          auto responder = [n, positions, motor_types](const CanFrame& cmd) -> std::vector<CanFrame> {
            uint8_t idx = cmd.id - 1;
            if (idx >= n) return {};
            auto c = get_motor_constants(motor_types[idx]);
            CanFrame fb;
            fb.id = cmd.id + 16;
            fb.dlc = 8;
            bool is_special = true;
            for (int i = 0; i < 7; ++i)
              if (cmd.data[i] != 0xFF) { is_special = false; break; }
            double pos = (*positions)[idx];
            if (!is_special) {
              uint32_t p_u = (uint32_t(cmd.data[0]) << 8) | cmd.data[1];
              double cmd_pos = uint_to_float(p_u, c.pos_min, c.pos_max, 16);
              pos += 0.1 * (cmd_pos - pos);
              (*positions)[idx] = pos;
            }
            uint32_t p_int = float_to_uint(pos, c.pos_min, c.pos_max, 16);
            uint32_t v_int = float_to_uint(0.0, c.vel_min, c.vel_max, 12);
            uint32_t t_int = float_to_uint(0.0, c.torque_min, c.torque_max, 12);
            fb.data[0] = 0x10;
            fb.data[1] = (p_int >> 8) & 0xFF;
            fb.data[2] = p_int & 0xFF;
            fb.data[3] = (v_int >> 4) & 0xFF;
            fb.data[4] = ((v_int & 0xF) << 4) | (t_int >> 8);
            fb.data[5] = t_int & 0xFF;
            fb.data[6] = 25;
            fb.data[7] = 30;
            return {fb};
          };
          transport = std::make_unique<SimulatedTransport>(responder);
        }
      } else {
        transport = std::make_unique<SocketCanTransport>(channel);
      }

      // Create model provider.
      std::unique_ptr<ModelProvider> model;
      if (!model_xml_path.empty()) {
#ifdef I2RT_HAS_MUJOCO
        model = std::make_unique<MujocoModelProvider>(model_xml_path);
#else
        throw std::runtime_error("i2rt_rt was built without MuJoCo support");
#endif
      } else {
        model = std::make_unique<NullModelProvider>(static_cast<uint32_t>(motors.size()));
      }

      RuntimeInitConfig init_cfg;
      init_cfg.motors = std::move(motors);
      init_cfg.config = config;
      for (auto& lim : joint_limits) {
        if (lim.size() >= 2) {
          init_cfg.joint_limits.push_back({lim[0], lim[1]});
        }
      }

      new (self) Runtime(std::move(transport), std::move(model), std::move(init_cfg));
    },
    "channel"_a, "motors"_a, "config"_a = RuntimeConfig(),
    "joint_limits"_a = std::vector<std::vector<double>>(),
    "model_xml_path"_a = std::string(""))
    .def("start", &Runtime::start)
    .def("stop", &Runtime::stop)
    .def("is_running", &Runtime::is_running)
    .def("n_joints", &Runtime::n_joints)
    .def("get_state", &Runtime::get_state)
    .def("get_diagnostics", &Runtime::get_diagnostics)
    .def("set_config", &Runtime::set_config)
    .def("set_command", [](Runtime& rt,
        ControlMode mode,
        nb::ndarray<nb::numpy, const double, nb::ndim<1>> q_des,
        nb::ndarray<nb::numpy, const double, nb::ndim<1>> dq_des,
        nb::ndarray<nb::numpy, const double, nb::ndim<1>> tau_ff,
        nb::ndarray<nb::numpy, const double, nb::ndim<1>> kp,
        nb::ndarray<nb::numpy, const double, nb::ndim<1>> kd,
        uint64_t seq) {
      JointCommand cmd{};
      cmd.mode = mode;
      cmd.seq = seq;
      cmd.n_joints = rt.n_joints();
      copy_array_from_numpy(cmd.q_des, q_des, rt.n_joints());
      copy_array_from_numpy(cmd.dq_des, dq_des, rt.n_joints());
      copy_array_from_numpy(cmd.tau_ff, tau_ff, rt.n_joints());
      copy_array_from_numpy(cmd.kp, kp, rt.n_joints());
      copy_array_from_numpy(cmd.kd, kd, rt.n_joints());
      rt.set_command(cmd);
    }, "mode"_a, "q_des"_a, "dq_des"_a, "tau_ff"_a, "kp"_a, "kd"_a, "seq"_a = 0);

  // --- MujocoModelProvider (standalone, for testing) ---
#ifdef I2RT_HAS_MUJOCO
  nb::class_<MujocoModelProvider>(m, "MujocoModelProvider")
    .def(nb::init<const std::string&>(), "xml_path"_a)
    .def("n_joints", &MujocoModelProvider::n_joints)
    .def("gravity", [](MujocoModelProvider& mp,
        nb::ndarray<nb::numpy, const double, nb::ndim<1>> q) {
      uint32_t nq = mp.n_joints();
      std::vector<double> g_out(nq, 0.0);
      auto q_view = q.view();
      std::vector<double> q_vec(nq);
      for (uint32_t i = 0; i < nq && i < q.shape(0); ++i) {
        q_vec[i] = q_view(i);
      }
      mp.gravity(std::span<const double>(q_vec), std::span<double>(g_out));
      return g_out;  // nanobind converts vector<double> to Python list
    }, "q"_a);

  m.def("has_mujoco", []() { return true; });
#else
  m.def("has_mujoco", []() { return false; });
#endif
}
