# Questions for Lingfeng

These are questions/decisions that need your input. I'm continuing work with my best guesses in the meantime — flag anything you disagree with.

---

## Build & Tooling

### Q1: nanobind vs pybind11?
I recommend **nanobind** (faster compile, smaller binary, same author as pybind11). See `plan_evaluation_and_improvements.md` for full comparison. **Proceeding with nanobind unless you say otherwise.**

> **Decision: Proceed with nanobind.**
> Rationale: Faster compile times and smaller binaries matter here (we'll expose a non-trivial API). No strong dependency on pybind11-specific ecosystem. Modern and sufficient for our use case.

### Q2: C++ standard — C++20 or C++23?
- C++20: `std::jthread`, `std::span`, concepts, coroutines — widely supported.
- C++23: `std::expected`, `std::print` — GCC 13+ / Clang 17+ required.
- **Proceeding with C++20** as the safer choice. Can use `tl::expected` as a polyfill.

> **Decision: Proceed with C++20.**
> Rationale: Better compatibility across robotics machines (GCC/Clang versions in the wild). Avoid unnecessary toolchain constraints. Use polyfills (e.g., `tl::expected`) if needed.

### Q3: Test framework — Catch2 or Google Test?
I'm going with **Catch2 v3** (single header, better assertions). Let me know if you prefer gtest.

> **Decision: Proceed with Catch2 v3.**
> Rationale: Lightweight and faster to iterate. Easier for rapid development during architecture evolution. We can switch later if test complexity grows significantly.

---

## Architecture

### Q4: Triple-buffer vs mutex for command/state mailbox?
Plan says "lock-free or double-buffered." I'm implementing a **triple-buffer** (single-producer single-consumer, zero contention). More complex but guaranteed no RT thread blocking. OK?

> **Decision: Proceed with triple-buffer (SPSC).**
> Requirements:
> - No blocking in RT thread (hard requirement)
> - Explicit single-producer / single-consumer assumptions
> - "Latest value wins" semantics (no queues)
> - No heap allocation in RT path
> - Please document memory ordering assumptions clearly.

### Q5: In-process simulated transport — worth doing early?
I want to add a `SimulatedTransport` (same `Transport` interface, DM motor model in-process) alongside vcan. This lets us test the full runtime without Linux vcan setup. Good idea or over-engineering?

> **Decision: Yes — implement a minimal SimulatedTransport early.**
> Constraints:
> - Same `Transport` interface as real hardware
> - Only basic motor state evolution + timing
> - No complex physics / thermal / contact in Phase 1
> - This is valuable for fast iteration and debugging without CAN setup.

### Q6: Should the C++ runtime own the CAN socket directly or go through python-can?
The plan assumes C++ owns SocketCAN directly (bypassing python-can). This is correct for RT but means we lose python-can's PCAN/Windows support. Is that acceptable? YAM only runs on Linux with socketcan anyway?

> **Decision: C++ runtime should own SocketCAN directly.**
> Rationale: Deterministic timing. Removes Python from RT path. Cleaner architecture long-term. We accept losing python-can portability. Target is Linux robotics systems.
>
> Transport abstraction should still exist: `SocketCanTransport`, `SimulatedTransport`, (later) other native transports if needed.

---

## Motor Protocol

### Q7: DM motor firmware versions — any variations to worry about?
The codec has multiple motor types (DM4310, DM4340, DM6248, DM3507, etc.) with different ranges. Are all YAM arms using the same firmware version? Any protocol differences between firmware versions?

> **Decision: Assume variation exists, but do not over-generalize in Phase 1.**
> Approach: Data-driven motor config (ranges, scaling). Clean extension points. Optimize for current YAM configuration first. Log assumptions in diagnostics.

### Q8: The `receive_mode` enum (p16, same, zero, plus_one) — is `p16` the only mode used by YAM?
I see `p16` hardcoded in `get_yam_robot`. Can I assume `p16` for the C++ runtime and defer other modes?

> **Decision: Assume p16 only for Phase 1.** Keep it configurable internally, but do not generalize prematurely.

### Q9: Multi-turn wrap-around — the current Python code does `pos % position_range`. Should the C++ runtime track absolute position the same way, or is there a better approach with the DM motors?

> **Decision: Do not rely on simple modulo wrapping.**
> Implement:
> - Continuous unwrapped joint position
> - Incremental unwrap using previous state
> - Preserve raw wrapped values for diagnostics
> - External API should expose continuous joint state.

---

## Deployment

### Q10: Target platforms?
- Linux x86_64 only? Or also aarch64 (Jetson/RPi)?
- I'll set up CMake to handle both but want to know the priority.

> **Decision:** Priority: Linux x86_64, then Linux aarch64. No Windows/macOS requirements.

### Q11: PyPI distribution?
Will this be distributed as a wheel on PyPI (needs manylinux build) or installed from source only? Affects how we link MuJoCo.

> **Decision: Source install first, PyPI later.**
> - Phase 1: source install (`pip install .`)
> - Phase 2: add wheel support (manylinux)
> - Important: design the build so PyPI is possible later without major refactor.
>
> Extra effort for PyPI (non-trivial but manageable): manylinux builds (Docker + auditwheel), handling MuJoCo linkage, binary size, CI matrix (x86_64 + aarch64). Should be a dedicated later milestone.

### Q12: MuJoCo version pinning
Currently pinned to `mujoco==3.3.5`. The C++ side will link against MuJoCo C headers. Should I pin the C++ side to the same version, or use whatever is installed?

> **Decision: Pin C++ side to same version as Python (3.3.5).** Avoid ABI/API mismatch. Easier debugging. Fail fast if mismatch.

---

## Priority

### Q13: Which milestone is the highest priority deliverable?
The plan goes through Milestones 0-7. Is the goal to get a working C++ runtime replacing the Python loop (Milestone 4) ASAP? Or is the vcan simulator (Milestone 5) equally important for your workflow?

> **Decision: Highest priority = working C++ runtime replacing Python control loop.**
>
> **Tier 1 (must-have):** C++ codec, C++ transport, RT loop, Python compatibility layer, online parameter updates.
>
> **Tier 2:** Minimal simulated transport, vcan testing, parity tests.
>
> **Tier 3:** ROS2 integration, advanced simulation, multi-backend generalization.

---

## Additional Guidance from Lingfeng

### Control modes (Phase 1 scope)
Keep minimal: `disabled`, `zero_torque`, `gravity_comp`, `joint_hold`, `joint_impedance`, `mit_passthrough`. No Cartesian impedance yet.

### Online parameter updates
Must support runtime updates for: kp, kd, q_des, dq_des, tau_ff, gravity compensation enable/scale, watchdog timeout, torque limits. All updates = "latest value wins".

### Safety requirements
Include: command watchdog, torque clipping, stale command handling, explicit fault state, deterministic shutdown, safe mode transitions.

### Compatibility
Preserve current usage pattern:
```python
robot = get_yam_robot(...)
robot.command_joint_pos(...)
robot.update_kp_kd(...)
obs = robot.get_observations()
```
New backend should be a drop-in upgrade.

### Simulation strategy
Long-term we want two layers:
1. In-process simulated transport (fast dev/testing)
2. Protocol-level simulation (vcan / DM sim server)

Phase 1: implement (1), plan for (2).

---

## Summary of Decisions

| Choice | Decision |
|--------|----------|
| Binding library | nanobind |
| C++ standard | C++20 |
| Test framework | Catch2 v3 |
| Mailbox | Triple-buffer (SPSC) |
| CAN ownership | Direct C++ SocketCAN |
| Simulated transport | Yes, minimal early |
| Motor config | Data-driven, current YAM first |
| Receive mode | p16 (Phase 1) |
| Position tracking | Continuous unwrapped |
| Platforms | Linux x86_64 first, aarch64 secondary |
| Distribution | Source install first, PyPI later |
| MuJoCo | Pin to 3.3.5 |
| Priority | C++ runtime replacing Python loop |

---

*Last updated: 2026-03-17*
