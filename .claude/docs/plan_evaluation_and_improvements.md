# Plan Evaluation & Suggested Improvements

## Overall Assessment
The plan in `i2rt_cpp_runtime_plan.md` is solid and well-structured. The phased approach (codec → transport → runtime → bindings → sim) is the right order. Below are specific improvements.

---

## 1. nanobind vs pybind11

**Recommendation: Use nanobind instead of pybind11.**

| Aspect | pybind11 | nanobind |
|--------|----------|----------|
| Compile time | Slow (~30s+ for binding module) | ~3-5x faster |
| Binary size | Large (~1-2 MB overhead) | ~5-10x smaller |
| Runtime overhead | Higher (trampoline objects) | Lower (lean design) |
| Python buffer protocol | Works but verbose | First-class numpy support |
| Maintainer | Community | Wenzel Jakob (original pybind11 author) |
| Minimum Python | 3.6 | 3.8 (we need ≥3.10 anyway) |
| scikit-build-core | Supported | Supported (preferred by nanobind docs) |
| Maturity | Very mature, huge ecosystem | Newer but production-ready (2023+) |

**Why nanobind wins here:**
- We target Python ≥3.10 so no backwards compat concern.
- Faster iteration during development (compile times matter for C++ dev loop).
- Smaller `.so` — matters for pip install / distribution.
- nanobind is the pybind11 author's "lessons learned" rewrite — same API patterns, less baggage.
- scikit-build-core + nanobind is the recommended modern combo.

**Risk:** nanobind's ecosystem is smaller (fewer StackOverflow answers). Mitigated by the fact that 90% of pybind11 patterns transfer directly.

---

## 2. Build system: scikit-build-core + CMake ✓

The plan already suggests this — good choice. One addition:

**Use CMakePresets.json** for reproducible builds (Debug, Release, RelWithDebInfo). This helps CI and local dev.

**Consider meson-python as alternative** — simpler than CMake for pure C++ extensions, but CMake is better here because MuJoCo ships CMake find-modules.

---

## 3. Testing framework for C++

**Recommendation: Use Catch2 v3 (header-only) instead of Google Test.**
- Single header, no external dependency to manage.
- Better expression-based assertions.
- CMake FetchContent integration is trivial.

---

## 4. Lock-free mailbox implementation

The plan says "lock-free or double-buffered" — be more specific:

**Recommendation: Triple-buffer (Belvadi pattern).**
- Writer always writes to a free slot, atomically swaps "latest" pointer.
- Reader atomically grabs "latest" pointer.
- No mutex, no blocking, no torn reads.
- Well-suited to single-producer single-consumer (RT thread ↔ Python thread).

Alternative: `std::atomic<std::shared_ptr<const State>>` for state publication — simpler, slightly more overhead from atomic refcount.

---

## 5. Thread model improvement

The plan collapses two Python loops into one C++ loop — correct. But add:

**Explicit RT thread priority setting.**
- Use `SCHED_FIFO` with configurable priority (default 49, below kernel threads).
- CPU affinity via `pthread_setaffinity_np` (already partially supported via `pinned_cpu` param).
- Expose these as `RuntimeConfig` options, not hardcoded.

---

## 6. Missing from the plan: Graceful degradation

**Add a watchdog that detects if the servo thread is starved.**
- If loop iteration takes >2x the expected period, log a warning.
- If it takes >5x, enter safe mode (zero torque + gravity comp only).
- Already partially exists in Python (`EXPECTED_CONTROL_PERIOD` monitoring) — formalize in C++.

---

## 7. Simulated transport design

**Recommend in-process simulated transport** alongside the vcan approach:
- `SimulatedTransport` that implements the same `Transport` interface.
- Runs DM motor model in-process (no socket, no kernel).
- Faster CI (no vcan setup needed).
- vcan tests remain for protocol-level fidelity testing.

---

## 8. Error handling strategy

The plan mentions diagnostics but not the error propagation model:

**Recommendation:**
- RT thread never throws. Errors go into a ring buffer.
- Python side polls diagnostics or registers a callback.
- Critical errors (motor fault, thermal) trigger automatic safe-stop.
- Non-critical errors (occasional timeout) get counted and reported.

---

## 9. Phase ordering adjustment

Current plan order: codec → transport → runtime → MuJoCo → bindings → compat → sim

**Suggested reorder:**
1. **Task 1**: Build scaffold (same)
2. **Task 2**: DM frame codec in C++ (same)
3. **Task 3**: SocketCAN transport (same)
4. **Task 3.5**: In-process simulated transport (NEW — enables testing without vcan)
5. **Task 4**: Runtime core (same)
6. **Task 5**: MuJoCo model provider (same)
7. **Task 6**: Python bindings (same)
8. **Task 7**: Compat wrapper (same)
9. **Task 8**: vcan sim server (same)
10. **Task 9**: CI (same)

Adding in-process sim early means Tasks 4-7 can be tested without hardware or vcan.

---

## 10. Minor improvements

- **Use `std::span` over `std::vector` for function signatures** — avoids copies, clearer intent.
- **Add `constexpr` motor constants** — compile-time instead of runtime lookup.
- **Use `std::expected` (C++23) or `tl::expected` for error returns** — no exceptions in RT path.
- **Consider `std::jthread` with stop_token** — cleaner shutdown than manual flag (plan already mentions this ✓).
