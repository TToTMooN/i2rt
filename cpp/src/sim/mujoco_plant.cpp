#include "i2rt_rt/mujoco_plant.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>

#include <mujoco/mujoco.h>

namespace i2rt_rt {

struct MujocoPlant::Impl {
  mjModel* model = nullptr;
  mjData* data = nullptr;

  ~Impl() {
    if (data) mj_deleteData(data);
    if (model) mj_deleteModel(model);
  }
};

MujocoPlant::MujocoPlant(const std::string& mjcf_path)
    : impl_(std::make_unique<Impl>()) {

  char error_buf[1024] = {0};
  impl_->model = mj_loadXML(mjcf_path.c_str(), nullptr, error_buf, sizeof(error_buf));
  if (!impl_->model) {
    throw std::runtime_error(
        "MujocoPlant: failed to load '" + mjcf_path + "': " + error_buf);
  }

  impl_->data = mj_makeData(impl_->model);
  if (!impl_->data) {
    mj_deleteModel(impl_->model);
    impl_->model = nullptr;
    throw std::runtime_error("MujocoPlant: failed to create mjData");
  }

  // Set gravity.
  impl_->model->opt.gravity[0] = 0.0;
  impl_->model->opt.gravity[1] = 0.0;
  impl_->model->opt.gravity[2] = -9.81;
}

MujocoPlant::~MujocoPlant() = default;

void MujocoPlant::reset() {
  mj_resetData(impl_->model, impl_->data);
}

void MujocoPlant::step(std::span<const double> tau, double dt, int n_substeps) {
  auto* m = impl_->model;
  auto* d = impl_->data;

  // Set timestep per substep.
  double sub_dt = dt / n_substeps;
  m->opt.timestep = sub_dt;

  // Apply joint torques via qfrc_applied.
  uint32_t n = std::min(static_cast<uint32_t>(tau.size()), static_cast<uint32_t>(m->nv));
  std::memset(d->qfrc_applied, 0, sizeof(double) * m->nv);
  std::copy_n(tau.data(), n, d->qfrc_applied);

  // Step simulation.
  for (int i = 0; i < n_substeps; ++i) {
    mj_step(m, d);
  }
}

std::span<const double> MujocoPlant::qpos() const {
  return {impl_->data->qpos, static_cast<size_t>(impl_->model->nq)};
}

std::span<const double> MujocoPlant::qvel() const {
  return {impl_->data->qvel, static_cast<size_t>(impl_->model->nv)};
}

std::span<const double> MujocoPlant::qfrc_actuator() const {
  return {impl_->data->qfrc_actuator, static_cast<size_t>(impl_->model->nv)};
}

uint32_t MujocoPlant::nq() const noexcept {
  return static_cast<uint32_t>(impl_->model->nq);
}

uint32_t MujocoPlant::nv() const noexcept {
  return static_cast<uint32_t>(impl_->model->nv);
}

}  // namespace i2rt_rt
