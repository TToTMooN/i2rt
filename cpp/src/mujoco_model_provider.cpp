#include "i2rt_rt/mujoco_model_provider.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <string>

#include <mujoco/mujoco.h>

namespace i2rt_rt {

struct MujocoModelProvider::Impl {
  mjModel* model = nullptr;
  mjData* data = nullptr;
  uint32_t nq = 0;

  ~Impl() {
    if (data) mj_deleteData(data);
    if (model) mj_deleteModel(model);
  }
};

MujocoModelProvider::MujocoModelProvider(const std::string& xml_path)
    : impl_(std::make_unique<Impl>()) {

  char error_buf[1024] = {0};
  impl_->model = mj_loadXML(xml_path.c_str(), nullptr, error_buf, sizeof(error_buf));
  if (!impl_->model) {
    throw std::runtime_error(
        "Failed to load MuJoCo model from '" + xml_path + "': " + error_buf);
  }

  impl_->data = mj_makeData(impl_->model);
  if (!impl_->data) {
    mj_deleteModel(impl_->model);
    impl_->model = nullptr;
    throw std::runtime_error("Failed to create MuJoCo data");
  }

  impl_->nq = static_cast<uint32_t>(impl_->model->nq);

  // Match Python MuJoCoKDL: set gravity, disable collisions and joint limits.
  impl_->model->opt.gravity[0] = 0.0;
  impl_->model->opt.gravity[1] = 0.0;
  impl_->model->opt.gravity[2] = -9.81;

  // Disable collisions.
  for (int i = 0; i < impl_->model->ngeom; ++i) {
    impl_->model->geom_contype[i] = 0;
    impl_->model->geom_conaffinity[i] = 0;
  }

  // Disable joint limits for gravity computation.
  for (int i = 0; i < impl_->model->njnt; ++i) {
    impl_->model->jnt_limited[i] = 0;
  }
}

MujocoModelProvider::~MujocoModelProvider() = default;

void MujocoModelProvider::gravity(std::span<const double> q, std::span<double> gravity_out) {
  auto* m = impl_->model;
  auto* d = impl_->data;
  uint32_t nq = std::min(static_cast<uint32_t>(q.size()), impl_->nq);

  // Set joint positions, zero velocities and accelerations.
  std::copy_n(q.data(), nq, d->qpos);
  std::memset(d->qvel, 0, sizeof(double) * m->nv);
  std::memset(d->qacc, 0, sizeof(double) * m->nv);

  // Run inverse dynamics — with zero vel/acc, this gives gravity torques.
  mj_inverse(m, d);

  // Copy result.
  uint32_t nout = std::min(static_cast<uint32_t>(gravity_out.size()), static_cast<uint32_t>(m->nv));
  std::copy_n(d->qfrc_inverse, nout, gravity_out.data());
}

uint32_t MujocoModelProvider::n_joints() const noexcept {
  return impl_->nq;
}

}  // namespace i2rt_rt
