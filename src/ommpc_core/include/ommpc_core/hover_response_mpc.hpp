#pragma once

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace ommpc_core {

// Two independent horizontal predictions in the current heading frame. The
// state of each prediction includes measured body rate and the rate commands
// already in flight between the OMMPC output and the body response.
class HoverResponseMpc {
public:
  void configure(double period);
  void reset();
  bool apply(const Eigen::Vector3d& target, const Eigen::Vector3d& position,
             const Eigen::Vector3d& velocity, const Eigen::Quaterniond& orientation,
             const Eigen::Vector3d& angular_velocity, double stamp, double limit,
             Eigen::Vector3d& command);

private:
  static constexpr int kHorizonKnots = 16;  // 0.8 s at the hardware's 50 ms knot spacing
  static constexpr int kPhysicalStates = 5;
  using Knots = Eigen::Matrix<double, kHorizonKnots, 1>;
  using Hessian = Eigen::Matrix<double, kHorizonKnots, kHorizonKnots>;

  Knots optimize(const Eigen::VectorXd& state, double limit) const;

  double period_ = 0.;
  double blend_age_ = 0.;
  double measurement_stamp_ = 0.;
  bool active_ = false;
  Eigen::Vector2d last_angular_velocity_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d angular_acceleration_ = Eigen::Vector2d::Zero();
  Eigen::Matrix<double, Eigen::Dynamic, 2> command_history_;
  Eigen::Matrix<double, kHorizonKnots, Eigen::Dynamic> gradient_;
  Hessian hessian_;
  Eigen::LDLT<Hessian> factor_;
};

}  // namespace ommpc_core
