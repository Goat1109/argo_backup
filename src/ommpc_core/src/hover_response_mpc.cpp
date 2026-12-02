#include "ommpc_core/hover_response_mpc.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ommpc_core {
namespace {
constexpr double kRateGain = .92;
constexpr double kNaturalFrequency = 6.15;  // rad/s
constexpr double kDampingRatio = .32;
constexpr double kCommandDelay = .05;  // s, model term in addition to the response poles
constexpr double kAccelerationFilter = .045;  // s
constexpr double kTransition = .25;  // s
constexpr double kReferenceWeight = 4000.;
}  // namespace

void HoverResponseMpc::configure(double period) {
  if (!std::isfinite(period) || period <= 0.)
    throw std::invalid_argument("Hover response MPC requires a positive controller period");
  period_ = period;
  const int delay = std::max(1, static_cast<int>(std::lround(kCommandDelay / period)));
  const int ticks_per_knot = std::max(1, static_cast<int>(std::lround(.05 / period)));
  const int size = kPhysicalStates + delay;
  command_history_.resize(delay, 2);

  // [position, velocity, tilt, rate, angular acceleration, command FIFO].
  // rate'' + 2*zeta*wn*rate' + wn^2*rate = gain*wn^2*u_delayed.
  Eigen::Matrix<double, 6, 6> continuous = Eigen::Matrix<double, 6, 6>::Zero();
  continuous(0, 1) = 1.;
  continuous(1, 2) = 9.81;
  continuous(2, 3) = 1.;
  continuous(3, 4) = 1.;
  continuous(4, 3) = -kNaturalFrequency*kNaturalFrequency;
  continuous(4, 4) = -2.*kDampingRatio*kNaturalFrequency;
  continuous(4, 5) = kRateGain*kNaturalFrequency*kNaturalFrequency;
  // Zero-order hold matrix exponential. For longer configured periods,
  // evaluate at a short substep and repeatedly square.
  int squarings = 0;
  double step = period;
  while (step > .01) {
    step *= .5;
    ++squarings;
  }
  const Eigen::Matrix<double, 6, 6> scaled = step * continuous;
  Eigen::Matrix<double, 6, 6> term = Eigen::Matrix<double, 6, 6>::Identity();
  Eigen::Matrix<double, 6, 6> discrete = term;
  for (int k = 1; k <= 12; ++k) {
    term = (term * scaled / k).eval();
    discrete += term;
  }
  for (int k = 0; k < squarings; ++k)
    discrete = (discrete * discrete).eval();

  Eigen::MatrixXd a = Eigen::MatrixXd::Zero(size, size);
  a.topLeftCorner<kPhysicalStates, kPhysicalStates>() =
      discrete.topLeftCorner<kPhysicalStates, kPhysicalStates>();
  a.block<kPhysicalStates, 1>(0, kPhysicalStates) =
      discrete.block<kPhysicalStates, 1>(0, 5);
  for (int k = 0; k + 1 < delay; ++k)
    a(kPhysicalStates+k, kPhysicalStates+k+1) = 1.;
  Eigen::VectorXd b = Eigen::VectorXd::Zero(size);
  b(size-1) = 1.;

  // Condense the prediction into a bounded quadratic problem. Position,
  // velocity and tilt costs act on the predicted states, and a stabilizing
  // roll/pitch feedback provides the input reference along that prediction.
  const Eigen::DiagonalMatrix<double, kPhysicalStates> q(600., 180., 65., .3, 0.);
  const Eigen::Matrix<double, 1, kPhysicalStates> input_reference(.28, .72, 1.88, .41, 0.);
  Eigen::MatrixXd free = Eigen::MatrixXd::Identity(size, size);
  Eigen::Matrix<double, Eigen::Dynamic, kHorizonKnots> forced =
      Eigen::MatrixXd::Zero(size, kHorizonKnots);
  hessian_.setIdentity();
  hessian_ *= 8. * ticks_per_knot;
  gradient_.setZero(kHorizonKnots, size);
  for (int k = 0; k < kHorizonKnots * ticks_per_knot; ++k) {
    const int knot = k / ticks_per_knot;
    Eigen::Matrix<double, 1, kHorizonKnots> input = input_reference * forced.topRows<kPhysicalStates>();
    input(knot) += 1.;
    const Eigen::RowVectorXd predicted_reference = input_reference * free.topRows<kPhysicalStates>();
    hessian_.noalias() += kReferenceWeight * input.transpose() * input;
    gradient_.noalias() += kReferenceWeight * input.transpose() * predicted_reference;

    free = (a * free).eval();
    forced = (a * forced).eval();
    forced.col(knot) += b;
    const auto f = forced.topRows<kPhysicalStates>();
    hessian_.noalias() += f.transpose() * q * f;
    gradient_.noalias() += f.transpose() * q * free.topRows<kPhysicalStates>();
  }
  factor_.compute(hessian_);
  if (factor_.info() != Eigen::Success || !factor_.isPositive())
    throw std::runtime_error("Invalid hover response MPC Hessian");
  reset();
}

void HoverResponseMpc::reset() {
  active_ = false;
}

HoverResponseMpc::Knots HoverResponseMpc::optimize(const Eigen::VectorXd& state, double limit) const {
  const Knots linear = gradient_ * state;
  const Knots unconstrained = factor_.solve(-linear);
  if ((unconstrained.array().abs() <= limit).all())
    return unconstrained;

  // Coordinate minimization maintains a feasible sequence at each iteration.
  Knots u = unconstrained.cwiseMax(-limit).cwiseMin(limit);
  Knots residual = hessian_ * u + linear;
  for (int pass = 0; pass < 20; ++pass) {
    double max_change = 0.;
    for (int k = 0; k < kHorizonKnots; ++k) {
      const double next = std::clamp(u(k) - residual(k) / hessian_(k,k), -limit, limit);
      const double change = next - u(k);
      u(k) = next;
      residual.noalias() += change * hessian_.col(k);
      max_change = std::max(max_change, std::abs(change));
    }
    if (max_change < 1e-5)
      break;
  }
  return u;
}

bool HoverResponseMpc::apply(const Eigen::Vector3d& target, const Eigen::Vector3d& position,
                             const Eigen::Vector3d& velocity, const Eigen::Quaterniond& orientation,
                             const Eigen::Vector3d& angular_velocity, double stamp, double limit,
                             Eigen::Vector3d& command) {
  if (period_ <= 0. || !angular_velocity.allFinite() || !std::isfinite(stamp))
    return false;
  if (!active_) {
    active_ = true;
    blend_age_ = 0.;
    command_history_.setZero();
    angular_acceleration_.setZero();
    measurement_stamp_ = stamp;
    last_angular_velocity_ = angular_velocity.head<2>();
  } else if (stamp > measurement_stamp_) {
    const double elapsed = stamp - measurement_stamp_;
    if (elapsed <= .05) {
      const double decay = std::exp(-elapsed / kAccelerationFilter);
      angular_acceleration_ = decay * angular_acceleration_ +
          (1.-decay) * (angular_velocity.head<2>() - last_angular_velocity_) / elapsed;
    } else {
      angular_acceleration_.setZero();
      command_history_.setZero();
      blend_age_ = 0.;
    }
    measurement_stamp_ = stamp;
    last_angular_velocity_ = angular_velocity.head<2>();
  }

  const Eigen::Matrix3d rotation = orientation.toRotationMatrix();
  const double yaw = std::atan2(rotation(1,0), rotation(0,0));
  const double s = std::sin(yaw), c = std::cos(yaw);
  // Positive roll accelerates toward body -Y, positive pitch toward +X.
  Eigen::Matrix2d world_to_axis;
  world_to_axis << s, -c, c, s;
  const Eigen::Vector2d displacement = world_to_axis * (position-target).head<2>();
  const Eigen::Vector2d speed = world_to_axis * velocity.head<2>();
  const Eigen::Vector2d tilt(
      std::atan2(rotation(2,1), rotation(2,2)),
      std::atan2(-rotation(2,0), std::hypot(rotation(0,0), rotation(1,0))));
  constexpr double cos_15_deg = .9659258263;
  constexpr double cos_25_deg = .9063077870;
  const double angle_weight = std::clamp(
      (rotation(2,2)-cos_25_deg) / (cos_15_deg-cos_25_deg), 0., 1.);
  const double weight = angle_weight * std::clamp(blend_age_ / kTransition, 0., 1.);

  Eigen::VectorXd state(kPhysicalStates + command_history_.rows());
  for (int axis = 0; axis < 2; ++axis) {
    state.head<kPhysicalStates>() << displacement(axis), speed(axis), tilt(axis),
        angular_velocity(axis), angular_acceleration_(axis);
    state.tail(command_history_.rows()) = command_history_.col(axis);
    const Knots plan = optimize(state, limit);
    if (!plan.allFinite())
      return false;
    command(axis) = (1.-weight)*command(axis) + weight*plan(0);
  }
  const auto depth = command_history_.rows();
  command_history_.topRows(depth-1) = command_history_.bottomRows(depth-1).eval();
  command_history_.row(depth-1) = command.head<2>().transpose();
  blend_age_ += period_;
  return true;
}

}  // namespace ommpc_core
