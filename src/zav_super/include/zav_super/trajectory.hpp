#pragma once
#include <mars_quadrotor_msgs/msg/polynomial_trajectory.hpp>
#include <ommpc_core/polynomial_trajectory.h>
#include <cmath>
#include <algorithm>
#include <stdexcept>

namespace argo_super {
inline bool is_stopping_reference(const Trajectory &trajectory) {
  if (trajectory.getPieceNum()==0) return false;
  const double end=trajectory.getTotalDuration();
  if (!std::isfinite(end) || end<=0.) return false;
  return trajectory.getPos(end).allFinite() && trajectory.getVel(end).norm()<1e-3 &&
         trajectory.getAcc(end).norm()<1e-3 && trajectory.getJer(end).norm()<1e-3;
}

// SUPER stops sending commands while waiting after a committed stop. This is
// distinct from losing planner feedback during an unfinished/moving reference.
inline bool terminal_stop_reached(const Trajectory &trajectory, double elapsed,
                                 const Eigen::Vector3d &position,
                                 const Eigen::Vector3d &velocity) {
  if (trajectory.getPieceNum()==0 || !std::isfinite(elapsed) ||
      !position.allFinite() || !velocity.allFinite()) return false;
  const double end=trajectory.getTotalDuration();
  if (!std::isfinite(end) || end<=0. || elapsed<end) return false;
  return is_stopping_reference(trajectory) &&
         (position-trajectory.getPos(end)).norm()<=.3 && velocity.norm()<=.3;
}

// A pending request may outlive a short old reference, but never extend an
// expired moving polynomial. Keep the measured stopping envelope unchanged.
inline bool can_wait_for_replacement(const Trajectory &trajectory,double elapsed,
                                     const Eigen::Vector3d& position,
                                     const Eigen::Vector3d& velocity) {
  if(trajectory.getPieceNum()==0 || !std::isfinite(elapsed) || elapsed<0. ||
     !position.allFinite() || !velocity.allFinite())return false;
  const double end=trajectory.getTotalDuration();
  if(!std::isfinite(end) || end<=0.)return false;
  return elapsed<end || terminal_stop_reached(trajectory,elapsed,position,velocity);
}

enum class EpicReplacement { ready, settling, unsafe };

// Preserve the existing stationary endpoint during settling. Opening a new
// request here would immediately trip the expired-reference guard.
inline EpicReplacement epic_replacement_state(const Trajectory &trajectory, double elapsed,
    const Eigen::Vector3d &position, const Eigen::Vector3d &velocity, double settle_limit) {
  if (trajectory.getPieceNum()==0 ||
      can_wait_for_replacement(trajectory,elapsed,position,velocity)) return EpicReplacement::ready;
  const double end=trajectory.getTotalDuration();
  if (is_stopping_reference(trajectory) && (position-trajectory.getPos(end)).norm()<=.3 &&
      std::isfinite(elapsed) && elapsed>=end && elapsed-end<settle_limit && velocity.allFinite()) {
    return EpicReplacement::settling;
  }
  return EpicReplacement::unsafe;
}

inline Trajectory decode(const mars_quadrotor_msgs::msg::PolynomialTrajectory &m, bool yaw=false) {
  const auto &times=yaw?m.time_yaw:m.time_pos;
  const auto order=yaw?m.order_yaw:m.order_pos;
  const auto count=yaw?m.piece_num_yaw:m.piece_num_pos;
  if (count==0 || count>1000 || order!=7 || times.size()!=count)
    throw std::invalid_argument("Invalid SUPER polynomial dimensions/order");
  const size_t size=count*(order+1);
  if ((yaw && m.coef_yaw.size()!=size) || (!yaw &&
      (m.coef_pos_x.size()!=size || m.coef_pos_y.size()!=size || m.coef_pos_z.size()!=size)))
    throw std::invalid_argument("Truncated SUPER coefficients");
  Trajectory result;
  for (size_t i=0;i<count;++i) {
    if (!std::isfinite(times[i]) || times[i]<=0.) throw std::invalid_argument("Invalid segment duration");
    Eigen::MatrixXd coefficients=Eigen::MatrixXd::Zero(3,8);
    for (size_t j=0;j<8;++j) {
      coefficients(0,j)=yaw?m.coef_yaw[i*8+j]:m.coef_pos_x[i*8+j];
      if (!yaw) {coefficients(1,j)=m.coef_pos_y[i*8+j];coefficients(2,j)=m.coef_pos_z[i*8+j];}
    }
    if (!coefficients.allFinite()) throw std::invalid_argument("Nonfinite coefficients");
    result.emplace_back(times[i],coefficients);
  }
  return result;
}
}
