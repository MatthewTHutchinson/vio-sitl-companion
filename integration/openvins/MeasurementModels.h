// FC measurement updaters for the existing OpenVINS state/covariance.
// There is no second predictor, pose filter, or copy of the navigation state.
#pragma once
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <optional>
#include <cmath>
#include "state/State.h"
#include "state/StateHelper.h"
#include "types/Vec.h"

namespace fc_aiding {
using State = ov_msckf::State;
using Helper = ov_msckf::StateHelper;
using Type = ov_type::Type;
using Pose = ov_type::PoseJPL;

// A sample between two camera epochs measures interpolated historical poses.
// Keeping BOTH clones in H lets OpenVINS retain their cross-covariance with the
// current IMU state. No old measurement is stamped with the current image time.
struct PoseBracket {
  std::vector<std::shared_ptr<Pose>> poses;
  double alpha = 0;
  std::vector<std::shared_ptr<Type>> order() const {
    return std::vector<std::shared_ptr<Type>>(poses.begin(),poses.end());
  }
  Eigen::Vector3d position() const {
    if(poses.size()==1) return poses[0]->pos();
    return (1-alpha)*poses[0]->pos()+alpha*poses[1]->pos();
  }
  Eigen::Matrix3d rotation(bool fej=false) const {
    Eigen::Matrix3d a=fej?poses[0]->Rot_fej():poses[0]->Rot();
    if(poses.size()==1) return a;
    Eigen::Matrix3d b=fej?poses[1]->Rot_fej():poses[1]->Rot();
    return Eigen::Quaterniond(a).slerp(alpha,Eigen::Quaterniond(b)).toRotationMatrix();
  }
};

inline std::optional<PoseBracket> bracket(const std::shared_ptr<State> &state,double t,double max_gap) {
  auto poses=state->_clones_IMU;
  // ZUPT can advance the active state without making a camera clone.
  poses[state->_timestamp]=state->_imu->pose();
  auto hi=poses.lower_bound(t);
  if(hi!=poses.end() && std::abs(hi->first-t)<1e-8) return PoseBracket{{hi->second},0};
  if(hi==poses.begin() || hi==poses.end()) return std::nullopt;
  auto lo=std::prev(hi); double gap=hi->first-lo->first;
  if(gap<=0 || gap>max_gap) return std::nullopt;
  return PoseBracket{{lo->second,hi->second},(t-lo->first)/gap};
}

inline Eigen::MatrixXd height_jacobian(const PoseBracket &b) {
  Eigen::MatrixXd H=Eigen::MatrixXd::Zero(1,6*b.poses.size());
  H(0,5)=b.poses.size()==1?1:1-b.alpha;
  if(b.poses.size()==2) H(0,11)=b.alpha;
  return H;
}

// Differentiate the SO(3) interpolation, not Euler angles. JPL's local error is
// R_true=Exp(-dtheta)*R. Central differences explicitly follow that convention.
// If FEJ is enabled, evaluate all Jacobians at first estimates, as OpenVINS does.
inline Eigen::MatrixXd field_jacobian(const PoseBracket &b,const Eigen::Vector3d &field,bool fej) {
  Eigen::MatrixXd H=Eigen::MatrixXd::Zero(3,6*b.poses.size());
  const double eps=1e-6; // numerical derivative resolution, not sensor tuning
  std::vector<Eigen::Matrix3d> R;
  for(const auto &p:b.poses) R.push_back(fej?p->Rot_fej():p->Rot());
  for(size_t i=0;i<R.size();i++) for(int axis=0;axis<3;axis++) {
    auto evaluate=[&](double d) -> Eigen::Vector3d {
      auto perturbed=R;
      perturbed[i]=Eigen::AngleAxisd(-d,Eigen::Vector3d::Unit(axis)).toRotationMatrix()*R[i];
      Eigen::Matrix3d at=perturbed[0];
      if(R.size()==2) at=Eigen::Quaterniond(perturbed[0]).slerp(b.alpha,Eigen::Quaterniond(perturbed[1])).toRotationMatrix();
      return at*field;
    };
    H.col(6*i+axis)=(evaluate(eps)-evaluate(-eps))/(2*eps);
  }
  return H;
}

} // namespace fc_aiding
