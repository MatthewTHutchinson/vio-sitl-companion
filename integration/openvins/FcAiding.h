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

struct Options {
  bool barometer_enabled, magnetometer_enabled;
  double barometer_sigma_m, barometer_gate_nis, barometer_bias_walk_m_sqrt_s;
  double pressure_reference_hpa, magnetometer_sigma_ut, magnetometer_gate_nis;
  double magnetometer_min_ut, magnetometer_max_ut, magnetometer_max_fraction_change;
  double max_pose_interpolation_s, max_measurement_age_s;

  explicit Options(const std::string &path) {
    cv::FileStorage f(path, cv::FileStorage::READ);
    if (!f.isOpened()) throw std::runtime_error("cannot open FC aiding configuration");
    auto number = [&](const char *key) {
      if (f[key].empty()) throw std::runtime_error(std::string("missing aiding option: ")+key);
      double v; f[key] >> v;
      if (!std::isfinite(v) || v < 0) throw std::runtime_error(std::string("invalid aiding option: ")+key);
      return v;
    };
    auto boolean = [&](const char *key) {
      if(f[key].empty()) throw std::runtime_error(std::string("missing aiding option: ")+key);
      if(f[key].isString()) {
        std::string v;f[key]>>v;
        if(v!="true" && v!="false") throw std::runtime_error("invalid aiding boolean");
        return v=="true";
      }
      double v=number(key);
      if(v!=0 && v!=1) throw std::runtime_error("invalid aiding boolean");
      return v!=0;
    };
    barometer_enabled = boolean("barometer_enabled");
    magnetometer_enabled = boolean("magnetometer_enabled");
    barometer_sigma_m = number("barometer_sigma_m");
    barometer_gate_nis = number("barometer_gate_nis");
    barometer_bias_walk_m_sqrt_s = number("barometer_bias_walk_m_sqrt_s");
    pressure_reference_hpa = number("pressure_reference_hpa");
    magnetometer_sigma_ut = number("magnetometer_sigma_ut");
    magnetometer_gate_nis = number("magnetometer_gate_nis");
    magnetometer_min_ut = number("magnetometer_min_ut");
    magnetometer_max_ut = number("magnetometer_max_ut");
    magnetometer_max_fraction_change = number("magnetometer_max_fraction_change");
    max_pose_interpolation_s = number("max_pose_interpolation_s");
    max_measurement_age_s = number("max_measurement_age_s");
    if (barometer_sigma_m <= 0 || magnetometer_sigma_ut <= 0 || pressure_reference_hpa <= 0 ||
        barometer_gate_nis <= 0 || magnetometer_gate_nis <= 0 || max_pose_interpolation_s <= 0 ||
        max_measurement_age_s <= 0 || magnetometer_min_ut >= magnetometer_max_ut)
      throw std::runtime_error("nonpositive noise/gate or invalid aiding bounds");
  }
};

struct Sample { double time; Eigen::VectorXd value; };

// Read complete appended rows only. One look-ahead sample retains future data.
// CSV timestamps use the input IMU clock; pressure is hPa and field is microtesla.
class SampleTail {
  std::ifstream file;
  int dimensions;
  double last = -1;
public:
  std::optional<Sample> next;
  SampleTail(const std::string &path, int n):file(path),dimensions(n) {
    if (!file) throw std::runtime_error("missing sensor input: "+path);
  }
  void peek() {
    if (next) return;
    while (true) {
      file.clear(); auto start = file.tellg(); std::string line;
      if (!std::getline(file,line) || file.eof()) {file.clear();file.seekg(start);return;}
      if (line.empty() || line[0]=='#') continue;
      std::stringstream ss(line); std::string token;
      std::getline(ss,token,','); Sample s{std::stod(token)*1e-9,Eigen::VectorXd(dimensions)};
      for(int i=0;i<dimensions;i++) {
        if(!std::getline(ss,token,',')) throw std::runtime_error("incomplete auxiliary sample");
        s.value(i)=std::stod(token);
      }
      if (!std::isfinite(s.time) || s.time<=last || !s.value.allFinite())
        throw std::runtime_error("invalid or reversed auxiliary sample");
      last=s.time; next=s; return;
    }
  }
};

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

class Updater {
  Options options;
  SampleTail baro,mag;
  std::ofstream log;
  std::shared_ptr<ov_type::Vec> baro_datum,world_field;
  double reference_field_norm=0,last_state_time=-1;

  void event(double t,const char *sensor,const char *status,double nis=0) {
    log<<std::setprecision(16)<<t<<","<<sensor<<","<<status<<","<<nis<<"\n";log.flush();
  }
  bool correct(const std::shared_ptr<State> &state,const std::vector<std::shared_ptr<Type>> &order,
               const Eigen::MatrixXd &H,const Eigen::VectorXd &r,const Eigen::MatrixXd &noise,
               double gate,double time,const char *sensor) {
    // NIS measures residual size relative to predicted uncertainty, then the
    // upstream helper corrects ALL correlated variables in the one shared state.
    const auto P=Helper::get_marginal_covariance(state,order);
    Eigen::MatrixXd S=H*P*H.transpose()+noise;
    double nis=r.dot(S.ldlt().solve(r));
    if(!std::isfinite(nis) || nis<0 || nis>gate) {event(time,sensor,"rejected_innovation",nis);return false;}
    Helper::EKFUpdate(state,order,H,r,noise);event(time,sensor,"accepted",nis);return true;
  }
  bool pressure(const std::shared_ptr<State> &state,const PoseBracket &b,const Sample &s) {
    if(s.value(0)<=0) {event(s.time,"barometer","invalid_pressure");return false;}
    // ISA pressure-height conversion. The reference is arbitrary because an
    // uncertain datum is initialized jointly with the current pose below.
    double z=44330.0*(1-std::pow(s.value(0)/options.pressure_reference_hpa,0.190294957));
    auto order=b.order(); auto Hpose=height_jacobian(b);
    Eigen::MatrixXd noise=Eigen::MatrixXd::Constant(1,1,std::pow(options.barometer_sigma_m,2));
    if(!baro_datum) {
      baro_datum=std::make_shared<ov_type::Vec>(1);
      baro_datum->set_value(Eigen::VectorXd::Constant(1,z-b.position().z()));baro_datum->set_fej(baro_datum->value());
      // h = global_height + datum. Conditional initialization retains datum/pose
      // correlation; the first pressure sample is NOT fused a second time.
      Helper::initialize_invertible(state,baro_datum,order,Hpose,Eigen::MatrixXd::Identity(1,1),noise,Eigen::VectorXd::Zero(1));
      event(s.time,"barometer","initialized");return true;
    }
    Eigen::MatrixXd H(1,Hpose.cols()+1);H.leftCols(Hpose.cols())=Hpose;H.rightCols(1).setOnes();order.push_back(baro_datum);
    Eigen::VectorXd residual=Eigen::VectorXd::Constant(1,z-b.position().z()-baro_datum->value()(0));
    return correct(state,order,H,residual,noise,options.barometer_gate_nis,s.time,"barometer");
  }
  bool magnetic(const std::shared_ptr<State> &state,const PoseBracket &b,const Sample &s) {
    double norm=s.value.norm();
    if(norm<options.magnetometer_min_ut || norm>options.magnetometer_max_ut ||
       (world_field && std::abs(norm/reference_field_norm-1)>options.magnetometer_max_fraction_change)) {
      event(s.time,"compass","rejected_field_strength");return false;
    }
    auto order=b.order();bool fej=state->_options.do_fej;
    Eigen::Matrix3d R=b.rotation(),Rlin=b.rotation(fej);
    Eigen::Matrix3d noise=Eigen::Matrix3d::Identity()*std::pow(options.magnetometer_sigma_ut,2);
    if(!world_field) {
      world_field=std::make_shared<ov_type::Vec>(3);world_field->set_value(R.transpose()*s.value);world_field->set_fej(world_field->value());
      auto H=field_jacobian(b,world_field->fej(),fej);
      Helper::initialize_invertible(state,world_field,order,H,Rlin,noise,Eigen::Vector3d::Zero());
      reference_field_norm=norm;event(s.time,"compass","initialized");return true;
    }
    // h = R_global_to_imu * magnetic_field_global. The world field is an
    // estimated nuisance variable, so initial yaw remains a coordinate gauge.
    auto Hp=field_jacobian(b,fej?world_field->fej():world_field->value(),fej);
    Eigen::MatrixXd H(3,Hp.cols()+3);H.leftCols(Hp.cols())=Hp;H.rightCols(3)=Rlin;order.push_back(world_field);
    Eigen::Vector3d residual=s.value-R*world_field->value();
    return correct(state,order,H,residual,noise,options.magnetometer_gate_nis,s.time,"compass");
  }
public:
  Updater(const std::string &config,const std::string &directory,const std::string &log_path)
    :options(config),baro(directory+"/barometer.csv",1),mag(directory+"/compass.csv",3),log(log_path) {
    if(!log) throw std::runtime_error("cannot open aiding log");
    log<<"time_imu_s,sensor,status,nis\n";
  }
  bool update(const std::shared_ptr<State> &state) {
    if(state->_options.do_calib_camera_timeoffset)
      throw std::runtime_error("FC aiding requires fixed calibrated camera/IMU time offset");
    double dt=last_state_time<0?0:state->_timestamp-last_state_time;last_state_time=state->_timestamp;
    if(baro_datum && dt>0 && options.barometer_bias_walk_m_sqrt_s>0) {
      // Datum random walk permits slow pressure drift; it uses the SAME covariance.
      double q=std::pow(options.barometer_bias_walk_m_sqrt_s,2)*dt;
      Helper::EKFPropagation(state,{baro_datum},{baro_datum},Eigen::MatrixXd::Identity(1,1),Eigen::MatrixXd::Constant(1,1,q));
    }
    bool changed=false;
    while(true) {
      baro.peek();mag.peek();
      bool is_baro=baro.next && (!mag.next || baro.next->time<=mag.next->time);
      auto &tail=is_baro?baro:mag;
      if(!tail.next) break;
      double tcam=tail.next->time-state->_calib_dt_CAMtoIMU->value()(0);
      if(tcam>state->_timestamp) break; // keep future data until its epoch exists
      Sample sample=*tail.next;tail.next.reset();
      if(!(is_baro?options.barometer_enabled:options.magnetometer_enabled)) continue;
      const char *sensor=is_baro?"barometer":"compass";
      if(state->_timestamp-tcam>options.max_measurement_age_s) {event(sample.time,sensor,"too_old");continue;}
      auto poses=bracket(state,tcam,options.max_pose_interpolation_s);
      if(!poses) {event(sample.time,sensor,"no_pose_bracket");continue;}
      changed|=is_baro?pressure(state,*poses,sample):magnetic(state,*poses,sample);
    }
    return changed;
  }
};
} // namespace fc_aiding
