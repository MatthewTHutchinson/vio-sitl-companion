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
#include <set>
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
    const std::set<std::string> expected = {"barometer_enabled","magnetometer_enabled","barometer_sigma_m","barometer_gate_nis","barometer_bias_walk_m_sqrt_s","pressure_reference_hpa","magnetometer_sigma_ut","magnetometer_gate_nis","magnetometer_min_ut","magnetometer_max_ut","magnetometer_max_fraction_change","max_pose_interpolation_s","max_measurement_age_s"};
    std::set<std::string> received;
    for(auto it=f.root().begin();it!=f.root().end();++it) received.insert((*it).name());
    if(received!=expected) throw std::runtime_error("unknown or missing FC aiding option");
    auto number = [&](const char *key) {
      if (f[key].empty()) throw std::runtime_error(std::string("missing aiding option: ")+key);
      if(!f[key].isInt() && !f[key].isReal()) throw std::runtime_error("aiding number must be numeric");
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
      throw std::runtime_error("aiding boolean must be true or false");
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

} // namespace fc_aiding
