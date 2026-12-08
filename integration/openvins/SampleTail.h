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

} // namespace fc_aiding
