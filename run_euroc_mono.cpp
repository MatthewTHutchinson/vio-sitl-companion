// ROS-free replay adapter: EuRoC camera 0 + IMU, with autonomous initialization.
// Ground truth is deliberately never read by this program.
#include <fstream>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <chrono>
#include <thread>
#include "state/StateHelper.h"
#include "core/VioManager.h"
#include "state/State.h"
#include "utils/sensor_data.h"
#include "utils/print.h"

std::vector<std::string> fields(const std::string &line) {
  std::vector<std::string> out; std::stringstream s(line); std::string item;
  while (std::getline(s,item,',')) out.push_back(item);
  return out;
}
// Require increasing acquisition timestamps; silently sorting would hide defects.
bool next_row(std::ifstream &in, std::vector<std::string> &row) {
  std::string line;
  while(std::getline(in,line)) {
    if(line.empty() || line[0]=='#') continue;
    if(line.back()=='\r') line.pop_back();
    row=fields(line); return true;
  }
  return false;
}
// File-tail transport is a development adapter for the shared Mac/Linux SSD.
// The estimator still receives the same timestamped CameraData/ImuData API.
bool read_row(std::ifstream &in,std::vector<std::string> &row,bool follow,const std::string &done) {
  auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(40);
  while(true){
    auto before=in.tellg();
    bool found=next_row(in,row);
    if(found && (!follow || !in.eof()))return true;
    // A writer may have appended only part of a CSV line. Rewind and wait for
    // its newline instead of interpreting a truncated sensor measurement.
    in.clear();in.seekg(before);
    if(!follow || std::ifstream(done).good())return false;
    in.clear();
    if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("live sensor input timed out");
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}
int main(int argc,char **argv) { try {
  if(argc!=4 && argc!=5) throw std::runtime_error("usage: run_euroc_mono config.yaml mav0 output.csv [--follow]");
  bool follow=argc==5;
  if(follow && std::string(argv[4])!="--follow")throw std::runtime_error("unknown option");
  auto parser=std::make_shared<ov_core::YamlParser>(argv[1]);
  std::string verbosity="WARNING"; parser->parse_config("verbosity",verbosity);
  ov_core::Printer::setPrintLevel(verbosity);
  ov_msckf::VioManagerOptions options; options.print_and_load(parser);
  if(options.state_options.num_cameras!=1 || options.use_stereo)
    throw std::runtime_error("replay requires max_cameras: 1 and use_stereo: false");
  options.num_opencv_threads=1;
  // Joining the initialization worker makes offline replay deterministic.
  options.use_multi_threading_subs=false; options.use_multi_threading_pubs=false;
  if(!parser->successful()) throw std::runtime_error("invalid calibration/config");
  ov_msckf::VioManager vio(options);
  std::string base=argv[2]; const std::string done=base+"/../capture.done";
  std::ifstream imu(base+"/imu0/data.csv"), cam(base+"/cam0/data.csv");
  std::ofstream out(argv[3]);
  if(!imu || !cam || !out) throw std::runtime_error("cannot open input/output");
  out<<std::setprecision(16)<<"t_camera,initialized,state_time,t_imu,x,y,z,vx,vy,vz,q_GtoI_x,q_GtoI_y,q_GtoI_z,q_GtoI_w,processing_ms,startup_time,visual_ready,msckf_features,slam_features,position_variance_bound,orientation_variance_bound,velocity_variance_bound\n";
  std::vector<std::string> ir,cr; bool have=read_row(imu,ir,follow,done);
  double last_imu=-1,last_cam=-1; size_t images=0,estimates=0;
  while(read_row(cam,cr,follow,done)) {
    if(cr.size()!=2) throw std::runtime_error("invalid camera CSV");
    double t=std::stod(cr[0])*1e-9;
    if(t<=last_cam) throw std::runtime_error("non-increasing camera timestamp");
    last_cam=t;
    // Supply IMU through the first sample AFTER exposure+offset so propagation
    // can interpolate at the image time. No image or truth is fed ahead of time.
    const double boundary=t+vio.get_state()->_calib_dt_CAMtoIMU->value()(0);
    while(have && last_imu<=boundary) {
      if(ir.size()!=7) throw std::runtime_error("invalid IMU CSV");
      ov_core::ImuData m; m.timestamp=std::stod(ir[0])*1e-9;
      if(m.timestamp<=last_imu) throw std::runtime_error("non-increasing IMU timestamp");
      for(int j=0;j<3;j++){m.wm(j)=std::stod(ir[j+1]);m.am(j)=std::stod(ir[j+4]);}
      vio.feed_measurement_imu(m);last_imu=m.timestamp;have=read_row(imu,ir,follow,done);
    }
    if(last_imu<boundary) break; // Cannot propagate beyond the available IMU.
    ov_core::CameraData frame; frame.timestamp=t;frame.sensor_ids={0};
    auto img=cv::imread(base+"/cam0/data/"+cr[1],cv::IMREAD_GRAYSCALE);
    if(img.empty()) throw std::runtime_error("missing image: "+cr[1]);
    frame.images.push_back(img);frame.masks.push_back(cv::Mat::zeros(img.size(),CV_8UC1));
    auto start=std::chrono::steady_clock::now();vio.feed_measurement_camera(frame);
    double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    ++images; bool ready=vio.initialized_time()>=0;out<<t<<","<<ready;
    if(ready){
      ++estimates;auto state=vio.get_state();out<<","<<state->_timestamp<<","
        <<state->_timestamp+state->_calib_dt_CAMtoIMU->value()(0);
      for(auto v:{state->_imu->pos(),state->_imu->vel()})for(int j=0;j<3;j++)out<<","<<v(j);
      for(int j=0;j<4;j++)out<<","<<state->_imu->quat()(j);
    }else out<<",nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan";
    out<<","<<ms<<","<<vio.initialized_time()<<","<<vio.initialized()<<","
       <<vio.get_good_features_MSCKF().size()<<","<<vio.get_features_SLAM().size();
    if(ready){
      auto state=vio.get_state();
      auto cov=ov_msckf::StateHelper::get_marginal_covariance(state,{state->_imu});
      // Bound each rotated covariance block by its largest absolute row sum.
      for(int offset:{3,0,6})out<<","<<cov.block<3,3>(offset,offset).cwiseAbs().rowwise().sum().maxCoeff();
    }else out<<",nan,nan,nan";
    out<<"\n";
    if(follow)out.flush();
  }
  std::cout<<"images="<<images<<" initialized_outputs="<<estimates<<"\n";
  return estimates?0:4;
} catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 2;} }
