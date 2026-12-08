// ROS-free replay adapter: EuRoC camera 0 + IMU, with autonomous initialization.
// Ground truth is deliberately never read by this program.
#include <fstream>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <chrono>
#include <thread>
#include <cmath>
#include "state/StateHelper.h"
#include "core/VioManager.h"
#include "state/State.h"
#include "utils/sensor_data.h"
#include "utils/print.h"
#include "state/Propagator.h"
#include "FcAiding.h"

// Runtime choices are configurable; legacy replay keeps its original defaults.
double input_wait_timeout_s=40.0;
int input_poll_ms=5;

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
  auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(int(input_wait_timeout_s*1000));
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
    std::this_thread::sleep_for(std::chrono::milliseconds(input_poll_ms));
  }
}
int main(int argc,char **argv) { try {
  if(argc<4) throw std::runtime_error("usage: run_euroc_mono config.yaml mav0 output.csv [--follow] [--viz-dir existing-directory]");
  bool follow=false,check_config=false;std::string viz_dir,aiding_config,aux_dir,aiding_log,runtime_config;
  for(int i=4;i<argc;i++){
    std::string option=argv[i];
    if(option=="--follow")follow=true;
    else if(option=="--check-config")check_config=true;
    else if(option=="--viz-dir" && i+1<argc)viz_dir=argv[++i];
    else if(option=="--aiding-config" && i+1<argc)aiding_config=argv[++i];
    else if(option=="--aux-dir" && i+1<argc)aux_dir=argv[++i];
    else if(option=="--aiding-log" && i+1<argc)aiding_log=argv[++i];
    else if(option=="--runtime-config" && i+1<argc)runtime_config=argv[++i];
    else throw std::runtime_error("unknown or incomplete option: "+option);
  }
  std::ofstream visual;
  if(!viz_dir.empty()){
    visual.open(viz_dir+"/frames.jsonl");
    if(!visual)throw std::runtime_error("visualization directory must already exist");
    visual<<std::setprecision(16);
  }
  auto parser=std::make_shared<ov_core::YamlParser>(argv[1]);
  std::string verbosity="WARNING"; parser->parse_config("verbosity",verbosity);
  ov_core::Printer::setPrintLevel(verbosity);
  ov_msckf::VioManagerOptions options; options.print_and_load(parser);
  if(options.state_options.num_cameras!=1 || options.use_stereo)
    throw std::runtime_error("replay requires max_cameras: 1 and use_stereo: false");
  if(runtime_config.empty()) {
    // Preserve existing replay behavior. The new launcher uses explicit YAML.
    options.num_opencv_threads=1;
    options.use_multi_threading_subs=false; options.use_multi_threading_pubs=false;
  } else {
    cv::FileStorage runtime(runtime_config,cv::FileStorage::READ);
    if(!runtime.isOpened())throw std::runtime_error("cannot open runtime settings");
    runtime["input_wait_timeout_s"]>>input_wait_timeout_s;
    runtime["input_poll_ms"]>>input_poll_ms;
    if(!std::isfinite(input_wait_timeout_s)||input_wait_timeout_s<=0||input_poll_ms<1)
      throw std::runtime_error("invalid input polling configuration");
  }
  std::unique_ptr<fc_aiding::Updater> aiding;
  if(!aiding_config.empty()) {
    if(options.use_multi_threading_subs||options.use_multi_threading_pubs||options.state_options.do_calib_camera_timeoffset)
      throw std::runtime_error("FC aiding requires synchronous updates and fixed camera/IMU time offset");
    if(check_config) {fc_aiding::Options check(aiding_config);}
    else {
      if(aux_dir.empty()||aiding_log.empty())throw std::runtime_error("aiding needs --aux-dir and --aiding-log");
      aiding=std::make_unique<fc_aiding::Updater>(aiding_config,aux_dir,aiding_log);
    }
  }
  if(!parser->successful()) throw std::runtime_error("invalid calibration/config");
  if(check_config) {std::cout<<"Configuration parsed; no sensor processing or connection started.\n";return 0;}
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
    // Camera/MSCKF and FC sensor updates operate sequentially on one OpenVINS
    // state. Historical pose Jacobians also correct current biases/pose through
    // covariance. The normal runner never uses the standalone Python filter.
    if(aiding && vio.initialized_time()>=0 && aiding->update(vio.get_state()))
      vio.get_propagator()->invalidate_cache();
    double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    if(visual.is_open()){
      // Export the actual upstream tracking visualization, not synthetic trails.
      // This is diagnostic work outside the measured camera-update duration.
      auto history=vio.get_historical_viz_image();
      bool has_history=!history.empty();if(!has_history)history=img;
      const std::string filename=std::to_string(images)+".jpg";
      if(!cv::imwrite(viz_dir+"/"+filename,history,{cv::IMWRITE_JPEG_QUALITY,85}))
        throw std::runtime_error("cannot write tracking image");
      double tracks_time=-1;
      std::unordered_map<size_t,Eigen::Vector3d> points,uvd;
      vio.get_active_tracks(tracks_time,points,uvd);
      visual<<"{\"t\":"<<t<<",\"image\":\""<<filename<<"\",\"has_history\":"<<(has_history?"true":"false")
            <<",\"tracks_time\":"<<(std::isfinite(tracks_time)?std::to_string(tracks_time):"null")<<",\"features\":[";
      bool first=true;
      for(const auto &entry:uvd){
        auto point=points.find(entry.first);
        if(point==points.end() || !entry.second.allFinite() || !point->second.allFinite())continue;
        if(!first)visual<<",";first=false;
        visual<<"["<<entry.first;
        for(int j=0;j<3;j++)visual<<","<<entry.second(j);
        for(int j=0;j<3;j++)visual<<","<<point->second(j);
        visual<<"]";
      }
      visual<<"]}\n";
    }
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
