// Capture acquisition timestamps, not callback arrival time, for VIO replay.
// Keep raw pose frame metadata so world truth can be composed explicitly later.
#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <google/protobuf/util/json_util.h>
#include <opencv2/opencv.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <mutex>
#include <thread>
#include <chrono>
#include <atomic>
namespace fs=std::filesystem;
int64_t stamp(const gz::msgs::Header &h){return h.stamp().sec()*1000000000LL+h.stamp().nsec();}
class Recorder {
 public:
 fs::path root;std::ofstream images,imu,poses,world,arrivals;
 std::mutex lock;size_t nc=0,ni=0,np=0,nw=0;std::atomic<bool> failed{false};
 Recorder(fs::path p):root(p){
  fs::create_directories(root/"mav0/cam0/data");fs::create_directories(root/"mav0/imu0");
  images.open(root/"mav0/cam0/data.csv");imu.open(root/"mav0/imu0/data.csv");
  poses.open(root/"poses.jsonl");world.open(root/"world-poses.jsonl");arrivals.open(root/"arrivals.csv");
  if(!images||!imu||!poses||!world||!arrivals)throw std::runtime_error("cannot open recorder files");
  images<<"#timestamp [ns],filename\n";imu<<"#timestamp [ns],wx,wy,wz,ax,ay,az\n"<<std::setprecision(17);
  arrivals<<"sensor,sample_ns,receive_monotonic_ns\n";
 }
 void arrival(const char *type,int64_t t){
  auto now=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  arrivals<<type<<","<<t<<","<<now<<"\n";
 }
 void camera(const gz::msgs::Image &m){try{
  std::lock_guard<std::mutex> guard(lock);auto t=stamp(m.header());arrival("camera",t);
  if(m.pixel_format_type()!=gz::msgs::RGB_INT8 || m.step()<m.width()*3 || m.data().size()<m.step()*m.height())
   throw std::runtime_error("unsupported image layout");
  cv::Mat rgb(m.height(),m.width(),CV_8UC3,const_cast<char*>(m.data().data()),m.step()),gray;
  cv::cvtColor(rgb,gray,cv::COLOR_RGB2GRAY);
  auto name=std::to_string(t)+".png";
  if(!cv::imwrite((root/"mav0/cam0/data"/name).string(),gray))throw std::runtime_error("image save failed");
  images<<t<<","<<name<<"\n";images.flush();++nc;
 }catch(const std::exception &e){std::cerr<<e.what()<<"\n";failed=true;}}
 void inertial(const gz::msgs::IMU &m){
  std::lock_guard<std::mutex> guard(lock);auto t=stamp(m.header());arrival("imu",t);
  auto g=m.angular_velocity();auto a=m.linear_acceleration();
  imu<<t<<","<<g.x()<<","<<g.y()<<","<<g.z()<<","<<a.x()<<","<<a.y()<<","<<a.z()<<"\n";++ni;if(ni%10==0)imu.flush();
 }
 void pose(const gz::msgs::Pose_V &m,bool is_world){
  std::lock_guard<std::mutex> guard(lock);std::string json;
  auto status=google::protobuf::util::MessageToJsonString(m,&json);
  if(!status.ok()){failed=true;return;}
  (is_world?world:poses)<<json<<"\n";
  if(is_world)++nw;else ++np;
 }
};
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("usage: record_sensors output_directory wall_seconds");
 double seconds=std::stod(argv[2]);if(seconds<=0||seconds>3600)throw std::runtime_error("invalid duration");
 Recorder r(argv[1]);gz::transport::Node node;
 const std::string imutopic="/world/vio_lab/model/iris_with_ardupilot/model/iris_with_standoffs/link/imu_link/sensor/imu_sensor/imu";
 std::function<void(const gz::msgs::Pose_V&)> local=[&](const auto&m){r.pose(m,false);};
 std::function<void(const gz::msgs::Pose_V&)> world=[&](const auto&m){r.pose(m,true);};
 if(!node.Subscribe("/vio/camera",&Recorder::camera,&r)||!node.Subscribe(imutopic,&Recorder::inertial,&r)||
    !node.Subscribe("/model/iris_with_ardupilot/model/iris_with_standoffs/pose",local)||
    !node.Subscribe("/world/vio_lab/dynamic_pose/info",world))throw std::runtime_error("subscription failed");
 std::this_thread::sleep_for(std::chrono::milliseconds(int(seconds*1000)));
 // Stop subscriptions before reading counts and closing files.
 node.Unsubscribe("/vio/camera");node.Unsubscribe(imutopic);
 node.Unsubscribe("/model/iris_with_ardupilot/model/iris_with_standoffs/pose");node.Unsubscribe("/world/vio_lab/dynamic_pose/info");
 std::lock_guard<std::mutex> guard(r.lock);
 std::cout<<"camera="<<r.nc<<" imu="<<r.ni<<" local_pose="<<r.np<<" world_pose="<<r.nw<<"\n";
 r.images.flush();r.imu.flush();r.poses.flush();r.world.flush();r.arrivals.flush();
 std::ofstream(r.root/"capture.done")<<(r.failed?"failed":"complete")<<"\n";
 return r.failed||!r.nc||!r.ni||!r.np||!r.nw?3:0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 2;}}
