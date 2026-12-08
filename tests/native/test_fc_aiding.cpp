// Deterministic tests of the SAME updater/state helper used by the live runner.
#include "FcAiding.h"
#include <Eigen/Eigenvalues>
#include <filesystem>
#include <iostream>
#include <stdexcept>
using namespace fc_aiding;
void require(bool ok, const char *why) { if(!ok) throw std::runtime_error(why); }
Eigen::Matrix3d skew(const Eigen::Vector3d &v) {
  Eigen::Matrix3d S; S << 0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0; return S;
}
std::shared_ptr<Pose> pose(double yaw, double z) {
  auto p=std::make_shared<Pose>(); Eigen::VectorXd v(7);
  v << 0,0,std::sin(yaw/2),std::cos(yaw/2),0,0,z;
  p->set_value(v); p->set_fej(v); return p;
}
int main(int argc, char **argv) {try {
  if(argc==3 && std::string(argv[1])=="--config") {Options o(argv[2]);return 0;}
  require(argc==2,"expected scratch directory");
  std::filesystem::path dir=argv[1];std::filesystem::create_directories(dir);
  auto a=pose(.2,1), b=pose(.6,3);
  PoseBracket single{{a},0}, pair{{a,b},.25};
  require(std::abs(pair.position().z()-1.5)<1e-12,"height interpolation");
  auto H=height_jacobian(pair);
  require(H.cols()==12 && H(0,5)==.75 && H(0,11)==.25,"height Jacobian weights");
  Eigen::Vector3d field(25,4,40);
  auto J=field_jacobian(single,field,false);
  require((J.leftCols(3)-skew(single.rotation()*field)).norm()<1e-7,"JPL field Jacobian sign");
  auto K=field_jacobian(pair,field,true);
  require((K.leftCols(3)+K.middleCols(6,3)-skew(pair.rotation(true)*field)).norm()<1e-7,"interpolated SO3 Jacobian");
  // Distinct first estimate: FEJ must not silently use the current rotation.
  a->set_value(pose(.9,1)->value());
  require((field_jacobian(single,field,true).leftCols(3)-skew(a->Rot_fej()*field)).norm()<1e-7,"FEJ linearization");
  require((field_jacobian(single,field,false)-field_jacobian(single,field,true)).norm()>1,"FEJ/current separation");
  ov_msckf::StateOptions opts; opts.num_cameras=1;opts.do_calib_camera_timeoffset=false;
  auto state=std::make_shared<State>(opts);state->_timestamp=1;
  require(!bracket(state,.5,.2),"reject unbracketed old measurement");
  require(bool(bracket(state,1,.2)),"allow exact current epoch");
  auto before=Helper::get_full_covariance(state);int n=before.rows();
  {std::ofstream f(dir/"barometer.csv");f<<"#timestamp,pressure\n1000000000,1013.25\n2000000000,1013.24\n3000000000,500\n4000000000,1013.25\n";}
  {std::ofstream f(dir/"compass.csv");f<<"#timestamp,mx,my,mz\n1000000000,25,4,40\n2000000000,25,4.1,40\n3000000000,1000,0,0\n4000000000,25,4,40\n";}
  Updater updater(TEST_AIDING_CONFIG,dir.string(),(dir/"events.csv").string());
  require(updater.update(state),"first auxiliary measurements initialize state");
  auto initialized=Helper::get_full_covariance(state);
  require(initialized.rows()==n+4,"datum and field live in shared covariance");
  require((initialized.topLeftCorner(n,n)-before).norm()<1e-12,"first measurement not fused twice");
  require(initialized.topRightCorner(n,4).norm()>0,"retain pose/nuisance cross covariance");
  require(!updater.update(state),"consume each measurement only once; keep future samples");
  require((Helper::get_full_covariance(state)-initialized).norm()<1e-12,"no double update");
  state->_timestamp=2;require(updater.update(state),"process buffered next epoch");
  auto corrected=Helper::get_full_covariance(state);
  require((corrected-corrected.transpose()).norm()<1e-10,"symmetric covariance");
  require(Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(corrected).eigenvalues().minCoeff()>-1e-10,"positive semidefinite covariance");
  state->_timestamp=3;require(!updater.update(state),"reject pressure/magnetic outliers");
  state->_timestamp=5;require(!updater.update(state),"reject stale measurements");
  std::ifstream log(dir/"events.csv");std::string events((std::istreambuf_iterator<char>(log)),{});
  require(events.find("rejected_innovation")!=std::string::npos,"pressure NIS gate");
  require(events.find("rejected_field_strength")!=std::string::npos,"magnetic strength gate");
  require(events.find("too_old")!=std::string::npos,"age rejection is observable");
  // Partial writes must wait for a newline rather than inventing a measurement.
  {std::ofstream f(dir/"partial.csv");f<<"1000000000,25";}
  SampleTail tail((dir/"partial.csv").string(),1);tail.peek();require(!tail.next,"partial row waits");
  {std::ofstream f(dir/"partial.csv",std::ios::app);f<<"\n";}
  tail.peek();require(tail.next && tail.next->value(0)==25,"completed row consumed");
  std::cout<<"FC aiding math, covariance, timestamps and rejection checks passed\n";return 0;
} catch(const std::exception &e) {std::cerr<<e.what()<<"\n";return 1;}}
