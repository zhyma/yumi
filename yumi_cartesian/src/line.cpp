// FK and resolved-rate control adapted from Round2-050/motion.hpp.
// All joint arrays here use ROS chain order, including the Jacobian columns.
#include "model.hpp"
#include <Eigen/Cholesky>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <algorithm>
#include <vector>

namespace cart {
Pose Model::fk(const Q& q,int a,J* jac) const {
  Pose T{V::Zero(),M::Identity()};
  std::array<V,7> axes,centres;
  for(int j=0;j<8;j++){
    const auto& b=geometry[a][j];
    T.p+=T.R*b.p;
    T.R=T.R*b.R;
    if(j<7){
      axes[j]=T.R.col(2); centres[j]=T.p;
      T.R=T.R*Eigen::AngleAxisd(q[a*7+j],V::UnitZ());
    }
  }
  if(jac) for(int i=0;i<7;i++){
    jac->col(i).head<3>()=axes[i].cross(T.p-centres[i]);
    jac->col(i).tail<3>()=axes[i];
  }
  return T;
}
double Model::margin(const Q& q) const {
  double m=1e9;
  for(int i=0;i<14;++i){
    check(std::isfinite(q[i]),"non-finite feedback");
    m=std::min({m,q[i]-lo[i],hi[i]-q[i]});
  }
  return m/degree;
}
using Twist=Eigen::Matrix<double,6,1>;
using Mat=Eigen::Matrix<double,6,6>;
Rate solve(const J& jac,const Twist& twist) {
  Eigen::Matrix<double,7,6> jt=jac.transpose();
  Mat A=jac*jt;
  auto ld=A.ldlt();
  check(ld.info()==Eigen::Success && ld.isPositive() && ld.rcond()>5e-4,
        "ill-conditioned Jacobian");
  A.diagonal().array()+=1e-10;
  Rate u=jt*A.ldlt().solve(twist);
  check(u.allFinite(),"non-finite rate");
  return u;
}
struct Sample {
  Q q;
  Rate u;
  double x,v;
};
struct Leg {
  static constexpr double dt=.01;
  Model model;
  Pose home,left;
  std::vector<Sample> path;
  double duration,margin=1e9,peak=0,acc=0,travel=0;
  bool retract, repeat10, repeat30;
  Leg(const Model& m,Q q,double mm,double speed,bool repeat=false,bool fast=false)
      :model(m),retract(mm<0),repeat10(repeat),repeat30(fast) {
    check(!(repeat10 && repeat30),"conflicting profiles");
    check(repeat30 ? (mm==100 && speed==30) : repeat10 ? (mm==100 && speed==10) :
          (mm>=-14 && mm<=100 && std::abs(mm)>=1 && speed>=.5 && speed<=4),
          "distance or speed outside experiment bounds");
    check(model.margin(q)>2.25,"initial margin <=2.25 deg");
    home=model.fk(q,1);
    left=model.fk(q,0);
    check(build(q,mm,speed),"path too close to joint limit");
    for(size_t n=0;n<path.size();n++){
      auto& s=path[n];
      margin=std::min(margin,model.margin(s.q));
      auto pose=model.fk(s.q,1);
      check((pose.p-home.p-.001*s.x*V::UnitX()).norm()<1e-5 &&
          (pose.R-home.R).norm()<1e-4,"path integration error");
      peak=std::max(peak,s.u.cwiseAbs().maxCoeff()/degree);
      if(n) acc=std::max(acc,(s.u-path[n-1].u).cwiseAbs().maxCoeff()/(dt*degree));
      for(int i=7;i<14;++i) travel=std::max(travel,std::abs(s.q[i]-q[i])/degree);
      // Leave 20% headroom for online pose and posture feedback on every axis.
      check(peak<(repeat30 ? 8.0 : repeat10 ? 4.0 : .80),"planned joint velocity limit");
      check(acc<5.,"planned acceleration >=5 deg/s^2");
      check(travel<50.,"planned joint excursion >=50 deg");
      if(repeat30 || repeat10 || n%5==0 || n+1==path.size()) model.collision(s.q);
    }
  }
  bool build(Q q,double mm,double speed){
    path.clear();
    // Raised cosine velocity edges. Integral is exactly the requested distance.
    // Keep planned joint acceleration below 5 deg/s^2 with a full-speed plateau.
    const double ramp=std::min(repeat30 ? 2.2 : 1.,std::abs(mm)/speed);
    const double cruise=std::abs(mm)/speed;
    duration=cruise+ramp;
    auto edge=[&](double t){
      double z=std::clamp(t,0.,ramp);
      return .5*(z-ramp/M_PI*std::sin(M_PI*z/ramp))+std::max(0.,t-ramp);
    };
    auto offset=[&](double t){return std::copysign(speed,mm)*(edge(t)-edge(t-cruise));};
    auto tangent=[&](const Q& pos)->Rate{
      J jac;
      model.fk(pos,1,&jac);
      Twist dir=Twist::Zero();
      dir[0]=.001;
      return solve(jac,dir);
    };
    for(int i=0;;++i){
      if(model.margin(q)<=2.25) return false;
      double t=std::min(i*dt,duration), x=offset(t);
      double v=std::copysign(speed,mm)*.5*(1-std::cos(M_PI*std::min({t,ramp,duration-t})/ramp));
      Rate u=tangent(q);
      path.push_back({q,u*v,x,v});
      if(t>=duration) break;
      double dx=offset(std::min(t+dt,duration))-x;
      Q mid=q;
      for(int j=0;j<7;++j) mid[j+7]+=.5*dx*u[j];
      u=tangent(mid);
      for(int j=0;j<7;++j) q[j+7]+=dx*u[j];
    }
    return true;
  }
  // Time is measured from the start of one leg. Reversing the same samples
  // preserves the redundant posture as well as the Cartesian line.
  auto command(const Q& q,double time,bool reverse) const {
    check(std::isfinite(time) && time>=0 && time<=duration+.01 && !(reverse && retract),"leg time");
    check(model.margin(q)>2.,"live joint margin <=2 deg");
    double t=std::min(time,duration);
    if(reverse) t=duration-t;
    size_t i=std::min(size_t(t/dt),path.size()-2);
    const auto& a=path[i];
    const auto& b=path[i+1];
    double f=std::clamp((t-i*dt)/std::min(dt,duration-i*dt),0.,1.);
    double sign=reverse?-1.:1.;
    const double x=(1-f)*a.x+f*b.x, v=sign*((1-f)*a.v+f*b.v);
    Rate feed=sign*((1-f)*a.u+f*b.u),bias;
    for(int k=0;k<14;++k){
      double e=(1-f)*a.q[k]+f*b.q[k]-q[k];
      check(std::abs(e)<(k<7?.08:.20)*degree,"joint tracking deviation");
      if(k>=7) bias[k-7]=2*e;
    }
    J jac;
    auto cur=model.fk(q,1,&jac);
    V error=home.p+.001*x*V::UnitX()-cur.p;
    Eigen::AngleAxisd aa(home.R*cur.R.transpose());
    double drift=1000*(model.fk(q,0).p-left.p).norm();
    check(drift<.5 && error.norm()<.001 && std::abs(aa.angle())<.5*degree,
          "left drift or Cartesian tracking error");
    Twist correction;
    correction.head<3>()=4.*error;
    correction.tail<3>()=4.*aa.angle()*aa.axis();
    Rate u=feed+bias+solve(jac,correction-jac*bias);
    check(u.allFinite() && u.cwiseAbs().maxCoeff()<(repeat30 ? 9.80 : repeat10 ? 4.90 : .98)*degree,
          "live joint velocity limit");
    Q out{};
    for(int k=0;k<7;++k) out[7+k]=u[k];
    return std::make_tuple(out,home.p.x()*1000+x,v,cur.p.x()*1000,cur.p.y()*1000,
        cur.p.z()*1000,error.tail<2>().norm()*1000,aa.angle()/degree,drift,error.norm()*1000);
  }
};
}
namespace py=pybind11;
PYBIND11_MODULE(line_core,m){
  using namespace cart;
  py::class_<Model>(m,"Model")
    .def(py::init<const std::string&,const std::string&>())
    .def("check_alignment",[](const Model& m,const Q& q){
      const double margin=m.margin(q);
      check(margin>2.25,"position approach too close to joint limit");
      m.collision(q);
      return margin;
    })
    .def("pose",[](const Model& m,const Q& q,bool right){
      auto pose=m.fk(q,right);
      Eigen::Quaterniond r(pose.R);
      return std::array<double,7>{pose.p.x()*1000,pose.p.y()*1000,pose.p.z()*1000,
                                  r.x(),r.y(),r.z(),r.w()};
    });
  py::class_<Leg>(m,"Leg")
    .def(py::init<const Model&,Q,double,double,bool,bool>(), py::arg("model"), py::arg("q"),
         py::arg("mm"), py::arg("speed"), py::arg("repeat10")=false, py::arg("repeat30")=false)
    .def_readonly("duration",&Leg::duration).def_readonly("margin",&Leg::margin)
    .def_readonly("peak",&Leg::peak).def_readonly("acc",&Leg::acc)
    .def_readonly("travel",&Leg::travel)
    .def_property_readonly("end",[](const Leg& l){ return l.path.back().q; })
    .def("command",&Leg::command);
}
