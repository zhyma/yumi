#pragma once
#include "path.hpp"
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace cart {
using Q=std::array<double,14>;
using V=Eigen::Vector3d;
using M=Eigen::Matrix3d;
using J=Eigen::Matrix<double,6,7>;
using Rate=Eigen::Matrix<double,7,1>;
struct Pose {V p; M R;};
constexpr double degree=M_PI/180.;
inline Pose fk(const Q& q,int a,J* jac=nullptr) {
  Pose T{V::Zero(),M::Identity()};
  std::array<V,7> axes,centres;
  constexpr int order[]{0,1,6,2,3,4,5};
  for(int j=0;j<8;j++){
    auto& b=grid::geometry[a][j];
    T.p+=T.R*V(b[0],b[1],b[2]);
    T.R=T.R*Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(b+3);
    if(j<7){
      int i=order[j];
      axes[i]=T.R.col(2);centres[i]=T.p;
      T.R=T.R*Eigen::AngleAxisd(q[a*7+i],V::UnitZ());
    }
  }
  if(jac)for(int i=0;i<7;i++){
    jac->col(i).head<3>()=axes[i].cross(T.p-centres[i]);
    jac->col(i).tail<3>()=axes[i];
  }
  T.p*=1000.;
  return T;
}
struct Ref {V d=V::Zero(),v=V::Zero();};
struct Profile {
  // Commands S and T are time stamped on receipt. Reverse legs use
  // the actual interval lengths so the integral closes on both arms.
  double speed=10.25,turn=11.75;
  static constexpr double ramp=.85;
  Ref at(double t,int a)const{
    Ref x;
    auto pulse=[&](double from,double to,const V& v){
      auto edge=[&](double dt,double sign){
        if(dt<=0)return;
        double u=std::min(1.,dt/ramp);
        x.v+=sign*u*v;
        x.d+=sign*(dt<=ramp?.5*dt*u:dt-.5*ramp)*v;
      };
      edge(t-from,1.);edge(t-to,-1.);
    };
    const V X(8,0,0),Y(0,a?-9:6,0),B(0,a?-6:10,0),Z(0,0,a?7:8);
    pulse(a?4.:0.,a?7.:3.,X);
    pulse(8.,speed,Y);pulse(speed,turn,B);pulse(turn,turn+3.,Z);
    double back=turn+4.2,corner=back+3.,sw=corner+(turn-speed),last=sw+(speed-8.);
    pulse(back,corner,-Z);pulse(corner,sw,-B);pulse(sw,last,-Y);
    pulse(last,last+3.,-X);
    return x;
  }
  double finish()const{return turn+7.2+(turn-8.)+3.+ramp;}
};
inline Rate rate(const Q& q,int a,const Pose& home,const Ref& x){
  J jac;
  auto pose=fk(q,a,&jac);
  Eigen::Matrix<double,6,1> twist=Eigen::Matrix<double,6,1>::Zero();
  twist.head<3>()=(x.v+4.*(x.d-(pose.p-home.p)))*.001;
  Eigen::Matrix<double,6,6> A=jac*jac.transpose();
  auto solver=A.ldlt();
  if(solver.info()!=Eigen::Success || !solver.isPositive() || solver.rcond()<.0005)
    throw std::runtime_error("ill-conditioned Jacobian");
  Rate u=jac.transpose()*solver.solve(twist);
  if(!u.allFinite() || u.cwiseAbs().maxCoeff()>=3.2*degree)
    throw std::runtime_error("joint rate");
  return u;
}
}
