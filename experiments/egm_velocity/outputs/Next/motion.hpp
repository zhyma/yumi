#pragma once
#include "path.hpp"
#include <Eigen/Geometry>
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace cart {
using Q=std::array<double,14>;
using V=Eigen::Vector3d;
using M=Eigen::Matrix3d;
struct Pose {V p; M R;};
inline V dir(int a){return V(0,a?-.8:.8,.6);}
inline Pose fk(const Q& q,int a) {
  Pose T{V::Zero(),M::Identity()};
  constexpr int order[]{0,1,6,2,3,4,5};
  for(int j=0;j<8;j++){
    auto& b=grid::geometry[a][j];
    T.p+=T.R*V(b[0],b[1],b[2]);
    T.R=T.R*Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(b+3);
    if(j<7)T.R=T.R*Eigen::AngleAxisd(q[a*7+order[j]],V::UnitZ());
  }
  T.p*=1000.;
  return T;
}
struct Measure {double s,off,angle; V d;};
inline Measure measure(const Q& q,int a,const Pose& home){
  auto T=fk(q,a);
  V d=T.p-home.p;
  double s=d.dot(dir(a));
  return {s,(d-s*dir(a)).norm(),Eigen::AngleAxisd(home.R.transpose()*T.R).angle()*180/M_PI,d};
}
inline int index(double s){
  if(!std::isfinite(s)||s< -6||s>=112)throw std::runtime_error("outside plan");
  return static_cast<int>(std::floor(4*(s+6)));
}
inline double tangent(int a,int j,double s){
  auto& p=grid::path[a]; int n=index(s);
  return (p[n+1][j]-p[n][j])*4;
}
inline double delta(int a,int j,double s){
  return grid::path[a][index(s)][j]+(s+.25*(24-index(s)))*tangent(a,j,s);
}
}
