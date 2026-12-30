#pragma once
#include <Eigen/Geometry>
#include <array>
#include <memory>
#include <stdexcept>
#include <string>

namespace cart {
using Q = std::array<double,14>; // ROS chain order, radians, left first
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using J = Eigen::Matrix<double,6,7>;
using Rate = Eigen::Matrix<double,7,1>;
struct Pose { V p; M R; }; // world, metres
constexpr double degree = M_PI/180.;
inline void check(bool ok, const std::string& why) {
  if (!ok) throw std::runtime_error(why);
}
struct Model {
  struct Scene;
  std::shared_ptr<Scene> scene;
  Pose geometry[2][8];
  Q lo,hi;
  Model(const std::string& xml,const std::string& srdf);
  Pose fk(const Q& q,int a,J* jac=nullptr) const;
  void collision(const Q& q) const;
  double margin(const Q& q) const;
};
}
