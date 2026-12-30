// Adapted from experiments/egm_velocity/outputs/Round2-050/check.cpp.
#include "model.hpp"
#include <moveit/planning_scene/planning_scene.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>

namespace cart {
struct Model::Scene {
  std::shared_ptr<planning_scene::PlanningScene> planning;
  std::array<std::string,14> names;
};

Model::Model(const std::string& xml,const std::string& srdf):scene(std::make_shared<Scene>()) {
  auto urdf=urdf::parseURDF(xml);
  auto semantic=std::make_shared<srdf::Model>();
  check(urdf && semantic->initFile(*urdf,srdf),"URDF/SRDF");
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,semantic);
  check(model->getModelFrame()=="world","expected world frame");
  scene->planning=std::make_shared<planning_scene::PlanningScene>(model);
  auto& state=scene->planning->getCurrentStateNonConst();
  state.setToDefaultValues();
  state.update();
  const auto& body=state.getGlobalLinkTransform("yumi_body");
  check(body.linear().isApprox(M::Identity()),"unexpected world orientation");
  constexpr int order[]={1,2,7,3,4,5,6};
  for(int a=0;a<2;++a) for(int j=0;j<8;++j) {
    std::string side=a?"r":"l";
    std::string key=j==7?"yumi_link_7_"+side+"_joint":
      "yumi_joint_"+std::to_string(order[j])+"_"+side;
    auto joint=urdf->getJoint(key);
    check(bool(joint),"missing "+key);
    const auto& t=joint->parent_to_joint_origin_transform;
    auto& b=geometry[a][j];
    b.p=V(t.position.x,t.position.y,t.position.z);
    if(j==0) b.p+=body.translation();
    b.R=Eigen::Quaterniond(t.rotation.w,t.rotation.x,t.rotation.y,t.rotation.z).toRotationMatrix();
    if(j==7) continue;
    check(joint->axis.z==1 && joint->axis.x==0 && joint->axis.y==0,"joint axis");
    int i=7*a+j;
    scene->names[i]=key;
    const auto& bounds=model->getVariableBounds(key);
    check(bounds.position_bounded_ && bounds.max_velocity_>degree,"missing bounds");
    lo[i]=bounds.min_position_;
    hi[i]=bounds.max_position_;
  }
}
void Model::collision(const Q& q) const {
  auto& planning=*scene->planning;
  auto& s=planning.getCurrentStateNonConst();
  for(int i=0;i<14;++i) s.setVariablePosition(scene->names[i],q[i]);
  s.update();
  for(int a=0;a<2;++a) {
    auto p=fk(q,a);
    const auto& g=s.getGlobalLinkTransform(a?"gripper_r_base":"gripper_l_base");
    check((g.translation()-p.p).norm()<1e-8 && (g.linear()-p.R).norm()<1e-7,"FK disagreement");
  }
  for(double l:{0.,.5,1.}) for(double r:{0.,.5,1.}) {
    for(auto j:s.getRobotModel()->getActiveJointModels()) {
      if(j->getName().find("gripper_")!=0) continue;
      const auto& b=j->getVariableBounds()[0];
      double grip=j->getName().find("gripper_r")==0?r:l;
      s.setJointPositions(j,std::vector<double>{b.min_position_+grip*(b.max_position_-b.min_position_)});
    }
    s.update();
    check(s.satisfiesBounds(),"MoveIt bounds");
    collision_detection::CollisionRequest req;
    collision_detection::CollisionResult res;
    planning.checkSelfCollision(req,res,s,planning.getAllowedCollisionMatrix());
    check(!res.collision,"MoveIt self collision");
  }
}
}
