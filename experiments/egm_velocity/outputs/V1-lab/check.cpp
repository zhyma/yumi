#include <moveit/planning_scene/planning_scene.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <iostream>
int main(int argc,char**argv){
 auto urdf=urdf::parseURDFFile("yumi.urdf");
 auto srdf=std::make_shared<srdf::Model>();
 if(!urdf || !srdf->initFile(*urdf,argv[1]))return 2;
 auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
 planning_scene::PlanningScene scene(model);
 auto &q=scene.getCurrentStateNonConst();
 q.setToDefaultValues();
 std::map<std::string,std::pair<double,double>> path;
 std::string key;double a,b;
 while(std::cin>>key>>a>>b)path[key]={a,b};
 if(path.size()!=14 || argc!=2)return 3;
 double dist=10, travel=0;
 for(double grip:{0.,0.5,1.}){
  std::map<std::string,Eigen::Vector3d> p0;
  for(int i=0;i<625;++i){
   for(auto [k,ab]:path) {
     double d = k=="yumi_joint_6_l" ? (i%25-12)*0.25 :
                k=="yumi_joint_6_r" ? (i/25-12)*0.25 : 0;
     q.setVariablePosition(k,(ab.first+d)*M_PI/180.);
   }
   for(auto j:model->getActiveJointModels()){
    auto k=j->getName();
    if(k.find("gripper")==0){
     auto limit=j->getVariableBounds()[0];
     q.setJointPositions(j,std::vector<double>{limit.min_position_+grip*(limit.max_position_-limit.min_position_)});
    }
   }
   q.update();
   if(!q.satisfiesBounds()){std::cerr<<"out of bounds\n";return 4;}
   collision_detection::CollisionRequest req;
   collision_detection::CollisionResult res;
   req.contacts=true; req.distance=true;
   scene.checkSelfCollision(req,res,q,scene.getAllowedCollisionMatrix());
   if(res.collision){for(auto &x:res.contacts)std::cerr<<x.first.first<<" "<<x.first.second<<"\n";return 5;}
   dist=std::min(dist,res.distance);
   for(auto link:model->getLinkModelsWithCollisionGeometry()){
    std::string k=link->getName();
    if(k.find("gripper")!=0)continue;
    Eigen::Vector3d p=q.getGlobalLinkTransform(k).translation();
    if(i==0)p0[k]=p;
    travel=std::max(travel,(p-p0[k]).norm());
   }
  }
 }
 std::cout<<"PASS 25 x 25 J6 points x 3 openings. Min checked pair m "<<dist<<" max gripper link displacement from grid corner m "<<travel<<"\n";
}
