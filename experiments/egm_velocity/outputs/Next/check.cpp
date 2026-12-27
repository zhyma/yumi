#include <moveit/planning_scene/planning_scene.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <iostream>
#include "motion.hpp"
int main(int argc,char**argv){
 if(argc!=2)return 1;
 auto urdf=urdf::parseURDFFile("yumi.urdf");
 auto srdf=std::make_shared<srdf::Model>();
 if(!urdf || !srdf->initFile(*urdf,argv[1]))return 2;
 auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
 planning_scene::PlanningScene scene(model);
 auto &q=scene.getCurrentStateNonConst();
 q.setToDefaultValues();
 cart::Q q0{};std::string name;double x,y;
 std::map<std::string,double> values;
 while(std::cin>>name>>x>>y)values[name]=x;
 std::array<std::string,14> keys;
 if(values.size()!=14)return 3;
 for(int i=0;i<14;++i){
   keys[i]="yumi_joint_"+std::to_string(i%7+1)+(i<7?"_l":"_r");
   q0[i]=values.at(keys[i])*M_PI/180;
 }
 double dist=10,worst=0,angle=0,margin=100;
 for(double grip:{0.,.5,1.}){
   for(auto j:model->getActiveJointModels()){
     if(j->getName().find("gripper")==0){
       auto b=j->getVariableBounds()[0];
       q.setJointPositions(j,std::vector<double>{b.min_position_+grip*(b.max_position_-b.min_position_)});
     }
   }
   for(int n=0;n<473;n++){
     cart::Q qi=q0;
     for(int i=0;i<14;i++){
       qi[i]+=grid::path[i/7][n][i%7];
       auto b=model->getVariableBounds(keys[i]);
       margin=std::min({margin,b.max_position_-qi[i],qi[i]-b.min_position_});
       q.setVariablePosition(keys[i],qi[i]);
     }
     q.update();
     if(!q.satisfiesBounds()||margin<2*M_PI/180.)return 4;
     for(int a:{0,1}){
       auto pose=cart::fk(qi,a);
       auto& g=q.getGlobalLinkTransform(a?"gripper_r_base":"gripper_l_base");
       auto base=q.getGlobalLinkTransform("yumi_base_link").inverse()*g;
       if((pose.p-base.translation()*1000).norm()>1e-5 || (pose.R-base.linear()).norm()>1e-6)return 7;
       auto m=cart::measure(qi,a,cart::fk(q0,a));
       worst=std::max(worst,(m.d-cart::dir(a)*((n-24)*.25)).norm());
       angle=std::max(angle,m.angle);
       if(worst>.45||angle>.15)return 6;
     }
     collision_detection::CollisionRequest req;
     collision_detection::CollisionResult res;
     req.contacts=true; req.distance=true;
     scene.checkSelfCollision(req,res,q,scene.getAllowedCollisionMatrix());
     if(res.collision){for(auto &x:res.contacts)std::cerr<<x.first.first<<" "<<x.first.second<<"\n";return 5;}
     dist=std::min(dist,res.distance);
   }
 }
 std::cout<<"PASS 473 samples x 3 openings. min checked pair m "<<dist
          <<" min joint margin deg "<<margin*180/M_PI<<" max Cartesian error mm "<<worst<<" rotation deg "<<angle<<"\n";
}
