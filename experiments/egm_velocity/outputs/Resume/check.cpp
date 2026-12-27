#include <moveit/planning_scene/planning_scene.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <iostream>
#include "motion.hpp"
#include "anchor.hpp"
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
 if(!cart::admissible(q0))return 8;
 const auto goal=cart::endpoint();
 std::cout<<"Entry projections mm";
 for(int a:{0,1})std::cout<<" "<<cart::measure(q0,a,cart::fk(original_home,a)).s;
 std::cout<<"\n";
 double approachError=0,approachAngle=0,peak=0;
 double dist=10,worst=0,angle=0,margin=100;
 for(double grip:{0.,.5,1.}){
   for(auto j:model->getActiveJointModels()){
     if(j->getName().find("gripper")==0){
       auto b=j->getVariableBounds()[0];
       q.setJointPositions(j,std::vector<double>{b.min_position_+grip*(b.max_position_-b.min_position_)});
     }
   }
   for(int n=-101;n<473;n++){
     const double f=(101+n)/100.;
     auto qi=n<0?cart::interpolate(q0,goal,f):original_home;
     double proj[2]{};
     if(n<0)for(int a:{0,1}){
       cart::V dx=cart::fk(qi,a).p-cart::fk(cart::interpolate(q0,goal,f+.00001),a).p;
       peak=std::max(peak,dx.norm()/.00001*1.875/cart::duration);
       if(!(peak<10.))return 11;
     }
     for(int i=0;i<14;i++){
       if(n>=0)qi[i]+=grid::path[i/7][n][i%7];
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
       auto m=cart::measure(qi,a,cart::fk(original_home,a));
       proj[a]=m.s;
       if(n<0){
         const auto init=cart::fk(q0,a);
         auto end=cart::fk(goal,a);
         cart::V target=init.p+f*(end.p-init.p);
         auto targetR=Eigen::Quaterniond(init.R).slerp(f,Eigen::Quaterniond(end.R));
         approachError=std::max(approachError,(pose.p-target).norm());
         approachAngle=std::max(approachAngle,Eigen::AngleAxisd(targetR.toRotationMatrix().transpose()*pose.R).angle()/cart::deg);
         if(!(approachError<.45 && approachAngle<.15 && m.angle<.4 && m.off<.9 && m.s>89 && m.s<101))return 12;
         continue;
       }
       worst=std::max(worst,(m.d-cart::dir(a)*((n-24)*.25)).norm());
       angle=std::max(angle,m.angle);
       if(worst>.45||angle>.15)return 6;
     }
     if(std::abs(proj[0]-proj[1])>=1.4)return 13;
     collision_detection::CollisionRequest req;
     collision_detection::CollisionResult res;
     req.contacts=true; req.distance=true;
     scene.checkSelfCollision(req,res,q,scene.getAllowedCollisionMatrix());
     if(res.collision){for(auto &x:res.contacts)std::cerr<<x.first.first<<" "<<x.first.second<<"\n";return 5;}
     dist=std::min(dist,res.distance);
   }
 }
 std::cout<<"Approach mm/s bound "<<peak<<" chord error mm "<<approachError<<" angle deg "<<approachAngle<<"\nPASS 574 samples x 3 openings. min checked pair m "<<dist
          <<" min joint margin deg "<<margin*180/M_PI<<" max Cartesian error mm "<<worst<<" rotation deg "<<angle<<"\n";
}
