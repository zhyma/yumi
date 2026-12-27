#include <moveit/planning_scene/planning_scene.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <iostream>
#include "motion.hpp"
#include "standstill.hpp"
int main(int argc,char**argv){
 if(argc!=2)return 1;
 auto urdf=urdf::parseURDFFile("yumi.urdf");
 auto srdf=std::make_shared<srdf::Model>();
 if(!urdf || !srdf->initFile(*urdf,argv[1]))return 2;
 auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
 planning_scene::PlanningScene scene(model);
 auto &q=scene.getCurrentStateNonConst();
 q.setToDefaultValues();
 cart::Q home{};std::string name;double x,y;
 std::map<std::string,double> values;
 while(std::cin>>name>>x>>y)values[name]=x;
 std::array<std::string,14> keys;
 if(values.size()!=14)return 3;
 for(int i=0;i<14;i++){
   keys[i]="yumi_joint_"+std::to_string(i%7+1)+(i<7?"_l":"_r");
   home[i]=values.at(keys[i])*cart::degree;
 }
 cart::Pose base[]={cart::fk(home,0),cart::fk(home,1)};
 double dist=10,worst=0,angle=0,margin=100,peak=0,acc=0,travel=0;
 unsigned samples=0;
 for(auto profile:{cart::Profile{},cart::Profile{10.17,11.67},cart::Profile{10.17,11.83},
                   cart::Profile{10.33,11.67},cart::Profile{10.33,11.83}}){
   auto qi=home;
   cart::Q prev{};
   constexpr double dt=.01;
   for(int n=0;n*dt<profile.finish()+.05;n++){
     cart::Q vel{};
     for(int a=0;a<2;a++){
       auto ref=profile.at(n*dt,a);
       auto cur=cart::fk(qi,a);
       auto u=cart::rate(qi,a,base[a],ref);
       worst=std::max(worst,(cur.p-base[a].p-ref.d).norm());
       angle=std::max(angle,Eigen::AngleAxisd(base[a].R.transpose()*cur.R).angle()/cart::degree);
       if(worst>.15||angle>round2::kAngleLimitDeg||ref.v.norm()>10.001)return 6;
       for(int j=0;j<7;j++){
         int i=7*a+j;
         auto b=model->getVariableBounds(keys[i]);
         margin=std::min({margin,b.max_position_-qi[i],qi[i]-b.min_position_});
         peak=std::max(peak,std::abs(u[j])/cart::degree);
         acc=std::max(acc,std::abs(u[j]-prev[i])/dt/cart::degree);
         travel=std::max(travel,std::abs(qi[i]-home[i])/cart::degree);
         if(margin<2*cart::degree||peak>=3.2||acc>=10||travel>=10.5||std::abs(u[j])>=b.max_velocity_) {
           std::cerr<<"axis "<<i<<" margin "<<margin/cart::degree<<" peak "<<peak<<" acc "<<acc<<" travel "<<travel<<"\n";return 4;
         }
         vel[i]=u[j];
       }
     }
     if(n%4==0 || n*dt>=profile.finish()){
       for(int i=0;i<14;i++)q.setVariablePosition(keys[i],qi[i]);
       for(double grip:{0.,.5,1.}){
         for(auto j:model->getActiveJointModels())if(j->getName().find("gripper")==0){
           auto b=j->getVariableBounds()[0];
           q.setJointPositions(j,std::vector<double>{b.min_position_+grip*(b.max_position_-b.min_position_)});
         }
         q.update();
         if(!q.satisfiesBounds())return 4;
         for(int a=0;a<2;a++){
           auto pose=cart::fk(qi,a);
           auto& g=q.getGlobalLinkTransform(a?"gripper_r_base":"gripper_l_base");
           auto rel=q.getGlobalLinkTransform("yumi_base_link").inverse()*g;
           if((pose.p-rel.translation()*1000).norm()>1e-5 || (pose.R-rel.linear()).norm()>1e-6)return 7;
         }
         collision_detection::CollisionRequest req;
         collision_detection::CollisionResult res;
         req.distance=(n%40==0);
         scene.checkSelfCollision(req,res,q,scene.getAllowedCollisionMatrix());
         if(res.collision)return 5;
         if(req.distance)dist=std::min(dist,res.distance);
         ++samples;
       }
     }
     for(int i=0;i<14;i++)qi[i]+=vel[i]*dt;
     prev=vel;
   }
   for(int a=0;a<2;a++)if((cart::fk(qi,a).p-base[a].p).norm()>.15)return 8;
 }
 std::cout<<"PASS Round2 samples "<<samples<<" min checked pair m "<<dist
          <<" min joint margin deg "<<margin/cart::degree<<" max Cartesian error mm "<<worst<<" rotation deg "<<angle
          <<" peak deg/s "<<peak<<" accel deg/s2 "<<acc<<" travel deg "<<travel<<"\n";
}
