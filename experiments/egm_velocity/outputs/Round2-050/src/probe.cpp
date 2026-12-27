// One supervised Cartesian experiment. No DDS, no network command subscriber, no replay.
#include "yumi_egm_hw/yumi_egm_system.hpp"
#include "motion.hpp"
#include "standstill.hpp"
#include <sys/poll.h>
#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <map>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using HW = yumi_egm_hw::YumiEgmSystem;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
constexpr double rad = M_PI/180.;
static void require(bool ok, const char* msg) {if(!ok) throw std::runtime_error(msg);}
static double elapsed(Clock::time_point t) {
  return std::chrono::duration<double>(Clock::now()-t).count();
}
static std::string key(int i) {
  return "yumi_joint_"+std::to_string(i%7+1)+(i<7?"_l":"_r");
}
static bool permit(bool armed,char expected=0) {
  pollfd fd{STDIN_FILENO,POLLIN,0};
  require(poll(&fd,1,0)>=0,"poll");
  require(!(fd.revents & (POLLERR|POLLNVAL|POLLHUP)),"supervisor lost");
  if (!(fd.revents & POLLIN)) return false;
  char c=0;
  require(read(0,&c,1)==1 && (armed ? expected!=0 && c==expected : c=='G'),"supervisor abort");
  return true;
}
static int run(bool live, HW& hw) {
  hardware_interface::HardwareComponentParams p;
  p.logger=rclcpp::get_logger("v1_probe");
  p.clock=std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  auto& info=p.hardware_info;
  info.name="CartProbe"; info.type="system";
  info.hardware_parameters={{"probe",live?"bench":"simulation"},
    {"robot_ip",live?"192.168.125.1":"127.0.0.1"},
    {"egm_left_port",live?"6510":"26510"},{"egm_right_port",live?"6511":"26511"},
    {"max_speed_deg_s","3.2"},{"command_timeout_ms","40"},
    {"feedback_timeout_ms","35"},{"activation_timeout_ms",live?"90000":"5000"}};
  std::ifstream file("reference.txt");
  std::map<std::string,double> baseline;
  std::string name; double value, unused;
  while(file>>name>>value>>unused) baseline.emplace(name,value);
  require(baseline.size()==14,"invalid reference");
  std::vector<std::string> claims;
  for(int i=0;i<14;i++) {
    hardware_interface::ComponentInfo j;
    j.name=key(i); j.type="joint";
    hardware_interface::InterfaceInfo pos{},vel{};
    pos.name="position";vel.name="velocity";
    j.command_interfaces={pos,vel};j.state_interfaces={pos,vel};
    info.joints.push_back(j);
    claims.push_back(key(i)+"/velocity");
    auto& limit=info.limits[j.name];
    limit.has_position_limits=true;
    limit.min_position=(baseline.at(j.name)-11.)*rad;
    limit.max_position=(baseline.at(j.name)+11.)*rad;
    limit.has_velocity_limits=true; limit.max_velocity=3.2*rad;
  }
  const rclcpp_lifecycle::State state(0,"probe");
  require(hw.init(p)==CallbackReturn::SUCCESS,"init");
  auto states=hw.on_export_state_interfaces();
  auto commands=hw.on_export_command_interfaces();
  require(states.size()==28 && commands.size()==28,"interfaces");
  require(hw.on_configure(state)==CallbackReturn::SUCCESS,"bind");
  std::cout<<"BOUND"<<std::endl;
  require(hw.on_activate(state)==CallbackReturn::SUCCESS,"activation");
  HW::State first=hw.sample(), s=first;
  auto early=first.q, low=early, high=early;
  const auto activated=Clock::now();
  auto validate=[&](const HW::State& now) {
    require(!now.failed && !now.braking,"feedback failed or brake latched");
    for(int i=0;i<14;i++) {
      require(std::abs(now.q[i]/rad-baseline.at(key(i)))<=round2::kAngleLimitDeg,"unexpected start pose");
      low[i]=std::min(low[i],now.q[i]); high[i]=std::max(high[i],now.q[i]);
      require(round2::stationary(low[i], high[i]),"standstill failed");
    }
  };
  for(int n=0;n<1000;) {
    std::this_thread::sleep_for(1ms);
    const auto next=hw.sample();
    validate(next);
    require(elapsed(activated)<12,"settle timeout");
    if(next.seq[0]!=s.seq[0] && next.seq[1]!=s.seq[1]) {s=next; ++n;}
  }
  {
    std::ofstream out("measured.txt");
    for(int i=0;i<14;i++) out<<key(i)<<" "<<std::setprecision(15)<<s.q[i]/rad<<" 0\n";
    out.close(); require(bool(out),"baseline file");
  }
  require(!permit(false),"premature motion request");
  std::cout<<"STABLE"<<std::endl;
  auto wait=Clock::now();
  for(;;) {
    validate(hw.sample());
    require(elapsed(wait)<90,"consent expired");
    if(permit(false)) break;
    std::this_thread::sleep_for(4ms);
  }
  validate(hw.sample());
  std::ofstream log("trace.csv");
  log.exceptions(std::ios::badbit | std::ios::failbit);
  log<<"monotonic_s,phase,t,L_seq,R_seq";
  for(auto a:{"L","R"}) for(auto field:{"x","y","z","goalx","goaly","goalz","vx","vy","vz","angle","error"})
    log<<","<<a<<"_"<<field;
  for(int i=0;i<14;++i)log<<","<<(i<7?"L":"R")<<"_J"<<1+i%7;
  for(int i=0;i<14;++i)log<<","<<(i<7?"L":"R")<<"_fixed_J"<<1+i%7;
  log<<"\n"<<std::fixed<<std::setprecision(9);
  require(hw.prepare_command_mode_switch(claims,{})==return_type::OK,"prepare");
  require(hw.perform_command_mode_switch(claims,{})==return_type::OK,"claim");
  const auto origin=hw.sample().q;
  const cart::Pose base[]={cart::fk(origin,0),cart::fk(origin,1)};
  cart::Profile profile{10.33,11.83};
  auto began=Clock::now(), last=began;
  double moved[2]{};
  auto step=[&](const char* phase,double t,bool drive) {
    auto now=Clock::now();
    require(std::chrono::duration<double>(now-last).count()<.030,"producer deadline");last=now;
    require(elapsed(began)<36,"run timeout");
    s=hw.sample();
    require(!s.failed && !s.braking,"driver interlock");
    log<<std::chrono::duration<double>(now.time_since_epoch()).count()<<','<<phase<<','<<t<<','<<s.seq[0]<<','<<s.seq[1];
    for(int a:{0,1}){
      const auto goal=drive?profile.at(t,a):cart::Ref{};
      auto m=cart::fk(s.q,a);
      cart::V x=m.p-base[a].p, plan=cart::fk(s.ref,a).p-base[a].p;
      const double angle=Eigen::AngleAxisd(base[a].R.transpose()*m.R).angle()/rad;
      moved[a]=x.norm();
      require(angle<.50 && Eigen::AngleAxisd(base[a].R.transpose()*cart::fk(s.ref,a).R).angle()<.25*rad,"rotation");
      require((x-plan).norm()<1.7 && (plan-goal.d).norm()<.9 && (x-goal.d).norm()<1.5,"Cartesian tracking");
      require(goal.v.norm()<10.001 && x.x()>-2 && x.x()<26 && x.z()>-2 && x.z()<26 &&
              (a?-x.y():x.y())>-2 && (a?-x.y():x.y())<33,"Cartesian travel");
      if(drive && ((a==1 && t<4.) || (a==0 && t>4. && t<8.)))
        require((x-goal.d).norm()<1.,"stationary arm drift");
      cart::Rate rate=cart::Rate::Zero();
      // Keep the inactive arm's joint references fixed. Do not servo on feedback jitter.
      if(drive && !(a==1 && t<4.) && !(a==0 && t>=3.85 && t<8.) && !(a==1 && t>=7.85 && t<8.))
        rate=cart::rate(s.ref,a,base[a],goal);
      for(int j=0;j<7;j++){
        int i=7*a+j;
        require(std::abs(s.ref[i]-origin[i])<10.7*rad,"joint excursion");
        hw.set_command(claims[i],rate[j]);
      }
      for(auto v:{x,goal.d,goal.v})log<<','<<v.x()<<','<<v.y()<<','<<v.z();
      log<<','<<angle<<','<<(x-goal.d).norm();
    }
    require(hw.write(rclcpp::Time(0),rclcpp::Duration::from_seconds(.004))==return_type::OK,"write");
    for(double q:s.q)log<<','<<q/rad;
    for(double q:s.fixed)log<<','<<q/rad;
    log<<'\n';
    std::this_thread::sleep_for(4ms);
  };
  auto hold=[&](bool initial){
    const auto start=Clock::now();
    int mode=0,n=0;
    for(;;){
      permit(true);
      const auto dt=elapsed(start);
      if(!mode && dt>=1.05){
        require(hw.transition(HW::Phase::fixed_check,!initial),"fixed check");mode=1;
      }
      if(mode==1 && dt>=1.35){
        require(n>=48 && hw.transition(HW::Phase::echo_check),"echo transition");n=0;mode=2;
      }
      if(mode==2 && dt>=(initial?1.70:2.85))break;
      step(initial?"zero":mode==0?"brake":mode==1?"fixed":"echo",dt,false);
      if(mode)++n;
    }
    require(n>=(initial?48:250) && hw.transition(HW::Phase::normal),"hold validation");
    require(moved[0]<1. && moved[1]<1.,"endpoint error");
    log.flush();std::cout<<"SETTLED "<<(initial?"zero":"return0")<<std::endl;
  };
  hold(true);
  auto start=Clock::now();
  std::cout<<"STREAM "<<std::chrono::duration_cast<std::chrono::nanoseconds>(start.time_since_epoch()).count()<<std::endl;
  bool speed=false,turn=false;
  for(;;){
    double t=elapsed(start);
    if(t>=profile.finish())break;
    if(permit(true,!speed?'S':!turn?'T':0)){
      t=elapsed(start);
      if(!speed){
        require(t>=10.17 && t<=10.33,"speed update window");profile.speed=t;speed=true;
      }else{
        require(t>=11.67 && t<=11.83,"turn update window");profile.turn=t;turn=true;
      }
      std::cout<<"ACCEPT "<<(turn?"T":"S")<<" "<<std::setprecision(10)<<t<<std::endl;
    }
    require((speed||t<10.33)&&(turn||t<11.83),"missing update");
    step(t<4?"left":t<8?"right":!speed?"out":!turn?"speed":t<profile.turn+4.2?"turn":"return",t,true);
  }
  require(speed && turn,"incomplete updates");
  hold(false);
  require(hw.prepare_command_mode_switch({},claims)==return_type::OK,"release");
  require(hw.perform_command_mode_switch({},claims)==return_type::OK,"release");
  std::cout<<"PASS_RELEASED"<<std::endl;
  return 0;
}
int main(int argc,char**argv) {
  if(argc!=2 || isatty(0)) return 2;
  const bool live=std::string(argv[1])=="bench";
  if (!live && std::string(argv[1])!="sim")return 2;
  if (live && (!std::getenv("ROUND2_PROBE") ||
               std::string(std::getenv("ROUND2_PROBE"))!="supervised" ||
               getuid()!=1000 || getppid()==1))return 2;
  HW hw;
  int result=1;
  try {result=run(live,hw);}
  catch(const std::exception& e) {
    hw.brake();
    std::cerr<<"BLOCKED "<<e.what()<<" | NO RETRY"<<std::endl;
  }
  // Keep zero references during the operator stop window; never restart.
  auto start=Clock::now();
  while(!hw.sample().failed && elapsed(start)<(live?90.:.65)) std::this_thread::sleep_for(10ms);
  return result;
}
