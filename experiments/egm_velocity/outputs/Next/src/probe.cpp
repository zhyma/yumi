// One supervised Cartesian experiment. No DDS, no network command subscriber, no replay.
#include "yumi_egm_hw/yumi_egm_system.hpp"
#include "motion.hpp"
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
  require(read(0,&c,1)==1 && (armed?(expected!=0 && c==expected):c=='G'),"supervisor abort");
  return true;
}
static int run(bool live, bool stall, HW& hw) {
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
    // Static fixture envelope checked against the model separately.
    double lo=0,hi=0;
    for(const auto& v:grid::path[i/7]){
      lo=std::min(lo,v[i%7]/rad);hi=std::max(hi,v[i%7]/rad);
    }
    limit.has_position_limits=true;
    limit.min_position=(baseline.at(j.name)+lo-.6)*rad;
    limit.max_position=(baseline.at(j.name)+hi+.6)*rad;
    limit.has_velocity_limits=true; limit.max_velocity=5.1*rad;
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
      require(std::abs(now.q[i]/rad-baseline.at(key(i)))<=.10,"unexpected start pose");
      low[i]=std::min(low[i],now.q[i]); high[i]=std::max(high[i],now.q[i]);
      require(high[i]-low[i]<.01*rad,"standstill failed");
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
  log<<"monotonic_s,phase,L_seq,R_seq,request_mm_s,spread_mm";
  for(auto a:{"L","R"}) for(auto field:{"s","plan","dx","dy","dz","off","rotation_deg"})
    log<<","<<a<<"_"<<field;
  for(int i=0;i<14;++i)log<<","<<(i<7?"L":"R")<<"_J"<<1+i%7;
  log<<",joint_error_deg\n"<<std::fixed<<std::setprecision(9);
  require(hw.prepare_command_mode_switch(claims,{})==return_type::OK,"prepare");
  require(hw.perform_command_mode_switch(claims,{})==return_type::OK,"claim");
  const auto origin=hw.sample().q;
  const cart::Pose base[2]={cart::fk(origin,0),cart::fk(origin,1)};
  auto began=Clock::now(),last=began;
  double v=0,spread=0;
  cart::Measure measured[2],planned[2];
  auto sample=[&](bool check=true){
    if(check)permit(true);
    s=hw.sample();
    require(!s.braking && !s.failed,"driver interlock");
    require(elapsed(began)<51,"run timeout");
    for(int a:{0,1}){
      auto& m=measured[a];auto& p=planned[a];
      m=cart::measure(s.q,a,base[a]); p=cart::measure(s.ref,a,base[a]);
      require(m.s>-2 && m.s<106 && p.s>-2 && p.s<106,"Cartesian travel");
      require(m.off<1.5 && p.off<.9 && m.angle<.50 && p.angle<.25,"pose envelope");
      require(std::abs(m.s-p.s)<1.7,"tracking gate");
      for(int j=0;j<7;++j) {
        require(std::abs(s.ref[7*a+j]-origin[7*a+j]-cart::delta(a,j,p.s))<.22*rad,"path envelope");
      }
    }
    require(std::abs(measured[0].s-measured[1].s)<1.4,"arm mismatch");
    spread=measured[0].d.y()-measured[1].d.y();
  };
  auto command=[&](const char* phase,double target){
    const auto now=Clock::now();
    double dt=std::chrono::duration<double>(now-last).count();last=now;
    require(dt<.03,"producer deadline");
    v+=std::clamp(target-v,-35.*dt,35.*dt);
    double err=0;
    for(int i=0;i<14;++i) {
      const double path=planned[i/7].s;
      if(std::abs(v)>15.)require(path>=47. && path<102.,"fast zone exit");
      const double w=cart::tangent(i/7,i%7,path)*v;
      require(std::abs(w)<(std::abs(v)>15.?5.1:3.2)*rad,"speed bound");
      hw.set_command(claims[i],w);
      err=std::max(err,std::abs(s.q[i]-s.ref[i])/rad);
    }
    require(hw.write(rclcpp::Time(0),rclcpp::Duration::from_seconds(.004))==return_type::OK,"write");
    log<<std::chrono::duration<double>(now.time_since_epoch()).count()<<','<<phase<<','
       <<s.seq[0]<<','<<s.seq[1]<<','<<v<<','<<spread;
    for(int a:{0,1}){
      auto& m=measured[a];
      log<<','<<m.s<<','<<planned[a].s<<','<<m.d.x()<<','<<m.d.y()<<','<<m.d.z()<<','<<m.off<<','<<m.angle;
    }
    for(double q:s.q)log<<','<<q/rad;
    log<<','<<err<<'\n';
    std::this_thread::sleep_for(4ms);
  };
  auto hold=[&](std::string tag,bool compare=false){
    const auto t=Clock::now();
    const bool initial=tag=="zero";
    const double fixed=compare?1.5:.30;
    int mode=0,n=0;
    auto phase="brake_"+tag;
    for (;;) {
      sample();
      const auto dt=elapsed(t);
      if (!mode && dt>=1.05) {
        require(hw.transition(HW::Phase::fixed_check),"fixed check");
        mode=1;phase="fixed_"+tag;
      }
      if (mode==1 && dt>=1.05+fixed) {
        require(n>=48 && hw.transition(HW::Phase::echo_check),"echo transition");
        mode=2;n=0;phase="echo_"+tag;
      }
      if (mode==2 && dt>=1.05+fixed+(initial?.35:1.5)) break;
      command(phase.c_str(),0);
      if(mode)++n;
    }
    require(n>=(initial?48:250) && hw.transition(HW::Phase::normal),"hold validation");
    log.flush();
    std::cout<<"SETTLED "<<tag<<std::endl;
  };
  auto avg=[&](){return .5*(measured[0].s+measured[1].s);};
  auto plan=[&](){return .5*(planned[0].s+planned[1].s);};
  auto event=[&](const char* tag,char code,double speed,double latest,double ceiling){
    const bool fast=speed>15.;
    sample();
    const auto start=avg();
    if(fast)require(hw.transition(HW::Phase::fast),"fast entry");
    const auto t=Clock::now();
    std::cout<<"ARM "<<tag<<" "<<std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count()<<std::endl;
    for(;;){
      const bool stop=permit(true,code);
      sample(false);
      const double age=elapsed(t);
      require(age<latest && avg()<ceiling && plan()<ceiling,"missing event or distance ceiling");
      require(age<.68 || avg()-start>1.5,"event progress");
      if(fast)for(int a:{0,1})
        require(planned[a].s>47. && planned[a].s<102.,"fast zone");
      if(stop){
        require(age>speed/35.+.18 && v==speed,"premature event");
        break;
      }
      command(tag,speed);
      if(stall && age>.34)std::this_thread::sleep_for(90ms);
    }
    hold(tag,code=='A');
    require(avg()>start+3 && avg()<ceiling+speed*speed/70.+1.5,"event endpoint");
  };
  auto point=[&](const char* tag,double goal,int sign,double deadline) {
    const auto t=Clock::now();
    std::cout<<"TARGET "<<tag<<std::endl;
    sample();
    const auto start=avg();
    require(sign*(goal-start)>3.,"insufficient room");
    for(;;){
      sample();
      const double remain=sign*(goal-plan());
      require(elapsed(t)<deadline && remain>-.20 && sign*(avg()-goal)<1.0,"target overshoot or timeout");
      require(elapsed(t)<.7 || sign*(avg()-start)>1.25,"no progress");
      if(remain<=.024)break;
      // The reference decelerates ahead of the endpoint. Validate using both measured arms.
      command(tag,sign*std::clamp(3.0*remain,1.,15.));
    }
    hold(tag);
    for(int a:{0,1})
      require((measured[a].d-cart::dir(a)*goal).norm()<1.,"position error");
  };
  hold("zero");
  event("event5",'A',5.,2.0,10.);
  event("event15",'B',15.,1.90,35.);
  point("target50",50.,1,4.8);
  event("event30",'C',30.,1.50,81.);
  point("target100",100.,1,4.8);
  point("return0",0.,-1,10.);
  require(hw.prepare_command_mode_switch({},claims)==return_type::OK,"release");
  require(hw.perform_command_mode_switch({},claims)==return_type::OK,"release");
  std::cout<<"PASS_RELEASED"<<std::endl;
  return 0;
}
int main(int argc,char**argv) {
  if(argc!=2 || isatty(0)) return 2;
  const std::string mode=argv[1];
  const bool live=mode=="bench";
  if(!live && mode!="sim" && mode!="stall") return 2;
  if(live && (!std::getenv("V1_LOCAL_PROBE") ||
      std::string(std::getenv("V1_LOCAL_PROBE"))!="supervised")) return 2;
  HW hw;
  int result=1;
  try {result=run(live,mode=="stall",hw);}
  catch(const std::exception& e) {
    hw.brake();
    std::cerr<<"BLOCKED "<<e.what()<<" | NO RETRY"<<std::endl;
  }
  // Keep zero references during the operator stop window; never restart.
  auto start=Clock::now();
  while(!hw.sample().failed && elapsed(start)<(live?90.:.65)) std::this_thread::sleep_for(10ms);
  return result;
}
