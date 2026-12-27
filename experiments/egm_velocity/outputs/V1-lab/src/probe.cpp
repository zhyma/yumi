// One supervised J6 experiment. No DDS, no network command subscriber, no replay.
#include "yumi_egm_hw/yumi_egm_system.hpp"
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
static bool permit(bool armed) {
  pollfd fd{STDIN_FILENO,POLLIN,0};
  require(poll(&fd,1,0)>=0,"poll");
  require(!(fd.revents & (POLLERR|POLLNVAL|POLLHUP)),"supervisor lost");
  if (!(fd.revents & POLLIN)) return false;
  char c=0;
  require(read(0,&c,1)==1 && !armed && c=='G',"supervisor abort");
  return true;
}
static int run(bool live, bool stall, HW& hw) {
  hardware_interface::HardwareComponentParams p;
  p.logger=rclcpp::get_logger("v1_probe");
  p.clock=std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  auto& info=p.hardware_info;
  info.name="J6Probe"; info.type="system";
  info.hardware_parameters={{"probe",live?"bench":"simulation"},
    {"robot_ip",live?"192.168.125.1":"127.0.0.1"},
    {"egm_left_port",live?"6510":"26510"},{"egm_right_port",live?"6511":"26511"},
    {"max_speed_deg_s","1.5"},{"command_timeout_ms","40"},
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
    j.command_interfaces={{"position"},{"velocity"}};
    j.state_interfaces={{"position"},{"velocity"}};
    info.joints.push_back(j);
    claims.push_back(key(i)+"/velocity");
    auto& limit=info.limits[j.name];
    // Static fixture envelope checked against the model separately.
    const double width=i%7==5?3.:.2;
    limit.has_position_limits=true;
    limit.min_position=(baseline.at(j.name)-width)*rad;
    limit.max_position=(baseline.at(j.name)+width)*rad;
    limit.has_velocity_limits=true; limit.max_velocity=1.5*rad;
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
  log<<"monotonic_s,phase,L_seq,R_seq,L_feedback,L_plan,L_speed,R_feedback,R_plan,R_speed,other_max_deg\n";
  log<<std::fixed<<std::setprecision(9);
  require(hw.prepare_command_mode_switch(claims,{})==return_type::OK,"prepare");
  require(hw.perform_command_mode_switch(claims,{})==return_type::OK,"claim");
  auto origin=hw.sample().q;
  auto began=Clock::now();
  auto tick=[&](const std::string& phase,double l,double r) {
    permit(true);
    s=hw.sample();
    require(!s.braking && !s.failed,"driver interlock");
    require(elapsed(began)<11,"run timeout");
    hw.set_command(claims[5],l*rad);
    hw.set_command(claims[12],r*rad);
    const double t=std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
    require(hw.write(rclcpp::Time(0),rclcpp::Duration::from_seconds(.004))==return_type::OK,"write");
    double other=0;
    for(int i=0;i<14;i++) if(i%7!=5)
      other=std::max(other,std::abs(s.q[i]-origin[i])/rad);
    log<<t<<','<<phase<<','<<s.seq[0]<<','<<s.seq[1];
    for(int i:{5,12}) log<<','<<(s.q[i]-origin[i])/rad<<','<<(s.ref[i]-origin[i])/rad<<','<<s.speed[i]/rad;
    log<<','<<other<<'\n';
    std::this_thread::sleep_for(4ms);
  };
  auto hold=[&](const std::string& phase) {
    auto t=Clock::now();
    auto minq=hw.sample().q,maxq=minq;
    bool collecting=false;
    int n=0;
    while(elapsed(t)<.8) {
      tick(phase,0,0);
      if(elapsed(t)<.55) continue;
      if(!collecting) {minq=s.q; maxq=s.q; collecting=true;}
      for(int i:{5,12}) {
        minq[i]=std::min(minq[i],s.q[i]); maxq[i]=std::max(maxq[i],s.q[i]);
        require(s.speed[i]==0 && std::abs(s.q[i]-s.ref[i])<.04*rad &&
          maxq[i]-minq[i]<.012*rad,"failed hold");
      }
      ++n;
    }
    require(n>=25,"insufficient settled samples");
    log.flush();
  };
  hold("zero");
  struct Leg {const char* id; double left,right,threshold; int watch;};
  for(const auto leg:{Leg{"single",0,1,.65,12},Leg{"dual",1.4,-1.2,1.3,5},
                      Leg{"reverse",-1.2,1,.9,5}}) {
    const auto q0=s.q;
    auto t=Clock::now();
    std::cout<<"BEGIN "<<leg.id<<std::endl;
    for(;;) {
      tick(leg.id,leg.left,leg.right);
      const double duration=elapsed(t);
      if(stall && duration>.34) std::this_thread::sleep_for(90ms);
      require(duration<1.55,"event timeout");
      for(int i:{5,12}) {
        const double speed=i==5?leg.left:leg.right;
        const double d=(s.q[i]-q0[i])/rad;
        if(speed==0) require(std::abs(d)<.025,"idle wrist moved");
        else {
          require(d*std::copysign(1.,speed)>-.018,"wrong direction");
          if(duration>.36) require(std::abs(s.q[i]-s.ref[i])<.145*rad,"tracking gate");
        }
      }
      if(std::abs(s.q[leg.watch]-q0[leg.watch])>=leg.threshold*rad) {
        require(duration>.45,"premature crossing");
        break;
      }
    }
    hold(std::string("stop_")+leg.id);
    for(int i:{5,12}) {
      double v=i==5?leg.left:leg.right;
      const double d=(s.q[i]-q0[i])/rad;
      if(!v) require(std::abs(d)<.025,"idle wrist drift");
      else require(d/v>.48 && d/v<1.3,"unexpected travel");
    }
    std::cout<<"SETTLED "<<leg.id<<std::endl;
  }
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
  while(!hw.sample().failed && elapsed(start)<(live?90.:.35)) std::this_thread::sleep_for(10ms);
  return result;
}
