// Offline regression for the pre-authorization joint range. No hardware dependencies.
#include "standstill.hpp"
#include <algorithm>
#include <array>
#include <cassert>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>

int main(int argc, char** argv) {
  constexpr double rad = M_PI/180.;
  static_assert(round2::stationary(0, .49999*rad));
  static_assert(!round2::stationary(0, .500*rad));
  static_assert(!round2::stationary(-.251*rad, .25*rad));
  assert(argc == 3);
  std::ifstream ref(argv[1]), frames(argv[2]);
  std::array<double,14> baseline{}, low{}, high{};
  std::string k, line;
  double unused;
  for (int i=0;i<14;++i) {
    if (!(ref >> k >> baseline[i] >> unused)) return 1;
    assert(k=="yumi_joint_"+std::to_string(i%7+1)+(i<7?"_l":"_r"));
  }
  low.fill(std::numeric_limits<double>::infinity());
  high.fill(-std::numeric_limits<double>::infinity());
  int count[2]={};
  double maxPoseDelta=0.;
  std::getline(frames,line);
  while (std::getline(frames,line)) {
    std::istringstream row(line);
    std::string stream, field;
    std::getline(row, field, ',');
    std::getline(row, stream, ',');
    if (stream!="L_rx" && stream!="R_rx") continue;
    const int arm=stream=="R_rx";
    ++count[arm];
    for(int j=2;j<=8;++j) std::getline(row,field,',');
    assert(field=="1");
    for(int i=7*arm;i<7*arm+7;++i) {
      std::getline(row,field,',');
      const double q=std::stod(field)*rad;
      assert(std::isfinite(q));
      maxPoseDelta=std::max(maxPoseDelta,std::abs(q/rad-baseline[i]));
      low[i]=std::min(low[i],q);
      high[i]=std::max(high[i],q);
      assert(round2::stationary(low[i],high[i]));
    }
  }
  assert(count[0]==4420 && count[1]==4420 && maxPoseDelta<=round2::kAngleLimitDeg);
  int peak=0;
  for(int i=1;i<14;++i) if(high[i]-low[i]>high[peak]-low[peak]) peak=i;
  assert(peak==2 && high[peak]-low[peak]>.01*rad);
  std::cout<<"PASS L/R "<<count[0]<<"/"<<count[1]<<" frames; max range L J3 "
           <<(high[peak]-low[peak])/rad<<" deg; max delta to reference "
           <<maxPoseDelta<<" deg\nPASS 0.49999 deg accepted, 0.500 and 0.501 deg rejected\n";
}
