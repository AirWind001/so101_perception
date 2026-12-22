// Reverse the previously checked home segment without ever enabling torque.
// Take over only a verified hold after the trajectory controller has stopped.
#include "so101_hardware/feetech.hpp"
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <algorithm>
#include <thread>
#include <iostream>
#include <cmath>
#include <filesystem>

using namespace so101;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

void near(const Ticks& a, const Ticks& b, int tolerance) {
  for (size_t i=0; i<a.size(); ++i)
    if (std::abs(a[i]-b[i]) > (i==5 ? std::min(4,tolerance) : tolerance))
      throw std::runtime_error(std::string(names[i])+" measured "+std::to_string(a[i])+
          " ticks, expected "+std::to_string(b[i])+" +/- "+std::to_string(tolerance));
}
void clear_pose(const Pose& q) {
  validate(q);
  const auto issue=geometry_error(q);
  if (!issue.empty()) throw std::runtime_error(issue);
}
void run(const std::string& mode, const std::string& port, const std::string& file) {
  const bool recovery=mode=="recover_check" || mode=="recover";
  if (!recovery && mode!="check" && mode!="return" && mode!="release")
    throw std::runtime_error("Unknown sit operation");
  const auto path=std::filesystem::canonical(port).string();
  if (path!=port || (path!="/dev/ttyACM0" && path.rfind("/dev/pts/",0)!=0))
    throw std::runtime_error("Unexpected device");
  const auto cal=load_calibration(file,Pose{});
  Ticks home{2011,1574,2531,2507,2048,2044}, sit=sitting_ticks;
  const Pose target{0,-.785,.785,.785,0,rad(-9.473)};
  near(encode(cal,target),home,0);
  const bool release=mode=="release";
  Bus bus(path);
  bus.inspect(cal);
  // Preserve the commanded jaw register (not the loaded encoder reading).
  // resume_hold rechecks all six registers before accepting ownership.
  home[5] = sit[5] = bus.held_gripper();
  // This recovery applies only to the recorded interrupted outbound segment.
  // Do not infer a goal from measured positions under load.
  constexpr Ticks interrupted{2013,1295,2726,2619,2047,2045};
  constexpr Ticks snapshot{2014,1296,2747,2627,2047,2045};
  const Ticks origin = recovery ? interrupted : home;
  const auto a=decode(cal,origin), b=decode(cal,sit);
  bus.resume_hold(cal,release?sit:origin);
  std::cout << "Preserving gripper goal " << home[5] << " ticks" << std::endl;
  auto measure=[&](const Ticks& reference, int bound) {
    auto pos=bus.feedback(cal);
    near(pos,reference,bound);
    clear_pose(decode(cal,pos));
    return pos;
  };
  auto stable=[&](const Ticks& ref,int bound){
    const auto first=measure(ref,bound);
    for(int i=0;i<15;++i){
      std::this_thread::sleep_for(50ms);
      near(measure(ref,bound),first,2);
    }
    std::cout<<"Stable ticks:";
    for(auto x:first) std::cout<<" "<<x;
    std::cout<<std::endl;
    return first;
  };
  if (release) {
    stable(sit,10);
    if (!rclcpp::ok()) throw std::runtime_error("Interrupted");
    bus.release(cal);
    bus.require_passive();
    std::cout<<"All six torque registers OFF"<<std::endl;
    return;
  }
  const auto initial=stable(origin,34);
  if (recovery) near(initial,snapshot,6);
  const auto actual=decode(cal,initial);
  // This driver only needs a fixed-duration, joint-space quintic blend.
  auto sample = [&](const Pose& from, double t) {
    const double u = t*t*t*(10 + t*(-15 + 6*t));
    Pose q{};
    for (size_t i=0; i<q.size(); ++i) q[i]=from[i]+u*(b[i]-from[i]);
    if (q[2]<=0) throw std::runtime_error("Trajectory would extend the elbow too far");
    return q;
  };
  constexpr int frames=650;
  for (int i=0;i<=frames;++i) {
    const double t=double(i)/frames;
    clear_pose(decode(cal,encode(cal,sample(a,t))));
    clear_pose(sample(a,t));
    clear_pose(sample(actual,t));
    clear_pose(decode(cal,encode(cal,sample(actual,t))));
  }
  std::cout<<"Return checked, gripper held, torque stays on"<<std::endl;
  if (recovery) std::cout << "Interrupted hold verified. Recovery path checked." << std::endl;
  if (mode=="check" || mode=="recover_check") return;
  const auto ready=stable(origin,34);
  near(ready,encode(cal,actual),2);
  auto prev=origin;
  auto deadline=Clock::now();
  for(int i=1;i<=frames;++i){
    deadline+=20ms;
    std::this_thread::sleep_until(deadline);
    measure(prev,34);
    auto goal=encode(cal,sample(a,double(i)/frames));
    near(goal,prev,4);
    if (goal[5]!=origin[5]) throw std::runtime_error("Jaw goal changed");
    if (!rclcpp::ok() || Clock::now()-deadline>60ms)
      throw std::runtime_error("Stop or cycle missed");
    if(goal!=prev) bus.command(goal);
    prev=goal;
    deadline=std::max(deadline,Clock::now()-10ms);
  }
  std::this_thread::sleep_for(700ms);
  stable(sit,10);
  std::cout<<"Adjusted sitting reached. Torque still ON."<<std::endl;
}
int main(int argc,char**argv) {
  if(argc!=4) return 2;
  rclcpp::init(argc,argv);
  int result=0;
  try {run(argv[1],argv[2],argv[3]);}
  catch(const std::exception& e){
    std::cerr<<"Stopped: "<<e.what()<<". Check torque. No further goals."<<std::endl;
    result=1;
  }
  if(rclcpp::ok())rclcpp::shutdown();
  return result;
}
