#include "navigation_bridge/relative_goal.hpp"
#include <cstdlib>
#include <iostream>

namespace rg = navigation_bridge::relative_goal;
constexpr rg::Stamp second = 1000000000LL;
int checks = 0;
void check(bool condition, const char *message)
{
  ++checks;
  if (!condition) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}
rg::Sample sample(double t, double x=0, double heading=0)
{
  return {static_cast<rg::Stamp>(t*second), "map", "g1_base_link", x,2,3,
    0,0,std::sin(heading/2),std::cos(heading/2)};
}
rg::Request request(double t, std::string id="goal")
{
  return {static_cast<rg::Stamp>(t*second),"g1_base_link",id,1,0,0.2};
}
rg::Result one(rg::Bridge &bridge)
{
  const auto results=bridge.takeResults(); check(results.size()==1,"exactly one result"); return results.front();
}
int main()
{
  const double pi=std::acos(-1.0);
  {
    rg::Bridge b;
    check(b.odometry(sample(10,5,pi/2),10*second,0),"valid odometry");
    b.odometry(sample(10.1,50),101*second/10,0.1);
    b.submit(request(10.05),101*second/10,0.1);
    auto r=one(b);
    check(r.accepted && r.matched_stamp==10*second,"nearest tie selects earlier observation");
    check(std::abs(r.x-5)<1e-9 && std::abs(r.y-3)<1e-9 && r.z==3,"historical yaw and position, not latest");
    check(std::abs(r.yaw-(pi/2+0.2))<1e-9,"relative final yaw");
    b.submit(request(10.1),101*second/10,0.1); check(one(b).reason=="duplicate_request_id","deduplicate");
    b.submit(request(10.04,"older"),101*second/10,0.1); check(one(b).reason=="out_of_order_request","reject reordering");
  }
  {
    rg::Bridge b;
    b.odometry(sample(20),20*second,0);
    b.submit(request(20.03),20*second,0.01);
    check(b.takeResults().empty(),"wait for bracket rather than nearest latest extrapolation");
    b.odometry(sample(20.05),2005*second/100,0.05);
    check(one(b).matched_stamp==2005*second/100,"future matching after sample arrives");
  }
  {
    rg::Bridge b;
    b.submit(request(20),20*second,0);
    b.tick(203*second/10,0.3); check(one(b).reason=="history_wait_timeout","bounded wait");
    b.submit(request(20.4,"late"),204*second/10,0.4);
    b.odometry(sample(20.4),207*second/10,0.7); check(one(b).reason=="history_wait_timeout","late sample cannot revive expired request");
  }
  {
    rg::Bridge b;
    b.odometry(sample(30),30*second,0);
    b.submit(request(30.03),30*second,0.01);
    b.tick(2*second,0.02); check(one(b).reason=="clock_reset" && b.historySize()==0,"reset cancels requests and history");
    b.odometry(sample(2),2*second,0.03);
    b.submit(request(2),2*second,0.04); check(one(b).reason=="duplicate_request_id","IDs survive clock reset");
    b.submit(request(2,"new"),2*second,0.04); check(one(b).accepted,"new epoch accepts new request");
  }
  {
    rg::Bridge b;
    b.odometry(sample(40),40*second,0);
    b.odometry(sample(41),41*second,1);
    check(b.historySize()==1,"sample gap resets history");
    b.submit(request(40,"gap"),41*second,1); check(one(b).reason=="reference_before_history","no matching across gap");
    b.tick(41*second,2);
    check(b.historySize()==0,"steady timeout works with paused ROS clock");
  }
  {
    rg::Bridge b;
    auto s=sample(50);s.qw=0;
    check(!b.odometry(s,50*second,0),"zero quaternion rejected");
    s=sample(50);s.qy=std::sin(pi/4);s.qw=std::cos(pi/4);
    check(!b.odometry(s,50*second,0),"vertical forward axis rejected");
    s=sample(50);s.child="other";check(!b.odometry(s,50*second,0),"wrong odom child rejected");
    s=sample(50);s.x=std::numeric_limits<double>::quiet_NaN();check(!b.odometry(s,50*second,0),"NaN pose rejected");
    b.odometry(sample(50),50*second,0);
    check(!b.odometry(sample(50),50*second,0.1),"duplicate odom rejected");
    check(!b.odometry(sample(49.9),50*second,0.2),"reversed odom rejected");
    b.submit(request(50),506*second/10,0.2);check(one(b).reason=="odometry_stale","source age guards delayed data");
  }
  {
    rg::Config c;c.history_capacity=2;c.match_tolerance_s=.01;c.id_capacity=5;
    rg::Bridge b(c);
    b.odometry(sample(60),60*second,0);b.odometry(sample(60.1),601*second/10,.1);b.odometry(sample(60.2),602*second/10,.2);
    check(b.historySize()==2,"bounded sample history");
    b.submit(request(60),602*second/10,.2);check(one(b).reason=="reference_before_history","eviction is explicit rejection");
    b.submit(request(60.15,"gap"),602*second/10,.2);check(one(b).reason=="no_sample_within_tolerance","matching tolerance");
    auto q=request(60.2,"frame");q.frame="map";b.submit(q,602*second/10,.2);check(one(b).reason=="reference_frame_mismatch","request frame");
    q=request(60.2,"nan");q.x=std::numeric_limits<double>::infinity();b.submit(q,602*second/10,.2);check(one(b).reason=="nonfinite_request","infinite displacement");
    q=request(0,"zero");b.submit(q,602*second/10,.2);check(one(b).reason=="zero_reference_stamp","zero timestamp");
    b.submit(request(60.2,"full"),602*second/10,.2);check(one(b).reason=="request_id_capacity","bounded dedup table fails closed");
  }
  {
    rg::Config c;c.pending_capacity=1;
    rg::Bridge b(c);
    b.submit(request(70),70*second,0);
    b.submit(request(70.01,"next"),70*second,0);check(one(b).reason=="pending_capacity","bounded pending queue");
    b.tick(70*second,.3);one(b);
    b.submit(request(60,"expired"),70*second,.3);check(one(b).reason=="reference_too_old","old decision rejected");
    b.submit(request(71,"future"),70*second,.3);check(one(b).reason=="future_reference_stamp","future decision rejected");
  }
  {
    rg::Bridge b;
    b.odometry(sample(80),80*second,0);
    b.submit(request(80.03),80*second,.01);
    b.tick(0,.02);check(one(b).reason=="invalid_clock" && b.historySize()==0,"uninitialized ROS time cancels pending request");
    b.odometry(sample(81),81*second,.03);
    b.submit(request(81,"again"),81*second,.04);check(one(b).accepted,"recovery requires new history");
  }
  {
    rg::Bridge b;
    auto s=sample(90,1e308);b.odometry(s,90*second,0);
    auto q=request(90);q.x=1.7e308;b.submit(q,90*second,0);
    check(one(b).reason=="goal_overflow","finite operands yielding overflow are rejected");
  }
  {
    rg::Config c;c.history_s=1;c.request_max_age_s=2;
    bool rejected=false;
    try {rg::Bridge b(c);} catch(const std::invalid_argument &) {rejected=true;}
    check(rejected,"invalid configuration fails before processing");
  }
  std::cout << "relative goal core: " << checks << " checks passed\n";
}
