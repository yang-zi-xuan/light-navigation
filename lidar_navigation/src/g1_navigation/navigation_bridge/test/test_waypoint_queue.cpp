#include "navigation_bridge/waypoint_queue.hpp"
#include "plan_interfaces/navigation_identity.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace navigation_bridge::waypoints;
static int checks=0;
void check(bool value,const char *text){++checks;if(!value)throw std::runtime_error(text);}
Item item(std::string id,double x=1){return {std::move(id),x,0,0,0};}
int main(){
  plan_interfaces::NavigationIdentityGate gate;
  check(gate.accept("old",1,10,0,10000000000LL),"old session accepted");
  check(gate.accept("new",1,11,0,11000000000LL),"new session cancellation accepted");
  check(!gate.accept("old",2,10,900000000,11000000000LL),"delayed old session cannot reactivate after new cancel");
  check(!gate.accept("old",3,11,0,11000000000LL),"equal stamp cross session rejected");
  check(!gate.accept("new",2,0,0,11000000000LL),"zero time rejected");
  check(!gate.accept("new",2,11,1000000000,11000000000LL),"invalid nanosecond rejected");
  check(!gate.accept("new",2,12,0,11000000000LL),"future command rejected");
  check(!gate.accept("new",2,9,0,9000000000LL),"clock reversal does not lower fence");
  check(gate.accept("new",2,11,0,11000000000LL),"same session newer generation at equal stamp accepted");
  std::string reason;Queue q;
  check(!q.active(),"empty queue does not execute");
  for(int i=0;i<4;++i)check(q.add(item("p"+std::to_string(i)),reason),"add four");
  check(!q.add(item("overflow"),reason)&&reason=="intermediate_capacity","four cap");
  check(!q.active(),"staged intermediates wait for final");
  check(q.setFinal(item("final",8),reason)&&q.active()->id=="final"&&q.intermediates().empty(),"new final clears staged intermediates");
  for(int i=0;i<4;++i)check(q.add(item("p"+std::to_string(i)),reason),"add route after final");
  auto old=q.generation();check(q.reached(old),"advance p0");
  check(q.intermediates().size()==3&&q.active()->id=="p1","visited item removed");
  check(!q.reached(old),"stale completion cannot advance twice");
  check(q.remove({"p1"},reason)&&q.active()->id=="p2","active deletion advances");
  const auto stable=q.generation();
  check(!q.remove({"p2","absent"},reason)&&q.generation()==stable&&q.active()->id=="p2","atomic invalid removal");
  check(!q.add(item("final"),reason),"duplicate final ID rejected");
  check(q.remove({"p3"},reason)&&q.generation()==stable,"pending deletion keeps active generation");
  check(q.reached(q.generation())&&q.active()->id=="final","advance to independent final");
  check(q.reached(q.generation())&&!q.active()&&q.completed(),"final completion stops");
  check(q.intermediates().empty(),"no automatic replay of visited intermediates");
  check(q.single(item("direct",9),reason)&&q.active(),"external replaces queue");
  auto direct=q.generation();check(q.reached(direct),"direct arrived");
  check(q.single(item("direct",9),reason)&&q.completed()&&!q.active(),"repeat direct does not restart");
  q.clear();check(!q.hasFinal()&&!q.active()&&q.generation()>direct,"clear invalidates identity");
  check(!q.reached(direct),"delayed completion after clear ignored");
  check(q.setFinal(item("final"),reason)&&q.add(item("stage"),reason),"restart");
  check(q.remove({"final"},reason)&&!q.active()&&q.intermediates().size()==1,"remove final cancels staged route");
  check(!q.setFinal(item("bad",std::numeric_limits<double>::quiet_NaN()),reason),"nan rejected");
  check(!q.add(item(""),reason),"empty ID rejected");
  check(!q.add(item(std::string(129,'x')),reason),"oversized ID rejected");
  check(q.setFinal(item("same",4),reason)&&q.add(item("old_middle"),reason),"new route with intermediate");
  auto before_reset=q.generation();
  check(q.setFinal(item("same",4),reason)&&q.intermediates().empty()&&q.active()->id=="same"&&q.generation()>before_reset,
        "same ID and coordinates final resets intermediate route and execution identity");
  before_reset=q.generation();
  check(q.setFinal(item("same",4),reason)&&q.generation()>before_reset,"same final without intermediates still restarts identity");
  q.clear();
  check(q.add(item("stage_a",1),reason)&&q.add(item("stage_b",2),reason),"stage route without final");
  check(q.setFinal(item("kept_final",7),reason,false)&&q.active()->id=="stage_a"&&q.intermediates().size()==2,
        "false clear choice starts preserved staged intermediates");
  const auto kept_generation=q.generation();
  check(q.setFinal(item("updated_final",8),reason,false)&&q.generation()==kept_generation&&q.active()->id=="stage_a",
        "preserving active intermediate only updates future final");
  check(q.intermediates()[0].id=="stage_a"&&q.intermediates()[1].id=="stage_b","preserved order unchanged");
  check(!q.setFinal(item("stage_b",9),reason,false)&&q.generation()==kept_generation&&q.finalGoal().id=="updated_final",
        "preserved final ID conflict atomically rejected");
  check(q.reached(q.generation())&&q.active()->id=="stage_b","preserved first intermediate consumed");
  check(q.reached(q.generation())&&q.active()->id=="updated_final","updated final follows remaining intermediates");
  before_reset=q.generation();
  check(q.setFinal(item("updated_final",8),reason,false)&&q.generation()>before_reset,
        "preserve flag with no intermediates still replaces final identity");
  check(q.add(item("reuse",1),reason)&&q.setFinal(item("reuse",2),reason,true)&&q.intermediates().empty(),
        "clearing can reuse the removed intermediate ID for final");
  q.clear();
  check(q.appendFinal(item("append_a",2),reason)&&q.active()->id=="append_a"&&q.intermediates().empty(),
        "append without a final starts new independent final");
  const auto append_generation=q.generation(),append_revision=q.revision();
  check(q.appendFinal(item("append_b",4),reason)&&reason=="final_appended","append new final accepted");
  check(q.revision()==append_revision+1&&q.generation()==append_generation,"append is one edit without changing active execution");
  check(q.active()->id=="append_a"&&q.active()->x==2&&q.intermediate(),"old active final retains identity and pose as intermediate");
  check(q.intermediates().size()==1&&q.intermediates()[0].id=="append_a"&&q.finalGoal().id=="append_b",
        "old final is retained before new final");
  check(q.appendFinal(item("append_c",6),reason)&&q.generation()==append_generation,"another append keeps first execution");
  check(q.intermediates().size()==2&&q.intermediates()[0].id=="append_a"&&q.intermediates()[1].id=="append_b"&&
        q.finalGoal().id=="append_c","appends preserve existing intermediate order");
  const auto conflict_revision=q.revision();
  check(!q.appendFinal(item("append_b",8),reason)&&reason=="duplicate_id"&&q.revision()==conflict_revision&&
        q.generation()==append_generation&&q.finalGoal().id=="append_c","retained intermediate ID conflict has no effect");
  check(!q.appendFinal(item("append_c",8),reason)&&reason=="duplicate_id"&&q.revision()==conflict_revision,
        "unfinished previous final ID conflict has no effect");
  check(!q.appendFinal(item("bad",std::numeric_limits<double>::quiet_NaN()),reason)&&q.revision()==conflict_revision,
        "invalid appended point does not mutate queue");
  check(q.reached(append_generation)&&q.active()->id=="append_b","former final completes using its unchanged generation");
  check(!q.reached(append_generation)&&q.active()->id=="append_b","delayed old completion does not skip retained point");
  check(q.reached(q.generation())&&q.active()->id=="append_c","all former finals precede newest final");
  check(q.reached(q.generation())&&q.completed()&&!q.active(),"appended final completes normally");
  const auto completed_generation=q.generation();
  check(q.appendFinal(item("append_c",9),reason)&&q.active()->id=="append_c"&&q.active()->x==9&&
        q.intermediates().empty()&&q.generation()>completed_generation,
        "completed final is not replayed and its ID can be reused");
  q.clear();
  for(int i=0;i<4;++i)check(q.add(item("staged"+std::to_string(i),i+1),reason),"stage four before append");
  check(q.appendFinal(item("capacity_final",7),reason)&&q.active()->id=="staged0"&&q.intermediates().size()==4,
        "append starts all four staged intermediates without capacity penalty");
  const auto full_generation=q.generation(),full_revision=q.revision();
  check(!q.appendFinal(item("overflow_final",8),reason)&&reason=="intermediate_capacity","promoting fifth intermediate rejected");
  check(q.revision()==full_revision&&q.generation()==full_generation&&q.intermediates().size()==4&&
        q.active()->id=="staged0"&&q.finalGoal().id=="capacity_final","capacity rejection preserves entire route and active identity");
  check(q.reached(q.generation())&&q.active()->id=="staged1","consume one slot after capacity rejection");
  const auto remaining_generation=q.generation();
  check(q.appendFinal(item("extended_final",8),reason)&&q.generation()==remaining_generation&&
        q.intermediates().size()==4&&q.intermediates()[3].id=="capacity_final"&&q.finalGoal().id=="extended_final",
        "append with space retains former final after remaining ordered intermediates");
  // Replan renews only the execution identity; route and active point stay.
  Queue replan_queue;
  check(!replan_queue.replan(),"replan without an active point does nothing");
  check(replan_queue.setFinal(item("goal",3),reason)&&replan_queue.add(item("via",1),reason),"route for replan");
  const auto before_replan=replan_queue.generation(),revision_before_replan=replan_queue.revision();
  check(replan_queue.replan()&&replan_queue.generation()>before_replan&&replan_queue.revision()>revision_before_replan&&
        replan_queue.active()->id=="via"&&replan_queue.intermediates().size()==1&&replan_queue.finalGoal().id=="goal",
        "replan keeps the route and renews execution identity");
  check(!replan_queue.reached(before_replan)&&replan_queue.reached(replan_queue.generation())&&replan_queue.active()->id=="goal",
        "old generation cannot complete after replan; the new one can");
  // Equivalent 1200 seconds of 100-Hz callbacks, no wall-clock waiting or devices.
  int completions=0;
  for(int tick=0;tick<120000;++tick){
    if(tick%500==0){q.clear();check(q.setFinal(item("f",5),reason),"replay final");for(int i=0;i<4;++i)check(q.add(item("w"+std::to_string(i)),reason),"replay add");}
    if(tick%100==99){check(q.reached(q.generation()),"replay completion");++completions;}
    check(q.intermediates().size()<=4,"bounded replay");
  }
  check(completions==1200,"all replay entries complete");
  std::cout<<"waypoint_queue checks="<<checks<<" equivalent_seconds=1200 completed="<<completions<<"\n";
}
