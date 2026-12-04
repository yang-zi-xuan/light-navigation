#include "../src/joint_source_tracking.hpp"
#include <cassert>
#include <iostream>

using namespace g1_joint;
constexpr int64_t Ms = 1000000;
constexpr int64_t Window = 350*Ms;
const Gid fast{1}, slow{2}, low{3}, other{4};

void send(SourceTracking &s, unsigned topic, Gid who, int time_ms, uint32_t tick,
          int bad_axis = -1, uint8_t machine = 5, uint8_t mode = 0) {
  Sample a;
  a.steady = Ms*(time_ms+1);
  a.wall = a.source = a.steady + 123456;
  a.tick=tick;
  a.mode=mode;
  a.machine=machine;
  for (int i=0; i<29; ++i) a.angles[i]=static_cast<float>((tick%100)*0.001+i*.01);
  if (bad_axis >= 0) a.angles[bad_axis] += .001f;
  s.observe(topic,who,a);
}
int get(SourceTracking &s,unsigned topic,int ms,Sample &out) {
  return s.latest(topic,Ms*(ms+1),out);
}
void feed(SourceTracking &s, int begin,int end, bool include_low=true, int bad_axis=-1) {
  for (int t=begin;t<=end;++t) {
    send(s,0,fast,t,t,bad_axis);
    if (!(t%10)) send(s,0,slow,t,t);
    if (include_low && !(t%25)) send(s,1,low,t,t);
  }
}

int main() {
  Sample out;
  {
    SourceTracking s(Window,true);
    send(s,0,fast,1,1);
    assert(get(s,0,1,out)==4);
    send(s,0,fast,2,2);
    assert(get(s,0,2,out)==1 && out.writers==1);
    send(s,0,fast,300,2);
    assert(get(s,0,300,out)==1 && out.steady==3*Ms);
    assert(get(s,0,360,out)==0);
  }
  {
    SourceTracking s(Window,true);
    feed(s,1,200,false);
    assert(get(s,0,200,out)==2);
    feed(s,201,300);
    assert(get(s,0,300,out)==1 && out.writers==2 && out.matches==3 && out.gid[1]=='1');
    assert(out.advances>150 && out.reference_gid[1]=='3');
    feed(s,301,655,false);
    assert(get(s,0,655,out)==2);
  }
  {
    SourceTracking s(Window,true);
    feed(s,1,300,true,28);
    assert(get(s,0,300,out)==1 && out.gid[1]=='2');
    feed(s,301,900);
    assert(get(s,0,900,out)==1 && out.gid[1]=='1');
    // A contradictory second copy of the already matched tick revokes this writer immediately.
    send(s,0,fast,901,900,27);
    assert(get(s,0,901,out)==1 && out.gid[1]=='2');
    send(s,0,slow,901,900,26);
    assert(get(s,0,901,out)==5);
    assert(get(s,1,901,out)==1 && out.gid[1]=='3');
  }
  {
    SourceTracking s(Window,true);
    // Both writers have proof in either arrival order. Repeated packets cannot fabricate votes.
    for(int t=1;t<=150;++t) {
      if(t%25==0) send(s,1,low,t,t);
      send(s,0,fast,t,t);
      send(s,0,slow,t,t);
    }
    assert(get(s,0,150,out)==1);
    Gid incumbent=out.gid[1]=='1'?fast:slow;
    for(int t=151;t<253;++t) {
      send(s,0,fast,t,t);
      if(t%11!=0) send(s,0,slow,t,t);
      if(t%25==0) send(s,1,low,t,t);
    }
    assert(get(s,0,252,out)==1 && out.gid[1]==(incumbent==fast?'1':'2'));
    // A second low-frequency writer removes the referee, including identical broadcast copies.
    send(s,1,other,252,252);
    assert(get(s,0,252,out)==2);
    assert(get(s,1,252,out)==2);
  }
  {
    SourceTracking s(Window,true);
    feed(s,1,200);
    assert(get(s,0,200,out)==1);
    // A new GID for the low reference must establish its own three independent matches.
    for(int t=600;t<610;++t) {
      send(s,0,fast,t,t);
      send(s,0,slow,t,t);
      if(t%3==0) send(s,1,other,t,t);
      if(t==604) assert(get(s,0,t,out)==2);
    }
    assert(get(s,0,609,out)==1 && out.matches==3 && out.reference_gid[1]=='4');
    // Both high writers restart at new hardware counters. Prior-generation matches cannot carry over.
    send(s,0,fast,610,0);
    send(s,0,slow,610,0);
    assert(get(s,0,610,out)==2);
  }
  {
    SourceTracking s(Window,false);
    feed(s,1,200,false);
    assert(get(s,0,200,out)==2);
    for (uint8_t n=5;n<10;++n) send(s,0,Gid{n},201,201);
    assert(get(s,0,201,out)==2);
  }
  {
    SourceTracking s(Window,true);
    for (int t=1;t<130;++t) {
      send(s,0,fast,t,t,-1,4);
      send(s,0,slow,t,t,-1,5,1);
      if (!(t%20)) send(s,1,low,t,t);
    }
    assert(get(s,0,129,out)==5);
    assert(get(s,1,129,out)==1);
  }
  {
    SourceTracking s(Window,true);
    // Two matched ticks followed by many duplicate echoes cannot become a third vote.
    for (int t=1;t<=4;++t) {
      send(s,0,fast,t,t);
      send(s,0,slow,t,t);
      if(t<=3) send(s,1,low,t,t);
    }
    for(int t=5;t<=20;++t) {
      send(s,0,fast,t,3);
      send(s,1,low,t,3);
    }
    assert(get(s,0,20,out)==2);
    send(s,1,low,21,4);
    assert(get(s,0,21,out)==1 && out.matches==3);
  }
  {
    SourceTracking s(Window,true);
    send(s,0,fast,10,0xfffffffeu);
    send(s,0,fast,11,0xffffffffu);
    assert(get(s,0,11,out)==1);
    const auto generation=out.generation;
    send(s,0,fast,12,0);
    assert(get(s,0,12,out)==1 && out.generation==generation && out.tick==0);
  }
  {
    SourceTracking s(Window,true);
    // Under load three exact coincidences can span >350 ms even though both
    // inputs advance continuously. Once proven, the fast writer remains selected.
    for (int t=1;t<=1400;++t) {
      if(t%50!=0 || t%200==0) send(s,0,fast,t,t);
      if(t%10==0) send(s,0,slow,t,t);
      if(t%50==0) send(s,1,low,t,t);
      if(t>=600 && t%10==0)
        assert(get(s,0,t,out)==1 && out.gid[1]=='1' && out.matches==3);
    }
    // Loss of the referee still blocks a multi-writer source at 350 ms.
    feed(s,1401,1751,false);
    assert(get(s,0,1751,out)==2);
  }
  {
    SourceTracking s(Window,true);
    // A single high-rate writer must not change epochs every time the slower
    // publisher samples a different angle at the same hardware tick.
    for (int t=1;t<1300;++t) {
      send(s,0,fast,t,t);
      if (t%50==0) send(s,1,low,t,t,t%100==0?3:-1);
      if (t>1) assert(get(s,0,t,out)==1 && out.writers==1 && out.gid[1]=='1');
    }
  }
  std::cout<<"11 joint writer tracking scenarios passed\n";
}
