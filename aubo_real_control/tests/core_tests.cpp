#include "control_core.hpp"
#include <iostream>
#include <functional>
using namespace real_control;
void require(bool x){if(!x)throw std::runtime_error("test failure");}
void rejects(const std::string&s){try{parse(s);}catch(const std::exception&){return;}throw std::runtime_error("invalid packet accepted");}
int main(){
 int count=0;auto test=[&](const char*name,std::function<void()>f){f();++count;std::cout<<"PASS "<<name<<'\n';};
 test("packet validation",[]{auto o=parse("TARGET_V1 1 1000 .5 0 .5 .2 0 0 .002 0 -1 0");require(o.sequence==1);rejects("TARGET_V1 -1 1000 .5 0 .5 .2 0 0 .002 0 -1 0");rejects("TARGET_V1 1 1000 .5 0 .5 .2 0 0 .002 -1 0 0");rejects("TARGET_V1 1 1000 .5 0 .5 .2 0 0 .002 0 -1 0 extra");rejects("TARGET_V1 1 nan .5 0 .5 .2 0 0 .002 0 -1 0");});
 test("TCP axis",[]{std::array<double,6> pose={0,0,0,-3.141592653589793/2,0,0};require(norm(add(toolAxis(pose),{0,-1,0}))<1e-9);});
 test("double threshold hysteresis",[]{Core c;Observation o;o.p={.5,0,.5};o.normal={0,-1,0};o.sigma=.002;
  c.step(o,{.5,-.11,.5},{0,0,0},1,.02,.03);c.step(o,{.5,-.11,.5},{0,0,0},1,.02,.03);require(c.state==Core::State::Follow);
  c.step(o,{.5,-.15,.5},{0,0,0},1,.02,.03);require(c.state==Core::State::Follow);
  c.step(o,{.5,-.25,.5},{0,0,0},1,.02,.03);c.step(o,{.5,-.25,.5},{0,0,0},1,.02,.03);require(c.state==Core::State::Approach);});
 test("moving synchronization dwell",[]{Core c;Observation o;o.p={.5,0,.5};o.v={.2,0,0};o.normal={0,-1,0};o.sigma=.002;
  for(int i=0;i<20;++i)c.step(o,{.5,-.11,.5},o.v,1,.02,.03);require(c.ready&&c.speed_ready);require(c.gap==.08);
  c.reset();require(!c.ready&&!c.speed_ready&&c.state==Core::State::Observe);});
 test("proximity alone is not synchronization",[]{Core c;Observation o;o.p={.5,0,.5};o.v={.2,0,0};o.normal={0,-1,0};o.sigma=.002;for(int i=0;i<30;++i)c.step(o,{.5,-.11,.5},{0,0,0},1,.02,.03);require(!c.ready&&!c.speed_ready);});
 test("joint speed and acceleration bounds",[]{std::array<double,6>q{},goal{},v{},vm{},am{};goal.fill(2);vm.fill(.3);am.fill(1);for(int k=0;k<40;++k){auto previous=v;q=boundedStep(q,goal,v,vm,am,.02);for(int i=0;i<6;++i){require(std::abs(v[i])<=.3+1e-9);require(std::abs(v[i]-previous[i])<=.02+1e-9);}}});
 std::cout<<count<<" offline tests passed; no SDK connection or motion performed\n";
}
