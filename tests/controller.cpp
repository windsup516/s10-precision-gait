#include "precision_gait.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using namespace s10precise;

struct Fixture {
    Assist assist;
    float obs[57]{};
    int tick=0;
    Action stock{}, current{};
    Fixture(){
        obs[5]=-1;
        for(int j=0;j<16;++j) stock[j]=(j-6)*.01f;
    }
    int step(float x,float y,float w){
        const float command[3]{x,y,w};
        current=stock;
        assist.update(obs,command,tick++,current.data());
        std::copy_n(current.data(),16,obs+41);
        for(auto v:current) assert(std::isfinite(v));
        return assist.mode();
    }
};
int main() {
    Fixture f;
    for(int k=0;k<150;++k){assert(f.step(.05,0,0)==-1); assert(f.current==f.stock);}
    for(int k=0;k<70;++k){
        assert(f.step(0,.05,.02)==-1);
        assert(f.step(-.05,0,0)==-1);
        assert(f.step(0,0,0)==-1);
        assert(f.step(.35,0,0)==-1);
        assert(f.current==f.stock);
    }
    for(int i=0;i<500;++i)assert(f.step(.05,0,0)==0);
    for(int i=0;i<500;++i)assert(f.step(0,.05,0)==1);
    for(int i=0;i<500;++i)assert(f.step(0,0,.05)==2);
    for(int i=0;i<50;++i)assert(f.step(0,0,0)==2);
    for(int i=12;i<16;++i)assert(std::abs(f.current[i])<1e-5);
    for(int i=0;i<10;++i)assert(f.step(.25,0,0)==-1);
    assert(f.current==f.stock);
    assert(f.step(.05,0,0)==0);
    f.obs[5]=-.75;
    assert(f.step(.05,0,0)==-1);
    assert(f.current==f.stock);
    f.obs[5]=-1;
    for(int i=0;i<40;++i)assert(f.step(.05,0,0)==-1);
    assert(f.step(.05,0,0)==0);
    f.obs[9]=std::numeric_limits<float>::quiet_NaN();
    assert(f.step(.05,0,0)==-1);
    assert(f.current==f.stock);
    f.assist.reset();
    f.obs[9]=0.;
    assert(f.step(0.,.05,0.)==1);
    f.obs[1]=.5f;
    assert(f.step(.05,0.,0.)==-1);
    assert(f.current==f.stock);
    std::cout<<"Warm-up, neutral, reverse, mixed, x, y, yaw, restart, release, attitude, "
                "sensor and cooldown checks passed\n";
}
