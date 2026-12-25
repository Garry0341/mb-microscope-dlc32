// Host integration: compile the project's real Stepper.cpp. Replace the
// block producer, hardware clock, spindle and step pins only.
#include <cassert>
#include "ScopeMotion.h"
#include <cstdio>
#include <cmath>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>
#define SCOPE_STEPPER_HOST_TEST
#define SCOPE_DLC32
#define IRAM_ATTR
constexpr int MAX_N_AXIS=6, X_AXIS=0, ACCELERATION_TICKS_PER_SECOND=100;
using AxisMask=uint32_t;
using axis_t=int;
using SpindleSpeed=uint32_t;
enum class State {Cycle, Hold, SafetyDoor, Homing, Jog};
enum class SpindleState {Disable, Ccw};
struct plan_block_t {
    uint32_t steps[6], step_event_count, direction_bits;
    float millimeters, entry_speed_sqr, acceleration, deceleration, programmed_rate;
    SpindleState spindle;
    unsigned spindle_speed;
};
static std::deque<plan_block_t> queue;
static plan_block_t* plan_get_current_block() { return queue.empty()?nullptr:&queue.front(); }
static plan_block_t* plan_get_system_motion_block() { return plan_get_current_block(); }
static void plan_discard_current_block(){queue.pop_front();}
static float plan_get_exec_block_exit_speed_sqr(){return queue.size()>1?queue[1].entry_speed_sqr:0;}
static float plan_compute_profile_nominal_speed(plan_block_t* b){return b->programmed_rate;}
static bool probing=false;
static State mode;
static bool state_is(State s){return s==mode;}
static struct System {
    struct {bool executeSysMotion,executeHold,updateSpindleSpeed,endMotion;} step_control;
    void set_spindle_speed(int) {}
    State state(){return mode;}
} sys;
static struct Config {std::string _board="MKS-DLC32 V2.2";} machine,*config=&machine;
static struct Spindle { bool isRateAdjusted(){return false;} unsigned mapSpeed(SpindleState,unsigned){return 0;} } tool,*spindle=&tool;
static void (*spindle_isr_speed_fn)(Spindle*,unsigned)=nullptr;
static void set_bitnum(unsigned& v,int i){v|=1u<<i;}
static int cycleStopEvent,stops;
static void protocol_send_event_from_ISR(int*){++stops;}
static void protocol_cancel_disable_steppers(){}
static void protocol_disable_steppers(){}
namespace Axes {constexpr int _numberAxis=3; void set_disable(bool,bool){}}
static int pos[3],period;
static double time_s;
static std::vector<double> stamps[3];
namespace Machine { namespace Stepping {
    constexpr unsigned fStepperTimer=20000000, _segments=12;
    void startTimer(){}
    void reset(){}
    void setTimerPeriod(int v){period=v;}
    void unstep(){}
    void step(unsigned mask,unsigned dir){
        for(int i=0;i<3;++i) if(mask & (1<<i)){
            stamps[i].push_back(time_s);
            pos[i]+=dir&(1<<i)?-1:1;
        }
    }
}}
namespace Stepping = Machine::Stepping;
#include "../../FluidNC/src/Stepper.cpp"
ScopeIS::Profile ScopeIS::profile {};

static void clearAll(State s=State::Cycle) {
    Stepper::reset(); mode=s; sys.step_control={}; queue.clear();
    probing=false; stops=period=0; time_s=0;
    for (int i=0;i<3;++i) {pos[i]=0; stamps[i].clear();}
}
static void line(int x,int y,int z,float v,float a,float brake=0,float spm=100) {
    plan_block_t b {};
    int d[]={x,y,z};
    for(int i=0;i<3;++i) {
        b.steps[i]=unsigned(abs(d[i]));
        b.step_event_count=std::max(b.step_event_count,b.steps[i]);
        if(d[i]<0) b.direction_bits|=1u<<i;
    }
    b.millimeters=sqrtf(float(x*x+y*y+z*z))/spm;
    b.programmed_rate=60*v; b.acceleration=3600*a; b.deceleration=3600*(brake?brake:a);
    queue.push_back(b);
}
static void start(){
    Stepper::prep_buffer(); Stepper::wake_up();
}
static bool tick(){
    if(!Stepper::pulse_func()) return false;
    assert(period>0 && time_s<10);
    time_s+=period/20000000.;
    Stepper::prep_buffer();
    return true;
}
static void finish(){
    while(tick()) {}
    assert(stops==1);
}
// Independent geometric oracle for the test fixture: clip parametric
// segments to each closed rectangle using entry and exit times.
static bool oracle(const float* a,const float* b,double pad){
    auto intersects=[&](double l,double r,double top){
        double enter=0,exit=1;
        auto clip=[&](int i,double lo,double hi){
            double d=double(b[i])-a[i];
            if(d==0)return lo<=a[i]&&a[i]<=hi;
            double p=(lo-a[i])/d,q=(hi-a[i])/d;
            enter=std::max(enter,std::min(p,q));
            exit=std::min(exit,std::max(p,q));
            return enter<=exit;
        };
        return clip(0,l,r)&&clip(1,0,top);
    };
    return !intersects(0,24+pad,18+pad)&&!intersects(120-pad,150,40+pad);
}
int main(int argc, char** argv) {
    assert(argc==3);
    Stepper::init();
    ScopeIS::Profile target {};
    assert(ScopeIS::parse(argv[1],target));
    ScopeIS::profile=target;
    clearAll(State::Jog); line(0,0,1,1,15); start(); finish();
    assert(pos[2]==1 && pos[0]==0 && pos[1]==0);
    clearAll(State::Jog); line(0,0,-1,1,15); start(); finish();
    assert(pos[2]==-1 && stamps[2].size()==1);
    clearAll(State::Homing); sys.step_control.executeSysMotion=true;
    line(40,0,0,2,50); start(); assert(!shaping); finish(); assert(pos[0]==40);
    clearAll(); probing=true; line(0,0,50,1,15); start(); assert(!shaping); finish(); assert(pos[2]==50);
    clearAll(); line(5000,-2701,27,115,1500); start();
    for(int i=0;i<4000;++i) assert(tick());
    assert(shaper.pending && pos[0]>0);
    int atStop=pos[0]; Stepper::stop_stepping();
    for(unsigned i=0;i<2*target.tail;++i) assert(!tick());
    assert(pos[0]==atStop && !stops);
    clearAll(); line(13000,-7133,22,100,1800); start();
    for(int i=0;i<4000;++i) assert(tick());
    mode=State::Hold; sys.step_control.executeHold=true;
    assert(Stepper::update_plan_block_parameters()); finish();
    assert(pos[0]>0 && pos[0]<13000 && !shaper.pending);
    printf("Held %d %d %d remaining %f phase %d %d %d\n",pos[0],pos[1],pos[2],prep.steps_remaining,shaper.phase[0],shaper.phase[1],shaper.phase[2]);
    mode=State::Cycle; sys.step_control={}; stops=0;
    assert(Stepper::update_plan_block_parameters());
    queue[0].entry_speed_sqr=0; start(); finish();
    printf("Resumed %d %d %d remaining %f phase %d %d %d\n",pos[0],pos[1],pos[2],prep.steps_remaining,shaper.phase[0],shaper.phase[1],shaper.phase[2]); fflush(stdout);
    assert(pos[0]==13000 && pos[1]==-7133 && pos[2]==22);
    clearAll();
    for(int i=0;i<35;++i){line(120,-15,0,20,2000);line(-120,15,0,20,2000);}
    start(); finish(); assert(!pos[0] && !pos[1] && !pos[2]);
    clearAll(); line(500,0,0,30,500); start();
    while (!queue.empty() || segment_buffer_tail != segment_buffer_head) assert(tick());
    assert(shaper.pending);
    Stepper::stop_stepping();
    atStop=pos[0];
    for(unsigned i=0;i<=target.tail;++i) assert(!tick());
    assert(pos[0]==atStop);
    clearAll();
    for (int i=0;i<10;++i) line(21,0,0,30,500);
    start(); finish(); assert(pos[0]==210);
    ScopeIS::profile={}; stops=0; line(-80,0,0,20,500);
    start(); assert(!shaping); finish(); assert(pos[0]==130);
    Scope::Zones zones{24,18,30,40};
    int count=0,detours=0;
    for(int x=0;x<=150;x+=5) for(int y=0;y<=150;y+=5)
    for(int u=0;u<=150;u+=5) for(int v=0;v<=150;v+=5) {
        float a[]={float(x),float(y)},b[]={float(u),float(v)};
        Scope::Route route;
        bool valid=oracle(a,a,.0125)&&oracle(b,b,.0125);
        assert(route.solve(zones,150,150,a,b,.0125f,.035f,200)==valid);
        count++;
        if(!valid)continue;
        float m=.0125f+.035f*(route.cap?route.cap/60:200)*.9999f;
        auto c=route.bend?route.via:b;
        assert(zones.clear(150,150,a,c,m)&&zones.clear(150,150,c,b,m));
        assert(oracle(a,c,m-1e-5)&&oracle(c,b,m-1e-5));
        if(route.bend)detours++;
    }
    printf("routes %d, detours %d\n",count,detours);
    float demoA[]={10,25},demoB[]={30,10};
    Scope::Route demo;
    assert(!oracle(demoA,demoB,0));
    assert(demo.solve(zones,150,150,demoA,demoB,.0125f,0,200)&&demo.bend);
    printf("XY demo (10,25) -> (%.4f,%.4f) -> (30,10), cut 24x18, shaper off\n",demo.via[0],demo.via[1]);
    for(int f=15;f<=80;f++){
        auto tone=Scope::Tone::make(f,80,3000,200);
        assert(tone.steps>0 && tone.a<=3000 && tone.peak<=200);
        ScopeIS::profile={}; clearAll();
        for(int i=0;i<20;i++)line((i%2?-2:2)*tone.steps,0,0,tone.peak,tone.a,0,80);
        start();finish();assert(!pos[0]);
        if(f%10==0)printf("tone %d %.3f Hz\n",f,10/time_s);
        assert(fabs(10/time_s-f)<f*.025);
    }
    FILE* out=fopen(argv[2],"wb"); assert(out);
    for(int shaped=0;shaped<2;shaped++)for(int axis=0;axis<2;axis++)for(int steps:{-8800,80,8800}){
        ScopeIS::profile=shaped?target:ScopeIS::Profile{};
        clearAll();line(axis?0:steps,axis?steps:0,0,200,9000,5000,80);
        start();finish();
        assert(pos[axis]==steps && stamps[axis].size()==abs(steps));
        double t=(abs(steps)==80?sqrt(2*(1./9000+1./5000)):110./200+100./9000+100./5000)+ScopeIS::profile.tail/25000.;
        printf("high %d %d %d expected %.6f got %.6f\n",shaped,axis,steps,t,time_s);fflush(stdout);
        assert(fabs(time_s-t)<.002);
        if(steps==8800){
            fwrite(&time_s,sizeof(double),1,out);
            fwrite(stamps[axis].data(),sizeof(double),steps,out);
        }
    }
    int mm,v,a;
    while(scanf("%d%d%d",&mm,&v,&a)==3) {
        for(int shaped=0;shaped<=1;++shaped){
            ScopeIS::profile=shaped?target:ScopeIS::Profile{};
            clearAll();
            // Each axis separately, independent straight-line moves.
            for(int axis=0;axis<2;++axis) {
                clearAll();
                line(axis?0:mm*100,axis?mm*100:0,0,float(v),float(a));
                start(); assert(shaping==bool(shaped)); finish();
                assert(pos[axis]==100*mm && int(stamps[axis].size())==100*mm);
                fwrite(&time_s,sizeof(double),1,out);
                fwrite(stamps[axis].data(),sizeof(double),stamps[axis].size(),out);
            }
        }
    }
    return fclose(out);
}
