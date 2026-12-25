#include "ScopeMotion.h"
#include "ScopePanel.h"
#include "ScopeShaper.h"
#include "Settings.h"
#include "SettingsDefinitions.h"
#include "Machine/MachineConfig.h"
#include "Machine/Homing.h"
#include "MotionControl.h"
#include "Protocol.h"
#include "Planner.h"
#include "Job.h"
#include <Preferences.h>
#include <algorithm>
#include <cstring>

namespace Scope {
Rates rates[3];
Zones zones {};
float acceleration=0, braking=0;
bool sweeping=false;
unsigned revision=0;
static Preferences nv;
static char keys[][4]={"x","y","z"};
static bool yamlChanged=false;
struct ConfigSig {
    float spm[3];
    float travel[3];
    char  file[52];
};
static ConfigSig currentSig() {
    ConfigSig s {};
    for (int i = 0; i < 3; ++i) {
        s.spm[i]    = Axes::_axis[i]->_stepsPerMm;
        s.travel[i] = Axes::_axis[i]->_maxTravel;
    }
    if (config_filename) {
        strncpy(s.file, config_filename->get(), sizeof(s.file) - 1);
    }
    return s;
}
static bool sameSig(const ConfigSig& a, const ConfigSig& b) {
    if (strcmp(a.file, b.file) != 0) return false;
    for (int i = 0; i < 3; ++i) {
        if (fabsf(a.spm[i] - b.spm[i]) > 1e-3f || fabsf(a.travel[i] - b.travel[i]) > 1e-3f) return false;
    }
    return true;
}
bool configChanged() { return yamlChanged; }
static float width(){return Axes::_axis[0]->_maxTravel;}
static float height(){return Axes::_axis[1]->_maxTravel;}
static bool stationary(){return (state_is(State::Idle)||state_is(State::Alarm)) && !sweeping && !plan_get_current_block();}
static void apply(int i,const Rates& r) {
    rates[i]=r;
    Axes::_axis[i]->_maxRate=r.v[MaxFeed]*60;
    Axes::_axis[i]->_acceleration=r.v[MaxAccel];
    ++revision;
}
bool saveRates(int i,const Rates& r) {
    if (i<0 || i>=3 || !stationary() || !r.valid(Axes::_axis[i]->_stepsPerMm)) return false;
    if (nv.putBytes(keys[i],&r,sizeof(r))!=sizeof(r)) return false;
    const auto sig = currentSig();
    nv.putBytes("sig", &sig, sizeof(sig));
    yamlChanged = false;
    apply(i,r);
    return true;
}
bool saveZones(Zones z) {
    if (!stationary() || !z.valid(width(),height())) return false;
    if ((scopeHomedAxes()&3)==3 && !z.clear(width(),height(),gc_state.position,gc_state.position)) return false;
    if (nv.putBytes("zones",&z,sizeof(z))!=sizeof(z)) return false;
    zones=z; ++revision;
    return true;
}
bool geometryReady(){
    auto x=Axes::_axis[0]->_homing, y=Axes::_axis[1]->_homing;
    for(int i=0;i<2;i++){
        auto a=Axes::_axis[i];auto motor=a->_motors[0];
        if(!a->_softLimits || !motor || !motor->_hardLimits || !motor->hasSwitches() ||
            !motor->supports_homing_dir(i==1))return false;
    }
    return x && y && x->_cycle==2 && y->_cycle==1 && !x->_positiveDirection && y->_positiveDirection &&
        x->_mpos==0 && fabsf(y->_mpos-height())<.001f && scopeHomeAvailable(0) && scopeHomeAvailable(1)
        && zones.valid(width(),height());
}
bool canHome(unsigned mask) {
    if (mask && !(mask&3)) return true;
    if (!geometryReady()) return false;
    if (!mask || mask==2) return true;
    if (mask==1) {
        // 避让区未启用(0,0,0,0)时允许单轴 X 归零以兼容协议验收；启用避让区时强制先 Y 且高于左缺口
        if (zones.disabled()) return true;
        return (scopeHomedAxes()&2) && get_mpos()[1]>zones.lh;
    }
    return false;
}
bool route(Route& r,const float* a,const float* b,float requestedFeedMmMin){
    if(a[0]==b[0] && a[1]==b[1]) return true;
    if(!geometryReady() || (scopeHomedAxes()&3)!=3) return false;
    const float maxSpd = std::max(Axes::_axis[0]->_maxRate, Axes::_axis[1]->_maxRate) / 60.0f;
    const float useSpd = requestedFeedMmMin > 0 ? fminf(requestedFeedMmMin / 60.0f, maxSpd) : maxSpd;
    return r.solve(zones,width(),height(),a,b,std::max(1/Axes::_axis[0]->_stepsPerMm,1/Axes::_axis[1]->_stepsPerMm),
        float(ScopeIS::profile.tail)/ScopeIS::Hz, useSpd);
}
bool path(const float* a,const float* b) {
    if(a[0]==b[0] && a[1]==b[1]) return true;
    if(!geometryReady() || (scopeHomedAxes()&3)!=3) return false;
    // Bound inter-axis delay at the configured peak speed. Include a pulse
    // of position uncertainty on both axes at the two cutouts.
    const float margin=std::max(1/Axes::_axis[0]->_stepsPerMm,1/Axes::_axis[1]->_stepsPerMm)+
        ScopeIS::profile.tail*std::max(Axes::_axis[0]->_maxRate,Axes::_axis[1]->_maxRate)/(60*ScopeIS::Hz);
    return zones.clear(width(),height(),a,b,margin);
}
float defaultFeed(unsigned mask,bool jog) {
    float limit=250000;
    for(int i=0;i<3;i++) if(mask&(1<<i)) limit=fminf(limit,rates[i].v[jog?Jog:Feed]*60);
    return limit;
}
static bool fields(const char* p,float* out,int count){
    for(int i=0;i<count;i++){
        char* end;
        out[i]=strtof(p,&end);
        if (p==end || !std::isfinite(out[i]) || *end!=(i==count-1?0:',')) return false;
        p=end+1;
    }
    return true;
}
bool setOverride(const char* p){
    float a=0,d=0; unsigned seen=0;
    if(!*p) return false;
    while(*p){
        char key=*p++;
        unsigned flag=key=='S'?1:key=='D'?2:0;
        if(!flag || (flag&seen)) return false;
        seen|=flag;
        char* end; float value=strtof(p,&end);
        if(p==end || !std::isfinite(value) || value<0 || value>100000) return false;
        (flag==1?a:d)=value; p=end;
    }
    acceleration=a; braking=seen&2?d:a;
    return true;
}

static Error settings(const char* p,AuthenticationLevel,Channel& out){
    if(p && *p){
        if(!stationary()) return Error::IdleError;
        if(!strncmp(p,"CUT,",4)){
            float v[4];
            if(!fields(p+4,v,4) || !saveZones({v[0],v[1],v[2],v[3]})) return Error::InvalidValue;
        } else {
            Rates r;
            if(*p<'X'||*p>'Z'||p[1]!=','||!fields(p+2,r.v,Fields)||!saveRates(*p-'X',r)) return Error::InvalidValue;
        }
    }
    char line[180];
    for(int i=0;i<3;i++){
        auto v=rates[i].v;
        snprintf(line,sizeof(line),"SM,%c,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g",
            'X'+i,v[0],v[1],v[2],v[3],v[4],v[5],v[6],Axes::_axis[i]->_stepsPerMm,Axes::_axis[i]->_maxTravel);
        log_stream(out,line);
    }
    snprintf(line,sizeof(line),"SM,CUT,%.6g,%.6g,%.6g,%.6g",zones.left,zones.lh,zones.right,zones.rh);
    log_stream(out,line);
    return Error::Ok;
}
static Error status(const char*,AuthenticationLevel,Channel& out){
    char line[164]; auto pos=get_mpos();
    snprintf(line,sizeof(line),"MS,%.4f,%.4f,%.4f,%u,%d,%d,%d,%d,%d,%d,%d,%u,%.4g,%.4g,%u",
        pos[0],pos[1],pos[2],scopeHomedAxes(),scopeReleased(),scopeLampBound()?scopeLampPercent():-1,
        geometryReady(),shapingEnabled(),sweeping,state_is(State::Idle),calibrated(),scopeAlarm(),acceleration,braking,revision);
    log_stream(out,line);
    return Error::Ok;
}

static struct Sweep {
    int axis, hz, end, sign, count;
    float start[MAX_N_AXIS], cap;
    bool complete;
} sweep;
static Tone tone(int i,int hz,float cap){
    return Tone::make(hz,Axes::_axis[i]->_stepsPerMm,cap,rates[i].v[MaxFeed]);
}
static Error startSweep(const char* p,AuthenticationLevel,Channel& out){
    if (!state_is(State::Idle)||sweeping||plan_get_current_block()||scopeReleased()||scopeAlarm()||
        !geometryReady()||(scopeHomedAxes()&3)!=3||shapingEnabled()||Job::active()||sys.f_override()!=100)
        return Error::IdleError;
    float args[3];
    if(!p || (*p!='X'&&*p!='Y') || p[1]!=',' || !fields(p+2,args,3) ||
       args[0]<10 || args[1]>150 || args[1]<args[0] || args[1]-args[0]>9 ||
       floorf(args[0])!=args[0] || floorf(args[1])!=args[1] || args[2]<=0) return Error::InvalidValue;
    int i=*p-'X';
    float cap=args[2];
    if (cap>fminf(rates[i].v[MaxAccel],rates[i].v[MaxBrake]) ||
        tone(i,int(args[1]),cap).steps<1) return Error::InvalidValue;
    float lo[MAX_N_AXIS],hi[MAX_N_AXIS];
    copyAxes(lo,gc_state.position); copyAxes(hi,lo);
    lo[i]-=1; hi[i]+=1;
    if(!path(lo,hi)) return Error::TravelExceeded;
    sweep={}; sweep.axis=i; sweep.hz=int(args[0]); sweep.end=int(args[1]); sweep.sign=1; sweep.cap=cap;
    copyAxes(sweep.start,gc_state.position);
    sweeping=true;
    log_stream(out,"SW,START");
    return Error::Ok;
}
void cancelSweep(){sweeping=false;}
void pump(){
    if(!sweeping) return;
    if(sys.abort() || scopeAlarm() || scopeReleased()){cancelSweep();return;}
    if(!state_is(State::Idle) && !state_is(State::Cycle)) return;
    if(sweep.complete){
        if(state_is(State::Idle)&&!plan_get_current_block()) cancelSweep();
        return;
    }
    // Never wait for planner space. Limit the amount of work per dispatch.
    for(int n=0;n<4 && !plan_check_full_buffer();n++){
        int i=sweep.axis;
        float dest[MAX_N_AXIS]; copyAxes(dest,sweep.start);
        bool last=sweep.hz>sweep.end;
        auto t=tone(i,last?sweep.end:sweep.hz,sweep.cap);
        if(!last) dest[i]+=sweep.sign*t.steps/Axes::_axis[i]->_stepsPerMm;
        plan_line_data_t line {};
        line.motion.noFeedOverride=1;
        line.feed_rate=t.peak*60; line.sweep_accel=t.a;
        if(!path(gc_state.position,dest)||!plan_buffer_line(dest,&line)){
            cancelSweep(); mc_critical(ExecAlarm::HardStop); return;
        }
        copyAxes(gc_state.position,dest);
        if(last){sweep.complete=true;return;}
        sweep.sign=-sweep.sign;
        if(++sweep.count>=2*std::max(2,(sweep.hz+4)/5)){
            sweep.count=0; ++sweep.hz;
        }
    }
}
void begin(){
    if(state_is(State::ConfigAlarm) || config->_board!="MKS-DLC32 V2.2" || Axes::_numberAxis!=3) return;
    if(!nv.begin("scope-motion",false)) log_error("Scope NVS unavailable");
    const ConfigSig sig = currentSig();
    ConfigSig savedSig {};
    const bool hasSig = nv.isKey("sig") && nv.getBytes("sig", &savedSig, sizeof(savedSig)) == sizeof(savedSig);
    yamlChanged = !hasSig || !sameSig(sig, savedSig);
    if (yamlChanged) {
        // 切换 YAML 或修改步距/行程时，严禁用旧 NVS 高速上限覆盖新配置的保守起步参数
        log_warn("Scope YAML/mechanics changed; using YAML motion limits until $SM saved");
    }
    for(int i=0;i<3;i++){
        auto a=Axes::_axis[i]; float v=a->_maxRate/60, acc=a->_acceleration;
        rates[i]={ { fminf(v,i==2?2.f:4.f),acc,acc,v,acc,acc,fminf(v,i==2?.5f:2.f) } };
        if(!yamlChanged && nv.isKey(keys[i])){
            Rates r;
            if(nv.getBytes(keys[i],&r,sizeof(r))==sizeof(r) && r.valid(a->_stepsPerMm)) apply(i,r);
            else log_error("Invalid saved motion limits");
        }
    }
    if(nv.isKey("zones")&&nv.getBytes("zones",&zones,sizeof(zones))!=sizeof(zones)) zones={};
    if(!zones.valid(width(),height())) zones={};
    new UserCommand("SM","Scope/Motion",settings,notIdleOrAlarm);
    // 改为 ReportCommand：纯只读查询不进 cmd_queue，规划器满时也不会阻塞网页轮询超时
    new ReportCommand("MS","Scope/Status",status,anyState);
    new AsyncUserCommand("SW","Scope/Sweep",startSweep,notIdleOrAlarm);
}
}
