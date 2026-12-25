#pragma once
#include <cmath>
#include <stdint.h>
#include <initializer_list>
namespace Scope {
enum Field { Feed, Accel, Brake, MaxFeed, MaxAccel, MaxBrake, Jog, Fields };
struct Rates {
    float v[Fields];
    bool valid(float steps) const {
        for (float x:v) if (!std::isfinite(x) || x <= 0) return false;
        return v[Feed]<=v[MaxFeed] && v[Jog]<=v[MaxFeed] && v[Accel]<=v[MaxAccel] && v[Brake]<=v[MaxBrake] &&
            v[MaxFeed]*steps<=25000 && v[MaxFeed]*60<=250000 && v[MaxAccel]<=100000 && v[MaxBrake]<=100000;
    }
};
struct Zones {
    float left, lh, right, rh;
    // 允许全 0 表示“暂未启用缺口避让，仅执行外框软限位”
    bool disabled() const { return left==0 && lh==0 && right==0 && rh==0; }
    bool enabled() const { return !disabled(); }
    bool valid(float w,float h) const {
        if (disabled()) return w>0 && h>0;
        return left>0 && right>0 && left+right<w && lh>0 && rh>0 && lh<h && rh<h;
    }
    // Segment intersects x<=width AND y<=height in local corner coordinates.
    static bool hits(float x,float y,float u,float v,float width,float height) {
        if (x>u) return hits(u,v,x,y,width,height);
        if (x>width || (y>height && v>height)) return false;
        if (y<=height || u<=width) return true;
        return (y-height)*(u-x) <= (y-v)*(width-x);
    }
    bool clear(float w,float h,const float* a,const float* b,float pad=0) const {
        if (!valid(w,h)) return false;
        for (auto p:{a,b}) if (!(p[0]>=0 && p[0]<=w && p[1]>=0 && p[1]<=h)) return false;
        if (disabled()) return true;
        return !hits(a[0],a[1],b[0],b[1],left+pad,lh+pad) &&
               !hits(w-a[0],a[1],w-b[0],b[1],right+pad,rh+pad);
    }
};
struct Route {
    float via[2]={};
    bool bend=false;
    float cap=0; // mm/min, zero means no extra limit
    bool solve(const Zones& z,float w,float h,const float* a,const float* b,float step,float lag,float speed){
        const float pad=step+lag*speed;
        if(!z.clear(w,h,a,a,step)||!z.clear(w,h,b,b,step))return false;
        if(z.disabled())return true;
        // 保留因果卷积核对连续过弯的尾窗净空约束，仅在贴近禁区边沿窄带内用低爬行速度脱困而不锁死。
        auto ok=[&](const float* c,float m){return z.clear(w,h,a,c,m)&&z.clear(w,h,c,b,m);};
        if(z.clear(w,h,a,b,pad))return true;
        float best=INFINITY;
        auto tryVia=[&](float x,float y,float m){
            float c[]={x,y};
            if(!ok(c,m))return;
            const float d=hypotf(x-a[0],y-a[1])+hypotf(x-b[0],y-b[1]);
            if(d<best){best=d;via[0]=x;via[1]=y;bend=true;}
        };
        for(float m:{pad,step}){
            if(z.clear(w,h,a,b,m))break;
            tryVia(b[0],a[1],m);
            tryVia(a[0],b[1],m);
            tryVia(z.left+m+step,z.lh+m+step,m);
            tryVia(w-z.right-m-step,z.rh+m+step,m);
            if(bend)break;
        }
        auto c=bend?via:b;
        if(!ok(c,step))return false;
        if(lag>0 && !ok(c,pad)){
            float lo=0,hi=speed;
            for(int i=0;i<20;i++){
                float v=(lo+hi)/2;
                if(ok(c,step+v*lag))lo=v;else hi=v;
            }
            // 贴边窄带(60*lo < 1)不再返回 false 锁死，改用 1 mm/min 安全爬行脱困
            cap=fmaxf(60.0f*lo, 1.0f);
        }
        return true;
    }
};
bool route(Route& r,const float* a,const float* b,float requestedFeedMmMin=0);
// A full cycle has four equal ramps. Quantize amplitude down, then lower
// acceleration to maintain the requested frequency at integral step endpoints.
struct Tone {
    int steps;
    float a, peak;
    static Tone make(float hz,float spm,float cap,float speed) {
        const float n = fminf(cap/(32*hz*hz), fminf(speed/(8*hz), 1.0f))*spm;
        const int steps = int(floorf(n));
        return {steps,32*hz*hz*steps/spm,8*hz*steps/spm};
    }
};
extern Rates rates[3];
extern Zones zones;
extern float acceleration, braking;
extern bool sweeping;
extern unsigned revision;
void begin();
void pump();
void cancelSweep();
bool geometryReady();
bool path(const float* a,const float* b);
float defaultFeed(unsigned axes, bool jog);
bool setOverride(const char* words);
bool saveRates(int axis,const Rates& values);
bool saveZones(Zones value);
bool canHome(unsigned axes);
bool calibrated();
bool shapingEnabled();
bool configChanged();
}
