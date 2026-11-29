#pragma once
#include "hand_pose.h"

namespace gx_hands {

inline double smoothing_alpha(double cutoffHz,double dt){
    const double tau=1/(2*3.14159265358979323846*cutoffHz);
    return 1/(1+tau/dt);
}

struct FilterTuning {
    double minCutoffHz=0;
    double positionBeta=0;
    double rotationBeta=0;
    double derivativeCutoffHz=1;
    bool enabled=false;
};

inline FilterTuning tuning_for(double smoothing){
    FilterTuning t;
    if(!(smoothing>0))return t;
    const double s=smoothing>1?1:smoothing;
    t.enabled=true;
    t.minCutoffHz=12*(1-s)+.6*s;
    t.positionBeta=4;
    t.rotationBeta=2;
    return t;
}

class PoseFilter {
    bool primed=false;
    double lastSeconds=0;
    Vec3 position,velocity;
    Quat rotation;
    double angularSpeed=0;
public:
    void reset(){primed=false;velocity=Vec3();angularSpeed=0;}
    bool ready()const{return primed;}
    GxPose apply(const GxPose& raw,double seconds,const FilterTuning& t){
        const Vec3 p=vec(raw.x,raw.y,raw.z);
        Quat q=quat(raw.qx,raw.qy,raw.qz,raw.qw);
        const double dt=seconds-lastSeconds;
        if(t.enabled&&primed&&dt==0&&length(p-position)<=.30)return to_pose(position,rotation);
        if(!t.enabled||!primed||!(dt>0)||dt>.25||length(p-position)>.30){
            primed=true;lastSeconds=seconds;position=p;rotation=q;velocity=Vec3();angularSpeed=0;
            return raw;
        }
        lastSeconds=seconds;
        const Vec3 measuredVelocity=(p-position)*(1/dt);
        velocity=velocity+(measuredVelocity-velocity)*smoothing_alpha(t.derivativeCutoffHz,dt);
        const double positionCutoff=t.minCutoffHz+t.positionBeta*length(velocity);
        position=position+(p-position)*smoothing_alpha(positionCutoff,dt);
        double alignment=rotation.x*q.x+rotation.y*q.y+rotation.z*q.z+rotation.w*q.w;
        if(alignment<0){q=quat(-q.x,-q.y,-q.z,-q.w);alignment=-alignment;}
        const double angle=2*std::acos(alignment>1?1:alignment);
        angularSpeed=angularSpeed+(angle/dt-angularSpeed)*smoothing_alpha(t.derivativeCutoffHz,dt);
        const double k=smoothing_alpha(t.minCutoffHz+t.rotationBeta*angularSpeed,dt);
        Quat blended=quat(rotation.x+(q.x-rotation.x)*k,rotation.y+(q.y-rotation.y)*k,
                          rotation.z+(q.z-rotation.z)*k,rotation.w+(q.w-rotation.w)*k);
        const double n=norm(blended);
        rotation=n>1e-9?quat(blended.x/n,blended.y/n,blended.z/n,blended.w/n):q;
        return to_pose(position,rotation);
    }
};

}
