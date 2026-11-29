#pragma once
#include "../hand_pose.h"

namespace gx_hands_test {

using namespace gx_hands;

struct HandShape {
    double curl[FINGER_COUNT]={0,0,0,0};
    int pinchFinger=-1;
    double pinchGap=.004;
};

inline HandShape open_hand(){return HandShape();}

inline HandShape fist(){
    HandShape s;for(double& c:s.curl)c=1;
    return s;
}

inline HandShape finger_gun(){
    HandShape s;s.curl[INDEX]=0;s.curl[MIDDLE]=s.curl[RING]=s.curl[LITTLE]=1;
    return s;
}

inline HandShape pinch(int finger,double gap=.004){
    HandShape s;s.pinchFinger=finger;s.pinchGap=gap;
    if(finger>=0)s.curl[finger]=.35;
    return s;
}

struct FingerLayout {
    double lateral,proximal,intermediate,distal;
};

inline FingerLayout layout(int finger){
    static const FingerLayout table[FINGER_COUNT]={
        {-.025,.045,.025,.022},{-.007,.048,.028,.023},{.011,.045,.027,.022},{.027,.035,.020,.019}};
    return table[finger];
}

inline Vec3 flexed_direction(double angle){return vec(0,-std::sin(angle),-std::cos(angle));}

inline HandSample make_hand(unsigned hand,Vec3 palmPosition,Quat rotation,const HandShape& shape){
    const double side=hand==1?1:-1;
    Vec3 local[JOINT_COUNT];
    local[PALM]=vec(0,0,0);
    local[WRIST]=vec(0,0,.045);
    for(int f=INDEX;f<=LITTLE;++f){
        const FingerLayout l=layout(f);
        const unsigned base=finger_base(Finger(f));
        const double x=l.lateral*side;
        local[base]=vec(x*.6,0,.035);
        local[base+1]=vec(x,0,-.045);
        const double c=shape.curl[f];
        const double angles[3]={c*1.57,c*1.75,c*1.22};
        const double lengths[3]={l.proximal,l.intermediate,l.distal};
        double accumulated=0;
        for(unsigned k=0;k<3;++k){
            accumulated+=angles[k];
            local[base+2+k]=local[base+1+k]+flexed_direction(accumulated)*lengths[k];
        }
    }
    local[THUMB_METACARPAL]=vec(-.020*side,-.012,.025);
    local[THUMB_PROXIMAL]=vec(-.040*side,-.015,.000);
    if(shape.pinchFinger>=0){
        const Vec3 target=local[finger_tip(Finger(shape.pinchFinger))]+vec(-shape.pinchGap*side,0,0);
        local[THUMB_TIP]=target;
        local[THUMB_DISTAL]=local[THUMB_PROXIMAL]+(target-local[THUMB_PROXIMAL])*.55;
    }else{
        local[THUMB_DISTAL]=vec(-.055*side,-.018,-.028);
        local[THUMB_TIP]=vec(-.065*side,-.020,-.055);
    }
    HandSample sample;sample.active=true;
    for(unsigned j=0;j<JOINT_COUNT;++j){
        Joint& joint=sample.joints[j];
        joint.position=palmPosition+rotate(rotation,local[j]);
        joint.orientation=rotation;
        joint.radius=.01;
        joint.valid=true;
        joint.tracked=true;
    }
    return sample;
}

inline HandSample lost_hand(){return HandSample();}

}
