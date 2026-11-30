#pragma once
#include "bridge.h"
#include <cmath>

namespace gx_hands {

enum JointIndex {
    PALM=0,WRIST=1,
    THUMB_METACARPAL=2,THUMB_PROXIMAL=3,THUMB_DISTAL=4,THUMB_TIP=5,
    INDEX_METACARPAL=6,INDEX_PROXIMAL=7,INDEX_INTERMEDIATE=8,INDEX_DISTAL=9,INDEX_TIP=10,
    MIDDLE_METACARPAL=11,MIDDLE_PROXIMAL=12,MIDDLE_INTERMEDIATE=13,MIDDLE_DISTAL=14,MIDDLE_TIP=15,
    RING_METACARPAL=16,RING_PROXIMAL=17,RING_INTERMEDIATE=18,RING_DISTAL=19,RING_TIP=20,
    LITTLE_METACARPAL=21,LITTLE_PROXIMAL=22,LITTLE_INTERMEDIATE=23,LITTLE_DISTAL=24,LITTLE_TIP=25,
    JOINT_COUNT=26
};

enum Finger {INDEX=0,MIDDLE=1,RING=2,LITTLE=3,FINGER_COUNT=4};

struct Vec3 {
    double x=0,y=0,z=0;
};

inline Vec3 vec(double x,double y,double z){Vec3 v;v.x=x;v.y=y;v.z=z;return v;}
inline Vec3 operator+(Vec3 a,Vec3 b){return vec(a.x+b.x,a.y+b.y,a.z+b.z);}
inline Vec3 operator-(Vec3 a,Vec3 b){return vec(a.x-b.x,a.y-b.y,a.z-b.z);}
inline Vec3 operator*(Vec3 a,double k){return vec(a.x*k,a.y*k,a.z*k);}
inline double dot(Vec3 a,Vec3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline Vec3 cross(Vec3 a,Vec3 b){return vec(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x);}
inline double length(Vec3 a){return std::sqrt(dot(a,a));}
inline bool finite(Vec3 a){return std::isfinite(a.x)&&std::isfinite(a.y)&&std::isfinite(a.z);}
inline Vec3 normalized(Vec3 a){const double n=length(a);return n>1e-9?a*(1/n):vec(0,0,0);}
inline double clamp01(double v){return v<0?0:(v>1?1:v);}

struct Quat {
    double x=0,y=0,z=0,w=1;
};

inline Quat quat(double x,double y,double z,double w){Quat q;q.x=x;q.y=y;q.z=z;q.w=w;return q;}
inline bool finite(Quat q){return std::isfinite(q.x)&&std::isfinite(q.y)&&std::isfinite(q.z)&&std::isfinite(q.w);}
inline double norm(Quat q){return std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);}
inline Quat multiply(Quat a,Quat b){
    return quat(a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
                a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
                a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w,
                a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z);
}
inline Vec3 rotate(Quat q,Vec3 v){
    const Vec3 u=vec(q.x,q.y,q.z);
    const Vec3 t=cross(u,v)*2;
    return v+t*q.w+cross(u,t);
}
inline Quat axis_angle(Vec3 axis,double radians){
    const Vec3 a=normalized(axis);const double s=std::sin(radians/2);
    return quat(a.x*s,a.y*s,a.z*s,std::cos(radians/2));
}

inline Quat from_axes(Vec3 x,Vec3 y,Vec3 z){
    const double trace=x.x+y.y+z.z;
    Quat q;
    if(trace>0){
        const double s=std::sqrt(trace+1)*2;
        q=quat((y.z-z.y)/s,(z.x-x.z)/s,(x.y-y.x)/s,s/4);
    }else if(x.x>y.y&&x.x>z.z){
        const double s=std::sqrt(1+x.x-y.y-z.z)*2;
        q=quat(s/4,(y.x+x.y)/s,(z.x+x.z)/s,(y.z-z.y)/s);
    }else if(y.y>z.z){
        const double s=std::sqrt(1+y.y-x.x-z.z)*2;
        q=quat((y.x+x.y)/s,s/4,(z.y+y.z)/s,(z.x-x.z)/s);
    }else{
        const double s=std::sqrt(1+z.z-x.x-y.y)*2;
        q=quat((z.x+x.z)/s,(z.y+y.z)/s,s/4,(x.y-y.x)/s);
    }
    const double n=norm(q);
    return n>1e-9?quat(q.x/n,q.y/n,q.z/n,q.w/n):Quat();
}

struct Joint {
    Vec3 position;
    Quat orientation;
    double radius=0;
    bool valid=false;
    bool tracked=false;
};

struct HandSample {
    bool active=false;
    Joint joints[JOINT_COUNT];
};

struct Frame {
    Vec3 origin,x,y,z;
};

inline unsigned finger_base(Finger f){return INDEX_METACARPAL+5u*unsigned(f);}
inline unsigned finger_tip(Finger f){return finger_base(f)+4u;}

inline bool plausible_distance(const HandSample& s,unsigned a,unsigned b,double low,double high){
    const double d=length(s.joints[a].position-s.joints[b].position);
    return d>=low&&d<=high;
}

enum SampleProblem {
    SAMPLE_OK,SAMPLE_INACTIVE,SAMPLE_JOINT_INVALID,SAMPLE_NOT_FINITE,SAMPLE_BAD_ROTATION,
    SAMPLE_UNTRACKED,SAMPLE_PALM_WRIST,SAMPLE_THUMB_BONE,SAMPLE_FINGER_BONE
};

inline const char* sample_problem_name(SampleProblem problem){
    switch(problem){
    case SAMPLE_OK:return "ok";
    case SAMPLE_INACTIVE:return "inactive";
    case SAMPLE_JOINT_INVALID:return "joint_invalid";
    case SAMPLE_NOT_FINITE:return "not_finite";
    case SAMPLE_BAD_ROTATION:return "bad_rotation";
    case SAMPLE_UNTRACKED:return "palm_and_wrist_untracked";
    case SAMPLE_PALM_WRIST:return "palm_wrist_distance";
    case SAMPLE_THUMB_BONE:return "thumb_bone_length";
    case SAMPLE_FINGER_BONE:return "finger_bone_length";
    }
    return "unknown";
}

inline SampleProblem sample_problem(const HandSample& s,unsigned* joint=nullptr){
    unsigned ignored=0;
    unsigned& where=joint?*joint:ignored;
    where=0;
    if(!s.active)return SAMPLE_INACTIVE;
    for(unsigned j=0;j<JOINT_COUNT;++j){
        const Joint& item=s.joints[j];
        where=j;
        if(!item.valid)return SAMPLE_JOINT_INVALID;
        if(!finite(item.position)||!finite(item.orientation))return SAMPLE_NOT_FINITE;
    }
    where=PALM;
    const double palmNorm=norm(s.joints[PALM].orientation);
    if(std::abs(palmNorm-1)>.01)return SAMPLE_BAD_ROTATION;
    if(!s.joints[PALM].tracked&&!s.joints[WRIST].tracked)return SAMPLE_UNTRACKED;
    if(!plausible_distance(s,PALM,WRIST,.015,.12))return SAMPLE_PALM_WRIST;
    for(unsigned j=THUMB_METACARPAL;j<THUMB_TIP;++j){
        where=j;
        if(!plausible_distance(s,j,j+1,.004,.09))return SAMPLE_THUMB_BONE;
    }
    for(int f=INDEX;f<=LITTLE;++f){
        const unsigned base=finger_base(Finger(f));
        where=base+1;
        if(!plausible_distance(s,PALM,base+1,.015,.12))return SAMPLE_FINGER_BONE;
        for(unsigned j=base+1;j<base+4;++j){
            where=j;
            if(!plausible_distance(s,j,j+1,.004,.08))return SAMPLE_FINGER_BONE;
        }
    }
    where=0;
    return SAMPLE_OK;
}

inline bool usable(const HandSample& s){
    return sample_problem(s)==SAMPLE_OK;
}

inline Frame palm_frame(const HandSample& s){
    const Joint& palm=s.joints[PALM];
    Frame f;f.origin=palm.position;
    f.x=rotate(palm.orientation,vec(1,0,0));
    f.y=rotate(palm.orientation,vec(0,1,0));
    f.z=rotate(palm.orientation,vec(0,0,1));
    return f;
}

inline double bend_angle(Vec3 a,Vec3 b,Vec3 c){
    const Vec3 first=normalized(b-a),second=normalized(c-b);
    const double cosine=dot(first,second);
    return std::acos(cosine<-1?-1:(cosine>1?1:cosine));
}

inline double finger_curl(const HandSample& s,Finger f){
    const unsigned base=finger_base(f);
    double sum=0;
    for(unsigned k=0;k<3;++k)
        sum+=bend_angle(s.joints[base+k].position,s.joints[base+k+1].position,s.joints[base+k+2].position);
    const double open=.25,closed=4.10;
    return clamp01((sum-open)/(closed-open));
}

inline double thumb_tip_distance(const HandSample& s,Finger f){
    return length(s.joints[THUMB_TIP].position-s.joints[finger_tip(f)].position);
}

inline bool tips_tracked(const HandSample& s,Finger f){
    return s.joints[THUMB_TIP].tracked&&s.joints[finger_tip(f)].tracked;
}

inline double palm_radius(const HandSample& s){
    const double r=s.joints[PALM].radius;
    if(!std::isfinite(r))return .015;
    return r<.005?.005:(r>.03?.03:r);
}

struct PoseOptions {
    double pitchDegrees=0;
    double forwardMeters=0;
};

inline GxPose to_pose(Vec3 p,Quat q){
    GxPose out;out.x=p.x;out.y=p.y;out.z=p.z;out.qx=q.x;out.qy=q.y;out.qz=q.z;out.qw=q.w;
    return out;
}

inline Quat adjusted(Quat q,const PoseOptions& o){
    if(o.pitchDegrees==0)return q;
    return multiply(q,axis_angle(vec(1,0,0),o.pitchDegrees*3.14159265358979323846/180));
}

inline GxPose grip_pose(const HandSample& s,unsigned hand,const PoseOptions& o){
    const Frame f=palm_frame(s);
    const bool left=hand==0;
    const Vec3 x=left?f.y*-1:f.y;
    const Vec3 z=left?f.x*-1:f.x;
    const Vec3 y=cross(z,x);
    const Quat q=adjusted(from_axes(x,y,z),o);
    const Vec3 forward=rotate(q,vec(0,0,-1));
    const Vec3 position=f.origin-f.y*palm_radius(s)+forward*o.forwardMeters;
    return to_pose(position,q);
}

inline GxPose aim_pose(const HandSample& s,unsigned hand,const PoseOptions& o){
    const Frame f=palm_frame(s);
    const bool left=hand==0;
    const Vec3 z=f.z;
    const Vec3 y=left?f.x:f.x*-1;
    const Vec3 x=cross(y,z);
    const Quat q=adjusted(from_axes(x,y,z),o);
    const Vec3 origin=(s.joints[INDEX_PROXIMAL].position+s.joints[THUMB_PROXIMAL].position)*.5;
    const Vec3 forward=rotate(q,vec(0,0,-1));
    return to_pose(origin+forward*o.forwardMeters,q);
}

}
