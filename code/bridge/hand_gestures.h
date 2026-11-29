#pragma once
#include "hand_pose.h"
#include "hand_settings.h"

namespace gx_hands {

struct HeadReference {
    bool valid=false;
    Vec3 position;
    Vec3 forward=vec(0,0,-1);
    Vec3 right=vec(1,0,0);
};

inline HeadReference head_reference(const GxPose& head,bool valid){
    HeadReference r;
    if(!valid)return r;
    const Quat q=quat(head.qx,head.qy,head.qz,head.qw);
    Vec3 forward=rotate(q,vec(0,0,-1));forward.y=0;
    if(!finite(forward)||length(forward)<.1)return r;
    r.valid=true;
    r.position=vec(head.x,head.y,head.z);
    r.forward=normalized(forward);
    r.right=cross(r.forward,vec(0,1,0));
    return r;
}

struct HandFeatures {
    bool valid=false;
    double curl[FINGER_COUNT]={0,0,0,0};
    double pinch[FINGER_COUNT]={1,1,1,1};
    bool pinchTracked[FINGER_COUNT]={false,false,false,false};
    Vec3 position;
    Vec3 palmNormal;
};

inline HandFeatures extract_features(const HandSample& s){
    HandFeatures f;
    if(!usable(s))return f;
    f.valid=true;
    for(unsigned k=0;k<FINGER_COUNT;++k){
        const Finger finger=Finger(k);
        f.curl[k]=finger_curl(s,finger);
        f.pinch[k]=thumb_tip_distance(s,finger);
        f.pinchTracked[k]=tips_tracked(s,finger);
    }
    const Frame frame=palm_frame(s);
    f.position=frame.origin;
    f.palmNormal=frame.y*-1;
    return f;
}

struct Context {
    double seconds=0;
    HeadReference head;
    bool inVehicle=false;
    bool inMenu=false;
};

struct ControllerState {
    bool active=false;
    float stick[2]={0,0};
    float trigger=0;
    float grip=0;
    bool primary=false;
    bool secondary=false;
    bool click=false;
    bool menu=false;
    bool sprint=false;
};

enum Phase {LOST,TRACKED,GRACE,RELEASING};

const int NO_FINGER=-1;

struct Latch {
    bool on=false;
    bool pending=false;
    double pendingSince=0;
    bool update(bool wantOn,double seconds,double debounce){
        if(wantOn==on){pending=false;return false;}
        if(!pending){pending=true;pendingSince=seconds;}
        if(seconds-pendingSince<debounce)return false;
        on=wantOn;pending=false;
        return true;
    }
    void reset(){on=false;pending=false;}
};

struct IndexPull {
    bool armed=false;
    bool firing=false;
    bool update(double curl,const Settings& s){
        if(curl<=s.indexPullArm)armed=true;
        if(firing&&curl<(s.indexPullArm+s.indexPullFire)*.5)firing=false;
        if(!firing&&armed&&curl>=s.indexPullFire){firing=true;armed=false;return true;}
        return false;
    }
    void reset(){armed=false;firing=false;}
};

struct VirtualStick {
    bool engaged=false;
    bool moved=false;
    bool holdClick=false;
    bool dual=false;
    double since=0;
    double magnitude=0;
    Vec3 anchor;
    Vec3 forward=vec(0,0,-1);
    Vec3 right=vec(1,0,0);
    float value[2]={0,0};
    void start(Vec3 position,const HeadReference& head,double seconds){
        engaged=true;moved=false;holdClick=false;dual=false;since=seconds;magnitude=0;
        anchor=position;forward=head.forward;right=head.right;value[0]=value[1]=0;
    }
    void stop(){engaged=false;moved=false;holdClick=false;dual=false;magnitude=0;value[0]=value[1]=0;}
    void track(Vec3 position,bool vertical,const Settings& s){
        const Vec3 d=position-anchor;
        const double x=dot(d,right);
        const double y=vertical?d.y:dot(d,forward);
        magnitude=std::sqrt(x*x+y*y);
        value[0]=value[1]=0;
        if(magnitude<s.stickDeadzoneMeters||magnitude<=0)return;
        moved=true;
        const double scaled=clamp01((magnitude-s.stickDeadzoneMeters)/s.stickRangeMeters);
        value[0]=float(x/magnitude*scaled);
        value[1]=float(y/magnitude*scaled);
    }
};

class HandGestures {
    unsigned hand=0;
    Phase phase=LOST;
    double lastValid=0;
    double releaseStart=0;
    ControllerState output;
    Latch grip;
    Latch facing;
    int pinchFinger=NO_FINGER;
    int candidateFinger=NO_FINGER;
    double candidateSince=0;
    bool releasePending=false;
    double releasePendingSince=0;
    bool blockedUntilOpen=false;
    double cooldownUntil=-1;
    bool menuCandidate=false;
    double menuSince=0;
    bool pinchSuppressed=false;
    IndexPull triggerPull;
    IndexPull wheelPull;
    bool wheelActive=false;
    double clickPulseUntil=-1;
    double pinchStrength=0;

    static bool in_shoulder_zone(unsigned side,Vec3 position,const HeadReference& head){
        if(!head.valid)return false;
        const Vec3 v=position-head.position;
        if(length(v)>.45)return false;
        const double lateral=dot(v,head.right),forward=dot(v,head.forward),up=v.y;
        if(up<-.35||up>.20||forward>.05||forward<-.35)return false;
        return side==0?(lateral<0&&lateral>-.40):(lateral>0&&lateral<.40);
    }

    bool finger_allowed(int f,const HandFeatures& in)const{
        if(!in.pinchTracked[f])return false;
        if(f==INDEX)return in.curl[INDEX]<=.85;
        if(grip.on)return false;
        if(in.curl[f]>.75)return false;
        double others=0;unsigned count=0;
        for(int k=MIDDLE;k<=LITTLE;++k)if(k!=f){others+=in.curl[k];++count;}
        return others/count<.55;
    }

    int best_candidate(const HandFeatures& in,const Settings& s)const{
        int best=NO_FINGER;double bestDistance=1e9,secondDistance=1e9;
        for(int f=INDEX;f<=LITTLE;++f){
            const double d=in.pinch[f];
            if(d<bestDistance){secondDistance=bestDistance;bestDistance=d;best=f;}
            else if(d<secondDistance)secondDistance=d;
        }
        if(best==NO_FINGER||bestDistance>s.pinchActivateMeters)return NO_FINGER;
        if(secondDistance-bestDistance<s.pinchSeparationMeters)return NO_FINGER;
        return finger_allowed(best,in)?best:NO_FINGER;
    }

    void begin_pinch(int f,const HandFeatures& in,const Context& c){
        pinchFinger=f;releasePending=false;pinchSuppressed=facing.on;
        if(f==INDEX&&facing.on&&hand==0){menuCandidate=true;menuSince=c.seconds;pinchSuppressed=true;}
        if(f==MIDDLE&&!pinchSuppressed)stick.start(in.position,c.head,c.seconds);
    }

    void end_pinch(bool cancelled,const Context& c,const Settings& s){
        if(pinchFinger==MIDDLE&&stick.engaged){
            const bool tap=!cancelled&&!stick.moved&&!stick.holdClick&&!stick.dual&&c.seconds-stick.since<=s.clickTapSeconds;
            if(tap)clickPulseUntil=c.seconds+s.clickPulseSeconds;
            stick.stop();
        }
        pinchFinger=NO_FINGER;candidateFinger=NO_FINGER;releasePending=false;
        menuCandidate=false;pinchSuppressed=false;pinchStrength=0;
        cooldownUntil=c.seconds+s.pinchCooldownSeconds;
    }

    void update_grip(const HandFeatures& in,const Context& c,const Settings& s){
        const double raw=(in.curl[MIDDLE]+in.curl[RING]+in.curl[LITTLE])/3;
        const bool pinchHolds=pinchFinger==MIDDLE||pinchFinger==RING||pinchFinger==LITTLE;
        bool want=grip.on?raw>s.gripRelease:raw>=s.gripActivate;
        if(!grip.on&&pinchHolds)want=false;
        if(!grip.update(want,c.seconds,s.debounceSeconds))return;
        if(grip.on){
            triggerPull.reset();wheelPull.reset();
            wheelActive=s.shoulderWheel&&in_shoulder_zone(hand,in.position,c.head);
            if(wheelActive){wheelStick.start(in.position,c.head,c.seconds);wheelPull.armed=in.curl[INDEX]<=s.indexPullArm;}
        }else{
            triggerPull.reset();wheelPull.reset();
            if(wheelActive)wheelStick.stop();
            wheelActive=false;
        }
    }

    void update_facing(const HandFeatures& in,const Context& c,const Settings& s){
        bool want=false;
        if(c.head.valid){
            const double alignment=dot(normalized(in.palmNormal),normalized(c.head.position-in.position));
            want=facing.on?alignment>=s.palmFacing-.15:alignment>=s.palmFacing;
        }
        facing.update(want,c.seconds,s.debounceSeconds);
    }

    void update_pinch(const HandFeatures& in,const Context& c,const Settings& s){
        if(blockedUntilOpen){
            bool open=true;
            for(int f=INDEX;f<=LITTLE;++f)if(in.pinch[f]<s.pinchReleaseMeters)open=false;
            if(open)blockedUntilOpen=false;
            else return;
        }
        if(pinchFinger==NO_FINGER){
            if(c.seconds<cooldownUntil){candidateFinger=NO_FINGER;return;}
            const int best=best_candidate(in,s);
            if(best==NO_FINGER){candidateFinger=NO_FINGER;return;}
            if(best!=candidateFinger){candidateFinger=best;candidateSince=c.seconds;}
            if(c.seconds-candidateSince>=s.debounceSeconds)begin_pinch(best,in,c);
            return;
        }
        const bool turnedIntoFist=pinchFinger!=INDEX&&in.curl[pinchFinger]>.85&&
            (in.curl[MIDDLE]+in.curl[RING]+in.curl[LITTLE])/3>=s.gripActivate;
        if(turnedIntoFist){end_pinch(true,c,s);return;}
        const bool open=in.pinch[pinchFinger]>=s.pinchReleaseMeters||!in.pinchTracked[pinchFinger];
        if(!open){releasePending=false;return;}
        if(!releasePending){releasePending=true;releasePendingSince=c.seconds;}
        if(c.seconds-releasePendingSince>=s.debounceSeconds)end_pinch(false,c,s);
    }

    void update_stick(const HandFeatures& in,const Context& c,const Settings& s){
        if(!stick.engaged)return;
        const bool vertical=hand==0?s.leftStickVertical:s.rightStickVertical;
        stick.track(in.position,vertical,s);
        if(stick.holdClick){stick.value[0]=stick.value[1]=0;return;}
        if(!stick.dual&&!stick.moved&&c.seconds-stick.since>=s.clickHoldSeconds)stick.holdClick=true;
    }

    void update_pinch_strength(const HandFeatures& in,const Settings& s){
        pinchStrength=0;
        if(pinchFinger!=INDEX||pinchSuppressed)return;
        const double span=s.pinchActivateMeters-s.pinchFullMeters;
        const double closeness=span>0?clamp01((s.pinchActivateMeters-in.pinch[INDEX])/span):1;
        pinchStrength=.7+.3*closeness;
    }

    void compose(const Context& c,const Settings& s){
        ControllerState o;
        o.active=true;
        o.grip=grip.on?1.f:0.f;
        if(wheelActive){
            o.stick[0]=wheelStick.value[0];o.stick[1]=wheelStick.value[1];
        }else if(stick.engaged&&!(stick.dual&&hand==0)&&!stick.holdClick){
            o.stick[0]=stick.value[0];o.stick[1]=stick.value[1];
        }
        float pulled=(!wheelActive&&s.indexPullTrigger&&triggerPull.firing)?1.f:0.f;
        o.trigger=wheelActive?0.f:(float(pinchStrength)>pulled?float(pinchStrength):pulled);
        o.click=c.seconds<clickPulseUntil||stick.holdClick;
        o.primary=pinchFinger==RING&&!pinchSuppressed;
        o.secondary=pinchFinger==LITTLE&&!pinchSuppressed;
        o.menu=hand==0&&menuCandidate&&c.seconds-menuSince>=s.menuHoldSeconds;
        o.sprint=hand==0&&s.sprintDistanceMeters>0&&!c.inVehicle&&!c.inMenu&&stick.engaged&&!stick.dual&&
            !stick.holdClick&&stick.magnitude>=s.sprintDistanceMeters;
        output=o;
    }

    void reset_gestures(bool blockPinch){
        grip.reset();facing.reset();
        pinchFinger=NO_FINGER;candidateFinger=NO_FINGER;releasePending=false;
        menuCandidate=false;pinchSuppressed=false;pinchStrength=0;
        triggerPull.reset();wheelPull.reset();wheelActive=false;
        stick.stop();wheelStick.stop();
        clickPulseUntil=-1;cooldownUntil=-1;
        blockedUntilOpen=blockPinch;
    }

public:
    VirtualStick stick;
    VirtualStick wheelStick;

    explicit HandGestures(unsigned side=0):hand(side){}

    Phase current_phase()const{return phase;}
    const ControllerState& state()const{return output;}
    bool tracked()const{return phase==TRACKED||phase==GRACE;}
    bool stick_engaged_still()const{return stick.engaged&&!stick.moved&&!stick.holdClick;}

    void request_release(double seconds){
        if(phase==TRACKED||phase==GRACE){
            phase=RELEASING;releaseStart=seconds;output=ControllerState();output.active=true;
            reset_gestures(true);
        }
    }

    void update(const HandFeatures& in,const Context& c,const Settings& s,bool allowed){
        if(in.valid&&allowed){
            if(phase==LOST||phase==RELEASING)reset_gestures(true);
            phase=TRACKED;lastValid=c.seconds;
            update_facing(in,c,s);
            update_grip(in,c,s);
            update_pinch(in,c,s);
            update_stick(in,c,s);
            update_pinch_strength(in,s);
            if(grip.on&&!wheelActive&&s.indexPullTrigger)triggerPull.update(in.curl[INDEX],s);
            if(!s.indexPullTrigger)triggerPull.reset();
            if(grip.on&&wheelActive){
                wheelStick.track(in.position,true,s);
                if(wheelPull.update(in.curl[INDEX],s))clickPulseUntil=c.seconds+s.clickPulseSeconds;
            }
            compose(c,s);
            return;
        }
        if(!allowed&&(phase==TRACKED||phase==GRACE)){request_release(c.seconds);return;}
        if(phase==TRACKED)phase=GRACE;
        if(phase==GRACE&&c.seconds-lastValid>s.trackingGraceSeconds){
            phase=RELEASING;releaseStart=c.seconds;
            output=ControllerState();output.active=true;
            reset_gestures(true);
        }
        if(phase==RELEASING&&c.seconds-releaseStart>s.releaseSeconds){
            phase=LOST;output=ControllerState();
        }
    }
};

enum DualPhase {DUAL_NONE,DUAL_CANDIDATE,DUAL_ACTIVE};

class GestureEngine {
    HandGestures hands[2]={HandGestures(0),HandGestures(1)};
    DualPhase dualPhase=DUAL_NONE;
    bool dualActive=false;

    void cancel_candidate(){
        for(auto& h:hands)if(h.stick.engaged)h.stick.dual=false;
        dualPhase=DUAL_NONE;
    }

    void update_dual(const Context& c,const Settings& s){
        VirtualStick& left=hands[0].stick;
        VirtualStick& right=hands[1].stick;
        const bool bothHeld=left.engaged&&right.engaged&&hands[0].tracked()&&hands[1].tracked();
        if(dualPhase==DUAL_ACTIVE){
            if(!bothHeld)dualPhase=DUAL_NONE;
        }else if(dualPhase==DUAL_CANDIDATE){
            if(!bothHeld||left.moved||right.moved)cancel_candidate();
            else if(c.seconds-(left.since>right.since?left.since:right.since)>=s.dualClickHoldSeconds)dualPhase=DUAL_ACTIVE;
        }else if(hands[0].stick_engaged_still()&&hands[1].stick_engaged_still()&&
                 std::abs(left.since-right.since)<=s.dualClickWindowSeconds){
            dualPhase=DUAL_CANDIDATE;left.dual=true;right.dual=true;
        }
        dualActive=dualPhase==DUAL_ACTIVE;
    }

public:
    void update(const HandFeatures in[2],const Context& c,const Settings& s,const bool allowed[2]){
        for(unsigned h=0;h<2;++h)hands[h].update(in[h],c,s,allowed[h]);
        update_dual(c,s);
    }

    void request_release(double seconds){
        for(auto& h:hands)h.request_release(seconds);
        dualActive=false;dualPhase=DUAL_NONE;
    }

    ControllerState state(unsigned hand)const{
        ControllerState o=hands[hand].state();
        if(dualActive&&o.active)o.click=true;
        return o;
    }

    Phase phase(unsigned hand)const{return hands[hand].current_phase();}
    bool dual()const{return dualActive;}
};

}
