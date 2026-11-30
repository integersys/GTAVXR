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

inline const char* phase_name(Phase phase){
    switch(phase){
    case LOST:return "lost";
    case TRACKED:return "tracked";
    case GRACE:return "grace";
    case RELEASING:return "releasing";
    }
    return "unknown";
}

enum PinchBlock {
    PINCH_OK,PINCH_FAR,PINCH_AMBIGUOUS,PINCH_UNTRACKED,PINCH_INDEX_CURLED,PINCH_GRIP_HELD,PINCH_FINGER_CURLED,
    PINCH_OTHERS_CURLED,PINCH_COOLDOWN,PINCH_WAIT_OPEN,PINCH_DEBOUNCE,PINCH_ACTIVE,PINCH_SUPPRESSED,PINCH_OTHER_ACTIVE,
    PINCH_NO_DATA
};

inline const char* pinch_block_name(PinchBlock block){
    switch(block){
    case PINCH_OK:return "ok";
    case PINCH_FAR:return "far";
    case PINCH_AMBIGUOUS:return "ambiguous";
    case PINCH_UNTRACKED:return "tips_untracked";
    case PINCH_INDEX_CURLED:return "index_curled";
    case PINCH_GRIP_HELD:return "grip_held";
    case PINCH_FINGER_CURLED:return "finger_curled";
    case PINCH_OTHERS_CURLED:return "other_fingers_curled";
    case PINCH_COOLDOWN:return "cooldown";
    case PINCH_WAIT_OPEN:return "wait_for_open_hand";
    case PINCH_DEBOUNCE:return "debounce";
    case PINCH_ACTIVE:return "active";
    case PINCH_SUPPRESSED:return "suppressed_palm_facing";
    case PINCH_OTHER_ACTIVE:return "other_pinch_active";
    case PINCH_NO_DATA:return "no_data";
    }
    return "unknown";
}

inline bool pinch_rejected(PinchBlock block){
    return block!=PINCH_OK&&block!=PINCH_FAR&&block!=PINCH_DEBOUNCE&&block!=PINCH_ACTIVE&&block!=PINCH_NO_DATA;
}

inline const char* finger_name(int finger){
    switch(finger){
    case INDEX:return "index";
    case MIDDLE:return "middle";
    case RING:return "ring";
    case LITTLE:return "little";
    default:return "none";
    }
}

struct GestureInspection {
    Phase phase=LOST;
    double lastValidAge=-1;
    bool gripOn=false;
    double gripValue=0;
    bool facingOn=false;
    bool facingValid=false;
    double facingAlignment=0;
    int pinchFinger=-1;
    int candidateFinger=-1;
    PinchBlock fingerBlock[FINGER_COUNT]={PINCH_NO_DATA,PINCH_NO_DATA,PINCH_NO_DATA,PINCH_NO_DATA};
    bool blockedUntilOpen=false;
    double cooldownRemaining=0;
    bool pinchSuppressed=false;
    bool menuCandidate=false;
    double menuHeld=0;
    bool triggerArmed=false;
    bool triggerFiring=false;
    double pinchStrength=0;
    bool wheelActive=false;
    bool inShoulderZone=false;
    bool stickEngaged=false;
    bool stickMoved=false;
    bool stickHoldClick=false;
    bool stickDual=false;
    double stickMagnitude=0;
    double stickHeld=0;
    float stickValue[2]={0,0};
    float wheelValue[2]={0,0};
};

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
    double facingAlignment=0;
    bool facingValid=false;
    HandFeatures seen;
    HeadReference seenHead;

    static bool in_shoulder_zone(unsigned side,Vec3 position,const HeadReference& head){
        if(!head.valid)return false;
        const Vec3 v=position-head.position;
        if(length(v)>.45)return false;
        const double lateral=dot(v,head.right),forward=dot(v,head.forward),up=v.y;
        if(up<-.35||up>.20||forward>.05||forward<-.35)return false;
        return side==0?(lateral<0&&lateral>-.40):(lateral>0&&lateral<.40);
    }

    PinchBlock finger_block(int f,const HandFeatures& in)const{
        if(!in.pinchTracked[f])return PINCH_UNTRACKED;
        if(f==INDEX)return in.curl[INDEX]<=.85?PINCH_OK:PINCH_INDEX_CURLED;
        if(grip.on)return PINCH_GRIP_HELD;
        if(in.curl[f]>.75)return PINCH_FINGER_CURLED;
        double others=0;unsigned count=0;
        for(int k=MIDDLE;k<=LITTLE;++k)if(k!=f){others+=in.curl[k];++count;}
        return others/count<.55?PINCH_OK:PINCH_OTHERS_CURLED;
    }

    bool finger_allowed(int f,const HandFeatures& in)const{return finger_block(f,in)==PINCH_OK;}

    PinchBlock inspect_finger(int f,double seconds,const Settings& s)const{
        if(!seen.valid||phase!=TRACKED)return PINCH_NO_DATA;
        if(pinchFinger==f)return pinchSuppressed?PINCH_SUPPRESSED:PINCH_ACTIVE;
        if(seen.pinch[f]>s.pinchActivateMeters)return PINCH_FAR;
        if(pinchFinger!=NO_FINGER)return PINCH_OTHER_ACTIVE;
        if(blockedUntilOpen)return PINCH_WAIT_OPEN;
        if(seconds<cooldownUntil)return PINCH_COOLDOWN;
        int nearest=NO_FINGER;double nearestDistance=1e9,secondDistance=1e9;
        for(int k=INDEX;k<=LITTLE;++k){
            const double d=seen.pinch[k];
            if(d<nearestDistance){secondDistance=nearestDistance;nearestDistance=d;nearest=k;}
            else if(d<secondDistance)secondDistance=d;
        }
        if(nearest!=f||secondDistance-nearestDistance<s.pinchSeparationMeters)return PINCH_AMBIGUOUS;
        const PinchBlock block=finger_block(f,seen);
        return block==PINCH_OK?PINCH_DEBOUNCE:block;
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
        facingValid=c.head.valid;
        facingAlignment=0;
        if(c.head.valid){
            const double alignment=dot(normalized(in.palmNormal),normalized(c.head.position-in.position));
            facingAlignment=alignment;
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

    void inspect(GestureInspection& out,double seconds,const Settings& s)const{
        out=GestureInspection();
        out.phase=phase;
        out.lastValidAge=phase==LOST?-1:seconds-lastValid;
        out.gripOn=grip.on;
        out.gripValue=seen.valid?(seen.curl[MIDDLE]+seen.curl[RING]+seen.curl[LITTLE])/3:0;
        out.facingOn=facing.on;
        out.facingValid=facingValid&&seen.valid;
        out.facingAlignment=facingAlignment;
        out.pinchFinger=pinchFinger;
        out.candidateFinger=candidateFinger;
        for(int f=INDEX;f<=LITTLE;++f)out.fingerBlock[f]=inspect_finger(f,seconds,s);
        out.blockedUntilOpen=blockedUntilOpen;
        out.cooldownRemaining=seconds<cooldownUntil?cooldownUntil-seconds:0;
        out.pinchSuppressed=pinchSuppressed;
        out.menuCandidate=menuCandidate;
        out.menuHeld=menuCandidate?seconds-menuSince:0;
        out.triggerArmed=triggerPull.armed;
        out.triggerFiring=triggerPull.firing&&s.indexPullTrigger&&!wheelActive;
        out.pinchStrength=pinchStrength;
        out.wheelActive=wheelActive;
        out.inShoulderZone=seen.valid&&in_shoulder_zone(hand,seen.position,seenHead);
        out.stickEngaged=stick.engaged;
        out.stickMoved=stick.moved;
        out.stickHoldClick=stick.holdClick;
        out.stickDual=stick.dual;
        out.stickMagnitude=stick.magnitude;
        out.stickHeld=stick.engaged?seconds-stick.since:0;
        out.stickValue[0]=stick.value[0];out.stickValue[1]=stick.value[1];
        out.wheelValue[0]=wheelStick.value[0];out.wheelValue[1]=wheelStick.value[1];
    }

    const HandFeatures& last_features()const{return seen;}

    void update(const HandFeatures& in,const Context& c,const Settings& s,bool allowed){
        seen=in.valid&&allowed?in:HandFeatures();
        seenHead=c.head;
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
    DualPhase dual_phase()const{return dualPhase;}
    void inspect(unsigned hand,GestureInspection& out,double seconds,const Settings& s)const{hands[hand].inspect(out,seconds,s);}
    const HandFeatures& last_features(unsigned hand)const{return hands[hand].last_features();}
};

}
