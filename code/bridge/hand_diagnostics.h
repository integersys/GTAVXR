#pragma once
#include "hand_pipeline.h"
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <type_traits>

namespace gx_diag {

constexpr uint32_t kMagic=0x48444758u;
constexpr uint32_t kVersion=1;
constexpr unsigned kJointCount=26;
constexpr unsigned kEventSlots=24;
constexpr unsigned kEventText=116;

enum Source : uint32_t {SOURCE_UNKNOWN=0,SOURCE_LAYER=1,SOURCE_BRIDGE=2,SOURCE_SIMULATION=3};

inline const char* source_name(uint32_t source){
    switch(source){
    case SOURCE_LAYER:return "api layer";
    case SOURCE_BRIDGE:return "bridge";
    case SOURCE_SIMULATION:return "simulation";
    default:return "unknown";
    }
}

enum JointFlag : uint32_t {JOINT_VALID=1,JOINT_TRACKED=2,JOINT_FINITE=4};

enum ButtonBit : uint32_t {BUTTON_PRIMARY=1,BUTTON_SECONDARY=2,BUTTON_CLICK=4,BUTTON_MENU=8,BUTTON_SPRINT=16};

struct Joint {
    float position[3];
    float orientation[4];
    float radius;
    uint32_t flags;
};

struct Pose {
    float position[3];
    float orientation[4];
    uint32_t valid;
};

struct Controller {
    uint32_t active;
    float stick[2];
    float trigger;
    float grip;
    uint32_t buttons;
};

struct Hand {
    uint32_t located;
    uint32_t sampleProblem;
    uint32_t problemJoint;
    uint32_t phase;
    uint32_t source;
    uint32_t controllerActive;
    uint32_t claimed;
    uint32_t controllerWins;
    uint32_t simpleProfile;
    uint32_t forcedReleases;
    float lastValidAge;
    float trackingHz;
    Joint joints[kJointCount];
    Pose grip;
    Pose aim;
    Pose deliveredGrip;
    Pose deliveredAim;
    float curl[4];
    float pinch[4];
    uint32_t pinchTracked;
    uint32_t fingerBlock[4];
    uint32_t featuresValid;
    float gripValue;
    uint32_t gripOn;
    float facingAlignment;
    uint32_t facingOn;
    uint32_t facingValid;
    int32_t pinchFinger;
    int32_t candidateFinger;
    uint32_t blockedUntilOpen;
    float cooldownRemaining;
    uint32_t pinchSuppressed;
    uint32_t menuCandidate;
    float menuHeld;
    uint32_t triggerArmed;
    uint32_t triggerFiring;
    float pinchStrength;
    uint32_t wheelActive;
    uint32_t inShoulderZone;
    uint32_t stickEngaged;
    uint32_t stickMoved;
    uint32_t stickHoldClick;
    uint32_t stickDual;
    float stickMagnitude;
    float stickHeld;
    float stickValue[2];
    float wheelValue[2];
    Controller gesture;
    Controller physical;
    Controller merged;
};

struct Thresholds {
    float pinchActivate;
    float pinchRelease;
    float pinchSeparation;
    float gripActivate;
    float gripRelease;
    float indexPullFire;
    float indexPullArm;
    float stickDeadzone;
    float stickRange;
    float sprintDistance;
    float palmFacing;
    float clickTap;
    float clickHold;
    float menuHold;
    float dualClickHold;
    float trackingGrace;
    float release;
    float debounce;
    uint32_t indexPullTrigger;
    uint32_t shoulderWheel;
    uint32_t enabled;
    uint32_t leftStickVertical;
    uint32_t rightStickVertical;
    uint32_t reserved;
};

struct Event {
    uint64_t serial;
    float seconds;
    int32_t level;
    int32_t hand;
    char text[kEventText];
};

struct Frame {
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    uint32_t source;
    uint32_t producerPid;
    uint32_t status;
    uint64_t frame;
    double seconds;
    char runtimeName[128];
    uint64_t runtimeVersion;
    uint32_t trackingOffered;
    uint32_t trackingEnabled;
    uint32_t dataSourceOffered;
    uint32_t dataSourceEnabled;
    uint32_t systemSupports;
    uint32_t trackerStatus;
    int32_t trackerResult;
    uint32_t sessionState;
    uint32_t live;
    uint32_t settingsPresent;
    uint32_t logLevel;
    uint32_t overrideMask;
    uint32_t controllerMask;
    uint32_t inVehicle;
    uint32_t inMenu;
    uint32_t dualPhase;
    float gestureMicros;
    float gestureMicrosAverage;
    float gestureMicrosMax;
    float frameHz;
    Pose head;
    uint32_t gameButtons;
    uint32_t gameActiveHands;
    uint32_t gameReserved;
    uint32_t headValid;
    Thresholds thresholds;
    Hand hands[2];
    uint64_t eventSerial;
    Event events[kEventSlots];
};

static_assert(std::is_trivially_copyable<Frame>::value,"diagnostic frame must be plain data");
static_assert(sizeof(Joint)==36&&sizeof(Pose)==32&&sizeof(Controller)==24,"diagnostic layout changed");
static_assert(sizeof(Event)==136,"diagnostic event layout changed");
static_assert(sizeof(Frame)%8==0,"diagnostic frame must keep eight byte alignment");

enum Status : uint32_t {
    STATUS_NO_PRODUCER=0,
    STATUS_DISABLED,
    STATUS_NOT_STARTED,
    STATUS_EXTENSION_UNAVAILABLE,
    STATUS_SYSTEM_UNSUPPORTED,
    STATUS_TRACKER_FAILED,
    STATUS_SESSION_NOT_FOCUSED,
    STATUS_NO_HANDS,
    STATUS_HANDS_INVALID,
    STATUS_CONTROLLERS_ACTIVE,
    STATUS_HANDS_IDLE,
    STATUS_GESTURES_BLOCKED,
    STATUS_WORKING,
    STATUS_COUNT
};

inline const char* status_name(uint32_t status){
    switch(status){
    case STATUS_NO_PRODUCER:return "no_producer";
    case STATUS_DISABLED:return "disabled";
    case STATUS_NOT_STARTED:return "not_started";
    case STATUS_EXTENSION_UNAVAILABLE:return "extension_unavailable";
    case STATUS_SYSTEM_UNSUPPORTED:return "system_unsupported";
    case STATUS_TRACKER_FAILED:return "tracker_failed";
    case STATUS_SESSION_NOT_FOCUSED:return "session_not_focused";
    case STATUS_NO_HANDS:return "no_hands_visible";
    case STATUS_HANDS_INVALID:return "hand_data_invalid";
    case STATUS_CONTROLLERS_ACTIVE:return "controllers_own_input";
    case STATUS_HANDS_IDLE:return "hands_tracked_no_gesture";
    case STATUS_GESTURES_BLOCKED:return "gestures_not_reaching_game";
    case STATUS_WORKING:return "working";
    default:return "unknown";
    }
}

inline const char* status_text(uint32_t status){
    switch(status){
    case STATUS_NO_PRODUCER:return "The API layer is not loaded or the game is not running";
    case STATUS_DISABLED:return "Hand tracking is turned off in hand-tracking.ini";
    case STATUS_NOT_STARTED:return "Hand trackers are not created yet";
    case STATUS_EXTENSION_UNAVAILABLE:return "The OpenXR runtime does not expose XR_EXT_hand_tracking";
    case STATUS_SYSTEM_UNSUPPORTED:return "The headset system reports no hand tracking support";
    case STATUS_TRACKER_FAILED:return "Hand tracker creation failed";
    case STATUS_SESSION_NOT_FOCUSED:return "The OpenXR session is not focused";
    case STATUS_NO_HANDS:return "Hand tracking is supported but no hands are visible";
    case STATUS_HANDS_INVALID:return "Hand data is received but is not valid";
    case STATUS_CONTROLLERS_ACTIVE:return "Physical controllers own the input";
    case STATUS_HANDS_IDLE:return "Hand positions are received but no gesture is recognized";
    case STATUS_GESTURES_BLOCKED:return "Gestures are recognized but do not reach the game input";
    case STATUS_WORKING:return "Hand tracking is working normally";
    default:return "Unknown state";
    }
}

inline bool status_healthy(uint32_t status){
    return status==STATUS_HANDS_IDLE||status==STATUS_WORKING;
}

inline bool controller_has_input(const Controller& c){
    return c.buttons||c.trigger>.05f||c.grip>.05f||c.stick[0]*c.stick[0]+c.stick[1]*c.stick[1]>.0025f;
}

inline uint32_t diagnose(const Frame& f){
    if(!f.thresholds.enabled)return STATUS_DISABLED;
    if(f.trackerStatus==gx_hands::TRACKER_NO_EXTENSION)return STATUS_EXTENSION_UNAVAILABLE;
    if(f.trackerStatus==gx_hands::TRACKER_NO_SYSTEM_SUPPORT)return STATUS_SYSTEM_UNSUPPORTED;
    if(f.trackerStatus==gx_hands::TRACKER_ENTRY_POINTS||f.trackerStatus==gx_hands::TRACKER_CREATE_FAILED)return STATUS_TRACKER_FAILED;
    if(f.trackerStatus!=gx_hands::TRACKER_READY)return STATUS_NOT_STARTED;
    if(!f.live)return STATUS_SESSION_NOT_FOCUSED;
    bool anyLocated=false,anyValid=false,anyHands=false,anyController=false,anyGesture=false,blocked=false;
    for(const Hand& h:f.hands){
        anyLocated|=h.located!=0;
        anyValid|=h.featuresValid!=0;
        anyHands|=h.source==gx_hands::SOURCE_HANDS;
        anyController|=h.source==gx_hands::SOURCE_CONTROLLER&&h.controllerWins;
        const bool gesture=controller_has_input(h.gesture);
        anyGesture|=gesture;
        if(gesture&&h.source!=gx_hands::SOURCE_HANDS)blocked=true;
        if(gesture&&h.source==gx_hands::SOURCE_HANDS&&!controller_has_input(h.merged))blocked=true;
    }
    if(anyController&&!anyHands)return STATUS_CONTROLLERS_ACTIVE;
    if(!anyLocated)return STATUS_NO_HANDS;
    if(!anyValid)return STATUS_HANDS_INVALID;
    if(blocked)return STATUS_GESTURES_BLOCKED;
    if(anyGesture)return STATUS_WORKING;
    return STATUS_HANDS_IDLE;
}

inline void copy_text(char* target,size_t capacity,const std::string& text){
    const size_t n=text.size()<capacity-1?text.size():capacity-1;
    std::memcpy(target,text.data(),n);
    target[n]=0;
}

inline Pose pose_from(const GxPose& p,bool valid){
    Pose out{};
    out.position[0]=float(p.x);out.position[1]=float(p.y);out.position[2]=float(p.z);
    out.orientation[0]=float(p.qx);out.orientation[1]=float(p.qy);out.orientation[2]=float(p.qz);out.orientation[3]=float(p.qw);
    out.valid=valid?1u:0u;
    return out;
}

inline uint32_t state_buttons(const gx_hands::ControllerState& s){
    return (s.primary?BUTTON_PRIMARY:0u)|(s.secondary?BUTTON_SECONDARY:0u)|(s.click?BUTTON_CLICK:0u)|
        (s.menu?BUTTON_MENU:0u)|(s.sprint?BUTTON_SPRINT:0u);
}

inline Controller controller_from(const gx_hands::ControllerState& s){
    Controller c{};
    c.active=s.active?1u:0u;
    c.stick[0]=s.stick[0];c.stick[1]=s.stick[1];
    c.trigger=s.trigger;c.grip=s.grip;
    c.buttons=state_buttons(s);
    return c;
}

inline Controller controller_from(const GxInput& in,unsigned hand){
    Controller c{};
    c.active=(in.active_hands&(1u<<hand))?1u:0u;
    c.stick[0]=in.stick[hand][0];c.stick[1]=in.stick[hand][1];
    c.trigger=in.trigger[hand];c.grip=in.grip[hand];
    const uint32_t b=in.buttons;
    if(hand==0){
        c.buttons=((b&GX_X)?BUTTON_PRIMARY:0u)|((b&GX_Y)?BUTTON_SECONDARY:0u)|((b&GX_LCLICK)?BUTTON_CLICK:0u)|((b&GX_MENU)?BUTTON_MENU:0u);
    }else{
        c.buttons=((b&GX_A)?BUTTON_PRIMARY:0u)|((b&GX_B)?BUTTON_SECONDARY:0u)|((b&GX_RCLICK)?BUTTON_CLICK:0u);
    }
    return c;
}

inline Thresholds thresholds_from(const gx_hands::Settings& s){
    Thresholds t{};
    t.pinchActivate=float(s.pinchActivateMeters);t.pinchRelease=float(s.pinchReleaseMeters);
    t.pinchSeparation=float(s.pinchSeparationMeters);
    t.gripActivate=float(s.gripActivate);t.gripRelease=float(s.gripRelease);
    t.indexPullFire=float(s.indexPullFire);t.indexPullArm=float(s.indexPullArm);
    t.stickDeadzone=float(s.stickDeadzoneMeters);t.stickRange=float(s.stickRangeMeters);
    t.sprintDistance=float(s.sprintDistanceMeters);t.palmFacing=float(s.palmFacing);
    t.clickTap=float(s.clickTapSeconds);t.clickHold=float(s.clickHoldSeconds);t.menuHold=float(s.menuHoldSeconds);
    t.dualClickHold=float(s.dualClickHoldSeconds);t.trackingGrace=float(s.trackingGraceSeconds);
    t.release=float(s.releaseSeconds);t.debounce=float(s.debounceSeconds);
    t.indexPullTrigger=s.indexPullTrigger;t.shoulderWheel=s.shoulderWheel;t.enabled=s.enabled;
    t.leftStickVertical=s.leftStickVertical;t.rightStickVertical=s.rightStickVertical;
    return t;
}

struct DeliveredPoses {
    GxPose grip[2]{};
    GxPose aim[2]{};
    bool gripValid[2]={false,false};
    bool aimValid[2]={false,false};
};

class Recorder {
    Frame snapshot{};
    std::mutex eventLock;
    Event ring[kEventSlots]{};
    uint64_t serial=0;
    uint64_t frames=0;
    double windowStart=-1;
    unsigned windowFrames=0;
    unsigned windowValid[2]={0,0};
    float frameHz=0;
    float handHz[2]={0,0};
    uint32_t loggedStatus=STATUS_COUNT;
    gx_hands::LogThrottle healthThrottle;
    gx_hands::LogThrottle detailThrottle;
    double lastSummary=-1;

    void count_rates(const gx_hands::HandPipeline& p,double seconds){
        if(windowStart<0)windowStart=seconds;
        ++windowFrames;
        for(unsigned h=0;h<2;++h)if(p.hand(h).features.valid)++windowValid[h];
        const double span=seconds-windowStart;
        if(span>=1.0){
            frameHz=float(windowFrames/span);
            for(unsigned h=0;h<2;++h){handHz[h]=float(windowValid[h]/span);windowValid[h]=0;}
            windowFrames=0;
            windowStart=seconds;
        }
    }

    static void fill_joints(Hand& out,const gx_hands::HandSample& sample,bool located){
        for(unsigned j=0;j<kJointCount;++j){
            const gx_hands::Joint& in=sample.joints[j];
            Joint& joint=out.joints[j];
            const bool finite=gx_hands::finite(in.position)&&gx_hands::finite(in.orientation);
            joint.position[0]=finite?float(in.position.x):0.f;
            joint.position[1]=finite?float(in.position.y):0.f;
            joint.position[2]=finite?float(in.position.z):0.f;
            joint.orientation[0]=finite?float(in.orientation.x):0.f;
            joint.orientation[1]=finite?float(in.orientation.y):0.f;
            joint.orientation[2]=finite?float(in.orientation.z):0.f;
            joint.orientation[3]=finite?float(in.orientation.w):1.f;
            joint.radius=std::isfinite(in.radius)?float(in.radius):0.f;
            joint.flags=located?((in.valid?JOINT_VALID:0u)|(in.tracked?JOINT_TRACKED:0u)|(finite?JOINT_FINITE:0u)):0u;
        }
    }

    void fill_hand(Hand& out,unsigned h,const gx_hands::HandPipeline& p,const gx_hands::FrameInput* input,
                   const gx_hands::PoseOptions& options,const DeliveredPoses& delivered){
        const gx_hands::HandFrame& f=p.hand(h);
        const gx_hands::GestureInspection& g=f.inspection;
        out=Hand{};
        out.located=f.located;
        out.sampleProblem=uint32_t(f.located?f.problem:gx_hands::SAMPLE_INACTIVE);
        out.problemJoint=f.problemJoint;
        out.phase=uint32_t(g.phase);
        out.source=uint32_t(f.source);
        out.controllerActive=f.controllerActive;
        out.claimed=f.claimed;
        out.controllerWins=f.controllerWins;
        out.simpleProfile=input&&input->simpleProfile[h];
        out.forcedReleases=p.forced_releases(h);
        out.lastValidAge=float(g.lastValidAge);
        out.trackingHz=handHz[h];
        fill_joints(out,f.sample,f.located);
        if(f.located&&f.problem==gx_hands::SAMPLE_OK){
            out.grip=pose_from(gx_hands::grip_pose(f.sample,h,options),true);
            out.aim=pose_from(gx_hands::aim_pose(f.sample,h,options),true);
        }
        out.deliveredGrip=pose_from(delivered.grip[h],delivered.gripValid[h]);
        out.deliveredAim=pose_from(delivered.aim[h],delivered.aimValid[h]);
        out.featuresValid=f.features.valid;
        for(int k=0;k<4;++k){
            out.curl[k]=float(f.features.curl[k]);
            out.pinch[k]=float(f.features.pinch[k]);
            if(f.features.pinchTracked[k])out.pinchTracked|=1u<<k;
            out.fingerBlock[k]=uint32_t(g.fingerBlock[k]);
        }
        out.gripValue=float(g.gripValue);out.gripOn=g.gripOn;
        out.facingAlignment=float(g.facingAlignment);out.facingOn=g.facingOn;out.facingValid=g.facingValid;
        out.pinchFinger=g.pinchFinger;out.candidateFinger=g.candidateFinger;
        out.blockedUntilOpen=g.blockedUntilOpen;out.cooldownRemaining=float(g.cooldownRemaining);
        out.pinchSuppressed=g.pinchSuppressed;
        out.menuCandidate=g.menuCandidate;out.menuHeld=float(g.menuHeld);
        out.triggerArmed=g.triggerArmed;out.triggerFiring=g.triggerFiring;out.pinchStrength=float(g.pinchStrength);
        out.wheelActive=g.wheelActive;out.inShoulderZone=g.inShoulderZone;
        out.stickEngaged=g.stickEngaged;out.stickMoved=g.stickMoved;out.stickHoldClick=g.stickHoldClick;out.stickDual=g.stickDual;
        out.stickMagnitude=float(g.stickMagnitude);out.stickHeld=float(g.stickHeld);
        out.stickValue[0]=g.stickValue[0];out.stickValue[1]=g.stickValue[1];
        out.wheelValue[0]=g.wheelValue[0];out.wheelValue[1]=g.wheelValue[1];
        out.gesture=controller_from(f.state);
        out.physical=controller_from(p.controller_input(),h);
        out.merged=controller_from(p.merged_input(),h);
        if(h==0&&f.state.sprint&&(p.merged_input().buttons&GX_A))out.merged.buttons|=BUTTON_SPRINT;
    }

    void log_status(gx_hands::EventLog& log,double seconds){
        const uint32_t status=snapshot.status;
        if(status!=loggedStatus){
            const bool healthChanged=loggedStatus==STATUS_COUNT||status_healthy(status)!=status_healthy(loggedStatus)||
                (!status_healthy(status)&&!status_healthy(loggedStatus));
            loggedStatus=status;
            unsigned suppressed=0;
            const gx_hands::LogLevel level=healthChanged?(status_healthy(status)||status==STATUS_CONTROLLERS_ACTIVE||
                status==STATUS_NO_HANDS||status==STATUS_DISABLED?gx_hands::LOG_INFO:gx_hands::LOG_WARNING):gx_hands::LOG_DEBUG;
            gx_hands::LogThrottle& throttle=healthChanged?healthThrottle:detailThrottle;
            if(log.enabled(level)&&throttle.allow(seconds,healthChanged?6:20,10.0,suppressed))
                log.write(level,-1,"PIPELINE_STATUS",std::string("state=")+status_name(status)+" \""+status_text(status)+"\""+
                          (suppressed?" suppressed="+std::to_string(suppressed):""));
        }
        if(log.enabled(gx_hands::LOG_DEBUG)&&(lastSummary<0||seconds-lastSummary>=30)){
            lastSummary=seconds;
            log.write(gx_hands::LOG_DEBUG,-1,"SUMMARY",std::string("state=")+status_name(status)+" frame_hz="+gx_hands::fixed(frameHz,1)+
                      " left_hz="+gx_hands::fixed(handHz[0],1)+" right_hz="+gx_hands::fixed(handHz[1],1)+
                      " gesture_us="+gx_hands::fixed(snapshot.gestureMicrosAverage,1)+" max_us="+gx_hands::fixed(snapshot.gestureMicrosMax,1)+
                      " left="+gx_hands::phase_name(gx_hands::Phase(snapshot.hands[0].phase))+
                      " right="+gx_hands::phase_name(gx_hands::Phase(snapshot.hands[1].phase)));
        }
    }

public:
    gx_hands::LogObserver observer(){
        return [this](gx_hands::LogLevel level,int hand,const std::string& text){push_event(level,hand,text);};
    }

    void push_event(gx_hands::LogLevel level,int hand,const std::string& text){
        std::lock_guard<std::mutex> guard(eventLock);
        Event& e=ring[serial%kEventSlots];
        e.serial=++serial;
        e.seconds=float(gx_hands::monotonic_seconds());
        e.level=int32_t(level);
        e.hand=int32_t(hand);
        copy_text(e.text,sizeof(e.text),text);
    }

    void capture(const gx_hands::HandPipeline& p,const gx_hands::RuntimeStatus& r,const gx_hands::FrameInput* input,
                 uint32_t source,bool live,const DeliveredPoses& delivered,double seconds){
        ++frames;
        count_rates(p,seconds);
        const gx_hands::Settings& s=p.settings();
        gx_hands::PoseOptions options;options.pitchDegrees=s.posePitchDegrees;options.forwardMeters=s.poseForwardMeters;
        Frame& f=snapshot;
        f.magic=kMagic;f.version=kVersion;f.size=uint32_t(sizeof(Frame));f.source=source;
        f.frame=frames;f.seconds=seconds;
        copy_text(f.runtimeName,sizeof(f.runtimeName),r.runtimeName);
        f.runtimeVersion=r.runtimeVersion;
        f.trackingOffered=r.trackingOffered;f.trackingEnabled=r.trackingEnabled;
        f.dataSourceOffered=r.dataSourceOffered;f.dataSourceEnabled=r.dataSourceEnabled;
        f.systemSupports=r.systemSupports;f.trackerStatus=uint32_t(r.tracker);f.trackerResult=r.trackerResult;
        f.sessionState=uint32_t(r.sessionState);
        f.live=live;f.settingsPresent=r.settingsPresent;f.logLevel=uint32_t(s.logLevel);
        f.overrideMask=p.override_mask();f.controllerMask=p.controller_input().active_hands;
        f.inVehicle=input&&input->inVehicle;f.inMenu=input&&input->inMenu;
        f.dualPhase=uint32_t(p.gestures().dual_phase());
        const gx_hands::PipelineTiming& t=p.timings();
        f.gestureMicros=float(t.lastMicros);f.gestureMicrosAverage=float(t.averageMicros);f.gestureMicrosMax=float(t.maxMicros);
        f.frameHz=frameHz;
        f.head=pose_from(p.controller_input().head,p.controller_input().head_valid!=0);
        f.headValid=p.controller_input().head_valid;
        f.gameButtons=p.merged_input().buttons;f.gameActiveHands=p.merged_input().active_hands;f.gameReserved=p.merged_input().reserved;
        f.thresholds=thresholds_from(s);
        for(unsigned h=0;h<2;++h)fill_hand(f.hands[h],h,p,input,options,delivered);
        f.status=diagnose(f);
        {
            std::lock_guard<std::mutex> guard(eventLock);
            f.eventSerial=serial;
            std::memcpy(f.events,ring,sizeof(ring));
        }
    }

    void log_state(gx_hands::EventLog& log,double seconds){log_status(log,seconds);}

    const Frame& frame()const{return snapshot;}
    uint64_t event_serial(){std::lock_guard<std::mutex> guard(eventLock);return serial;}
};

}
