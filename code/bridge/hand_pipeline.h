#pragma once
#include "hand_gestures.h"
#include "hand_input.h"
#include "hand_log.h"
#include <chrono>
#include <string>

namespace gx_hands {

struct FrameInput {
    HandSample samples[2];
    bool located[2]={false,false};
    bool live=false;
    double seconds=0;
    bool inVehicle=false;
    bool inMenu=false;
    bool dataSource=false;
    bool simpleProfile[2]={false,false};
};

enum TrackerStatus {
    TRACKER_NOT_STARTED,TRACKER_NO_EXTENSION,TRACKER_NO_SYSTEM_SUPPORT,TRACKER_ENTRY_POINTS,TRACKER_CREATE_FAILED,
    TRACKER_READY,TRACKER_CLOSED
};

inline const char* tracker_status_name(TrackerStatus status){
    switch(status){
    case TRACKER_NOT_STARTED:return "not_started";
    case TRACKER_NO_EXTENSION:return "extension_unavailable";
    case TRACKER_NO_SYSTEM_SUPPORT:return "system_unsupported";
    case TRACKER_ENTRY_POINTS:return "functions_missing";
    case TRACKER_CREATE_FAILED:return "tracker_creation_failed";
    case TRACKER_READY:return "ready";
    case TRACKER_CLOSED:return "closed";
    }
    return "unknown";
}

struct RuntimeStatus {
    std::string runtimeName;
    uint64_t runtimeVersion=0;
    bool trackingOffered=false;
    bool trackingEnabled=false;
    bool dataSourceOffered=false;
    bool dataSourceEnabled=false;
    bool systemSupports=false;
    TrackerStatus tracker=TRACKER_NOT_STARTED;
    int trackerResult=0;
    int sessionState=0;
    bool settingsPresent=false;
};

enum InputSource {SOURCE_NONE,SOURCE_HANDS,SOURCE_CONTROLLER};

inline const char* source_name(InputSource source){
    switch(source){
    case SOURCE_HANDS:return "hands";
    case SOURCE_CONTROLLER:return "controller";
    default:return "none";
    }
}

struct HandFrame {
    HandSample sample;
    bool located=false;
    SampleProblem problem=SAMPLE_INACTIVE;
    unsigned problemJoint=0;
    HandFeatures features;
    bool claimed=false;
    bool controllerActive=false;
    bool controllerWins=false;
    InputSource source=SOURCE_NONE;
    ControllerState state;
    GestureInspection inspection;
};

struct PipelineTiming {
    double lastMicros=0;
    double averageMicros=0;
    double maxMicros=0;
    uint64_t frames=0;
};

class HandPipeline {
    struct HandWatch {
        Phase phase=LOST;
        SampleProblem problem=SAMPLE_INACTIVE;
        InputSource source=SOURCE_NONE;
        double gapStart=0;
        bool grip=false;
        int pinch=NO_FINGER;
        bool suppressed=false;
        bool trigger=false;
        bool stick=false;
        bool hold=false;
        bool wheel=false;
        bool facing=false;
        bool menu=false;
        bool sprint=false;
        uint32_t buttons=0;
        bool triggerOut=false;
        bool gripOut=false;
        int rejectedFinger=NO_FINGER;
        PinchBlock rejectedBlock=PINCH_OK;
        LogThrottle invalidThrottle;
        LogThrottle traceThrottle;
        LogThrottle outputThrottle;
    };

    GestureEngine engine;
    Settings current;
    EventLog fallbackLog;
    EventLog* log=&fallbackLog;
    unsigned overrideMask=0;
    HandFrame hands[2];
    HandWatch watch[2];
    bool dualReported=false;
    GxInput controllerInput{};
    GxInput mergedInput{};
    PipelineTiming timing;
    double lastSeconds=0;
    unsigned forcedReleases[2]={0,0};

    bool claims(unsigned hand,bool featuresValid,uint32_t controllerMask,const FrameInput& in)const{
        if(!current.enabled||!featuresValid)return false;
        const bool controllerActive=(controllerMask&(1u<<hand))!=0;
        return in.dataSource||!controllerActive||in.simpleProfile[hand];
    }

    static uint32_t hand_output_buttons(unsigned hand,const ControllerState& s){
        return hand_buttons(hand,s)|(s.sprint?uint32_t(GX_A):0u);
    }

    static std::string button_list(uint32_t buttons){
        static const struct {uint32_t bit;const char* name;} names[]={
            {GX_A,"a"},{GX_B,"b"},{GX_X,"x"},{GX_Y,"y"},{GX_LCLICK,"l3"},{GX_RCLICK,"r3"},{GX_MENU,"menu"}};
        std::string text;
        for(const auto& n:names)if(buttons&n.bit){if(!text.empty())text+=',';text+=n.name;}
        return text.empty()?"none":text;
    }

    void note_switch(int hand,const char* name,bool& previous,bool now,const std::string& details=std::string()){
        if(previous==now)return;
        previous=now;
        log->write(LOG_DEBUG,hand,name,std::string(now?"on":"off")+(details.empty()?"":" "+details));
    }

    void watch_phase(unsigned h,Phase now,double seconds){
        HandWatch& w=watch[h];
        if(w.phase==now)return;
        const Phase before=w.phase;
        w.phase=now;
        const int hand=int(h);
        if(now==TRACKED){
            if(before==GRACE)log->write(LOG_DEBUG,hand,"TRACKING_RECOVERED","gap_ms="+fixed((seconds-w.gapStart)*1000,0));
            else log->write(LOG_INFO,hand,"TRACKING_ACQUIRED");
            return;
        }
        if(now==GRACE){w.gapStart=seconds;log->write(LOG_DEBUG,hand,"TRACKING_GAP","grace_ms="+fixed(current.trackingGraceSeconds*1000,0));return;}
        if(now==RELEASING){
            ++forcedReleases[h];
            const char* reason=before==GRACE?"tracking_lost":(!current.enabled?"disabled":"controller");
            if(before==GRACE)log->write(LOG_INFO,hand,"TRACKING_LOST","after_ms="+fixed((seconds-w.gapStart)*1000,0));
            log->write(LOG_INFO,hand,"INPUT_RELEASED",std::string("reason=")+reason+" release_ms="+fixed(current.releaseSeconds*1000,0));
            return;
        }
        log->write(LOG_DEBUG,hand,"RELEASE_FINISHED");
    }

    void watch_sample(unsigned h,double seconds){
        HandWatch& w=watch[h];
        const HandFrame& f=hands[h];
        const SampleProblem problem=f.located?f.problem:SAMPLE_INACTIVE;
        if(problem==w.problem)return;
        const SampleProblem before=w.problem;
        w.problem=problem;
        const int hand=int(h);
        if(problem==SAMPLE_OK){
            if(before!=SAMPLE_INACTIVE)log->write(LOG_DEBUG,hand,"JOINTS_VALID");
            return;
        }
        if(problem==SAMPLE_INACTIVE){log->write(LOG_DEBUG,hand,"HAND_NOT_VISIBLE");return;}
        unsigned suppressed=0;
        if(w.invalidThrottle.allow(seconds,4,10.0,suppressed))
            log->write(LOG_WARNING,hand,"JOINTS_INVALID",std::string("reason=")+sample_problem_name(problem)+
                       " joint="+std::to_string(f.problemJoint)+(suppressed?" suppressed="+std::to_string(suppressed):""));
    }

    void watch_source(unsigned h){
        HandWatch& w=watch[h];
        const HandFrame& f=hands[h];
        if(f.source==w.source)return;
        const InputSource before=w.source;
        w.source=f.source;
        std::string reason;
        if(f.source==SOURCE_CONTROLLER)reason=f.controllerWins?"controller_active":"hand_not_tracked";
        else if(f.source==SOURCE_HANDS)reason=f.controllerActive?(f.claimed?"optical_data_source":"simple_controller"):"no_controller";
        else reason="no_input";
        if(before==SOURCE_HANDS&&f.source==SOURCE_CONTROLLER&&f.controllerWins)
            log->write(LOG_INFO,int(h),"CONTROLLER_TAKEOVER");
        log->write(LOG_INFO,int(h),"HAND_INPUT",std::string("source=")+source_name(f.source)+" reason="+reason);
    }

    void watch_gestures(unsigned h,double seconds){
        HandWatch& w=watch[h];
        const HandFrame& f=hands[h];
        const GestureInspection& g=f.inspection;
        const int hand=int(h);
        note_switch(hand,"GRIP",w.grip,g.gripOn,"curl="+fixed(g.gripValue,2));
        if(g.pinchFinger!=w.pinch){
            if(w.pinch!=NO_FINGER)log->write(LOG_DEBUG,hand,"PINCH",std::string("off finger=")+finger_name(w.pinch));
            if(g.pinchFinger!=NO_FINGER)
                log->write(LOG_DEBUG,hand,"PINCH",std::string("on finger=")+finger_name(g.pinchFinger)+
                           " distance_mm="+fixed(f.features.pinch[g.pinchFinger]*1000,1));
            w.pinch=g.pinchFinger;
        }
        note_switch(hand,"PINCH_SUPPRESSED",w.suppressed,g.pinchFinger!=NO_FINGER&&g.pinchSuppressed,"reason=palm_facing");
        note_switch(hand,"TRIGGER_PULL",w.trigger,g.triggerFiring,"index_curl="+fixed(f.features.curl[INDEX],2));
        note_switch(hand,"STICK",w.stick,g.stickEngaged);
        note_switch(hand,"CLICK_HOLD",w.hold,g.stickHoldClick);
        note_switch(hand,"SHOULDER_WHEEL",w.wheel,g.wheelActive);
        note_switch(hand,"PALM_FACING",w.facing,g.facingOn,"alignment="+fixed(g.facingAlignment,2));
        note_switch(hand,"MENU",w.menu,f.state.menu);
        note_switch(hand,"SPRINT",w.sprint,f.state.sprint,"distance_mm="+fixed(g.stickMagnitude*1000,0));
        int rejectedFinger=NO_FINGER;PinchBlock rejected=PINCH_OK;
        for(int k=INDEX;k<=LITTLE;++k)if(pinch_rejected(g.fingerBlock[k])&&g.fingerBlock[k]!=PINCH_OTHER_ACTIVE&&
                                         g.fingerBlock[k]!=PINCH_SUPPRESSED){rejectedFinger=k;rejected=g.fingerBlock[k];break;}
        if(rejectedFinger!=w.rejectedFinger||rejected!=w.rejectedBlock){
            w.rejectedFinger=rejectedFinger;w.rejectedBlock=rejected;
            if(rejectedFinger!=NO_FINGER)
                log->write(LOG_DEBUG,hand,"PINCH_REJECTED",std::string("finger=")+finger_name(rejectedFinger)+" reason="+
                           pinch_block_name(rejected)+" distance_mm="+fixed(f.features.pinch[rejectedFinger]*1000,1)+
                           " activate_mm="+fixed(current.pinchActivateMeters*1000,0));
        }
        if(log->enabled(LOG_TRACE)&&f.features.valid){
            unsigned suppressed=0;
            if(w.traceThrottle.allow(seconds,10,1.0,suppressed)){
                std::string text="curl=";
                for(int k=INDEX;k<=LITTLE;++k){text+=fixed(f.features.curl[k],2);text+=k<LITTLE?",":"";}
                text+=" pinch_mm=";
                for(int k=INDEX;k<=LITTLE;++k){text+=fixed(f.features.pinch[k]*1000,1);text+=k<LITTLE?",":"";}
                text+=" stick="+fixed(f.state.stick[0],2)+","+fixed(f.state.stick[1],2)+" trigger="+fixed(f.state.trigger,2);
                log->write(LOG_TRACE,hand,"FEATURES",text);
            }
        }
    }

    void watch_output(unsigned h,double seconds){
        HandWatch& w=watch[h];
        const ControllerState& s=hands[h].state;
        const uint32_t buttons=hand_output_buttons(h,s);
        const bool triggerOut=s.trigger>=.5f,gripOut=s.grip>=.5f;
        if(buttons==w.buttons&&triggerOut==w.triggerOut&&gripOut==w.gripOut)return;
        w.buttons=buttons;w.triggerOut=triggerOut;w.gripOut=gripOut;
        unsigned suppressed=0;
        if(!w.outputThrottle.allow(seconds,30,1.0,suppressed))return;
        log->write(LOG_DEBUG,int(h),"VIRTUAL_INPUT","buttons="+button_list(buttons)+" trigger="+fixed(s.trigger,2)+
                   " grip="+fixed(s.grip,2)+(suppressed?" suppressed="+std::to_string(suppressed):""));
    }

    void watch_frame(double seconds){
        for(unsigned h=0;h<2;++h){
            watch_sample(h,seconds);
            watch_phase(h,hands[h].inspection.phase,seconds);
            watch_source(h);
            watch_gestures(h,seconds);
            watch_output(h,seconds);
        }
        const bool dual=engine.dual();
        if(dual!=dualReported){dualReported=dual;log->write(LOG_DEBUG,-1,"BOTH_CLICKS",dual?"on":"off");}
    }

    void record_timing(double micros){
        timing.lastMicros=micros;
        timing.averageMicros=timing.frames?timing.averageMicros+(micros-timing.averageMicros)*.02:micros;
        timing.maxMicros=micros>timing.maxMicros?micros:timing.maxMicros*.999+micros*.001;
        ++timing.frames;
    }

public:
    void set_log(EventLog& target){log=&target;}
    EventLog& events(){return *log;}
    const Settings& settings()const{return current;}

    void set_settings(const Settings& next,double seconds){
        const bool wasEnabled=current.enabled;
        current=next;
        log->set_level(next.logLevel);
        if(wasEnabled&&!next.enabled){
            log->write(LOG_INFO,-1,"HANDS_DISABLED","releasing held inputs");
            engine.request_release(seconds);
        }
    }

    void process(GxInput& io,const FrameInput& in){
        const auto start=std::chrono::steady_clock::now();
        lastSeconds=in.seconds;
        const uint32_t controllerMask=io.active_hands;
        controllerInput=io;
        HandFeatures features[2];
        bool allowed[2]={false,false};
        for(unsigned h=0;h<2;++h){
            HandFrame& f=hands[h];
            f.sample=in.samples[h];
            f.located=in.located[h];
            f.problem=f.located?sample_problem(f.sample,&f.problemJoint):SAMPLE_INACTIVE;
            if(!f.located)f.problemJoint=0;
            if(in.live&&f.located&&f.problem==SAMPLE_OK)features[h]=extract_features(f.sample);
            f.features=features[h];
            f.controllerActive=(controllerMask&(1u<<h))!=0;
            f.claimed=claims(h,features[h].valid,controllerMask,in);
            allowed[h]=current.enabled&&(f.claimed||!features[h].valid);
        }
        GxPose head=io.head;
        Context context;
        context.seconds=in.seconds;
        context.head=head_reference(head,in.live&&io.head_valid);
        context.inVehicle=in.inVehicle;
        context.inMenu=in.inMenu;
        engine.update(features,context,current,allowed);
        ControllerState states[2];
        unsigned mask=0;
        for(unsigned h=0;h<2;++h){
            HandFrame& f=hands[h];
            states[h]=engine.state(h);
            f.state=states[h];
            f.controllerWins=f.controllerActive&&!in.simpleProfile[h]&&!f.claimed;
            if(engine.phase(h)!=LOST&&!f.controllerWins)mask|=1u<<h;
            engine.inspect(h,f.inspection,in.seconds,current);
        }
        overrideMask=mask;
        merge(io,states,overrideMask);
        mergedInput=io;
        for(unsigned h=0;h<2;++h){
            HandFrame& f=hands[h];
            f.source=(overrideMask&(1u<<h))?SOURCE_HANDS:(f.controllerActive?SOURCE_CONTROLLER:SOURCE_NONE);
        }
        watch_frame(in.seconds);
        record_timing(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count());
    }

    void idle(const GxInput& io,double seconds){
        lastSeconds=seconds;
        controllerInput=io;
        mergedInput=io;
        for(unsigned h=0;h<2;++h){
            HandFrame& f=hands[h];
            f=HandFrame();
            f.controllerActive=(io.active_hands&(1u<<h))!=0;
            f.source=f.controllerActive?SOURCE_CONTROLLER:SOURCE_NONE;
            watch_source(h);
        }
    }

    void release_all(double seconds,const char* reason){
        if(overrideMask)log->write(LOG_INFO,-1,"INPUT_RELEASED",std::string("reason=")+reason);
        engine.request_release(seconds);
    }

    void reset(){
        engine=GestureEngine();
        overrideMask=0;
        for(unsigned h=0;h<2;++h){
            hands[h]=HandFrame();
            const InputSource source=watch[h].source;
            watch[h]=HandWatch();
            watch[h].source=source;
        }
        dualReported=false;
    }

    unsigned override_mask()const{return overrideMask;}
    const GestureEngine& gestures()const{return engine;}
    const HandFrame& hand(unsigned h)const{return hands[h];}
    const GxInput& controller_input()const{return controllerInput;}
    const GxInput& merged_input()const{return mergedInput;}
    const PipelineTiming& timings()const{return timing;}
    double last_seconds()const{return lastSeconds;}
    unsigned forced_releases(unsigned h)const{return forcedReleases[h];}
};

}
