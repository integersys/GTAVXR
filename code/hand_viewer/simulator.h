#pragma once
#include "../bridge/hand_diagnostics.h"
#include "../bridge/hand_filter.h"
#include "../bridge/hand_synthetic.h"
#include "../bridge/pose_validation.h"
#include <functional>
#include <limits>
#include <string>
#include <vector>

namespace gx_viewer {

using gx_hands::Vec3;
using gx_hands::vec;

enum InvalidMode {INVALID_NONE,INVALID_NAN,INVALID_BONE,INVALID_INFERRED,INVALID_TIP,INVALID_COUNT};

inline const char* invalid_mode_name(int mode){
    switch(mode){
    case INVALID_NONE:return "none";
    case INVALID_NAN:return "nan joint";
    case INVALID_BONE:return "stretched bone";
    case INVALID_INFERRED:return "palm and wrist inferred";
    case INVALID_TIP:return "ring tip inferred";
    default:return "unknown";
    }
}

enum HandPlacement {PLACE_REST,PLACE_FACE,PLACE_SHOULDER};

inline const char* placement_name(int placement){
    switch(placement){
    case PLACE_FACE:return "palm to face";
    case PLACE_SHOULDER:return "over shoulder";
    default:return "rest";
    }
}

struct SimHand {
    bool tracked=true;
    bool controller=false;
    int invalid=INVALID_NONE;
    int placement=PLACE_REST;
    double curl[4]={0,0,0,0};
    double curlTarget[4]={0,0,0,0};
    int pinchFinger=-1;
    int pinchRequest=-1;
    double gap=.045;
    Vec3 offset;
    Vec3 offsetTarget;
    float controllerTrigger=.25f;
    float controllerStick[2]={0,.4f};
};

class Simulator;

struct Cue {
    double at;
    std::function<void(Simulator&)> act;
};

struct Sequence {
    std::string name;
    std::string description;
    double duration;
    std::vector<Cue> cues;
};

class Simulator {
    static constexpr double kStep=1.0/90;
    static constexpr double kOpenGap=.045;
    static constexpr double kClosedGap=.004;

    gx_hands::HandPipeline pipeline;
    gx_hands::EventLog events;
    gx_diag::Recorder recorder;
    gx_diag::DeliveredPoses delivered;
    gx_hands::RuntimeStatus runtime;
    gx_hands::Settings config;
    gx_hands::PoseFilter gripFilters[2];
    gx_hands::PoseFilter aimFilters[2];
    SimHand hands[2];
    std::vector<Sequence> scripts;
    double clock=10;
    double pending=0;
    int active=-1;
    double activeStart=0;
    size_t nextCue=0;
    bool dataSource=false;
    GxInput lastInput{};

    static const Vec3& head(){static const Vec3 h=vec(0,1.6,0);return h;}

    static Vec3 base_position(unsigned h,int placement){
        const double side=h?1:-1;
        if(placement==PLACE_FACE)return vec(.2*side,1.3,-.35);
        if(placement==PLACE_SHOULDER)return head()+vec(.18*side,-.15,.05);
        return vec(.2*side,1.1,-.35);
    }

    static gx_hands::Quat base_rotation(int placement){
        if(placement==PLACE_FACE)return gx_hands::axis_angle(vec(1,0,0),-3.14159265358979323846/2);
        return gx_hands::Quat();
    }

    static double approach(double value,double target,double rate){
        if(value<target)return value+rate>target?target:value+rate;
        return value-rate<target?target:value-rate;
    }

    void animate(SimHand& s){
        for(int f=0;f<4;++f)s.curl[f]=approach(s.curl[f],s.curlTarget[f],6*kStep);
        if(s.pinchRequest>=0){
            if(s.pinchFinger!=s.pinchRequest){s.pinchFinger=s.pinchRequest;s.gap=kOpenGap;}
            s.gap=approach(s.gap,kClosedGap,.5*kStep);
        }else if(s.pinchFinger>=0){
            s.gap=approach(s.gap,kOpenGap,.5*kStep);
            if(s.gap>=kOpenGap)s.pinchFinger=-1;
        }
        const Vec3 d=s.offsetTarget-s.offset;
        const double distance=gx_hands::length(d);
        const double move=.35*kStep;
        s.offset=distance<=move?s.offsetTarget:s.offset+d*(move/distance);
    }

    gx_hands::HandSample sample_for(unsigned h)const{
        const SimHand& s=hands[h];
        gx_synthetic::HandShape shape;
        for(int f=0;f<4;++f)shape.curl[f]=s.curl[f];
        shape.pinchFinger=s.pinchFinger;
        shape.pinchGap=s.gap;
        gx_hands::HandSample sample=gx_synthetic::make_hand(h,base_position(h,s.placement)+s.offset,base_rotation(s.placement),shape);
        if(s.invalid==INVALID_NAN)sample.joints[gx_hands::MIDDLE_DISTAL].position.x=std::numeric_limits<double>::quiet_NaN();
        if(s.invalid==INVALID_BONE)sample.joints[gx_hands::LITTLE_TIP].position=sample.joints[gx_hands::LITTLE_TIP].position+vec(0,.2,0);
        if(s.invalid==INVALID_INFERRED)for(auto& j:sample.joints)j.tracked=false;
        if(s.invalid==INVALID_TIP)sample.joints[gx_hands::RING_TIP].tracked=false;
        return sample;
    }

    void deliver_poses(const gx_hands::FrameInput& in){
        gx_hands::PoseOptions options;options.pitchDegrees=config.posePitchDegrees;options.forwardMeters=config.poseForwardMeters;
        for(unsigned h=0;h<2;++h){
            delivered.gripValid[h]=delivered.aimValid[h]=false;
            const bool owned=(pipeline.override_mask()&(1u<<h))!=0;
            if(!owned||!in.located[h]||!gx_hands::usable(in.samples[h])){gripFilters[h].reset();aimFilters[h].reset();continue;}
            const gx_hands::FilterTuning tuning=gx_hands::tuning_for(config.smoothing);
            GxPose grip=gripFilters[h].apply(gx_hands::grip_pose(in.samples[h],h,options),in.seconds,tuning);
            GxPose aim=aimFilters[h].apply(gx_hands::aim_pose(in.samples[h],h,options),in.seconds,tuning);
            if(gx_pose::validate(grip)!=gx_pose::Rejected){delivered.grip[h]=grip;delivered.gripValid[h]=true;}
            if(gx_pose::validate(aim)!=gx_pose::Rejected){delivered.aim[h]=aim;delivered.aimValid[h]=true;}
        }
    }

    void run_cues(){
        if(active<0)return;
        const Sequence& s=scripts[size_t(active)];
        const double t=clock-activeStart;
        while(nextCue<s.cues.size()&&s.cues[nextCue].at<=t){
            const size_t index=nextCue++;
            s.cues[index].act(*this);
        }
        if(t>=s.duration){
            const std::string name=s.name;
            active=-1;
            relax();
            events.write(gx_hands::LOG_INFO,-1,"SIM_SEQUENCE_DONE","name=\""+name+"\"");
        }
    }

    void tick(){
        run_cues();
        gx_hands::FrameInput in;
        in.seconds=clock;
        in.live=true;
        in.dataSource=dataSource;
        GxInput io{};
        io.size=sizeof(io);io.version=1;
        io.head.x=head().x;io.head.y=head().y;io.head.z=head().z;io.head.qw=1;io.head_valid=1;
        for(unsigned h=0;h<2;++h){
            SimHand& s=hands[h];
            animate(s);
            if(s.controller){
                io.active_hands|=1u<<h;
                io.trigger[h]=s.controllerTrigger;
                io.stick[h][0]=s.controllerStick[0];io.stick[h][1]=s.controllerStick[1];
            }
            if(!s.tracked||s.controller)continue;
            in.samples[h]=sample_for(h);
            in.located[h]=true;
        }
        pipeline.process(io,in);
        deliver_poses(in);
        lastInput=io;
        recorder.capture(pipeline,runtime,&in,gx_diag::SOURCE_SIMULATION,true,delivered,clock);
        recorder.log_state(events,clock);
        clock+=kStep;
    }

    static void pinch_to(SimHand& s,int finger){
        if(s.pinchRequest>=0&&s.pinchRequest!=finger)s.curlTarget[s.pinchRequest]=0;
        s.pinchRequest=finger;
        if(finger>=0)s.curlTarget[finger]=.35;
    }

    void build_sequences();

public:
    Simulator(){
        events.set_observer(recorder.observer());
        events.set_observer_level(gx_hands::LOG_DEBUG);
        pipeline.set_log(events);
        config.enabled=true;
        config.logLevel=gx_hands::LOG_DEBUG;
        pipeline.set_settings(config,clock);
        events.set_level(gx_hands::LOG_DEBUG);
        runtime.runtimeName="Simulated runtime";
        runtime.runtimeVersion=uint64_t(1)<<48;
        runtime.trackingOffered=runtime.trackingEnabled=true;
        runtime.systemSupports=true;
        runtime.tracker=gx_hands::TRACKER_READY;
        runtime.sessionState=5;
        runtime.settingsPresent=true;
        build_sequences();
        tick();
    }

    Simulator(const Simulator&)=delete;
    Simulator& operator=(const Simulator&)=delete;
    ~Simulator(){events.set_observer(nullptr);}

    void set_log_sink(gx_hands::LogSink sink){events.set_sink(std::move(sink));}
    void set_settings(const gx_hands::Settings& s){
        config=s;
        pipeline.set_settings(config,clock);
        events.set_level(config.logLevel);
    }
    const gx_hands::Settings& settings()const{return config;}

    void step(double seconds){
        pending+=seconds;
        if(pending>.5)pending=.5;
        while(pending>=kStep){pending-=kStep;tick();}
    }

    void advance(double seconds){
        const int frames=int(seconds/kStep+.5);
        for(int k=0;k<frames;++k)tick();
    }

    const gx_diag::Frame& frame()const{return recorder.frame();}
    const GxInput& game_input()const{return lastInput;}
    const gx_hands::HandPipeline& state()const{return pipeline;}
    double seconds()const{return clock;}
    SimHand& hand(unsigned h){return hands[h];}
    const SimHand& hand(unsigned h)const{return hands[h];}
    bool data_source()const{return dataSource;}

    void relax(){
        for(SimHand& s:hands){
            for(double& c:s.curlTarget)c=0;
            s.pinchRequest=-1;
            s.offsetTarget=vec(0,0,0);
            s.placement=PLACE_REST;
            s.invalid=INVALID_NONE;
            s.tracked=true;
            s.controller=false;
        }
    }

    void reset(){
        stop_sequence();
        for(SimHand& s:hands)s=SimHand();
    }

    void toggle_curl(unsigned h,int finger){
        SimHand& s=hands[h];
        s.curlTarget[finger]=s.curlTarget[finger]>.5?0:1;
    }

    void toggle_pinch(unsigned h,int finger){
        SimHand& s=hands[h];
        pinch_to(s,s.pinchRequest==finger?-1:finger);
        if(s.pinchRequest<0)s.curlTarget[finger]=0;
    }

    void set_pinch(unsigned h,int finger){
        SimHand& s=hands[h];
        const int previous=s.pinchRequest;
        pinch_to(s,finger);
        if(finger<0&&previous>=0)s.curlTarget[previous]=0;
    }

    void set_grip(unsigned h,bool on){
        SimHand& s=hands[h];
        for(int f=gx_hands::MIDDLE;f<=gx_hands::LITTLE;++f)s.curlTarget[f]=on?1:0;
    }

    void toggle_grip(unsigned h){set_grip(h,hands[h].curlTarget[gx_hands::MIDDLE]<.5);}

    void set_index(unsigned h,double curl){hands[h].curlTarget[gx_hands::INDEX]=curl;}
    void toggle_trigger(unsigned h){set_index(h,hands[h].curlTarget[gx_hands::INDEX]>.5?0:1);}

    void move(unsigned h,Vec3 delta){
        SimHand& s=hands[h];
        s.offsetTarget=s.offsetTarget+delta;
        const double limit=.30;
        s.offsetTarget.x=s.offsetTarget.x<-limit?-limit:(s.offsetTarget.x>limit?limit:s.offsetTarget.x);
        s.offsetTarget.y=s.offsetTarget.y<-limit?-limit:(s.offsetTarget.y>limit?limit:s.offsetTarget.y);
        s.offsetTarget.z=s.offsetTarget.z<-limit?-limit:(s.offsetTarget.z>limit?limit:s.offsetTarget.z);
    }

    void move_to(unsigned h,Vec3 target){hands[h].offsetTarget=target;}
    void center(unsigned h){hands[h].offsetTarget=vec(0,0,0);}

    void set_placement(unsigned h,int placement){
        SimHand& s=hands[h];
        s.placement=placement;
        s.offset=s.offsetTarget=vec(0,0,0);
    }

    void toggle_face(unsigned h){set_placement(h,hands[h].placement==PLACE_FACE?PLACE_REST:PLACE_FACE);}
    void toggle_shoulder(unsigned h){set_placement(h,hands[h].placement==PLACE_SHOULDER?PLACE_REST:PLACE_SHOULDER);}
    void set_tracked(unsigned h,bool tracked){hands[h].tracked=tracked;}
    void toggle_tracking(unsigned h){hands[h].tracked=!hands[h].tracked;}
    void set_invalid(unsigned h,int mode){hands[h].invalid=mode;}
    void cycle_invalid(unsigned h){hands[h].invalid=(hands[h].invalid+1)%INVALID_COUNT;}
    void set_controller(unsigned h,bool on){hands[h].controller=on;}
    void toggle_controller(unsigned h){hands[h].controller=!hands[h].controller;}
    void toggle_data_source(){
        dataSource=!dataSource;
        runtime.dataSourceOffered=runtime.dataSourceEnabled=dataSource;
    }

    const std::vector<Sequence>& sequences()const{return scripts;}
    int running()const{return active;}
    double sequence_time()const{return active>=0?clock-activeStart:0;}

    bool start_sequence(const std::string& name){
        for(size_t k=0;k<scripts.size();++k)if(scripts[k].name==name){start_sequence(int(k));return true;}
        return false;
    }

    void start_sequence(int index){
        if(index<0||size_t(index)>=scripts.size())return;
        reset();
        active=index;
        activeStart=clock;
        nextCue=0;
        events.write(gx_hands::LOG_INFO,-1,"SIM_SEQUENCE_START","name=\""+scripts[size_t(index)].name+"\"");
    }

    void stop_sequence(){
        if(active<0)return;
        active=-1;
        relax();
        events.write(gx_hands::LOG_INFO,-1,"SIM_SEQUENCE_STOPPED");
    }
};

inline void Simulator::build_sequences(){
    using S=Simulator;
    const int I=gx_hands::INDEX,M=gx_hands::MIDDLE,R=gx_hands::RING,L=gx_hands::LITTLE;
    scripts.push_back({"walk","left middle pinch, push forward, release",3.0,{
        {.3,[M](S& s){s.set_pinch(0,M);}},
        {.8,[](S& s){s.move_to(0,vec(0,0,-.06));}},
        {2.2,[](S& s){s.move_to(0,vec(0,0,0));}},
        {2.5,[](S& s){s.set_pinch(0,-1);}}}});
    scripts.push_back({"sprint","left middle pinch pushed past the sprint distance",3.0,{
        {.3,[M](S& s){s.set_pinch(0,M);}},
        {.8,[](S& s){s.move_to(0,vec(0,0,-.14));}},
        {2.2,[](S& s){s.move_to(0,vec(0,0,0));}},
        {2.6,[](S& s){s.set_pinch(0,-1);}}}});
    scripts.push_back({"turn","right middle pinch moved to the right",2.6,{
        {.3,[M](S& s){s.set_pinch(1,M);}},
        {.8,[](S& s){s.move_to(1,vec(.07,0,0));}},
        {1.9,[](S& s){s.move_to(1,vec(0,0,0));}},
        {2.2,[](S& s){s.set_pinch(1,-1);}}}});
    scripts.push_back({"fire","right grip, then three index trigger pulls",3.6,{
        {.2,[](S& s){s.set_grip(1,true);}},
        {.8,[](S& s){s.set_index(1,1);}},{1.2,[](S& s){s.set_index(1,0);}},
        {1.6,[](S& s){s.set_index(1,1);}},{2.0,[](S& s){s.set_index(1,0);}},
        {2.4,[](S& s){s.set_index(1,1);}},{2.8,[](S& s){s.set_index(1,0);}},
        {3.2,[](S& s){s.set_grip(1,false);}}}});
    scripts.push_back({"aim and shoot","right index pinch as an analog trigger",2.2,{
        {.3,[I](S& s){s.set_pinch(1,I);}},
        {1.6,[](S& s){s.set_pinch(1,-1);}}}});
    scripts.push_back({"drive","grip both hands on the wheel, right pinch for throttle",4.0,{
        {.2,[](S& s){s.set_grip(0,true);s.set_grip(1,true);}},
        {.8,[](S& s){s.move_to(0,vec(0,.05,0));s.move_to(1,vec(0,-.05,0));}},
        {1.6,[](S& s){s.move_to(0,vec(0,-.05,0));s.move_to(1,vec(0,.05,0));}},
        {2.4,[](S& s){s.move_to(0,vec(0,0,0));s.move_to(1,vec(0,0,0));}},
        {2.6,[I](S& s){s.set_pinch(1,I);}},
        {3.4,[](S& s){s.set_pinch(1,-1);}},
        {3.7,[](S& s){s.set_grip(0,false);s.set_grip(1,false);}}}});
    scripts.push_back({"face buttons","right ring pinch then right little pinch",2.6,{
        {.3,[R](S& s){s.set_pinch(1,R);}},
        {1.0,[](S& s){s.set_pinch(1,-1);}},
        {1.5,[L](S& s){s.set_pinch(1,L);}},
        {2.2,[](S& s){s.set_pinch(1,-1);}}}});
    scripts.push_back({"menu","left palm toward the face with an index pinch",2.4,{
        {.1,[](S& s){s.set_placement(0,PLACE_FACE);}},
        {.6,[I](S& s){s.set_pinch(0,I);}},
        {1.8,[](S& s){s.set_pinch(0,-1);}}}});
    scripts.push_back({"both clicks","both middle pinches held still",2.6,{
        {.3,[M](S& s){s.set_pinch(0,M);s.set_pinch(1,M);}},
        {2.0,[](S& s){s.set_pinch(0,-1);s.set_pinch(1,-1);}}}});
    scripts.push_back({"weapon wheel","right grip over the shoulder, then move",3.0,{
        {.1,[](S& s){s.set_placement(1,PLACE_SHOULDER);}},
        {.5,[](S& s){s.set_grip(1,true);}},
        {1.0,[](S& s){s.move_to(1,vec(0,.06,0));}},
        {2.0,[](S& s){s.move_to(1,vec(0,0,0));}},
        {2.4,[](S& s){s.set_grip(1,false);}}}});
    scripts.push_back({"tracking loss","short gap is bridged, long loss releases",3.4,{
        {.2,[](S& s){s.set_grip(0,true);}},
        {.8,[](S& s){s.set_tracked(0,false);}},
        {.85,[](S& s){s.set_tracked(0,true);}},
        {1.4,[](S& s){s.set_tracked(0,false);}},
        {2.2,[](S& s){s.set_tracked(0,true);}},
        {2.8,[](S& s){s.set_grip(0,false);}}}});
    scripts.push_back({"controller takeover","right pinch, then a controller is picked up and put down",3.6,{
        {.3,[I](S& s){s.set_pinch(1,I);}},
        {1.2,[](S& s){s.set_controller(1,true);}},
        {2.4,[](S& s){s.set_controller(1,false);s.set_pinch(1,-1);}}}});
    scripts.push_back({"invalid data","nan joint, stretched bone, inferred joints",4.0,{
        {.3,[](S& s){s.set_invalid(1,INVALID_NAN);}},
        {1.0,[](S& s){s.set_invalid(1,INVALID_NONE);}},
        {1.3,[](S& s){s.set_invalid(1,INVALID_BONE);}},
        {2.0,[](S& s){s.set_invalid(1,INVALID_NONE);}},
        {2.3,[](S& s){s.set_invalid(1,INVALID_INFERRED);}},
        {3.0,[](S& s){s.set_invalid(1,INVALID_TIP);s.set_pinch(1,gx_hands::RING);}},
        {3.7,[](S& s){s.set_invalid(1,INVALID_NONE);s.set_pinch(1,-1);}}}});
    scripts.push_back({"walk and fire","left walk and right trigger pulls together",3.4,{
        {.2,[M](S& s){s.set_pinch(0,M);s.set_grip(1,true);}},
        {.7,[](S& s){s.move_to(0,vec(0,0,-.06));}},
        {1.0,[](S& s){s.set_index(1,1);}},{1.4,[](S& s){s.set_index(1,0);}},
        {1.8,[](S& s){s.set_index(1,1);}},{2.2,[](S& s){s.set_index(1,0);}},
        {2.6,[](S& s){s.move_to(0,vec(0,0,0));}},
        {3.0,[](S& s){s.set_pinch(0,-1);s.set_grip(1,false);}}}});
}

}
