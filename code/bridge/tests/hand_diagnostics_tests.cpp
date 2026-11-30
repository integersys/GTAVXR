#include "../hand_synthetic.h"
#include "../hand_diagnostics.h"
#include <chrono>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

using namespace gx_hands;
using namespace gx_synthetic;

namespace {

int failures=0;
int checks=0;

void check(bool condition,const char* expression,const char* file,int line){
    ++checks;
    if(condition)return;
    ++failures;
    std::printf("FAILED %s:%d %s\n",file,line,expression);
}

#define CHECK(x) check((x),#x,__FILE__,__LINE__)

const double kStep=1.0/90;

struct Rig {
    HandPipeline pipeline;
    EventLog log;
    gx_diag::Recorder recorder;
    gx_diag::DeliveredPoses delivered;
    RuntimeStatus runtime;
    std::vector<std::string> lines;
    Settings settings;
    double seconds=10;
    bool tracked[2]={true,true};
    bool controller[2]={false,false};
    bool live=true;
    HandShape shape[2];
    Vec3 position[2]={vec(-.20,1.10,-.35),vec(.20,1.10,-.35)};
    HandSample override[2];
    bool useOverride[2]={false,false};

    explicit Rig(LogLevel level=LOG_INFO){
        log.set_sink([this](LogLevel,const std::string& line){lines.push_back(line);});
        log.set_observer(recorder.observer());
        log.set_observer_level(LOG_DEBUG);
        pipeline.set_log(log);
        settings.enabled=true;
        settings.logLevel=level;
        pipeline.set_settings(settings,seconds);
        runtime.runtimeName="Test Runtime";
        runtime.runtimeVersion=(uint64_t(1)<<48)|(uint64_t(2)<<32)|3;
        runtime.trackingOffered=runtime.trackingEnabled=true;
        runtime.systemSupports=true;
        runtime.tracker=TRACKER_READY;
    }

    void step(unsigned frames=1){
        for(unsigned k=0;k<frames;++k){
            FrameInput in;
            in.seconds=seconds;
            in.live=live;
            GxInput io{};
            io.head.y=1.6;io.head.qw=1;io.head_valid=1;
            for(unsigned h=0;h<2;++h){
                if(controller[h]){io.active_hands|=1u<<h;io.trigger[h]=.3f;io.stick[h][1]=.5f;}
                if(!tracked[h]||!live)continue;
                in.samples[h]=useOverride[h]?override[h]:make_hand(h,position[h],Quat(),shape[h]);
                in.located[h]=true;
            }
            pipeline.process(io,in);
            recorder.capture(pipeline,runtime,&in,gx_diag::SOURCE_SIMULATION,live,delivered,seconds);
            recorder.log_state(log,seconds);
            seconds+=kStep;
        }
    }

    const gx_diag::Frame& frame()const{return recorder.frame();}
    bool has(const std::string& text)const{
        for(const auto& l:lines)if(l.find(text)!=std::string::npos)return true;
        return false;
    }
    size_t count(const std::string& text)const{
        size_t n=0;
        for(const auto& l:lines)if(l.find(text)!=std::string::npos)++n;
        return n;
    }
};

void test_frame_header_and_runtime(){
    Rig rig;
    rig.step(3);
    const gx_diag::Frame& f=rig.frame();
    CHECK(f.magic==gx_diag::kMagic&&f.version==gx_diag::kVersion&&f.size==sizeof(gx_diag::Frame));
    CHECK(f.source==gx_diag::SOURCE_SIMULATION&&f.frame==3);
    CHECK(std::string(f.runtimeName)=="Test Runtime");
    CHECK(f.trackerStatus==TRACKER_READY&&f.trackingEnabled&&f.systemSupports&&f.live);
    CHECK(f.headValid&&std::abs(f.head.position[1]-1.6f)<1e-6f);
    CHECK(std::abs(f.thresholds.pinchActivate-.020f)<1e-6f&&std::abs(f.thresholds.gripActivate-.60f)<1e-6f);
    CHECK(f.thresholds.enabled==1);
}

void test_joints_and_poses_are_copied(){
    Rig rig;
    rig.step(5);
    const gx_diag::Hand& left=rig.frame().hands[0];
    CHECK(left.located&&left.featuresValid&&left.sampleProblem==SAMPLE_OK);
    const HandSample expected=make_hand(0,rig.position[0],Quat(),rig.shape[0]);
    bool same=true;
    for(unsigned j=0;j<gx_diag::kJointCount;++j){
        const gx_diag::Joint& joint=left.joints[j];
        if(joint.flags!=(gx_diag::JOINT_VALID|gx_diag::JOINT_TRACKED|gx_diag::JOINT_FINITE))same=false;
        if(std::abs(joint.position[0]-float(expected.joints[j].position.x))>1e-5f)same=false;
        if(std::abs(joint.position[2]-float(expected.joints[j].position.z))>1e-5f)same=false;
    }
    CHECK(same);
    CHECK(left.grip.valid&&left.aim.valid);
    CHECK(!left.deliveredGrip.valid);
    CHECK(left.source==SOURCE_HANDS&&left.phase==TRACKED);
}

void test_inferred_and_invalid_joints_are_marked(){
    Rig rig;
    rig.step(3);
    HandSample sample=make_hand(1,rig.position[1],Quat(),open_hand());
    sample.joints[RING_TIP].tracked=false;
    sample.joints[LITTLE_TIP].position.x=std::numeric_limits<double>::quiet_NaN();
    rig.useOverride[1]=true;rig.override[1]=sample;
    rig.step(1);
    const gx_diag::Hand& right=rig.frame().hands[1];
    CHECK(right.located&&!right.featuresValid);
    CHECK(right.sampleProblem==SAMPLE_NOT_FINITE&&right.problemJoint==LITTLE_TIP);
    CHECK(right.joints[RING_TIP].flags==(gx_diag::JOINT_VALID|gx_diag::JOINT_FINITE));
    CHECK(!(right.joints[LITTLE_TIP].flags&gx_diag::JOINT_FINITE));
    CHECK(right.joints[LITTLE_TIP].position[0]==0.f);
    CHECK(!right.grip.valid);
}

void test_gesture_measurements_and_outputs(){
    Rig rig;
    rig.step(5);
    rig.shape[1]=pinch(INDEX);
    rig.shape[0]=fist();
    rig.step(10);
    const gx_diag::Hand& right=rig.frame().hands[1];
    const gx_diag::Hand& left=rig.frame().hands[0];
    CHECK(right.pinchFinger==INDEX&&right.fingerBlock[INDEX]==PINCH_ACTIVE);
    CHECK(right.pinch[INDEX]<.01f&&right.pinchTracked==15u);
    CHECK(right.gesture.trigger>=.7f&&right.merged.trigger>=.7f);
    CHECK(left.gripOn&&left.gripValue>.9f&&left.gesture.grip==1.f&&left.merged.grip==1.f);
    CHECK(rig.frame().overrideMask==3);
    CHECK(rig.frame().status==gx_diag::STATUS_WORKING);
}

void test_rates_are_measured(){
    Rig rig;
    rig.step(200);
    CHECK(std::abs(rig.frame().frameHz-90)<2);
    CHECK(std::abs(rig.frame().hands[0].trackingHz-90)<2);
    rig.tracked[0]=false;
    rig.step(200);
    CHECK(rig.frame().hands[0].trackingHz<1);
    CHECK(rig.frame().hands[1].trackingHz>88);
}

void test_status_for_each_pipeline_state(){
    Rig rig;
    rig.step(3);
    CHECK(rig.frame().status==gx_diag::STATUS_HANDS_IDLE);
    rig.tracked[0]=rig.tracked[1]=false;
    rig.step(60);
    CHECK(rig.frame().status==gx_diag::STATUS_NO_HANDS);
    rig.tracked[1]=true;
    HandSample broken=make_hand(1,rig.position[1],Quat(),open_hand());
    broken.joints[INDEX_TIP].valid=false;
    rig.useOverride[1]=true;rig.override[1]=broken;
    rig.step(2);
    CHECK(rig.frame().status==gx_diag::STATUS_HANDS_INVALID);
    rig.useOverride[1]=false;
    rig.tracked[1]=false;rig.controller[1]=true;
    rig.step(60);
    CHECK(rig.frame().status==gx_diag::STATUS_CONTROLLERS_ACTIVE);
    rig.live=false;
    rig.step(2);
    CHECK(rig.frame().status==gx_diag::STATUS_SESSION_NOT_FOCUSED);
    gx_diag::Frame f=rig.frame();
    f.trackerStatus=TRACKER_NO_EXTENSION;CHECK(gx_diag::diagnose(f)==gx_diag::STATUS_EXTENSION_UNAVAILABLE);
    f.trackerStatus=TRACKER_NO_SYSTEM_SUPPORT;CHECK(gx_diag::diagnose(f)==gx_diag::STATUS_SYSTEM_UNSUPPORTED);
    f.trackerStatus=TRACKER_CREATE_FAILED;CHECK(gx_diag::diagnose(f)==gx_diag::STATUS_TRACKER_FAILED);
    f.trackerStatus=TRACKER_ENTRY_POINTS;CHECK(gx_diag::diagnose(f)==gx_diag::STATUS_TRACKER_FAILED);
    f.trackerStatus=TRACKER_NOT_STARTED;CHECK(gx_diag::diagnose(f)==gx_diag::STATUS_NOT_STARTED);
    f.thresholds.enabled=0;CHECK(gx_diag::diagnose(f)==gx_diag::STATUS_DISABLED);
}

void test_gestures_that_do_not_reach_the_game(){
    Rig rig;
    rig.step(5);
    rig.shape[1]=pinch(INDEX);
    rig.step(10);
    gx_diag::Frame f=rig.frame();
    CHECK(gx_diag::diagnose(f)==gx_diag::STATUS_WORKING);
    f.hands[1].merged.trigger=0;
    CHECK(gx_diag::diagnose(f)==gx_diag::STATUS_GESTURES_BLOCKED);
    f=rig.frame();
    f.hands[1].source=SOURCE_CONTROLLER;
    CHECK(gx_diag::diagnose(f)==gx_diag::STATUS_GESTURES_BLOCKED);
}

void test_status_changes_are_logged_once(){
    Rig rig(LOG_INFO);
    rig.step(3);
    CHECK(rig.has("PIPELINE_STATUS state=hands_tracked_no_gesture"));
    for(int cycle=0;cycle<10;++cycle){
        rig.shape[1]=pinch(INDEX);rig.step(10);
        rig.shape[1]=open_hand();rig.step(10);
    }
    CHECK(rig.count("PIPELINE_STATUS")==1);
    rig.tracked[0]=rig.tracked[1]=false;
    rig.step(60);
    CHECK(rig.has("PIPELINE_STATUS state=no_hands_visible \"Hand tracking is supported but no hands are visible\""));
    Rig verbose(LOG_DEBUG);
    verbose.step(3);
    verbose.shape[1]=pinch(INDEX);verbose.step(10);
    CHECK(verbose.has("DEBUG [-] PIPELINE_STATUS state=working"));
    CHECK(verbose.has("SUMMARY state="));
}

void test_events_fill_a_ring(){
    Rig rig(LOG_INFO);
    rig.step(3);
    const uint64_t first=rig.frame().eventSerial;
    CHECK(first>=2);
    for(int k=0;k<40;++k)rig.recorder.push_event(LOG_INFO,k%2,"EVENT_"+std::to_string(k)+std::string(200,'x'));
    rig.step(1);
    const gx_diag::Frame& f=rig.frame();
    CHECK(f.eventSerial>=first+40);
    unsigned found=0;
    bool terminated=true;
    for(const auto& e:f.events){
        if(e.serial>f.eventSerial-gx_diag::kEventSlots)++found;
        if(std::strlen(e.text)>=gx_diag::kEventText)terminated=false;
    }
    CHECK(found==gx_diag::kEventSlots&&terminated);
    const gx_diag::Event& last=f.events[(f.eventSerial-1)%gx_diag::kEventSlots];
    CHECK(last.serial==f.eventSerial);
}

void test_capture_cost_is_small(){
    Rig rig;
    rig.step(10);
    const auto start=std::chrono::steady_clock::now();
    const int frames=2000;
    for(int k=0;k<frames;++k)rig.recorder.capture(rig.pipeline,rig.runtime,nullptr,gx_diag::SOURCE_SIMULATION,true,rig.delivered,rig.seconds+k*kStep);
    const double micros=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()/frames;
    std::printf("INFO capture_us=%.2f frame_bytes=%zu\n",micros,sizeof(gx_diag::Frame));
    CHECK(micros<200);
    CHECK(sizeof(gx_diag::Frame)<16384);
}

}

int main(){
    test_frame_header_and_runtime();
    test_joints_and_poses_are_copied();
    test_inferred_and_invalid_joints_are_marked();
    test_gesture_measurements_and_outputs();
    test_rates_are_measured();
    test_status_for_each_pipeline_state();
    test_gestures_that_do_not_reach_the_game();
    test_status_changes_are_logged_once();
    test_events_fill_a_ring();
    test_capture_cost_is_small();
    std::printf("%d checks, %d failures\n",checks,failures);
    return failures?1:0;
}
