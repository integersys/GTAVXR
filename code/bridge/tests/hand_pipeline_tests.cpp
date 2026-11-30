#include "../hand_synthetic.h"
#include "../hand_pipeline.h"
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

const Vec3 kLeftRest=vec(-.20,1.10,-.35);
const Vec3 kRightRest=vec(.20,1.10,-.35);
const double kStep=1.0/90;

struct Recorded {
    LogLevel level;
    std::string line;
};

struct Rig {
    HandPipeline pipeline;
    EventLog log;
    std::vector<Recorded> lines;
    Settings settings;
    double seconds=10;
    bool tracked[2]={true,true};
    bool controller[2]={false,false};
    bool dataSource=false;
    HandShape shape[2];
    Vec3 position[2]={kLeftRest,kRightRest};
    Quat rotation[2];
    HandSample override[2];
    bool useOverride[2]={false,false};
    GxInput output{};

    explicit Rig(LogLevel level=LOG_DEBUG){
        log.set_sink([this](LogLevel l,const std::string& line){lines.push_back({l,line});});
        pipeline.set_log(log);
        settings.enabled=true;
        settings.logLevel=level;
        pipeline.set_settings(settings,seconds);
    }

    void step(unsigned frames=1){
        for(unsigned k=0;k<frames;++k){
            FrameInput in;
            in.seconds=seconds;
            in.live=true;
            in.dataSource=dataSource;
            GxInput io{};
            io.size=sizeof(io);io.version=1;
            io.head.y=1.6;io.head.qw=1;io.head_valid=1;
            for(unsigned h=0;h<2;++h){
                if(controller[h]){io.active_hands|=1u<<h;io.trigger[h]=.25f;}
                if(!tracked[h])continue;
                in.samples[h]=useOverride[h]?override[h]:make_hand(h,position[h],rotation[h],shape[h]);
                in.located[h]=true;
            }
            pipeline.process(io,in);
            output=io;
            seconds+=kStep;
        }
    }

    size_t count(const std::string& text)const{
        size_t n=0;
        for(const auto& l:lines)if(l.line.find(text)!=std::string::npos)++n;
        return n;
    }

    bool has(const std::string& text)const{return count(text)>0;}
    const GestureInspection& inspect(unsigned h)const{return pipeline.hand(h).inspection;}
};

void test_sample_problems_name_the_cause(){
    HandSample good=make_hand(0,kLeftRest,Quat(),open_hand());
    unsigned joint=99;
    CHECK(sample_problem(good,&joint)==SAMPLE_OK&&joint==0);
    HandSample inactive=good;inactive.active=false;
    CHECK(sample_problem(inactive)==SAMPLE_INACTIVE);
    HandSample invalid=good;invalid.joints[INDEX_TIP].valid=false;
    CHECK(sample_problem(invalid,&joint)==SAMPLE_JOINT_INVALID&&joint==INDEX_TIP);
    HandSample nan=good;nan.joints[RING_DISTAL].position.x=std::numeric_limits<double>::quiet_NaN();
    CHECK(sample_problem(nan,&joint)==SAMPLE_NOT_FINITE&&joint==RING_DISTAL);
    HandSample rotation=good;rotation.joints[PALM].orientation=quat(0,0,0,2);
    CHECK(sample_problem(rotation)==SAMPLE_BAD_ROTATION);
    HandSample untracked=good;untracked.joints[PALM].tracked=false;untracked.joints[WRIST].tracked=false;
    CHECK(sample_problem(untracked)==SAMPLE_UNTRACKED);
    HandSample wrist=good;wrist.joints[WRIST].position=wrist.joints[PALM].position+vec(0,.5,0);
    CHECK(sample_problem(wrist)==SAMPLE_PALM_WRIST);
    HandSample thumb=good;thumb.joints[THUMB_TIP].position=thumb.joints[THUMB_DISTAL].position+vec(.3,0,0);
    CHECK(sample_problem(thumb,&joint)==SAMPLE_THUMB_BONE&&joint==THUMB_DISTAL);
    HandSample finger=good;finger.joints[LITTLE_TIP].position=finger.joints[LITTLE_DISTAL].position+vec(0,.3,0);
    CHECK(sample_problem(finger,&joint)==SAMPLE_FINGER_BONE&&joint==LITTLE_DISTAL);
    CHECK(std::string(sample_problem_name(SAMPLE_FINGER_BONE))=="finger_bone_length");
}

void test_open_hands_inspect_as_far(){
    Rig rig;
    rig.step(10);
    const GestureInspection& g=rig.inspect(0);
    CHECK(g.phase==TRACKED);
    for(int f=INDEX;f<=LITTLE;++f)CHECK(g.fingerBlock[f]==PINCH_FAR);
    CHECK(!g.gripOn&&g.gripValue<.1&&g.pinchFinger==-1);
    CHECK(g.lastValidAge>=0&&g.lastValidAge<.02);
}

void test_active_pinch_and_other_fingers(){
    Rig rig;
    rig.step(5);
    rig.shape[1]=pinch(INDEX);
    rig.step(10);
    const GestureInspection& g=rig.inspect(1);
    CHECK(g.pinchFinger==INDEX&&g.fingerBlock[INDEX]==PINCH_ACTIVE);
    CHECK(g.fingerBlock[LITTLE]==PINCH_FAR);
    CHECK(g.pinchStrength>=.7);
    CHECK(rig.output.trigger[1]>=.7f);
    CHECK(rig.pipeline.hand(1).source==SOURCE_HANDS);
}

void test_rejected_pinch_names_grip(){
    Rig rig;
    rig.step(5);
    rig.shape[1]=fist();
    rig.step(10);
    CHECK(rig.inspect(1).gripOn);
    HandShape squeeze=fist();squeeze.pinchFinger=MIDDLE;squeeze.curl[MIDDLE]=.7;
    rig.shape[1]=squeeze;
    rig.step(3);
    const GestureInspection& g=rig.inspect(1);
    CHECK(g.pinchFinger==-1);
    CHECK(g.fingerBlock[MIDDLE]==PINCH_GRIP_HELD);
    CHECK(rig.has("[R] PINCH_REJECTED finger=middle reason=grip_held"));
}

void test_pinch_held_at_acquisition_waits_for_open_hand(){
    Rig rig;
    rig.shape[0]=pinch(RING);
    rig.step(10);
    const GestureInspection& g=rig.inspect(0);
    CHECK(g.blockedUntilOpen&&g.fingerBlock[RING]==PINCH_WAIT_OPEN);
    CHECK(rig.has("[L] PINCH_REJECTED finger=ring reason=wait_for_open_hand"));
    rig.shape[0]=open_hand();
    rig.step(3);
    CHECK(!rig.inspect(0).blockedUntilOpen);
}

void test_cooldown_is_reported(){
    Rig rig;
    rig.step(3);
    rig.shape[1]=pinch(RING);
    rig.step(6);
    rig.shape[1]=open_hand();
    rig.step(4);
    rig.shape[1]=pinch(RING);
    rig.step(1);
    const GestureInspection& g=rig.inspect(1);
    CHECK(g.cooldownRemaining>0&&g.fingerBlock[RING]==PINCH_COOLDOWN);
}

void test_tracking_events_are_logged(){
    Rig rig(LOG_DEBUG);
    rig.step(5);
    CHECK(rig.count("TRACKING_ACQUIRED")==2);
    CHECK(rig.has("[L] HAND_INPUT source=hands reason=no_controller"));
    rig.tracked[0]=false;
    rig.step(3);
    CHECK(rig.has("[L] TRACKING_GAP"));
    rig.tracked[0]=true;
    rig.step(2);
    CHECK(rig.has("[L] TRACKING_RECOVERED gap_ms="));
    rig.tracked[0]=false;
    rig.step(40);
    CHECK(rig.has("[L] TRACKING_LOST after_ms="));
    CHECK(rig.has("[L] INPUT_RELEASED reason=tracking_lost"));
    CHECK(rig.has("[L] RELEASE_FINISHED"));
    CHECK(rig.has("[L] HAND_INPUT source=none"));
    CHECK(rig.pipeline.forced_releases(0)==1);
    for(const auto& l:rig.lines)if(l.line.find("TRACKING_LOST")!=std::string::npos)CHECK(l.level==LOG_INFO);
}

void test_gesture_and_output_changes_are_logged_at_debug(){
    Rig rig(LOG_DEBUG);
    rig.step(5);
    rig.shape[1]=pinch(INDEX);
    rig.step(8);
    rig.shape[1]=open_hand();
    rig.step(8);
    CHECK(rig.has("[R] PINCH on finger=index distance_mm="));
    CHECK(rig.has("[R] PINCH off finger=index"));
    CHECK(rig.has("[R] VIRTUAL_INPUT buttons=none trigger=0.85")||rig.has("[R] VIRTUAL_INPUT buttons=none trigger=1.00")||
          rig.has("[R] VIRTUAL_INPUT buttons=none trigger=0.9"));
    rig.shape[1]=fist();
    rig.step(8);
    CHECK(rig.has("[R] GRIP on curl="));
    rig.shape[0]=pinch(RING);
    rig.step(8);
    CHECK(rig.has("[L] VIRTUAL_INPUT buttons=x"));
}

void test_info_level_stays_concise(){
    Rig quiet(LOG_INFO);
    Rig verbose(LOG_DEBUG);
    Rig trace(LOG_TRACE);
    Rig* rigs[3]={&quiet,&verbose,&trace};
    for(Rig* rig:rigs){
        rig->step(5);
        for(int cycle=0;cycle<20;++cycle){
            rig->shape[1]=pinch(INDEX);rig->step(10);
            rig->shape[1]=open_hand();rig->step(10);
            rig->shape[0]=fist();rig->step(10);
            rig->shape[0]=open_hand();rig->step(10);
        }
    }
    CHECK(quiet.lines.size()<=6);
    CHECK(verbose.lines.size()>80);
    CHECK(!quiet.has("PINCH")&&!quiet.has("FEATURES"));
    CHECK(!verbose.has("FEATURES"));
    const double seconds=20*40*kStep;
    const size_t traced=trace.count("FEATURES");
    CHECK(traced>0&&traced<=size_t(2*10*(seconds+1)));
}

void test_invalid_joints_warn_with_a_limit(){
    Rig rig(LOG_INFO);
    rig.step(5);
    HandSample broken=make_hand(1,kRightRest,Quat(),open_hand());
    broken.joints[MIDDLE_TIP].position.y=std::numeric_limits<double>::infinity();
    HandSample good=make_hand(1,kRightRest,Quat(),open_hand());
    for(int k=0;k<40;++k){
        rig.useOverride[1]=true;rig.override[1]=k%2?good:broken;
        rig.step(1);
    }
    const size_t warnings=rig.count("[R] JOINTS_INVALID reason=not_finite joint=15");
    CHECK(warnings==4);
    for(const auto& l:rig.lines)if(l.line.find("JOINTS_INVALID")!=std::string::npos)CHECK(l.level==LOG_WARNING);
    rig.seconds+=11;
    rig.override[1]=broken;rig.step(1);
    CHECK(rig.has("suppressed=16"));
    CHECK(rig.output.trigger[1]==0.f&&rig.output.buttons==0);
}

void test_controller_takeover_is_logged(){
    Rig rig(LOG_INFO);
    rig.step(5);
    rig.shape[1]=pinch(INDEX);
    rig.step(8);
    CHECK(rig.output.trigger[1]>=.7f);
    rig.controller[1]=true;
    rig.tracked[1]=false;
    rig.step(2);
    CHECK(rig.has("[R] CONTROLLER_TAKEOVER"));
    CHECK(rig.has("[R] HAND_INPUT source=controller reason=controller_active"));
    CHECK(rig.output.trigger[1]==.25f);
    CHECK(rig.pipeline.hand(1).source==SOURCE_CONTROLLER);
}

void test_optical_data_source_keeps_hands(){
    Rig rig(LOG_INFO);
    rig.dataSource=true;
    rig.controller[0]=true;
    rig.step(5);
    CHECK(rig.pipeline.hand(0).source==SOURCE_HANDS);
    CHECK(rig.has("[L] HAND_INPUT source=hands reason=optical_data_source"));
}

void test_disabling_logs_release(){
    Rig rig(LOG_INFO);
    rig.step(5);
    rig.shape[0]=fist();
    rig.step(8);
    Settings off=rig.settings;off.enabled=false;
    rig.pipeline.set_settings(off,rig.seconds);
    rig.step(2);
    CHECK(rig.has("HANDS_DISABLED"));
    CHECK(rig.has("[L] INPUT_RELEASED reason=disabled"));
    CHECK(rig.output.grip[0]==0.f);
}

void test_timing_is_recorded(){
    Rig rig(LOG_INFO);
    rig.step(200);
    const PipelineTiming& t=rig.pipeline.timings();
    CHECK(t.frames==200);
    CHECK(t.averageMicros>0&&t.averageMicros<2000);
    CHECK(t.maxMicros>=t.averageMicros*.5);
    std::printf("INFO pipeline average_us=%.2f max_us=%.2f\n",t.averageMicros,t.maxMicros);
}

}

int main(){
    test_sample_problems_name_the_cause();
    test_open_hands_inspect_as_far();
    test_active_pinch_and_other_fingers();
    test_rejected_pinch_names_grip();
    test_pinch_held_at_acquisition_waits_for_open_hand();
    test_cooldown_is_reported();
    test_tracking_events_are_logged();
    test_gesture_and_output_changes_are_logged_at_debug();
    test_info_level_stays_concise();
    test_invalid_joints_warn_with_a_limit();
    test_controller_takeover_is_logged();
    test_optical_data_source_keeps_hands();
    test_disabling_logs_release();
    test_timing_is_recorded();
    std::printf("%d checks, %d failures\n",checks,failures);
    return failures?1:0;
}
