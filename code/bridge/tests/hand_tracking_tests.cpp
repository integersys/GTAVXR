#include "../hand_synthetic.h"
#include "../hand_settings.h"
#include "../hand_filter.h"
#include "../hand_gestures.h"
#include "../hand_input.h"
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <functional>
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

bool near(double a,double b,double tolerance){return std::abs(a-b)<=tolerance;}
bool near(Vec3 a,Vec3 b,double tolerance){return length(a-b)<=tolerance;}

const Vec3 kHead=vec(0,1.6,0);
const Vec3 kLeftRest=vec(-.20,1.10,-.35);
const Vec3 kRightRest=vec(.20,1.10,-.35);
const double kStep=1.0/90;

Quat palm_down(){return Quat();}
Quat palm_toward_head(){return axis_angle(vec(1,0,0),-3.14159265358979323846/2);}

struct Pose {
    bool tracked=true;
    Vec3 position;
    Quat rotation;
    HandShape shape;
};

Pose rest(unsigned hand,HandShape shape=open_hand()){
    Pose p;p.position=hand?kRightRest:kLeftRest;p.shape=shape;
    return p;
}

Pose lost(){Pose p;p.tracked=false;return p;}

struct Simulation {
    GestureEngine engine;
    Settings settings;
    double seconds=10;
    bool inVehicle=false;
    bool inMenu=false;
    bool allowed[2]={true,true};

    Simulation(){settings.enabled=true;}

    HeadReference head()const{
        GxPose pose{};pose.x=kHead.x;pose.y=kHead.y;pose.z=kHead.z;pose.qw=1;
        return head_reference(pose,true);
    }

    void step(const Pose& left,const Pose& right){
        HandFeatures features[2];
        const Pose* poses[2]={&left,&right};
        for(unsigned h=0;h<2;++h){
            if(!poses[h]->tracked)continue;
            features[h]=extract_features(make_hand(h,poses[h]->position,poses[h]->rotation,poses[h]->shape));
        }
        Context c;c.seconds=seconds;c.head=head();c.inVehicle=inVehicle;c.inMenu=inMenu;
        engine.update(features,c,settings,allowed);
        seconds+=kStep;
    }

    void hold(const Pose& left,const Pose& right,double duration){
        const int frames=int(duration/kStep+.5);
        for(int i=0;i<frames;++i)step(left,right);
    }

    ControllerState left()const{return engine.state(0);}
    ControllerState right()const{return engine.state(1);}
};

void test_settings_defaults_and_parsing(){
    Settings s;
    CHECK(!s.enabled);
    const std::string text=
        "; comment\n[hand_tracking]\nenabled = 1\nsmoothing_percent=25\npinch_activate_mm = 18\npinch_release_mm=30\n"
        "grip_activate_percent=70\ngrip_release_percent=50\nleft_stick_axis = vertical\nstick_range_mm=90\n"
        "unknown_key=4\nsprint_distance_mm=abc\nbroken line\n";
    const ParseReport report=parse_settings(text,s);
    CHECK(s.enabled);
    CHECK(near(s.smoothing,.25,1e-9));
    CHECK(near(s.pinchActivateMeters,.018,1e-9));
    CHECK(near(s.pinchReleaseMeters,.030,1e-9));
    CHECK(near(s.gripActivate,.70,1e-9));
    CHECK(near(s.gripRelease,.50,1e-9));
    CHECK(s.leftStickVertical);
    CHECK(near(s.stickRangeMeters,.090,1e-9));
    CHECK(near(s.sprintDistanceMeters,Settings().sprintDistanceMeters,1e-12));
    CHECK(report.accepted==8);
    CHECK(report.rejected==3);
}

void test_settings_reject_out_of_range_and_inverted_thresholds(){
    Settings s;
    parse_settings("pinch_activate_mm=40\npinch_release_mm=30\ngrip_activate_percent=30\ngrip_release_percent=60\n"
                   "smoothing_percent=500\nenabled=maybe\n",s);
    CHECK(s.pinchReleaseMeters>s.pinchActivateMeters);
    CHECK(s.gripActivate>s.gripRelease);
    CHECK(near(s.smoothing,Settings().smoothing,1e-12));
    CHECK(!s.enabled);
    Settings crlf;
    parse_settings("enabled=1\r\nstick_deadzone_mm=20\r\n",crlf);
    CHECK(crlf.enabled);
    CHECK(near(crlf.stickDeadzoneMeters,.020,1e-9));
}

void test_settings_template_matches_defaults(){
    std::ifstream file(GTAVXR_HAND_SETTINGS_TEMPLATE);
    CHECK(file.good());
    std::stringstream text;text<<file.rdbuf();
    Settings parsed;
    const ParseReport report=parse_settings(text.str(),parsed);
    CHECK(report.rejected==0);
    CHECK(report.accepted==33);
    Settings expected;expected.enabled=true;
    CHECK(parsed.enabled);
    const double pairs[][2]={
        {parsed.smoothing,expected.smoothing},{parsed.pinchActivateMeters,expected.pinchActivateMeters},
        {parsed.pinchReleaseMeters,expected.pinchReleaseMeters},{parsed.pinchFullMeters,expected.pinchFullMeters},
        {parsed.pinchSeparationMeters,expected.pinchSeparationMeters},{parsed.pinchCooldownSeconds,expected.pinchCooldownSeconds},
        {parsed.gripActivate,expected.gripActivate},{parsed.gripRelease,expected.gripRelease},
        {parsed.indexPullFire,expected.indexPullFire},{parsed.indexPullArm,expected.indexPullArm},
        {parsed.stickDeadzoneMeters,expected.stickDeadzoneMeters},{parsed.stickRangeMeters,expected.stickRangeMeters},
        {parsed.sprintDistanceMeters,expected.sprintDistanceMeters},{parsed.clickTapSeconds,expected.clickTapSeconds},
        {parsed.clickHoldSeconds,expected.clickHoldSeconds},{parsed.clickPulseSeconds,expected.clickPulseSeconds},
        {parsed.dualClickWindowSeconds,expected.dualClickWindowSeconds},{parsed.dualClickHoldSeconds,expected.dualClickHoldSeconds},{parsed.menuHoldSeconds,expected.menuHoldSeconds},
        {parsed.palmFacing,expected.palmFacing},{parsed.trackingGraceSeconds,expected.trackingGraceSeconds},
        {parsed.releaseSeconds,expected.releaseSeconds},{parsed.debounceSeconds,expected.debounceSeconds},
        {parsed.posePitchDegrees,expected.posePitchDegrees},{parsed.poseForwardMeters,expected.poseForwardMeters},
        {parsed.logMaxKilobytes,expected.logMaxKilobytes}};
    for(const auto& p:pairs)CHECK(near(p[0],p[1],1e-9));
    CHECK(parsed.indexPullTrigger==expected.indexPullTrigger&&parsed.shoulderWheel==expected.shoulderWheel);
    CHECK(parsed.leftStickVertical==expected.leftStickVertical&&parsed.rightStickVertical==expected.rightStickVertical);
    CHECK(parsed.logLevel==expected.logLevel&&parsed.diagnostics==expected.diagnostics);
}

void test_curl_and_pinch_metrics(){
    const HandSample open=make_hand(1,kRightRest,palm_down(),open_hand());
    const HandSample closed=make_hand(1,kRightRest,palm_down(),fist());
    CHECK(usable(open));
    CHECK(usable(closed));
    for(int f=INDEX;f<=LITTLE;++f){
        CHECK(finger_curl(open,Finger(f))<.05);
        CHECK(finger_curl(closed,Finger(f))>.95);
    }
    const HandSample pinching=make_hand(1,kRightRest,palm_down(),pinch(INDEX));
    CHECK(thumb_tip_distance(pinching,INDEX)<.006);
    CHECK(thumb_tip_distance(open,INDEX)>.04);
}

void test_unusable_samples_are_rejected(){
    HandSample s=make_hand(0,kLeftRest,palm_down(),open_hand());
    s.joints[INDEX_TIP].position.x=std::numeric_limits<double>::quiet_NaN();
    CHECK(!usable(s));
    HandSample far=make_hand(0,kLeftRest,palm_down(),open_hand());
    far.joints[MIDDLE_TIP].position=far.joints[MIDDLE_TIP].position+vec(0,0,-1);
    CHECK(!usable(far));
    HandSample inactive=make_hand(0,kLeftRest,palm_down(),open_hand());
    inactive.active=false;
    CHECK(!usable(inactive));
    HandSample badRotation=make_hand(0,kLeftRest,palm_down(),open_hand());
    badRotation.joints[PALM].orientation=quat(0,0,0,2);
    CHECK(!usable(badRotation));
    CHECK(!extract_features(s).valid);
}

void test_grip_pose_follows_openxr_axes(){
    PoseOptions none;
    const HandSample right=make_hand(1,kRightRest,palm_down(),open_hand());
    const GxPose rg=grip_pose(right,1,none);
    const Quat rq=quat(rg.qx,rg.qy,rg.qz,rg.qw);
    CHECK(near(norm(rq),1,1e-9));
    CHECK(near(rotate(rq,vec(1,0,0)),vec(0,1,0),1e-9));
    const Vec3 rightTube=rotate(rq,vec(0,0,-1));
    const Vec3 rightThumb=right.joints[THUMB_PROXIMAL].position-right.joints[PALM].position;
    CHECK(dot(rightTube,rightThumb)>0);
    CHECK(rg.y<kRightRest.y);
    const HandSample left=make_hand(0,kLeftRest,palm_down(),open_hand());
    const GxPose lg=grip_pose(left,0,none);
    const Quat lq=quat(lg.qx,lg.qy,lg.qz,lg.qw);
    CHECK(near(rotate(lq,vec(1,0,0)),vec(0,-1,0),1e-9));
    const Vec3 leftTube=rotate(lq,vec(0,0,-1));
    const Vec3 leftThumb=left.joints[THUMB_PROXIMAL].position-left.joints[PALM].position;
    CHECK(dot(leftTube,leftThumb)>0);
    const Vec3 x=rotate(lq,vec(1,0,0)),y=rotate(lq,vec(0,1,0)),z=rotate(lq,vec(0,0,1));
    CHECK(near(dot(cross(x,y),z),1,1e-9));
}

void test_grip_pose_axes_for_facing_palms(){
    PoseOptions none;
    const Quat rightFacingLeft=axis_angle(vec(0,0,1),-3.14159265358979323846/2);
    const Quat leftFacingRight=axis_angle(vec(0,0,1),3.14159265358979323846/2);
    const GxPose r=grip_pose(make_hand(1,kRightRest,rightFacingLeft,open_hand()),1,none);
    const GxPose l=grip_pose(make_hand(0,kLeftRest,leftFacingRight,open_hand()),0,none);
    CHECK(near(rotate(quat(r.qx,r.qy,r.qz,r.qw),vec(1,0,0)),vec(1,0,0),1e-9));
    CHECK(near(rotate(quat(l.qx,l.qy,l.qz,l.qw),vec(1,0,0)),vec(1,0,0),1e-9));
}

void test_aim_pose_points_along_fingers(){
    PoseOptions none;
    const HandSample right=make_hand(1,kRightRest,palm_down(),open_hand());
    const GxPose aim=aim_pose(right,1,none);
    const Quat q=quat(aim.qx,aim.qy,aim.qz,aim.qw);
    CHECK(near(rotate(q,vec(0,0,-1)),vec(0,0,-1),1e-9));
    PoseOptions pitched;pitched.pitchDegrees=30;
    const GxPose tilted=aim_pose(right,1,pitched);
    const Vec3 forward=rotate(quat(tilted.qx,tilted.qy,tilted.qz,tilted.qw),vec(0,0,-1));
    CHECK(near(std::acos(dot(forward,vec(0,0,-1))),30*3.14159265358979323846/180,1e-6));
}

void test_neutral_open_hands_produce_no_input(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.5);
    for(unsigned h=0;h<2;++h){
        const ControllerState s=sim.engine.state(h);
        CHECK(s.active);
        CHECK(s.trigger==0&&s.grip==0);
        CHECK(s.stick[0]==0&&s.stick[1]==0);
        CHECK(!s.primary&&!s.secondary&&!s.click&&!s.menu&&!s.sprint);
    }
}

void test_grip_hysteresis_and_debounce(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.2);
    HandShape half;half.curl[MIDDLE]=half.curl[RING]=half.curl[LITTLE]=.5;
    sim.hold(rest(0),rest(1,half),.3);
    CHECK(sim.right().grip==0);
    sim.step(rest(0),rest(1,fist()));
    CHECK(sim.right().grip==0);
    sim.step(rest(0),rest(1));
    sim.hold(rest(0),rest(1),.1);
    CHECK(sim.right().grip==0);
    sim.hold(rest(0),rest(1,fist()),.1);
    CHECK(sim.right().grip==1);
    sim.hold(rest(0),rest(1,half),.3);
    CHECK(sim.right().grip==1);
    HandShape relaxed;relaxed.curl[MIDDLE]=relaxed.curl[RING]=relaxed.curl[LITTLE]=.3;
    sim.hold(rest(0),rest(1,relaxed),.1);
    CHECK(sim.right().grip==0);
}

void test_index_pinch_drives_trigger(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,pinch(INDEX)),.1);
    CHECK(sim.right().trigger>=.7f);
    CHECK(sim.right().trigger<=1.f);
    CHECK(sim.right().grip==0);
    CHECK(!sim.right().primary&&!sim.right().secondary&&!sim.right().click);
    sim.hold(rest(0),rest(1),.1);
    CHECK(sim.right().trigger==0);
}

void test_fist_does_not_pull_trigger_but_finger_gun_does(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,fist()),.3);
    CHECK(sim.right().grip==1);
    CHECK(sim.right().trigger==0);
    sim.hold(rest(0),rest(1),.2);
    sim.hold(rest(0),rest(1,finger_gun()),.2);
    CHECK(sim.right().grip==1);
    CHECK(sim.right().trigger==0);
    sim.hold(rest(0),rest(1,fist()),.1);
    CHECK(sim.right().trigger==1);
    sim.hold(rest(0),rest(1,finger_gun()),.1);
    CHECK(sim.right().trigger==0);
    sim.settings.indexPullTrigger=false;
    sim.hold(rest(0),rest(1,fist()),.1);
    CHECK(sim.right().trigger==0);
}

void test_pinch_while_holding_wheel_gives_throttle(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,finger_gun()),.2);
    CHECK(sim.right().grip==1);
    HandShape wheelThrottle=pinch(INDEX);
    wheelThrottle.curl[MIDDLE]=wheelThrottle.curl[RING]=wheelThrottle.curl[LITTLE]=1;
    sim.hold(rest(0),rest(1,wheelThrottle),.2);
    CHECK(sim.right().grip==1);
    CHECK(sim.right().trigger>=.7f);
}

void test_ring_and_little_pinches_map_to_face_buttons(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0,pinch(RING)),rest(1,pinch(LITTLE)),.1);
    CHECK(sim.left().primary&&!sim.left().secondary);
    CHECK(sim.right().secondary&&!sim.right().primary);
    CHECK(sim.left().grip==0&&sim.right().grip==0);
    CHECK(sim.left().trigger==0&&sim.right().trigger==0);
    sim.hold(rest(0),rest(1),.1);
    CHECK(!sim.left().primary&&!sim.right().secondary);
}

void test_ambiguous_pinch_is_ignored(){
    Simulation sim;
    sim.settings.pinchSeparationMeters=.05;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,pinch(MIDDLE)),.2);
    const ControllerState s=sim.right();
    CHECK(!s.click&&s.stick[0]==0&&s.stick[1]==0);
}

void test_middle_pinch_drag_moves_stick_in_head_frame(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    Pose left=rest(0,pinch(MIDDLE));
    sim.hold(left,rest(1),.1);
    CHECK(sim.left().stick[1]==0);
    for(int i=1;i<=10;++i){left.position=kLeftRest+vec(0,0,-.006*i);sim.step(left,rest(1));}
    CHECK(sim.left().stick[1]>.5f);
    CHECK(std::abs(sim.left().stick[0])<.05f);
    left.position=kLeftRest+vec(.06,0,0);
    sim.step(left,rest(1));
    CHECK(sim.left().stick[0]>.5f);
    CHECK(std::abs(sim.left().stick[1])<.05f);
    sim.hold(rest(0),rest(1),.2);
    CHECK(sim.left().stick[0]==0&&sim.left().stick[1]==0);
    CHECK(!sim.left().click);
}

void test_right_stick_uses_vertical_axis_by_default(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    Pose right=rest(1,pinch(MIDDLE));
    sim.hold(rest(0),right,.1);
    right.position=kRightRest+vec(0,.06,0);
    sim.step(rest(0),right);
    CHECK(sim.right().stick[1]>.5f);
    right.position=kRightRest+vec(0,0,-.06);
    sim.step(rest(0),right);
    CHECK(sim.right().stick[1]==0);
}

void test_stick_deadzone_and_full_range(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    Pose left=rest(0,pinch(MIDDLE));
    sim.hold(left,rest(1),.05);
    left.position=kLeftRest+vec(0,0,-.010);
    sim.step(left,rest(1));
    CHECK(sim.left().stick[1]==0);
    left.position=kLeftRest+vec(0,0,-.10);
    sim.step(left,rest(1));
    CHECK(near(sim.left().stick[1],1,1e-6));
}

void test_short_middle_pinch_is_a_click_pulse(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,pinch(MIDDLE)),.12);
    CHECK(!sim.right().click);
    sim.step(rest(0),rest(1));
    sim.step(rest(0),rest(1));
    sim.step(rest(0),rest(1));
    sim.step(rest(0),rest(1));
    CHECK(sim.right().click);
    sim.hold(rest(0),rest(1),.15);
    CHECK(!sim.right().click);
}

void test_long_still_middle_pinch_holds_click(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0,pinch(MIDDLE)),rest(1),.4);
    CHECK(!sim.left().click);
    sim.hold(rest(0,pinch(MIDDLE)),rest(1),.4);
    CHECK(sim.left().click);
    CHECK(sim.left().stick[0]==0&&sim.left().stick[1]==0);
    sim.hold(rest(0),rest(1),.2);
    CHECK(!sim.left().click);
}

void test_dragged_pinch_never_clicks(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    Pose left=rest(0,pinch(MIDDLE));
    sim.step(left,rest(1));
    sim.step(left,rest(1));
    sim.step(left,rest(1));
    sim.step(left,rest(1));
    left.position=kLeftRest+vec(0,0,-.05);
    sim.step(left,rest(1));
    sim.hold(rest(0),rest(1),.05);
    bool clicked=false;
    for(int i=0;i<20;++i){sim.step(rest(0),rest(1));clicked|=sim.left().click;}
    CHECK(!clicked);
}

void test_both_middle_pinches_press_both_clicks(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0,pinch(MIDDLE)),rest(1),.05);
    sim.hold(rest(0,pinch(MIDDLE)),rest(1,pinch(MIDDLE)),.2);
    CHECK(!sim.engine.dual());
    CHECK(!sim.left().click&&!sim.right().click);
    sim.hold(rest(0,pinch(MIDDLE)),rest(1,pinch(MIDDLE)),.2);
    CHECK(sim.engine.dual());
    CHECK(sim.left().click&&sim.right().click);
    GxInput input{};input.size=sizeof(input);input.version=1;
    ControllerState states[2]={sim.left(),sim.right()};
    merge(input,states,3);
    CHECK((input.buttons&GX_LCLICK)&&(input.buttons&GX_RCLICK));
    CHECK(input.reserved&GX_INPUT_BOTH_CLICKS);
    Pose right=rest(1,pinch(MIDDLE));
    right.position=kRightRest+vec(.06,0,0);
    sim.step(rest(0,pinch(MIDDLE)),right);
    CHECK(sim.right().stick[0]>.5f);
    CHECK(sim.left().stick[0]==0&&sim.left().stick[1]==0);
    sim.hold(rest(0),rest(1),.05);
    bool clicked=false;
    for(int i=0;i<20;++i){sim.step(rest(0),rest(1));clicked|=sim.left().click||sim.right().click;}
    CHECK(!clicked);
    CHECK(!sim.engine.dual());
}

void test_walking_and_turning_together_is_not_a_chord(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    Pose left=rest(0,pinch(MIDDLE));
    sim.hold(left,rest(1),.1);
    Pose right=rest(1,pinch(MIDDLE));
    sim.hold(left,right,.1);
    left.position=kLeftRest+vec(0,0,-.07);
    right.position=kRightRest+vec(.05,0,0);
    bool clicked=false;
    for(int i=0;i<60;++i){sim.step(left,right);clicked|=sim.left().click||sim.right().click;}
    CHECK(!clicked);
    CHECK(!sim.engine.dual());
    CHECK(sim.left().stick[1]>.5f);
    CHECK(sim.right().stick[0]>.3f);
}

void test_click_availability_reports_hand_presence(){
    ControllerState neutral[2];neutral[0].active=neutral[1].active=true;
    GxInput both{};both.size=sizeof(both);both.version=1;
    merge(both,neutral,3);
    CHECK(both.reserved&GX_INPUT_BOTH_CLICKS);
    CHECK(!(both.buttons&(GX_LCLICK|GX_RCLICK)));
    ControllerState oneLost[2];oneLost[0].active=true;
    GxInput lostInput{};lostInput.size=sizeof(lostInput);lostInput.version=1;lostInput.reserved=GX_INPUT_BOTH_CLICKS;
    merge(lostInput,oneLost,3);
    CHECK(!(lostInput.reserved&GX_INPUT_BOTH_CLICKS));
    GxInput mixed{};mixed.size=sizeof(mixed);mixed.version=1;mixed.active_hands=2;
    merge(mixed,neutral,1);
    CHECK(!(mixed.reserved&GX_INPUT_BOTH_CLICKS));
    GxInput steam{};steam.size=sizeof(steam);steam.version=1;steam.reserved=GX_INPUT_STEAMVR;
    merge(steam,neutral,3);
    CHECK(steam.reserved&GX_INPUT_STEAMVR);
}

void test_disabling_index_pull_releases_trigger(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,finger_gun()),.2);
    sim.hold(rest(0),rest(1,fist()),.1);
    CHECK(sim.right().trigger==1);
    sim.settings.indexPullTrigger=false;
    sim.step(rest(0),rest(1,fist()));
    CHECK(sim.right().trigger==0);
}

void test_filter_repeats_same_frame_result(){
    PoseFilter filter;
    const FilterTuning tuning=tuning_for(.4);
    GxPose a{};a.qw=1;a.x=0;
    filter.apply(a,1,tuning);
    GxPose b{};b.qw=1;b.x=.01;
    const GxPose first=filter.apply(b,1+kStep,tuning);
    GxPose c{};c.qw=1;c.x=.02;
    const GxPose repeat=filter.apply(c,1+kStep,tuning);
    CHECK(first.x==repeat.x);
    CHECK(first.x<.01);
}

void test_staggered_middle_pinches_stay_separate(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0,pinch(MIDDLE)),rest(1),.4);
    sim.hold(rest(0,pinch(MIDDLE)),rest(1,pinch(MIDDLE)),.1);
    CHECK(!sim.engine.dual());
}

void test_left_palm_pinch_opens_menu_without_trigger(){
    Simulation sim;
    Pose menu=rest(0);menu.position=vec(-.2,1.3,-.35);menu.rotation=palm_toward_head();
    sim.hold(menu,rest(1),.2);
    menu.shape=pinch(INDEX);
    sim.hold(menu,rest(1),.1);
    CHECK(!sim.left().menu);
    CHECK(sim.left().trigger==0);
    sim.hold(menu,rest(1),.25);
    CHECK(sim.left().menu);
    CHECK(sim.left().trigger==0);
    menu.shape=open_hand();
    sim.hold(menu,rest(1),.1);
    CHECK(!sim.left().menu);
}

void test_short_palm_pinch_does_not_open_menu(){
    Simulation sim;
    Pose menu=rest(0);menu.position=vec(-.2,1.3,-.35);menu.rotation=palm_toward_head();
    sim.hold(menu,rest(1),.2);
    menu.shape=pinch(INDEX);
    bool opened=false;
    for(int i=0;i<10;++i){sim.step(menu,rest(1));opened|=sim.left().menu;}
    menu.shape=open_hand();
    for(int i=0;i<30;++i){sim.step(menu,rest(1));opened|=sim.left().menu;}
    CHECK(!opened);
}

void test_right_palm_pinch_is_reserved_for_the_system(){
    Simulation sim;
    Pose system=rest(1);system.position=vec(.2,1.3,-.35);system.rotation=palm_toward_head();
    sim.hold(rest(0),system,.2);
    system.shape=pinch(INDEX);
    sim.hold(rest(0),system,.5);
    CHECK(sim.right().trigger==0);
    CHECK(!sim.right().menu);
}

void test_shoulder_grab_routes_drag_to_stick_and_index_to_click(){
    Simulation sim;
    Pose shoulder=rest(1);shoulder.position=kHead+vec(.18,-.15,.05);
    sim.hold(rest(0),shoulder,.2);
    shoulder.shape=finger_gun();
    sim.hold(rest(0),shoulder,.1);
    CHECK(sim.right().grip==1);
    shoulder.position=shoulder.position+vec(0,.06,0);
    sim.step(rest(0),shoulder);
    CHECK(sim.right().stick[1]>.5f);
    shoulder.shape=fist();
    bool clicked=false;
    for(int i=0;i<5;++i){sim.step(rest(0),shoulder);clicked|=sim.right().click;CHECK(sim.right().trigger==0);}
    CHECK(clicked);
    shoulder.shape=open_hand();
    sim.hold(rest(0),shoulder,.2);
    CHECK(sim.right().grip==0);
    CHECK(sim.right().stick[0]==0&&sim.right().stick[1]==0);
}

void test_grab_in_front_does_not_move_stick(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    Pose right=rest(1,fist());
    sim.hold(rest(0),right,.1);
    right.position=kRightRest+vec(.1,.1,-.1);
    sim.hold(rest(0),right,.1);
    CHECK(sim.right().grip==1);
    CHECK(sim.right().stick[0]==0&&sim.right().stick[1]==0);
}

void test_sprint_when_pushing_far_on_foot_only(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    Pose left=rest(0,pinch(MIDDLE));
    sim.hold(left,rest(1),.05);
    left.position=kLeftRest+vec(0,0,-.08);
    sim.step(left,rest(1));
    CHECK(!sim.left().sprint);
    left.position=kLeftRest+vec(0,0,-.13);
    sim.step(left,rest(1));
    CHECK(sim.left().sprint);
    GxInput input{};input.size=sizeof(input);input.version=1;
    ControllerState states[2]={sim.left(),sim.right()};
    merge(input,states,3);
    CHECK(input.buttons&GX_A);
    GxInput controllerRight{};controllerRight.size=sizeof(controllerRight);controllerRight.version=1;controllerRight.active_hands=2;
    merge(controllerRight,states,1);
    CHECK(!(controllerRight.buttons&GX_A));
    sim.inVehicle=true;
    sim.step(left,rest(1));
    CHECK(!sim.left().sprint);
    sim.inVehicle=false;
    sim.step(left,rest(1));
    CHECK(sim.left().sprint);
    sim.inMenu=true;
    sim.step(left,rest(1));
    CHECK(!sim.left().sprint);
}

void test_tracking_loss_holds_briefly_then_releases(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,fist()),.1);
    CHECK(sim.right().grip==1);
    sim.hold(rest(0),lost(),.05);
    CHECK(sim.engine.phase(1)==GRACE);
    CHECK(sim.right().grip==1);
    sim.hold(rest(0),lost(),.1);
    CHECK(sim.engine.phase(1)==RELEASING);
    CHECK(sim.right().active);
    CHECK(sim.right().grip==0&&sim.right().trigger==0);
    sim.hold(rest(0),lost(),.35);
    CHECK(sim.engine.phase(1)==LOST);
    CHECK(!sim.right().active);
}

void test_brief_tracking_gap_keeps_held_grip(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,fist()),.1);
    sim.hold(rest(0),lost(),.05);
    sim.hold(rest(0),rest(1,fist()),.05);
    CHECK(sim.engine.phase(1)==TRACKED);
    CHECK(sim.right().grip==1);
}

void test_recovery_requires_pinch_to_open_first(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,pinch(INDEX)),.1);
    CHECK(sim.right().trigger>0);
    sim.hold(rest(0),lost(),.6);
    CHECK(sim.engine.phase(1)==LOST);
    sim.hold(rest(0),rest(1,pinch(INDEX)),.2);
    CHECK(sim.right().active);
    CHECK(sim.right().trigger==0);
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,pinch(INDEX)),.1);
    CHECK(sim.right().trigger>0);
}

void test_tracking_loss_while_walking_stops_movement(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    Pose left=rest(0,pinch(MIDDLE));
    sim.hold(left,rest(1),.05);
    left.position=kLeftRest+vec(0,0,-.08);
    sim.step(left,rest(1));
    CHECK(sim.left().stick[1]>.5f);
    sim.hold(lost(),rest(1),.2);
    CHECK(sim.left().stick[0]==0&&sim.left().stick[1]==0);
    sim.hold(left,rest(1),.2);
    CHECK(sim.left().stick[0]==0&&sim.left().stick[1]==0);
}

void test_invalid_samples_never_produce_input(){
    Simulation sim;
    HandFeatures features[2];
    Context c;c.seconds=1;c.head=sim.head();
    HandSample broken=make_hand(1,kRightRest,palm_down(),pinch(INDEX));
    for(auto& j:broken.joints)j.position.y=std::numeric_limits<double>::infinity();
    features[1]=extract_features(broken);
    const bool allowed[2]={true,true};
    for(int i=0;i<100;++i){c.seconds+=kStep;sim.engine.update(features,c,sim.settings,allowed);}
    CHECK(!sim.engine.state(1).active);
    CHECK(sim.engine.state(1).trigger==0);
}

void test_disabling_releases_held_inputs(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,fist()),.1);
    CHECK(sim.right().grip==1);
    sim.allowed[0]=sim.allowed[1]=false;
    sim.step(rest(0),rest(1,fist()));
    CHECK(sim.engine.phase(1)==RELEASING);
    CHECK(sim.right().active&&sim.right().grip==0);
    sim.hold(rest(0),rest(1,fist()),.4);
    CHECK(sim.engine.phase(1)==LOST);
    CHECK(!sim.right().active);
    sim.allowed[0]=sim.allowed[1]=true;
    sim.hold(rest(0),rest(1,fist()),.1);
    CHECK(sim.right().grip==1);
}

void test_merge_preserves_controller_input(){
    GxInput controller{};controller.size=sizeof(controller);controller.version=1;
    controller.active_hands=3;controller.buttons=GX_A|GX_X|GX_LCLICK;
    controller.stick[0][1]=.5f;controller.trigger[1]=.25f;controller.grip[0]=.75f;controller.sequence=7;
    GxInput copy=controller;
    ControllerState states[2];states[0].active=states[1].active=true;states[1].trigger=1;
    merge(copy,states,0);
    CHECK(std::memcmp(&copy,&controller,sizeof(copy))==0);
    merge(copy,states,2);
    CHECK(copy.buttons==(GX_X|GX_LCLICK));
    CHECK(copy.stick[0][1]==.5f&&copy.grip[0]==.75f);
    CHECK(copy.trigger[1]==1.f&&copy.grip[1]==0);
    CHECK(copy.active_hands==3);
    CHECK(copy.sequence==7);
}

void test_merge_clears_hands_that_are_lost(){
    GxInput input{};input.size=sizeof(input);input.version=1;input.active_hands=1;input.buttons=GX_Y|GX_MENU;
    ControllerState states[2];
    merge(input,states,1);
    CHECK(input.active_hands==0);
    CHECK(input.buttons==0);
    ControllerState bad[2];bad[0].active=true;bad[0].trigger=std::numeric_limits<float>::quiet_NaN();bad[0].stick[0]=4;
    merge(input,bad,1);
    CHECK(input.trigger[0]==0&&input.stick[0][0]==1.f);
}

void test_filter_smooths_jitter_and_follows_motion(){
    PoseFilter filter;
    const FilterTuning tuning=tuning_for(.4);
    CHECK(tuning.enabled);
    double t=0;double worst=0;
    for(int i=0;i<200;++i){
        GxPose p{};p.qw=1;p.x=(i%2?.003:-.003);t+=kStep;
        const GxPose out=filter.apply(p,t,tuning);
        if(i>20)worst=std::max(worst,std::abs(out.x));
    }
    CHECK(worst<.0025);
    filter.reset();
    double lag=0;
    for(int i=0;i<90;++i){
        GxPose p{};p.qw=1;p.x=1.0*i*kStep;t+=kStep;
        const GxPose out=filter.apply(p,t,tuning);
        if(i==89)lag=p.x-out.x;
    }
    CHECK(lag>=0&&lag<.03);
    GxPose jump{};jump.qw=1;jump.x=5;t+=kStep;
    CHECK(filter.apply(jump,t,tuning).x==5);
    GxPose turned{};turned.qy=std::sin(.5);turned.qw=std::cos(.5);t+=kStep;
    const GxPose rotated=filter.apply(turned,t,tuning);
    CHECK(near(rotated.qx*rotated.qx+rotated.qy*rotated.qy+rotated.qz*rotated.qz+rotated.qw*rotated.qw,1,1e-9));
    const FilterTuning off=tuning_for(0);
    CHECK(!off.enabled);
    GxPose raw{};raw.x=.3;raw.qw=1;
    CHECK(filter.apply(raw,t+kStep,off).x==.3);
}

void test_fast_repeated_pinch_is_ignored_during_cooldown(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,pinch(INDEX)),.1);
    CHECK(sim.right().trigger>0);
    sim.hold(rest(0),rest(1),.045);
    CHECK(sim.right().trigger==0);
    sim.hold(rest(0),rest(1,pinch(INDEX)),.05);
    CHECK(sim.right().trigger==0);
    sim.hold(rest(0),rest(1,pinch(INDEX)),.1);
    CHECK(sim.right().trigger>0);
    Settings parsed;
    parse_settings("pinch_cooldown_ms=0\n",parsed);
    CHECK(parsed.pinchCooldownSeconds==0);
}

void test_double_tap_within_double_click_window_still_works(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    int pulses=0;bool previous=false;
    for(int tap=0;tap<2;++tap){
        for(int i=0;i<8;++i){sim.step(rest(0,pinch(MIDDLE)),rest(1));if(sim.left().click&&!previous)++pulses;previous=sim.left().click;}
        for(int i=0;i<10;++i){sim.step(rest(0),rest(1));if(sim.left().click&&!previous)++pulses;previous=sim.left().click;}
    }
    for(int i=0;i<20;++i){sim.step(rest(0),rest(1));if(sim.left().click&&!previous)++pulses;previous=sim.left().click;}
    CHECK(pulses==2);
}

void test_pinch_to_fist_cancels_without_click(){
    Simulation sim;
    sim.hold(rest(0),rest(1),.1);
    sim.hold(rest(0),rest(1,pinch(MIDDLE)),.05);
    HandShape closing=pinch(MIDDLE);
    closing.curl[MIDDLE]=closing.curl[RING]=closing.curl[LITTLE]=1;
    sim.hold(rest(0),rest(1,closing),.05);
    bool clicked=false;
    for(int i=0;i<20;++i){sim.step(rest(0),rest(1,fist()));clicked|=sim.right().click;}
    CHECK(!clicked);
    CHECK(sim.right().grip==1);
}

}

int main(){
    const std::vector<std::pair<const char*,std::function<void()>>> tests={
        {"settings_defaults_and_parsing",test_settings_defaults_and_parsing},
        {"settings_reject_out_of_range_and_inverted_thresholds",test_settings_reject_out_of_range_and_inverted_thresholds},
        {"settings_template_matches_defaults",test_settings_template_matches_defaults},
        {"curl_and_pinch_metrics",test_curl_and_pinch_metrics},
        {"unusable_samples_are_rejected",test_unusable_samples_are_rejected},
        {"grip_pose_follows_openxr_axes",test_grip_pose_follows_openxr_axes},
        {"grip_pose_axes_for_facing_palms",test_grip_pose_axes_for_facing_palms},
        {"aim_pose_points_along_fingers",test_aim_pose_points_along_fingers},
        {"neutral_open_hands_produce_no_input",test_neutral_open_hands_produce_no_input},
        {"grip_hysteresis_and_debounce",test_grip_hysteresis_and_debounce},
        {"index_pinch_drives_trigger",test_index_pinch_drives_trigger},
        {"fist_does_not_pull_trigger_but_finger_gun_does",test_fist_does_not_pull_trigger_but_finger_gun_does},
        {"pinch_while_holding_wheel_gives_throttle",test_pinch_while_holding_wheel_gives_throttle},
        {"ring_and_little_pinches_map_to_face_buttons",test_ring_and_little_pinches_map_to_face_buttons},
        {"ambiguous_pinch_is_ignored",test_ambiguous_pinch_is_ignored},
        {"middle_pinch_drag_moves_stick_in_head_frame",test_middle_pinch_drag_moves_stick_in_head_frame},
        {"right_stick_uses_vertical_axis_by_default",test_right_stick_uses_vertical_axis_by_default},
        {"stick_deadzone_and_full_range",test_stick_deadzone_and_full_range},
        {"short_middle_pinch_is_a_click_pulse",test_short_middle_pinch_is_a_click_pulse},
        {"long_still_middle_pinch_holds_click",test_long_still_middle_pinch_holds_click},
        {"dragged_pinch_never_clicks",test_dragged_pinch_never_clicks},
        {"both_middle_pinches_press_both_clicks",test_both_middle_pinches_press_both_clicks},
        {"staggered_middle_pinches_stay_separate",test_staggered_middle_pinches_stay_separate},
        {"walking_and_turning_together_is_not_a_chord",test_walking_and_turning_together_is_not_a_chord},
        {"click_availability_reports_hand_presence",test_click_availability_reports_hand_presence},
        {"disabling_index_pull_releases_trigger",test_disabling_index_pull_releases_trigger},
        {"filter_repeats_same_frame_result",test_filter_repeats_same_frame_result},
        {"left_palm_pinch_opens_menu_without_trigger",test_left_palm_pinch_opens_menu_without_trigger},
        {"short_palm_pinch_does_not_open_menu",test_short_palm_pinch_does_not_open_menu},
        {"right_palm_pinch_is_reserved_for_the_system",test_right_palm_pinch_is_reserved_for_the_system},
        {"shoulder_grab_routes_drag_to_stick_and_index_to_click",test_shoulder_grab_routes_drag_to_stick_and_index_to_click},
        {"grab_in_front_does_not_move_stick",test_grab_in_front_does_not_move_stick},
        {"sprint_when_pushing_far_on_foot_only",test_sprint_when_pushing_far_on_foot_only},
        {"tracking_loss_holds_briefly_then_releases",test_tracking_loss_holds_briefly_then_releases},
        {"brief_tracking_gap_keeps_held_grip",test_brief_tracking_gap_keeps_held_grip},
        {"recovery_requires_pinch_to_open_first",test_recovery_requires_pinch_to_open_first},
        {"tracking_loss_while_walking_stops_movement",test_tracking_loss_while_walking_stops_movement},
        {"invalid_samples_never_produce_input",test_invalid_samples_never_produce_input},
        {"disabling_releases_held_inputs",test_disabling_releases_held_inputs},
        {"merge_preserves_controller_input",test_merge_preserves_controller_input},
        {"merge_clears_hands_that_are_lost",test_merge_clears_hands_that_are_lost},
        {"filter_smooths_jitter_and_follows_motion",test_filter_smooths_jitter_and_follows_motion},
        {"pinch_to_fist_cancels_without_click",test_pinch_to_fist_cancels_without_click},
        {"fast_repeated_pinch_is_ignored_during_cooldown",test_fast_repeated_pinch_is_ignored_during_cooldown},
        {"double_tap_within_double_click_window_still_works",test_double_tap_within_double_click_window_still_works},
    };
    for(const auto& t:tests){
        const int before=failures;
        t.second();
        std::printf("%s %s\n",failures==before?"PASS":"FAIL",t.first);
    }
    std::printf("%d checks, %d failures\n",checks,failures);
    return failures?1:0;
}
