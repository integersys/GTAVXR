#include "../simulator.h"
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

using namespace gx_viewer;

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

struct Run {
    std::unique_ptr<Simulator> sim=std::make_unique<Simulator>();
    std::vector<std::string> lines;
    double started=0;

    explicit Run(const char* name){
        sim->set_log_sink([this](gx_hands::LogLevel,const std::string& line){lines.push_back(line);});
        sim->advance(.3);
        CHECK(sim->start_sequence(name));
        started=sim->seconds();
    }

    void until(double t){
        while(sim->seconds()-started<t)sim->advance(1.0/90);
    }

    const gx_diag::Hand& left()const{return sim->frame().hands[0];}
    const gx_diag::Hand& right()const{return sim->frame().hands[1];}
    bool logged(const std::string& text)const{
        for(const auto& l:lines)if(l.find(text)!=std::string::npos)return true;
        return false;
    }
};

void test_every_sequence_has_cues_and_finishes(){
    Simulator sim;
    CHECK(sim.sequences().size()>=12);
    for(const auto& s:sim.sequences()){
        CHECK(!s.cues.empty()&&s.duration>0&&!s.description.empty());
        Run run(s.name.c_str());
        run.until(s.duration+.1);
        CHECK(run.sim->running()<0);
        CHECK(run.logged("SIM_SEQUENCE_DONE name=\""+s.name+"\""));
        run.until(s.duration+1.2);
        const GxInput& in=run.sim->game_input();
        CHECK(in.buttons==0&&in.trigger[0]==0&&in.trigger[1]==0&&in.grip[0]==0&&in.grip[1]==0);
    }
}

void test_walk_moves_left_stick_forward(){
    Run run("walk");
    run.until(1.9);
    CHECK(run.left().stickEngaged&&run.left().merged.stick[1]>.3f);
    CHECK(std::abs(run.left().merged.stick[0])<.1f);
    CHECK(!(run.left().merged.buttons&gx_diag::BUTTON_SPRINT));
    CHECK(run.sim->frame().status==gx_diag::STATUS_WORKING);
}

void test_sprint_presses_sprint(){
    Run run("sprint");
    run.until(2.0);
    CHECK(run.left().gesture.buttons&gx_diag::BUTTON_SPRINT);
    CHECK(run.sim->game_input().buttons&GX_A);
}

void test_turn_moves_right_stick_sideways(){
    Run run("turn");
    run.until(1.7);
    CHECK(run.right().merged.stick[0]>.3f);
}

void test_fire_pulls_trigger_three_times(){
    Run run("fire");
    int pulls=0;
    bool held=false;
    while(run.sim->seconds()-run.started<3.5){
        run.sim->advance(1.0/90);
        const bool now=run.right().merged.trigger>=.99f;
        if(now&&!held)++pulls;
        held=now;
        CHECK(run.right().merged.grip==1.f||run.sim->seconds()-run.started<.45||run.sim->seconds()-run.started>3.2);
    }
    CHECK(pulls==3);
}

void test_pinch_is_an_analog_trigger(){
    Run run("aim and shoot");
    run.until(1.2);
    CHECK(run.right().pinchFinger==gx_hands::INDEX&&run.right().merged.trigger>=.7f);
}

void test_drive_grips_both_hands_and_throttles(){
    Run run("drive");
    run.until(1.2);
    CHECK(run.left().merged.grip==1.f&&run.right().merged.grip==1.f);
    run.until(3.2);
    CHECK(run.right().merged.trigger>=.7f&&run.right().merged.grip==1.f);
}

void test_face_buttons(){
    Run run("face buttons");
    run.until(.9);
    CHECK(run.sim->game_input().buttons&GX_A);
    run.until(2.0);
    CHECK(run.sim->game_input().buttons&GX_B);
    CHECK(!(run.sim->game_input().buttons&GX_A));
}

void test_menu_gesture(){
    Run run("menu");
    run.until(1.5);
    CHECK(run.left().facingOn&&run.left().menuCandidate);
    CHECK(run.sim->game_input().buttons&GX_MENU);
    CHECK(run.left().merged.trigger==0.f);
}

void test_both_clicks(){
    Run run("both clicks");
    run.until(1.6);
    const uint32_t buttons=run.sim->game_input().buttons;
    CHECK((buttons&GX_LCLICK)&&(buttons&GX_RCLICK));
    CHECK(run.sim->frame().dualPhase==gx_hands::DUAL_ACTIVE);
}

void test_weapon_wheel(){
    Run run("weapon wheel");
    run.until(1.8);
    CHECK(run.right().wheelActive&&run.right().inShoulderZone);
    CHECK(run.right().merged.stick[1]>.5f);
    CHECK(run.right().merged.trigger==0.f);
}

void test_tracking_loss(){
    Run run("tracking loss");
    run.until(.84);
    CHECK(run.left().merged.grip==1.f);
    run.until(1.2);
    CHECK(run.left().merged.grip==1.f&&run.left().phase==gx_hands::TRACKED);
    run.until(1.9);
    CHECK(run.left().merged.grip==0.f);
    CHECK(run.left().phase==gx_hands::RELEASING||run.left().phase==gx_hands::LOST);
    CHECK(run.left().forcedReleases==1);
    CHECK(run.logged("[L] TRACKING_LOST"));
    CHECK(run.logged("[L] TRACKING_RECOVERED"));
    run.until(2.6);
    CHECK(run.left().phase==gx_hands::TRACKED&&run.left().merged.grip==1.f);
}

void test_controller_takeover(){
    Run run("controller takeover");
    run.until(1.0);
    CHECK(run.right().source==gx_hands::SOURCE_HANDS&&run.right().merged.trigger>=.7f);
    run.until(1.8);
    CHECK(run.right().source==gx_hands::SOURCE_CONTROLLER);
    CHECK(run.right().merged.trigger==.25f&&run.right().physical.active);
    CHECK(run.logged("[R] CONTROLLER_TAKEOVER"));
    run.until(3.4);
    CHECK(run.right().source==gx_hands::SOURCE_HANDS);
}

void test_invalid_data_is_reported(){
    Run run("invalid data");
    run.until(.6);
    CHECK(!run.right().featuresValid&&run.right().sampleProblem==gx_hands::SAMPLE_NOT_FINITE);
    CHECK(run.sim->frame().status==gx_diag::STATUS_WORKING||run.sim->frame().status==gx_diag::STATUS_HANDS_IDLE);
    run.until(1.6);
    CHECK(run.right().sampleProblem==gx_hands::SAMPLE_FINGER_BONE);
    run.until(2.6);
    CHECK(run.right().sampleProblem==gx_hands::SAMPLE_UNTRACKED);
    CHECK(!(run.right().joints[gx_hands::PALM].flags&gx_diag::JOINT_TRACKED));
    run.until(3.6);
    CHECK(run.right().featuresValid&&!(run.right().pinchTracked&(1u<<gx_hands::RING)));
    CHECK(run.right().fingerBlock[gx_hands::RING]==gx_hands::PINCH_UNTRACKED);
    CHECK(!(run.sim->game_input().buttons&GX_A));
    CHECK(run.logged("[R] JOINTS_INVALID reason=not_finite"));
}

void test_simultaneous_gestures(){
    Run run("walk and fire");
    run.until(1.3);
    CHECK(run.left().merged.stick[1]>.3f);
    CHECK(run.right().merged.trigger>=.99f&&run.right().merged.grip==1.f);
}

void test_interactive_controls(){
    Simulator sim;
    sim.advance(.2);
    sim.toggle_pinch(1,gx_hands::RING);
    sim.advance(.4);
    CHECK(sim.game_input().buttons&GX_A);
    sim.toggle_pinch(1,gx_hands::RING);
    sim.advance(.4);
    CHECK(!(sim.game_input().buttons&GX_A));
    sim.toggle_grip(0);
    sim.advance(.4);
    CHECK(sim.game_input().grip[0]==1.f);
    sim.toggle_grip(0);
    sim.toggle_curl(0,gx_hands::LITTLE);
    sim.advance(.4);
    CHECK(sim.frame().hands[0].curl[gx_hands::LITTLE]>.9f&&sim.game_input().grip[0]==0.f);
    sim.toggle_tracking(1);
    sim.advance(1);
    CHECK(sim.frame().hands[1].phase==gx_hands::LOST&&!(sim.game_input().active_hands&2));
    sim.toggle_tracking(1);
    sim.toggle_controller(0);
    sim.advance(.3);
    CHECK(sim.frame().hands[0].source==gx_hands::SOURCE_CONTROLLER);
    sim.toggle_data_source();
    sim.toggle_controller(0);
    sim.advance(.3);
    CHECK(sim.frame().dataSourceEnabled);
    sim.reset();
    sim.advance(.5);
    CHECK(sim.game_input().buttons==0);
}

void test_simulated_frames_are_marked(){
    Simulator sim;
    sim.advance(.1);
    CHECK(sim.frame().source==gx_diag::SOURCE_SIMULATION);
    CHECK(std::string(sim.frame().runtimeName)=="Simulated runtime");
}

}

int main(){
    test_every_sequence_has_cues_and_finishes();
    test_walk_moves_left_stick_forward();
    test_sprint_presses_sprint();
    test_turn_moves_right_stick_sideways();
    test_fire_pulls_trigger_three_times();
    test_pinch_is_an_analog_trigger();
    test_drive_grips_both_hands_and_throttles();
    test_face_buttons();
    test_menu_gesture();
    test_both_clicks();
    test_weapon_wheel();
    test_tracking_loss();
    test_controller_takeover();
    test_invalid_data_is_reported();
    test_simultaneous_gestures();
    test_interactive_controls();
    test_simulated_frames_are_marked();
    std::printf("%d checks, %d failures\n",checks,failures);
    return failures?1:0;
}
