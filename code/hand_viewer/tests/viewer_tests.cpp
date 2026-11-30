#include "../app.h"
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

class RecordingCanvas:public Canvas {
    float width,height;
public:
    std::vector<std::string> texts;
    unsigned outside=0;
    unsigned shapes=0;
    int clips=0;

    RecordingCanvas(float w,float h):width(w),height(h){}

    void note(float x,float y){
        if(x<-1||y<-1||x>width+1||y>height+1)++outside;
    }
    void fill_rect(float x,float y,float w,float h,Color)override{note(x,y);note(x+w,y+h);++shapes;}
    void stroke_rect(float x,float y,float w,float h,Color,float)override{note(x,y);note(x+w,y+h);++shapes;}
    void line(float x1,float y1,float x2,float y2,Color,float)override{if(!clips){note(x1,y1);note(x2,y2);}++shapes;}
    void fill_circle(float x,float y,float,Color)override{if(!clips)note(x,y);++shapes;}
    void stroke_circle(float x,float y,float,Color,float)override{if(!clips)note(x,y);++shapes;}
    void text(float x,float y,float w,const std::string& s,Font,Color,Align)override{note(x,y);if(w>0)note(x+w,y);texts.push_back(s);}
    float text_width(const std::string& s,Font f)override{return float(s.size())*font_pixels(f)*.55f;}
    void clip(float,float,float,float)override{++clips;}
    void unclip()override{--clips;}

    bool has(const std::string& part)const{
        for(const auto& t:texts)if(t.find(part)!=std::string::npos)return true;
        return false;
    }
};

std::vector<std::string> words(std::initializer_list<const char*> list){
    std::vector<std::string> out;
    for(const char* w:list)out.push_back(w);
    return out;
}

gx_diag::ChannelName test_channel(const char* name){
    const std::string text="gtavxr_viewer_test_"+std::to_string(gx_diag::process_id())+"_"+name;
#ifdef _WIN32
    return L"Local\\"+std::wstring(text.begin(),text.end());
#else
    return "/"+text;
#endif
}

std::string option_channel(const gx_diag::ChannelName& name){
#ifdef _WIN32
    return std::string(name.begin(),name.end());
#else
    return name;
#endif
}

KeyInput letter(char c){KeyInput k;k.code=KEY_CHAR;k.ch=c;return k;}
KeyInput special(KeyCode code){KeyInput k;k.code=code;return k;}

void test_options(){
    Options o=parse_options({});
    CHECK(!o.simulate&&!o.publish&&o.projection==PROJECT_PALM&&o.width==1440&&o.error.empty());
    o=parse_options(words({"--simulate","--view","top","--hand","left","--width","1200","--height","760"}));
    CHECK(o.simulate&&o.projection==PROJECT_TOP&&o.hand==0&&o.width==1200&&o.height==760);
    o=parse_options(words({"--publish","--headless","--seconds","2.5","--channel","x"}));
    CHECK(o.simulate&&o.publish&&o.headless&&o.secondsGiven&&o.snapshotSeconds==2.5&&o.channel=="x");
    o=parse_options(words({"--sequence","fire","--snapshot","a.png"}));
    CHECK(o.simulate&&o.sequence=="fire"&&o.snapshot=="a.png");
    o=parse_options(words({"--bogus"}));
    CHECK(!o.error.empty());
    o=parse_options(words({"--width","10"}));
    CHECK(o.width==640);
}

void test_keys_drive_the_simulation(){
    Options o;o.simulate=true;
    App app(o);
    app.advance(.3);
    app.key(letter('e'));
    app.advance(.5);
    CHECK(app.current().hands[1].pinchFinger==gx_hands::RING);
    CHECK(app.current().gameButtons&GX_A);
    app.key(letter('e'));
    app.key(special(KEY_TAB));
    app.key(letter('g'));
    app.advance(.5);
    CHECK(app.current().hands[0].gripOn&&!(app.current().gameButtons&GX_A));
    app.key(letter('w'));
    app.advance(.3);
    app.key(special(KEY_UP));
    app.key(special(KEY_UP));
    app.key(special(KEY_UP));
    app.key(special(KEY_UP));
    app.key(special(KEY_UP));
    app.advance(.5);
    CHECK(!app.current().hands[0].stickEngaged||app.current().hands[0].fingerBlock[gx_hands::MIDDLE]==gx_hands::PINCH_GRIP_HELD);
    app.key(letter('z'));
    app.advance(.6);
    app.key(letter('w'));
    app.advance(.3);
    for(int k=0;k<6;++k)app.key(special(KEY_UP));
    app.advance(.5);
    CHECK(app.current().hands[0].merged.stick[1]>.3f);
    app.key(letter('t'));
    app.advance(.8);
    CHECK(app.current().hands[0].phase==gx_hands::LOST);
    app.key(letter('t'));
    app.key(letter('i'));
    app.advance(.2);
    CHECK(app.current().hands[0].sampleProblem==gx_hands::SAMPLE_NOT_FINITE);
    app.key(letter('k'));
    app.advance(.3);
    CHECK(app.current().hands[0].source==gx_hands::SOURCE_CONTROLLER);
    const ViewModel before=app.model();
    app.key(letter('v'));
    CHECK(app.model().projection==(before.projection+1)%PROJECT_COUNT);
    app.key(letter(']'));
    app.key(letter(']'));
    CHECK(app.model().sequenceCursor==2);
    app.key(special(KEY_ENTER));
    CHECK(app.simulator()->running()==2);
    app.key(letter('x'));
    CHECK(app.simulator()->running()<0);
    app.key(letter('h'));
    CHECK(app.model().help);
    app.key(special(KEY_ESCAPE));
    CHECK(!app.model().help&&!app.quitting());
    app.key(special(KEY_ESCAPE));
    CHECK(app.quitting());
}

void test_live_view_follows_the_producer(){
    const gx_diag::ChannelName name=test_channel("live");
    Options o;o.channel=option_channel(name);
    App app(o);
    double now=100;
    app.tick(now);
    CHECK(app.link_status()==gx_diag::READ_NO_PRODUCER);
    CHECK(app.model().status==gx_diag::STATUS_NO_PRODUCER);
    CHECK(app.frame_interval()>.05);
    auto sim=std::make_unique<Simulator>();
    sim->advance(.3);
    {
        gx_diag::ChannelWriter writer;
        CHECK(writer.open(name));
        for(int k=0;k<20;++k){
            sim->advance(1.0/90);
            writer.publish(sim->frame(),gx_diag::channel_micros());
            now+=.02;
            app.tick(now);
        }
        CHECK(app.link_status()==gx_diag::READ_OK||app.link_status()==gx_diag::READ_UNCHANGED);
        CHECK(app.has_frame()&&app.current().frame==sim->frame().frame);
        CHECK(app.model().status==sim->frame().status);
        CHECK(app.frame_interval()<.02);
        app.key(letter('p'));
        const uint64_t frozen=app.current().frame;
        sim->advance(.1);
        writer.publish(sim->frame(),gx_diag::channel_micros());
        now+=.02;app.tick(now);
        CHECK(app.current().frame==frozen);
        app.key(letter('p'));
        writer.publish(sim->frame(),gx_diag::channel_micros());
        now+=.02;app.tick(now);
        CHECK(app.current().frame==sim->frame().frame);
    }
    now+=.02;app.tick(now);
    CHECK(app.link_status()==gx_diag::READ_NO_PRODUCER);
    now+=1.5;app.tick(now);
    CHECK(app.model().status==gx_diag::STATUS_NO_PRODUCER);
    gx_diag::ChannelWriter restarted;
    restarted.open(name);
    sim->advance(.1);
    restarted.publish(sim->frame(),gx_diag::channel_micros());
    now+=.02;app.tick(now);
    CHECK(app.link_status()==gx_diag::READ_OK&&app.current().frame==sim->frame().frame);
    gx_diag::SharedRegion::remove(name);
}

void test_render_every_state(){
    const float sizes[][2]={{1440,900},{1100,720},{1920,1080}};
    for(const auto& size:sizes){
        Options o;o.simulate=true;
        App app(o);
        app.advance(.5);
        for(int projection=0;projection<PROJECT_COUNT;++projection){
            RecordingCanvas canvas(size[0],size[1]);
            app.draw(canvas,size[0],size[1]);
            CHECK(canvas.outside==0);
            CHECK(canvas.clips==0);
            CHECK(canvas.has("SIMULATED DATA")&&canvas.has("LEFT HAND")&&canvas.has("RIGHT HAND"));
            CHECK(canvas.has("VIRTUAL CONTROLLER")&&canvas.has("RUNTIME AND PIPELINE")&&canvas.has("SIMULATED INPUT"));
            CHECK(canvas.has("index pinch")&&canvas.has("26 tracked"));
            app.key(letter('v'));
        }
        app.simulator()->start_sequence("invalid data");
        app.advance(.7);
        RecordingCanvas invalid(size[0],size[1]);
        app.draw(invalid,size[0],size[1]);
        CHECK(invalid.has("1 invalid")&&invalid.has("not_finite"));
        app.simulator()->start_sequence("tracking loss");
        app.advance(2.0);
        RecordingCanvas lost(size[0],size[1]);
        app.draw(lost,size[0],size[1]);
        CHECK(lost.has("NO HAND DATA")||lost.has("RELEASED"));
        app.key(letter('h'));
        RecordingCanvas help(size[0],size[1]);
        app.draw(help,size[0],size[1]);
        CHECK(help.has("KEYS")&&help.has("thumb pinch with index, middle, ring, little"));
        CHECK(help.outside==0);
    }
    Options live;live.channel=option_channel(test_channel("render"));
    App waiting(live);
    waiting.tick(10);
    RecordingCanvas empty(1440,900);
    waiting.draw(empty,1440,900);
    CHECK(empty.has("NOT CONNECTED")&&empty.has("waiting for data")&&empty.has("The API layer is not loaded or the game is not running"));
    CHECK(empty.outside==0);
    gx_diag::SharedRegion::remove(test_channel("render"));
}

void test_stale_producer_is_flagged(){
    const gx_diag::ChannelName name=test_channel("stale");
    Options o;o.channel=option_channel(name);
    App app(o);
    auto sim=std::make_unique<Simulator>();
    sim->advance(.2);
    auto raw=std::make_unique<gx_diag::SharedRegion>();
    {
        gx_diag::ChannelWriter writer;writer.open(name);
        writer.publish(sim->frame(),gx_diag::channel_micros());
        app.tick(1);
        CHECK(app.has_frame());
        raw->open(name);
        const uint32_t token=raw->get()->header.writerToken;
        writer.close();
        raw->get()->header.writerToken=token;
        raw->get()->header.writerHeartbeat=gx_diag::channel_micros()-2*gx_diag::kWriterStaleMicros;
    }
    app.tick(2);
    CHECK(app.link_status()==gx_diag::READ_STALE);
    RecordingCanvas canvas(1440,900);
    app.draw(canvas,1440,900);
    CHECK(canvas.has("PRODUCER STOPPED")&&canvas.has("producer stopped"));
    gx_diag::SharedRegion::remove(name);
}

void test_status_line(){
    Options o;o.simulate=true;
    App app(o);
    app.simulator()->start_sequence("fire");
    app.advance(1.0);
    const std::string line=app.status_line();
    CHECK(line.find("simulated  status=working")==0);
    CHECK(line.find("R=TRACKED/HANDS")!=std::string::npos);
}

}

int main(){
    test_options();
    test_keys_drive_the_simulation();
    test_live_view_follows_the_producer();
    test_render_every_state();
    test_stale_producer_is_flagged();
    test_status_line();
    std::printf("%d checks, %d failures\n",checks,failures);
    return failures?1:0;
}
