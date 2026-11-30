#pragma once
#include "view.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <thread>
#include <string>
#include <vector>

namespace gx_viewer {

struct Options {
    bool simulate=false;
    bool publish=false;
    bool help=false;
    bool usage=false;
    bool headless=false;
    std::string channel;
    std::string snapshot;
    std::string sequence;
    double snapshotSeconds=1.5;
    bool secondsGiven=false;
    int width=1440;
    int height=900;
    int projection=PROJECT_PALM;
    int hand=1;
    std::string error;
};

inline Options parse_options(const std::vector<std::string>& args){
    Options o;
    for(size_t k=0;k<args.size();++k){
        const std::string& a=args[k];
        const bool more=k+1<args.size();
        if(a=="--simulate")o.simulate=true;
        else if(a=="--publish"){o.simulate=true;o.publish=true;}
        else if(a=="--help-overlay")o.help=true;
        else if(a=="--headless")o.headless=true;
        else if(a=="--help"||a=="-h")o.usage=true;
        else if(a=="--channel"&&more)o.channel=args[++k];
        else if(a=="--snapshot"&&more)o.snapshot=args[++k];
        else if(a=="--sequence"&&more){o.simulate=true;o.sequence=args[++k];}
        else if(a=="--seconds"&&more){o.snapshotSeconds=std::atof(args[++k].c_str());o.secondsGiven=true;}
        else if(a=="--width"&&more)o.width=std::atoi(args[++k].c_str());
        else if(a=="--height"&&more)o.height=std::atoi(args[++k].c_str());
        else if(a=="--view"&&more){
            const std::string v=args[++k];
            o.projection=v=="top"?PROJECT_TOP:(v=="head"?PROJECT_HEAD:PROJECT_PALM);
        }else if(a=="--hand"&&more)o.hand=args[++k]=="left"?0:1;
        else o.error="unknown option: "+a;
    }
    if(o.width<640)o.width=640;
    if(o.height<480)o.height=480;
    return o;
}

inline const char* usage_text(){
    return "gtavxr_hand_viewer [options]\n"
           "  (no options)          show live data from GTAVXR\n"
           "  --simulate            drive the gesture engine with simulated hands\n"
           "  --publish             simulate and publish to the live channel for another viewer\n"
           "  --sequence NAME       simulate and run a scripted sequence\n"
           "  --view palm|top|head  skeleton projection\n"
           "  --hand left|right     selected hand in simulation\n"
           "  --channel NAME        use another shared memory name\n"
           "  --snapshot FILE.png   render one frame to a PNG file and exit\n"
           "  --headless            no window: print the status once per second\n"
           "                        (with --publish: a simulated producer for another viewer)\n"
           "  --seconds S           simulated seconds before the snapshot\n"
           "  --width W --height H  window or snapshot size\n";
}

enum KeyCode {
    KEY_OTHER,KEY_CHAR,KEY_TAB,KEY_ESCAPE,KEY_SPACE,KEY_ENTER,KEY_BACKSPACE,KEY_LEFT,KEY_RIGHT,KEY_UP,KEY_DOWN,
    KEY_PAGE_UP,KEY_PAGE_DOWN,KEY_F1
};

struct KeyInput {
    KeyCode code=KEY_OTHER;
    char ch=0;
    bool shift=false;
};

class App;
int run_headless(App& app,const Options& o);

inline gx_diag::ChannelName channel_name(const std::string& name){
    if(name.empty())return gx_diag::default_channel_name();
#ifdef _WIN32
    return std::wstring(name.begin(),name.end());
#else
    return name[0]=='/'?name:"/"+name;
#endif
}

class App {
    Options options;
    std::unique_ptr<Simulator> sim;
    gx_diag::ChannelReader reader;
    gx_diag::ChannelWriter publisher;
    gx_diag::ChannelName channel;
    std::unique_ptr<gx_diag::Frame> frame=std::make_unique<gx_diag::Frame>();
    bool haveFrame=false;
    gx_diag::ReadStatus link=gx_diag::READ_UNAVAILABLE;
    gx_diag::ChannelInfo info;
    double lastTick=-1;
    double lastRead=-1;
    double lastNewFrame=-1;
    double rateWindow=-1;
    unsigned rateFrames=0;
    double receivedHz=0;
    int projection=PROJECT_PALM;
    int hand=1;
    int cursor=0;
    bool paused=false;
    bool help=false;
    bool quit=false;
    bool dirty=true;

    void read_live(double now){
        if(now-lastRead<1.0/120)return;
        lastRead=now;
        auto incoming=std::make_unique<gx_diag::Frame>();
        const gx_diag::ReadStatus status=reader.read(*incoming,gx_diag::channel_micros(),&info);
        if(status!=link)dirty=true;
        link=status;
        if((status==gx_diag::READ_OK||(status==gx_diag::READ_STALE&&incoming->magic==gx_diag::kMagic))&&!paused){
            frame=std::move(incoming);
            haveFrame=true;
            lastNewFrame=now;
            ++rateFrames;
            dirty=true;
        }
        if(status==gx_diag::READ_NO_PRODUCER||status==gx_diag::READ_UNAVAILABLE)haveFrame=haveFrame&&now-lastNewFrame<1;
        if(rateWindow<0)rateWindow=now;
        if(now-rateWindow>=1){receivedHz=rateFrames/(now-rateWindow);rateFrames=0;rateWindow=now;dirty=true;}
    }

    void step_simulation(double dt){
        if(!paused)sim->step(dt);
        *frame=sim->frame();
        haveFrame=true;
        lastNewFrame=lastTick;
        dirty=true;
        if(options.publish){
            const uint64_t now=gx_diag::channel_micros();
            publisher.heartbeat(now);
            publisher.publish(*frame,now);
        }
    }

    void sim_key(const KeyInput& k){
        const unsigned h=unsigned(hand);
        const double step=k.shift?.05:.01;
        switch(k.code){
        case KEY_TAB:hand=1-hand;return;
        case KEY_LEFT:sim->move(h,vec(-step,0,0));return;
        case KEY_RIGHT:sim->move(h,vec(step,0,0));return;
        case KEY_UP:sim->move(h,vec(0,0,-step));return;
        case KEY_DOWN:sim->move(h,vec(0,0,step));return;
        case KEY_PAGE_UP:sim->move(h,vec(0,step,0));return;
        case KEY_PAGE_DOWN:sim->move(h,vec(0,-step,0));return;
        case KEY_ENTER:sim->start_sequence(cursor);return;
        case KEY_BACKSPACE:sim->stop_sequence();return;
        case KEY_SPACE:paused=!paused;return;
        default:break;
        }
        if(k.code!=KEY_CHAR)return;
        switch(k.ch){
        case '1':sim->toggle_curl(h,gx_hands::INDEX);break;
        case '2':sim->toggle_curl(h,gx_hands::MIDDLE);break;
        case '3':sim->toggle_curl(h,gx_hands::RING);break;
        case '4':sim->toggle_curl(h,gx_hands::LITTLE);break;
        case 'q':sim->toggle_pinch(h,gx_hands::INDEX);break;
        case 'w':sim->toggle_pinch(h,gx_hands::MIDDLE);break;
        case 'e':sim->toggle_pinch(h,gx_hands::RING);break;
        case 'r':sim->toggle_pinch(h,gx_hands::LITTLE);break;
        case 'g':sim->toggle_grip(h);break;
        case 'f':sim->toggle_trigger(h);break;
        case 'c':sim->center(h);break;
        case 'm':sim->toggle_face(h);break;
        case 's':sim->toggle_shoulder(h);break;
        case 't':sim->toggle_tracking(h);break;
        case 'i':sim->cycle_invalid(h);break;
        case 'k':sim->toggle_controller(h);break;
        case 'd':sim->toggle_data_source();break;
        case 'z':sim->reset();break;
        case 'x':sim->stop_sequence();break;
        case '[':cursor=(cursor+int(sim->sequences().size())-1)%int(sim->sequences().size());break;
        case ']':cursor=(cursor+1)%int(sim->sequences().size());break;
        default:break;
        }
    }

public:
    explicit App(const Options& o):options(o),channel(channel_name(o.channel)),projection(o.projection),hand(o.hand),help(o.help){
        if(o.simulate){
            sim=std::make_unique<Simulator>();
            if(!o.sequence.empty()){
                for(size_t k=0;k<sim->sequences().size();++k)if(sim->sequences()[k].name==o.sequence)cursor=int(k);
                sim->start_sequence(o.sequence);
            }
            if(o.publish)publisher.open(channel);
            *frame=sim->frame();
            haveFrame=true;
        }else{
            reader.open(channel);
        }
    }

    App(const App&)=delete;
    App& operator=(const App&)=delete;

    bool simulating()const{return sim!=nullptr;}

    std::string channel_label()const{
#ifdef _WIN32
        std::string text;
        for(wchar_t c:channel)text+=c<128?char(c):'?';
        return text;
#else
        return channel;
#endif
    }
    bool quitting()const{return quit;}
    void request_quit(){quit=true;}
    bool needs_redraw()const{return dirty;}
    Simulator* simulator(){return sim.get();}
    const gx_diag::Frame& current()const{return *frame;}
    bool has_frame()const{return haveFrame;}
    gx_diag::ReadStatus link_status()const{return link;}

    std::string status_line()const{
        const ViewModel m=model();
        std::string line=std::string(m.simulated?"simulated":gx_diag::read_status_name(m.link))+"  status="+gx_diag::status_name(m.status);
        if(haveFrame){
            for(unsigned h=0;h<2;++h){
                const gx_diag::Hand& hand=frame->hands[h];
                line+=std::string(h?"  R=":"  L=")+phase_label(hand.phase)+"/"+source_label(hand.source);
                line+=format2(" trig %.2f grip %.2f",hand.merged.trigger,hand.merged.grip);
            }
            line+="  frame "+std::to_string(frame->frame);
        }
        return line;
    }

    double frame_interval()const{
        if(sim)return 1.0/60;
        return link==gx_diag::READ_OK||link==gx_diag::READ_UNCHANGED?1.0/60:1.0/10;
    }

    void advance(double seconds){
        if(!sim)return;
        sim->advance(seconds);
        *frame=sim->frame();
        haveFrame=true;
        dirty=true;
    }

    void tick(double now){
        const double dt=lastTick<0?0:now-lastTick;
        lastTick=now;
        if(sim)step_simulation(dt);
        else read_live(now);
    }

    void key(const KeyInput& k){
        dirty=true;
        if(k.code==KEY_ESCAPE){if(help)help=false;else quit=true;return;}
        if(k.code==KEY_F1||(k.code==KEY_CHAR&&k.ch=='h')){help=!help;return;}
        if(k.code==KEY_CHAR&&k.ch=='v'){projection=(projection+1)%PROJECT_COUNT;return;}
        if(!sim){
            if(k.code==KEY_SPACE||(k.code==KEY_CHAR&&k.ch=='p'))paused=!paused;
            return;
        }
        if(k.code==KEY_CHAR&&k.ch=='p'){paused=!paused;return;}
        sim_key(k);
    }

    ViewModel model()const{
        ViewModel m;
        m.frame=frame.get();
        m.haveFrame=haveFrame;
        m.simulated=sim!=nullptr;
        m.publishing=options.publish;
        m.link=link;
        m.channel=info;
        m.receivedHz=receivedHz;
        m.frameAge=lastNewFrame<0?0:lastTick-lastNewFrame;
        if(sim)m.status=frame->status;
        else if(!haveFrame||link==gx_diag::READ_NO_PRODUCER||link==gx_diag::READ_UNAVAILABLE)m.status=gx_diag::STATUS_NO_PRODUCER;
        else m.status=frame->status;
        m.projection=projection;
        m.channelName=channel_label();
        m.selectedHand=hand;
        m.paused=paused;
        m.help=help;
        m.sim=sim.get();
        m.sequenceCursor=cursor;
        return m;
    }

    void draw(Canvas& c,float w,float h){
        draw_view(c,model(),w,h);
        dirty=false;
    }
};

}

namespace gx_viewer {

inline double steady_seconds(){
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline int run_headless(App& app,const Options& o){
    const double start=steady_seconds();
    double nextPrint=start;
    const bool limited=o.secondsGiven&&o.snapshotSeconds>0;
    while(!app.quitting()){
        const double now=steady_seconds();
        app.tick(now);
        if(now>=nextPrint){
            std::printf("%s\n",app.status_line().c_str());
            std::fflush(stdout);
            nextPrint=now+1;
        }
        if(limited&&now-start>=o.snapshotSeconds)break;
        std::this_thread::sleep_for(std::chrono::milliseconds(app.simulating()?11:16));
    }
    return 0;
}

}
