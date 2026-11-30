#include "../hand_diag_channel.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>

using namespace gx_diag;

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

ChannelName unique_name(const char* test){
    static int counter=0;
    const std::string text="gtavxr_channel_test_"+std::to_string(process_id())+"_"+std::to_string(++counter)+"_"+test;
#ifdef _WIN32
    return L"Local\\"+std::wstring(text.begin(),text.end());
#else
    return "/"+text;
#endif
}

struct Cleanup {
    ChannelName name;
    ~Cleanup(){SharedRegion::remove(name);}
};

std::unique_ptr<Frame> make_frame(uint64_t number){
    auto f=std::make_unique<Frame>();
    std::memset(f.get(),0,sizeof(Frame));
    f->magic=kMagic;f->version=kVersion;f->size=sizeof(Frame);f->source=SOURCE_SIMULATION;
    f->frame=number;
    f->seconds=double(number)*.01;
    f->gestureMicros=float(number%1000);
    for(unsigned h=0;h<2;++h)for(unsigned j=0;j<kJointCount;++j){
        f->hands[h].joints[j].position[0]=float(number);
        f->hands[h].joints[j].radius=float(number%97);
    }
    f->events[kEventSlots-1].serial=number;
    return f;
}

bool consistent(const Frame& f){
    for(unsigned h=0;h<2;++h)for(unsigned j=0;j<kJointCount;++j){
        if(f.hands[h].joints[j].position[0]!=float(f.frame))return false;
        if(f.hands[h].joints[j].radius!=float(f.frame%97))return false;
    }
    return f.events[kEventSlots-1].serial==f.frame&&f.gestureMicros==float(f.frame%1000);
}

const uint64_t kSecond=1000000;

void test_reader_can_start_first(){
    Cleanup c{unique_name("reader_first")};
    ChannelReader reader;
    CHECK(reader.open(c.name));
    auto out=std::make_unique<Frame>();
    CHECK(reader.read(*out,10*kSecond)==READ_NO_PRODUCER);
    ChannelWriter writer;
    CHECK(writer.open(c.name));
    CHECK(writer.reader_present(10*kSecond+1000));
    CHECK(writer.publish(*make_frame(7),10*kSecond+2000));
    ChannelInfo info;
    CHECK(reader.read(*out,10*kSecond+3000,&info)==READ_OK);
    CHECK(out->frame==7&&consistent(*out)&&out->producerPid==process_id());
    CHECK(info.writerPid==process_id()&&info.publishCount==1&&info.heartbeatAgeMicros==1000);
    CHECK(reader.read(*out,10*kSecond+4000)==READ_UNCHANGED);
}

void test_writer_can_start_first(){
    Cleanup c{unique_name("writer_first")};
    ChannelWriter writer;
    CHECK(writer.open(c.name));
    CHECK(!writer.reader_present(5*kSecond));
    writer.heartbeat(5*kSecond);
    CHECK(writer.owns());
    ChannelReader reader;
    CHECK(reader.open(c.name));
    auto out=std::make_unique<Frame>();
    CHECK(reader.read(*out,5*kSecond+10)==READ_NO_PRODUCER);
    CHECK(writer.reader_present(5*kSecond+20));
    CHECK(writer.publish(*make_frame(3),5*kSecond+30));
    CHECK(reader.read(*out,5*kSecond+40)==READ_OK&&out->frame==3);
}

void test_reader_disconnect_and_reconnect(){
    Cleanup c{unique_name("reader_reconnect")};
    ChannelWriter writer;writer.open(c.name);
    auto out=std::make_unique<Frame>();
    {
        ChannelReader reader;reader.open(c.name);
        writer.publish(*make_frame(1),kSecond);
        CHECK(reader.read(*out,kSecond+100)==READ_OK);
        CHECK(writer.reader_present(kSecond+200));
    }
    CHECK(!writer.reader_present(kSecond+300));
    ChannelReader crashed;crashed.open(c.name);
    crashed.read(*out,2*kSecond);
    CHECK(writer.reader_present(2*kSecond+10));
    CHECK(!writer.reader_present(2*kSecond+kReaderTimeoutMicros+10));
    ChannelReader again;again.open(c.name);
    CHECK(again.read(*out,5*kSecond)==READ_STALE&&out->frame==1);
    writer.heartbeat(5*kSecond+5);
    CHECK(again.read(*out,5*kSecond+6)==READ_UNCHANGED);
    CHECK(writer.publish(*make_frame(2),5*kSecond+10));
    CHECK(again.read(*out,5*kSecond+20)==READ_OK&&out->frame==2);
}

void test_writer_exit_and_restart(){
    Cleanup c{unique_name("writer_restart")};
    ChannelReader reader;reader.open(c.name);
    auto out=std::make_unique<Frame>();
    {
        ChannelWriter writer;writer.open(c.name);
        writer.publish(*make_frame(10),kSecond);
        CHECK(reader.read(*out,kSecond+10)==READ_OK);
    }
    CHECK(reader.read(*out,kSecond+20)==READ_NO_PRODUCER);
    ChannelWriter restarted;restarted.open(c.name);
    CHECK(restarted.publish(*make_frame(11),2*kSecond));
    CHECK(reader.read(*out,2*kSecond+10)==READ_OK&&out->frame==11);
}

void test_crashed_writer_goes_stale_then_is_replaced(){
    Cleanup c{unique_name("writer_crash")};
    ChannelReader reader;reader.open(c.name);
    auto out=std::make_unique<Frame>();
    auto crashed=std::make_unique<SharedRegion>();
    {
        ChannelWriter writer;writer.open(c.name);
        writer.publish(*make_frame(20),kSecond);
        crashed->open(c.name);
        ChannelHeader& h=crashed->get()->header;
        const uint32_t token=h.writerToken;
        CHECK(reader.read(*out,kSecond+10)==READ_OK);
        writer.close();
        h.writerToken=token;
        h.writerHeartbeat=kSecond;
    }
    CHECK(reader.read(*out,kSecond+kWriterStaleMicros+10)==READ_STALE);
    CHECK(out->frame==20);
    ChannelWriter early;early.open(c.name);
    CHECK(!early.publish(*make_frame(21),kSecond+kWriterTakeoverMicros-10));
    CHECK(early.publish(*make_frame(22),kSecond+kWriterTakeoverMicros+10));
    CHECK(reader.read(*out,kSecond+kWriterTakeoverMicros+20)==READ_OK&&out->frame==22);
}

void test_second_writer_cannot_interfere(){
    Cleanup c{unique_name("two_writers")};
    ChannelWriter first,second;
    first.open(c.name);second.open(c.name);
    CHECK(first.publish(*make_frame(1),kSecond));
    CHECK(!second.publish(*make_frame(99),kSecond+10));
    CHECK(!second.owns());
    ChannelReader reader;reader.open(c.name);
    auto out=std::make_unique<Frame>();
    CHECK(reader.read(*out,kSecond+20)==READ_OK&&out->frame==1);
    first.close();
    CHECK(second.publish(*make_frame(2),kSecond+30));
    CHECK(reader.read(*out,kSecond+40)==READ_OK&&out->frame==2);
}

void test_clock_skew_never_steals_a_live_channel(){
    Cleanup c{unique_name("skew")};
    ChannelWriter first,second;
    first.open(c.name);second.open(c.name);
    CHECK(first.publish(*make_frame(1),10*kSecond));
    CHECK(!second.publish(*make_frame(2),9*kSecond));
    CHECK(!second.owns());
    ChannelReader reader;reader.open(c.name);
    auto out=std::make_unique<Frame>();
    CHECK(reader.read(*out,10*kSecond+10)==READ_OK&&out->frame==1);
}

void test_stale_owner_close_keeps_new_heartbeat(){
    Cleanup c{unique_name("close_after_takeover")};
    ChannelWriter old,fresh;
    old.open(c.name);fresh.open(c.name);
    CHECK(old.publish(*make_frame(1),kSecond));
    CHECK(fresh.publish(*make_frame(2),kSecond+kWriterTakeoverMicros+10));
    old.close();
    ChannelReader reader;reader.open(c.name);
    auto out=std::make_unique<Frame>();
    CHECK(reader.read(*out,kSecond+kWriterTakeoverMicros+20)==READ_OK&&out->frame==2);
}

void test_incompatible_layout_is_refused(){
    Cleanup c{unique_name("version")};
    SharedRegion raw;raw.open(c.name);
    raw.get()->header.version=kChannelVersion+1;
    ChannelReader reader;reader.open(c.name);
    auto out=std::make_unique<Frame>();
    CHECK(reader.read(*out,kSecond)==READ_VERSION_MISMATCH);
    ChannelWriter writer;
    CHECK(!writer.open(c.name));
    CHECK(!writer.is_open());
    CHECK(!writer.publish(*make_frame(1),kSecond));
    raw.get()->header.version=kChannelVersion;
    ChannelWriter fixed;fixed.open(c.name);
    fixed.publish(*make_frame(2),kSecond);
    auto bad=make_frame(3);bad->version=kVersion+5;
    fixed.publish(*bad,kSecond+10);
    CHECK(reader.read(*out,kSecond+20)==READ_VERSION_MISMATCH);
}

void test_no_torn_frames_under_load(){
    Cleanup c{unique_name("load")};
    ChannelWriter writer;writer.open(c.name);
    ChannelReader reader;reader.open(c.name);
    std::atomic<bool> stop{false};
    std::thread producer([&]{
        uint64_t n=1;
        auto frame=make_frame(1);
        while(!stop.load()){
            frame=make_frame(n);
            writer.publish(*frame,channel_micros());
            ++n;
            std::this_thread::sleep_for(std::chrono::microseconds(500));
        }
    });
    auto out=std::make_unique<Frame>();
    unsigned ok=0,busy=0,torn=0;
    uint64_t last=0;
    bool ordered=true;
    const auto end=std::chrono::steady_clock::now()+std::chrono::milliseconds(700);
    while(std::chrono::steady_clock::now()<end){
        std::this_thread::sleep_for(std::chrono::microseconds(50));
        const ReadStatus s=reader.read(*out,channel_micros());
        if(s==READ_OK){
            ++ok;
            if(!consistent(*out))++torn;
            if(out->frame<last)ordered=false;
            last=out->frame;
        }else if(s==READ_BUSY)++busy;
    }
    stop.store(true);
    producer.join();
    std::printf("INFO concurrent reads ok=%u busy=%u torn=%u published=%llu\n",ok,busy,torn,(unsigned long long)writer.published_frames());
    CHECK(ok>100);
    CHECK(torn==0);
    CHECK(ordered);
}

void test_publish_cost_is_small(){
    Cleanup c{unique_name("cost")};
    ChannelWriter writer;writer.open(c.name);
    auto frame=make_frame(1);
    const int count=20000;
    const auto start=std::chrono::steady_clock::now();
    for(int k=0;k<count;++k){frame->frame=uint64_t(k);writer.publish(*frame,channel_micros());}
    const double micros=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()/count;
    std::printf("INFO publish_us=%.3f bytes=%zu\n",micros,sizeof(ChannelBlock));
    CHECK(micros<50);
    const auto idleStart=std::chrono::steady_clock::now();
    for(int k=0;k<count;++k){writer.heartbeat(channel_micros());writer.reader_present(channel_micros());}
    const double idle=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-idleStart).count()/count;
    std::printf("INFO idle_check_us=%.3f\n",idle);
    CHECK(idle<5);
}

}

int main(){
    test_reader_can_start_first();
    test_writer_can_start_first();
    test_reader_disconnect_and_reconnect();
    test_writer_exit_and_restart();
    test_crashed_writer_goes_stale_then_is_replaced();
    test_second_writer_cannot_interfere();
    test_clock_skew_never_steals_a_live_channel();
    test_stale_owner_close_keeps_new_heartbeat();
    test_incompatible_layout_is_refused();
    test_no_torn_frames_under_load();
    test_publish_cost_is_small();
    std::printf("%d checks, %d failures\n",checks,failures);
    return failures?1:0;
}
