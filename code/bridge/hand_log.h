#pragma once
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <functional>
#include <mutex>
#include <string>

namespace gx_hands {

enum LogLevel {LOG_ERROR=0,LOG_WARNING=1,LOG_INFO=2,LOG_DEBUG=3,LOG_TRACE=4,LOG_OFF=-1};

inline const char* level_name(LogLevel level){
    switch(level){
    case LOG_ERROR:return "error";
    case LOG_WARNING:return "warning";
    case LOG_INFO:return "info";
    case LOG_DEBUG:return "debug";
    case LOG_TRACE:return "trace";
    default:return "off";
    }
}

inline const char* level_tag(LogLevel level){
    switch(level){
    case LOG_ERROR:return "ERROR";
    case LOG_WARNING:return "WARN ";
    case LOG_INFO:return "INFO ";
    case LOG_DEBUG:return "DEBUG";
    case LOG_TRACE:return "TRACE";
    default:return "     ";
    }
}

inline bool parse_level(const std::string& word,LogLevel& level){
    if(word=="error"){level=LOG_ERROR;return true;}
    if(word=="warning"||word=="warn"){level=LOG_WARNING;return true;}
    if(word=="info"){level=LOG_INFO;return true;}
    if(word=="debug"){level=LOG_DEBUG;return true;}
    if(word=="trace"){level=LOG_TRACE;return true;}
    return false;
}

inline const char* hand_tag(int hand){
    return hand==0?"[L]":(hand==1?"[R]":"[-]");
}

inline double monotonic_seconds(){
    using clock=std::chrono::steady_clock;
    static const clock::time_point start=clock::now();
    return std::chrono::duration<double>(clock::now()-start).count();
}

inline std::string wall_timestamp(){
    using namespace std::chrono;
    const system_clock::time_point now=system_clock::now();
    const std::time_t seconds=system_clock::to_time_t(now);
    const long long millis=duration_cast<milliseconds>(now.time_since_epoch()).count()%1000;
    std::tm local{};
#ifdef _WIN32
    localtime_s(&local,&seconds);
#else
    localtime_r(&seconds,&local);
#endif
    char text[64];
    std::snprintf(text,sizeof(text),"%04d-%02d-%02d %02d:%02d:%02d.%03lld",local.tm_year+1900,local.tm_mon+1,local.tm_mday,
                  local.tm_hour,local.tm_min,local.tm_sec,millis);
    return text;
}

inline std::string format_line(LogLevel level,int hand,const char* event,const std::string& details){
    std::string line=wall_timestamp();
    line+=' ';line+=level_tag(level);line+=' ';line+=hand_tag(hand);line+=' ';line+=event;
    if(!details.empty()){line+=' ';line+=details;}
    return line;
}

inline std::string fixed(double value,int decimals=3){
    char text[48];
    std::snprintf(text,sizeof(text),"%.*f",decimals,value);
    return text;
}

class LogThrottle {
    double windowStart=-1e9;
    unsigned used=0;
    unsigned suppressed=0;
public:
    bool allow(double seconds,unsigned perWindow,double windowSeconds,unsigned& previouslySuppressed){
        previouslySuppressed=0;
        if(seconds-windowStart>=windowSeconds){windowStart=seconds;used=0;}
        if(used<perWindow){
            ++used;
            previouslySuppressed=suppressed;
            suppressed=0;
            return true;
        }
        ++suppressed;
        return false;
    }
    unsigned pending()const{return suppressed;}
    void reset(){windowStart=-1e9;used=0;suppressed=0;}
};

using LogSink=std::function<void(LogLevel,const std::string&)>;
using LogObserver=std::function<void(LogLevel,int,const std::string&)>;

class EventLog {
    LogSink sink;
    LogObserver observer;
    std::mutex observerLock;
    std::atomic<int> threshold{LOG_INFO};
    std::atomic<int> observerThreshold{LOG_OFF};
    std::atomic<uint64_t> written{0};
    std::atomic<uint64_t> failures{0};
public:
    void set_sink(LogSink target){sink=std::move(target);}
    void set_observer(LogObserver target){
        std::lock_guard<std::mutex> guard(observerLock);
        observer=std::move(target);
    }
    void set_level(LogLevel level){threshold.store(level);}
    void set_observer_level(LogLevel level){observerThreshold.store(level);}
    LogLevel level()const{return LogLevel(threshold.load());}
    uint64_t lines_written()const{return written.load();}
    uint64_t sink_failures()const{return failures.load();}

    bool enabled(LogLevel level)const{
        return int(level)<=threshold.load()||int(level)<=observerThreshold.load();
    }

    void write(LogLevel level,int hand,const char* event,const std::string& details=std::string()){
        if(!enabled(level))return;
        try{
            if(int(level)<=threshold.load()&&sink){
                sink(level,format_line(level,hand,event,details));
                written.fetch_add(1);
            }
            if(int(level)<=observerThreshold.load()){
                std::lock_guard<std::mutex> guard(observerLock);
                if(observer){
                    std::string text=event;
                    if(!details.empty()){text+=' ';text+=details;}
                    observer(level,hand,text);
                }
            }
        }catch(...){
            failures.fetch_add(1);
        }
    }
};

}
