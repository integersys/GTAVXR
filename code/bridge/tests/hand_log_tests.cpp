#include "../hand_settings.h"
#include "../hand_log_file.h"
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace gx_hands;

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

struct Captured {
    std::vector<std::pair<LogLevel,std::string>> lines;
    LogSink sink(){return [this](LogLevel level,const std::string& line){lines.push_back({level,line});};}
};

std::filesystem::path scratch_folder(const char* name){
    std::filesystem::path folder=std::filesystem::temp_directory_path()/("gtavxr_log_test_"+std::string(name));
    std::error_code ignored;
    std::filesystem::remove_all(folder,ignored);
    std::filesystem::create_directories(folder,ignored);
    return folder;
}

std::string read_text(const std::filesystem::path& path){
    std::ifstream file(path,std::ios::binary);
    std::stringstream text;text<<file.rdbuf();
    return text.str();
}

size_t count_lines(const std::string& text){
    size_t lines=0;
    for(char c:text)if(c=='\n')++lines;
    return lines;
}

bool digits(const std::string& text,size_t from,size_t count){
    if(text.size()<from+count)return false;
    for(size_t k=from;k<from+count;++k)if(text[k]<'0'||text[k]>'9')return false;
    return true;
}

void test_settings_accept_every_level(){
    const char* words[]={"error","warning","info","debug","trace"};
    const LogLevel levels[]={LOG_ERROR,LOG_WARNING,LOG_INFO,LOG_DEBUG,LOG_TRACE};
    for(unsigned k=0;k<5;++k){
        Settings s;
        const ParseReport report=parse_settings(std::string("log_level=")+words[k]+"\n",s);
        CHECK(report.accepted==1&&s.logLevel==levels[k]);
    }
    Settings upper;
    CHECK(parse_settings("log_level = DEBUG\n",upper).accepted==1&&upper.logLevel==LOG_DEBUG);
    Settings invalid;
    const ParseReport rejected=parse_settings("log_level=verbose\nlog_max_kb=10\ndiagnostics=maybe\n",invalid);
    CHECK(rejected.rejected==3&&invalid.logLevel==LOG_INFO&&invalid.logMaxKilobytes==4096&&invalid.diagnostics);
    Settings custom;
    CHECK(parse_settings("log_max_kb=512\ndiagnostics=0\n",custom).accepted==2);
    CHECK(custom.logMaxKilobytes==512&&!custom.diagnostics);
}

void test_levels_filter_lines(){
    Captured out;
    EventLog log;log.set_sink(out.sink());
    log.write(LOG_ERROR,-1,"E");
    log.write(LOG_WARNING,-1,"W");
    log.write(LOG_INFO,-1,"I");
    log.write(LOG_DEBUG,-1,"D");
    log.write(LOG_TRACE,-1,"T");
    CHECK(out.lines.size()==3);
    log.set_level(LOG_TRACE);
    log.write(LOG_DEBUG,-1,"D");
    log.write(LOG_TRACE,-1,"T");
    CHECK(out.lines.size()==5);
    log.set_level(LOG_ERROR);
    log.write(LOG_WARNING,-1,"W");
    log.write(LOG_ERROR,-1,"E");
    CHECK(out.lines.size()==6&&out.lines.back().first==LOG_ERROR);
    CHECK(log.enabled(LOG_ERROR)&&!log.enabled(LOG_WARNING));
}

void test_line_format_has_time_level_and_hand(){
    Captured out;
    EventLog log;log.set_sink(out.sink());
    log.write(LOG_INFO,0,"TRACKING_ACQUIRED","age_ms=12");
    log.write(LOG_WARNING,1,"JOINTS_INVALID");
    log.write(LOG_INFO,-1,"SESSION_STATE");
    CHECK(out.lines.size()==3);
    const std::string& first=out.lines[0].second;
    CHECK(digits(first,0,4)&&first[4]=='-'&&digits(first,5,2)&&first[7]=='-'&&digits(first,8,2));
    CHECK(first[10]==' '&&digits(first,11,2)&&first[13]==':'&&digits(first,14,2)&&first[16]==':'&&digits(first,17,2));
    CHECK(first[19]=='.'&&digits(first,20,3));
    CHECK(first.substr(23)==" INFO  [L] TRACKING_ACQUIRED age_ms=12");
    CHECK(out.lines[1].second.substr(23)==" WARN  [R] JOINTS_INVALID");
    CHECK(out.lines[2].second.substr(23)==" INFO  [-] SESSION_STATE");
}

void test_observer_has_its_own_level(){
    Captured out;
    std::vector<std::string> observed;
    EventLog log;log.set_sink(out.sink());
    log.set_observer([&](LogLevel,int hand,const std::string& text){observed.push_back(std::string(hand_tag(hand))+text);});
    log.write(LOG_DEBUG,0,"PINCH_ON","finger=index");
    CHECK(out.lines.empty()&&observed.empty());
    log.set_observer_level(LOG_DEBUG);
    log.write(LOG_DEBUG,0,"PINCH_ON","finger=index");
    log.write(LOG_TRACE,0,"FEATURES");
    CHECK(out.lines.empty()&&observed.size()==1&&observed[0]=="[L]PINCH_ON finger=index");
    log.write(LOG_INFO,1,"TRACKING_LOST");
    CHECK(out.lines.size()==1&&observed.size()==2);
}

void test_failing_sink_never_throws(){
    EventLog log;
    log.set_sink([](LogLevel,const std::string&){throw std::runtime_error("disk full");});
    bool threw=false;
    try{for(int k=0;k<5;++k)log.write(LOG_ERROR,-1,"X");}catch(...){threw=true;}
    CHECK(!threw);
    CHECK(log.sink_failures()==5&&log.lines_written()==0);
    EventLog silent;
    silent.write(LOG_ERROR,-1,"NO_SINK");
    CHECK(silent.sink_failures()==0);
}

void test_throttle_limits_repeats_and_reports_count(){
    LogThrottle throttle;
    unsigned suppressed=0;
    unsigned allowed=0;
    for(int k=0;k<10;++k)if(throttle.allow(1.0+k*.01,3,1.0,suppressed))++allowed;
    CHECK(allowed==3&&throttle.pending()==7);
    CHECK(throttle.allow(2.5,3,1.0,suppressed)&&suppressed==7);
    CHECK(throttle.pending()==0);
    CHECK(throttle.allow(2.6,3,1.0,suppressed)&&suppressed==0);
}

void test_file_flushes_warnings_at_once_and_buffers_info(){
    const auto folder=scratch_folder("flush");
    const auto path=folder/"hands.log";
    LogFile file;
    CHECK(file.open(path,1u<<20));
    file.append(LOG_INFO,"first info");
    CHECK(read_text(path).empty());
    file.append(LOG_WARNING,"a warning");
    const std::string flushed=read_text(path);
    CHECK(flushed=="first info\r\na warning\r\n");
    file.append(LOG_DEBUG,"later debug");
    CHECK(read_text(path)==flushed);
    file.flush();
    CHECK(count_lines(read_text(path))==3);
    file.close();
    std::error_code ignored;std::filesystem::remove_all(folder,ignored);
}

void test_deferred_file_writes_only_on_tick(){
    const auto folder=scratch_folder("deferred");
    const auto path=folder/"hands.log";
    LogFile file;file.open(path,1u<<20);
    file.set_deferred(true);
    file.append(LOG_ERROR,"an error");
    CHECK(read_text(path).empty());
    file.tick();
    CHECK(read_text(path)=="an error\r\n");
    file.append(LOG_INFO,"info");
    file.tick();
    CHECK(read_text(path)=="an error\r\n");
    file.flush();
    CHECK(read_text(path)=="an error\r\ninfo\r\n");
    file.close();
    std::error_code ignored;std::filesystem::remove_all(folder,ignored);
}

void test_append_keeps_the_current_file(){
    const auto folder=scratch_folder("append");
    const auto path=folder/"hands.log";
    {LogFile file;file.open(path,1u<<20);file.append(LOG_ERROR,"first instance");}
    LogFile file;file.open(path,1u<<20,true);
    file.append(LOG_ERROR,"second instance");
    CHECK(read_text(path)=="first instance\r\nsecond instance\r\n");
    CHECK(!std::filesystem::exists(LogFile::previous_path_for(path)));
    CHECK(file.current_size()==read_text(path).size());
    file.close();
    std::error_code ignored;std::filesystem::remove_all(folder,ignored);
}

void test_file_keeps_previous_session(){
    const auto folder=scratch_folder("previous");
    const auto path=folder/"hands.log";
    {
        LogFile file;file.open(path,1u<<20);
        file.append(LOG_ERROR,"session one");
    }
    LogFile file;file.open(path,1u<<20);
    file.append(LOG_ERROR,"session two");
    const auto previous=LogFile::previous_path_for(path);
    CHECK(previous.filename()=="hands.previous.log");
    CHECK(read_text(previous)=="session one\r\n");
    CHECK(read_text(path)=="session two\r\n");
    file.close();
    std::error_code ignored;std::filesystem::remove_all(folder,ignored);
}

void test_file_size_is_bounded(){
    const auto folder=scratch_folder("bounded");
    const auto path=folder/"hands.log";
    LogFile file;file.open(path,8192);
    const std::string line(120,'x');
    for(int k=0;k<2000;++k)file.append(LOG_WARNING,line);
    file.flush();
    std::error_code ignored;
    const auto current=std::filesystem::file_size(path,ignored);
    const auto previous=std::filesystem::file_size(LogFile::previous_path_for(path),ignored);
    CHECK(current<=8192+200);
    CHECK(previous<=8192+200);
    CHECK(file.rotation_count()>10);
    CHECK(read_text(path).find("LOG_ROTATED")!=std::string::npos);
    std::vector<std::filesystem::path> entries;
    for(const auto& entry:std::filesystem::directory_iterator(folder))entries.push_back(entry.path());
    CHECK(entries.size()==2);
    file.close();
    std::filesystem::remove_all(folder,ignored);
}

void test_file_tick_flushes_old_lines(){
    const auto folder=scratch_folder("tick");
    const auto path=folder/"hands.log";
    LogFile file;file.open(path,1u<<20);
    file.append(LOG_INFO,"waiting");
    file.tick();
    CHECK(read_text(path).empty());
    const double start=monotonic_seconds();
    while(monotonic_seconds()-start<1.05)std::this_thread::sleep_for(std::chrono::milliseconds(20));
    file.tick();
    CHECK(read_text(path)=="waiting\r\n");
    file.close();
    std::error_code ignored;std::filesystem::remove_all(folder,ignored);
}

void test_file_is_thread_safe(){
    const auto folder=scratch_folder("threads");
    const auto path=folder/"hands.log";
    LogFile file;file.open(path,64u<<20);
    EventLog log;log.set_level(LOG_DEBUG);
    log.set_sink([&](LogLevel level,const std::string& line){file.append(level,line);});
    std::vector<std::thread> threads;
    for(int t=0;t<4;++t)threads.emplace_back([&log,t]{
        for(int k=0;k<1500;++k)log.write(k%10==0?LOG_WARNING:LOG_DEBUG,t%2,"THREAD_LINE","thread="+std::to_string(t)+" index="+std::to_string(k));
    });
    for(auto& thread:threads)thread.join();
    file.close();
    const std::string text=read_text(path);
    CHECK(count_lines(text)==6000);
    std::istringstream lines(text);
    std::string line;
    bool intact=true;
    while(std::getline(lines,line))
        if(line.size()<40||line.find("THREAD_LINE thread=")==std::string::npos||line.back()!='\r')intact=false;
    CHECK(intact);
    std::error_code ignored;std::filesystem::remove_all(folder,ignored);
}

void test_unwritable_location_is_harmless(){
    LogFile file;
    CHECK(!file.open(std::filesystem::path("/nonexistent_gtavxr_folder")/"x"/"hands.log",8192));
    bool threw=false;
    try{
        file.append(LOG_ERROR,"lost");
        file.tick();
        file.flush();
    }catch(...){threw=true;}
    CHECK(!threw&&file.dropped_bytes()>0);
}

}

int main(){
    test_settings_accept_every_level();
    test_levels_filter_lines();
    test_line_format_has_time_level_and_hand();
    test_observer_has_its_own_level();
    test_failing_sink_never_throws();
    test_throttle_limits_repeats_and_reports_count();
    test_file_flushes_warnings_at_once_and_buffers_info();
    test_file_keeps_previous_session();
    test_deferred_file_writes_only_on_tick();
    test_append_keeps_the_current_file();
    test_file_size_is_bounded();
    test_file_tick_flushes_old_lines();
    test_file_is_thread_safe();
    test_unwritable_location_is_harmless();
    std::printf("%d checks, %d failures\n",checks,failures);
    return failures?1:0;
}
