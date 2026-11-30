#pragma once
#include "hand_log.h"
#include <cstdio>
#include <filesystem>
#include <mutex>
#include <string>
#include <system_error>

namespace gx_hands {

class LogFile {
    std::mutex mutex;
    std::FILE* file=nullptr;
    std::filesystem::path path;
    std::filesystem::path previousPath;
    std::string buffer;
    uint64_t size=0;
    uint64_t maxBytes=4u<<20;
    double lastFlush=0;
    uint64_t rotations=0;
    uint64_t dropped=0;
    bool opened=false;
    bool deferred=false;
    bool urgent=false;

    static constexpr size_t kFlushBytes=16384;
    static constexpr size_t kBufferLimit=262144;
    static constexpr double kFlushSeconds=1.0;

    static std::FILE* open_file(const std::filesystem::path& target,bool append){
#ifdef _WIN32
        return _wfopen(target.c_str(),append?L"ab":L"wb");
#else
        return std::fopen(target.c_str(),append?"ab":"wb");
#endif
    }

    void move_to_previous(){
        std::error_code ignored;
        std::filesystem::remove(previousPath,ignored);
        std::filesystem::rename(path,previousPath,ignored);
    }

    void start_file(){
        file=open_file(path,false);
        size=0;
    }

    void rotate_locked(){
        if(file){std::fclose(file);file=nullptr;}
        move_to_previous();
        ++rotations;
        start_file();
        if(file){
            const std::string notice=format_line(LOG_INFO,-1,"LOG_ROTATED","count="+std::to_string(rotations))+"\r\n";
            size+=std::fwrite(notice.data(),1,notice.size(),file);
        }
    }

    void flush_locked(){
        lastFlush=monotonic_seconds();
        urgent=false;
        if(buffer.empty())return;
        if(!file){dropped+=buffer.size();buffer.clear();return;}
        if(size+buffer.size()>maxBytes&&size>0)rotate_locked();
        if(!file){dropped+=buffer.size();buffer.clear();return;}
        size+=std::fwrite(buffer.data(),1,buffer.size(),file);
        std::fflush(file);
        buffer.clear();
    }

public:
    LogFile()=default;
    LogFile(const LogFile&)=delete;
    LogFile& operator=(const LogFile&)=delete;
    ~LogFile(){close();}

    static std::filesystem::path previous_path_for(const std::filesystem::path& target){
        std::filesystem::path previous=target;
        previous.replace_extension();
        previous+=".previous";
        previous+=target.extension();
        return previous;
    }

    bool open(const std::filesystem::path& target,uint64_t limitBytes,bool append=false){
        std::lock_guard<std::mutex> guard(mutex);
        if(file){std::fclose(file);file=nullptr;}
        path=target;
        previousPath=previous_path_for(target);
        maxBytes=limitBytes<4096?4096:limitBytes;
        std::error_code ignored;
        if(append){
            file=open_file(path,true);
            const auto existing=std::filesystem::file_size(path,ignored);
            size=ignored?0:uint64_t(existing);
        }else{
            if(std::filesystem::exists(path,ignored))move_to_previous();
            start_file();
        }
        opened=file!=nullptr;
        lastFlush=monotonic_seconds();
        return opened;
    }

    void set_deferred(bool value){
        std::lock_guard<std::mutex> guard(mutex);
        deferred=value;
    }

    void set_limit(uint64_t limitBytes){
        std::lock_guard<std::mutex> guard(mutex);
        maxBytes=limitBytes<4096?4096:limitBytes;
    }

    void append(LogLevel level,const std::string& line){
        std::lock_guard<std::mutex> guard(mutex);
        if(buffer.size()+line.size()+2>kBufferLimit){dropped+=line.size()+2;return;}
        buffer+=line;
        buffer+="\r\n";
        const bool important=level<=LOG_WARNING;
        if(deferred){urgent=urgent||important||buffer.size()>=kFlushBytes;return;}
        if(important||buffer.size()>=kFlushBytes)flush_locked();
    }

    void tick(){
        std::unique_lock<std::mutex> guard(mutex,std::try_to_lock);
        if(!guard.owns_lock()||buffer.empty())return;
        if(urgent||monotonic_seconds()-lastFlush>=kFlushSeconds)flush_locked();
    }

    void flush(){
        std::lock_guard<std::mutex> guard(mutex);
        flush_locked();
    }

    void close(){
        std::lock_guard<std::mutex> guard(mutex);
        flush_locked();
        if(file){std::fclose(file);file=nullptr;}
        opened=false;
    }

    bool is_open(){std::lock_guard<std::mutex> guard(mutex);return file!=nullptr;}
    uint64_t current_size(){std::lock_guard<std::mutex> guard(mutex);return size;}
    uint64_t rotation_count(){std::lock_guard<std::mutex> guard(mutex);return rotations;}
    uint64_t dropped_bytes(){std::lock_guard<std::mutex> guard(mutex);return dropped;}
    std::filesystem::path location(){std::lock_guard<std::mutex> guard(mutex);return path;}
};

}
