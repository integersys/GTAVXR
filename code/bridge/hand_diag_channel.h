#pragma once
#include "hand_diagnostics.h"
#include <atomic>
#include <cstdint>
#include <cstring>
#include <string>
#ifdef _WIN32
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#endif

namespace gx_diag {

constexpr uint32_t kChannelMagic=0x43444758u;
constexpr uint32_t kChannelVersion=1;
constexpr uint64_t kReaderTimeoutMicros=2000000;
constexpr uint64_t kWriterStaleMicros=1500000;
constexpr uint64_t kWriterTakeoverMicros=3000000;

#ifdef _WIN32
using ChannelName=std::wstring;
inline ChannelName default_channel_name(){return L"Local\\GTAVXR_HandDiagnostics_v1";}
inline uint32_t process_id(){return uint32_t(GetCurrentProcessId());}
inline uint64_t channel_micros(){
    static const LONGLONG frequency=[]{LARGE_INTEGER f;QueryPerformanceFrequency(&f);return f.QuadPart;}();
    LARGE_INTEGER counter;QueryPerformanceCounter(&counter);
    return frequency>0?uint64_t(counter.QuadPart/frequency)*1000000ull+uint64_t(counter.QuadPart%frequency)*1000000ull/uint64_t(frequency):0;
}
#else
using ChannelName=std::string;
inline ChannelName default_channel_name(){return "/gtavxr_hand_diagnostics_v1";}
inline uint32_t process_id(){return uint32_t(getpid());}
inline uint64_t channel_micros(){
    timespec now{};
    clock_gettime(CLOCK_MONOTONIC,&now);
    return uint64_t(now.tv_sec)*1000000ull+uint64_t(now.tv_nsec)/1000ull;
}
#endif

struct ChannelHeader {
    uint32_t magic;
    uint32_t version;
    uint32_t frameSize;
    uint32_t sequence;
    uint32_t writerToken;
    uint32_t writerPid;
    uint32_t readerPid;
    uint32_t reserved;
    uint64_t writerHeartbeat;
    uint64_t readerHeartbeat;
    uint64_t publishCount;
    uint64_t reserved2;
};

struct ChannelBlock {
    ChannelHeader header;
    Frame frame;
};

static_assert(sizeof(ChannelHeader)==64,"channel header layout changed");
static_assert(sizeof(Frame)%sizeof(uint64_t)==0,"frame must copy as whole words");

template<class T> std::atomic_ref<T> shared(T& value){return std::atomic_ref<T>(value);}

class SharedRegion {
    ChannelBlock* block=nullptr;
#ifdef _WIN32
    HANDLE mapping=nullptr;
#else
    int descriptor=-1;
#endif
public:
    SharedRegion()=default;
    SharedRegion(const SharedRegion&)=delete;
    SharedRegion& operator=(const SharedRegion&)=delete;
    ~SharedRegion(){close();}

    bool open(const ChannelName& name){
        close();
#ifdef _WIN32
        mapping=CreateFileMappingW(INVALID_HANDLE_VALUE,nullptr,PAGE_READWRITE,0,DWORD(sizeof(ChannelBlock)),name.c_str());
        if(!mapping)return false;
        void* view=MapViewOfFile(mapping,FILE_MAP_READ|FILE_MAP_WRITE,0,0,sizeof(ChannelBlock));
        if(!view){CloseHandle(mapping);mapping=nullptr;return false;}
        block=static_cast<ChannelBlock*>(view);
#else
        descriptor=shm_open(name.c_str(),O_RDWR|O_CREAT,0600);
        if(descriptor<0)return false;
        struct stat info{};
        if(fstat(descriptor,&info)!=0){close();return false;}
        if(info.st_size==0&&ftruncate(descriptor,off_t(sizeof(ChannelBlock)))!=0){close();return false;}
        if(info.st_size!=0&&size_t(info.st_size)<sizeof(ChannelBlock)){close();return false;}
        void* view=mmap(nullptr,sizeof(ChannelBlock),PROT_READ|PROT_WRITE,MAP_SHARED,descriptor,0);
        if(view==MAP_FAILED){close();return false;}
        block=static_cast<ChannelBlock*>(view);
#endif
        ChannelHeader& h=block->header;
        if(shared(h.magic).load(std::memory_order_acquire)==0){
            shared(h.version).store(kChannelVersion,std::memory_order_relaxed);
            shared(h.frameSize).store(uint32_t(sizeof(Frame)),std::memory_order_relaxed);
            uint32_t expected=0;
            shared(h.magic).compare_exchange_strong(expected,kChannelMagic,std::memory_order_release);
        }
        return true;
    }

    void close(){
#ifdef _WIN32
        if(block)UnmapViewOfFile(block);
        if(mapping)CloseHandle(mapping);
        mapping=nullptr;
#else
        if(block)munmap(block,sizeof(ChannelBlock));
        if(descriptor>=0)::close(descriptor);
        descriptor=-1;
#endif
        block=nullptr;
    }

    bool compatible()const{
        if(!block)return false;
        const ChannelHeader& h=block->header;
        return shared(const_cast<uint32_t&>(h.magic)).load(std::memory_order_acquire)==kChannelMagic&&
            shared(const_cast<uint32_t&>(h.version)).load(std::memory_order_relaxed)==kChannelVersion&&
            shared(const_cast<uint32_t&>(h.frameSize)).load(std::memory_order_relaxed)==sizeof(Frame);
    }

    ChannelBlock* get()const{return block;}
    bool is_open()const{return block!=nullptr;}

    static void remove(const ChannelName& name){
#ifdef _WIN32
        (void)name;
#else
        shm_unlink(name.c_str());
#endif
    }
};

inline void copy_words_in(Frame& target,const Frame& source){
    uint64_t* out=reinterpret_cast<uint64_t*>(&target);
    const uint64_t* in=reinterpret_cast<const uint64_t*>(&source);
    for(size_t k=0;k<sizeof(Frame)/sizeof(uint64_t);++k)shared(out[k]).store(in[k],std::memory_order_relaxed);
}

inline void copy_words_out(Frame& target,Frame& source){
    uint64_t* out=reinterpret_cast<uint64_t*>(&target);
    uint64_t* in=reinterpret_cast<uint64_t*>(&source);
    for(size_t k=0;k<sizeof(Frame)/sizeof(uint64_t);++k)out[k]=shared(in[k]).load(std::memory_order_relaxed);
}

inline uint32_t next_writer_token(){
    static std::atomic<uint32_t> counter{0};
    const uint32_t token=(process_id()<<8)^(counter.fetch_add(1)+1u);
    return token?token:1u;
}

class ChannelWriter {
    SharedRegion region;
    uint32_t token=next_writer_token();
    bool owner=false;
    bool readerSeen=false;
    uint64_t published=0;

public:
    bool open(const ChannelName& name){
        owner=false;readerSeen=false;
        if(!region.open(name))return false;
        if(!region.compatible()){region.close();return false;}
        return true;
    }
    bool is_open()const{return region.is_open();}

    void close(){
        if(region.is_open()&&owner){
            ChannelHeader& h=region.get()->header;
            uint32_t expected=token;
            if(shared(h.writerToken).compare_exchange_strong(expected,0u,std::memory_order_acq_rel))
                shared(h.writerHeartbeat).store(0,std::memory_order_release);
        }
        owner=false;
        region.close();
    }

    ~ChannelWriter(){close();}

    bool claim(uint64_t now){
        if(!region.is_open()||!region.compatible())return false;
        ChannelHeader& h=region.get()->header;
        uint32_t current=shared(h.writerToken).load(std::memory_order_acquire);
        if(current==token){owner=true;return true;}
        const uint64_t beat=shared(h.writerHeartbeat).load(std::memory_order_acquire);
        const bool free=current==0||beat==0||(now>beat&&now-beat>kWriterTakeoverMicros);
        if(!free){owner=false;return false;}
        if(!shared(h.writerToken).compare_exchange_strong(current,token,std::memory_order_acq_rel)){owner=false;return false;}
        shared(h.writerPid).store(process_id(),std::memory_order_relaxed);
        shared(h.writerHeartbeat).store(now?now:1,std::memory_order_release);
        owner=true;
        return true;
    }

    bool owns()const{return owner;}

    void heartbeat(uint64_t now){
        if(!claim(now))return;
        shared(region.get()->header.writerHeartbeat).store(now?now:1,std::memory_order_release);
    }

    bool reader_present(uint64_t now){
        if(!region.is_open())return false;
        const uint64_t beat=shared(region.get()->header.readerHeartbeat).load(std::memory_order_acquire);
        readerSeen=beat!=0&&now>=beat&&now-beat<=kReaderTimeoutMicros;
        return readerSeen;
    }

    uint32_t reader_pid(){
        return region.is_open()?shared(region.get()->header.readerPid).load(std::memory_order_relaxed):0;
    }

    bool publish(const Frame& frame,uint64_t now){
        if(!claim(now))return false;
        ChannelBlock* b=region.get();
        ChannelHeader& h=b->header;
        const uint32_t sequence=shared(h.sequence).load(std::memory_order_relaxed);
        const uint32_t writing=(sequence|1u)+((sequence&1u)?2u:0u);
        shared(h.sequence).store(writing,std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        copy_words_in(b->frame,frame);
        shared(b->frame.producerPid).store(process_id(),std::memory_order_relaxed);
        shared(h.sequence).store(writing+1u,std::memory_order_release);
        shared(h.writerHeartbeat).store(now?now:1,std::memory_order_release);
        shared(h.publishCount).fetch_add(1,std::memory_order_relaxed);
        ++published;
        return true;
    }

    uint64_t published_frames()const{return published;}
};

enum ReadStatus {
    READ_UNAVAILABLE,READ_VERSION_MISMATCH,READ_NO_PRODUCER,READ_BUSY,READ_STALE,READ_UNCHANGED,READ_OK
};

inline const char* read_status_name(ReadStatus status){
    switch(status){
    case READ_UNAVAILABLE:return "channel unavailable";
    case READ_VERSION_MISMATCH:return "version mismatch";
    case READ_NO_PRODUCER:return "waiting for GTAVXR";
    case READ_BUSY:return "busy";
    case READ_STALE:return "producer stopped";
    case READ_UNCHANGED:return "connected";
    case READ_OK:return "connected";
    }
    return "unknown";
}

struct ChannelInfo {
    uint32_t writerPid=0;
    uint64_t heartbeatAgeMicros=0;
    uint64_t publishCount=0;
};

class ChannelReader {
    SharedRegion region;
    ChannelName channel;
    uint32_t lastSequence=0;
    bool haveFrame=false;

public:
    bool open(const ChannelName& name){channel=name;lastSequence=0;haveFrame=false;return region.open(name);}
    bool is_open()const{return region.is_open();}
    void close(){
        if(region.is_open())shared(region.get()->header.readerHeartbeat).store(0,std::memory_order_release);
        region.close();
    }
    ~ChannelReader(){close();}

    void touch(uint64_t now){
        if(!region.is_open())return;
        ChannelHeader& h=region.get()->header;
        shared(h.readerPid).store(process_id(),std::memory_order_relaxed);
        shared(h.readerHeartbeat).store(now?now:1,std::memory_order_release);
    }

    ReadStatus read(Frame& out,uint64_t now,ChannelInfo* info=nullptr){
        if(!region.is_open()&&!open(channel))return READ_UNAVAILABLE;
        if(!region.compatible())return READ_VERSION_MISMATCH;
        touch(now);
        ChannelBlock* b=region.get();
        ChannelHeader& h=b->header;
        const uint32_t token=shared(h.writerToken).load(std::memory_order_acquire);
        const uint64_t beat=shared(h.writerHeartbeat).load(std::memory_order_acquire);
        if(info){
            info->writerPid=shared(h.writerPid).load(std::memory_order_relaxed);
            info->heartbeatAgeMicros=beat&&now>=beat?now-beat:0;
            info->publishCount=shared(h.publishCount).load(std::memory_order_relaxed);
        }
        if(token==0||beat==0)return READ_NO_PRODUCER;
        const bool stale=now>beat&&now-beat>kWriterStaleMicros;
        for(int attempt=0;attempt<8;++attempt){
            const uint32_t before=shared(h.sequence).load(std::memory_order_acquire);
            if(before&1u)continue;
            if(before==0)return stale?READ_STALE:READ_NO_PRODUCER;
            if(haveFrame&&before==lastSequence)return stale?READ_STALE:READ_UNCHANGED;
            copy_words_out(out,b->frame);
            std::atomic_thread_fence(std::memory_order_acquire);
            const uint32_t after=shared(h.sequence).load(std::memory_order_relaxed);
            if(before!=after)continue;
            if(out.magic!=kMagic||out.version!=kVersion||out.size!=sizeof(Frame))return READ_VERSION_MISMATCH;
            lastSequence=before;
            haveFrame=true;
            return stale?READ_STALE:READ_OK;
        }
        return READ_BUSY;
    }
};

}
