#pragma once
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <unistd.h>

namespace fs = std::filesystem;

template<class T> void pack(std::vector<char>& row,const T& value) {
    const char* bytes=reinterpret_cast<const char*>(&value);
    row.insert(row.end(),bytes,bytes+sizeof(value));
}
inline void packFloats(std::vector<char>& row,const float* data,size_t count) {
    const char* bytes=reinterpret_cast<const char*>(data);
    row.insert(row.end(),bytes,bytes+count*sizeof(float));
}

class Recorder {
    struct Slot { std::vector<char> bytes; };
    static constexpr size_t capacity_=128;
    static constexpr size_t segment_bytes_=256*1024*1024;
    std::vector<Slot> queue_{capacity_};
    std::atomic<size_t> written_{0},read_{0};
    std::atomic<bool> stopping_{false},failed_{false};
    std::thread worker_;
    fs::path directory_;
    int fd_=-1;
    size_t part_=0,part_size_=0;
    uint64_t dropped_=0;

    static void writeAll(int fd,const void* data,size_t count) {
        auto* p=static_cast<const char*>(data);
        while(count) {
            ssize_t n=::write(fd,p,count);
            if(n<0 && errno==EINTR)continue;
            if(n<=0)throw std::runtime_error("Recording write failed: "+std::to_string(errno));
            p+=n;count-=size_t(n);
        }
    }
    void sync() {
        if(fd_>=0 && ::fdatasync(fd_)!=0)throw std::runtime_error("Recording sync failed: "+std::to_string(errno));
    }
    void openPart() {
        std::ostringstream name;name<<"data_"<<std::setw(6)<<std::setfill('0')<<part_++<<".bin";
        fd_=::open((directory_/name.str()).c_str(),O_WRONLY|O_CREAT|O_EXCL,0644);
        if(fd_<0)throw std::runtime_error("Cannot create recording segment: "+std::to_string(errno));
        const char magic[8]={'G','1','P','K','T','0','0','2'};
        writeAll(fd_,magic,sizeof(magic));part_size_=sizeof(magic);
    }
    void loop() {
        try {
            openPart();
            auto last_sync=std::chrono::steady_clock::now();
            while(!stopping_.load() || read_.load()!=written_.load()) {
                auto r=read_.load(std::memory_order_relaxed);
                if(r==written_.load(std::memory_order_acquire)) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                    continue;
                }
                const auto& row=queue_[r%capacity_].bytes;
                if(part_size_+sizeof(uint32_t)+row.size()>segment_bytes_) {
                    sync();::close(fd_);fd_=-1;openPart();
                }
                uint32_t length=uint32_t(row.size());
                writeAll(fd_,&length,sizeof(length));
                writeAll(fd_,row.data(),row.size());
                part_size_+=sizeof(length)+row.size();
                read_.store(r+1,std::memory_order_release);
                auto now=std::chrono::steady_clock::now();
                if(now-last_sync>=std::chrono::milliseconds(200)) {sync();last_sync=now;}
            }
            sync();
        } catch(const std::exception& e) {
            failed_=true;
            std::cerr<<e.what()<<std::endl;
        }
        if(fd_>=0)::close(fd_);
    }
public:
    Recorder(const fs::path& directory,size_t maximum_row):directory_(directory) {
        if(fs::exists(directory_))throw std::runtime_error("Recording directory already exists: "+directory_.string());
        fs::create_directories(directory_);
        for(auto& slot:queue_) {slot.bytes.resize(maximum_row);slot.bytes.clear();}
        worker_=std::thread([this]{loop();});
    }
    Recorder(const Recorder&)=delete;
    ~Recorder() {
        stopping_=true;
        worker_.join();
        std::cout<<"Recording: "<<directory_<<" dropped="<<dropped_<<" write_failed="<<failed_.load()<<std::endl;
    }
    bool add(const std::vector<char>& row) {
        auto w=written_.load(std::memory_order_relaxed);
        if(failed_ || w-read_.load(std::memory_order_acquire)==capacity_) {++dropped_;return false;}
        auto& slot=queue_[w%capacity_].bytes;
        if(row.size()>slot.capacity()) {++dropped_;return false;}
        slot.assign(row.begin(),row.end());
        written_.store(w+1,std::memory_order_release);
        return true;
    }
};
