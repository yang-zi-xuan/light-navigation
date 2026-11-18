#pragma once
// The arm outlet's local service: JSON datagrams on a Unix socket. Shared by the
// SDK process and the DDS-free simulator, so both speak exactly the same protocol.
#include "navigation_bridge/arm_outlet_core.hpp"
#include "navigation_bridge/unix_datagram_receiver.hpp"

#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <poll.h>

namespace navigation_bridge::arm {

constexpr std::size_t kMaxDatagram=60000;

inline std::int64_t steadyNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline std::int64_t wallNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

// Asks the navigation outlet for its status over its own socket. That status
// says whether the official controller is the one driven, whether it is in a
// walking state, and whether the operator has paused or taken over.
class OutletStatusClient {
public:
  explicit OutletStatusClient(std::string path) : path_(std::move(path)) {
    local_="/tmp/g1_arm_status_"+std::to_string(::getuid())+"_"+std::to_string(::getpid())+".sock";
  }
  ~OutletStatusClient(){close();}
  OutletStatusClient(const OutletStatusClient &)=delete;
  OutletStatusClient &operator=(const OutletStatusClient &)=delete;
  void query(std::int64_t now, ArmActivity activity = ArmActivity::Unreported) {
    if(!open())return;
    IpcCommand packet;packet.kind=IpcKind::Status;
    packet.reserved2=static_cast<std::uint16_t>(activity);
    packet.sequence=sequence_=std::max(sequence_+1,static_cast<std::uint64_t>(now));
    if(::send(fd_,&packet,sizeof(packet),MSG_DONTWAIT)!=static_cast<ssize_t>(sizeof(packet))&&
       errno!=EAGAIN&&errno!=EWOULDBLOCK)close();
  }
  // Newest valid status received since the last call.
  bool receive(IpcStatus &status) {
    bool any=false;
    while(fd_>=0) {
      IpcStatus packet;
      const auto size=::recv(fd_,&packet,sizeof(packet),MSG_DONTWAIT|MSG_TRUNC);
      if(size<0)break;
      if(size==static_cast<ssize_t>(sizeof(packet))&&validIpcStatus(packet)){status=packet;any=true;}
    }
    return any;
  }
private:
  bool open() {
    if(fd_>=0)return true;
    if(path_.empty()||path_.size()>=sizeof(sockaddr_un::sun_path))return false;
    fd_=::socket(AF_UNIX,SOCK_DGRAM|SOCK_CLOEXEC|SOCK_NONBLOCK,0);
    if(fd_<0)return false;
    ::unlink(local_.c_str());
    sockaddr_un local{};local.sun_family=AF_UNIX;std::memcpy(local.sun_path,local_.c_str(),local_.size()+1);
    sockaddr_un remote{};remote.sun_family=AF_UNIX;std::memcpy(remote.sun_path,path_.c_str(),path_.size()+1);
    if(::bind(fd_,reinterpret_cast<sockaddr *>(&local),sizeof(local))!=0){close();return false;}
    ::chmod(local_.c_str(),S_IRUSR|S_IWUSR);
    if(::connect(fd_,reinterpret_cast<sockaddr *>(&remote),sizeof(remote))!=0){close();return false;}
    return true;
  }
  void close(){if(fd_>=0)::close(fd_);fd_=-1;::unlink(local_.c_str());}
  std::string path_,local_;
  std::uint64_t sequence_{0};
  int fd_{-1};
};

inline void applyStatus(const IpcStatus &status,std::int64_t now,Conditions &conditions) {
  conditions.status_seen=true;conditions.status_ns=now;conditions.flags=status.flags;
  conditions.sink=status.sink;conditions.controller_state=status.controller_state;
  conditions.fsm_id=status.fsm_id;conditions.fsm_mode=status.fsm_mode;
}

// Answer every waiting request, or wait up to `timeout_ms` for one. `lock`
// guards the core and the state the callbacks of the process also touch.
template <typename Lock,typename Clock,typename Extra>
void serveRequests(int fd,int timeout_ms,ArmOutletCore &core,Lock &lock,const Feedback &feedback,
                   const Conditions &conditions,Clock clock,Extra extra) {
  pollfd descriptor{fd,POLLIN,0};
  if(::poll(&descriptor,1,timeout_ms)<=0||!(descriptor.revents&POLLIN))return;
  static thread_local std::vector<char> buffer(kMaxDatagram);
  for(int drained=0;drained<16;++drained) {
    sockaddr_un peer{};socklen_t peer_size=sizeof(peer);
    const auto bytes=::recvfrom(fd,buffer.data(),buffer.size(),MSG_DONTWAIT|MSG_TRUNC,
                                reinterpret_cast<sockaddr *>(&peer),&peer_size);
    if(bytes<0)break;
    Json::Value reply(Json::objectValue);
    Json::Value request;
    Json::CharReaderBuilder builder;std::string errors;
    std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
    if(bytes>static_cast<ssize_t>(buffer.size())) {
      reply["v"]=1;reply["ok"]=false;reply["error"]="arm_request_too_large";
    } else if(!reader->parse(buffer.data(),buffer.data()+bytes,&request,&errors)||!request.isObject()) {
      reply["v"]=1;reply["ok"]=false;reply["error"]="invalid_arm_request";
    } else {
      std::lock_guard<Lock> guard(lock);
      // `extra` may serve an operation of its own (the simulator's test controls).
      if(!extra(request,reply))reply=handle(core,request,feedback,conditions,clock(),wallNs());
    }
    // An unnamed client socket cannot be answered; clients always bind one.
    if(peer_size<=sizeof(sa_family_t))continue;
    const std::string text=compactJson(reply);
    ::sendto(fd,text.data(),text.size(),MSG_DONTWAIT,reinterpret_cast<sockaddr *>(&peer),peer_size);
  }
}

template <typename Lock>
void serveRequests(int fd,int timeout_ms,ArmOutletCore &core,Lock &lock,const Feedback &feedback,
                   const Conditions &conditions) {
  serveRequests(fd,timeout_ms,core,lock,feedback,conditions,steadyNs,[](const Json::Value &,Json::Value &){return false;});
}

}  // namespace navigation_bridge::arm
