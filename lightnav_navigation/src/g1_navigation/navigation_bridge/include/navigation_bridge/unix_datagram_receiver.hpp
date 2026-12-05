#pragma once
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace navigation_bridge {
// Claim before creating DDS. A previous owner or stale socket is never displaced.
class UnixDatagramReceiver {
public:
  explicit UnixDatagramReceiver(const std::string &path): path_(path) {
    sockaddr_un address{};
    if(path.empty() || path.size() >= sizeof(address.sun_path))
      throw std::invalid_argument("invalid SDK bridge socket path");
    fd_ = ::socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if(fd_ < 0) throw std::runtime_error("cannot create SDK bridge socket");
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, path.c_str(), path.size()+1);
    if(::bind(fd_, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) != 0){
      const std::string error = std::strerror(errno);
      ::close(fd_); fd_ = -1;
      throw std::runtime_error("cannot claim SDK bridge socket " + path + ": " + error +
        "; existing path preserved; inspect its owner before removing a stale socket");
    }
    if(::lstat(path.c_str(), &owned_) != 0){
      ::close(fd_); fd_ = -1;
      throw std::runtime_error("SDK bridge socket disappeared during startup");
    }
    ::chmod(path.c_str(), S_IRUSR | S_IWUSR);
  }
  ~UnixDatagramReceiver(){
    if(fd_ >= 0) ::close(fd_);
    struct stat current{};
    if(::lstat(path_.c_str(), &current) == 0 &&
       current.st_dev == owned_.st_dev && current.st_ino == owned_.st_ino)
      ::unlink(path_.c_str());
  }
  UnixDatagramReceiver(const UnixDatagramReceiver&) = delete;
  UnixDatagramReceiver& operator=(const UnixDatagramReceiver&) = delete;
  int fd() const {return fd_;}
private:
  std::string path_;
  int fd_{-1};
  struct stat owned_{};
};
}  // namespace navigation_bridge
