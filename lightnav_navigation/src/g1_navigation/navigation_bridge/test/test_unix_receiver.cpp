#include "navigation_bridge/unix_datagram_receiver.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace
{

void check(bool condition, const char *message)
{
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    std::exit(1);
  }
}

struct TemporaryDirectory
{
  TemporaryDirectory()
  {
    char name[] = "/tmp/g1-unix-receiver-XXXXXX";
    char *created = ::mkdtemp(name);
    if (!created) {
      throw std::runtime_error(std::strerror(errno));
    }
    path = created;
  }

  ~TemporaryDirectory()
  {
    ::rmdir(path.c_str());
  }

  std::string path;
};

struct Socket
{
  Socket() : fd(::socket(AF_UNIX, SOCK_DGRAM, 0))
  {
    if (fd < 0) {
      throw std::runtime_error(std::strerror(errno));
    }
  }

  ~Socket()
  {
    ::close(fd);
  }

  void bind(const std::string &path) const
  {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    check(path.size() < sizeof(address.sun_path), "test socket path fits sun_path");
    std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
    check(::bind(fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) == 0,
          "test socket bind succeeds");
  }

  void send(const std::string &path, const char *text) const
  {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
    check(::sendto(fd, text, std::strlen(text), 0,
                   reinterpret_cast<const sockaddr *>(&address), sizeof(address)) > 0,
          "datagram reaches existing receiver");
  }

  int fd;
};

struct Identity
{
  dev_t device;
  ino_t inode;
};

Identity identity(const std::string &path)
{
  struct stat state{};
  check(::lstat(path.c_str(), &state) == 0, "path exists");
  return {state.st_dev, state.st_ino};
}

bool exists(const std::string &path)
{
  struct stat state{};
  return ::lstat(path.c_str(), &state) == 0;
}

void expect_rejected(const std::string &path)
{
  bool rejected = false;
  try {
    navigation_bridge::UnixDatagramReceiver duplicate(path);
  } catch (const std::exception &) {
    rejected = true;
  }
  check(rejected, "occupied path is rejected");
}

void check_receiver(const std::string &path, int fd)
{
  Socket sender;
  sender.send(path, "alive");
  pollfd pending{fd, POLLIN, 0};
  check(::poll(&pending, 1, 1000) == 1 && (pending.revents & POLLIN),
        "existing receiver remains reachable");
  char data[16]{};
  check(::recv(fd, data, sizeof(data), 0) == 5 && std::strcmp(data, "alive") == 0,
        "existing receiver receives intact datagram");
}

}  // namespace

int main()
{
  TemporaryDirectory directory;
  const std::string owned = directory.path + "/owned.sock";
  {
    navigation_bridge::UnixDatagramReceiver receiver(owned);
    const Identity before = identity(owned);
    expect_rejected(owned);
    const Identity after = identity(owned);
    check(before.device == after.device && before.inode == after.inode,
          "rejected instance preserves active socket inode");
    check_receiver(owned, receiver.fd());
  }
  check(!exists(owned), "receiver removes its own socket on destruction");

  const std::string regular = directory.path + "/regular";
  FILE *file = std::fopen(regular.c_str(), "w");
  check(file != nullptr, "test regular file created");
  std::fclose(file);
  const Identity regular_before = identity(regular);
  expect_rejected(regular);
  const Identity regular_after = identity(regular);
  check(regular_before.device == regular_after.device &&
        regular_before.inode == regular_after.inode, "regular file remains intact");
  ::unlink(regular.c_str());

  const std::string stale = directory.path + "/stale.sock";
  {
    Socket prior;
    prior.bind(stale);
  }
  const Identity stale_before = identity(stale);
  expect_rejected(stale);
  const Identity stale_after = identity(stale);
  check(stale_before.device == stale_after.device && stale_before.inode == stale_after.inode,
        "stale socket requires explicit cleanup");
  ::unlink(stale.c_str());

  const std::string replaced = directory.path + "/replaced.sock";
  const std::string moved = directory.path + "/moved.sock";
  std::unique_ptr<Socket> replacement;
  {
    navigation_bridge::UnixDatagramReceiver receiver(replaced);
    check(::rename(replaced.c_str(), moved.c_str()) == 0, "original socket moved aside");
    replacement = std::make_unique<Socket>();
    replacement->bind(replaced);
    const Identity before = identity(replaced);
    check(before.inode != identity(moved).inode, "replacement has a distinct inode");
  }
  check(exists(replaced), "receiver does not remove replacement socket");
  check(exists(moved), "receiver does not remove its socket at a new pathname");
  check_receiver(replaced, replacement->fd);
  replacement.reset();
  ::unlink(replaced.c_str());
  ::unlink(moved.c_str());
  std::cout << "Unix datagram receiver checks passed\n";
  return 0;
}
