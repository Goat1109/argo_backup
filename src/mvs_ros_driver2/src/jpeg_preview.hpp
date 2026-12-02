#pragma once

#include <arpa/inet.h>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <string>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

// Sends the latest already-encoded frame to the local dashboard. The writer
// runs separately, so a slow viewer cannot block the recording publisher.
class JpegPreview {
public:
  explicit JpegPreview(const char *socket_suffix = "") {
    const char *domain_env = std::getenv("ROS_DOMAIN_ID");
    const std::string domain = domain_env && *domain_env ? domain_env : "0";
    if (domain.find_first_not_of("0123456789") != std::string::npos) return;

    const std::string directory = "/tmp/argo-camera-preview-" + std::to_string(getuid());
    if (mkdir(directory.c_str(), 0700) < 0 && errno != EEXIST) return;
    struct stat info{};
    if (lstat(directory.c_str(), &info) < 0 || !S_ISDIR(info.st_mode) ||
        info.st_uid != getuid() || (info.st_mode & 0077)) return;

    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    path_ = directory + "/" + domain + socket_suffix + ".sock";
    if (path_.size() >= sizeof(address.sun_path)) return;
    std::memcpy(address.sun_path, path_.c_str(), path_.size() + 1);
    lock_ = open((path_ + ".lock").c_str(), O_CREAT | O_CLOEXEC | O_NOFOLLOW | O_RDWR, 0600);
    if (lock_ < 0 || flock(lock_, LOCK_EX | LOCK_NB) < 0) return;
    owns_path_ = true;
    unlink(path_.c_str());
    listener_ = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (listener_ < 0 || bind(listener_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0 ||
        chmod(path_.c_str(), 0600) < 0 || listen(listener_, 1) < 0) return;

    try {
      worker_ = std::thread(&JpegPreview::serve, this);
    } catch (const std::system_error &) {
      // Preview availability must not affect camera startup or recording.
      close(listener_);
      listener_ = -1;
    }
  }

  ~JpegPreview() {
    stopping_ = true;
    wake_.notify_one();
    if (worker_.joinable()) worker_.join();
    if (listener_ >= 0) close(listener_);
    if (owns_path_) unlink(path_.c_str());
    if (lock_ >= 0) close(lock_);
  }

  void offer(const uint8_t *data, size_t size) {
    if (watching_ && size > 0 && size <= 8 * 1024 * 1024) {
      offer(std::vector<uint8_t>(data, data + size));
    }
  }

  void offer(std::vector<uint8_t> &&jpeg) {
    if (!watching_ || jpeg.empty() || jpeg.size() > 8 * 1024 * 1024) return;
    {
      std::unique_lock<std::mutex> guard(mutex_, std::try_to_lock);
      if (!guard.owns_lock() || !watching_) return;
      latest_ = std::move(jpeg);
    }
    wake_.notify_one();
  }

private:
  bool send_all(int client, const void *bytes, size_t size) {
    const auto *data = static_cast<const uint8_t *>(bytes);
    while (size && !stopping_) {
      const ssize_t count = send(client, data, size, MSG_NOSIGNAL);
      if (count < 0 && errno == EINTR) continue;
      if (count <= 0) return false;
      data += count;
      size -= count;
    }
    return size == 0;
  }

  void serve() {
    pollfd event{listener_, POLLIN, 0};
    while (!stopping_) {
      if (poll(&event, 1, 150) <= 0 || !(event.revents & POLLIN)) continue;
      const int client = accept4(listener_, nullptr, nullptr, SOCK_CLOEXEC);
      if (client < 0) continue;
      const timeval timeout{0, 350000};
      if (setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) < 0) {
        close(client);
        continue;
      }
      {
        std::lock_guard<std::mutex> guard(mutex_);
        latest_.clear();
        watching_ = true;
      }
      while (!stopping_) {
        std::vector<uint8_t> jpeg;
        {
          std::unique_lock<std::mutex> guard(mutex_);
          if (!wake_.wait_for(guard, std::chrono::milliseconds(1300),
                              [this] { return stopping_ || !latest_.empty(); }) || stopping_) break;
          jpeg.swap(latest_);
        }
        const uint32_t size = htonl(static_cast<uint32_t>(jpeg.size()));
        if (!send_all(client, &size, sizeof(size)) || !send_all(client, jpeg.data(), jpeg.size())) break;
      }
      {
        std::lock_guard<std::mutex> guard(mutex_);
        watching_ = false;
        latest_.clear();
      }
      close(client);
    }
  }

  std::string path_;
  bool owns_path_ = false;
  int lock_ = -1;
  int listener_ = -1;
  std::atomic<bool> stopping_{false};
  std::atomic<bool> watching_{false};
  std::mutex mutex_;
  std::condition_variable wake_;
  std::vector<uint8_t> latest_;
  std::thread worker_;
};
