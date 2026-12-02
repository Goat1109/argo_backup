#include "jpeg_preview.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <linux/videodev2.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <stdexcept>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <system_error>

extern "C" {
#include <libavcodec/bsf.h>
}

namespace {

constexpr unsigned int kWidth = 1280;
constexpr unsigned int kHeight = 720;
constexpr unsigned int kFps = 30;
constexpr size_t kMaxJpegSize = 8 * 1024 * 1024;

class AviJpeg {
public:
  AviJpeg() {
    const auto *filter = av_bsf_get_by_name("mjpeg2jpeg");
    if (!filter || av_bsf_alloc(filter, &context_) < 0) {
      throw std::runtime_error("unable to allocate the MJPEG-to-JPEG filter");
    }
    context_->par_in->codec_type = AVMEDIA_TYPE_VIDEO;
    context_->par_in->codec_id = AV_CODEC_ID_MJPEG;
    context_->time_base_in = {1, kFps};
    if (av_bsf_init(context_) < 0) {
      av_bsf_free(&context_);
      throw std::runtime_error("unable to initialize the MJPEG-to-JPEG filter");
    }
  }

  ~AviJpeg() {
    av_packet_unref(&output_);
    av_bsf_free(&context_);
  }

  bool normalize(std::vector<uint8_t> &frame) {
    // The Sunplus camera sends AVI1 with implicit Huffman tables. Insert a
    // standalone JPEG header while preserving the compressed scan data.
    if (frame.size() < 10 || frame[3] != 0xe0 ||
        std::memcmp(frame.data() + 6, "AVI1", 4) != 0) return true;

    AVPacket input{};
    input.data = frame.data();
    input.size = static_cast<int>(frame.size());
    if (av_bsf_send_packet(context_, &input) < 0 ||
        av_bsf_receive_packet(context_, &output_) < 0) {
      av_bsf_flush(context_);
      return false;
    }
    frame.assign(output_.data, output_.data + output_.size);
    av_packet_unref(&output_);
    return true;
  }

private:
  AVBSFContext *context_ = nullptr;
  AVPacket output_{};
};

class MjpegCapture {
public:
  ~MjpegCapture() {
    auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (streaming_) ioctl(fd_, VIDIOC_STREAMOFF, &type);
    for (const auto &buffer : buffers_) {
      if (buffer.data != MAP_FAILED) munmap(buffer.data, buffer.size);
    }
    if (fd_ >= 0) close(fd_);
  }

  void start(const std::string &device, const rclcpp::Logger &logger) {
    fd_ = open(device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) fail("open");
    v4l2_capability cap{};
    request(VIDIOC_QUERYCAP, &cap, "VIDIOC_QUERYCAP");
    const auto capabilities = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ?
        cap.device_caps : cap.capabilities;
    if (!(capabilities & V4L2_CAP_VIDEO_CAPTURE) || !(capabilities & V4L2_CAP_STREAMING)) {
      throw std::runtime_error("device does not support V4L2 capture and streaming");
    }

    v4l2_format format{};
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    format.fmt.pix.width = kWidth;
    format.fmt.pix.height = kHeight;
    format.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    format.fmt.pix.field = V4L2_FIELD_ANY;
    request(VIDIOC_S_FMT, &format, "VIDIOC_S_FMT");
    if (format.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG ||
        format.fmt.pix.width != kWidth || format.fmt.pix.height != kHeight) {
      throw std::runtime_error("device did not accept 1280x720 MJPEG");
    }
    v4l2_streamparm timing{};
    timing.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    timing.parm.capture.timeperframe = {1, kFps};
    request(VIDIOC_S_PARM, &timing, "VIDIOC_S_PARM");

    v4l2_requestbuffers allocation{};
    allocation.count = static_cast<unsigned int>(buffers_.size());
    allocation.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    allocation.memory = V4L2_MEMORY_MMAP;
    request(VIDIOC_REQBUFS, &allocation, "VIDIOC_REQBUFS");
    if (allocation.count < 2) throw std::runtime_error("insufficient V4L2 capture buffers");
    const auto count = std::min<size_t>(allocation.count, buffers_.size());
    for (unsigned int index = 0; index < count; ++index) {
      auto descriptor = capture_buffer();
      descriptor.index = index;
      request(VIDIOC_QUERYBUF, &descriptor, "VIDIOC_QUERYBUF");
      auto &buffer = buffers_[index];
      buffer.size = descriptor.length;
      buffer.data = mmap(nullptr, buffer.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd_,
                         descriptor.m.offset);
      if (buffer.data == MAP_FAILED) fail("mmap");
      request(VIDIOC_QBUF, &descriptor, "VIDIOC_QBUF");
    }

    auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    request(VIDIOC_STREAMON, &type, "VIDIOC_STREAMON");
    streaming_ = true;
    const auto period = timing.parm.capture.timeperframe;
    const double fps = period.numerator ? static_cast<double>(period.denominator) / period.numerator : 0;
    RCLCPP_INFO(logger, "Rear camera %s: 1280x720 MJPEG, driver reports %.1f fps", device.c_str(), fps);
  }

  bool read(std::vector<uint8_t> &jpeg) {
    pollfd device_event{fd_, POLLIN, 0};
    const int ready = poll(&device_event, 1, 1200);
    if (ready < 0 && errno == EINTR) return false;
    if (ready < 0) fail("poll");
    if (ready == 0) throw std::runtime_error("timed out waiting for a camera frame");
    if (device_event.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      throw std::runtime_error("camera stream disconnected");
    }

    auto descriptor = capture_buffer();
    if (call(VIDIOC_DQBUF, &descriptor) < 0) {
      if (errno == EAGAIN) return false;
      fail("VIDIOC_DQBUF");
    }
    const auto &buffer = buffers_.at(descriptor.index);
    const auto *bytes = static_cast<const uint8_t *>(buffer.data);
    const auto size = descriptor.bytesused;
    const bool valid = !(descriptor.flags & V4L2_BUF_FLAG_ERROR) &&
        buffer.data != MAP_FAILED && size > 3 && size <= kMaxJpegSize && size <= buffer.size &&
        bytes[0] == 0xff && bytes[1] == 0xd8 && bytes[2] == 0xff;
    if (valid) jpeg.assign(bytes, bytes + size);
    request(VIDIOC_QBUF, &descriptor, "VIDIOC_QBUF");
    return valid;
  }

private:
  struct Mapping {
    void *data = MAP_FAILED;
    size_t size = 0;
  };

  static v4l2_buffer capture_buffer() {
    v4l2_buffer descriptor{};
    descriptor.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    descriptor.memory = V4L2_MEMORY_MMAP;
    return descriptor;
  }

  int call(unsigned long command, void *data) {
    int result;
    do {
      result = ioctl(fd_, command, data);
    } while (result < 0 && errno == EINTR);
    return result;
  }

  void request(unsigned long command, void *data, const char *operation) {
    if (call(command, data) < 0) fail(operation);
  }

  [[noreturn]] static void fail(const char *operation) {
    throw std::system_error(errno, std::generic_category(), operation);
  }

  int fd_ = -1;
  bool streaming_ = false;
  std::array<Mapping, 4> buffers_;
};

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("rear_camera");
  const auto device = node->declare_parameter<std::string>(
      "device", "/dev/v4l/by-id/usb-Sunplus_IT_Co_FHD_Camera-video-index0");
  auto publisher = node->create_publisher<sensor_msgs::msg::CompressedImage>(
      "/camera/rear/image_raw/compressed", 5);
  JpegPreview preview("-rear");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto subscribed = [&] { return publisher->get_subscription_count() > 0; };

  while (rclcpp::ok()) {
    executor.spin_some();
    if (!subscribed()) {
      rclcpp::sleep_for(std::chrono::milliseconds(250));
      continue;
    }
    try {
      AviJpeg jpeg;
      MjpegCapture camera;
      camera.start(device, node->get_logger());
      while (rclcpp::ok() && subscribed()) {
        sensor_msgs::msg::CompressedImage frame;
        if (!camera.read(frame.data)) continue;
        if (!jpeg.normalize(frame.data)) continue;
        frame.header.stamp = node->now();
        frame.header.frame_id = "rear_camera_optical_frame";
        frame.format = "bgr8; jpeg compressed bgr8";
        publisher->publish(frame);
        preview.offer(std::move(frame.data));
      }
    } catch (const std::exception &error) {
      if (!rclcpp::ok()) break;
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 10000,
                           "Rear camera %s: %s. Waiting to reconnect.", device.c_str(), error.what());
      rclcpp::sleep_for(std::chrono::seconds(2));
    }
  }
  rclcpp::shutdown();
  return 0;
}
