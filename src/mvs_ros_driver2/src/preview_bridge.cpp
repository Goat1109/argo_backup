#include "jpeg_preview.hpp"

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

struct CameraTransport {
  JpegPreview preview;
  rclcpp::SerializedMessage message;
};

template <typename Image>
const uint8_t *serialize(CameraTransport &transport, const Image &image, size_t *size) {
  rclcpp::Serialization<Image> serialization;
  serialization.serialize_message(&image, &transport.message);
  const auto &data = transport.message.get_rcl_serialized_message();
  *size = data.buffer_length;
  return data.buffer;
}

extern "C" CameraTransport *argo_camera_open() noexcept {
  try {
    return new CameraTransport();
  } catch (...) {
    return nullptr;
  }
}

extern "C" const uint8_t *argo_camera_jpeg(CameraTransport *transport, const uint8_t *data,
                                            size_t size, int32_t seconds, uint32_t nanoseconds,
                                            size_t *length) noexcept {
  try {
    sensor_msgs::msg::CompressedImage image;
    image.header.stamp.sec = seconds;
    image.header.stamp.nanosec = nanoseconds;
    image.format = "bgr8; jpeg compressed bgr8";
    image.data.assign(data, data + size);
    return serialize(*transport, image, length);
  } catch (...) {
    return nullptr;
  }
}

extern "C" const uint8_t *argo_camera_rgb(CameraTransport *transport, const uint8_t *data,
                                           size_t size, int32_t seconds, uint32_t nanoseconds,
                                           uint32_t width, uint32_t height, size_t *length) noexcept {
  try {
    sensor_msgs::msg::Image image;
    image.header.stamp.sec = seconds;
    image.header.stamp.nanosec = nanoseconds;
    image.width = width;
    image.height = height;
    image.step = width * 3;
    image.encoding = "rgb8";
    image.data.assign(data, data + size);
    return serialize(*transport, image, length);
  } catch (...) {
    return nullptr;
  }
}

extern "C" void argo_preview_frame(CameraTransport *transport, const uint8_t *data,
                                    size_t size) noexcept {
  try {
    transport->preview.offer(data, size);
  } catch (...) {
    // This delivery path is optional for a recording publisher.
  }
}

extern "C" void argo_camera_close(CameraTransport *transport) noexcept {
  delete transport;
}
