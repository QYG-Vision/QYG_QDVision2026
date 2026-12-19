#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace hik_camera
{
// 仅处理显示副本，原图的方向、分辨率和时间戳不变。
class CameraPreview : public rclcpp::Node
{
  using Image = sensor_msgs::msg::Image;
  using CompressedImage = sensor_msgs::msg::CompressedImage;

public:
  explicit CameraPreview(const rclcpp::NodeOptions & options)
  : Node("camera_preview", options)
  {
    rotate_180_ = declare_parameter<bool>("rotate_180", false);
    const int quality = declare_parameter<int>("jpeg_quality", 70);
    if (quality < 1 || quality > 100) {
      throw std::invalid_argument("jpeg_quality must be between 1 and 100");
    }
    jpeg_options_ = {cv::IMWRITE_JPEG_QUALITY, quality};
    const int max_fps = declare_parameter<int>("max_fps", 0);
    if (max_fps > 0) {
      preview_interval_ = std::chrono::nanoseconds(1000000000LL / max_fps);
    }
    auto qos = rclcpp::SensorDataQoS().keep_last(1);
    preview_ = create_publisher<CompressedImage>("camera_preview/compressed", qos);
    input_ = create_subscription<Image>(
      "image_raw", qos, [this](Image::ConstSharedPtr frame) { publishPreview(*frame); });
  }

private:
  /** @brief 按需编码半宽半高的 JPEG，沿用采集时间戳。 */
  void publishPreview(const Image & frame)
  {
    if (preview_->get_subscription_count() == 0 &&
        preview_->get_intra_process_subscription_count() == 0) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now < next_preview_) {
      return;
    }
    // 不排队等待。允许采集周期轻微抖动，长时间停顿后也不补发旧帧。
    next_preview_ += preview_interval_;
    if (next_preview_ <= now) {
      next_preview_ = now + preview_interval_;
    }
    if (frame.encoding != sensor_msgs::image_encodings::RGB8 ||
        frame.width < 2 || frame.height < 2 || frame.step < 3ULL * frame.width ||
        frame.data.size() < static_cast<size_t>(frame.step) * frame.height) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid RGB8 preview frame");
      return;
    }
    try {
      // OpenCV 的外部缓冲区构造函数接受非 const 指针，后续只读原图。
      const cv::Mat rgb(frame.height, frame.width, CV_8UC3,
                        const_cast<uint8_t *>(frame.data.data()), frame.step);
      cv::resize(rgb, small_rgb_, cv::Size(frame.width / 2, frame.height / 2),
                 0, 0, cv::INTER_AREA);
      if (rotate_180_) {
        cv::flip(small_rgb_, small_rgb_, -1);
      }
      cv::cvtColor(small_rgb_, small_bgr_, cv::COLOR_RGB2BGR);
      auto output = std::make_unique<CompressedImage>();
      output->header = frame.header;
      output->format = "rgb8; jpeg compressed bgr8";
      if (cv::imencode(".jpg", small_bgr_, output->data, jpeg_options_)) {
        preview_->publish(std::move(output));
      }
    } catch (const cv::Exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Preview failed: %s", e.what());
    }
  }

  rclcpp::Publisher<CompressedImage>::SharedPtr preview_;
  rclcpp::Subscription<Image>::SharedPtr input_;
  bool rotate_180_{false};
  std::chrono::nanoseconds preview_interval_{0};
  std::chrono::steady_clock::time_point next_preview_{};
  cv::Mat small_rgb_, small_bgr_;
  std::vector<int> jpeg_options_;
};
}  // namespace hik_camera

RCLCPP_COMPONENTS_REGISTER_NODE(hik_camera::CameraPreview)
