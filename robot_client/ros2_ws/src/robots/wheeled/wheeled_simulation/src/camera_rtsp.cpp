#include <gst/app/gstappsrc.h>
#include <gst/rtsp-server/rtsp-server.h>
#include <gst/video/video.h>

#include <algorithm>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace
{
struct CameraSource
{
  std::mutex mutex;
  std::shared_ptr<GstAppSrc> appsrc;
};

void release_source_state(gpointer data, GClosure *)
{
  delete static_cast<std::shared_ptr<CameraSource> *>(data);
}

void media_unprepared(GstRTSPMedia * media, gpointer data)
{
  auto & source = **static_cast<std::shared_ptr<CameraSource> *>(data);
  GstElement * pipeline = gst_rtsp_media_get_element(media);
  GstElement * appsrc = gst_bin_get_by_name(GST_BIN(pipeline), "camera");
  {
    std::lock_guard lock(source.mutex);
    if (GST_ELEMENT(source.appsrc.get()) == appsrc) {
      source.appsrc.reset();
    }
  }
  gst_object_unref(appsrc);
  gst_object_unref(pipeline);
}

void configure_media(GstRTSPMediaFactory *, GstRTSPMedia * media, gpointer data)
{
  const auto & source = *static_cast<std::shared_ptr<CameraSource> *>(data);
  GstElement * pipeline = gst_rtsp_media_get_element(media);
  GstElement * appsrc = gst_bin_get_by_name(GST_BIN(pipeline), "camera");
  gst_object_unref(pipeline);

  g_signal_connect_data(
    media, "unprepared", G_CALLBACK(media_unprepared),
    new std::shared_ptr<CameraSource>(source), release_source_state, G_CONNECT_DEFAULT);
  std::lock_guard lock(source->mutex);
  source->appsrc = std::shared_ptr<GstAppSrc>(GST_APP_SRC(appsrc), gst_object_unref);
}

class CameraRtsp final : public rclcpp::Node
{
public:
  CameraRtsp()
  : Node("camera_rtsp"),
    context_(g_main_context_new(), g_main_context_unref),
    loop_(g_main_loop_new(context_.get(), FALSE), g_main_loop_unref),
    server_(gst_rtsp_server_new(), g_object_unref),
    source_(std::make_shared<CameraSource>())
  {
    const auto topic = declare_parameter<std::string>("image_topic", "/camera/image_raw");
    const auto address = declare_parameter<std::string>("address", "127.0.0.1");
    const auto port = declare_parameter<int>("port", 8555);
    if (port < 1 || port > 65535) {
      throw std::invalid_argument("RTSP port must be between 1 and 65535");
    }

    GstElementFactory * encoder = gst_element_factory_find("x264enc");
    if (!encoder) {
      throw std::runtime_error("Missing GStreamer x264enc (gstreamer1.0-plugins-ugly)");
    }
    gst_object_unref(encoder);

    gst_rtsp_server_set_address(server_.get(), address.c_str());
    const auto service = std::to_string(port);
    gst_rtsp_server_set_service(server_.get(), service.c_str());
    GstRTSPMediaFactory * factory = gst_rtsp_media_factory_new();
    gst_rtsp_media_factory_set_shared(factory, TRUE);
    gst_rtsp_media_factory_set_launch(
      factory,
      "( appsrc name=camera is-live=true do-timestamp=true format=time "
      "block=false max-buffers=2 max-bytes=0 leaky-type=downstream "
      "! videoconvert ! video/x-raw,format=I420 "
      "! x264enc tune=zerolatency speed-preset=ultrafast bitrate=1500 key-int-max=30 "
      "! rtph264pay name=pay0 pt=96 config-interval=-1 )");
    g_signal_connect_data(
      factory, "media-configure", G_CALLBACK(configure_media),
      new std::shared_ptr<CameraSource>(source_), release_source_state, G_CONNECT_DEFAULT);
    GstRTSPMountPoints * mounts = gst_rtsp_server_get_mount_points(server_.get());
    gst_rtsp_mount_points_add_factory(mounts, "/camera", factory);
    g_object_unref(mounts);

    GError * error = nullptr;
    listener_.reset(gst_rtsp_server_create_source(server_.get(), nullptr, &error));
    if (!listener_) {
      const std::unique_ptr<GError, decltype(&g_error_free)> detail(error, g_error_free);
      throw std::runtime_error(detail ? detail->message : "Unable to start RTSP listener");
    }
    g_source_attach(listener_.get(), context_.get());
    subscription_ = create_subscription<sensor_msgs::msg::Image>(
      topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr image) { on_image(*image); });
    RCLCPP_INFO(
      get_logger(), "%s -> rtsp://%s:%s/camera (H.264/RTP)",
      topic.c_str(), address.c_str(), service.c_str());
    worker_ = std::thread([this]() { g_main_loop_run(loop_.get()); });
  }

  ~CameraRtsp() override
  {
    g_source_destroy(listener_.get());
    // Queue the quit callback even if the worker has not yet entered the loop.
    GSource * stop = g_idle_source_new();
    g_source_set_callback(
      stop, [](gpointer loop) -> gboolean {
        g_main_loop_quit(static_cast<GMainLoop *>(loop));
        return G_SOURCE_REMOVE;
      }, loop_.get(), nullptr);
    g_source_attach(stop, context_.get());
    g_source_unref(stop);
    worker_.join();
  }

private:
  void on_image(const sensor_msgs::msg::Image & image)
  {
    std::shared_ptr<GstAppSrc> appsrc;
    {
      std::lock_guard lock(source_->mutex);
      appsrc = source_->appsrc;
    }
    if (!appsrc) {
      return;
    }

    GstVideoFormat format = GST_VIDEO_FORMAT_UNKNOWN;
    if (image.encoding == "rgb8") {
      format = GST_VIDEO_FORMAT_RGB;
    } else if (image.encoding == "bgr8") {
      format = GST_VIDEO_FORMAT_BGR;
    }
    const auto row_bytes = static_cast<std::size_t>(image.width) * 3;
    GstVideoInfo info;
    gst_video_info_init(&info);
    if (
      format == GST_VIDEO_FORMAT_UNKNOWN || !image.width || !image.height ||
      image.step < row_bytes ||
      image.data.size() / image.step < image.height ||
      !gst_video_info_set_format(&info, format, image.width, image.height))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Unsupported camera frame (%s)", image.encoding.c_str());
      return;
    }

    GstBuffer * buffer = gst_buffer_new_allocate(nullptr, info.size, nullptr);
    GstMapInfo mapped;
    if (!buffer || !gst_buffer_map(buffer, &mapped, GST_MAP_WRITE)) {
      if (buffer) {
        gst_buffer_unref(buffer);
      }
      return;
    }
    const auto stride = static_cast<std::size_t>(info.stride[0]);
    for (std::size_t row = 0; row < image.height; ++row) {
      auto * output = mapped.data + row * stride;
      std::copy_n(image.data.data() + row * image.step, row_bytes, output);
      std::fill(output + row_bytes, output + stride, 0);
    }
    gst_buffer_unmap(buffer, &mapped);

    GstCaps * caps = gst_video_info_to_caps(&info);
    GstSample * sample = gst_sample_new(buffer, caps, nullptr, nullptr);
    gst_app_src_push_sample(appsrc.get(), sample);
    gst_sample_unref(sample);
    gst_caps_unref(caps);
    gst_buffer_unref(buffer);
  }

  std::unique_ptr<GMainContext, decltype(&g_main_context_unref)> context_;
  std::unique_ptr<GMainLoop, decltype(&g_main_loop_unref)> loop_;
  std::unique_ptr<GstRTSPServer, decltype(&g_object_unref)> server_;
  std::shared_ptr<CameraSource> source_;
  std::unique_ptr<GSource, decltype(&g_source_unref)> listener_{nullptr, g_source_unref};
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  std::thread worker_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  gst_init(nullptr, nullptr);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<CameraRtsp>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("camera_rtsp"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
