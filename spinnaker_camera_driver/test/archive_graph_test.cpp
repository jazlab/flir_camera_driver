// Copyright 2026 The TableTop contributors. Licensed under Apache-2.0.
#include <gtest/gtest.h>

#include <spinnaker_camera_driver/camera.hpp>

namespace spinnaker_camera_driver
{
class ArchiveGraphHarness
{
public:
  static void setup(Camera & c)
  {
    c.readParameters();
    c.makePublishers();
    c.imageMsg_.header.frame_id = c.frameId_;
    c.cameraInfoMsg_.header.frame_id = c.frameId_;
    c.cameraInfoMsg_.width = 16;
  }
  static void publish(Camera & c, const ImageConstPtr & im) {c.doPublish(im);}
  static void enqueue(Camera & c, const ImageConstPtr & im) {c.processImage(im);}
};

class Matcher : public Synchronizer
{
public:
  bool getTimeStamp(uint64_t, uint64_t, uint64_t id, size_t, uint64_t * t) override
  {
    *t = 100;
    return id == 42;
  }
};

TEST(ArchiveGraph, archivePreviewCalibrationMetadataAndDropsShareOneConfiguredCamera)
{
  rclcpp::init(0, nullptr);
  struct Shutdown { ~Shutdown() { rclcpp::shutdown(); } } shutdown;
  rclcpp::NodeOptions opts;
  opts.use_intra_process_comms(true);
  opts.parameter_overrides({
    rclcpp::Parameter("fixture.archive_frames", true), rclcpp::Parameter("fixture.frame_id", "fixture"),
    rclcpp::Parameter("fixture.buffer_queue_size", 1)});
  auto node = std::make_shared<rclcpp::Node>("flir_archive_test_only", opts);
  // Do not call configure/activate: no SDK, USB, trigger or hardware is touched.
  Camera cam(node->get_node_base_interface(), node->get_node_parameters_interface(),
             node->get_node_logging_interface(), node->get_node_timers_interface(),
             node->get_node_clock_interface(), node->get_node_topics_interface(),
             node->get_node_services_interface(), nullptr, nullptr, "fixture", "fixture", false);
  ArchiveGraphHarness::setup(cam);
  cam.setSynchronizer(std::make_shared<Matcher>());
  const std::string p = "~/fixture/";
  using Frame = flir_camera_msgs::msg::ArchiveFrame;
  using Drop = flir_camera_msgs::msg::ArchiveDrop;
  using Meta = flir_camera_msgs::msg::ImageMetaData;
  std::vector<Frame> frames;
  std::vector<Drop> drops;
  std::vector<sensor_msgs::msg::CameraInfo> info;
  std::vector<std_msgs::msg::UInt32> samples;
  std::vector<sensor_msgs::msg::CompressedImage> preview, legacy;
  std::vector<Meta> mainMeta, otherMeta;
  auto a = node->create_subscription<Frame>(p + "archive_frame", rclcpp::QoS(32).best_effort(),
    [&](const Frame & msg) { frames.push_back(msg); });
  auto b = node->create_subscription<Drop>(p + "archive_drop", 512,
    [&](const Drop & msg) { drops.push_back(msg); });
  auto c = node->create_subscription<sensor_msgs::msg::CameraInfo>(p + "camera_info", 4,
    [&](const sensor_msgs::msg::CameraInfo & msg) { info.push_back(msg); });
  auto d = node->create_subscription<std_msgs::msg::UInt32>(p + "archive_sample", 4,
    [&](const std_msgs::msg::UInt32 & msg) { samples.push_back(msg); });
  auto e = node->create_subscription<Meta>(p + "meta", 4,
    [&](const Meta & msg) { mainMeta.push_back(msg); });
  auto f = node->create_subscription<Meta>(p + "meta_unmatched", 4,
    [&](const Meta & msg) { otherMeta.push_back(msg); });
  auto g = node->create_subscription<sensor_msgs::msg::CompressedImage>(p + "image_raw_unmatched/compressed", 4,
    [&](const sensor_msgs::msg::CompressedImage & msg) { legacy.push_back(msg); });
  auto h = node->create_subscription<sensor_msgs::msg::CompressedImage>(p + "archive_preview",
    rclcpp::QoS(1).best_effort(), [&](const sensor_msgs::msg::CompressedImage & msg) { preview.push_back(msg); });

  auto make = [](uint64_t id) {
    auto im = std::make_shared<Image>();
    im->time_ = 200;
    im->frameId_ = id;
    im->frameIdValid_ = true;
    im->pixelFormat_ = pixel_format::BayerRG8;
    const std::vector<uint8_t> bytes(16 * 12, 77);
    im->ownPixels(bytes.data(), bytes.size(), 16, 12, 16);
    return im;
  };
  ArchiveGraphHarness::publish(cam, make(42));
  ArchiveGraphHarness::publish(cam, make(43));
  ArchiveGraphHarness::enqueue(cam, make(44));
  ArchiveGraphHarness::enqueue(cam, make(45));  // exhaust the configured bounded queue
  auto incomplete = make(46);
  incomplete->dropReason_ = "sdk_incomplete";
  ArchiveGraphHarness::enqueue(cam, incomplete);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while ((frames.size() < 2 || drops.size() < 2 || info.size() < 2 || samples.empty() ||
          mainMeta.empty() || otherMeta.empty() || preview.empty() || legacy.empty()) &&
         std::chrono::steady_clock::now() < until) {
    executor.spin_once(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0].camera_frame_id, 42u);
  EXPECT_TRUE(frames[0].synchronized_timestamp_valid);
  EXPECT_EQ(frames[0].header.stamp.nanosec, 100u);
  EXPECT_EQ(frames[1].camera_frame_id, 43u);
  EXPECT_FALSE(frames[1].synchronized_timestamp_valid);
  EXPECT_EQ(frames[1].header.stamp.nanosec, 200u);
  ASSERT_EQ(samples.size(), 1u);
  EXPECT_EQ(samples[0].data, frames[0].data.size());
  ASSERT_EQ(info.size(), 2u);
  EXPECT_EQ(info[1].header.stamp, frames[1].header.stamp);
  EXPECT_EQ(info[1].width, 16u);
  ASSERT_EQ(mainMeta.size(), 1u);
  ASSERT_EQ(otherMeta.size(), 1u);
  EXPECT_EQ(otherMeta[0].camera_frame_id, 43u);
  ASSERT_EQ(preview.size(), 1u);
  EXPECT_EQ(preview[0].header.stamp, frames[0].header.stamp);
  EXPECT_EQ(preview[0].data, frames[0].data);
  ASSERT_EQ(legacy.size(), 1u);
  EXPECT_EQ(legacy[0].header.stamp, frames[1].header.stamp);
  EXPECT_EQ(legacy[0].data, frames[1].data);
  ASSERT_EQ(drops.size(), 2u);
  EXPECT_EQ(drops[0].camera_frame_id, 45u);
  EXPECT_TRUE(drops[0].camera_frame_id_valid);
  EXPECT_EQ(drops[0].reason, "publisher_queue_full");
  EXPECT_EQ(drops[1].camera_frame_id, 46u);
  EXPECT_EQ(drops[1].reason, "sdk_incomplete");
}
}  // namespace spinnaker_camera_driver
