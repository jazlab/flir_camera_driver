// Copyright 2026 The TableTop contributors. Licensed under Apache-2.0.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <map>
#include <stdexcept>

#include <rcl_interfaces/msg/log.hpp>
#include <spinnaker_camera_driver/archive_frame.hpp>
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
  static void start(Camera & c) {c.thread_ = std::make_shared<std::thread>(&Camera::run, &c);}
  static size_t waiting(Camera & c)
  {
    std::lock_guard<std::mutex> lock(c.mutex_);
    return c.bufferQueue_.size();
  }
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

class PerCameraArchiveGraph : public testing::TestWithParam<bool> {};

TEST_P(PerCameraArchiveGraph, archivePreviewCalibrationMetadataAndDropsShareOneConfiguredCamera)
{
  const bool reuse = GetParam();
  if (reuse && !reusableJpegAvailable()) {GTEST_SKIP() << "Requires libjpeg-turbo";}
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
  cam.setArchiveReuse(reuse);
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
  std::vector<rcl_interfaces::msg::Log> pipeline_reports;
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
  // Match the dashboard's /rosout subscription. Disable intra-process for
  // this subscription: the publisher is created by rcl's ROS logging layer.
  rclcpp::SubscriptionOptions log_opts;
  log_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  auto logs = node->create_subscription<rcl_interfaces::msg::Log>(
    "/rosout", rclcpp::QoS(1000).reliable().transient_local(),
    [&](const rcl_interfaces::msg::Log & msg) {
      if (msg.msg.rfind("[FLIR_PIPELINE] camera=", 0) == 0) {
        pipeline_reports.push_back(msg);
      }
    }, log_opts);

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
  cam.logPipelineStatistics();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while ((frames.size() < 2 || drops.size() < 2 || info.size() < 2 || samples.empty() ||
          mainMeta.empty() || otherMeta.empty() || preview.empty() || legacy.empty() ||
          pipeline_reports.empty()) &&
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
  ASSERT_EQ(pipeline_reports.size(), 1u);
  EXPECT_EQ(pipeline_reports[0].name, node->get_logger().get_name());
  EXPECT_NE(pipeline_reports[0].msg.find("camera=fixture "), std::string::npos);
  EXPECT_NE(pipeline_reports[0].msg.find("queue_dropped=1 "), std::string::npos);
  EXPECT_NE(pipeline_reports[0].msg.find("publish_failed=0 "), std::string::npos);
  EXPECT_NE(pipeline_reports[0].msg.find(reuse ? "reuse_jpeg=1 " : "reuse_jpeg=0 "),
    std::string::npos);
}

INSTANTIATE_TEST_SUITE_P(Encoders, PerCameraArchiveGraph, testing::Bool());

TEST(ArchiveGraph, sharedWorkersPreserveOrderAndBoundsThroughEncodeFailureAndDrain)
{
  using namespace std::chrono_literals;
  using Frame = flir_camera_msgs::msg::ArchiveFrame;
  using Drop = flir_camera_msgs::msg::ArchiveDrop;
  rclcpp::init(0, nullptr);
  struct Shutdown { ~Shutdown() { rclcpp::shutdown(); } } shutdown;
  std::promise<void> release;
  auto gate = release.get_future().share();
  std::atomic<bool> a_next_encoded{false}, b_encoded{false};
  auto pool = std::make_shared<ArchiveWorkerPool>(2,
    [gate, &a_next_encoded, &b_encoded](const Image & img, int quality) {
      if (img.frameId_ == 42 && gate.wait_for(3s) != std::future_status::ready) {
        throw std::runtime_error("test did not release the first job");
      }
      if (img.frameId_ == 43) {throw std::runtime_error("injected encoder failure");}
      EncodedArchiveFrame result;
      result.frame = encodeArchiveFrame(img, std_msgs::msg::Header{}, false, quality, &result.timings);
      if (img.frameId_ == 44) {a_next_encoded = true;}
      if (img.frameId_ == 45) {b_encoded = true;}
      return result;
    });
  rclcpp::NodeOptions opts;
  opts.use_intra_process_comms(true);
  opts.parameter_overrides({
    rclcpp::Parameter("a.archive_frames", true), rclcpp::Parameter("a.buffer_queue_size", 2),
    rclcpp::Parameter("b.archive_frames", true), rclcpp::Parameter("b.buffer_queue_size", 2),
    rclcpp::Parameter("a.frame_id", std::string("a")),
    rclcpp::Parameter("b.frame_id", std::string("b"))});
  auto node = std::make_shared<rclcpp::Node>("flir_shared_archive_test_only", opts);
  auto make_camera = [&](const std::string & name) {
    auto camera = std::make_unique<Camera>(
      node->get_node_base_interface(), node->get_node_parameters_interface(),
      node->get_node_logging_interface(), node->get_node_timers_interface(),
      node->get_node_clock_interface(), node->get_node_topics_interface(),
      node->get_node_services_interface(), nullptr, nullptr, name, name, false);
    camera->setArchiveWorkerPool(pool);
    camera->setSynchronizer(std::make_shared<Matcher>());
    ArchiveGraphHarness::setup(*camera);
    return camera;
  };
  auto a = make_camera("a"), b = make_camera("b");
  std::vector<Frame> a_frames, b_frames;
  std::map<uint64_t, std::string> drops;
  auto as = node->create_subscription<Frame>("~/a/archive_frame", rclcpp::QoS(8).best_effort(),
    [&](const Frame & msg) {a_frames.push_back(msg);});
  auto bs = node->create_subscription<Frame>("~/b/archive_frame", rclcpp::QoS(8).best_effort(),
    [&](const Frame & msg) {b_frames.push_back(msg);});
  auto ds = node->create_subscription<Drop>("~/a/archive_drop", 512,
    [&](const Drop & msg) {drops.emplace(msg.camera_frame_id, msg.reason);});
  auto make_image = [](uint64_t id) {
    auto im = std::make_shared<Image>();
    im->time_ = 200 + id;
    im->frameId_ = id;
    im->frameIdValid_ = im->cameraTimeValid_ = im->lineStatusValid_ = true;
    im->imageTime_ = 400 + id;
    im->exposureEndLineStatus = id % 2 ? 8 : 0;
    im->pixelFormat_ = pixel_format::BayerRG8;
    const std::vector<uint8_t> pixels(16 * 12, 3 * id);
    im->ownPixels(pixels.data(), pixels.size(), 16, 12, 16);
    return im;
  };
  const auto first = make_image(42), second = make_image(44), other = make_image(45);
  ArchiveGraphHarness::start(*a);
  ArchiveGraphHarness::start(*b);
  ArchiveGraphHarness::enqueue(*a, first);
  const auto dequeued_by = std::chrono::steady_clock::now() + 500ms;
  while (ArchiveGraphHarness::waiting(*a) && std::chrono::steady_clock::now() < dequeued_by) {
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(ArchiveGraphHarness::waiting(*a), 0u);
  ArchiveGraphHarness::enqueue(*a, make_image(43));
  ArchiveGraphHarness::enqueue(*a, second);
  ArchiveGraphHarness::enqueue(*b, other);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto independent_by = std::chrono::steady_clock::now() + 1s;
  while ((!a_next_encoded || b_frames.empty()) && std::chrono::steady_clock::now() < independent_by) {
    executor.spin_once(10ms);
  }
  EXPECT_TRUE(a_next_encoded);
  EXPECT_TRUE(b_encoded);
  EXPECT_EQ(b_frames.size(), 1u);
  EXPECT_TRUE(a_frames.empty());
  // The failed and already encoded records still occupy camera A's two
  // queue slots; finishing JPEG work cannot inflate its frame budget.
  EXPECT_EQ(ArchiveGraphHarness::waiting(*a), 2u);
  ArchiveGraphHarness::enqueue(*a, make_image(46));
  // Invoke normal lifecycle stop while the oldest frame is still blocked.
  // Its queued successors must drain in order before stop returns.
  auto stopped = std::async(std::launch::async, [&]() {return a->deactivate();});
  EXPECT_EQ(stopped.wait_for(20ms), std::future_status::timeout);
  release.set_value();
  EXPECT_TRUE(stopped.get());
  EXPECT_TRUE(b->deactivate());
  const auto result_by = std::chrono::steady_clock::now() + 1s;
  while ((a_frames.size() < 2 || drops.size() < 2) && std::chrono::steady_clock::now() < result_by) {
    executor.spin_once(10ms);
  }
  ASSERT_EQ(a_frames.size(), 2u);
  ASSERT_EQ(b_frames.size(), 1u);
  auto check = [](const Frame & frame, const Image & img, const std::string & camera) {
    EXPECT_EQ(frame.header.frame_id, camera);
    EXPECT_EQ(frame.camera_frame_id, img.frameId_);
    EXPECT_EQ(frame.camera_time, img.imageTime_);
    EXPECT_EQ(frame.line_status, img.exposureEndLineStatus);
    EXPECT_TRUE(frame.line_status_valid);
    EXPECT_EQ(frame.data, encodeArchiveFrame(img, std_msgs::msg::Header{}, false, 80).data);
  };
  check(a_frames[0], *first, "a");
  check(a_frames[1], *second, "a");
  check(b_frames[0], *other, "b");
  EXPECT_TRUE(a_frames[0].synchronized_timestamp_valid);
  EXPECT_EQ(a_frames[0].header.stamp.nanosec, 100u);
  EXPECT_FALSE(a_frames[1].synchronized_timestamp_valid);
  EXPECT_EQ(a_frames[1].header.stamp.nanosec, second->time_);
  const std::map<uint64_t, std::string> expected_drops{
    {43, "archive_encode_failed"}, {46, "publisher_queue_full"}};
  EXPECT_EQ(drops, expected_drops);
}
}  // namespace spinnaker_camera_driver
