// Copyright (c) Microsoft Corporation. All rights reserved.
// Licensed under the MIT License.

// Associated header
//
#include "azure_kinect_ros_driver/k4a_ros_device.h"

// System headers
//
#include <thread>
#include <iomanip>
#include <csetjmp>
#include <cstdio>
#include <jpeglib.h>
#include <unordered_map>
#include <cstdlib>

// Library headers
//
#include <angles/angles.h>
#include <cv_bridge/cv_bridge.hpp>
#include <k4a/k4a.h>
#include <sensor_msgs/distortion_models.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <k4a/k4a.hpp>

// Project headers
//
#include "azure_kinect_ros_driver/k4a_ros_types.h"

using namespace rclcpp;
using namespace sensor_msgs::msg;
using namespace image_transport;
using namespace std;

#if defined(K4A_BODY_TRACKING)
using namespace visualization_msgs::msg;
#endif

K4AROSDevice::K4AROSDevice(const rclcpp::NodeOptions & options)
: Node("k4a_ros_device_node", options),
    k4a_device_(nullptr),
    k4a_playback_handle_(nullptr),
    stop_thread_diagnostics_(false),
// clang-format off
#if defined(K4A_BODY_TRACKING)
    k4abt_tracker_(nullptr),
    k4abt_tracker_queue_size_(0),
#endif
    // clang-format on
    last_capture_time_usec_(0),
    last_imu_time_usec_(0),
    imu_stream_end_of_file_(false)
{
  // Declare an image transport
  auto image_transport_ = new image_transport::ImageTransport(static_cast<rclcpp::Node::SharedPtr>(this));

  // Declare depth topics
  static const std::string depth_raw_topic = "depth/image_raw";
  static const std::string depth_rect_topic = "depth_to_rgb/image_raw";
  static const std::string compressed_format = "/compressed/format";
  static const std::string compressed_png_level = "/compressed/png_level";

  // Declare node parameters
  this->declare_parameter("depth_enabled", rclcpp::ParameterValue(true));
  this->declare_parameter("depth_mode", rclcpp::ParameterValue("NFOV_UNBINNED"));
  this->declare_parameter("color_enabled", rclcpp::ParameterValue(false));
  this->declare_parameter("color_format", rclcpp::ParameterValue("bgra"));
  this->declare_parameter("color_resolution", rclcpp::ParameterValue("720P"));
  this->declare_parameter("fps", rclcpp::ParameterValue(5));
  this->declare_parameter("point_cloud", rclcpp::ParameterValue(true));
  this->declare_parameter("rgb_point_cloud", rclcpp::ParameterValue(false));
  this->declare_parameter("point_cloud_in_depth_frame", rclcpp::ParameterValue(true));
  this->declare_parameter("sensor_sn", rclcpp::ParameterValue(""));
  this->declare_parameter("recording_file", rclcpp::ParameterValue(""));
  this->declare_parameter("recording_loop_enabled", rclcpp::ParameterValue(false));
  this->declare_parameter("body_tracking_enabled", rclcpp::ParameterValue(false));
  this->declare_parameter("body_tracking_smoothing_factor", rclcpp::ParameterValue(0.0f));
  this->declare_parameter("rescale_ir_to_mono8", rclcpp::ParameterValue(false));
  this->declare_parameter("ir_mono8_scaling_factor", rclcpp::ParameterValue(1.0f));
  this->declare_parameter("imu_rate_target", rclcpp::ParameterValue(0));
  this->declare_parameter("wired_sync_mode", rclcpp::ParameterValue(0));
  this->declare_parameter("subordinate_delay_off_master_usec", rclcpp::ParameterValue(0));
  this->declare_parameter("reset_device_interval", rclcpp::ParameterValue(0));
  this->declare_parameter("point_cloud_downsample_factor", rclcpp::ParameterValue(1));
  this->declare_parameter("point_cloud_max_range", rclcpp::ParameterValue(0.0f));
  this->declare_parameter("publish_fps", rclcpp::ParameterValue(0));
  this->declare_parameter("decode_color_in_driver", rclcpp::ParameterValue(false));

  // Collect ROS parameters from the param server or from the command line
#define LIST_ENTRY(param_variable, param_help_string, param_type, param_default_val) \
  this->get_parameter_or(#param_variable, params_.param_variable, param_default_val);
  ROS_PARAM_LIST
#undef LIST_ENTRY

  if (params_.recording_file != "")
  {
    RCLCPP_INFO(this->get_logger(),"Node is started in playback mode");
    RCLCPP_INFO_STREAM(this->get_logger(),"Try to open recording file " << params_.recording_file);

    // Open recording file and print its length
    k4a_playback_handle_ = k4a::playback::open(params_.recording_file.c_str());
    auto recording_length = k4a_playback_handle_.get_recording_length();
    RCLCPP_INFO_STREAM(this->get_logger(),"Successfully openend recording file. Recording is " << recording_length.count() / 1000000
                                                                         << " seconds long");

    // Get the recordings configuration to overwrite node parameters
    k4a_record_configuration_t record_config = k4a_playback_handle_.get_record_configuration();

    // Overwrite fps param with recording configuration for a correct loop rate in the frame publisher thread
    switch (record_config.camera_fps)
    {
      case K4A_FRAMES_PER_SECOND_5:
        params_.fps = 5;
        break;
      case K4A_FRAMES_PER_SECOND_15:
        params_.fps = 15;
        break;
      case K4A_FRAMES_PER_SECOND_30:
        params_.fps = 30;
        break;
      default:
        break;
    };

    // Disable color if the recording has no color track
    if (params_.color_enabled && !record_config.color_track_enabled)
    {
      RCLCPP_WARN(this->get_logger(),"Disabling color and rgb_point_cloud because recording has no color track");
      params_.color_enabled = false;
      params_.rgb_point_cloud = false;
    }
    // This is necessary because at the moment there are only checks in place which use BgraPixel size
    else if (params_.color_enabled && record_config.color_track_enabled)
    {
      if (params_.color_format == "jpeg" && record_config.color_format != K4A_IMAGE_FORMAT_COLOR_MJPG)
      {
        RCLCPP_FATAL(this->get_logger(),"Converting color images to K4A_IMAGE_FORMAT_COLOR_MJPG is not supported.");
        rclcpp::shutdown();
        return;
      }
      if (params_.color_format == "bgra" && record_config.color_format != K4A_IMAGE_FORMAT_COLOR_BGRA32)
      {
        k4a_playback_handle_.set_color_conversion(K4A_IMAGE_FORMAT_COLOR_BGRA32);
      }
    }

    // Disable depth if the recording has neither ir track nor depth track
    if (!record_config.ir_track_enabled && !record_config.depth_track_enabled)
    {
      if (params_.depth_enabled)
      {
        RCLCPP_WARN(this->get_logger(),"Disabling depth because recording has neither ir track nor depth track");
        params_.depth_enabled = false;
      }
    }

    // Disable depth if the recording has no depth track
    if (!record_config.depth_track_enabled)
    {
      if (params_.point_cloud)
      {
        RCLCPP_WARN(this->get_logger(),"Disabling point cloud because recording has no depth track");
        params_.point_cloud = false;
      }
      if (params_.rgb_point_cloud)
      {
        RCLCPP_WARN(this->get_logger(),"Disabling rgb point cloud because recording has no depth track");
        params_.rgb_point_cloud = false;
      }
    }
  }
  else
  {
    // Print all parameters
    RCLCPP_INFO(this->get_logger(),"K4A Parameters:");
    params_.Print();

    // Setup the K4A device
    uint32_t k4a_device_count = k4a::device::get_installed_count();

    RCLCPP_INFO_STREAM(this->get_logger(),"Found " << k4a_device_count << " sensors");

    if (params_.sensor_sn != "")
    {
      RCLCPP_INFO_STREAM(this->get_logger(),"Searching for sensor with serial number: " << params_.sensor_sn);
    }
    else
    {
      RCLCPP_INFO(this->get_logger(),"No serial number provided: picking first sensor");
      RCLCPP_WARN_EXPRESSION(this->get_logger(),k4a_device_count > 1, "Multiple sensors connected! Picking first sensor.");
    }

    k4a_device_ = openDevice();
  }

  if (!k4a_playback_handle_ && !k4a_device_)
  {
    // e.g. the USB driver is being restarted: the frame publisher thread opens it once it is there
    deviceFailed("no device to open");
  }
  else if (k4a_device_)
  {
    RCLCPP_INFO_STREAM(this->get_logger(),"K4A Serial Number: " << k4a_device_.get_serialnum());

    k4a_hardware_version_t version_info = k4a_device_.get_version();

    RCLCPP_INFO(this->get_logger(),"RGB Version: %d.%d.%d", version_info.rgb.major, version_info.rgb.minor, version_info.rgb.iteration);

    RCLCPP_INFO(this->get_logger(),"Depth Version: %d.%d.%d", version_info.depth.major, version_info.depth.minor,
             version_info.depth.iteration);

    RCLCPP_INFO(this->get_logger(),"Audio Version: %d.%d.%d", version_info.audio.major, version_info.audio.minor,
             version_info.audio.iteration);

    RCLCPP_INFO(this->get_logger(),"Depth Sensor Version: %d.%d.%d", version_info.depth_sensor.major, version_info.depth_sensor.minor,
             version_info.depth_sensor.iteration);
  }

  // Register our topics
    rclcpp::QoS custom_qos(KeepLast(1), rmw_qos_profile_sensor_data);
    rclcpp::PublisherOptions sub_options;
    sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;

  if (params_.color_format == "jpeg")
  {
    // JPEG images are directly published on 'rgb/image_raw/compressed' so that
    // others can subscribe to 'rgb/image_raw' with compressed_image_transport.
    // This technique is described in:
    // http://wiki.ros.org/compressed_image_transport#Publishing_compressed_images_directly
    rgb_jpeg_publisher_ = this->create_publisher<CompressedImage>("rgb/image_raw/compressed", 1);
  }
  else if (params_.color_format == "bgra")
  {
    rgb_raw_publisher_ = this->create_publisher<Image>("rgb/image_raw", custom_qos, sub_options);
  }
  rgb_raw_camerainfo_publisher_ = this->create_publisher<CameraInfo>("rgb/camera_info", 1);

  depth_raw_publisher_ = this->create_publisher<Image>(depth_raw_topic, custom_qos, sub_options);
  depth_raw_camerainfo_publisher_ = this->create_publisher<CameraInfo>("depth/camera_info", 1);

  depth_rect_publisher_ = this->create_publisher<Image>(depth_rect_topic, custom_qos, sub_options);
  depth_rect_camerainfo_publisher_ = this->create_publisher<CameraInfo>("depth_to_rgb/camera_info", 1);

  rgb_rect_publisher_ = this->create_publisher<Image>("rgb_to_depth/image_raw", custom_qos, sub_options);
  rgb_rect_camerainfo_publisher_ = this->create_publisher<CameraInfo>("rgb_to_depth/camera_info", 1);

  ir_raw_publisher_ = image_transport_->advertise("ir/image_raw", 1, true);
  ir_raw_camerainfo_publisher_ = this->create_publisher<CameraInfo>("ir/camera_info", 1);

  imu_orientation_publisher_ = this->create_publisher<Imu>("imu", 200);

  if (params_.point_cloud || params_.rgb_point_cloud) {
    pointcloud_publisher_ = this->create_publisher<PointCloud2>("points2", custom_qos, sub_options);
  }

#if defined(K4A_BODY_TRACKING)
  if (params_.body_tracking_enabled) {
    body_marker_publisher_ = this->create_publisher<MarkerArray>("body_tracking_data", 1);

    body_index_map_publisher_ = image_transport::create_publisher(this,"body_index_map/image_raw");
  }
#endif
  
  k4a_result_t result = this->startCameras();

  if (result != K4A_RESULT_SUCCEEDED)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(),"Failed to start cameras");
  }

  result = this->startImu();
  if (result != K4A_RESULT_SUCCEEDED)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(),"Failed to start IMU");
  }

  RCLCPP_INFO(this->get_logger(),"K4A Started");

}

K4AROSDevice::~K4AROSDevice()
{
  // Start tearing down the publisher threads
  running_ = false;



#if defined(K4A_BODY_TRACKING)
  // Join the publisher thread
  RCLCPP_INFO(this->get_logger(),"Joining body publisher thread");
  body_publisher_thread_.join();
  RCLCPP_INFO(this->get_logger(),"Body publisher thread joined");
#endif

  // Join the publisher thread
  RCLCPP_INFO(this->get_logger(),"Joining camera publisher thread");
  if (frame_publisher_thread_.joinable())
  {
    frame_publisher_thread_.join();
  }
  RCLCPP_INFO(this->get_logger(),"Camera publisher thread joined");

  // Join the publisher thread
  RCLCPP_INFO(this->get_logger(),"Joining IMU publisher thread");
  if (imu_publisher_thread_.joinable())
  {
    imu_publisher_thread_.join();
  }
  RCLCPP_INFO(this->get_logger(),"IMU publisher thread joined");

  stop_thread_diagnostics_ = true;
  // Join the diagnostics thread
  RCLCPP_INFO(this->get_logger(),"Joining diagnostics thread");
  if (update_diagnostics_thread_.joinable())
  {
    update_diagnostics_thread_.join();
  }
  RCLCPP_INFO(this->get_logger(),"Diagnostics thread joined");
  stop_thread_diagnostics_ = false;

  stopCameras();
  stopImu();

  if (k4a_playback_handle_)
  {
    k4a_playback_handle_.close();
  }

#if defined(K4A_BODY_TRACKING)
  if (k4abt_tracker_)
  {
    k4abt_tracker_.shutdown();
  }
#endif
}

void K4AROSDevice::startDiagnosticsUpdaterThread()
{
    std::string serial_no = "unknown";
    try
    {
      std::lock_guard<std::mutex> lock(k4a_device_mutex_);
      if (k4a_device_)
      {
        serial_no = k4a_device_.get_serialnum();
      }
    }
    catch (const std::exception& e)
    {
      RCLCPP_WARN(this->get_logger(), "Failed to read the serial number: %s", e.what());
    }
    rclcpp::Rate timer(0.5);

       auto  _diagnostics_updater = std::make_shared<diagnostic_updater::Updater>(this);

        _diagnostics_updater->setHardwareID(serial_no);

        _diagnostics_updater->add("Kinect Camera Status", [this](diagnostic_updater::DiagnosticStatusWrapper& status)
        {

          if(running_ && !device_lost_){
          status.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Kinetic camera is connected");
         
          }else{
             status.summary(
                diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Kinect Camera is not connected, trying to reconnect");

          }
        
                  
        });

          // create timer of some frequency 
         while (!stop_thread_diagnostics_) {
            _diagnostics_updater->force_update();        
            timer.sleep();
          }

    
}


k4a_result_t K4AROSDevice::startCameras()
{
  k4a_device_configuration_t k4a_configuration = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
  k4a_result_t result = params_.GetDeviceConfig(&k4a_configuration);

  if (k4a_device_)
  {
    if (result != K4A_RESULT_SUCCEEDED)
    {
      RCLCPP_ERROR(this->get_logger(),"Failed to generate a device configuration. Not starting camera!");
      return result;
    }

    // Now that we have a proposed camera configuration, we can
    // initialize the class which will take care of device calibration information
    try
    {
      calibration_data_.initialize(k4a_device_, k4a_configuration.depth_mode, k4a_configuration.color_resolution,
                                   params_);
      RCLCPP_INFO_STREAM(this->get_logger(),"STARTING CAMERAS");
      k4a_device_.start_cameras(&k4a_configuration);
    }
    catch (const std::exception& e)
    {
      reset_before_reconnect_ = true;
      deviceFailed(e.what());
    }
  }
  else if (k4a_playback_handle_)
  {
    // initialize the class which will take care of device calibration information from the playback_handle
    calibration_data_.initialize(k4a_playback_handle_, params_);
  }

#if defined(K4A_BODY_TRACKING)
  // When calibration is initialized the body tracker can be created with the device calibration
  if (params_.body_tracking_enabled)
  {
    k4abt_tracker_ = k4abt::tracker::create(calibration_data_.k4a_calibration_);
    k4abt_tracker_.set_temporal_smoothing(params_.body_tracking_smoothing_factor);
  }
#endif

  // Cannot assume the device timestamp begins increasing upon starting the cameras.
  // If we set the time base here, depending on the machine performance, the new timestamp
  // would lag the value of ros::Time::now() by at least 0.5 secs which is much larger than
  // the real transmission delay as can be observed using the rqt_plot tool.
  // start_time_ = ros::Time::now();

  // Prevent the worker thread from exiting immediately
  running_ = true;

  // Initialize the last device reset time for periodic reset feature
  last_device_reset_time_ = std::chrono::steady_clock::now();

  if (k4a_device_ && !device_lost_)
  {
    // Before the frame publisher thread runs: that one may replace the device
    try
    {
      RCLCPP_INFO_STREAM(this->get_logger(),"STARTING IMU");
      k4a_device_.start_imu();
    }
    catch (const std::exception& e)
    {
      deviceFailed(e.what());
    }
  }

  // Start the thread that will update diagnostics
  update_diagnostics_thread_ = thread(&K4AROSDevice::startDiagnosticsUpdaterThread, this);

  // Start the thread that will poll the cameras and publish frames
  frame_publisher_thread_ = thread(&K4AROSDevice::framePublisherThread, this);
#if defined(K4A_BODY_TRACKING)
  body_publisher_thread_ = thread(&K4AROSDevice::bodyPublisherThread, this);
#endif

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROSDevice::startImu()
{
  // Start the IMU publisher thread
  imu_publisher_thread_ = thread(&K4AROSDevice::imuPublisherThread, this);
  
  return K4A_RESULT_SUCCEEDED;
}

void K4AROSDevice::stopCameras()
{
  if (k4a_device_)
  {
    // Stop the K4A SDK
    RCLCPP_INFO(this->get_logger(),"Stopping K4A device");
    k4a_device_.stop_cameras();
    RCLCPP_INFO(this->get_logger(),"K4A device stopped");
  }
}

void K4AROSDevice::stopImu()
{
  if (k4a_device_)
  {
    k4a_device_.stop_imu();
  }
}

k4a::device K4AROSDevice::openDevice()
{
  const uint32_t count = k4a::device::get_installed_count();
  for (uint32_t i = 0; i < count; i++)
  {
    try
    {
      k4a::device device = k4a::device::open(i);
      const std::string serial = device.get_serialnum();
      RCLCPP_INFO(this->get_logger(), "K4A[%u] : %s", i, serial.c_str());
      if (params_.sensor_sn == "" || serial == params_.sensor_sn)
      {
        return device;
      }
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to open K4A device at index %u: %s", i, e.what());
    }
  }
  return k4a::device();
}

void K4AROSDevice::deviceFailed(const char* what)
{
  if (!device_lost_.exchange(true))
  {
    RCLCPP_ERROR(this->get_logger(), "Kinect failed: %s. Reconnecting it.", what);
  }
}

void K4AROSDevice::interruptibleSleep(std::chrono::milliseconds duration)
{
  const auto end = std::chrono::steady_clock::now() + duration;
  while (running_ && rclcpp::ok() && std::chrono::steady_clock::now() < end)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

bool K4AROSDevice::reconnectDevice()
{
  const auto start = std::chrono::steady_clock::now();
  while (running_ && rclcpp::ok())
  {
    if (recreateDevice(reset_before_reconnect_))
    {
      const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
      RCLCPP_INFO(this->get_logger(), "Kinect reconnected after %.1f s", elapsed.count());
      reset_before_reconnect_ = false;
      failed_starts_ = 0;
      device_lost_ = false;
      return true;
    }
    interruptibleSleep(std::chrono::seconds(1));
  }
  return false;
}

bool K4AROSDevice::recreateDevice(bool reset)
{
  {
    std::lock_guard<std::mutex> lock(k4a_device_mutex_);
    if (k4a_device_)
    {
      RCLCPP_INFO(this->get_logger(), "Closing the Kinect");
      // none of them throws; they also release a device that is gone from USB
      k4a_device_.stop_cameras();
      k4a_device_.stop_imu();
      k4a_device_.close();
    }
  }

  if (k4a::device::get_installed_count() == 0)
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "No Kinect on USB, waiting for it");
    // It starts afresh when it is back
    reset_before_reconnect_ = false;
    failed_starts_ = 0;
    return false;
  }

  if (reset)
  {
    RCLCPP_INFO(this->get_logger(), "Resetting device using AzureKinectFirmwareTool...");
    const int reset_result = std::system("AzureKinectFirmwareTool -Reset");
    if (reset_result != 0)
    {
      RCLCPP_WARN(this->get_logger(), "Device reset returned %d, continuing with device recreation...", reset_result);
    }
    // Wait for the device to re-enumerate after reset
    interruptibleSleep(std::chrono::seconds(3));
  }

  std::lock_guard<std::mutex> lock(k4a_device_mutex_);
  try
  {
    k4a_device_configuration_t k4a_configuration = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
    if (params_.GetDeviceConfig(&k4a_configuration) != K4A_RESULT_SUCCEEDED)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to generate device configuration during recreation");
      return false;
    }
    k4a_device_ = openDevice();
    if (!k4a_device_)
    {
      // Not all of its USB devices may be back yet
      reset_before_reconnect_ = ++failed_starts_ >= 3;
      return false;
    }
    calibration_data_.initialize(k4a_device_, k4a_configuration.depth_mode, k4a_configuration.color_resolution, params_);
    // The clock of the device restarted
    device_to_realtime_offset_ = std::chrono::nanoseconds(0);
    k4a_device_.start_cameras(&k4a_configuration);
    k4a_device_.start_imu();
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to restart the Kinect: %s", e.what());
    k4a_device_.close();
    reset_before_reconnect_ = ++failed_starts_ >= 3;
    return false;
  }
  return true;
}

k4a_result_t K4AROSDevice::getDepthFrame(const k4a::capture& capture, sensor_msgs::msg::Image::UniquePtr& depth_image,
                                          bool rectified = false)
{
  k4a::image k4a_depth_frame = capture.get_depth_image();

  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(),"Cannot render depth frame: no frame");
    return K4A_RESULT_FAILED;
  }

  if (rectified)
  {
    calibration_data_.k4a_transformation_.depth_image_to_color_camera(k4a_depth_frame,
                                                                      &calibration_data_.transformed_depth_image_);

    return renderDepthToROS(depth_image, calibration_data_.transformed_depth_image_);
  }

  return renderDepthToROS(depth_image, k4a_depth_frame);
}

k4a_result_t K4AROSDevice::renderDepthToROS(sensor_msgs::msg::Image::UniquePtr& depth_image, k4a::image& k4a_depth_frame)
{
  cv::Mat depth_frame_buffer_mat(k4a_depth_frame.get_height_pixels(), k4a_depth_frame.get_width_pixels(), CV_16UC1,
                                 k4a_depth_frame.get_buffer());
  std::string encoding;

  if (params_.depth_unit == sensor_msgs::image_encodings::TYPE_32FC1) {
    // convert from 16 bit integer millimetre to 32 bit float metre
    depth_frame_buffer_mat.convertTo(depth_frame_buffer_mat, CV_32FC1, 1.0 / 1000.0f);
    encoding = sensor_msgs::image_encodings::TYPE_32FC1;
  }
  else if (params_.depth_unit == sensor_msgs::image_encodings::TYPE_16UC1) {
    // source data is already in 'K4A_IMAGE_FORMAT_DEPTH16' format
    encoding = sensor_msgs::image_encodings::TYPE_16UC1;
  }
  else {
    RCLCPP_ERROR_STREAM(this->get_logger(), "Invalid depth unit: " << params_.depth_unit);
    return K4A_RESULT_FAILED;
  }

depth_image = std::make_unique<sensor_msgs::msg::Image>(
      *cv_bridge::CvImage(std_msgs::msg::Header(), encoding, depth_frame_buffer_mat).toImageMsg()
  );
  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROSDevice::getIrFrame(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::Image>& ir_image)
{
  k4a::image k4a_ir_frame = capture.get_ir_image();

  if (!k4a_ir_frame)
  {
    RCLCPP_ERROR(this->get_logger(),"Cannot render IR frame: no frame");
    return K4A_RESULT_FAILED;
  }

  return renderIrToROS(ir_image, k4a_ir_frame);
}

k4a_result_t K4AROSDevice::renderIrToROS(std::shared_ptr<sensor_msgs::msg::Image>& ir_image, k4a::image& k4a_ir_frame)
{
  cv::Mat ir_buffer_mat(k4a_ir_frame.get_height_pixels(), k4a_ir_frame.get_width_pixels(), CV_16UC1,
                        k4a_ir_frame.get_buffer());

  // Rescale the image to mono8 for visualization and usage for visual(-inertial) odometry.
  if (params_.rescale_ir_to_mono8)
  {
    cv::Mat new_image(k4a_ir_frame.get_height_pixels(), k4a_ir_frame.get_width_pixels(), CV_8UC1);
    // Use a scaling factor to re-scale the image. If using the illuminators, a value of 1 is appropriate.
    // If using PASSIVE_IR, then a value of 10 is more appropriate; k4aviewer does a similar conversion.
    ir_buffer_mat.convertTo(new_image, CV_8UC1, params_.ir_mono8_scaling_factor);
    ir_image = cv_bridge::CvImage(std_msgs::msg::Header(), sensor_msgs::image_encodings::MONO8, new_image).toImageMsg();
  }
  else
  {
    ir_image = cv_bridge::CvImage(std_msgs::msg::Header(), sensor_msgs::image_encodings::MONO16, ir_buffer_mat).toImageMsg();
  }

  return K4A_RESULT_SUCCEEDED;
}

namespace
{
struct JpegErrorManager
{
  jpeg_error_mgr pub;
  jmp_buf jump;
  char message[JMSG_LENGTH_MAX];
};

void jpegErrorExit(j_common_ptr cinfo)
{
  auto* err = reinterpret_cast<JpegErrorManager*>(cinfo->err);
  (*cinfo->err->format_message)(cinfo, err->message);
  longjmp(err->jump, 1);
}

void jpegIgnoreMessage(j_common_ptr, int)
{
}

// MJPEG -> BGRA like the SDK does it (tjDecompress2 with TJPF_BGRA, TJFLAG_FASTDCT | TJFLAG_FASTUPSAMPLE), through the
// libjpeg-turbo libjpeg API. Plain C on purpose: errors longjmp out of libjpeg.
bool decodeMjpegToBgra(const uint8_t* in, size_t in_size, uint8_t* out, int width, int height, int stride, char* error,
                       size_t error_size)
{
  jpeg_decompress_struct cinfo;
  JpegErrorManager jerr;
  cinfo.err = jpeg_std_error(&jerr.pub);
  jerr.pub.error_exit = jpegErrorExit;
  jerr.pub.emit_message = jpegIgnoreMessage;
  jpeg_create_decompress(&cinfo);
  if (setjmp(jerr.jump))
  {
    snprintf(error, error_size, "%s", jerr.message);
    jpeg_destroy_decompress(&cinfo);
    return false;
  }
  jpeg_mem_src(&cinfo, const_cast<unsigned char*>(in), in_size);
  jpeg_read_header(&cinfo, TRUE);
  if (static_cast<int>(cinfo.image_width) != width || static_cast<int>(cinfo.image_height) != height)
  {
    snprintf(error, error_size, "MJPEG is %ux%u, expected %dx%d", cinfo.image_width, cinfo.image_height, width, height);
    jpeg_destroy_decompress(&cinfo);
    return false;
  }
  cinfo.out_color_space = JCS_EXT_BGRA;
  cinfo.dct_method = JDCT_IFAST;
  cinfo.do_fancy_upsampling = FALSE;
  jpeg_start_decompress(&cinfo);
  while (cinfo.output_scanline < cinfo.output_height)
  {
    JSAMPROW rows[16];
    JDIMENSION n = 0;
    for (; n < 16 && cinfo.output_scanline + n < cinfo.output_height; n++)
    {
      rows[n] = out + static_cast<size_t>(cinfo.output_scanline + n) * stride;
    }
    jpeg_read_scanlines(&cinfo, rows, n);
  }
  jpeg_finish_decompress(&cinfo);
  jpeg_destroy_decompress(&cinfo);
  return true;
}
}  // namespace

bool K4AROSDevice::decodeColorInDriver(k4a::capture& capture)
{
  k4a::image mjpeg = capture.get_color_image();
  if (!mjpeg || mjpeg.get_format() != K4A_IMAGE_FORMAT_COLOR_MJPG)
  {
    return true;
  }
  const int width = mjpeg.get_width_pixels();
  const int height = mjpeg.get_height_pixels();
  k4a::image bgra = k4a::image::create(K4A_IMAGE_FORMAT_COLOR_BGRA32, width, height, width * 4);
  char error[JMSG_LENGTH_MAX + 64];
  if (!decodeMjpegToBgra(mjpeg.get_buffer(), mjpeg.get_size(), bgra.get_buffer(), width, height, width * 4, error,
                         sizeof(error)))
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "MJPEG decode failed, dropping capture: %s",
                         error);
    return false;
  }
  bgra.set_timestamp(mjpeg.get_device_timestamp());
  k4a_image_set_system_timestamp_nsec(bgra.handle(), static_cast<uint64_t>(mjpeg.get_system_timestamp().count()));
  bgra.set_exposure_time(mjpeg.get_exposure());
  bgra.set_white_balance(mjpeg.get_white_balance());
  bgra.set_iso_speed(mjpeg.get_iso_speed());
  capture.set_color_image(bgra);
  return true;
}

k4a_result_t K4AROSDevice::getJpegRgbFrame(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::CompressedImage>& jpeg_image)
{
  k4a::image k4a_jpeg_frame = capture.get_color_image();

  if (!k4a_jpeg_frame)
  {
    RCLCPP_ERROR(this->get_logger(),"Cannot render Jpeg frame: no frame");
    return K4A_RESULT_FAILED;
  }

  const uint8_t* jpeg_frame_buffer = k4a_jpeg_frame.get_buffer();
  jpeg_image->format = "bgra8; jpeg compressed bgr8";
  jpeg_image->data.assign(jpeg_frame_buffer, jpeg_frame_buffer + k4a_jpeg_frame.get_size());
  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROSDevice::getRbgFrame(const k4a::capture& capture, sensor_msgs::msg::Image::UniquePtr& rgb_image,
                                       bool rectified = false)
{
  k4a::image k4a_bgra_frame = capture.get_color_image();

  if (!k4a_bgra_frame)
  {
    RCLCPP_ERROR(this->get_logger(),"Cannot render BGRA frame: no frame");
    return K4A_RESULT_FAILED;
  }

  size_t color_image_size =
      static_cast<size_t>(k4a_bgra_frame.get_width_pixels() * k4a_bgra_frame.get_height_pixels()) * sizeof(BgraPixel);

  if (k4a_bgra_frame.get_size() != color_image_size)
  {
    RCLCPP_WARN(this->get_logger(),"Invalid k4a_bgra_frame returned from K4A");
    return K4A_RESULT_FAILED;
  }

  if (rectified)
  {
    k4a::image k4a_depth_frame = capture.get_depth_image();

    calibration_data_.k4a_transformation_.color_image_to_depth_camera(k4a_depth_frame, k4a_bgra_frame,
                                                                      &calibration_data_.transformed_rgb_image_);

    return renderBGRA32ToROS(rgb_image, calibration_data_.transformed_rgb_image_);
  }

  return renderBGRA32ToROS(rgb_image, k4a_bgra_frame);
}

k4a_result_t K4AROSDevice::renderBGRA32ToROS(sensor_msgs::msg::Image::UniquePtr& rgb_image, k4a::image& k4a_bgra_frame)
{
  cv::Mat rgb_buffer_mat(k4a_bgra_frame.get_height_pixels(), k4a_bgra_frame.get_width_pixels(), CV_8UC4,
                         k4a_bgra_frame.get_buffer());

  rgb_image = std::make_unique<sensor_msgs::msg::Image>(
      *cv_bridge::CvImage(std_msgs::msg::Header(), sensor_msgs::image_encodings::BGRA8, rgb_buffer_mat).toImageMsg()
  );

  return K4A_RESULT_SUCCEEDED;
}


k4a_result_t K4AROSDevice::getRgbPointCloudInDepthFrame(const k4a::capture& capture,
                                                        sensor_msgs::msg::PointCloud2::UniquePtr& point_cloud)
{
  const k4a::image k4a_depth_frame = capture.get_depth_image();
  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(),"Cannot render RGB point cloud: no depth frame");
    return K4A_RESULT_FAILED;
  }

  const k4a::image k4a_bgra_frame = capture.get_color_image();
  if (!k4a_bgra_frame)
  {
    RCLCPP_ERROR(this->get_logger(),"Cannot render RGB point cloud: no BGRA frame");
    return K4A_RESULT_FAILED;
  }

  // Transform color image into the depth camera frame:
  calibration_data_.k4a_transformation_.color_image_to_depth_camera(k4a_depth_frame, k4a_bgra_frame,
                                                                    &calibration_data_.transformed_rgb_image_);

  // Tranform depth image to point cloud
  calibration_data_.k4a_transformation_.depth_image_to_point_cloud(k4a_depth_frame, K4A_CALIBRATION_TYPE_DEPTH,
                                                                   &calibration_data_.point_cloud_image_);

  point_cloud->header.frame_id = calibration_data_.tf_prefix_ + calibration_data_.depth_camera_frame_;
  point_cloud->header.stamp = timestampToROS(k4a_depth_frame.get_device_timestamp());

  return fillColorPointCloud(calibration_data_.point_cloud_image_, calibration_data_.transformed_rgb_image_,
                             point_cloud);
}

k4a_result_t K4AROSDevice::getRgbPointCloudInRgbFrame(const k4a::capture& capture,
                                                      sensor_msgs::msg::PointCloud2::UniquePtr& point_cloud)
{
  k4a::image k4a_depth_frame = capture.get_depth_image();
  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(),"Cannot render RGB point cloud: no depth frame");
    return K4A_RESULT_FAILED;
  }

  k4a::image k4a_bgra_frame = capture.get_color_image();
  if (!k4a_bgra_frame)
  {
    RCLCPP_ERROR(this->get_logger(),"Cannot render RGB point cloud: no BGRA frame");
    return K4A_RESULT_FAILED;
  }

  // transform depth image into color camera geometry
  calibration_data_.k4a_transformation_.depth_image_to_color_camera(k4a_depth_frame,
                                                                    &calibration_data_.transformed_depth_image_);

  // Tranform depth image to point cloud (note that this is now from the perspective of the color camera)
  calibration_data_.k4a_transformation_.depth_image_to_point_cloud(
      calibration_data_.transformed_depth_image_, K4A_CALIBRATION_TYPE_COLOR, &calibration_data_.point_cloud_image_);

  point_cloud->header.frame_id = calibration_data_.tf_prefix_ + calibration_data_.rgb_camera_frame_;
  point_cloud->header.stamp = timestampToROS(k4a_depth_frame.get_device_timestamp());

  return fillColorPointCloud(calibration_data_.point_cloud_image_, k4a_bgra_frame, point_cloud);
}

k4a_result_t K4AROSDevice::getPointCloud(const k4a::capture& capture, sensor_msgs::msg::PointCloud2::UniquePtr& point_cloud)
{
  k4a::image k4a_depth_frame = capture.get_depth_image();

  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(),"Cannot render point cloud: no depth frame");
    return K4A_RESULT_FAILED;
  }

  point_cloud->header.frame_id = calibration_data_.tf_prefix_ + calibration_data_.depth_camera_frame_;
  point_cloud->header.stamp = timestampToROS(k4a_depth_frame.get_device_timestamp());

  // Tranform depth image to point cloud
  calibration_data_.k4a_transformation_.depth_image_to_point_cloud(k4a_depth_frame, K4A_CALIBRATION_TYPE_DEPTH,
                                                                   &calibration_data_.point_cloud_image_);

  return fillPointCloud(calibration_data_.point_cloud_image_, point_cloud);
}

k4a_result_t K4AROSDevice::fillColorPointCloud(const k4a::image& pointcloud_image, const k4a::image& color_image,
                                               sensor_msgs::msg::PointCloud2::UniquePtr& point_cloud)
{
  const int src_width = pointcloud_image.get_width_pixels();
  const int src_height = pointcloud_image.get_height_pixels();

  const size_t point_count = static_cast<size_t>(src_width) * src_height;
  const size_t pixel_count = color_image.get_size() / sizeof(BgraPixel);
  if (point_count != pixel_count)
  {
    RCLCPP_WARN(this->get_logger(),"Color and depth image sizes do not match!");
    return K4A_RESULT_FAILED;
  }

  const int ds = std::max(1, params_.point_cloud_downsample_factor);
  const int new_width = src_width / ds;
  const int new_height = src_height / ds;

  // Max range: compare in millimeters against the raw int16 buffer to avoid unnecessary float conversion
  const int16_t max_range_mm = (params_.point_cloud_max_range > 0.0f)
      ? static_cast<int16_t>(std::min(params_.point_cloud_max_range * 1000.0f, static_cast<float>(INT16_MAX)))
      : 0;

  point_cloud->height = new_height;
  point_cloud->width = new_width;
  point_cloud->is_dense = false;
  point_cloud->is_bigendian = false;

  sensor_msgs::PointCloud2Modifier pcd_modifier(*point_cloud);
  pcd_modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");

  sensor_msgs::PointCloud2Iterator<float> iter_x(*point_cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(*point_cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(*point_cloud, "z");

  sensor_msgs::PointCloud2Iterator<uint8_t> iter_r(*point_cloud, "r");
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_g(*point_cloud, "g");
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_b(*point_cloud, "b");

  pcd_modifier.resize(static_cast<size_t>(new_width) * new_height);

  const int16_t* point_cloud_buffer = reinterpret_cast<const int16_t*>(pointcloud_image.get_buffer());
  const uint8_t* color_buffer = color_image.get_buffer();

  for (int row = 0; row < new_height; row++)
  {
    for (int col = 0; col < new_width; col++, ++iter_x, ++iter_y, ++iter_z, ++iter_r, ++iter_g, ++iter_b)
    {
      const size_t i = static_cast<size_t>(row * ds) * src_width + col * ds;
      // Z in image frame:
      int16_t z_raw = point_cloud_buffer[3 * i + 2];
      // Alpha value:
      uint8_t a = color_buffer[4 * i + 3];
      if (z_raw <= 0 || a == 0 || (max_range_mm > 0 && z_raw > max_range_mm))
      {
        *iter_x = *iter_y = *iter_z = std::numeric_limits<float>::quiet_NaN();
        *iter_r = *iter_g = *iter_b = 0;
      }
      else
      {
        constexpr float kMillimeterToMeter = 1.0 / 1000.0f;
        *iter_x = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 0]);
        *iter_y = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 1]);
        *iter_z = kMillimeterToMeter * static_cast<float>(z_raw);

        *iter_r = color_buffer[4 * i + 2];
        *iter_g = color_buffer[4 * i + 1];
        *iter_b = color_buffer[4 * i + 0];
      }
    }
  }

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROSDevice::fillPointCloud(const k4a::image& pointcloud_image, sensor_msgs::msg::PointCloud2::UniquePtr& point_cloud)
{
  const int src_width = pointcloud_image.get_width_pixels();
  const int src_height = pointcloud_image.get_height_pixels();

  const int ds = std::max(1, params_.point_cloud_downsample_factor);
  const int new_width = src_width / ds;
  const int new_height = src_height / ds;

  // Max range: compare in millimeters against the raw int16 buffer to avoid unnecessary float conversion
  const int16_t max_range_mm = (params_.point_cloud_max_range > 0.0f)
      ? static_cast<int16_t>(std::min(params_.point_cloud_max_range * 1000.0f, static_cast<float>(INT16_MAX)))
      : 0;

  point_cloud->height = new_height;
  point_cloud->width = new_width;
  point_cloud->is_dense = false;
  point_cloud->is_bigendian = false;

  sensor_msgs::PointCloud2Modifier pcd_modifier(*point_cloud);
  pcd_modifier.setPointCloud2FieldsByString(1, "xyz");

  sensor_msgs::PointCloud2Iterator<float> iter_x(*point_cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(*point_cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(*point_cloud, "z");

  pcd_modifier.resize(static_cast<size_t>(new_width) * new_height);

  const int16_t* point_cloud_buffer = reinterpret_cast<const int16_t*>(pointcloud_image.get_buffer());

  for (int row = 0; row < new_height; row++)
  {
    for (int col = 0; col < new_width; col++, ++iter_x, ++iter_y, ++iter_z)
    {
      const size_t i = static_cast<size_t>(row * ds) * src_width + col * ds;
      int16_t z_raw = point_cloud_buffer[3 * i + 2];

      if (z_raw <= 0 || (max_range_mm > 0 && z_raw > max_range_mm))
      {
        *iter_x = *iter_y = *iter_z = std::numeric_limits<float>::quiet_NaN();
      }
      else
      {
        constexpr float kMillimeterToMeter = 1.0 / 1000.0f;
        *iter_x = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 0]);
        *iter_y = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 1]);
        *iter_z = kMillimeterToMeter * z_raw;
      }
    }
  }

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROSDevice::getImuFrame(const k4a_imu_sample_t& sample, std::shared_ptr<sensor_msgs::msg::Imu>& imu_msg)
{
  imu_msg->header.frame_id = calibration_data_.tf_prefix_ + calibration_data_.imu_frame_;
  imu_msg->header.stamp = timestampToROS(sample.acc_timestamp_usec);

  // The correct convention in ROS is to publish the raw sensor data, in the
  // sensor coordinate frame. Do that here.
  imu_msg->angular_velocity.x = sample.gyro_sample.xyz.x;
  imu_msg->angular_velocity.y = sample.gyro_sample.xyz.y;
  imu_msg->angular_velocity.z = sample.gyro_sample.xyz.z;

  imu_msg->linear_acceleration.x = sample.acc_sample.xyz.x;
  imu_msg->linear_acceleration.y = sample.acc_sample.xyz.y;
  imu_msg->linear_acceleration.z = sample.acc_sample.xyz.z;

  // Disable the orientation component of the IMU message since it's invalid
  imu_msg->orientation_covariance[0] = -1.0;

  return K4A_RESULT_SUCCEEDED;
}

#if defined(K4A_BODY_TRACKING)
k4a_result_t K4AROSDevice::getBodyMarker(const k4abt_body_t& body, std::shared_ptr<visualization_msgs::msg::Marker> marker_msg, int jointType,
                                         rclcpp::Time capture_time)
{
  k4a_float3_t position = body.skeleton.joints[jointType].position;
  k4a_quaternion_t orientation = body.skeleton.joints[jointType].orientation;

  marker_msg->header.frame_id = calibration_data_.tf_prefix_ + calibration_data_.depth_camera_frame_;
  marker_msg->header.stamp = capture_time;

  // Set the lifetime to 0.25 to prevent flickering for even 5fps configurations.
  // New markers with the same ID will replace old markers as soon as they arrive.
  marker_msg->lifetime = rclcpp::Duration(0.25);
  marker_msg->id = body.id * 100 + jointType;
  marker_msg->type = Marker::SPHERE;

  Color color = BODY_COLOR_PALETTE[body.id % BODY_COLOR_PALETTE.size()];

  marker_msg->color.a = color.a;
  marker_msg->color.r = color.r;
  marker_msg->color.g = color.g;
  marker_msg->color.b = color.b;

  marker_msg->scale.x = 0.05;
  marker_msg->scale.y = 0.05;
  marker_msg->scale.z = 0.05;

  marker_msg->pose.position.x = position.v[0] / 1000.0f;
  marker_msg->pose.position.y = position.v[1] / 1000.0f;
  marker_msg->pose.position.z = position.v[2] / 1000.0f;
  marker_msg->pose.orientation.w = orientation.wxyz.w;
  marker_msg->pose.orientation.x = orientation.wxyz.x;
  marker_msg->pose.orientation.y = orientation.wxyz.y;
  marker_msg->pose.orientation.z = orientation.wxyz.z;

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROSDevice::getBodyIndexMap(const k4abt::frame& body_frame, std::shared_ptr<sensor_msgs::msg::Image> body_index_map_image)
{
  k4a::image k4a_body_index_map = body_frame.get_body_index_map();

  if (!k4a_body_index_map)
  {
    RCLCPP_ERROR(this->get_logger(),"Cannot render body index map: no body index map");
    return K4A_RESULT_FAILED;
  }

  return renderBodyIndexMapToROS(body_index_map_image, k4a_body_index_map, body_frame);
}

k4a_result_t K4AROSDevice::renderBodyIndexMapToROS(std::shared_ptr<sensor_msgs::msg::Image> body_index_map_image,
                                                   k4a::image& k4a_body_index_map, const k4abt::frame& body_frame)
{
  // Access the body index map as an array of uint8 pixels
  BodyIndexMapPixel* body_index_map_frame_buffer = k4a_body_index_map.get_buffer();
  auto body_index_map_pixel_count = k4a_body_index_map.get_size() / sizeof(BodyIndexMapPixel);

  // Build the ROS message
  body_index_map_image->height = k4a_body_index_map.get_height_pixels();
  body_index_map_image->width = k4a_body_index_map.get_width_pixels();
  body_index_map_image->encoding = sensor_msgs::image_encodings::MONO8;
  body_index_map_image->is_bigendian = false;
  body_index_map_image->step = k4a_body_index_map.get_width_pixels() * sizeof(BodyIndexMapPixel);

  // Enlarge the data buffer in the ROS message to hold the frame
  body_index_map_image->data.resize(body_index_map_image->height * body_index_map_image->step);

  // If the pixel doesn't belong to a detected body the pixels value will be 255 (K4ABT_BODY_INDEX_MAP_BACKGROUND).
  // If the pixel belongs to a detected body the value is calculated by body id mod 255.
  // This means that up to body id 254 the value is equals the body id.
  // Afterwards it will lose the relation to the body id and is only a information for the segmentation of the image.
  for (size_t i = 0; i < body_index_map_pixel_count; ++i)
  {
    BodyIndexMapPixel val = body_index_map_frame_buffer[i];
    if (val == K4ABT_BODY_INDEX_MAP_BACKGROUND)
    {
      body_index_map_image->data[i] = K4ABT_BODY_INDEX_MAP_BACKGROUND;
    }
    else
    {
      auto body_id = k4abt_frame_get_body_id(body_frame.handle(), val);
      body_index_map_image->data[i] = body_id % K4ABT_BODY_INDEX_MAP_BACKGROUND;
    }
  }

  return K4A_RESULT_SUCCEEDED;
}
#endif

void K4AROSDevice::framePublisherThread()
{
  rclcpp::Rate loop_rate(params_.fps);

  k4a_result_t result;

  CameraInfo rgb_raw_camera_info;
  CameraInfo depth_raw_camera_info;
  CameraInfo rgb_rect_camera_info;
  CameraInfo depth_rect_camera_info;
  CameraInfo ir_raw_camera_info;

  Time capture_time;

  k4a::capture capture;

  const auto read_camera_infos = [&]() {
    calibration_data_.getDepthCameraInfo(depth_raw_camera_info);
    calibration_data_.getRgbCameraInfo(rgb_raw_camera_info);
    calibration_data_.getDepthCameraInfo(rgb_rect_camera_info);
    calibration_data_.getRgbCameraInfo(depth_rect_camera_info);
    calibration_data_.getDepthCameraInfo(ir_raw_camera_info);
  };
  if (!device_lost_)
  {
    read_camera_infos();
  }

  const std::chrono::milliseconds firstFrameWaitTime = std::chrono::milliseconds(4 * 1000);
  const std::chrono::milliseconds regularFrameWaitTime = std::chrono::milliseconds(1000 * 5 / params_.fps);
  std::chrono::milliseconds waitTime = firstFrameWaitTime;

  // Longer than the ~6 s the kernel needs to declare a hung USB controller dead: closing the camera before that
  // blocks on every transfer, and kept the USB devices from being removed for 34 s (amr4, 2026-12-22). A camera
  // that dropped off USB does not wait for this, reading it fails.
  const std::chrono::seconds noCaptureTimeout(10);
  auto last_capture_time = std::chrono::steady_clock::now();

  unsigned int skipped_captures = 0;
  auto last_skip_log_time = std::chrono::steady_clock::time_point{};

  // Publish decimation: the camera runs at fps, we publish at publish_fps. A frame is published once a publish
  // period (minus half a camera period, against jitter) has passed on the device clock since the last published one.
  const bool decimate = params_.publish_fps > 0 && params_.publish_fps < params_.fps;
  const std::chrono::microseconds publish_threshold =
      decimate ? std::chrono::microseconds(1000000 / params_.publish_fps - 500000 / params_.fps)
               : std::chrono::microseconds(0);
  std::chrono::microseconds last_published_device_ts{ -1 };
  if (decimate)
  {
    RCLCPP_INFO(this->get_logger(), "Camera at %d fps, publishing at %d fps", params_.fps, params_.publish_fps);
  }

  while (running_ && rclcpp::ok())
  {
    // Also set by the IMU thread
    if (device_lost_)
    {
      if (!reconnectDevice())
      {
        return;
      }
      read_camera_infos();
      last_device_reset_time_ = std::chrono::steady_clock::now();
      last_capture_time = std::chrono::steady_clock::now();
      waitTime = firstFrameWaitTime;
    }

    if (k4a_device_)
    {
      // Check for periodic device reset
      if (params_.reset_device_interval > 0)
      {
        const auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::steady_clock::now() - last_device_reset_time_).count();
        if (elapsed >= params_.reset_device_interval)
        {
          reset_before_reconnect_ = true;
          deviceFailed("periodic reset is due");
          continue;
        }
      }

      try
      {
        if (!k4a_device_.get_capture(&capture, waitTime))
        {
          if (std::chrono::steady_clock::now() - last_capture_time > noCaptureTimeout)
          {
            reset_before_reconnect_ = true;
            deviceFailed("no captures");
          }
          else
          {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                  "Failed to poll cameras: trying again...");
          }
          continue;
        }

        // Publish the newest capture, not the oldest queued one. The SDK queues up to 7 synchronized
        // captures (1.4 s at 5 fps). Taking one capture per cycle never drains captures that queued
        // while an iteration took longer than a frame period (start-up, CPU load), so every frame was
        // published that much too late for the rest of the run, while the IMU stayed on time.
        k4a::capture newer_capture;
        while (k4a_device_.get_capture(&newer_capture, std::chrono::milliseconds(0)))
        {
          capture = std::move(newer_capture);
          skipped_captures++;
        }
      }
      catch (const std::exception& e)
      {
        // The camera dropped off USB, or the USB controller died
        deviceFailed(e.what());
        continue;
      }
      if (skipped_captures > 0)
      {
        auto now = std::chrono::steady_clock::now();
        if (now - last_skip_log_time >= std::chrono::seconds(10))
        {
          RCLCPP_WARN(this->get_logger(), "Skipped %u queued capture(s) to publish the newest one", skipped_captures);
          skipped_captures = 0;
          last_skip_log_time = now;
        }
      }

      if (params_.depth_enabled)
      {
        // Update the timestamp offset based on the difference between the system timestamp (i.e., arrival at USB bus)
        // and device timestamp (i.e., hardware clock at exposure start).
        updateTimestampOffset(capture.get_ir_image().get_device_timestamp(),
                              capture.get_ir_image().get_system_timestamp());
      }
      else if (params_.color_enabled)
      {
        updateTimestampOffset(capture.get_color_image().get_device_timestamp(),
                              capture.get_color_image().get_system_timestamp());
      }
      last_capture_time = std::chrono::steady_clock::now();
      waitTime = regularFrameWaitTime;

      if (decimate)
      {
        const std::chrono::microseconds device_ts = getCaptureTimestamp(capture);
        // device_ts < last: the device was recreated and its clock restarted
        if (last_published_device_ts.count() >= 0 && device_ts >= last_published_device_ts &&
            device_ts - last_published_device_ts < publish_threshold)
        {
          continue;
        }
        last_published_device_ts = device_ts;
      }
    }
    else if (k4a_playback_handle_)
    {
      std::lock_guard<std::mutex> guard(k4a_playback_handle_mutex_);
      if (!k4a_playback_handle_.get_next_capture(&capture))
      {
        // rewind recording if looping is enabled
        if (params_.recording_loop_enabled)
        {
          k4a_playback_handle_.seek_timestamp(std::chrono::microseconds(0), K4A_PLAYBACK_SEEK_BEGIN);
          k4a_playback_handle_.get_next_capture(&capture);
          imu_stream_end_of_file_ = false;
          last_imu_time_usec_ = 0;
        }
        else
        {
          RCLCPP_INFO(this->get_logger(),"Recording reached end of file. node cannot continue.");
          rclcpp::shutdown();
          return;
        }
      }

      last_capture_time_usec_ = getCaptureTimestamp(capture).count();
    }

    CompressedImage::SharedPtr rgb_jpeg_frame(new CompressedImage);
    Image::UniquePtr rgb_raw_frame = std::make_unique<Image>();
    Image::UniquePtr rgb_rect_frame = std::make_unique<Image>();
    Image::UniquePtr depth_raw_frame = std::make_unique<Image>();
    Image::UniquePtr depth_rect_frame = std::make_unique<Image>();
    Image::SharedPtr ir_raw_frame(new Image);
    PointCloud2::UniquePtr point_cloud = std::make_unique<PointCloud2>();

    if (params_.depth_enabled)
    {
      // Only do compute if we have subscribers
      // Only create ir frame when we are using a device or we have an ir image.
      // Recordings may not have synchronized captures. For unsynchronized captures without ir image skip ir frame.

      if ((this->count_subscribers("ir/image_raw") > 0 || this->count_subscribers("ir/camera_info") > 0) &&
           (k4a_device_ || capture.get_ir_image() != nullptr))
      {
        // IR images are available in all depth modes
        result = getIrFrame(capture, ir_raw_frame);

        if (result != K4A_RESULT_SUCCEEDED)
        {
          RCLCPP_ERROR_STREAM(this->get_logger(),"Failed to get raw IR frame");
          rclcpp::shutdown();
          return;
        }
        else if (result == K4A_RESULT_SUCCEEDED)
        {
          capture_time = timestampToROS(capture.get_ir_image().get_device_timestamp());

          // Re-sychronize the timestamps with the capture timestamp
          ir_raw_camera_info.header.stamp = capture_time;
          ir_raw_frame->header.stamp = capture_time;
          ir_raw_frame->header.frame_id = calibration_data_.tf_prefix_ + calibration_data_.depth_camera_frame_;

          ir_raw_publisher_.publish(ir_raw_frame);
          ir_raw_camerainfo_publisher_->publish(ir_raw_camera_info);
        }
      }

      // Depth images are not available in PASSIVE_IR mode
      if (calibration_data_.k4a_calibration_.depth_mode != K4A_DEPTH_MODE_PASSIVE_IR)
      {
        // Only create depth frame when we are using a device or we have an depth image.
        // Recordings may not have synchronized captures. For unsynchronized captures without depth image skip depth
        // frame.

          if ((this->count_subscribers("depth/image_raw") > 0 || this->count_subscribers("depth/camera_info") > 0) &&
             (k4a_device_ || capture.get_depth_image() != nullptr))
        {
          result = getDepthFrame(capture, depth_raw_frame);

          if (result != K4A_RESULT_SUCCEEDED)
          {
            RCLCPP_ERROR_STREAM(this->get_logger(),"Failed to get raw depth frame");
            rclcpp::shutdown();
            return;
          }
          else if (result == K4A_RESULT_SUCCEEDED)
          {
            capture_time = timestampToROS(capture.get_depth_image().get_device_timestamp());

            // Re-sychronize the timestamps with the capture timestamp
            depth_raw_camera_info.header.stamp = capture_time;
            depth_raw_frame->header.stamp = capture_time;
            depth_raw_frame->header.frame_id = calibration_data_.tf_prefix_ + calibration_data_.depth_camera_frame_;

            depth_raw_publisher_->publish(std::move(depth_raw_frame));
            depth_raw_camerainfo_publisher_->publish(depth_raw_camera_info);
          }
        }

        // We can only rectify the depth into the color co-ordinates if the color camera is enabled!
        // Only create rect depth frame when we are using a device or we have an depth image.
        // Recordings may not have synchronized captures. For unsynchronized captures without depth image skip rect
        // depth frame.

          if (params_.color_enabled &&
             (this->count_subscribers("depth_to_rgb/image_raw") > 0 ||
              this->count_subscribers("depth_to_rgb/camera_info") > 0) &&
             (k4a_device_ || capture.get_depth_image() != nullptr))
        {
          result = getDepthFrame(capture, depth_rect_frame, true /* rectified */);

          if (result != K4A_RESULT_SUCCEEDED)
          {
            RCLCPP_ERROR_STREAM(this->get_logger(),"Failed to get rectifed depth frame");
            rclcpp::shutdown();
            return;
          }
          else if (result == K4A_RESULT_SUCCEEDED)
          {
            capture_time = timestampToROS(capture.get_depth_image().get_device_timestamp());

            depth_rect_frame->header.stamp = capture_time;
            depth_rect_frame->header.frame_id = calibration_data_.tf_prefix_ + calibration_data_.rgb_camera_frame_;
            depth_rect_publisher_->publish(std::move(depth_rect_frame));

            // Re-synchronize the header timestamps since we cache the camera calibration message
            depth_rect_camera_info.header.stamp = capture_time;
            depth_rect_camerainfo_publisher_->publish(depth_rect_camera_info);
          }
        }

#if defined(K4A_BODY_TRACKING)
        // Publish body markers when body tracking is enabled and a depth image is available
        if (params_.body_tracking_enabled && k4abt_tracker_queue_size_ < 3 &&
            (this->count_subscribers("body_tracking_data") > 0 || this->count_subscribers("body_index_map/image_raw") > 0))
        {
          if (!k4abt_tracker_.enqueue_capture(capture))
          {
            RCLCPP_ERROR(this->get_logger(),"Error! Add capture to tracker process queue failed!");
            rclcpp::shutdown();
            return;
          }
          else
          {
            ++k4abt_tracker_queue_size_;
          }
        }
#endif
      }
    }

    // Decoded only now, after the depth outputs are out, so that depth does not wait for the colour decode
    if (k4a_device_ && params_.decode_color_in_driver && !decodeColorInDriver(capture))
    {
      continue;  // drops the colour outputs and the point cloud of this capture
    }

    if (params_.color_enabled)
    {
      // Only create rgb frame when we are using a device or we have a color image.
      // Recordings may not have synchronized captures. For unsynchronized captures without color image skip rgb frame.
      if (params_.color_format == "jpeg")
      {
        if ((this->count_subscribers("rgb/image_raw/compressed") > 0 || this->count_subscribers("rgb/camera_info") > 0) &&
            (k4a_device_ || capture.get_color_image() != nullptr))
        {
          result = getJpegRgbFrame(capture, rgb_jpeg_frame);

          if (result != K4A_RESULT_SUCCEEDED)
          {
            RCLCPP_ERROR_STREAM(this->get_logger(),"Failed to get Jpeg frame");
            rclcpp::shutdown();
            return;
          }

          capture_time = timestampToROS(capture.get_color_image().get_device_timestamp());

          rgb_jpeg_frame->header.stamp = capture_time;
          rgb_jpeg_frame->header.frame_id = calibration_data_.tf_prefix_ + calibration_data_.rgb_camera_frame_;
          rgb_jpeg_publisher_->publish(*rgb_jpeg_frame);

          // Re-synchronize the header timestamps since we cache the camera calibration message
          rgb_raw_camera_info.header.stamp = capture_time;
          rgb_raw_camerainfo_publisher_->publish(rgb_raw_camera_info);
        }
      }
      else if (params_.color_format == "bgra")
      {
        if ((this->count_subscribers("rgb/image_raw") > 0 || this->count_subscribers("rgb/camera_info") > 0) &&
            (k4a_device_ || capture.get_color_image() != nullptr))
        {
          result = getRbgFrame(capture, rgb_raw_frame);

          if (result != K4A_RESULT_SUCCEEDED)
          {
            RCLCPP_ERROR_STREAM(this->get_logger(),"Failed to get RGB frame");
            rclcpp::shutdown();
            return;
          }

          capture_time = timestampToROS(capture.get_color_image().get_device_timestamp());

          rgb_raw_frame->header.stamp = capture_time;
          rgb_raw_frame->header.frame_id = calibration_data_.tf_prefix_ + calibration_data_.rgb_camera_frame_;
          rgb_raw_publisher_->publish(std::move(rgb_raw_frame));

          // Re-synchronize the header timestamps since we cache the camera calibration message
          rgb_raw_camera_info.header.stamp = capture_time;
          rgb_raw_camerainfo_publisher_->publish(rgb_raw_camera_info);
        }

        // We can only rectify the color into the depth co-ordinates if the depth camera is enabled and processing depth
        // data Only create rgb rect frame when we are using a device or we have a synchronized image. Recordings may
        // not have synchronized captures. For unsynchronized captures image skip rgb rect frame.

        if (params_.depth_enabled && (calibration_data_.k4a_calibration_.depth_mode != K4A_DEPTH_MODE_PASSIVE_IR) &&
            (this->count_subscribers("rgb_to_depth/image_raw") > 0 || this->count_subscribers("rgb_to_depth/camera_info") > 0) &&
            (k4a_device_ || (capture.get_color_image() != nullptr && capture.get_depth_image() != nullptr)))
        {
          result = getRbgFrame(capture, rgb_rect_frame, true /* rectified */);

          if (result != K4A_RESULT_SUCCEEDED)
          {
            RCLCPP_ERROR_STREAM(this->get_logger(),"Failed to get rectifed depth frame");
            rclcpp::shutdown();
            return;
          }

          capture_time = timestampToROS(capture.get_color_image().get_device_timestamp());

          rgb_rect_frame->header.stamp = capture_time;
          rgb_rect_frame->header.frame_id = calibration_data_.tf_prefix_ + calibration_data_.depth_camera_frame_;
          rgb_rect_publisher_->publish(std::move(rgb_rect_frame));

          // Re-synchronize the header timestamps since we cache the camera calibration message
          rgb_rect_camera_info.header.stamp = capture_time;
          rgb_rect_camerainfo_publisher_->publish(rgb_rect_camera_info);
        }
      }
    }

    // Only create pointcloud when we are using a device or we have a synchronized image.
    // Recordings may not have synchronized captures. In unsynchronized captures skip point cloud.

    if (this->count_subscribers("points2") > 0 &&
      (k4a_device_ || (capture.get_color_image() != nullptr && capture.get_depth_image() != nullptr)))
    {
      if (params_.rgb_point_cloud)
      {
        if (params_.point_cloud_in_depth_frame)
        {
          result = getRgbPointCloudInDepthFrame(capture, point_cloud);
        }
        else
        {
          result = getRgbPointCloudInRgbFrame(capture, point_cloud);
        }

        if (result != K4A_RESULT_SUCCEEDED)
        {
          RCLCPP_ERROR_STREAM(this->get_logger(),"Failed to get RGB Point Cloud");
          rclcpp::shutdown();
          return;
        }
      }
      else if (params_.point_cloud)
      {
        result = getPointCloud(capture, point_cloud);

        if (result != K4A_RESULT_SUCCEEDED)
        {
          RCLCPP_ERROR_STREAM(this->get_logger(),"Failed to get Point Cloud");
          rclcpp::shutdown();
          return;
        }
      }

      if (params_.point_cloud || params_.rgb_point_cloud)
      {
        pointcloud_publisher_->publish(std::move(point_cloud));
      }
    }

    // A live device paces this loop itself: get_capture() blocks until the next capture arrives.
    // A fixed-rate sleep on top of that is not phase-locked to the camera and kept every frame
    // waiting in the SDK queue for up to one frame period.
    if (!k4a_device_)
    {
      loop_rate.sleep();
    }
  }
}

#if defined(K4A_BODY_TRACKING)
void K4AROSDevice::bodyPublisherThread()
{
  while (running_ && rclcpp::ok())
  {
    if (k4abt_tracker_queue_size_ > 0)
    {
      k4abt::frame body_frame = k4abt_tracker_.pop_result();
      --k4abt_tracker_queue_size_;

      if (body_frame == nullptr)
      {
        RCLCPP_ERROR_STREAM(this->get_logger(),"Pop body frame result failed!");
        rclcpp::shutdown();
        return;
      }
      else
      {
        auto capture_time = timestampToROS(body_frame.get_device_timestamp());
        
        if (this->count_subscribers("body_tracking_data") > 0)
        {
          // Joint marker array
          MarkerArray::SharedPtr markerArrayPtr(new MarkerArray);
          auto num_bodies = body_frame.get_num_bodies();
          for (size_t i = 0; i < num_bodies; ++i)
          {
            k4abt_body_t body = body_frame.get_body(i);
            for (int j = 0; j < (int) K4ABT_JOINT_COUNT; ++j)
            {
              Marker::SharedPtr markerPtr(new Marker);
              getBodyMarker(body, markerPtr, j, capture_time);
              markerArrayPtr->markers.push_back(*markerPtr);
            }
          }
          body_marker_publisher_->publish(*markerArrayPtr);
        }

        if (this->count_subscribers("body_index_map/image_raw") > 0)
        {
          // Body index map
          Image::SharedPtr body_index_map_frame(new Image);
          auto result = getBodyIndexMap(body_frame, body_index_map_frame);

          if (result != K4A_RESULT_SUCCEEDED)
          {
            RCLCPP_ERROR_STREAM(this->get_logger(),"Failed to get body index map");
            rclcpp::shutdown();
            return;
          }
          else if (result == K4A_RESULT_SUCCEEDED)
          {
            // Re-sychronize the timestamps with the capture timestamp
            body_index_map_frame->header.stamp = capture_time;
            body_index_map_frame->header.frame_id =
                calibration_data_.tf_prefix_ + calibration_data_.depth_camera_frame_;

            body_index_map_publisher_.publish(body_index_map_frame);
          }
        }
      }
    }
    else
    {
      std::this_thread::sleep_for(std::chrono::milliseconds{ 20 });
    }
  }
}
#endif

k4a_imu_sample_t K4AROSDevice::computeMeanIMUSample(const std::vector<k4a_imu_sample_t>& samples)
{
  // Compute mean sample
  // Using double-precision version of imu sample struct to avoid overflow
  k4a_imu_accumulator_t mean;
  for (auto imu_sample : samples)
  {
    mean += imu_sample;
  }
  float num_samples = samples.size();
  mean /= num_samples;

  // Convert to floating point
  k4a_imu_sample_t mean_float;
  mean.to_float(mean_float);
  // Use most timestamp of most recent sample
  mean_float.acc_timestamp_usec = samples.back().acc_timestamp_usec;
  mean_float.gyro_timestamp_usec = samples.back().gyro_timestamp_usec;

  return mean_float;
}

void K4AROSDevice::imuPublisherThread()
{
  rclcpp::Rate loop_rate(300);

  k4a_result_t result;
  k4a_imu_sample_t sample;

  // For IMU throttling
  unsigned int count = 0;
  unsigned int target_count = IMU_MAX_RATE / params_.imu_rate_target;
  std::vector<k4a_imu_sample_t> accumulated_samples;
  accumulated_samples.reserve(target_count);
  bool throttling = target_count > 1;

  while (running_ && rclcpp::ok())
  {
    std::unique_lock<std::mutex> device_lock(k4a_device_mutex_);
    // The frame publisher thread is about to replace the device
    if (device_lost_)
    {
      device_lock.unlock();
      loop_rate.sleep();
      continue;
    }

    if (k4a_device_)
    {
      // IMU messages are delivered in batches at 300 Hz. Drain the queue of IMU messages by
      // constantly reading until we get a timeout
      bool read = false;
      do
      {
        try
        {
          read = k4a_device_.get_imu_sample(&sample, std::chrono::milliseconds(0));
        }
        catch (const std::exception& e)
        {
          // Uncaught, this ended the whole process (AMRNAV-8835)
          deviceFailed(e.what());
          read = false;
        }

        if (read)
        {
          if (throttling)
          {
            accumulated_samples.push_back(sample);
            count++;
          }

          if (count % target_count == 0)
          {
            Imu::SharedPtr imu_msg(new Imu);

            if (throttling)
            {
              k4a_imu_sample_t mean_sample_float = computeMeanIMUSample(accumulated_samples);
              result = getImuFrame(mean_sample_float, imu_msg);
              accumulated_samples.clear();
              count = 0;
            }
            else
            {
              result = getImuFrame(sample, imu_msg);
            }

            RCLCPP_ERROR_EXPRESSION(this->get_logger(), result != K4A_RESULT_SUCCEEDED, "Failed to get IMU frame");

            if (std::abs(imu_msg->angular_velocity.x) > DBL_EPSILON ||
                std::abs(imu_msg->angular_velocity.y) > DBL_EPSILON ||
                std::abs(imu_msg->angular_velocity.z) > DBL_EPSILON){
              imu_orientation_publisher_->publish(*imu_msg);
            }
          }
        }

      } while (read);
    }
    else if (k4a_playback_handle_)
    {
      // publish imu messages as long as the imu timestamp is less than the last capture timestamp to catch up to the
      // cameras compare signed with unsigned shouldn't cause a problem because timestamps should always be positive
      while (last_imu_time_usec_ <= last_capture_time_usec_ && !imu_stream_end_of_file_)
      {
        std::lock_guard<std::mutex> guard(k4a_playback_handle_mutex_);
        if (!k4a_playback_handle_.get_next_imu_sample(&sample))
        {
          imu_stream_end_of_file_ = true;
        }
        else
        {
          if (throttling)
          {
            accumulated_samples.push_back(sample);
            count++;
          }

          if (count % target_count == 0)
          {
            Imu::SharedPtr imu_msg(new Imu);

            if (throttling)
            {
              k4a_imu_sample_t mean_sample_float = computeMeanIMUSample(accumulated_samples);
              result = getImuFrame(mean_sample_float, imu_msg);
              accumulated_samples.clear();
              count = 0;
            }
            else
            {
              result = getImuFrame(sample, imu_msg);
            }

            RCLCPP_ERROR_EXPRESSION(this->get_logger(), result != K4A_RESULT_SUCCEEDED, "Failed to get IMU frame");

            if (std::abs(imu_msg->angular_velocity.x) > DBL_EPSILON ||
                std::abs(imu_msg->angular_velocity.y) > DBL_EPSILON ||
                std::abs(imu_msg->angular_velocity.z) > DBL_EPSILON){
              imu_orientation_publisher_->publish(*imu_msg);
            }

            last_imu_time_usec_ = sample.acc_timestamp_usec;
          }
        }
      }
    }
    device_lock.unlock();
    loop_rate.sleep();
  }
}

std::chrono::microseconds K4AROSDevice::getCaptureTimestamp(const k4a::capture& capture)
{
  // Captures don't actually have timestamps, images do, so we have to look at all the images
  // associated with the capture.  We just return the first one we get back.
  //
  // We check the IR capture instead of the depth capture because if the depth camera is started
  // in passive IR mode, it only has an IR image (i.e. no depth image), but there is no mode
  // where a capture will have a depth image but not an IR image.
  //
  const auto irImage = capture.get_ir_image();
  if (irImage != nullptr)
  {
    return irImage.get_device_timestamp();
  }

  const auto colorImage = capture.get_color_image();
  if (colorImage != nullptr)
  {
    return colorImage.get_device_timestamp();
  }

  return std::chrono::microseconds::zero();
}

// Converts a k4a *device* timestamp to a ros::Time object
rclcpp::Time K4AROSDevice::timestampToROS(const std::chrono::microseconds& k4a_timestamp_us)
{
  // This will give INCORRECT timestamps until the first image.
  if (device_to_realtime_offset_.count() == 0)
  {
    initializeTimestampOffset(k4a_timestamp_us);
  }

  std::chrono::nanoseconds timestamp_in_realtime = k4a_timestamp_us + device_to_realtime_offset_;
  rclcpp::Time ros_time(timestamp_in_realtime.count(), RCL_ROS_TIME);
  return ros_time;
}

// Converts a k4a_imu_sample_t timestamp to a ros::Time object
rclcpp::Time K4AROSDevice::timestampToROS(const uint64_t& k4a_timestamp_us)
{
  return timestampToROS(std::chrono::microseconds(k4a_timestamp_us));
}

void K4AROSDevice::initializeTimestampOffset(const std::chrono::microseconds& k4a_device_timestamp_us)
{
  // We have no better guess than "now".
  std::chrono::nanoseconds realtime_clock = std::chrono::system_clock::now().time_since_epoch();

  device_to_realtime_offset_ = realtime_clock - k4a_device_timestamp_us;

  RCLCPP_WARN_STREAM(this->get_logger(), "Initializing the device to realtime offset based on wall clock: "
                  << device_to_realtime_offset_.count() << " ns");
}

void K4AROSDevice::updateTimestampOffset(const std::chrono::microseconds& k4a_device_timestamp_us,
                                         const std::chrono::nanoseconds& k4a_system_timestamp_ns)
{
  // System timestamp is on monotonic system clock.
  // Device time is on AKDK hardware clock.
  // We want to continuously estimate diff between realtime and AKDK hardware clock as low-pass offset.
  // This consists of two parts: device to monotonic, and monotonic to realtime.

  // First figure out realtime to monotonic offset. This will change to keep updating it.
  std::chrono::nanoseconds realtime_clock = std::chrono::system_clock::now().time_since_epoch();
  std::chrono::nanoseconds monotonic_clock = std::chrono::steady_clock::now().time_since_epoch();

  std::chrono::nanoseconds monotonic_to_realtime = realtime_clock - monotonic_clock;

  // Next figure out the other part (combined).
  std::chrono::nanoseconds device_to_realtime =
      k4a_system_timestamp_ns - k4a_device_timestamp_us + monotonic_to_realtime;
  // If we're over a second off, just snap into place.
  if (device_to_realtime_offset_.count() == 0 ||
      std::abs((device_to_realtime_offset_ - device_to_realtime).count()) > 1e7)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Initializing or re-initializing the device to realtime offset: " << device_to_realtime.count()
                                                                                      << " ns");
    device_to_realtime_offset_ = device_to_realtime;
  }
  else
  {
    // Low-pass filter!
    constexpr double alpha = 0.10;
    device_to_realtime_offset_ = device_to_realtime_offset_ +
                                 std::chrono::nanoseconds(static_cast<int64_t>(
                                     std::floor(alpha * (device_to_realtime - device_to_realtime_offset_).count())));
  }
}

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(K4AROSDevice)
