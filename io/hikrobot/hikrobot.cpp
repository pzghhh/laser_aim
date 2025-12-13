#include "hikrobot.hpp"
#include <chrono>
#include <libusb-1.0/libusb.h>
using namespace std::chrono_literals;

namespace io
{
HikRobot::HikRobot(double exposure_ms, double gain, const std::string & vid_pid)
: exposure_us_(exposure_ms * 1e3), gain_(gain), queue_(1), daemon_quit_(false), vid_(-1), pid_(-1)
{
  std::cout << "[HikRobot] Constructor called." << std::endl;
  set_vid_pid(vid_pid);
  std::cout << "[HikRobot] VID:PID = " << std::hex << vid_ << ":" << pid_ << std::dec << std::endl;

  int r = libusb_init(NULL);
  if (r < 0) {
    std::cerr << "[HikRobot] ERROR: libusb_init failed!" << std::endl;
  }

  daemon_thread_ = std::thread{[this] {
    std::cout << "[HikRobot::daemon] Daemon thread started." << std::endl;
    capture_start();

    while (!daemon_quit_) {
      std::this_thread::sleep_for(100ms);

      if (capturing_) continue;

      std::cout << "[HikRobot::daemon] Camera not capturing, restarting..." << std::endl;
      capture_stop();
      reset_usb();
      capture_start();
    }

    capture_stop();
    std::cout << "[HikRobot::daemon] Daemon thread exiting." << std::endl;
  }};
}

HikRobot::~HikRobot()
{
  daemon_quit_ = true;
  if (daemon_thread_.joinable()) daemon_thread_.join();
}

void HikRobot::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  std::cout << "[HikRobot::read] Waiting for frame from queue..." << std::endl;
  CameraData data;
  queue_.pop(data);  // 注意：如果队列为空会阻塞！

  if (data.img.empty()) {
    std::cout << "[HikRobot::read] WARNING: Popped empty image!" << std::endl;
  } else {
    std::cout << "[HikRobot::read] Got image: " 
              << data.img.cols << "x" << data.img.rows 
              << ", ch=" << data.img.channels() << std::endl;
  }
  img = data.img;
  timestamp = data.timestamp;
}


void HikRobot::capture_start()
{
  std::cout << "[HikRobot::capture_start] Starting camera capture..." << std::endl;
  capturing_ = false;
  capture_quit_ = false;

  unsigned int ret;

  MV_CC_DEVICE_INFO_LIST device_list;
  ret = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
  if (ret != MV_OK) {
    std::cerr << "[HikRobot::capture_start] EnumDevices failed! Error: " << ret << std::endl;
    return;
  }

  std::cout << "[HikRobot::capture_start] Found " << device_list.nDeviceNum << " devices." << std::endl;
  if (device_list.nDeviceNum == 0) {
    std::cerr << "[HikRobot::capture_start] No camera found!" << std::endl;
    return;
  }

  ret = MV_CC_CreateHandle(&handle_, device_list.pDeviceInfo[0]);
  if (ret != MV_OK) {
    std::cerr << "[HikRobot::capture_start] CreateHandle failed! Error: " << ret << std::endl;
    return;
  }

  ret = MV_CC_OpenDevice(handle_);
  if (ret != MV_OK) {
    std::cerr << "[HikRobot::capture_start] OpenDevice failed! Error: " << ret << std::endl;
    return;
  }

  // 设置参数
  set_enum_value("BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);
  set_enum_value("ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  set_enum_value("GainAuto", MV_GAIN_MODE_OFF);
  set_float_value("ExposureTime", exposure_us_);
  set_float_value("GAIN", gain_);  // ⚠️ 注意：海康有些型号是 "GAIN" 而不是 "Gain"
  MV_CC_SetFrameRate(handle_, 150);

  ret = MV_CC_StartGrabbing(handle_);
  if (ret != MV_OK) {
    std::cerr << "[HikRobot::capture_start] StartGrabbing failed! Error: " << ret << std::endl;
    return;
  }

  std::cout << "[HikRobot::capture_start] Camera started successfully!" << std::endl;

  capture_thread_ = std::thread{[this] {
    capturing_ = true;
    std::cout << "[HikRobot::capture_thread] Capture thread running." << std::endl;

    MV_FRAME_OUT raw;
    unsigned int nMsec = 100;

    while (!capture_quit_) {
      unsigned int ret = MV_CC_GetImageBuffer(handle_, &raw, nMsec);
      if (ret != MV_OK) {
        std::cerr << "[HikRobot::capture_thread] GetImageBuffer failed! Error: " << ret << std::endl;
        break;
      }

      auto timestamp = std::chrono::steady_clock::now();
      cv::Mat img(cv::Size(raw.stFrameInfo.nWidth, raw.stFrameInfo.nHeight), CV_8U, raw.pBufAddr);

      // 检查像素格式
      auto pixel_type = raw.stFrameInfo.enPixelType;
      std::cout << "[HikRobot::capture_thread] PixelType: " << pixel_type << std::endl;

      cv::Mat dst_image;
      static const std::unordered_map<MvGvspPixelType, cv::ColorConversionCodes> type_map = {
          {PixelType_Gvsp_BayerGR8, cv::COLOR_BayerGR2RGB},
          {PixelType_Gvsp_BayerRG8, cv::COLOR_BayerRG2RGB},
          {PixelType_Gvsp_BayerGB8, cv::COLOR_BayerGB2RGB},
          {PixelType_Gvsp_BayerBG8, cv::COLOR_BayerBG2RGB}
      };

      if (type_map.count(pixel_type)) {
          cv::cvtColor(img, dst_image, type_map.at(pixel_type));
          cv::cvtColor(dst_image, dst_image, cv::COLOR_RGB2BGR); // OpenCV 是 BGR
      } else if (pixel_type == PixelType_Gvsp_Mono8) {
          dst_image = img.clone(); // 灰度图直接用
      } else {
          std::cerr << "[HikRobot::capture_thread] Unsupported pixel type: " << pixel_type << std::endl;
          dst_image = cv::Mat(); // 空图
      }

      if (!dst_image.empty()) {
          queue_.push({dst_image, timestamp});
          std::cout << "[HikRobot::capture_thread] Frame pushed to queue." << std::endl;
      }

      ret = MV_CC_FreeImageBuffer(handle_, &raw);
      if (ret != MV_OK) {
        std::cerr << "[HikRobot::capture_thread] FreeImageBuffer failed! Error: " << ret << std::endl;
        break;
      }
    }

    capturing_ = false;
    std::cout << "[HikRobot::capture_thread] Capture thread exited." << std::endl;
  }};
}

void HikRobot::capture_stop()
{
  capture_quit_ = true;
  if (capture_thread_.joinable()) capture_thread_.join();

  unsigned int ret;

  ret = MV_CC_StopGrabbing(handle_);
  if (ret != MV_OK) {
    return;
  }

  ret = MV_CC_CloseDevice(handle_);
  if (ret != MV_OK) {
    return;
  }

  ret = MV_CC_DestroyHandle(handle_);
  if (ret != MV_OK) {
    return;
  }
}

void HikRobot::set_float_value(const std::string & name, double value)
{
  unsigned int ret = MV_CC_SetFloatValue(handle_, name.c_str(), value);
  (void)ret; // suppress unused warning if needed
}

void HikRobot::set_enum_value(const std::string & name, unsigned int value)
{
  unsigned int ret = MV_CC_SetEnumValue(handle_, name.c_str(), value);
  (void)ret; // suppress unused warning if needed
}

void HikRobot::set_vid_pid(const std::string & vid_pid)
{
  auto index = vid_pid.find(':');
  if (index == std::string::npos) {
    return;
  }

  auto vid_str = vid_pid.substr(0, index);
  auto pid_str = vid_pid.substr(index + 1);

  try {
    vid_ = std::stoi(vid_str, 0, 16);
    pid_ = std::stoi(pid_str, 0, 16);
  } catch (const std::exception &) {
    // silently ignore invalid format
  }
}

void HikRobot::reset_usb() const
{
  if (vid_ == -1 || pid_ == -1) return;

  auto handle = libusb_open_device_with_vid_pid(NULL, vid_, pid_);
  if (!handle) {
    return;
  }

  libusb_reset_device(handle);
  libusb_close(handle);
}

}  // namespace io