#include "camera.hpp"

#include <iostream>  // 👈 添加这行用于输出日志
#include <stdexcept>

#include "hikrobot/hikrobot.hpp"
#include "tools/yaml.hpp"

namespace io
{
Camera::Camera(const std::string & config_path)
{
  std::cout << "[Camera] Loading config from: " << config_path << std::endl;

  auto yaml = tools::load(config_path);
  auto camera_name = tools::read<std::string>(yaml, "camera_name");
  auto exposure_ms = tools::read<double>(yaml, "exposure_ms");

  std::cout << "[Camera] camera_name = " << camera_name << std::endl;
  std::cout << "[Camera] exposure_ms = " << exposure_ms << std::endl;

  if (camera_name == "hikrobot") {
    auto gain = tools::read<double>(yaml, "gain");
    auto vid_pid = tools::read<std::string>(yaml, "vid_pid");
    std::cout << "[Camera] gain = " << gain << ", vid_pid = " << vid_pid << std::endl;

    camera_ = std::make_unique<HikRobot>(exposure_ms, gain, vid_pid);

    // 可选：检查初始化是否成功（如果 HikRobot 有 is_valid() 方法）
    // 如果没有，可以在 HikRobot 构造函数或 init() 中加日志
  }
  else {
    throw std::runtime_error("Unknown camera_name: " + camera_name + "!");
  }

  std::cout << "[Camera] Initialization completed." << std::endl;
}

void Camera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  // 调用底层相机读取
  camera_->read(img, timestamp);

  // 调试：检查图像是否为空
  if (img.empty()) {
    std::cout << "[Camera::read] WARNING: Got empty image!" << std::endl;
  } else {
    std::cout << "[Camera::read] OK: Image size = " << img.cols << "x" << img.rows
              << ", channels = " << img.channels()
              << ", type = " << img.type() << std::endl;
    // OpenCV 类型说明：CV_8UC1=0, CV_8UC3=16, CV_8UC4=24 等
  }
}

}  // namespace io