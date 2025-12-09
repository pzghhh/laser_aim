#include "auto_aim/detector.hpp"
#include "io/camera.hpp"
#include "tools/exiter.hpp"
#include <iostream>
#include <opencv2/opencv.hpp>
#include <chrono>

const std::string keys =
    "{help h usage ? |                     | 输出命令行参数说明}"
    "{config-path c  | configs/camera.yaml | yaml配置文件路径 }"
    "{d display      |                     | 显示视频流       }";

double delta_time(
  const std::chrono::steady_clock::time_point & a, const std::chrono::steady_clock::time_point & b)
{
  std::chrono::duration<double> c = a - b;
  return c.count();
}

int main(int argc, char *argv[])
{
    cv::CommandLineParser cli(argc, argv, keys);
    if (cli.has("help")) {
        cli.printMessage();
        return 0;
    }

    tools::Exiter exiter;

    auto config_path = cli.get<std::string>("config-path");
    bool display = cli.has("display");

    // 使用从配置文件初始化的相机
    io::Camera camera(config_path);

    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
    auto last_stamp = std::chrono::steady_clock::now();

    SimpleLightDetector detector;

    cv::namedWindow("实时检测", cv::WINDOW_NORMAL);
    cv::resizeWindow("实时检测", 800, 600);

    int frame_count = 0;
    float fps = 0.0f;

    while (!exiter.exit()) {
        camera.read(img, timestamp);

        auto dt = delta_time(timestamp, last_stamp);
        last_stamp = timestamp;

        if (!img.empty()) {
            // 执行检测
            std::vector<cv::Point2f> centers = detector.detect(img);

            // 绘制结果
            cv::Mat display_img = img.clone();
            detector.drawResults(display_img);

            // FPS 和目标数统计
            frame_count++;
            fps = 1 / dt; // 简单计算帧率

            if (display) {
                cv::putText(display_img, "FPS: " + std::to_string(static_cast<int>(fps)), cv::Point(10, 30),
                            cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
                cv::putText(display_img, "Targets: " + std::to_string(centers.size()), cv::Point(10, 60),
                            cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 0, 255), 2);

                cv::imshow("实时检测", display_img);
                if (cv::waitKey(1) == 'q') break;
            }
        } else {
            std::cerr << "警告: 获取到空图像，跳过..." << std::endl;
        }

    }

    cv::destroyAllWindows();
    std::cout << "程序正常结束。" << std::endl;

    return 0;
}