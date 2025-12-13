#include "auto_aim/detector.hpp"
#include "auto_aim/solve_pnp.hpp"
#include "io/camera.hpp"
#include "tools/exiter.hpp"
#include <iostream>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <cmath>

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
    cv::Mat camera_matrix=(cv::Mat_<double>(3, 3) <<
    1785.4881526822305, 0, 672.4806478241826,
    0, 1785.026019470562, 559.89603224794314,
    0,  0,  1);
    cv::Mat dist_coeffs=(cv::Mat_<double>(1, 5) <<
    -0.076005079619881746, 0.11182817466388446, 0.0005362204787722057, -0.0027546300984895122, 0);
    // 使用从配置文件初始化的相机
    io::Camera camera(config_path);

    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
    auto last_stamp = std::chrono::steady_clock::now();

    SimpleLightDetector detector;
    LaserPnP laser_pnp(camera_matrix, dist_coeffs);

    cv::namedWindow("实时检测", cv::WINDOW_NORMAL);
    cv::resizeWindow("实时检测", 800, 600);

    int frame_count = 0;
    float fps = 0.0f;
while (!exiter.exit()) {
    camera.read(img, timestamp);

    auto dt = delta_time(timestamp, last_stamp);
    last_stamp = timestamp;

    if (img.empty()) {
        std::cerr << "警告: 获取到空图像，跳过..." << std::endl;
        continue;
    }

    auto pairs = detector.detectDetailed(img);
    cv::Mat display_img = img.clone();

    for (const auto &pair : pairs)
    {
        cv::Mat rvec, tvec;
        if (!laser_pnp.solve(
                pair,
                rvec, tvec))
            continue;

        double tx = tvec.at<double>(0);
        double ty = tvec.at<double>(1);
        double tz = tvec.at<double>(2);

        double yaw   = std::atan2(tx, tz) * 180.0 / CV_PI;
        double pitch = std::atan2(-ty, tz) * 180.0 / CV_PI;

        cv::putText(display_img,
                    "Y:" + std::to_string(yaw) + " P:" + std::to_string(pitch),
                    pair.center,
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.5,
                    cv::Scalar(0, 255, 255),
                    1);
    }

    detector.drawResults(display_img);

    if (display) {
        cv::imshow("实时检测", display_img);
        if (cv::waitKey(1) == 'q') break;
    }
}

    cv::destroyAllWindows();
    std::cout << "程序正常结束。" << std::endl;

    return 0;
}


