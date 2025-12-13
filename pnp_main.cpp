#include "auto_aim/detector.hpp"
#include "auto_aim/pnp_solver.hpp"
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
    const std::chrono::steady_clock::time_point &a, const std::chrono::steady_clock::time_point &b)
{
    std::chrono::duration<double> c = a - b;
    return c.count();
}

int main(int argc, char *argv[])
{
    cv::CommandLineParser cli(argc, argv, keys);
    if (cli.has("help"))
    {
        cli.printMessage();
        return 0;
    }

    tools::Exiter exiter;

    auto config_path = cli.get<std::string>("config-path");
    bool display = cli.has("display");

    // 初始化相机
    io::Camera camera(config_path);

    // // 获取相机内参和畸变系数（请确保 Camera 类提供这些方法）
    // cv::Mat camera_matrix = camera.getCameraMatrix();
    // cv::Mat dist_coeffs = camera.getDistCoeffs();

    // 初始化位姿估计器
    ArmorPoseEstimator pose_estimator(camera_matrix, dist_coeffs);

    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
    auto last_stamp = std::chrono::steady_clock::now();

    SimpleLightDetector detector;

    if (display)
    {
        cv::namedWindow("实时检测", cv::WINDOW_NORMAL);
        cv::resizeWindow("实时检测", 800, 600);
    }

    int frame_count = 0;
    float fps = 0.0f;

    while (!exiter.exit())
    {
        camera.read(img, timestamp);

        auto dt = delta_time(timestamp, last_stamp);
        last_stamp = timestamp;

        if (!img.empty())
        {
            // Step 1: 执行灯条检测与配对（需返回 PairResult 列表）
            auto pair_results = detector.detectDetailed(img); // 假设此函数存在

            // Step 2: 绘制原始检测结果（灯条+配对框）
            cv::Mat display_img = img.clone();
            detector.drawResults(display_img);

            // Step 3: 对每个配对结果进行 PnP 位姿解算
            for (const auto &pair : pair_results)
            {
                // 判断左右灯条
                bool light1_is_left = (pair.light1_center.x < pair.light2_center.x);

                // 构建四角点（顺序：TL, TR, BR, BL）
                std::vector<cv::Point2f> corners;
                if (light1_is_left)
                {
                    corners = {
                        pair.light1_top,
                        pair.light2_top,
                        pair.light2_bottom,
                        pair.light1_bottom};
                }
                else
                {
                    corners = {
                        pair.light2_top,
                        pair.light1_top,
                        pair.light1_bottom,
                        pair.light2_bottom};
                }

                // Step 4: 调用 PnP 解算
                auto pose = pose_estimator.estimatePose(corners);

                if (pose.valid)
                {
                    // 在图像上绘制中心点或装甲板轮廓（可选）
                    cv::circle(display_img, pose.translation[2] > 0 ? cv::Point2f(pair.center.x, pair.center.y) : cv::Point2f(),
                               5, cv::Scalar(0, 255, 255), -1);

                    // Step 5: 显示关键参数（只显示第一个有效目标，避免重叠）
                    static const cv::Point text_org(10, 90);
                    std::string info =
                        "Dist: " + std::to_string(static_cast<int>(pose.distance * 100)) + "cm | "
                                                                                           "Yaw: " +
                        std::to_string(static_cast<int>(pose.yaw)) + "° | "
                                                                     "Pitch: " +
                        std::to_string(static_cast<int>(pose.pitch)) + "°";

                    cv::putText(display_img, info, text_org,
                                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 0), 2);
                    break; // 只显示最近/第一个目标的信息
                }
            }

            // FPS 和目标数统计
            frame_count++;
            fps = (dt > 0) ? 1.0f / static_cast<float>(dt) : 0.0f;

            if (display)
            {
                cv::putText(display_img, "FPS: " + std::to_string(static_cast<int>(fps)), cv::Point(10, 30),
                            cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
                cv::putText(display_img, "Targets: " + std::to_string(pair_results.size()), cv::Point(10, 60),
                            cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 0, 255), 2);

                cv::imshow("实时检测", display_img);
                if (cv::waitKey(1) == 'q')
                    break;
            }
        }
        else
        {
            std::cerr << "警告: 获取到空图像，跳过..." << std::endl;
        }
    }

    cv::destroyAllWindows();
    std::cout << "程序正常结束。" << std::endl;
    return 0;
}