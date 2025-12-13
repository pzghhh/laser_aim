#include "pnp_solver.hpp"
#include <opencv2/calib3d.hpp>
#include <cmath>

// EnhancedLightDetector 实现
std::vector<ExtendedPairResult> EnhancedLightDetector::detectWithCorners(const cv::Mat &image)
{
    // 先执行常规检测
    auto pairs = detectDetailed(image);

    std::vector<ExtendedPairResult> extendedPairs;
    extendedPairs.reserve(pairs.size());

    for (const auto &pair : pairs)
    {
        ExtendedPairResult extPair(pair);

        // 计算装甲板四个角点
        computeArmorCorners(pair, extPair);

        extendedPairs.push_back(extPair);
    }

    return extendedPairs;
}

void EnhancedLightDetector::computeArmorCorners(const SimpleLightDetector::PairResult &pair, ExtendedPairResult &extPair)
{
    // 计算装甲板方向向量
    cv::Point2f direction = pair.light2_center - pair.light1_center;
    float directionLength = std::sqrt(direction.x * direction.x + direction.y * direction.y);

    if (directionLength > 0)
    {
        direction *= 1.0f / directionLength; // 归一化
    }

    // 计算垂直方向向量
    cv::Point2f perpendicular(-direction.y, direction.x);

    // 装甲板中心点
    cv::Point2f center = pair.center;

    // 计算角点位置
    cv::Point2f halfWidth = perpendicular * (pair.width / 2.0f);
    cv::Point2f halfHeight = direction * (pair.height / 2.0f);

    // 四个角点
    extPair.corner_tl = center - halfWidth - halfHeight; // 左上
    extPair.corner_tr = center + halfWidth - halfHeight; // 右上
    extPair.corner_br = center + halfWidth + halfHeight; // 右下
    extPair.corner_bl = center - halfWidth + halfHeight; // 左下
}

ArmorPoseEstimator::ArmorPoseEstimator(const cv::Mat &cameraMatrix, const cv::Mat &distCoeffs)
    : cameraMatrix_(cameraMatrix), distCoeffs_(distCoeffs)
{

    // 使用已知的灯条长度和装甲板宽度（单位：米）
    constexpr float armor_width = 0.230f;  // 两灯条外沿距离（或中心距，根据定义调整）
    constexpr float light_length = 0.135f; // 灯条物理长度（135mm）

    // 四个角点：左上、右上、右下、左下
    armorPoints3D_.push_back(cv::Point3f(-armor_width / 2.0f, light_length / 2.0f, 0.0f));  // TL
    armorPoints3D_.push_back(cv::Point3f(armor_width / 2.0f, light_length / 2.0f, 0.0f));   // TR
    armorPoints3D_.push_back(cv::Point3f(armor_width / 2.0f, -light_length / 2.0f, 0.0f));  // BR
    armorPoints3D_.push_back(cv::Point3f(-armor_width / 2.0f, -light_length / 2.0f, 0.0f)); // BL
}

ArmorPoseEstimator::PoseResult ArmorPoseEstimator::estimatePose(const std::vector<cv::Point2f> &corners)
{
    PoseResult result;

    if (corners.size() != 4)
    {
        result.valid = false;
        return result;
    }

    cv::Vec3d rvec, tvec;
    cv::Mat rmat;

    // 使用 solvePnP 估计位姿
    bool success = cv::solvePnP(armorPoints3D_, corners, cameraMatrix_, distCoeffs_,
                                rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);

    if (!success)
    {
        result.valid = false;
        return result;
    }

    // 转换为旋转矩阵
    cv::Rodrigues(rvec, rmat);

    // 填充结果
    result.translation = tvec;
    result.rotation = rvec;
    result.rotationMatrix = rmat;
    result.valid = true;

    // 计算距离信息
    result.distance = std::sqrt(tvec[0] * tvec[0] + tvec[1] * tvec[1] + tvec[2] * tvec[2]);
    result.horizontalDist = std::sqrt(tvec[0] * tvec[0] + tvec[1] * tvec[1]);

    // 计算欧拉角 (简化估算，实际应用中建议使用完整的旋转矩阵到欧拉角转换)
    result.yaw = std::atan2(tvec[1], tvec[0]) * 180.0 / CV_PI;
    result.pitch = std::atan2(tvec[2], std::sqrt(tvec[0] * tvec[0] + tvec[1] * tvec[1])) * 180.0 / CV_PI;

    // 从旋转矩阵计算更精确的欧拉角
    calculateEulerAngles(rmat, result.roll, result.pitch, result.yaw);

    return result;
}

void ArmorPoseEstimator::calculateEulerAngles(const cv::Mat &rotationMatrix, double &roll, double &pitch, double &yaw)
{
    // 检查矩阵维度
    if (rotationMatrix.rows != 3 || rotationMatrix.cols != 3)
    {
        roll = pitch = yaw = 0.0;
        return;
    }

    double sy = std::sqrt(rotationMatrix.at<double>(0, 0) * rotationMatrix.at<double>(0, 0) +
                          rotationMatrix.at<double>(1, 0) * rotationMatrix.at<double>(1, 0));

    bool singular = sy < 1e-6; // 检查奇异情况

    if (!singular)
    {
        roll = std::atan2(rotationMatrix.at<double>(2, 1), rotationMatrix.at<double>(2, 2));
        pitch = std::atan2(-rotationMatrix.at<double>(2, 0), sy);
        yaw = std::atan2(rotationMatrix.at<double>(1, 0), rotationMatrix.at<double>(0, 0));
    }
    else
    {
        roll = std::atan2(-rotationMatrix.at<double>(1, 2), rotationMatrix.at<double>(1, 1));
        pitch = std::atan2(-rotationMatrix.at<double>(2, 0), sy);
        yaw = 0;
    }

    // 转换为度
    roll *= 180.0 / CV_PI;
    pitch *= 180.0 / CV_PI;
    yaw *= 180.0 / CV_PI;
}

ArmorPoseEstimator::PoseResult ArmorPoseEstimator::estimateFromDetector(const ExtendedPairResult &pair)
{
    // 从配对结果中提取装甲板四个角点
    std::vector<cv::Point2f> corners = pair.getCorners();

    // 估计位姿
    return estimatePose(corners);
}
