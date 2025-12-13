#ifndef ARMOR_POSE_ESTIMATOR_HPP
#define ARMOR_POSE_ESTIMATOR_HPP

#include "detector.hpp"
#include <opencv2/opencv.hpp>
#include <vector>

// 扩展SimpleLightDetector::PairResult结构体以包含角点信息
struct ExtendedPairResult : public SimpleLightDetector::PairResult
{
    cv::Point2f corner_tl; // 左上角
    cv::Point2f corner_tr; // 右上角
    cv::Point2f corner_br; // 右下角
    cv::Point2f corner_bl; // 左下角

    ExtendedPairResult() = default;

    ExtendedPairResult(const SimpleLightDetector::PairResult &base)
    {
        // 复制基础字段
        center = base.center;
        light1_center = base.light1_center;
        light2_center = base.light2_center;
        width = base.width;
        height = base.height;
        angle = base.angle;
        confidence = base.confidence;
    }

    // 计算装甲板四个角点
    std::vector<cv::Point2f> getCorners() const
    {
        std::vector<cv::Point2f> corners(4);
        corners[0] = corner_tl; // 左上
        corners[1] = corner_tr; // 右上
        corners[2] = corner_br; // 右下
        corners[3] = corner_bl; // 左下
        return corners;
    }
};

// 增强版灯条检测器，支持角点计算
class EnhancedLightDetector : public SimpleLightDetector
{
public:
    // 扩展检测函数返回包含角点的详细信息
    std::vector<ExtendedPairResult> detectWithCorners(const cv::Mat &image);

private:
    // 计算装甲板四个角点
    void computeArmorCorners(const SimpleLightDetector::PairResult &pair, ExtendedPairResult &extPair);
};

class ArmorPoseEstimator
{
public:
    struct PoseResult
    {
        cv::Vec3d translation;  // 平移向量 [x, y, z] (单位: 米)
        cv::Vec3d rotation;     // 旋转向量 (弧度)
        cv::Mat rotationMatrix; // 旋转矩阵
        double distance;        // 直线距离 (米)
        double horizontalDist;  // 水平距离 (米)
        double yaw;             // 水平偏转角 (度)
        double pitch;           // 垂直俯仰角 (度)
        double roll;            // 滚转角 (度)
        bool valid;             // 位姿估计是否有效

        PoseResult() : valid(false) {}
    };

    // 构造函数，需要传入相机内参矩阵和畸变系数
    ArmorPoseEstimator(const cv::Mat &cameraMatrix, const cv::Mat &distCoeffs);

    // 使用装甲板四个角点估计位姿
    PoseResult estimatePose(const std::vector<cv::Point2f> &corners);

    // 使用SimpleLightDetector的结果进行位姿估计
    PoseResult estimateFromDetector(const ExtendedPairResult &pair);

    // 从旋转矩阵计算欧拉角 (ZYX顺序)
    void calculateEulerAngles(const cv::Mat &rotationMatrix, double &roll, double &pitch, double &yaw);

private:
    cv::Mat cameraMatrix_;                   // 相机内参矩阵
    cv::Mat distCoeffs_;                     // 畸变系数
    std::vector<cv::Point3f> armorPoints3D_; // 装甲板3D模型点
};

#endif // ARMOR_POSE_ESTIMATOR_HPP