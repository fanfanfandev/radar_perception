#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <visualization_msgs/MarkerArray.h>
#include <visualization_msgs/Marker.h>
#include <std_msgs/Float32.h>
#include <fstream>
#include <algorithm>
#include <random>
#include <numeric>
#include <cmath>
#include <Eigen/Dense>
#include "radar_structs.h"

void parseCloud(const sensor_msgs::PointCloud2&, std::vector<RadarPoint>&);
void buildMarkers(const std::vector<RadarPoint>&,
                  visualization_msgs::MarkerArray&,
                  const std::string&);

ros::Publisher marker_pub;
ros::Publisher velx_pub;
ros::Publisher velocity_pub;
std::ofstream csv;

constexpr float DEG2RAD = M_PI / 180.0f;
constexpr float VELOCITY_FILTER_ALPHA = 0.2f;

Eigen::Vector3f filtered_velocity = Eigen::Vector3f::Zero();
bool has_filtered_velocity = false;

// =================== 速度RANSAC数据结构 ===================
struct DopplerPoint
{
    float az;   // 方位角，单位 rad 或 deg，使用前统一转换。
    float el;   // 俯仰角，单位 rad 或 deg，使用前统一转换。
    float vr;   // 径向速度，单位 m/s。
};

// 对一帧毫米波点云做聚合后的主数据摘要。
// 这些量用于快速观察当前雷达检测质量和主目标分布。
struct RadarFrameSummary
{
    size_t total_points = 0;    // 原始点数，直接来自 PointCloud2 消息。
    size_t valid_points = 0;    // 通过 det_valid 和有限值检查后的有效点数。
    size_t doppler_points = 0;  // 参与速度估计的点数，通常是 Top-N 有效点。
    float mean_x = 0.0f;        // 主目标簇在 x 方向的截尾均值，单位 m。
    float mean_y = 0.0f;        // 主目标簇在 y 方向的截尾均值，单位 m。
    float mean_z = 0.0f;        // 主目标簇在 z 方向的截尾均值，单位 m。
    float mean_vr = 0.0f;       // 主目标簇径向速度截尾均值，单位 m/s。
    float mean_range = 0.0f;    // 主目标簇距离截尾均值，单位 m。
    float mean_az = 0.0f;       // 主目标簇方位角截尾均值，单位 rad 或 deg，取决于上游输入。
    float mean_el = 0.0f;       // 主目标簇俯仰角截尾均值，单位 rad 或 deg，取决于上游输入。
    float max_snr = 0.0f;       // 当前帧有效点中的最大信噪比。
    float max_det_conf = 0.0f;  // 当前帧有效点中的最大检测置信度。
};

// RANSAC 速度估计的输出结果。
struct VelocityEstimateResult
{
    bool success = false;                       // 是否成功估计出雷达自身三维速度。
    Eigen::Vector3f velocity = Eigen::Vector3f::Zero(); // 雷达自运动速度向量，单位 m/s。
    std::vector<int> inliers;                   // 与估计结果一致的内点索引。
};

// =================== 工具函数 ===================
Eigen::Vector3f dirFromAngles(float az, float el)
{
    // 有些雷达协议输出角度是 deg，这里做一次轻量兼容：
    // 当绝对值明显大于 pi 时，按角度制转换到弧度制。
    if (fabs(az) > 3.2) az *= DEG2RAD;
    if (fabs(el) > 3.2) el *= DEG2RAD;

    // 将方位角和俯仰角转换为目标视线方向的单位向量。
    return Eigen::Vector3f(
        cos(el) * cos(az),
        cos(el) * sin(az),
        sin(el)
    );
}

// =================== 三点解算 ===================
bool solveVelocity3(const std::vector<DopplerPoint>& pts,
                    const std::vector<int>& idx,
                    Eigen::Vector3f& V)
{
    Eigen::Matrix3f A;
    Eigen::Vector3f b;

    for (int i = 0; i < 3; i++)
    {
        Eigen::Vector3f d = dirFromAngles(
            pts[idx[i]].az,
            pts[idx[i]].el
        );
        A.row(i) = d.transpose();
        b(i) = -pts[idx[i]].vr;
    }

    if (fabs(A.determinant()) < 1e-3)
        return false;

    V = A.inverse() * b;
    return true;
}

// =================== 最小二乘精修 ===================
Eigen::Vector3f refineLSQ(const std::vector<DopplerPoint>& inliers)
{
    Eigen::MatrixXf A(inliers.size(), 3);
    Eigen::VectorXf b(inliers.size());

    for (size_t i = 0; i < inliers.size(); i++)
    {
        Eigen::Vector3f d =
            dirFromAngles(inliers[i].az, inliers[i].el);
        A.row(i) = d.transpose();
        b(i) = -inliers[i].vr;
    }

    return (A.transpose() * A).ldlt()
            .solve(A.transpose() * b);
}

// =================== RANSAC主算法 ===================
bool estimateVelocityRANSAC3D(
    const std::vector<DopplerPoint>& pts,
    Eigen::Vector3f& bestV,
    std::vector<int>& best_inliers)
{
    // 三维速度至少需要 3 个具有足够角度差异的观测点。
    if (pts.size() < 6) return false;

    constexpr int K = 150;
    constexpr float TH = 0.25f;   // 径向速度残差阈值，单位 m/s。
    constexpr float MIN_AZ_SPREAD = 8.0f * DEG2RAD;
    constexpr float MIN_EL_SPREAD = 2.0f * DEG2RAD;

    std::default_random_engine rng;
    std::uniform_int_distribution<int> dist(0, pts.size() - 1);

    int best_count = 0;

    for (int k = 0; k < K; k++)
    {
        int i1, i2, i3;
        do {
            i1 = dist(rng);
            i2 = dist(rng);
            i3 = dist(rng);
        } while (i1 == i2 || i1 == i3 || i2 == i3);

        const float az_min = std::min({pts[i1].az, pts[i2].az, pts[i3].az});
        const float az_max = std::max({pts[i1].az, pts[i2].az, pts[i3].az});
        const float el_min = std::min({pts[i1].el, pts[i2].el, pts[i3].el});
        const float el_max = std::max({pts[i1].el, pts[i2].el, pts[i3].el});

        // 三维解算除了方位角分散，还需要一定的俯仰角差异，否则 z 方向不可观。
        if ((az_max - az_min) < MIN_AZ_SPREAD ||
            (el_max - el_min) < MIN_EL_SPREAD)
            continue;

        Eigen::Vector3f V3;
        if (!solveVelocity3(pts, {i1, i2, i3}, V3))
            continue;

        // 统计满足速度残差约束的内点集合。
        std::vector<int> inliers;
        for (size_t i = 0; i < pts.size(); i++)
        {
            auto d = dirFromAngles(pts[i].az, pts[i].el);
            float err = fabs(d.dot(V3) + pts[i].vr);
            if (err < TH)
                inliers.push_back(i);
        }

        if ((int)inliers.size() > best_count)
        {
            best_count = inliers.size();
            bestV = V3;
            best_inliers = inliers;
        }
    }

    if (best_count < 6)
        return false;

    // 使用三维最小二乘对 RANSAC 内点进行精修。
    std::vector<DopplerPoint> inlier_points;
    inlier_points.reserve(best_inliers.size());
    for (int idx : best_inliers)
        inlier_points.push_back(pts[idx]);

    bestV = refineLSQ(inlier_points);
    return true;
}

float trimmedMean(std::vector<float> values)
{
    // 截尾均值用于抑制极大值和极小值对主目标统计的干扰。
    if (values.empty()) return 0.0f;
    if (values.size() <= 2)
    {
        const float sum = std::accumulate(values.begin(), values.end(), 0.0f);
        return sum / static_cast<float>(values.size());
    }

    const auto minmax = std::minmax_element(values.begin(), values.end());
    float sum = std::accumulate(values.begin(), values.end(), 0.0f);
    sum -= *minmax.first;
    sum -= *minmax.second;
    return sum / static_cast<float>(values.size() - 2);
}

bool isFiniteRadarPoint(const RadarPoint& p)
{
    // 过滤掉 NaN/Inf，避免后续均值统计和速度估计异常。
    return std::isfinite(p.x) &&
           std::isfinite(p.y) &&
           std::isfinite(p.z) &&
           std::isfinite(p.range) &&
           std::isfinite(p.velocity) &&
           std::isfinite(p.azimuth) &&
           std::isfinite(p.elevation) &&
           std::isfinite(p.snr) &&
           std::isfinite(p.det_conf);
}

bool isUsableRadarPoint(const RadarPoint& p)
{
    // 当前节点将 det_valid 非 0 且关键物理量有限的点视为可用点。
    return p.det_valid && isFiniteRadarPoint(p);
}

std::vector<const RadarPoint*> collectTopDetections(const std::vector<RadarPoint>& points,
                                                    size_t top_n)
{
    std::vector<const RadarPoint*> selected;
    selected.reserve(points.size());

    // 先保留协议层面有效的点，再按 det_conf 和 snr 选出主目标集合。
    for (const auto& point : points)
    {
        if (isUsableRadarPoint(point))
            selected.push_back(&point);
    }

    std::sort(selected.begin(), selected.end(),
              [](const RadarPoint* lhs, const RadarPoint* rhs)
              {
                  if (lhs->det_conf == rhs->det_conf)
                      return lhs->snr > rhs->snr;
                  return lhs->det_conf > rhs->det_conf;
              });

    if (selected.size() > top_n)
        selected.resize(top_n);

    return selected;
}

RadarFrameSummary summarizeFrame(const std::vector<RadarPoint>& points,
                                 const std::vector<const RadarPoint*>& selected_points)
{
    RadarFrameSummary summary;
    summary.total_points = points.size();

    // 先在全量有效点上统计整体质量指标。
    for (const auto& point : points)
    {
        if (!isUsableRadarPoint(point))
            continue;

        ++summary.valid_points;
        summary.max_snr = std::max(summary.max_snr, point.snr);
        summary.max_det_conf = std::max(summary.max_det_conf,
                                        static_cast<float>(point.det_conf));
    }

    if (selected_points.empty())
        return summary;

    // 再在 Top-N 主目标上统计位置、距离、角度和径向速度的代表值。
    std::vector<float> xs;
    std::vector<float> ys;
    std::vector<float> zs;
    std::vector<float> vrs;
    std::vector<float> ranges;
    std::vector<float> azs;
    std::vector<float> els;

    xs.reserve(selected_points.size());
    ys.reserve(selected_points.size());
    zs.reserve(selected_points.size());
    vrs.reserve(selected_points.size());
    ranges.reserve(selected_points.size());
    azs.reserve(selected_points.size());
    els.reserve(selected_points.size());

    for (const RadarPoint* point : selected_points)
    {
        xs.push_back(point->x);
        ys.push_back(point->y);
        zs.push_back(point->z);
        vrs.push_back(point->velocity);
        ranges.push_back(point->range);
        azs.push_back(point->azimuth);
        els.push_back(point->elevation);
    }

    summary.mean_x = trimmedMean(xs);
    summary.mean_y = trimmedMean(ys);
    summary.mean_z = trimmedMean(zs);
    summary.mean_vr = trimmedMean(vrs);
    summary.mean_range = trimmedMean(ranges);
    summary.mean_az = trimmedMean(azs);
    summary.mean_el = trimmedMean(els);
    summary.doppler_points = selected_points.size();
    return summary;
}

std::vector<DopplerPoint> buildDopplerPoints(const std::vector<const RadarPoint*>& selected_points)
{
    std::vector<DopplerPoint> doppler_points;
    doppler_points.reserve(selected_points.size());

    // RANSAC 只需要角度和径向速度，因此这里抽取最小必要数据。
    for (const RadarPoint* point : selected_points)
    {
        DopplerPoint doppler_point;
        doppler_point.az = point->azimuth;
        doppler_point.el = point->elevation;
        doppler_point.vr = point->velocity;
        doppler_points.push_back(doppler_point);
    }

    return doppler_points;
}

VelocityEstimateResult estimateVelocity(const std::vector<DopplerPoint>& doppler_points)
{
    VelocityEstimateResult result;
    result.success = estimateVelocityRANSAC3D(doppler_points,
                                              result.velocity,
                                              result.inliers);
    return result;
}

Eigen::Vector3f lowPassFilterVelocity(const Eigen::Vector3f& raw_velocity)
{
    // 一阶低通滤波：
    // filtered = alpha * raw + (1 - alpha) * previous
    // alpha 越小，输出越平滑，但响应越慢。
    if (!has_filtered_velocity)
    {
        filtered_velocity = raw_velocity;
        has_filtered_velocity = true;
        return filtered_velocity;
    }

    filtered_velocity =
        VELOCITY_FILTER_ALPHA * raw_velocity +
        (1.0f - VELOCITY_FILTER_ALPHA) * filtered_velocity;
    return filtered_velocity;
}

void logFrameSummary(const RadarFrameSummary& summary,
                     const std::vector<const RadarPoint*>& selected_points,
                     const VelocityEstimateResult& velocity_result)
{
    // 输出当前帧的核心物理量：
    // total/valid/top: 原始点数、有效点数、参与主统计的 Top 点数
    // range: 主目标簇平均距离，单位 m
    // vr: 主目标簇平均径向速度，单位 m/s
    // center: 主目标簇中心位置，单位 m
    // az/el: 主目标簇平均角度
    // max_snr/max_conf: 当前帧最强检测质量指标
    ROS_INFO_THROTTLE(
        0.5,
        "Radar summary | total=%zu valid=%zu top=%zu range=%.2fm vr=%.2fm/s "
        "center=(%.2f, %.2f, %.2f) az=%.2f el=%.2f max_snr=%.2f max_conf=%.0f",
        summary.total_points,
        summary.valid_points,
        selected_points.size(),
        summary.mean_range,
        summary.mean_vr,
        summary.mean_x,
        summary.mean_y,
        summary.mean_z,
        summary.mean_az,
        summary.mean_el,
        summary.max_snr,
        summary.max_det_conf);

    if (!selected_points.empty())
    {
        const RadarPoint& best = *selected_points.front();
        // 输出当前最可信检测点：
        // pos: 空间位置，单位 m
        // range: 径向距离，单位 m
        // vr: 径向速度，单位 m/s
        // snr/rcs/conf: 回波质量与检测可信度
        // track: 上游关联轨迹 ID
        ROS_INFO_THROTTLE(
            0.5,
            "Radar top detection | pos=(%.2f, %.2f, %.2f) range=%.2f vr=%.2f "
            "snr=%.2f rcs=%.2f conf=%u track=%u",
            best.x,
            best.y,
            best.z,
            best.range,
            best.velocity,
            best.snr,
            best.rcs,
            best.det_conf,
            best.assoc_trk_id);
    }

    if (velocity_result.success)
    {
        // ego velocity 为基于多普勒一致性反推的雷达三维自运动速度，单位 m/s。
        ROS_INFO_THROTTLE(
            0.5,
            "Radar ego velocity | vx=%.2f vy=%.2f vz=%.2f inliers=%zu/%zu",
            velocity_result.velocity.x(),
            velocity_result.velocity.y(),
            velocity_result.velocity.z(),
            velocity_result.inliers.size(),
            summary.doppler_points);
    }
    else
    {
        ROS_WARN_THROTTLE(1.0,
                          "Radar ego velocity estimation failed, publish fallback 0.0 m/s");
    }
}


// =================== CSV ===================
void writeHeader()
{
    // CSV 列名与 RadarPoint 字段顺序保持一致，便于离线分析和复现。
    csv << "x,y,z,abs_v,range,velocity,azimuth,elevation,snr,rcs,power,"
           "ambig_state,motion_pat,same_rv,peak,vel_amb_fac,det_conf,"
           "track_id,det_valid,q,sin_azim_snr,range_idx,azim_idx,"
           "doppler_idx,strategy_flg,dbf_power,sub_band_idx\n";
}

void writePoint(const RadarPoint& p)
{
    // 导出原始点级物理量，保留 parser.cpp 解包后的完整字段。
    csv << p.x << "," << p.y << "," << p.z << ","
        << p.abs_v << "," << p.range << "," << p.velocity << ","
        << p.azimuth << "," << p.elevation << ","
        << p.snr << "," << p.rcs << "," << p.power << ","
        << p.att_e_det_ambig_state << ","
        << p.att_e_det_motion_pat << ","
        << p.att_obj_same_rv << ","
        << p.att_peak << ","
        << p.vel_amb_fac << ","
        << p.det_conf << ","
        << p.assoc_trk_id << ","
        << p.det_valid << ","
        << p.q << ","
        << p.sin_azim_snr_lin << ","
        << p.range_idx << ","
        << p.azim_idx << ","
        << p.doppler_idx << ","
        << p.strategy_flg << ","
        << p.dbf_power << ","
        << p.sub_band_idx << "\n";
}

// =================== 主回调 ===================
void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg)
{
    std::vector<RadarPoint> points;

    // Step 1: 按 parser.cpp 的字节定义将 PointCloud2 解包为 RadarPoint 数组。
    parseCloud(*msg, points);

    const size_t TOP_N = 50;

    // Step 2: 从有效检测中选出最可信的 Top-N 点，作为主目标集合。
    const std::vector<const RadarPoint*> selected_points =
        collectTopDetections(points, TOP_N);

    // Step 3: 基于主目标集合做帧级统计，输出主要物理量。
    const RadarFrameSummary summary = summarizeFrame(points, selected_points);

    // Step 4: 抽取角度和径向速度，构造雷达自运动的多普勒估计输入。
    const std::vector<DopplerPoint> doppler_points =
        buildDopplerPoints(selected_points);

    // Step 5: 使用静态环境点的多普勒约束估计雷达三维自运动速度。
    const VelocityEstimateResult velocity_result = estimateVelocity(doppler_points);
    std_msgs::Float32 vx_msg;
    geometry_msgs::Vector3Stamped velocity_msg;
    velocity_msg.header = msg->header;
    if (velocity_result.success)
    {
        const Eigen::Vector3f smoothed_velocity =
            lowPassFilterVelocity(velocity_result.velocity);
        vx_msg.data = smoothed_velocity.x();
        velocity_msg.vector.x = smoothed_velocity.x();
        velocity_msg.vector.y = smoothed_velocity.y();
        velocity_msg.vector.z = smoothed_velocity.z();
    }
    else
    {
        vx_msg.data = 0.0f;
        velocity_msg.vector.x = 0.0f;
        velocity_msg.vector.y = 0.0f;
        velocity_msg.vector.z = 0.0f;
    }
    velx_pub.publish(vx_msg);
    velocity_pub.publish(velocity_msg);

    // Step 6: 打印当前帧核心输出，便于在线观察毫米波主要数据。
    logFrameSummary(summary, selected_points, velocity_result);

    // Step 7: 发布点级可视化结果。
    visualization_msgs::MarkerArray markers;
    buildMarkers(points, markers, msg->header.frame_id);
    marker_pub.publish(markers);
}

// =================== 主函数 ===================
int main(int argc, char** argv)
{
    ros::init(argc, argv, "radar_perception_node");
    ros::NodeHandle nh;

    csv.open("radar_dump.csv");
    writeHeader();

    marker_pub = nh.advertise<visualization_msgs::MarkerArray>("radar_markers", 1);
    velx_pub = nh.advertise<std_msgs::Float32>("radar_vel_x", 1);
    velocity_pub = nh.advertise<geometry_msgs::Vector3Stamped>("radar_velocity", 1);
    ros::Subscriber sub = nh.subscribe("radar_points", 1, cloudCallback);

    ROS_INFO("Radar perception node started (RANSAC velocity enabled)");
    ros::spin();
    csv.close();
    return 0;
}
