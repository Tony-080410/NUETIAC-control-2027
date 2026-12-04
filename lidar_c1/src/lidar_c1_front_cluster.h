#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "sl_lidar.h"

namespace lidar_c1 {

/**
 * 坐标系约定（默认标准机器人右手系，right_positive = false）：
 *
 *               +X (车头正前方, angle_deg = 0°)
 *                      ^
 *                      |
 *   +Y (正左方) <------+------> -Y (正右方)
 *   (+90°)           (雷达)      (-90°)
 *
 * - 只保留前方 180°：angle_deg ∈ [-fov_half_deg, +fov_half_deg]（默认 [-90°, +90°]）
 * - x_mm = dist_mm * cos(angle_rad)  （恒 >= 0，车头向前为正）
 * - y_mm = dist_mm * sin(angle_rad)  （默认向左为正、向右为负；若设 right_positive = true 则向右为正）
 */

struct ScanPoint {
    float   raw_angle_deg; // 思岚雷达原始角度 [0, 360)，顺时针增大
    float   angle_deg;     // 相对车头前方角度 [-90, +90]
    float   dist_mm;       // 测距距离 (mm)
    float   x_mm;          // 车头正前方坐标 (mm)
    float   y_mm;          // 横向坐标 (mm)
    uint8_t quality;       // 回波质量
    int     round_idx;     // 所属扫描圈号（0 ~ scan_rounds-1，单帧时为 0）
};

struct CylinderCluster {
    float center_x_mm;      // 拟合后的圆柱圆心 X (mm, 向前为正)
    float center_y_mm;      // 拟合后的圆柱圆心 Y (mm, 默认向左为正)
    float center_dist_mm;   // 圆心到雷达的直线距离 (mm)
    float center_angle_deg; // 圆心相对车头的角度 [-90, +90] (deg)

    float surface_x_mm;     // 弧面点云质心 X (mm)
    float surface_y_mm;     // 弧面点云质心 Y (mm)
    float width_mm;         // 该簇点云最大跨度宽度 (mm)
    int   point_count;      // 累计命中的总点数（多圈总计）
    int   hit_rounds;       // 在本次扫描中被命中的不同圈数（如 20 圈中命中 18 圈）
    float angle_min_deg;    // 簇覆盖的最小相对角度 (deg)
    float angle_max_deg;    // 簇覆盖的最大相对角度 (deg)
};

struct FrontClusterConfig {
    // 1. 前方 180 度视场与安装方向
    float front_zero_deg = 0.0f;   // 车头正前方对应雷达原始角度 (deg)；雷达转 180° 安装填 180.0f
    float fov_half_deg   = 90.0f;  // 半视场角：90.0f => 只输出前方 180° [-90°, +90°]
    bool  right_positive = false;  // false: 左正右负 (右手系); true: 右正左负 (与思岚顺时针一致)

    // 2. 有效检测范围 (ROI) 与质量过滤
    float   min_range_mm   = 120.0f;   // 最小有效距离 (mm)，避开 C1 50mm 盲区与车体遮挡
    float   max_range_mm   = 2500.0f;  // 最大有效距离 (mm)，按场地检测范围调整
    bool    enable_roi_box = false;    // 需要矩形检测区域时置 true
    float   roi_x_min_mm   = 120.0f;
    float   roi_x_max_mm   = 2500.0f;
    float   roi_y_min_mm   = -1500.0f;
    float   roi_y_max_mm   = 1500.0f;
    uint8_t min_quality    = 10;       // 最小回波质量（置 0 仅滤 dist==0）

    // 3. 多圈扫描与 2D 近邻聚类参数（默认按 20 圈 + 直径 10cm = 100mm 圆柱调优）
    int   scan_rounds          = 20;     // 单次调用默认连续扫描 20 圈（~2 秒 @ 10Hz）
    int   warmup_rounds        = 2;      // 冷启动时先丢弃前 2 圈电机加速不稳定帧
    float cylinder_diameter_mm = 100.0f; // 圆柱直径 (mm)：10cm = 100mm（物料块可改 50~65）
    int   min_cluster_points   = 2;      // 范围内扫到 2 次及以上即输出圆心
    int   min_hit_rounds       = 2;      // 多圈模式下至少命中 2 圈（滤除单圈偶发飞点；单圈模式自动降为 1）
    float cluster_merge_dist_mm = 70.0f; // 2D 空间欧氏近邻归类距离 (mm)：相近点自动归为一类

    // 4. 宽度去墙滤波与圆心拟合
    bool  enable_width_filter  = true;   // 过滤墙壁/长挡板等超宽轮廓
    float min_cluster_width_mm = 0.0f;   // 最小跨度 (mm)，默认 0 不误杀 2 点远距离圆柱
    float max_cluster_width_mm = 165.0f; // 最大跨度 (mm)，10cm 圆柱 20 圈含噪声约 90~135mm，墙体 > 250mm
    bool  compensate_radius    = true;   // true: 拟合圆柱几何圆心；false: 直接输出表面质心
};

struct FrontScanResult {
    int                          completed_rounds = 0; // 实际成功采集的圈数
    std::vector<ScanPoint>       front_points;         // 前方 180° 内有效扫描点（多圈汇总）
    std::vector<CylinderCluster> clusters;             // 聚类拟合出的圆柱圆心列表（由近到远排序）
};

// 不透明设备句柄：主函数无需接触思岚 SDK 内部指针
struct LidarC1Handle;

/**
 * 【推荐：一行直接放进小车完整任务主函数的全包调用】
 * 单次调用自动完成：打开 C1 (460800) → 丢弃冷启动预热帧 → 连续扫描 scan_rounds 圈（默认 20 圈）
 * → 仅取前方 180° 范围 → 近邻聚类并拟合扫到 2 次及以上的圆柱圆心 → 自动安全停转关闭串口。
 *
 * @param port        串口设备：树莓派一般为 "/dev/ttyUSB0"，Windows 为 "COM3"
 * @param cfg         前方 180° 范围与聚类参数（cfg.scan_rounds 默认 20 圈）
 * @param out_result  [out] 输出前方 180° 汇总点云及聚类圆心列表（按距离由近到远排序）
 * @param baudrate    思岚 C1 原生波特率固定 460800
 * @param timeout_ms  单圈读取超时 (ms)
 * @param err_msg     [out, 可选] 失败时的可读错误信息
 * @return true 至少成功采集并处理完成，false 打开串口或通信失败
 */
bool scan_front_180_cylinders_once(
    const char*               port,
    const FrontClusterConfig& cfg,
    FrontScanResult&          out_result,
    uint32_t                  baudrate   = 460800,
    uint32_t                  timeout_ms = 2000,
    std::string*              err_msg    = nullptr);

/**
 * 精简重载：直接返回圆心坐标列表（失败返回空 vector）
 */
std::vector<CylinderCluster> scan_front_180_cylinders_once(
    const char*               port       = "/dev/ttyUSB0",
    int                       scan_rounds = 20,
    const FrontClusterConfig& cfg        = FrontClusterConfig(),
    uint32_t                  baudrate   = 460800,
    std::string*              err_msg    = nullptr);

/**
 * 【长驻模式：适合主函数开机只初始化一次雷达，任务途中多次扫 20 圈】
 * 1) 打开并启动思岚 C1（自动检查健康状态、开启扫描并丢弃冷启动预热帧）
 */
bool open_lidar_c1(
    LidarC1Handle*& handle,
    const char*     port,
    uint32_t        baudrate      = 460800,
    int             warmup_rounds = 2,
    std::string*    err_msg       = nullptr);

/**
 * 2) 连续扫描多圈（默认取 cfg.scan_rounds = 20 圈），只保留前方 180° 并聚类拟合圆柱圆心
 */
bool scan_front_180_cylinders(
    LidarC1Handle*            handle,
    const FrontClusterConfig& cfg,
    FrontScanResult&          out_result,
    uint32_t                  timeout_ms = 2000,
    std::string*              err_msg    = nullptr);

/**
 * 3) 仅抓取单圈前方 180° 并聚类（等价于 scan_rounds = 1）
 */
bool grab_front_180_and_cluster(
    LidarC1Handle*            handle,
    const FrontClusterConfig& cfg,
    FrontScanResult&          out_result,
    uint32_t                  timeout_ms = 2000,
    std::string*              err_msg    = nullptr);

/**
 * 4) 停止扫描、停转电机并安全释放串口
 */
void close_lidar_c1(LidarC1Handle*& handle);

/**
 * 【纯算法接口：脱离硬件可独立调用与单元测试】
 * A) 从一圈思岚 SDK 原始节点中筛出前方 180° 有效点，追加到 out_points
 */
void extract_front_180_points(
    const sl_lidar_response_measurement_node_hq_t* nodes,
    size_t                                         count,
    int                                            round_idx,
    const FrontClusterConfig&                      cfg,
    std::vector<ScanPoint>&                        out_points);

/**
 * B) 对单圈或多圈（如 20 圈）累积的前方 180° 点云做 2D 近邻聚类并拟合圆柱圆心
 */
void cluster_front_180_points(
    const std::vector<ScanPoint>& front_points,
    int                           total_rounds,
    const FrontClusterConfig&     cfg,
    std::vector<CylinderCluster>& out_clusters);

/**
 * C) 单圈思岚 SDK 节点快捷滤波+聚类
 */
void filter_and_cluster_front_180(
    const sl_lidar_response_measurement_node_hq_t* nodes,
    size_t                                         count,
    const FrontClusterConfig&                      cfg,
    FrontScanResult&                               out_result);

/**
 * D) 通用极坐标数组快捷滤波+聚类（不依赖 SDK 节点类型）
 */
void cluster_raw_polar_front_180(
    const float*              raw_angles_deg,
    const float*              dists_mm,
    const uint8_t*            qualities,
    size_t                    count,
    const FrontClusterConfig& cfg,
    FrontScanResult&          out_result,
    int                       round_idx = 0);

} // namespace lidar_c1
