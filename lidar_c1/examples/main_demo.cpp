/**
 * main_demo.cpp —— 极简调用示例（演示如何在树莓派 C++ 主函数里调用雷达扫 20 圈聚类函数）
 *
 * 注意：真正的雷达模块在 src/lidar_c1_front_cluster.h/.cpp，不含 main()，
 * 集成时只需把那两个文件加进你们主控工程即可。
 *
 * 运行示例：
 *   树莓派 Linux: ./build/main_demo /dev/ttyUSB0
 *   Windows PC:   .\build_win\main_demo.exe COM3
 */

#include <cstdio>
#include <string>
#include <vector>

#include "lidar_c1_front_cluster.h"

int main(int argc, char** argv) {
    const char* port =
#ifdef _WIN32
        "COM3";
#else
        "/dev/ttyUSB0";
#endif
    if (argc >= 2) {
        port = argv[1];
    }

    // 配置前方 180° 范围与圆柱聚类参数（全部自带合理默认值，按现场微调）
    lidar_c1::FrontClusterConfig cfg;
    cfg.front_zero_deg        = 0.0f;    // 车头正前对应的雷达 0° 方向
    cfg.fov_half_deg          = 90.0f;   // 仅输出前方 180°: [-90°, +90°]
    cfg.min_range_mm          = 120.0f;  // 最近有效距离 12cm
    cfg.max_range_mm          = 2500.0f; // 最远检测距离 2.5m
    cfg.scan_rounds           = 20;      // 一次调用连续扫描 20 圈
    cfg.cylinder_diameter_mm  = 100.0f;  // 圆柱直径 10cm = 100mm（物料块可改 50~65）
    cfg.min_cluster_points    = 2;       // 扫到 2 次及以上即聚类输出圆心
    cfg.min_hit_rounds        = 2;       // 20 圈内至少命中 2 圈，滤除单圈闪现飞点
    cfg.cluster_merge_dist_mm = 70.0f;   // 距离 <= 70mm 的相近点归为一类
    cfg.max_cluster_width_mm  = 165.0f;  // 自动过滤 >16.5cm 的墙壁/挡板

    // =====================================================================
    // 方式一（最省事）：主函数里直接一行函数调用，自动开雷达 → 扫20圈 → 拟合圆心 → 关雷达
    // =====================================================================
    std::string err;
    lidar_c1::FrontScanResult result;
    std::printf("[INFO] 开始连接 %s (460800) 并连续扫描 %d 圈前方 180°...\n", port, cfg.scan_rounds);

    if (!lidar_c1::scan_front_180_cylinders_once(port, cfg, result, 460800, 2000, &err)) {
        std::fprintf(stderr, "[ERROR] 扫描失败: %s\n", err.c_str());
        return 1;
    }

    std::printf(
        "[OK] 完成 %d 圈扫描 | 前方180°累计有效点: %zu | 聚类拟合圆柱数: %zu\n",
        result.completed_rounds,
        result.front_points.size(),
        result.clusters.size());

    for (size_t i = 0; i < result.clusters.size(); ++i) {
        const lidar_c1::CylinderCluster& c = result.clusters[i];
        std::printf(
            "  [圆柱#%zu] 圆心=(X:%6.1f mm, Y:%6.1f mm)  距离=%6.1f mm  角度=%+6.2f°  "
            "总点数=%3d  命中圈数=%2d/%d  跨度=%5.1f mm\n",
            i,
            c.center_x_mm,
            c.center_y_mm,
            c.center_dist_mm,
            c.center_angle_deg,
            c.point_count,
            c.hit_rounds,
            result.completed_rounds,
            c.width_mm);
    }

    // =====================================================================
    // 方式二（若完整任务中需多次扫描、不想重复启停电机）：
    //   lidar_c1::LidarC1Handle* lidar = nullptr;
    //   lidar_c1::open_lidar_c1(lidar, port, 460800, 2, &err);
    //   ... 任务点 1 停稳后: lidar_c1::scan_front_180_cylinders(lidar, cfg, result);
    //   ... 任务点 2 停稳后: lidar_c1::scan_front_180_cylinders(lidar, cfg, result);
    //   lidar_c1::close_lidar_c1(lidar);
    // =====================================================================
    return 0;
}
