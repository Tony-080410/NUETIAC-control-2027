# 工创赛搬运类 —— 思岚 RPLIDAR C1 前方 180° 20 圈扫描与圆柱聚类模块

本模块基于思岚官方 C++ SDK（[`Slamtec/rplidar_sdk`](https://github.com/Slamtec/rplidar_sdk) v2.1.0，原生支持 C1 / `460800` 波特率）封装，**不含 `main()`**，可直接加入树莓派 C++ 完整任务主工程调用。

## 1. 核心特性

- **单次调用连扫 20 圈**：默认自动丢弃冷启动前 2 圈不稳定帧，连续抓 20 圈前方 180°（`[-90°, +90°]`）点云并合并聚类；
- **2D 空间近邻聚类**：把欧氏距离 `<= 70 mm` 的相近点自动归为一类（天然解决正前方 `0°/360°` 跨零点撕裂与多圈点云叠加）；
- **扫到 2 次及以上输出圆心**：范围内累计 `point_count >= 2` 且多圈模式命中 `hit_rounds >= 2` 圈即输出拟合圆心坐标 `(center_x_mm, center_y_mm)`，自动过滤单圈偶发飞点与场地长墙；
- **稳健圆心拟合**：先沿视线方向做已知半径（默认直径 10 cm = 100 mm）的弧面中位数补偿，再对多圈密集弧面做带阻尼鲁棒固定半径圆拟合，2 点到 300 点均稳定不发散。

## 2. 如何直接放进小车完整任务的主函数

### 方式 A：一行全包调用（适合任务中偶尔停稳扫一次）

```cpp
#include "lidar_c1_front_cluster.h"

// 在你们主函数任意位置直接调用这一行：
// 自动打开 C1 (460800) → 连续扫 20 圈前方 180° → 聚类拟合圆心 → 自动安全停转关闭
auto cylinders = lidar_c1::scan_front_180_cylinders_once("/dev/ttyUSB0", 20);

if (!cylinders.empty()) {
    const auto& nearest = cylinders[0]; // 已按距离由近到远排序
    // nearest.center_x_mm      正前方距离 (mm)
    // nearest.center_y_mm      横向偏移 (mm，默认左正右负)
    // nearest.center_dist_mm   直线距离 (mm)
    // nearest.center_angle_deg 相对车头角度 [-90°, +90°]
}
```

### 方式 B：长驻模式（适合任务途中多次扫描，避免重复等电机加速）

```cpp
#include "lidar_c1_front_cluster.h"

lidar_c1::LidarC1Handle* lidar = nullptr;
std::string err;
lidar_c1::open_lidar_c1(lidar, "/dev/ttyUSB0", 460800, 2, &err);

lidar_c1::FrontClusterConfig cfg;
cfg.scan_rounds          = 20;      // 一次调用扫 20 圈
cfg.min_range_mm         = 120.0f;  // 有效范围最近 12cm
cfg.max_range_mm         = 2500.0f; // 有效范围最远 2.5m
cfg.cylinder_diameter_mm = 100.0f;  // 圆柱直径 10cm (物料块可改 50~65)
cfg.min_cluster_points   = 2;       // 扫到 2 次及以上即输出圆心
cfg.min_hit_rounds       = 2;       // 20 圈内至少命中 2 圈

lidar_c1::FrontScanResult scan;
if (lidar_c1::scan_front_180_cylinders(lidar, cfg, scan, 2000, &err)) {
    // 使用 scan.clusters
}

lidar_c1::close_lidar_c1(lidar);
```

## 3. 树莓派编译与验证

```bash
# 1. 编译官方 SDK、聚类模块、离线测试与 demo
make

# 2. 跑 6 组 20 圈仿真自检
make test

# 3. 接上思岚 C1 实测
sudo chmod 666 /dev/ttyUSB0
./build/main_demo /dev/ttyUSB0
```

若你们树莓派主工程用 CMake，直接在主工程 `CMakeLists.txt` 中加入：
```cmake
add_subdirectory(lidar_c1)
target_link_libraries(你的主程序目标 PRIVATE lidar_c1_front_cluster)
```

## 4. 现场调参速查

| 现象 | 参数 | 默认值 / 建议 |
| :--- | :--- | :--- |
| 雷达装反或偏转安装 | `cfg.front_zero_deg` | `0.0f`（反装改 `180.0f`） |
| 目标是 6cm 物料块而非 10cm 柱子 | `cfg.cylinder_diameter_mm` / `cfg.max_cluster_width_mm` | `60.0f` / `110.0f` |
| 想缩小/放大扫描圈数（速度 vs 精度） | `cfg.scan_rounds` | `20`（约 2 秒 @ 10Hz） |
| 相邻两目标较近容易粘在一起 | `cfg.cluster_merge_dist_mm` | `70.0f`（可降到 `45~55`） |
| 只想限定车前固定矩形区域 | `cfg.enable_roi_box = true` | 配 `roi_x_min/max`, `roi_y_min/max` |
| 想输出所有障碍物不过滤墙壁 | `cfg.enable_width_filter` | `false` |
