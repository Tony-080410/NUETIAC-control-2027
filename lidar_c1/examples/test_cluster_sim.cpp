/**
 * test_cluster_sim.cpp —— 思岚 RPLIDAR C1 前方 180° 扫描（20 圈累积 + 聚类圆心拟合）离线验收测试
 *
 * 按 RPLIDAR C1 真实物理参数（10Hz / 5kHz / 0.72° 角分辨率 + 随机相位抖动 + 测距噪声 + HQ 编码）
 * 验证 20 圈累积聚类、2 次及以上触发、跨零点、去墙体、去单圈飞点、反装偏置、60mm 物料适配与 SDK 链接。
 */

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "lidar_c1_front_cluster.h"

namespace {

const float kPi      = 3.14159265358979323846f;
const float kDeg2Rad = kPi / 180.0f;

struct SimCylinder {
    float cx;
    float cy;
    float diameter;
};

struct SimWall {
    float x1, y1;
    float x2, y2;
};

bool ray_circle_intersect(float dx, float dy, const SimCylinder& c, float& t_out) {
    float r = 0.5f * c.diameter;
    float b = dx * c.cx + dy * c.cy;
    float c_term = c.cx * c.cx + c.cy * c.cy - r * r;
    float disc = b * b - c_term;
    if (disc < 0.0f) return false;
    float t1 = b - std::sqrt(disc);
    if (t1 > 50.0f) {
        t_out = t1;
        return true;
    }
    return false;
}

bool ray_segment_intersect(float dx, float dy, const SimWall& w, float& t_out) {
    float sx = w.x2 - w.x1;
    float sy = w.y2 - w.y1;
    float denom = dx * sy - dy * sx;
    if (std::fabs(denom) < 1e-6f) return false;
    float t = (w.x1 * sy - w.y1 * sx) / denom;
    float u = (w.x1 * dy - w.y1 * dx) / denom;
    if (t > 50.0f && u >= 0.0f && u <= 1.0f) {
        t_out = t;
        return true;
    }
    return false;
}

float deterministic_noise(int seed, float amp_mm) {
    uint32_t x = static_cast<uint32_t>(seed * 2654435761u) ^ 0x9E3779B9u;
    x ^= (x >> 13);
    x *= 0x5bd1e995u;
    x ^= (x >> 15);
    float u = static_cast<float>(x & 0xFFFFu) / 65535.0f;
    return (2.0f * u - 1.0f) * amp_mm;
}

// 模拟第 round_idx 圈的思岚 C1 360° 扫描（带每圈微小角相位抖动与测距噪声）
std::vector<sl_lidar_response_measurement_node_hq_t> simulate_c1_round(
    const std::vector<SimCylinder>& cylinders,
    const std::vector<SimWall>&     walls,
    float                           front_zero_deg,
    float                           noise_amp_mm,
    int                             round_idx,
    int                             num_rays = 500)
{
    std::vector<sl_lidar_response_measurement_node_hq_t> nodes;
    nodes.reserve(static_cast<size_t>(num_rays));

    // 每圈起始角度有 ~0.35° 相位偏移，贴近真实雷达异步采样
    float phase_offset = std::fmod(round_idx * 0.29f, 0.72f);

    for (int i = 0; i < num_rays; ++i) {
        float raw_deg = std::fmod((360.0f * static_cast<float>(i)) / static_cast<float>(num_rays) + phase_offset, 360.0f);
        float cw_rel = raw_deg - front_zero_deg;
        float robot_rad = -cw_rel * kDeg2Rad;
        float dx = std::cos(robot_rad);
        float dy = std::sin(robot_rad);

        float best_t = 1e9f;
        bool hit = false;

        for (size_t k = 0; k < cylinders.size(); ++k) {
            float t = 0.0f;
            if (ray_circle_intersect(dx, dy, cylinders[k], t) && t < best_t) {
                best_t = t;
                hit = true;
            }
        }
        for (size_t k = 0; k < walls.size(); ++k) {
            float t = 0.0f;
            if (ray_segment_intersect(dx, dy, walls[k], t) && t < best_t) {
                best_t = t;
                hit = true;
            }
        }

        sl_lidar_response_measurement_node_hq_t node;
        node.angle_z_q14 = static_cast<sl_u16>(std::lround(raw_deg * 16384.0f / 90.0f));
        node.flag        = (i == 0) ? SL_LIDAR_RESP_HQ_FLAG_SYNCBIT : 0;

        if (hit) {
            float noisy_dist = best_t + deterministic_noise(round_idx * 1009 + i + 17, noise_amp_mm);
            if (noisy_dist < 50.0f) noisy_dist = 50.0f;
            node.dist_mm_q2 = static_cast<sl_u32>(std::lround(noisy_dist * 4.0f));
            node.quality    = static_cast<sl_u8>(47u << SL_LIDAR_RESP_MEASUREMENT_QUALITY_SHIFT);
        } else {
            node.dist_mm_q2 = 0;
            node.quality    = 0;
        }
        nodes.push_back(node);
    }
    return nodes;
}

bool check_near(float a, float b, float tol, const char* label) {
    float err = std::fabs(a - b);
    if (err > tol) {
        std::fprintf(stderr, "  [FAIL] %s: got=%.2f, expected=%.2f, err=%.2f > tol=%.2f\n",
                     label, a, b, err, tol);
        return false;
    }
    return true;
}

} // namespace

int main() {
    int passed = 0;
    int failed = 0;

    std::printf("===================================================================\n");
    std::printf("  RPLIDAR C1 20圈前方180度扫描与圆柱聚类拟合 —— 离线仿真验收测试\n");
    std::printf("===================================================================\n\n");

    // -----------------------------------------------------------------
    // 测试 1：20 圈完整赛场仿真（3 根 10cm 圆柱含跨零点 + 后方屏蔽 + 去墙 + 单圈飞点滤除）
    // -----------------------------------------------------------------
    {
        std::printf("[Test 1] 20 圈综合场景：3根10cm圆柱(含0°/360°跨零点) + 去墙 + 后方屏蔽 + 单圈飞点滤除\n");
        std::vector<SimCylinder> cyls = {
            {  800.0f,    10.0f, 100.0f }, // A: 正前方跨 0°/360° 边界
            { 1200.0f,   600.0f, 100.0f }, // B: 左前方
            { 2150.0f,  -900.0f, 100.0f }, // C: 右前方 2.33m 较远
            { -900.0f,   200.0f, 100.0f }  // D: 后方 180°，必须屏蔽
        };
        std::vector<SimWall> walls = {
            { 1600.0f, -1450.0f, 1600.0f, -900.0f } // 前方 550mm 长墙，必须滤除
        };

        lidar_c1::FrontClusterConfig cfg; // 默认 20 圈，10cm 圆柱，>=2 次，前 180°
        std::vector<lidar_c1::ScanPoint> all_front_pts;

        for (int r = 0; r < cfg.scan_rounds; ++r) {
            std::vector<sl_lidar_response_measurement_node_hq_t> nodes =
                simulate_c1_round(cyls, walls, 0.0f, 10.0f, r, 500);

            // 在第 7 圈注入一个单圈 2 点鬼影飞点，验证多圈 min_hit_rounds=2 能滤掉
            if (r == 7) {
                for (int k = 0; k < 2; ++k) {
                    sl_lidar_response_measurement_node_hq_t ghost;
                    ghost.angle_z_q14 = static_cast<sl_u16>(std::lround((35.0f + k * 0.72f) * 16384.0f / 90.0f));
                    ghost.dist_mm_q2  = static_cast<sl_u32>(std::lround(550.0f * 4.0f));
                    ghost.quality     = static_cast<sl_u8>(45u << SL_LIDAR_RESP_MEASUREMENT_QUALITY_SHIFT);
                    ghost.flag        = 0;
                    nodes.push_back(ghost);
                }
            }
            lidar_c1::extract_front_180_points(nodes.data(), nodes.size(), r, cfg, all_front_pts);
        }

        std::vector<lidar_c1::CylinderCluster> clusters;
        lidar_c1::cluster_front_180_points(all_front_pts, cfg.scan_rounds, cfg, clusters);

        bool ok = true;
        for (size_t i = 0; i < all_front_pts.size(); ++i) {
            if (std::fabs(all_front_pts[i].angle_deg) > 90.001f || all_front_pts[i].x_mm < -0.1f) {
                std::fprintf(stderr, "  [FAIL] 存在非前方180°点: angle=%.2f x=%.2f\n",
                             all_front_pts[i].angle_deg, all_front_pts[i].x_mm);
                ok = false;
                break;
            }
        }

        std::printf("  20圈累计前180°点数: %zu, 检出圆柱数: %zu (期望 3)\n",
                    all_front_pts.size(), clusters.size());
        for (size_t i = 0; i < clusters.size(); ++i) {
            const lidar_c1::CylinderCluster& c = clusters[i];
            std::printf("    #%zu: 圆心=(%6.1f, %6.1f)mm  距离=%6.1fmm  角=%+6.2f°  点数=%3d  命中=%2d/20圈  宽=%5.1fmm\n",
                        i, c.center_x_mm, c.center_y_mm, c.center_dist_mm,
                        c.center_angle_deg, c.point_count, c.hit_rounds, c.width_mm);
        }

        if (clusters.size() != 3) {
            std::fprintf(stderr, "  [FAIL] 期望 3 根圆柱，实际 %zu\n", clusters.size());
            ok = false;
        } else {
            ok &= check_near(clusters[0].center_x_mm,   800.0f, 10.0f, "20R.CylA.x");
            ok &= check_near(clusters[0].center_y_mm,    10.0f, 10.0f, "20R.CylA.y");
            ok &= check_near(clusters[1].center_x_mm,  1200.0f, 12.0f, "20R.CylB.x");
            ok &= check_near(clusters[1].center_y_mm,   600.0f, 12.0f, "20R.CylB.y");
            ok &= check_near(clusters[2].center_x_mm,  2150.0f, 15.0f, "20R.CylC.x");
            ok &= check_near(clusters[2].center_y_mm,  -900.0f, 15.0f, "20R.CylC.y");
        }
        if (ok) { std::printf("  => PASS\n\n"); ++passed; } else { ++failed; }
    }

    // -----------------------------------------------------------------
    // 测试 2：20 圈内某远目标只被扫到 2 次（分别在第 3 圈和第 14 圈各 1 点）
    // -----------------------------------------------------------------
    {
        std::printf("[Test 2] 20 圈弱命中极限：仅在第 3 圈和第 14 圈共扫到 2 次仍输出圆心\n");
        std::vector<lidar_c1::ScanPoint> pts;
        // 在 (2000, 0) 的 100mm 圆柱前表面上，仅给出 2 圈共 2 个相近点
        lidar_c1::ScanPoint p1 = { 359.5f,  0.5f, 1953.0f, 1952.9f,  17.0f, 40,  3 };
        lidar_c1::ScanPoint p2 = {   0.5f, -0.5f, 1953.0f, 1952.9f, -17.0f, 40, 14 };
        // 再放一个只出现 1 次的孤立飞点，应该被滤掉
        lidar_c1::ScanPoint noise = { 20.0f, -20.0f, 900.0f, 845.7f, -307.8f, 40, 5 };
        pts.push_back(p1);
        pts.push_back(p2);
        pts.push_back(noise);

        lidar_c1::FrontClusterConfig cfg;
        std::vector<lidar_c1::CylinderCluster> clusters;
        lidar_c1::cluster_front_180_points(pts, 20, cfg, clusters);

        bool ok = (clusters.size() == 1 && clusters[0].point_count == 2 && clusters[0].hit_rounds == 2);
        if (ok) {
            std::printf("  检出圆心=(%.1f, %.1f)mm, 点数=%d, 命中=%d/20圈\n",
                        clusters[0].center_x_mm, clusters[0].center_y_mm,
                        clusters[0].point_count, clusters[0].hit_rounds);
            ok &= check_near(clusters[0].center_x_mm, 2000.0f, 5.0f, "Weak2Hits.x");
            ok &= check_near(clusters[0].center_y_mm,    0.0f, 5.0f, "Weak2Hits.y");
        } else {
            std::fprintf(stderr, "  [FAIL] 弱命中 2 次测试失败，clusters=%zu\n", clusters.size());
        }
        if (ok) { std::printf("  => PASS\n\n"); ++passed; } else { ++failed; }
    }

    // -----------------------------------------------------------------
    // 测试 3：雷达反装 180° 偏置 (front_zero_deg = 180)
    // -----------------------------------------------------------------
    {
        std::printf("[Test 3] 安装偏置测试：front_zero_deg = 180° (20 圈)\n");
        std::vector<SimCylinder> cyls = {
            {  950.0f,  150.0f, 100.0f },
            { -800.0f, -100.0f, 100.0f }
        };
        std::vector<SimWall> walls;
        lidar_c1::FrontClusterConfig cfg;
        cfg.front_zero_deg = 180.0f;

        std::vector<lidar_c1::ScanPoint> pts;
        for (int r = 0; r < 20; ++r) {
            auto nodes = simulate_c1_round(cyls, walls, 180.0f, 8.0f, r, 500);
            lidar_c1::extract_front_180_points(nodes.data(), nodes.size(), r, cfg, pts);
        }
        std::vector<lidar_c1::CylinderCluster> clusters;
        lidar_c1::cluster_front_180_points(pts, 20, cfg, clusters);

        bool ok = (clusters.size() == 1);
        if (ok) {
            std::printf("  反装后检出前方圆柱: (%.1f, %.1f)mm, 点数=%d\n",
                        clusters[0].center_x_mm, clusters[0].center_y_mm, clusters[0].point_count);
            ok &= check_near(clusters[0].center_x_mm, 950.0f, 10.0f, "Rot180.x");
            ok &= check_near(clusters[0].center_y_mm, 150.0f, 10.0f, "Rot180.y");
        } else {
            std::fprintf(stderr, "  [FAIL] 期望 1 根圆柱，实际 %zu\n", clusters.size());
        }
        if (ok) { std::printf("  => PASS\n\n"); ++passed; } else { ++failed; }
    }

    // -----------------------------------------------------------------
    // 测试 4：60mm 工创标准物料圆柱一键切参 (20 圈)
    // -----------------------------------------------------------------
    {
        std::printf("[Test 4] 60mm 物料圆柱 20 圈拟合测试\n");
        std::vector<SimCylinder> cyls = { { 750.0f, -200.0f, 60.0f } };
        std::vector<SimWall> walls;
        lidar_c1::FrontClusterConfig cfg;
        cfg.cylinder_diameter_mm = 60.0f;
        cfg.max_cluster_width_mm = 110.0f;

        std::vector<lidar_c1::ScanPoint> pts;
        for (int r = 0; r < 20; ++r) {
            auto nodes = simulate_c1_round(cyls, walls, 0.0f, 6.0f, r, 500);
            lidar_c1::extract_front_180_points(nodes.data(), nodes.size(), r, cfg, pts);
        }
        std::vector<lidar_c1::CylinderCluster> clusters;
        lidar_c1::cluster_front_180_points(pts, 20, cfg, clusters);

        bool ok = (clusters.size() == 1);
        if (ok) {
            std::printf("  60mm物料圆心=(%.1f, %.1f)mm, 点数=%d, 跨度=%.1fmm\n",
                        clusters[0].center_x_mm, clusters[0].center_y_mm,
                        clusters[0].point_count, clusters[0].width_mm);
            ok &= check_near(clusters[0].center_x_mm,  750.0f, 10.0f, "Mat60.x");
            ok &= check_near(clusters[0].center_y_mm, -200.0f, 10.0f, "Mat60.y");
        } else {
            std::fprintf(stderr, "  [FAIL] 期望 1 个物料，实际 %zu\n", clusters.size());
        }
        if (ok) { std::printf("  => PASS\n\n"); ++passed; } else { ++failed; }
    }

    // -----------------------------------------------------------------
    // 测试 5：单圈快捷接口兼容验证
    // -----------------------------------------------------------------
    {
        std::printf("[Test 5] 单圈快捷接口兼容测试 (filter_and_cluster_front_180)\n");
        std::vector<SimCylinder> cyls = { { 1000.0f, -250.0f, 100.0f } };
        std::vector<SimWall> walls;
        auto nodes = simulate_c1_round(cyls, walls, 0.0f, 6.0f, 0, 500);

        lidar_c1::FrontClusterConfig cfg;
        lidar_c1::FrontScanResult res;
        lidar_c1::filter_and_cluster_front_180(nodes.data(), nodes.size(), cfg, res);

        bool ok = (res.clusters.size() == 1);
        if (ok) {
            std::printf("  单圈检出圆心=(%.1f, %.1f)mm, 点数=%d\n",
                        res.clusters[0].center_x_mm, res.clusters[0].center_y_mm, res.clusters[0].point_count);
            ok &= check_near(res.clusters[0].center_x_mm, 1000.0f, 15.0f, "SingleRound.x");
            ok &= check_near(res.clusters[0].center_y_mm, -250.0f, 15.0f, "SingleRound.y");
        } else {
            std::fprintf(stderr, "  [FAIL] 单圈测试失败，clusters=%zu\n", res.clusters.size());
        }
        if (ok) { std::printf("  => PASS\n\n"); ++passed; } else { ++failed; }
    }

    // -----------------------------------------------------------------
    // 测试 6：官方 SDK 一行全包函数链接与安全错误处理测试
    // -----------------------------------------------------------------
    {
        std::printf("[Test 6] 官方 SDK 链接测试：scan_front_180_cylinders_once 无效串口安全返回\n");
        std::string err;
        auto res = lidar_c1::scan_front_180_cylinders_once("COM254_NONEXISTENT", 20, lidar_c1::FrontClusterConfig(), 460800, &err);
        bool ok = (res.empty() && !err.empty());
        std::printf("  返回 clusters=%zu, err=\"%s\"\n", res.size(), err.c_str());
        if (ok) { std::printf("  => PASS\n\n"); ++passed; } else { ++failed; }
    }

    std::printf("===================================================================\n");
    std::printf("  测试汇总: %d PASS, %d FAIL\n", passed, failed);
    std::printf("===================================================================\n");
    return (failed == 0) ? 0 : 1;
}
