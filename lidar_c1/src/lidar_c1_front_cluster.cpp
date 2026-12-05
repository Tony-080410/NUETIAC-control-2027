#include "lidar_c1_front_cluster.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <queue>
#include <sstream>
#include <unordered_map>

#ifdef _WIN32
#include <windows.h>
static inline void sleep_ms(uint32_t ms) { ::Sleep(ms); }
#else
#include <unistd.h>
static inline void sleep_ms(uint32_t ms) { usleep(ms * 1000u); }
#endif

namespace lidar_c1 {

namespace {

const float kPi      = 3.14159265358979323846f;
const float kDeg2Rad = kPi / 180.0f;
const float kRad2Deg = 180.0f / kPi;

inline float wrap_signed_deg(float deg) {
    float r = std::fmod(deg + 180.0f, 360.0f);
    if (r < 0.0f) {
        r += 360.0f;
    }
    return r - 180.0f;
}

inline int64_t pack_grid_key(int32_t gx, int32_t gy) {
    return (static_cast<int64_t>(gx) << 32) ^ static_cast<uint32_t>(gy);
}

inline float median_of(std::vector<float>& vals) {
    size_t n = vals.size();
    if (n == 0) return 0.0f;
    std::sort(vals.begin(), vals.end());
    if (n % 2 == 1) {
        return vals[n / 2];
    }
    return 0.5f * (vals[n / 2 - 1] + vals[n / 2]);
}

// 估算一个簇的空间跨度（最大弦长），用于过滤墙壁/挡板等过宽物体
inline float compute_cluster_width_mm(
    const std::vector<ScanPoint>& pts,
    const std::vector<size_t>&    indices)
{
    size_t n = indices.size();
    if (n < 2) return 0.0f;

    if (n <= 80) {
        float max_d2 = 0.0f;
        for (size_t i = 0; i < n; ++i) {
            const ScanPoint& a = pts[indices[i]];
            for (size_t j = i + 1; j < n; ++j) {
                const ScanPoint& b = pts[indices[j]];
                float dx = a.x_mm - b.x_mm;
                float dy = a.y_mm - b.y_mm;
                float d2 = dx * dx + dy * dy;
                if (d2 > max_d2) max_d2 = d2;
            }
        }
        return std::sqrt(max_d2);
    }

    // 20 圈大点数簇：在主轴/8 方向极值点上求最大弦长，O(N) 且几乎等于精确直径
    // （避免普通 AABB 对角线对 45° 斜墙或大噪声弧面过估）
    const int kDirs = 8;
    float cos_d[kDirs];
    float sin_d[kDirs];
    float min_p[kDirs];
    float max_p[kDirs];
    size_t min_idx[kDirs];
    size_t max_idx[kDirs];

    for (int d = 0; d < kDirs; ++d) {
        float ang = static_cast<float>(d) * (kPi / static_cast<float>(kDirs));
        cos_d[d] = std::cos(ang);
        sin_d[d] = std::sin(ang);
        min_p[d] = 1e30f;
        max_p[d] = -1e30f;
        min_idx[d] = indices[0];
        max_idx[d] = indices[0];
    }

    for (size_t i = 0; i < n; ++i) {
        const ScanPoint& p = pts[indices[i]];
        for (int d = 0; d < kDirs; ++d) {
            float proj = p.x_mm * cos_d[d] + p.y_mm * sin_d[d];
            if (proj < min_p[d]) { min_p[d] = proj; min_idx[d] = indices[i]; }
            if (proj > max_p[d]) { max_p[d] = proj; max_idx[d] = indices[i]; }
        }
    }

    float max_d2 = 0.0f;
    for (int d = 0; d < kDirs; ++d) {
        const ScanPoint& a = pts[min_idx[d]];
        const ScanPoint& b = pts[max_idx[d]];
        float dx = a.x_mm - b.x_mm;
        float dy = a.y_mm - b.y_mm;
        float d2 = dx * dx + dy * dy;
        if (d2 > max_d2) max_d2 = d2;
    }
    return std::sqrt(max_d2);
}

// 拟合圆柱圆心：
// 1) 无死算的弧面切向/径向中位数补偿得到 2~N 点均稳定的初值；
// 2) 当点数 >= 4 时，基于激光射线无偏测距模型 + Huber 鲁棒损失 + 自适应阻尼 LM 微调；
// 3) 用弧面背面约束 dot(C - S, u) > 0 与圆心-质心距离包络 |C - S| <= 1.35R 保证收敛与安全。
void fit_cylinder_center(
    const std::vector<ScanPoint>& pts,
    const std::vector<size_t>&    indices,
    float                         sx,
    float                         sy,
    float                         radius_mm,
    float&                        out_cx,
    float&                        out_cy)
{
    out_cx = sx;
    out_cy = sy;

    float s_dist = std::sqrt(sx * sx + sy * sy);
    if (radius_mm <= 0.0f || s_dist <= 1e-3f || indices.empty()) {
        return;
    }

    // 1) 沿视线方向做已知半径的弧面中位数补偿（切向与径向均取中位数，抗单点毛刺且消除恒零死算）
    const float ux = sx / s_dist;
    const float uy = sy / s_dist;
    const float vx = -uy;
    const float vy =  ux;

    const size_t n = indices.size();
    std::vector<float> v_vals;
    v_vals.reserve(n);
    for (size_t k = 0; k < n; ++k) {
        const ScanPoint& p = pts[indices[k]];
        v_vals.push_back(p.x_mm * vx + p.y_mm * vy);
    }

    std::vector<float> v_sorted = v_vals;
    const float v_ref = median_of(v_sorted);

    std::vector<float> d_estimates;
    d_estimates.reserve(n);
    for (size_t k = 0; k < n; ++k) {
        const ScanPoint& p = pts[indices[k]];
        float u_i = p.x_mm * ux + p.y_mm * uy;
        float abs_dv = std::fabs(v_vals[k] - v_ref);
        float radial_offset = 0.0f;
        if (abs_dv < radius_mm) {
            radial_offset = std::sqrt(radius_mm * radius_mm - abs_dv * abs_dv);
        }
        d_estimates.push_back(u_i + radial_offset);
    }

    const float d_center = median_of(d_estimates);
    float cx0 = d_center * ux + v_ref * vx;
    float cy0 = d_center * uy + v_ref * vy;
    // 保证初值位于弧面背离雷达一侧
    if ((cx0 - sx) * ux + (cy0 - sy) * uy <= 0.0f) {
        cx0 = sx + radius_mm * ux;
        cy0 = sy + radius_mm * uy;
    }

    // 2) 当点数 >= 4 时，用激光射线无偏测距模型 + 自适应阻尼 Levenberg-Marquardt 精确拟合圆心
    //    说明：激光测距噪声主要沿射线方向分布，最小化射线前表面测距残差可消除小半径高噪声下的内缩偏置
    float cx = cx0;
    float cy = cy0;
    if (n >= 4) {
        struct RaySample {
            float dx;
            float dy;
            float r;
        };
        std::vector<RaySample> rays;
        rays.reserve(n);
        for (size_t k = 0; k < n; ++k) {
            const ScanPoint& p = pts[indices[k]];
            float r = std::sqrt(p.x_mm * p.x_mm + p.y_mm * p.y_mm);
            if (r > 1e-3f) {
                RaySample rs;
                rs.dx = p.x_mm / r;
                rs.dy = p.y_mm / r;
                rs.r  = r;
                rays.push_back(rs);
            }
        }

        if (rays.size() >= 4) {
            const float huber_delta = (radius_mm * 0.35f > 15.0f) ? (radius_mm * 0.35f) : 15.0f;
            const float h_max       = 0.97f * radius_mm; // 覆盖 +-76° 弧面并保证切线处梯度有界
            const float s_min       = std::sqrt(radius_mm * radius_mm - h_max * h_max);

            auto huber_cost = [huber_delta](double e) -> double {
                double ae = std::fabs(e);
                if (ae <= huber_delta) {
                    return 0.5 * e * e;
                }
                return huber_delta * (ae - 0.5 * huber_delta);
            };

            auto huber_weight = [huber_delta](double e) -> double {
                double ae = std::fabs(e);
                return (ae <= huber_delta) ? 1.0 : (huber_delta / ae);
            };

            auto eval_system = [&](float eval_cx, float eval_cy,
                                   double& h00, double& h01, double& h11,
                                   double& g0, double& g1, bool need_deriv) -> double {
                double total_cost = 0.0;
                h00 = 0.0; h01 = 0.0; h11 = 0.0;
                g0  = 0.0; g1  = 0.0;

                for (size_t k = 0; k < rays.size(); ++k) {
                    const RaySample& rs = rays[k];
                    double b  = static_cast<double>(eval_cx) * rs.dx + static_cast<double>(eval_cy) * rs.dy;
                    double tx = static_cast<double>(eval_cx) - b * rs.dx;
                    double ty = static_cast<double>(eval_cy) - b * rs.dy;
                    double h2 = tx * tx + ty * ty;
                    double h  = std::sqrt(h2);

                    if (h <= static_cast<double>(h_max)) {
                        double s  = std::sqrt(static_cast<double>(radius_mm) * radius_mm - h2);
                        double er = (b - s) - static_cast<double>(rs.r);
                        total_cost += huber_cost(er);
                        if (need_deriv) {
                            double w  = huber_weight(er);
                            double jx = rs.dx + tx / s;
                            double jy = rs.dy + ty / s;
                            h00 += w * jx * jx;
                            h01 += w * jx * jy;
                            h11 += w * jy * jy;
                            g0  += w * jx * er;
                            g1  += w * jy * er;
                        }
                    } else {
                        // 超出安全切线范围：径向连续外推 + 横向拉回惩罚，将候选圆拉回覆盖该射线
                        double er = (b - static_cast<double>(s_min)) - static_cast<double>(rs.r);
                        double et = h - static_cast<double>(h_max);
                        total_cost += huber_cost(er) + huber_cost(et);
                        if (need_deriv) {
                            double wr = huber_weight(er);
                            h00 += wr * rs.dx * rs.dx;
                            h01 += wr * rs.dx * rs.dy;
                            h11 += wr * rs.dy * rs.dy;
                            g0  += wr * rs.dx * er;
                            g1  += wr * rs.dy * er;

                            if (h > 1e-6) {
                                double wt = huber_weight(et);
                                double jx = tx / h;
                                double jy = ty / h;
                                h00 += wt * jx * jx;
                                h01 += wt * jx * jy;
                                h11 += wt * jy * jy;
                                g0  += wt * jx * et;
                                g1  += wt * jy * et;
                            }
                        }
                    }
                }
                return total_cost;
            };

            double h00 = 0.0, h01 = 0.0, h11 = 0.0, g0 = 0.0, g1 = 0.0;
            const double init_cost = eval_system(cx, cy, h00, h01, h11, g0, g1, true);
            double cur_cost = init_cost;
            double mu = 1e-2; // 无量纲相对阻尼系数，随 Hessian 对角尺度自动按点数 N 缩放
            const float max_step = 0.5f * radius_mm;

            for (int iter = 0; iter < 25; ++iter) {
                double diag_scale = 0.5 * (h00 + h11);
                if (diag_scale < 1.0) diag_scale = 1.0;
                double damp = mu * diag_scale;

                double a00 = h00 + damp;
                double a11 = h11 + damp;
                double det = a00 * a11 - h01 * h01;
                if (std::fabs(det) < 1e-12) {
                    mu *= 5.0;
                    if (mu > 1e4) break;
                    continue;
                }

                double step_x = -(a11 * g0 - h01 * g1) / det;
                double step_y = -(-h01 * g0 + a00 * g1) / det;
                double step_norm = std::sqrt(step_x * step_x + step_y * step_y);
                if (step_norm > static_cast<double>(max_step)) {
                    double scale = static_cast<double>(max_step) / step_norm;
                    step_x *= scale;
                    step_y *= scale;
                    step_norm = static_cast<double>(max_step);
                }

                float try_cx = cx + static_cast<float>(step_x);
                float try_cy = cy + static_cast<float>(step_y);
                double dummy0, dummy1, dummy2, dummy3, dummy4;
                double try_cost = eval_system(try_cx, try_cy, dummy0, dummy1, dummy2, dummy3, dummy4, false);

                if (try_cost < cur_cost) {
                    cx = try_cx;
                    cy = try_cy;
                    cur_cost = try_cost;
                    mu = (mu * 0.3 > 1e-5) ? (mu * 0.3) : 1e-5;
                    if (step_norm < 0.05) {
                        break; // 收敛 (< 0.05mm)
                    }
                    eval_system(cx, cy, h00, h01, h11, g0, g1, true);
                } else {
                    mu *= 5.0;
                    if (mu > 1e4) {
                        break;
                    }
                }
            }

            // 物理几何约束校验：
            // 1) 圆心必须位于可见弧面背离雷达一侧: dot(C - S, u) > 0
            // 2) 无论遮挡比例多大，真圆心距弧面质心 S 的距离必 <= R，用 1.35R 包络取代对 C0 的误杀限幅
            // 3) 最终目标代价不得劣于初值
            float ds_x = cx - sx;
            float ds_y = cy - sy;
            float radial_proj = ds_x * ux + ds_y * uy;
            float ds_norm2 = ds_x * ds_x + ds_y * ds_y;
            float max_ds = 1.35f * radius_mm;

            if (radial_proj <= 0.0f || ds_norm2 > max_ds * max_ds || cur_cost > init_cost) {
                cx = cx0;
                cy = cy0;
            }
        }
    }

    out_cx = cx;
    out_cy = cy;
}

std::string normalize_serial_port_name(const char* port) {
    if (!port) return std::string();
    std::string p(port);
#ifdef _WIN32
    if (p.size() >= 4 &&
        (p[0] == 'C' || p[0] == 'c') &&
        (p[1] == 'O' || p[1] == 'o') &&
        (p[2] == 'M' || p[2] == 'm'))
    {
        return std::string("\\\\.\\") + p;
    }
#endif
    return p;
}

inline void set_err(std::string* err_msg, const std::string& text) {
    if (err_msg) {
        *err_msg = text;
    }
}

void push_polar_point_if_valid(
    float                     raw_deg,
    float                     dist_mm,
    uint8_t                   quality,
    int                       round_idx,
    const FrontClusterConfig& cfg,
    std::vector<ScanPoint>&   out_points)
{
    if (dist_mm <= 0.0f || quality < cfg.min_quality) {
        return;
    }
    if (dist_mm < cfg.min_range_mm || dist_mm > cfg.max_range_mm) {
        return;
    }

    float cw_rel_deg = wrap_signed_deg(raw_deg - cfg.front_zero_deg);
    float rel_deg = cfg.right_positive ? cw_rel_deg : -cw_rel_deg;

    // 严格仅保留前方 180°（默认 [-90°, +90°]）
    if (std::fabs(rel_deg) > cfg.fov_half_deg) {
        return;
    }

    float rad = rel_deg * kDeg2Rad;
    float x = dist_mm * std::cos(rad);
    float y = dist_mm * std::sin(rad);

    if (cfg.enable_roi_box) {
        if (x < cfg.roi_x_min_mm || x > cfg.roi_x_max_mm ||
            y < cfg.roi_y_min_mm || y > cfg.roi_y_max_mm)
        {
            return;
        }
    }

    ScanPoint pt;
    pt.raw_angle_deg = raw_deg;
    pt.angle_deg     = rel_deg;
    pt.dist_mm       = dist_mm;
    pt.x_mm          = x;
    pt.y_mm          = y;
    pt.quality       = quality;
    pt.round_idx     = round_idx;
    out_points.push_back(pt);
}

} // namespace

struct LidarC1Handle {
    sl::ILidarDriver* drv      = nullptr;
    sl::IChannel*     channel  = nullptr;
    bool              scanning = false;
    std::vector<sl_lidar_response_measurement_node_hq_t> node_buf;

    LidarC1Handle() : node_buf(8192) {}
};

void extract_front_180_points(
    const sl_lidar_response_measurement_node_hq_t* nodes,
    size_t                                         count,
    int                                            round_idx,
    const FrontClusterConfig&                      cfg,
    std::vector<ScanPoint>&                        out_points)
{
    if (!nodes || count == 0) {
        return;
    }
    for (size_t i = 0; i < count; ++i) {
        float   raw_deg = (nodes[i].angle_z_q14 * 90.0f) / 16384.0f;
        float   dist_mm = nodes[i].dist_mm_q2 / 4.0f;
        uint8_t quality = static_cast<uint8_t>(nodes[i].quality >> SL_LIDAR_RESP_MEASUREMENT_QUALITY_SHIFT);
        push_polar_point_if_valid(raw_deg, dist_mm, quality, round_idx, cfg, out_points);
    }
}

void cluster_front_180_points(
    const std::vector<ScanPoint>& front_points,
    int                           total_rounds,
    const FrontClusterConfig&     cfg,
    std::vector<CylinderCluster>& out_clusters)
{
    out_clusters.clear();
    const size_t n = front_points.size();
    if (n == 0) {
        return;
    }

    // 1) 构建 2D 空间网格哈希，边长 = cluster_merge_dist_mm，使近邻检索为 O(1)
    const float merge_dist = (cfg.cluster_merge_dist_mm > 5.0f) ? cfg.cluster_merge_dist_mm : 5.0f;
    const float merge_dist2 = merge_dist * merge_dist;
    const float inv_cell = 1.0f / merge_dist;

    std::unordered_map<int64_t, std::vector<size_t> > grid;
    grid.reserve(n / 2 + 16);

    for (size_t i = 0; i < n; ++i) {
        int32_t gx = static_cast<int32_t>(std::floor(front_points[i].x_mm * inv_cell));
        int32_t gy = static_cast<int32_t>(std::floor(front_points[i].y_mm * inv_cell));
        grid[pack_grid_key(gx, gy)].push_back(i);
    }

    // 2) 2D 欧氏近邻 BFS 连通分量聚类：相近的点归为一类（天然解决 0°/360° 跨零点及多圈叠加）
    std::vector<uint8_t> visited(n, 0);
    std::queue<size_t> q;
    std::vector<size_t> cluster_indices;
    cluster_indices.reserve(128);

    const int min_pts = (cfg.min_cluster_points < 1) ? 1 : cfg.min_cluster_points;
    int eff_min_rounds = cfg.min_hit_rounds;
    if (total_rounds > 0 && eff_min_rounds > total_rounds) {
        eff_min_rounds = total_rounds;
    }
    if (eff_min_rounds < 1) {
        eff_min_rounds = 1;
    }

    const float radius_mm = 0.5f * cfg.cylinder_diameter_mm;

    for (size_t seed = 0; seed < n; ++seed) {
        if (visited[seed]) continue;

        cluster_indices.clear();
        visited[seed] = 1;
        q.push(seed);

        while (!q.empty()) {
            size_t cur = q.front();
            q.pop();
            cluster_indices.push_back(cur);

            const ScanPoint& p = front_points[cur];
            int32_t gx = static_cast<int32_t>(std::floor(p.x_mm * inv_cell));
            int32_t gy = static_cast<int32_t>(std::floor(p.y_mm * inv_cell));

            // 仅查 3x3 邻近网格
            for (int32_t dx_c = -1; dx_c <= 1; ++dx_c) {
                for (int32_t dy_c = -1; dy_c <= 1; ++dy_c) {
                    auto it = grid.find(pack_grid_key(gx + dx_c, gy + dy_c));
                    if (it == grid.end()) continue;
                    const std::vector<size_t>& cell_pts = it->second;
                    for (size_t m = 0; m < cell_pts.size(); ++m) {
                        size_t nb = cell_pts[m];
                        if (visited[nb]) continue;
                        float dx = p.x_mm - front_points[nb].x_mm;
                        float dy = p.y_mm - front_points[nb].y_mm;
                        if (dx * dx + dy * dy <= merge_dist2) {
                            visited[nb] = 1;
                            q.push(nb);
                        }
                    }
                }
            }
        }

        // 3) 校验总点数与命中圈数（“扫到两次及以上才输出圆心”）
        if (static_cast<int>(cluster_indices.size()) < min_pts) {
            continue;
        }

        std::vector<int> rounds;
        rounds.reserve(cluster_indices.size());
        double sum_x = 0.0;
        double sum_y = 0.0;
        float angle_min = front_points[cluster_indices[0]].angle_deg;
        float angle_max = front_points[cluster_indices[0]].angle_deg;

        for (size_t k = 0; k < cluster_indices.size(); ++k) {
            const ScanPoint& p = front_points[cluster_indices[k]];
            rounds.push_back(p.round_idx);
            sum_x += p.x_mm;
            sum_y += p.y_mm;
            if (p.angle_deg < angle_min) angle_min = p.angle_deg;
            if (p.angle_deg > angle_max) angle_max = p.angle_deg;
        }
        std::sort(rounds.begin(), rounds.end());
        rounds.erase(std::unique(rounds.begin(), rounds.end()), rounds.end());
        int hit_rounds = static_cast<int>(rounds.size());

        if (hit_rounds < eff_min_rounds) {
            continue;
        }

        // 4) 宽度过滤：滤除场地墙面/长挡板
        float width_mm = compute_cluster_width_mm(front_points, cluster_indices);
        if (cfg.enable_width_filter) {
            if (width_mm < cfg.min_cluster_width_mm || width_mm > cfg.max_cluster_width_mm) {
                continue;
            }
        }

        float sx = static_cast<float>(sum_x / static_cast<double>(cluster_indices.size()));
        float sy = static_cast<float>(sum_y / static_cast<double>(cluster_indices.size()));
        float cx = sx;
        float cy = sy;

        if (cfg.compensate_radius && radius_mm > 0.0f) {
            fit_cylinder_center(front_points, cluster_indices, sx, sy, radius_mm, cx, cy);
        }

        float center_angle_deg = std::atan2(cy, cx) * kRad2Deg;
        if (std::fabs(center_angle_deg) > cfg.fov_half_deg) {
            continue;
        }
        if (cfg.fov_half_deg <= 90.0f && cx < 0.0f) {
            continue;
        }

        CylinderCluster c;
        c.center_x_mm      = cx;
        c.center_y_mm      = cy;
        c.center_dist_mm   = std::sqrt(cx * cx + cy * cy);
        c.center_angle_deg = center_angle_deg;
        c.surface_x_mm     = sx;
        c.surface_y_mm     = sy;
        c.width_mm         = width_mm;
        c.point_count      = static_cast<int>(cluster_indices.size());
        c.hit_rounds       = hit_rounds;
        c.angle_min_deg    = angle_min;
        c.angle_max_deg    = angle_max;
        out_clusters.push_back(c);
    }

    // 按中心距离从近到远排序
    std::sort(
        out_clusters.begin(),
        out_clusters.end(),
        [](const CylinderCluster& a, const CylinderCluster& b) {
            return a.center_dist_mm < b.center_dist_mm;
        });
}

void cluster_raw_polar_front_180(
    const float*              raw_angles_deg,
    const float*              dists_mm,
    const uint8_t*            qualities,
    size_t                    count,
    const FrontClusterConfig& cfg,
    FrontScanResult&          out_result,
    int                       round_idx)
{
    out_result.completed_rounds = 1;
    out_result.front_points.clear();
    out_result.clusters.clear();

    if (!raw_angles_deg || !dists_mm || count == 0) {
        return;
    }

    out_result.front_points.reserve(count / 2 + 16);
    for (size_t i = 0; i < count; ++i) {
        uint8_t q = qualities ? qualities[i] : 63u;
        push_polar_point_if_valid(raw_angles_deg[i], dists_mm[i], q, round_idx, cfg, out_result.front_points);
    }

    std::sort(
        out_result.front_points.begin(),
        out_result.front_points.end(),
        [](const ScanPoint& a, const ScanPoint& b) {
            return a.angle_deg < b.angle_deg;
        });

    cluster_front_180_points(out_result.front_points, 1, cfg, out_result.clusters);
}

void filter_and_cluster_front_180(
    const sl_lidar_response_measurement_node_hq_t* nodes,
    size_t                                         count,
    const FrontClusterConfig&                      cfg,
    FrontScanResult&                               out_result)
{
    out_result.completed_rounds = 1;
    out_result.front_points.clear();
    out_result.clusters.clear();

    if (!nodes || count == 0) {
        return;
    }

    out_result.front_points.reserve(count / 2 + 16);
    extract_front_180_points(nodes, count, 0, cfg, out_result.front_points);

    std::sort(
        out_result.front_points.begin(),
        out_result.front_points.end(),
        [](const ScanPoint& a, const ScanPoint& b) {
            return a.angle_deg < b.angle_deg;
        });

    cluster_front_180_points(out_result.front_points, 1, cfg, out_result.clusters);
}

bool open_lidar_c1(
    LidarC1Handle*& handle,
    const char*     port,
    uint32_t        baudrate,
    int             warmup_rounds,
    std::string*    err_msg)
{
    handle = nullptr;
    if (!port || port[0] == '\0') {
        set_err(err_msg, "Serial port path is empty.");
        return false;
    }

    std::string norm_port = normalize_serial_port_name(port);

    sl::Result<sl::ILidarDriver*> drv_res = sl::createLidarDriver();
    if (!drv_res || !(*drv_res)) {
        set_err(err_msg, "Failed to allocate Slamtec ILidarDriver.");
        return false;
    }

    sl::Result<sl::IChannel*> ch_res = sl::createSerialPortChannel(norm_port, static_cast<int>(baudrate));
    if (!ch_res || !(*ch_res)) {
        delete *drv_res;
        set_err(err_msg, "Failed to create serial channel for port: " + norm_port);
        return false;
    }

    LidarC1Handle* h = new LidarC1Handle();
    h->drv     = *drv_res;
    h->channel = *ch_res;

    sl_result res = h->drv->connect(h->channel);
    if (SL_IS_FAIL(res)) {
        std::ostringstream oss;
        oss << "Failed to connect RPLIDAR C1 on " << norm_port
            << " @" << baudrate << " bps (err=0x" << std::hex << res << ").";
        set_err(err_msg, oss.str());
        close_lidar_c1(h);
        return false;
    }

    sl_lidar_response_device_info_t devinfo;
    res = h->drv->getDeviceInfo(devinfo);
    if (SL_IS_FAIL(res)) {
        std::ostringstream oss;
        oss << "Connected port " << norm_port
            << " but getDeviceInfo failed (err=0x" << std::hex << res
            << "). Please verify C1 baudrate is 460800 and TX/RX wiring.";
        set_err(err_msg, oss.str());
        close_lidar_c1(h);
        return false;
    }

    sl_lidar_response_device_health_t health;
    res = h->drv->getHealth(health);
    if (SL_IS_FAIL(res)) {
        set_err(err_msg, "Failed to query RPLIDAR health status.");
        close_lidar_c1(h);
        return false;
    }
    if (health.status == SL_LIDAR_STATUS_ERROR) {
        h->drv->reset();
        sleep_ms(500);
        res = h->drv->getHealth(health);
        if (SL_IS_FAIL(res) || health.status == SL_LIDAR_STATUS_ERROR) {
            set_err(err_msg, "RPLIDAR C1 reported internal error even after reset.");
            close_lidar_c1(h);
            return false;
        }
    }

    h->drv->setMotorSpeed();
    res = h->drv->startScan(false, true);
    if (SL_IS_FAIL(res)) {
        std::ostringstream oss;
        oss << "RPLIDAR C1 startScan failed (err=0x" << std::hex << res << ").";
        set_err(err_msg, oss.str());
        close_lidar_c1(h);
        return false;
    }

    h->scanning = true;

    // 丢弃电机刚起转时的前几圈不稳定帧
    for (int w = 0; w < warmup_rounds; ++w) {
        size_t cnt = h->node_buf.size();
        h->drv->grabScanDataHq(h->node_buf.data(), cnt, 2000);
    }

    handle = h;
    return true;
}

bool scan_front_180_cylinders(
    LidarC1Handle*            handle,
    const FrontClusterConfig& cfg,
    FrontScanResult&          out_result,
    uint32_t                  timeout_ms,
    std::string*              err_msg)
{
    out_result.completed_rounds = 0;
    out_result.front_points.clear();
    out_result.clusters.clear();

    if (!handle || !handle->drv || !handle->scanning) {
        set_err(err_msg, "LidarC1Handle is not initialized or not scanning.");
        return false;
    }

    const int rounds = (cfg.scan_rounds < 1) ? 1 : cfg.scan_rounds;
    if (handle->node_buf.size() < 8192) {
        handle->node_buf.resize(8192);
    }
    out_result.front_points.reserve(static_cast<size_t>(rounds) * 300u);

    int ok_rounds = 0;
    sl_result last_err = SL_RESULT_OK;

    for (int r = 0; r < rounds; ++r) {
        size_t count = handle->node_buf.size();
        sl_result res = handle->drv->grabScanDataHq(handle->node_buf.data(), count, timeout_ms);
        if (SL_IS_FAIL(res)) {
            last_err = res;
            continue;
        }
        handle->drv->ascendScanData(handle->node_buf.data(), count);
        extract_front_180_points(handle->node_buf.data(), count, ok_rounds, cfg, out_result.front_points);
        ++ok_rounds;
    }

    out_result.completed_rounds = ok_rounds;
    if (ok_rounds == 0) {
        std::ostringstream oss;
        oss << "All " << rounds << " scan rounds failed (last err=0x" << std::hex << last_err << ").";
        set_err(err_msg, oss.str());
        return false;
    }

    cluster_front_180_points(out_result.front_points, ok_rounds, cfg, out_result.clusters);
    return true;
}

bool grab_front_180_and_cluster(
    LidarC1Handle*            handle,
    const FrontClusterConfig& cfg,
    FrontScanResult&          out_result,
    uint32_t                  timeout_ms,
    std::string*              err_msg)
{
    FrontClusterConfig single_cfg = cfg;
    single_cfg.scan_rounds = 1;
    single_cfg.min_hit_rounds = 1;
    return scan_front_180_cylinders(handle, single_cfg, out_result, timeout_ms, err_msg);
}

bool scan_front_180_cylinders_once(
    const char*               port,
    const FrontClusterConfig& cfg,
    FrontScanResult&          out_result,
    uint32_t                  baudrate,
    uint32_t                  timeout_ms,
    std::string*              err_msg)
{
    out_result.completed_rounds = 0;
    out_result.front_points.clear();
    out_result.clusters.clear();

    LidarC1Handle* h = nullptr;
    if (!open_lidar_c1(h, port, baudrate, cfg.warmup_rounds, err_msg)) {
        return false;
    }

    bool ok = scan_front_180_cylinders(h, cfg, out_result, timeout_ms, err_msg);
    close_lidar_c1(h);
    return ok;
}

std::vector<CylinderCluster> scan_front_180_cylinders_once(
    const char*               port,
    int                       scan_rounds,
    const FrontClusterConfig& cfg,
    uint32_t                  baudrate,
    std::string*              err_msg)
{
    FrontClusterConfig run_cfg = cfg;
    run_cfg.scan_rounds = (scan_rounds < 1) ? 1 : scan_rounds;

    FrontScanResult res;
    if (!scan_front_180_cylinders_once(port, run_cfg, res, baudrate, 2000, err_msg)) {
        return std::vector<CylinderCluster>();
    }
    return res.clusters;
}

void close_lidar_c1(LidarC1Handle*& handle) {
    if (!handle) {
        return;
    }
    if (handle->drv) {
        if (handle->scanning) {
            handle->drv->stop();
            sleep_ms(150);
            handle->drv->setMotorSpeed(0);
            handle->scanning = false;
        }
        handle->drv->disconnect();
        delete handle->drv;
        handle->drv = nullptr;
    }
    if (handle->channel) {
        delete handle->channel;
        handle->channel = nullptr;
    }
    delete handle;
    handle = nullptr;
}

} // namespace lidar_c1
