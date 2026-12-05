#include "lidar_c1_front_cluster.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <sstream>
#include <thread>
#include <utility>

namespace lidar_c1 {

namespace {

const float kPi      = 3.14159265358979323846f;
const float kDeg2Rad = kPi / 180.0f;
const float kRad2Deg = 180.0f / kPi;

inline void sleep_ms(uint32_t ms) {
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

inline float wrap_signed_deg(float deg) {
    float r = std::fmod(deg + 180.0f, 360.0f);
    if (r < 0.0f) {
        r += 360.0f;
    }
    return r - 180.0f;
}

inline float median_of(std::vector<float>& vals) {
    size_t n = vals.size();
    if (n == 0) {
        return 0.0f;
    }
    std::sort(vals.begin(), vals.end());
    if (n % 2 == 1) {
        return vals[n / 2];
    }
    return 0.5f * (vals[n / 2 - 1] + vals[n / 2]);
}

// 估算一个点簇的空间跨度（最大弦长），用于过滤墙壁/挡板等过宽物体
inline float compute_span_mm(
    const std::vector<ScanPoint>& pts, const std::vector<size_t>& indices) {
    size_t n = indices.size();
    if (n < 2) {
        return 0.0f;
    }

    if (n <= 80) {
        float max_d2 = 0.0f;
        for (size_t i = 0; i < n; ++i) {
            const ScanPoint& a = pts[indices[i]];
            for (size_t j = i + 1; j < n; ++j) {
                const ScanPoint& b = pts[indices[j]];
                float dx           = a.x_mm - b.x_mm;
                float dy           = a.y_mm - b.y_mm;
                float d2           = dx * dx + dy * dy;
                if (d2 > max_d2) {
                    max_d2 = d2;
                }
            }
        }
        return std::sqrt(max_d2);
    }

    // 20 圈大点数簇：在 8 方向极值点上求最大弦长，O(N) 且接近精确直径
    const int kDirs = 8;
    float cos_d[kDirs];
    float sin_d[kDirs];
    float min_p[kDirs];
    float max_p[kDirs];
    size_t min_idx[kDirs];
    size_t max_idx[kDirs];

    for (int d = 0; d < kDirs; ++d) {
        float ang  = static_cast<float>(d) * (kPi / static_cast<float>(kDirs));
        cos_d[d]   = std::cos(ang);
        sin_d[d]   = std::sin(ang);
        min_p[d]   = 1e30f;
        max_p[d]   = -1e30f;
        min_idx[d] = indices[0];
        max_idx[d] = indices[0];
    }

    for (size_t i = 0; i < n; ++i) {
        const ScanPoint& p = pts[indices[i]];
        for (int d = 0; d < kDirs; ++d) {
            float proj = p.x_mm * cos_d[d] + p.y_mm * sin_d[d];
            if (proj < min_p[d]) {
                min_p[d]   = proj;
                min_idx[d] = indices[i];
            }
            if (proj > max_p[d]) {
                max_p[d]   = proj;
                max_idx[d] = indices[i];
            }
        }
    }

    float max_d2 = 0.0f;
    for (int d = 0; d < kDirs; ++d) {
        const ScanPoint& a = pts[min_idx[d]];
        const ScanPoint& b = pts[max_idx[d]];
        float dx           = a.x_mm - b.x_mm;
        float dy           = a.y_mm - b.y_mm;
        float d2           = dx * dx + dy * dy;
        if (d2 > max_d2) {
            max_d2 = d2;
        }
    }
    return std::sqrt(max_d2);
}

// 抗单点边缘飞点的稳健跨度计算：多圈密集簇 (>=20 点) 剔除最外围 5% 离群点后再量跨度
inline float compute_robust_cluster_width_mm(
    const std::vector<ScanPoint>& pts, const std::vector<size_t>& indices) {
    const size_t n = indices.size();
    if (n < 20) {
        return compute_span_mm(pts, indices);
    }

    std::vector<float> xs;
    std::vector<float> ys;
    xs.reserve(n);
    ys.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        xs.push_back(pts[indices[i]].x_mm);
        ys.push_back(pts[indices[i]].y_mm);
    }
    const float med_x = median_of(xs);
    const float med_y = median_of(ys);

    std::vector<std::pair<float, size_t> > dist_idx;
    dist_idx.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        float dx = pts[indices[i]].x_mm - med_x;
        float dy = pts[indices[i]].y_mm - med_y;
        dist_idx.push_back(std::make_pair(dx * dx + dy * dy, indices[i]));
    }

    const size_t keep_n = n - (n / 20); // 剔除最远 5% 边缘离群点
    std::nth_element(
        dist_idx.begin(),
        dist_idx.begin() + static_cast<std::ptrdiff_t>(keep_n),
        dist_idx.end());

    std::vector<size_t> core_indices;
    core_indices.reserve(keep_n);
    for (size_t i = 0; i < keep_n; ++i) {
        core_indices.push_back(dist_idx[i].second);
    }
    return compute_span_mm(pts, core_indices);
}

// 拟合圆柱圆心：
// 1) 切向/径向中位数弧面补偿得到 2~N 点均稳定的初值；
// 2) 点数 >= 4 时，基于激光射线无偏测距模型 + Huber 鲁棒损失 + 自适应阻尼 LM 微调；
// 3) 用弧面背面约束 dot(C - S, u) > 0 与圆心-质心距离包络 |C - S| <= 1.35R 保证收敛与安全。
void fit_cylinder_center(
    const std::vector<ScanPoint>& pts, const std::vector<size_t>& indices, float sx, float sy,
    float radius_mm, float& out_cx, float& out_cy) {
    out_cx = sx;
    out_cy = sy;

    float s_dist = std::sqrt(sx * sx + sy * sy);
    if (radius_mm <= 0.0f || s_dist <= 1e-3f || indices.empty()) {
        return;
    }

    // 1) 沿视线方向做已知半径的弧面中位数补偿（切向与径向均取中位数，抗单点毛刺）
    const float ux = sx / s_dist;
    const float uy = sy / s_dist;
    const float vx = -uy;
    const float vy = ux;

    const size_t n = indices.size();
    std::vector<float> v_vals;
    v_vals.reserve(n);
    for (size_t k = 0; k < n; ++k) {
        const ScanPoint& p = pts[indices[k]];
        v_vals.push_back(p.x_mm * vx + p.y_mm * vy);
    }

    std::vector<float> v_sorted = v_vals;
    const float v_ref           = median_of(v_sorted);

    std::vector<float> d_estimates;
    d_estimates.reserve(n);
    for (size_t k = 0; k < n; ++k) {
        const ScanPoint& p  = pts[indices[k]];
        float u_i           = p.x_mm * ux + p.y_mm * uy;
        float abs_dv        = std::fabs(v_vals[k] - v_ref);
        float radial_offset = 0.0f;
        if (abs_dv < radius_mm) {
            radial_offset = std::sqrt(radius_mm * radius_mm - abs_dv * abs_dv);
        }
        d_estimates.push_back(u_i + radial_offset);
    }

    const float d_center = median_of(d_estimates);
    float cx0            = d_center * ux + v_ref * vx;
    float cy0            = d_center * uy + v_ref * vy;
    // 保证初值位于弧面背离雷达一侧
    if ((cx0 - sx) * ux + (cy0 - sy) * uy <= 0.0f) {
        cx0 = sx + radius_mm * ux;
        cy0 = sy + radius_mm * uy;
    }

    // 2) 当点数 >= 4 时，用激光射线无偏测距模型 + 自适应阻尼 Levenberg-Marquardt 精确拟合圆心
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
            float r            = std::sqrt(p.x_mm * p.x_mm + p.y_mm * p.y_mm);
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

            auto eval_system = [&](float eval_cx, float eval_cy, double& h00, double& h01,
                                   double& h11, double& g0, double& g1, bool need_deriv) -> double {
                double total_cost = 0.0;
                h00               = 0.0;
                h01               = 0.0;
                h11               = 0.0;
                g0                = 0.0;
                g1                = 0.0;

                for (size_t k = 0; k < rays.size(); ++k) {
                    const RaySample& rs = rays[k];
                    double b  = static_cast<double>(eval_cx) * rs.dx
                              + static_cast<double>(eval_cy) * rs.dy;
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
                            g0 += w * jx * er;
                            g1 += w * jy * er;
                        }
                    } else {
                        // 超出安全切线范围：径向连续外推 + 横向拉回惩罚
                        double er = (b - static_cast<double>(s_min)) - static_cast<double>(rs.r);
                        double et = h - static_cast<double>(h_max);
                        total_cost += huber_cost(er) + huber_cost(et);
                        if (need_deriv) {
                            double wr = huber_weight(er);
                            h00 += wr * rs.dx * rs.dx;
                            h01 += wr * rs.dx * rs.dy;
                            h11 += wr * rs.dy * rs.dy;
                            g0 += wr * rs.dx * er;
                            g1 += wr * rs.dy * er;

                            if (h > 1e-6) {
                                double wt = huber_weight(et);
                                double jx = tx / h;
                                double jy = ty / h;
                                h00 += wt * jx * jx;
                                h01 += wt * jx * jy;
                                h11 += wt * jy * jy;
                                g0 += wt * jx * et;
                                g1 += wt * jy * et;
                            }
                        }
                    }
                }
                return total_cost;
            };

            double h00 = 0.0, h01 = 0.0, h11 = 0.0, g0 = 0.0, g1 = 0.0;
            const double init_cost = eval_system(cx, cy, h00, h01, h11, g0, g1, true);
            double cur_cost        = init_cost;
            double mu              = 1e-2; // 无量纲相对阻尼系数，按 Hessian 尺度自动随点数 N 缩放
            const float max_step   = 0.5f * radius_mm;

            for (int iter = 0; iter < 25; ++iter) {
                double diag_scale = 0.5 * (h00 + h11);
                if (diag_scale < 1.0) {
                    diag_scale = 1.0;
                }
                double damp = mu * diag_scale;

                double a00 = h00 + damp;
                double a11 = h11 + damp;
                double det = a00 * a11 - h01 * h01;
                if (std::fabs(det) < 1e-12) {
                    mu *= 5.0;
                    if (mu > 1e4) {
                        break;
                    }
                    continue;
                }

                double step_x    = -(a11 * g0 - h01 * g1) / det;
                double step_y    = -(-h01 * g0 + a00 * g1) / det;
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
                double try_cost = eval_system(
                    try_cx, try_cy, dummy0, dummy1, dummy2, dummy3, dummy4, false);

                if (try_cost < cur_cost) {
                    cx       = try_cx;
                    cy       = try_cy;
                    cur_cost = try_cost;
                    mu       = (mu * 0.3 > 1e-5) ? (mu * 0.3) : 1e-5;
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
            // 1) 圆心位于弧面背离雷达一侧: dot(C - S, u) > 0
            // 2) 圆心距表面质心 S 包络: |C - S| <= 1.35R（避免大遮挡时误杀真解）
            // 3) 最终目标代价不劣于初值
            float ds_x        = cx - sx;
            float ds_y        = cy - sy;
            float radial_proj = ds_x * ux + ds_y * uy;
            float ds_norm2    = ds_x * ds_x + ds_y * ds_y;
            float max_ds      = 1.35f * radius_mm;

            if (radial_proj <= 0.0f || ds_norm2 > max_ds * max_ds || cur_cost > init_cost) {
                cx = cx0;
                cy = cy0;
            }
        }
    }

    out_cx = cx;
    out_cy = cy;
}

inline void set_err(std::string* err_msg, const std::string& text) {
    if (err_msg) {
        *err_msg = text;
    }
}

void push_polar_point_if_valid(
    float raw_deg, float dist_mm, uint8_t quality, int round_idx, const FrontClusterConfig& cfg,
    std::vector<ScanPoint>& out_points) {
    if (!std::isfinite(raw_deg) || !std::isfinite(dist_mm)) {
        return;
    }
    if (dist_mm <= 0.0f || quality < cfg.min_quality) {
        return;
    }
    if (dist_mm < cfg.min_range_mm || dist_mm > cfg.max_range_mm) {
        return;
    }

    float cw_rel_deg = wrap_signed_deg(raw_deg - cfg.front_zero_deg);
    float rel_deg    = cfg.right_positive ? cw_rel_deg : -cw_rel_deg;

    // 严格仅保留前方 180°（默认 [-90°, +90°]）
    if (std::fabs(rel_deg) > cfg.fov_half_deg) {
        return;
    }

    float rad = rel_deg * kDeg2Rad;
    float x   = dist_mm * std::cos(rad);
    float y   = dist_mm * std::sin(rad);

    if (cfg.enable_roi_box) {
        if (x < cfg.roi_x_min_mm || x > cfg.roi_x_max_mm || y < cfg.roi_y_min_mm
            || y > cfg.roi_y_max_mm) {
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

// 判断同圈内按角度排序的相邻两点在极坐标下是否属于同一连续表面
inline bool are_polar_neighbors_connected(
    const ScanPoint& a, const ScanPoint& b, float step_cap_mm) {
    const float dtheta_deg = b.angle_deg - a.angle_deg;
    if (dtheta_deg < 0.0f || dtheta_deg > 3.5f) {
        return false; // 角度间隔超过 3.5°（约 5 倍 C1 分辨率），存在明显空隙
    }

    const float avg_r    = 0.5f * (a.dist_mm + b.dist_mm);
    const float arc_step = avg_r * std::sin(dtheta_deg * kDeg2Rad);
    float thresh         = 2.0f * arc_step + 22.0f;
    if (thresh < 25.0f) {
        thresh = 25.0f;
    }
    if (thresh > step_cap_mm) {
        thresh = step_cap_mm;
    }

    const float dx = b.x_mm - a.x_mm;
    const float dy = b.y_mm - a.y_mm;
    return (dx * dx + dy * dy) <= (thresh * thresh);
}

} // namespace

struct LidarC1Handle {
    std::mutex op_mtx; // 保护 drv / scanning 的多线程并发访问与设备独占采集
    sl::ILidarDriver* drv = nullptr;
    sl::IChannel* channel = nullptr;
    bool scanning         = false;
};

void extract_front_180_points(
    const sl_lidar_response_measurement_node_hq_t* nodes, size_t count, int round_idx,
    const FrontClusterConfig& cfg, std::vector<ScanPoint>& out_points) {
    if (!nodes || count == 0) {
        return;
    }
    for (size_t i = 0; i < count; ++i) {
        float raw_deg   = (nodes[i].angle_z_q14 * 90.0f) / 16384.0f;
        float dist_mm   = nodes[i].dist_mm_q2 / 4.0f;
        uint8_t quality = static_cast<uint8_t>(
            nodes[i].quality >> SL_LIDAR_RESP_MEASUREMENT_QUALITY_SHIFT);
        push_polar_point_if_valid(raw_deg, dist_mm, quality, round_idx, cfg, out_points);
    }
}

void cluster_front_180_points(
    const std::vector<ScanPoint>& front_points, int total_rounds, const FrontClusterConfig& cfg,
    std::vector<CylinderCluster>& out_clusters) {
    out_clusters.clear();
    const size_t n = front_points.size();
    if (n == 0) {
        return;
    }

    // =========================================================================
    // 阶段 1：按圈号 + 相对车头角 [-90°, +90°] 排序，执行单圈极坐标相邻自适应断点分段
    // 优点：
    //   1) 天然按极坐标角序处理，跨 0°/360° 零点完全连续；
    //   2) 紧邻双柱与贴墙圆柱在极坐标下存在明显径向/角度跳变，单圈即可精准切开；
    //   3) 单圈内明显超宽的墙体段直接丢弃，不污染后续跨圈合并。
    // =========================================================================
    std::vector<size_t> order(n);
    for (size_t i = 0; i < n; ++i) {
        order[i] = i;
    }
    std::sort(order.begin(), order.end(), [&](size_t ia, size_t ib) {
        if (front_points[ia].round_idx != front_points[ib].round_idx) {
            return front_points[ia].round_idx < front_points[ib].round_idx;
        }
        return front_points[ia].angle_deg < front_points[ib].angle_deg;
    });

    // 单圈相邻步长硬上限：随圆柱直径联动缩放，防止 60mm 物料或贴墙/紧邻双柱粘连
    float step_cap_mm = 48.0f;
    if (cfg.cylinder_diameter_mm > 0.0f) {
        float diam_step = 0.48f * cfg.cylinder_diameter_mm;
        if (diam_step < 32.0f) {
            diam_step = 32.0f;
        }
        if (diam_step < step_cap_mm) {
            step_cap_mm = diam_step;
        }
    }
    if (cfg.cluster_merge_dist_mm > 5.0f && cfg.cluster_merge_dist_mm < step_cap_mm) {
        step_cap_mm = cfg.cluster_merge_dist_mm;
    }

    struct RoundSegment {
        std::vector<size_t> indices;
        float mx;
        float my;
    };
    std::vector<RoundSegment> segments;
    segments.reserve(n / 4 + 16);

    auto finalize_segment = [&](std::vector<size_t>& seg_idx) {
        if (seg_idx.empty()) {
            return;
        }
        // 单圈内明显超宽的连续墙体直接剔除，防止贴墙圆柱与后墙在跨圈阶段粘连
        if (cfg.enable_width_filter && seg_idx.size() >= 2) {
            float seg_w = compute_span_mm(front_points, seg_idx);
            if (seg_w > cfg.max_cluster_width_mm) {
                seg_idx.clear();
                return;
            }
        }

        double sx = 0.0;
        double sy = 0.0;
        for (size_t k = 0; k < seg_idx.size(); ++k) {
            sx += front_points[seg_idx[k]].x_mm;
            sy += front_points[seg_idx[k]].y_mm;
        }
        RoundSegment seg;
        seg.mx = static_cast<float>(sx / static_cast<double>(seg_idx.size()));
        seg.my = static_cast<float>(sy / static_cast<double>(seg_idx.size()));
        seg.indices.swap(seg_idx);
        segments.push_back(std::move(seg));
    };

    std::vector<size_t> cur_seg;
    cur_seg.reserve(32);
    cur_seg.push_back(order[0]);

    for (size_t i = 1; i < n; ++i) {
        const ScanPoint& prev = front_points[order[i - 1]];
        const ScanPoint& curr = front_points[order[i]];
        if (curr.round_idx == prev.round_idx
            && are_polar_neighbors_connected(prev, curr, step_cap_mm)) {
            cur_seg.push_back(order[i]);
        } else {
            finalize_segment(cur_seg);
            cur_seg.push_back(order[i]);
        }
    }
    finalize_segment(cur_seg);

    if (segments.empty()) {
        return;
    }

    // =========================================================================
    // 阶段 2：跨圈基于段质心的近邻归类（取代单链 BFS，杜绝雪球式链式粘连）
    //   先按点数降序，让稳定多点段先建立簇心，再吸收同目标的弱单点段/噪声碎片。
    // =========================================================================
    std::sort(
        segments.begin(),
        segments.end(),
        [](const RoundSegment& a, const RoundSegment& b) {
            return a.indices.size() > b.indices.size();
        });

    float assoc_dist = (cfg.cluster_merge_dist_mm > 5.0f) ? cfg.cluster_merge_dist_mm : 5.0f;
    if (cfg.cylinder_diameter_mm > 0.0f) {
        float diam_cap = 0.85f * cfg.cylinder_diameter_mm;
        if (diam_cap < 58.0f) {
            diam_cap = 58.0f;
        }
        if (assoc_dist > diam_cap) {
            assoc_dist = diam_cap;
        }
    }
    const float assoc_dist2 = assoc_dist * assoc_dist;

    struct MergedCluster {
        std::vector<size_t> indices;
        double sum_x;
        double sum_y;
        float cx;
        float cy;
    };
    std::vector<MergedCluster> merged;
    merged.reserve(32);

    for (size_t s = 0; s < segments.size(); ++s) {
        const RoundSegment& seg = segments[s];
        size_t best_idx         = merged.size();
        float best_d2           = assoc_dist2;

        for (size_t m = 0; m < merged.size(); ++m) {
            float dx = seg.mx - merged[m].cx;
            float dy = seg.my - merged[m].cy;
            float d2 = dx * dx + dy * dy;
            if (d2 <= best_d2) {
                best_d2  = d2;
                best_idx = m;
            }
        }

        if (best_idx < merged.size()) {
            MergedCluster& dst = merged[best_idx];
            for (size_t k = 0; k < seg.indices.size(); ++k) {
                size_t idx = seg.indices[k];
                dst.indices.push_back(idx);
                dst.sum_x += front_points[idx].x_mm;
                dst.sum_y += front_points[idx].y_mm;
            }
            dst.cx = static_cast<float>(dst.sum_x / static_cast<double>(dst.indices.size()));
            dst.cy = static_cast<float>(dst.sum_y / static_cast<double>(dst.indices.size()));
        } else {
            MergedCluster mc;
            mc.indices = seg.indices;
            mc.sum_x   = 0.0;
            mc.sum_y   = 0.0;
            for (size_t k = 0; k < seg.indices.size(); ++k) {
                mc.sum_x += front_points[seg.indices[k]].x_mm;
                mc.sum_y += front_points[seg.indices[k]].y_mm;
            }
            mc.cx = static_cast<float>(mc.sum_x / static_cast<double>(mc.indices.size()));
            mc.cy = static_cast<float>(mc.sum_y / static_cast<double>(mc.indices.size()));
            merged.push_back(std::move(mc));
        }
    }

    // 顺序无关的二次簇心归并：强噪声下若同一目标初段暂时拆成两团，只要最终质心距离 <= assoc_dist 则合回一簇
    for (size_t i = 0; i < merged.size(); ++i) {
        if (merged[i].indices.empty()) {
            continue;
        }
        for (size_t j = i + 1; j < merged.size(); ++j) {
            if (merged[j].indices.empty()) {
                continue;
            }
            float dx = merged[i].cx - merged[j].cx;
            float dy = merged[i].cy - merged[j].cy;
            if (dx * dx + dy * dy <= assoc_dist2) {
                merged[i].indices.insert(
                    merged[i].indices.end(), merged[j].indices.begin(), merged[j].indices.end());
                merged[i].sum_x += merged[j].sum_x;
                merged[i].sum_y += merged[j].sum_y;
                merged[i].cx = static_cast<float>(
                    merged[i].sum_x / static_cast<double>(merged[i].indices.size()));
                merged[i].cy = static_cast<float>(
                    merged[i].sum_y / static_cast<double>(merged[i].indices.size()));
                merged[j].indices.clear();
            }
        }
    }

    // =========================================================================
    // 阶段 3：点数/圈数校验 + 抗离群稳健宽度过滤 + 圆心拟合 + 前方 180° 契约校验
    // =========================================================================
    const int min_pts  = (cfg.min_cluster_points < 1) ? 1 : cfg.min_cluster_points;
    int eff_min_rounds = cfg.min_hit_rounds;
    if (total_rounds > 0 && eff_min_rounds > total_rounds) {
        eff_min_rounds = total_rounds;
    }
    if (eff_min_rounds < 1) {
        eff_min_rounds = 1;
    }

    const float radius_mm = 0.5f * cfg.cylinder_diameter_mm;

    for (size_t m = 0; m < merged.size(); ++m) {
        const std::vector<size_t>& cluster_indices = merged[m].indices;
        if (static_cast<int>(cluster_indices.size()) < min_pts) {
            continue;
        }

        std::vector<int> rounds;
        rounds.reserve(cluster_indices.size());
        float angle_min = front_points[cluster_indices[0]].angle_deg;
        float angle_max = front_points[cluster_indices[0]].angle_deg;

        for (size_t k = 0; k < cluster_indices.size(); ++k) {
            const ScanPoint& p = front_points[cluster_indices[k]];
            rounds.push_back(p.round_idx);
            if (p.angle_deg < angle_min) {
                angle_min = p.angle_deg;
            }
            if (p.angle_deg > angle_max) {
                angle_max = p.angle_deg;
            }
        }
        std::sort(rounds.begin(), rounds.end());
        rounds.erase(std::unique(rounds.begin(), rounds.end()), rounds.end());
        int hit_rounds = static_cast<int>(rounds.size());

        if (hit_rounds < eff_min_rounds) {
            continue;
        }

        float width_mm = compute_robust_cluster_width_mm(front_points, cluster_indices);
        if (cfg.enable_width_filter) {
            if (width_mm < cfg.min_cluster_width_mm || width_mm > cfg.max_cluster_width_mm) {
                continue;
            }
        }

        float sx = merged[m].cx;
        float sy = merged[m].cy;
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
    const float* raw_angles_deg, const float* dists_mm, const uint8_t* qualities, size_t count,
    const FrontClusterConfig& cfg, FrontScanResult& out_result, int round_idx) {
    out_result.completed_rounds = 1;
    out_result.front_points.clear();
    out_result.clusters.clear();

    if (!raw_angles_deg || !dists_mm || count == 0) {
        return;
    }

    out_result.front_points.reserve(count / 2 + 16);
    for (size_t i = 0; i < count; ++i) {
        uint8_t q = qualities ? qualities[i] : 63u;
        push_polar_point_if_valid(
            raw_angles_deg[i], dists_mm[i], q, round_idx, cfg, out_result.front_points);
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
    const sl_lidar_response_measurement_node_hq_t* nodes, size_t count,
    const FrontClusterConfig& cfg, FrontScanResult& out_result) {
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
    LidarC1Handle*& handle, const char* port, uint32_t baudrate, int warmup_rounds,
    std::string* err_msg) {
    if (handle) {
        close_lidar_c1(handle);
    }
    if (!port || port[0] == '\0') {
        set_err(err_msg, "Serial port path is empty.");
        return false;
    }

    const std::string port_str(port);

    sl::Result<sl::ILidarDriver*> drv_res = sl::createLidarDriver();
    if (!drv_res || !(*drv_res)) {
        set_err(err_msg, "Failed to allocate Slamtec ILidarDriver.");
        return false;
    }

    sl::Result<sl::IChannel*> ch_res =
        sl::createSerialPortChannel(port_str, static_cast<int>(baudrate));
    if (!ch_res || !(*ch_res)) {
        delete *drv_res;
        set_err(err_msg, "Failed to create serial channel for port: " + port_str);
        return false;
    }

    LidarC1Handle* h = new LidarC1Handle();
    h->drv           = *drv_res;
    h->channel       = *ch_res;

    sl_result res = h->drv->connect(h->channel);
    if (SL_IS_FAIL(res)) {
        std::ostringstream oss;
        oss << "Failed to connect RPLIDAR C1 on " << port_str << " @" << baudrate
            << " bps (err=0x" << std::hex << res << ").";
        set_err(err_msg, oss.str());
        close_lidar_c1(h);
        return false;
    }

    sl_lidar_response_device_info_t devinfo;
    res = h->drv->getDeviceInfo(devinfo);
    if (SL_IS_FAIL(res)) {
        std::ostringstream oss;
        oss << "Connected port " << port_str << " but getDeviceInfo failed (err=0x" << std::hex
            << res << "). Please verify C1 baudrate is 460800 and TX/RX wiring.";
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

    // 使用局部缓冲丢弃电机刚起转时的前几圈不稳定帧
    if (warmup_rounds > 0) {
        std::vector<sl_lidar_response_measurement_node_hq_t> warmup_buf(8192);
        for (int w = 0; w < warmup_rounds; ++w) {
            size_t cnt = warmup_buf.size();
            h->drv->grabScanDataHq(warmup_buf.data(), cnt, 2000);
        }
    }

    handle = h;
    return true;
}

bool scan_front_180_cylinders(
    LidarC1Handle* handle, const FrontClusterConfig& cfg, FrontScanResult& out_result,
    uint32_t timeout_ms, std::string* err_msg) {
    out_result.completed_rounds = 0;
    out_result.front_points.clear();
    out_result.clusters.clear();

    if (!handle) {
        set_err(err_msg, "LidarC1Handle is null.");
        return false;
    }

    const int rounds = (cfg.scan_rounds < 1) ? 1 : cfg.scan_rounds;
    const int max_consecutive_failures = 3;

    // 线程独立局部缓冲：彻底消除共享可变 node_buf 的数据竞争，且无需原地重写原始帧角度
    std::vector<sl_lidar_response_measurement_node_hq_t> local_buf(8192);
    std::vector<ScanPoint> local_points;
    local_points.reserve(static_cast<size_t>(rounds) * 300u);

    int ok_rounds           = 0;
    int consecutive_fail    = 0;
    sl_result last_err      = SL_RESULT_OK;

    {
        // 仅在串口独占采帧期间持有互斥锁；并发调用者按序排队，避免互相抢帧
        std::unique_lock<std::mutex> lock(handle->op_mtx);
        if (!handle->drv || !handle->scanning) {
            set_err(err_msg, "LidarC1Handle is not initialized or not scanning.");
            return false;
        }

        // 非阻塞排空调用前已积压的一帧陈旧缓存，降低长驻模式运动残影
        {
            size_t drain_cnt = local_buf.size();
            handle->drv->grabScanDataHq(local_buf.data(), drain_cnt, 0);
        }

        for (int r = 0; r < rounds; ++r) {
            size_t count  = local_buf.size();
            sl_result res = handle->drv->grabScanDataHq(local_buf.data(), count, timeout_ms);
            if (SL_IS_FAIL(res)) {
                last_err = res;
                ++consecutive_fail;
                if (consecutive_fail >= max_consecutive_failures) {
                    break; // 连续多圈超时提前中止，避免断连时死等 40s
                }
                continue;
            }
            consecutive_fail = 0;
            extract_front_180_points(local_buf.data(), count, ok_rounds, cfg, local_points);
            ++ok_rounds;
        }
    } // 采帧结束立即释放锁，聚类与圆心拟合后处理完全在锁外执行

    out_result.completed_rounds = ok_rounds;
    out_result.front_points.swap(local_points);

    int required_rounds = cfg.min_hit_rounds;
    if (required_rounds > rounds) {
        required_rounds = rounds;
    }
    if (required_rounds < 1) {
        required_rounds = 1;
    }

    if (ok_rounds < required_rounds) {
        std::ostringstream oss;
        oss << "Insufficient scan rounds completed (" << ok_rounds << "/" << rounds
            << ", required>=" << required_rounds << ", last err=0x" << std::hex << last_err
            << ").";
        set_err(err_msg, oss.str());
        return false;
    }

    cluster_front_180_points(out_result.front_points, ok_rounds, cfg, out_result.clusters);
    return true;
}

bool grab_front_180_and_cluster(
    LidarC1Handle* handle, const FrontClusterConfig& cfg, FrontScanResult& out_result,
    uint32_t timeout_ms, std::string* err_msg) {
    FrontClusterConfig single_cfg = cfg;
    single_cfg.scan_rounds        = 1;
    single_cfg.min_hit_rounds     = 1;
    return scan_front_180_cylinders(handle, single_cfg, out_result, timeout_ms, err_msg);
}

bool scan_front_180_cylinders_once(
    const char* port, const FrontClusterConfig& cfg, FrontScanResult& out_result, uint32_t baudrate,
    uint32_t timeout_ms, std::string* err_msg) {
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
    const char* port, int scan_rounds, const FrontClusterConfig& cfg, uint32_t baudrate,
    std::string* err_msg) {
    FrontClusterConfig run_cfg = cfg;
    run_cfg.scan_rounds        = (scan_rounds < 1) ? 1 : scan_rounds;

    FrontScanResult res;
    if (!scan_front_180_cylinders_once(port, run_cfg, res, baudrate, 2000, err_msg)) {
        return std::vector<CylinderCluster>();
    }
    return res.clusters;
}

void close_lidar_c1(LidarC1Handle*& handle) {
    LidarC1Handle* h = handle;
    handle           = nullptr;
    if (!h) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(h->op_mtx);
        if (h->drv) {
            if (h->scanning) {
                h->drv->stop();
                sleep_ms(150);
                h->drv->setMotorSpeed(0);
                h->scanning = false;
            }
            h->drv->disconnect();
            delete h->drv;
            h->drv = nullptr;
        }
        if (h->channel) {
            delete h->channel;
            h->channel = nullptr;
        }
    }
    delete h;
}

} // namespace lidar_c1
