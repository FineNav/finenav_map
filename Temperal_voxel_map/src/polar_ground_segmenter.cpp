// Copyright 2026 FineNav contributors. Licensed under Apache-2.0.
#include "Temperal_voxel_map/polar_ground_segmenter.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>

namespace Temperal_voxel_map {
namespace {

struct ZoneSpec {
    double r_min;
    double r_max;
    int num_rings;
    int num_sectors;
};

// 4-zone Concentric Zone Model (CZM): fine angular/radial bins near the robot,
// wider bins at longer range to match LiDAR polar sampling density.
constexpr std::array<ZoneSpec, 4> kZones{{
    {0.30, 2.20, 2, 16},
    {2.20, 4.80, 3, 24},
    {4.80, 8.00, 3, 24},
    {8.00, 12.0, 2, 16},
}};

constexpr double kTwoPi = 2.0 * M_PI;

struct PlaneFit {
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    double d = 0.0;
    double lambda0 = 0.0;
    bool valid = false;
};

PlaneFit fitPlanePca(const std::vector<Eigen::Vector3d>& pts, const std::vector<int>& indices) {
    PlaneFit fit;
    if (indices.size() < 3) return fit;

    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (int idx : indices) mean += pts[idx];
    mean /= static_cast<double>(indices.size());

    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (int idx : indices) {
        const Eigen::Vector3d d = pts[idx] - mean;
        cov.noalias() += d * d.transpose();
    }
    cov /= static_cast<double>(indices.size());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver;
    solver.computeDirect(cov);
    if (solver.info() != Eigen::Success) return fit;

    Eigen::Vector3d normal = solver.eigenvectors().col(0);
    if (normal.z() < 0.0) normal = -normal;

    fit.normal = normal;
    fit.mean = mean;
    fit.d = -normal.dot(mean);
    fit.lambda0 = std::max(0.0, solver.eigenvalues()[0]);
    fit.valid = normal.allFinite() && std::isfinite(fit.d);
    return fit;
}

}  // namespace

GroundSegResult segmentGroundPolar(const std::vector<Eigen::Vector3d>& pts_map,
                                   const Eigen::Vector3d& robot_pos,
                                   const PolarGroundParams& cfg) {
    const auto t0 = std::chrono::steady_clock::now();
    GroundSegResult res;
    res.is_ground.assign(pts_map.size(), 0);
    res.labels.assign(pts_map.size(), static_cast<uint8_t>(PointSemantic::kUnlabeled));
    if (pts_map.empty()) return res;

    // Precompute total bins across all 4 zones
    std::array<int, 4> zone_offset{};
    int total_bins = 0;
    for (size_t z = 0; z < kZones.size(); ++z) {
        zone_offset[z] = total_bins;
        total_bins += kZones[z].num_rings * kZones[z].num_sectors;
    }

    std::vector<std::vector<int>> bins(total_bins);
    const double z_anchor = robot_pos.z() - cfg.sensor_height;
    const double z_lo_clip = z_anchor - 1.5;
    const double z_hi_clip = z_anchor + 1.8;

    // 1. Assign points to polar CZM bins
    for (int i = 0; i < static_cast<int>(pts_map.size()); ++i) {
        const auto& p = pts_map[i];
        if (!p.allFinite()) continue;
        if (p.z() < z_lo_clip || p.z() > z_hi_clip) continue;

        const double dx = p.x() - robot_pos.x();
        const double dy = p.y() - robot_pos.y();
        const double r = std::hypot(dx, dy);
        if (r < cfg.min_range || r >= cfg.max_range) continue;

        double theta = std::atan2(dy, dx);
        if (theta < 0.0) theta += kTwoPi;

        for (size_t zi = 0; zi < kZones.size(); ++zi) {
            const auto& zspec = kZones[zi];
            if (r >= zspec.r_min && r < zspec.r_max) {
                const int ring = std::clamp(
                    static_cast<int>((r - zspec.r_min) / (zspec.r_max - zspec.r_min) * zspec.num_rings),
                    0, zspec.num_rings - 1);
                const int sec = std::clamp(
                    static_cast<int>(theta / kTwoPi * zspec.num_sectors),
                    0, zspec.num_sectors - 1);
                bins[zone_offset[zi] + ring * zspec.num_sectors + sec].push_back(i);
                break;
            }
        }
    }

    // 2. Iterative Regional Ground Plane Fitting (R-GPF) + Ground Likelihood Estimation (GLE)
    //    with radial ring-to-ring continuity (prevents disconnected lower floors / elevated tables
    //    from being labeled GROUND when separated by a drop-off or railing).
    std::vector<int> seeds;
    std::vector<int> inliers;
    std::vector<PlaneFit> bin_fits(total_bins);
    std::vector<std::array<int, 4>> failed_bins;
    // Track validated ground plane height per angular bin (resolution: 24 angular sectors)
    constexpr int kAngBins = 24;
    std::array<double, kAngBins> prev_ring_z{};
    std::array<uint8_t, kAngBins> prev_ring_valid{};
    prev_ring_z.fill(z_anchor);
    prev_ring_valid.fill(1);  // Robot footprint at r=0 is anchored at z_anchor

    for (size_t zi = 0; zi < kZones.size(); ++zi) {
        const auto& zspec = kZones[zi];
        const double ring_dr = (zspec.r_max - zspec.r_min) / zspec.num_rings;
        for (int ring = 0; ring < zspec.num_rings; ++ring) {
            const double r_mid = zspec.r_min + (ring + 0.5) * ring_dr;
            const double max_elev_diff = cfg.max_ground_height_diff + r_mid * 0.32;
            std::array<double, kAngBins> cur_ring_z = prev_ring_z;
            std::array<uint8_t, kAngBins> cur_ring_valid{};

            for (int sec = 0; sec < zspec.num_sectors; ++sec) {
                auto& bin = bins[zone_offset[zi] + ring * zspec.num_sectors + sec];
                if (static_cast<int>(bin.size()) < cfg.min_sector_points) continue;

                // Expected ground elevation from the inner ring in the same azimuth direction
                const double theta_mid = (sec + 0.5) * (kTwoPi / zspec.num_sectors);
                const int ab = std::clamp(static_cast<int>(theta_mid / kTwoPi * kAngBins), 0, kAngBins - 1);
                const int ab_l = (ab + kAngBins - 1) % kAngBins;
                const int ab_r = (ab + 1) % kAngBins;
                double ref_z = z_anchor;
                bool has_inner_ref = false;
                if (prev_ring_valid[ab]) {
                    ref_z = prev_ring_z[ab];
                    has_inner_ref = true;
                } else if (prev_ring_valid[ab_l] && prev_ring_valid[ab_r]) {
                    ref_z = 0.5 * (prev_ring_z[ab_l] + prev_ring_z[ab_r]);
                    has_inner_ref = true;
                } else if (prev_ring_valid[ab_l]) {
                    ref_z = prev_ring_z[ab_l];
                    has_inner_ref = true;
                } else if (prev_ring_valid[ab_r]) {
                    ref_z = prev_ring_z[ab_r];
                    has_inner_ref = true;
                }

                // Sort bin indices by Z to extract Lowest Point Representative (LPR)
                std::sort(bin.begin(), bin.end(),
                          [&](int a, int b) { return pts_map[a].z() < pts_map[b].z(); });

                const int lpr_cnt = std::min(static_cast<int>(bin.size()), cfg.num_lpr);
                double lpr_z = 0.0;
                for (int k = 0; k < lpr_cnt; ++k) lpr_z += pts_map[bin[k]].z();
                lpr_z /= lpr_cnt;

                // Defer populated failures until validated neighboring planes are available.
                if (lpr_z > z_anchor + max_elev_diff) {
                    failed_bins.push_back({zone_offset[zi] + ring * zspec.num_sectors + sec,
                                           static_cast<int>(zi), ring, sec});
                    continue;
                }

                seeds.clear();
                for (int idx : bin) {
                    if (pts_map[idx].z() <= lpr_z + cfg.th_seeds) {
                        seeds.push_back(idx);
                    }
                }
                if (seeds.size() < 3) {
                    // Too few seed points in a populated bin -> leave UNLABELED if very sparse,
                    // or NON_GROUND if clearly vertical/elevated above anchor.
                    if (lpr_z > z_anchor + cfg.th_dist) {
                        failed_bins.push_back({zone_offset[zi] + ring * zspec.num_sectors + sec,
                                               static_cast<int>(zi), ring, sec});
                    }
                    continue;
                }

                PlaneFit fit = fitPlanePca(pts_map, seeds);
                for (int iter = 0; iter < cfg.num_iter && fit.valid; ++iter) {
                    inliers.clear();
                    for (int idx : bin) {
                        const double dist = std::abs(fit.normal.dot(pts_map[idx]) + fit.d);
                        if (dist <= cfg.th_dist) inliers.push_back(idx);
                    }
                    if (inliers.size() < 3) {
                        fit.valid = false;
                        break;
                    }
                    fit = fitPlanePca(pts_map, inliers);
                }

                // Region-wise Ground Likelihood Estimation (GLE):
                //   1) Uprightness: |n_z| >= uprightness_thr (directly enforces max climbable slope!)
                //   2) Radial Continuity: plane height must be continuous with inner ring (rejects off-ramp drop-offs!)
                //   3) Flatness: smallest eigenvalue lambda_0 must be small
                const double max_ring_jump = std::max(0.18, ring_dr * 0.35);
                if (!fit.valid ||
                    fit.normal.z() < cfg.uprightness_thr ||
                    fit.lambda0 > cfg.max_flatness_var ||
                    (has_inner_ref && std::abs(fit.mean.z() - ref_z) > max_ring_jump) ||
                    fit.mean.z() > z_anchor + max_elev_diff) {
                    failed_bins.push_back({zone_offset[zi] + ring * zspec.num_sectors + sec,
                                           static_cast<int>(zi), ring, sec});
                    continue;
                }

                const int bin_idx = zone_offset[zi] + ring * zspec.num_sectors + sec;
                bin_fits[bin_idx] = fit;
                cur_ring_z[ab] = fit.mean.z();
                cur_ring_valid[ab] = 1;

                // Label points within th_dist of the validated ground plane as GROUND,
                // and points outside the ground plane as NON_GROUND.
                for (int idx : bin) {
                    const double signed_dist = fit.normal.dot(pts_map[idx]) + fit.d;
                    if (std::abs(signed_dist) <= cfg.th_dist) {
                        res.is_ground[idx] = 1;
                        res.labels[idx] = static_cast<uint8_t>(PointSemantic::kGround);
                    } else {
                        res.labels[idx] = static_cast<uint8_t>(PointSemantic::kNonGround);
                    }
                }
            }
            for (int ab = 0; ab < kAngBins; ++ab) {
                if (cur_ring_valid[ab]) {
                    prev_ring_z[ab] = cur_ring_z[ab];
                    prev_ring_valid[ab] = 1;
                }
            }
        }
    }

    // 3. Rescue failed bins using the closest validated neighboring ground plane.
    for (const auto& failed : failed_bins) {
        const int bin_idx = failed[0];
        const int zi = failed[1];
        const int ring = failed[2];
        const int sec = failed[3];
        const auto& zspec = kZones[zi];
        std::vector<const PlaneFit*> neighbors;
        const int left_sec = (sec - 1 + zspec.num_sectors) % zspec.num_sectors;
        const int right_sec = (sec + 1) % zspec.num_sectors;
        neighbors.push_back(&bin_fits[zone_offset[zi] + ring * zspec.num_sectors + left_sec]);
        neighbors.push_back(&bin_fits[zone_offset[zi] + ring * zspec.num_sectors + right_sec]);
        if (ring > 0) {
            neighbors.push_back(&bin_fits[zone_offset[zi] + (ring - 1) * zspec.num_sectors + sec]);
        } else if (zi > 0) {
            const auto& inner_zone = kZones[zi - 1];
            const int mapped_sec = std::clamp(
                static_cast<int>((sec + 0.5) * inner_zone.num_sectors / zspec.num_sectors),
                0, inner_zone.num_sectors - 1);
            neighbors.push_back(&bin_fits[zone_offset[zi - 1] +
                (inner_zone.num_rings - 1) * inner_zone.num_sectors + mapped_sec]);
        }

        const auto& bin = bins[bin_idx];
        double lpr_z = 0.0;
        const int lpr_count = std::min(static_cast<int>(bin.size()), cfg.num_lpr);
        for (int i = 0; i < lpr_count; ++i) lpr_z += pts_map[bin[i]].z();
        if (lpr_count > 0) lpr_z /= lpr_count;

        const PlaneFit* best = nullptr;
        double best_delta = std::numeric_limits<double>::infinity();
        for (const PlaneFit* candidate : neighbors) {
            if (!candidate->valid) continue;
            const double delta = std::abs(candidate->mean.z() - lpr_z);
            if (delta < best_delta) {
                best = candidate;
                best_delta = delta;
            }
        }
        if (best == nullptr) {
            for (int idx : bin) res.labels[idx] = static_cast<uint8_t>(PointSemantic::kNonGround);
            continue;
        }
        for (int idx : bin) {
            const double d = std::abs(best->normal.dot(pts_map[idx]) + best->d);
            if (d <= cfg.th_dist) {
                res.is_ground[idx] = 1;
                res.labels[idx] = static_cast<uint8_t>(PointSemantic::kGround);
            } else {
                res.labels[idx] = static_cast<uint8_t>(PointSemantic::kNonGround);
            }
        }
    }

    const auto t1 = std::chrono::steady_clock::now();
    res.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return res;
}

}  // namespace Temperal_voxel_map
