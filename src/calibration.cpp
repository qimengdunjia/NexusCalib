/**
 * @file calibration.cpp
 * @brief 传感器点对匹配与刚体变换估计实现（单板匹配、RMSE 评估）。
 */
#include "calibration.hpp"
#include <iomanip>
#include <sstream>
#include <numeric>
#include <limits>
#include <set>
#include <cctype>

namespace {

struct BoardCandidate {
    std::vector<int> model_to_det;    // model index -> detected index
    PointCloud lidar_pts;             // 按 model(hole id 升序)重排后的 LiDAR 点
    PointCloud board_pts;             // board 坐标系下的孔位点
    std::vector<int> hole_ids;        // 与 lidar_pts/board_pts 对齐的 hole id
    Eigen::Matrix4f T_lidar_to_board = Eigen::Matrix4f::Identity(); // 当前候选估计出的 LiDAR->Board 刚体变换
    float signature_cost = std::numeric_limits<float>::infinity();
    double board_rmse = std::numeric_limits<double>::infinity();
    bool is_direct = false;
};

struct ResidualStats {
    double rmse = std::numeric_limits<double>::infinity();
    double max_error = std::numeric_limits<double>::infinity();
    int max_index = -1;
};

bool candidateLess(const BoardCandidate& a, const BoardCandidate& b) {
    if (std::abs(a.board_rmse - b.board_rmse) > 1e-9) return a.board_rmse < b.board_rmse;
    if (std::abs(a.signature_cost - b.signature_cost) > 1e-9f) return a.signature_cost < b.signature_cost;
    return a.is_direct && !b.is_direct;
}

PointCloud toPointCloud(const std::vector<Eigen::Vector3f>& points) {
    PointCloud cloud;
    cloud.reserve(points.size());
    for (const auto& point : points) {
        cloud.emplace_back(point, 1.0f);
    }
    return cloud;
}

std::string formatPoint(const Eigen::Vector3f& p) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4)
        << "(" << p.x() << ", " << p.y() << ", " << p.z() << ")";
    return oss.str();
}

std::string formatDetToHoleMapping(const BoardCandidate& c) {
    std::ostringstream oss;
    oss << "[";
    for (size_t i = 0; i < c.hole_ids.size(); ++i) {
        if (i) oss << ", ";
        const int det_idx = (i < c.model_to_det.size()) ? c.model_to_det[i] : -1;
        oss << "det#" << det_idx << "->hole#" << c.hole_ids[i];
    }
    oss << "]";
    return oss.str();
}

ResidualStats computeResidualStats(const PointCloud& source,
                                   const PointCloud& target,
                                   const Eigen::Matrix4f& T) {
    ResidualStats stats;
    if (source.size() != target.size() || source.empty()) return stats;

    double err_sum = 0.0;
    stats.max_error = -1.0;
    stats.max_index = -1;
    for (size_t i = 0; i < source.size(); ++i) {
        Eigen::Vector4f p(source[i].x(), source[i].y(), source[i].z(), 1.0f);
        Eigen::Vector4f p_trans = T * p;
        Eigen::Vector3f diff = p_trans.head<3>() - target[i];
        const double err = diff.norm();
        err_sum += err * err;
        if (err > stats.max_error) {
            stats.max_error = err;
            stats.max_index = static_cast<int>(i);
        }
    }
    stats.rmse = std::sqrt(err_sum / static_cast<double>(source.size()));
    return stats;
}

std::vector<std::vector<float>> buildDistanceSignature(const PointCloud& pts) {
    std::vector<std::vector<float>> sig(pts.size(), std::vector<float>());
    for (size_t i = 0; i < pts.size(); ++i) {
        sig[i].reserve(pts.size() > 0 ? pts.size() - 1 : 0);
        for (size_t j = 0; j < pts.size(); ++j) {
            if (i == j) continue;
            sig[i].push_back((pts[i] - pts[j]).norm());
        }
        std::sort(sig[i].begin(), sig[i].end());
    }
    return sig;
}

std::string permutationKey(const std::vector<int>& perm) {
    std::string key;
    key.reserve(perm.size() * 3);
    for (size_t i = 0; i < perm.size(); ++i) {
        if (i) key.push_back(',');
        key += std::to_string(perm[i]);
    }
    return key;
}

std::string leafBoardName(std::string board_name) {
    const size_t slash = board_name.find_last_of('/');
    if (slash != std::string::npos) board_name = board_name.substr(slash + 1);
    std::transform(board_name.begin(), board_name.end(), board_name.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return board_name;
}

std::vector<std::string> splitBoardNameTokens(const std::string& board_name) {
    std::vector<std::string> tokens;
    std::string token;
    for (char ch : leafBoardName(board_name)) {
        if (ch == '_') {
            if (!token.empty()) tokens.push_back(token);
            token.clear();
        } else {
            token.push_back(ch);
        }
    }
    if (!token.empty()) tokens.push_back(token);
    return tokens;
}

PointCloud buildBodyPointsByHoleId(const std::vector<HoleConfig>& holes,
                                   const std::vector<int>& hole_ids) {
    PointCloud body_pts;
    body_pts.reserve(hole_ids.size());
    for (int hole_id : hole_ids) {
        const auto hole_it = std::find_if(holes.begin(), holes.end(),
                                          [hole_id](const HoleConfig& hole) { return hole.id == hole_id; });
        if (hole_it == holes.end()) return PointCloud();
        body_pts.emplace_back(hole_it->center_body.cast<float>(), 1.0f);
    }
    return body_pts;
}

/**
 * @brief 按 hole id 升序构造匹配模板点。
 * @param holes 当前标定板孔位配置。
 * @param model_pts 输出：模板点（board 坐标系）。
 * @param model_ids 输出：与模板点一一对应的 hole id。
 * @return 构造成功返回 true。
 */
bool buildModelByHoleId(const std::vector<HoleConfig>& holes,
                        PointCloud& model_pts,
                        std::vector<int>& model_ids) {
    const int n = static_cast<int>(holes.size());
    // 这里只构建单板匹配模板，两孔可见也能提供稳定的 ID 约束；
    // 三点以上的刚体外参约束留给最终跨板配准阶段处理。
    if (n < constants::kMinCentersForPoseInitialization) return false;
    std::vector<int> hole_order(n);
    std::iota(hole_order.begin(), hole_order.end(), 0);
    std::sort(hole_order.begin(), hole_order.end(), [&](int a, int b) {
        return holes[a].id < holes[b].id;
    });

    model_pts.clear();
    model_ids.clear();
    model_pts.reserve(n);
    model_ids.reserve(n);
    for (int idx : hole_order) {
        model_pts.emplace_back(static_cast<float>(holes[idx].center_board.x()),
                               static_cast<float>(holes[idx].center_board.y()),
                               static_cast<float>(holes[idx].center_board.z()));
        model_ids.push_back(holes[idx].id);
    }
    return true;
}

bool passesVerticalHoleIdGate(const PointCloud& lidar_pts,
                              const std::vector<int>& hole_ids) {
    if (lidar_pts.size() != hole_ids.size() || hole_ids.size() < 2) return false;

    const auto minmax_id = std::minmax_element(hole_ids.begin(), hole_ids.end());
    if (minmax_id.first == hole_ids.end() || minmax_id.second == hole_ids.end()) return false;

    const size_t top_index = static_cast<size_t>(std::distance(hole_ids.begin(), minmax_id.first));
    const size_t bottom_index = static_cast<size_t>(std::distance(hole_ids.begin(), minmax_id.second));
    if (top_index >= lidar_pts.size() || bottom_index >= lidar_pts.size()) return false;

    return lidar_pts[top_index].z() > lidar_pts[bottom_index].z();
}

bool passesLidarHorizontalBoardOrderGate(const PointCloud& lidar_pts,
                                         const PointCloud& board_pts,
                                         const Eigen::Vector3f& board_x_direction_lidar) {
    if (lidar_pts.size() != board_pts.size()) return false;

    const float direction_norm = board_x_direction_lidar.norm();
    if (direction_norm <= std::numeric_limits<float>::epsilon()) return false;

    const Eigen::Vector3f direction = board_x_direction_lidar / direction_norm;
    const float tolerance = static_cast<float>(constants::kGeometryTolerance);
    bool has_comparable_pair = false;
    for (size_t i = 0; i < board_pts.size(); ++i) {
        for (size_t j = i + 1; j < board_pts.size(); ++j) {
            const float board_dx = board_pts[j].x() - board_pts[i].x();
            if (std::abs(board_dx) <= tolerance) continue;

            has_comparable_pair = true;
            const float lidar_projection = (lidar_pts[j] - lidar_pts[i]).dot(direction);
            if (board_dx > 0.0f && lidar_projection < -tolerance) return false;
            if (board_dx < 0.0f && lidar_projection > tolerance) return false;
        }
    }
    return has_comparable_pair || !board_pts.empty();
}

bool isMinRequiredValid(int min_required_holes, int hole_n) {
    // 单板候选匹配只负责恢复 hole-id 对应关系，允许两孔可见；
    // 最终外参求解仍在 registerCorrespondences() 前按 3 对点独立校验。
    return hole_n >= constants::kMinCentersForPoseInitialization &&
           min_required_holes >= constants::kMinCentersForPoseInitialization &&
           min_required_holes <= hole_n;
}

bool evaluateBoardCandidate(const PointCloud& detected,
                            const PointCloud& model_pts,
                            const std::vector<int>& model_ids,
                            const std::vector<std::vector<float>>& cost,
                            const std::vector<int>& model_to_det,
                            bool is_direct,
                            const SingleBoardCandidateSelectionOptions& options,
                            BoardCandidate& out) {
    const int n = static_cast<int>(model_to_det.size());
    if (n <= 0 || static_cast<int>(detected.size()) != n || static_cast<int>(model_pts.size()) != n) return false;

    out.model_to_det = model_to_det;
    out.lidar_pts.clear();
    out.board_pts.clear();
    out.hole_ids.clear();
    out.lidar_pts.reserve(n);
    out.board_pts.reserve(n);
    out.hole_ids.reserve(n);
    out.signature_cost = 0.0f;
    out.is_direct = is_direct;

    for (int j = 0; j < n; ++j) {
        const int det_idx = model_to_det[j];
        if (det_idx < 0 || det_idx >= n) return false;
        out.lidar_pts.push_back(detected[det_idx]);
        out.board_pts.push_back(model_pts[j]);
        out.hole_ids.push_back(model_ids[j]);
        out.signature_cost += cost[det_idx][j];
    }

    if (!passesVerticalHoleIdGate(out.lidar_pts, out.hole_ids)) return false;
    if (options.enable_lidar_horizontal_order_gate &&
        !passesLidarHorizontalBoardOrderGate(out.lidar_pts, out.board_pts,
                                             options.board_x_direction_lidar)) {
        return false;
    }

    Eigen::Matrix4f T;
    if (!estimateTransformation(out.lidar_pts, out.board_pts, T)) return false;
    out.T_lidar_to_board = T;
    out.board_rmse = computeRMSE(out.lidar_pts, out.board_pts, T);
    return std::isfinite(out.board_rmse);
}

/**
 * @brief 在“检测顺序已稳定对应 hole id”时直接构造顺序候选。
 * @param detected 检测到的圆心集合。
 * @param holes 标定板孔位真值配置。
 * @param T_board_to_body 标定板坐标系到车身坐标系的参考刚体变换。
 * @param out 输出直接顺序候选。
 * @return 若顺序候选构造成功则返回 true。
 */
bool buildDirectBoardCandidate(const PointCloud& detected,
                               const std::vector<HoleConfig>& holes,
                               const SingleBoardCandidateSelectionOptions& options,
                               BoardCandidate& out) {
    PointCloud model_pts;
    std::vector<int> model_ids;
    if (!buildModelByHoleId(holes, model_pts, model_ids)) return false;
    if (detected.size() != model_pts.size()) return false;

    const int n = static_cast<int>(detected.size());
    std::vector<std::vector<float>> cost(n, std::vector<float>(n, 0.0f));
    std::vector<int> direct(n);
    std::iota(direct.begin(), direct.end(), 0);
    return evaluateBoardCandidate(detected, model_pts, model_ids, cost, direct, true, options, out);
}

/**
 * @brief 将候选追加到列表中，并按排列去重。
 * @param candidate 待追加的候选。
 * @param candidates 候选列表。
 */
void appendCandidateIfUnique(const BoardCandidate& candidate,
                             std::vector<BoardCandidate>& candidates) {
    const std::string candidate_key = permutationKey(candidate.model_to_det);
    for (auto& existing : candidates) {
        if (permutationKey(existing.model_to_det) != candidate_key) continue;

        // 为什么重复排列时仍可能替换：
        // 直出顺序候选会额外携带 is_direct 标记，保留它有助于日志与同分时排序。
        if (candidateLess(candidate, existing)) {
            existing = candidate;
        } else if (!existing.is_direct && candidate.is_direct) {
            existing.is_direct = true;
        }
        return;
    }

    candidates.push_back(candidate);
}

bool nextCombination(std::vector<int>& comb, int n) {
    const int k = static_cast<int>(comb.size());
    if (k <= 0 || k > n) return false;
    for (int i = k - 1; i >= 0; --i) {
        if (comb[i] < n - (k - i)) {
            ++comb[i];
            for (int j = i + 1; j < k; ++j) {
                comb[j] = comb[j - 1] + 1;
            }
            return true;
        }
    }
    return false;
}

bool generateCandidatesForModelSet(const PointCloud& detected,
                                   const PointCloud& model_pts,
                                   const std::vector<int>& model_ids,
                                   std::vector<BoardCandidate>& candidates,
                                   const SingleBoardCandidateSelectionOptions& options) {
    candidates.clear();
    const int n = static_cast<int>(detected.size());
    if (n < constants::kMinCentersForPoseInitialization ||
        static_cast<int>(model_pts.size()) != n ||
        static_cast<int>(model_ids.size()) != n) {
        return false;
    }

    // P0: 预计算成对距离矩阵（刚体变换严格保距，用于快速淘汰不合理排列）
    std::vector<std::vector<float>> model_pair_dist(n, std::vector<float>(n, 0.0f));
    std::vector<std::vector<float>> det_pair_dist(n, std::vector<float>(n, 0.0f));
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            const float dm = (model_pts[i] - model_pts[j]).norm();
            model_pair_dist[i][j] = dm;
            model_pair_dist[j][i] = dm;
            const float dd = (detected[i] - detected[j]).norm();
            det_pair_dist[i][j] = dd;
            det_pair_dist[j][i] = dd;
        }
    }
    // 容差：两端点各有 LiDAR 噪声，距离误差 ≤ 2×单点误差，取 3×kGeometryTolerance 留余量
    const float kIsometryTol = static_cast<float>(constants::kGeometryTolerance) * 3.0f;

    const std::vector<std::vector<float>> sig_det = buildDistanceSignature(detected);
    const std::vector<std::vector<float>> sig_model = buildDistanceSignature(model_pts);

    std::vector<std::vector<float>> cost(n, std::vector<float>(n, 0.0f));
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            float c = 0.0f;
            for (int k = 0; k < n - 1; ++k) {
                const float d = sig_det[i][k] - sig_model[j][k];
                c += d * d;
            }
            cost[i][j] = std::sqrt(c / static_cast<float>(std::max(1, n - 1)));
        }
    }

    std::set<std::string> seen;
    int isometry_rejects = 0;
    auto try_add = [&](const std::vector<int>& model_to_det, bool is_direct) {
        const std::string key = permutationKey(model_to_det);
        if (!seen.insert(key).second) return;

        // P0: 保距检查 — 刚体变换严格保距，距离差异过大的排列直接淘汰。
        if (options.enable_isometry_prune) {
            for (int j1 = 0; j1 < n; ++j1) {
                const int d1 = model_to_det[j1];
                if (d1 < 0 || d1 >= n) return;
                for (int j2 = j1 + 1; j2 < n; ++j2) {
                    const int d2 = model_to_det[j2];
                    if (d2 < 0 || d2 >= n) return;
                    if (std::abs(model_pair_dist[j1][j2] - det_pair_dist[d1][d2]) > kIsometryTol) {
                        ++isometry_rejects;
                        return;
                    }
                }
            }
        }

        BoardCandidate c;
        if (evaluateBoardCandidate(detected, model_pts, model_ids, cost, model_to_det, is_direct, options, c)) {
            candidates.push_back(std::move(c));
        }
    };

    std::vector<int> direct(n);
    std::iota(direct.begin(), direct.end(), 0);
    try_add(direct, true);

    // P1: 基于签名代价的贪心匹配，作为快速初始解
    {
        std::vector<int> greedy_m2d(n, -1);
        std::vector<bool> used(n, false);
        bool greedy_valid = true;
        for (int j = 0; j < n; ++j) {
            float best_c = std::numeric_limits<float>::max();
            int best_i = -1;
            for (int i = 0; i < n; ++i) {
                if (!used[i] && cost[i][j] < best_c) {
                    best_c = cost[i][j];
                    best_i = i;
                }
            }
            if (best_i < 0) { greedy_valid = false; break; }
            greedy_m2d[j] = best_i;
            used[best_i] = true;
        }
        if (greedy_valid) {
            try_add(greedy_m2d, greedy_m2d == direct);
        }

        // 这里不再做 Quick accept。
        // 原因：对称板在局部 RMSE 很小的情况下，仍然可能存在 180 度翻转或镜像歧义；
        // 若提前返回，会让后续单板/多板一致性匹配完全看不到这些备选排列。
    }

    if (n <= 8) {
        std::vector<int> perm = direct;
        do {
            try_add(perm, perm == direct);
        } while (std::next_permutation(perm.begin(), perm.end()));
    } else {
        if (n > 15) return !candidates.empty();
        const int full_mask = (1 << n) - 1;
        struct AssignmentState {
            int mask = 0;
            float total_cost = 0.0f;
            std::vector<int> det_to_model;
        };

        const size_t beam_width = (n <= 11) ? 4096U : 2048U;
        std::vector<AssignmentState> beam;
        beam.push_back(AssignmentState());
        for (int det_idx = 0; det_idx < n; ++det_idx) {
            std::vector<AssignmentState> next;
            next.reserve(std::min<size_t>(beam.size() * static_cast<size_t>(n - det_idx),
                                          beam_width * static_cast<size_t>(n - det_idx)));
            for (const auto& state : beam) {
                for (int model_idx = 0; model_idx < n; ++model_idx) {
                    if (state.mask & (1 << model_idx)) continue;

                    AssignmentState expanded;
                    expanded.mask = state.mask | (1 << model_idx);
                    expanded.total_cost = state.total_cost + cost[det_idx][model_idx];
                    expanded.det_to_model = state.det_to_model;
                    expanded.det_to_model.push_back(model_idx);
                    next.push_back(std::move(expanded));
                }
            }

            std::sort(next.begin(), next.end(), [](const AssignmentState& a, const AssignmentState& b) {
                if (std::abs(a.total_cost - b.total_cost) > 1e-9f) return a.total_cost < b.total_cost;
                return a.det_to_model < b.det_to_model;
            });
            if (next.size() > beam_width) next.resize(beam_width);
            beam = std::move(next);
        }

        int beam_final_states = 0;
        for (const auto& state : beam) {
            if (state.mask != full_mask || static_cast<int>(state.det_to_model.size()) != n) continue;

            std::vector<int> model_to_det(n, -1);
            bool valid = true;
            for (int det_idx = 0; det_idx < n; ++det_idx) {
                const int model_idx = state.det_to_model[det_idx];
                if (model_idx < 0 || model_idx >= n || model_to_det[model_idx] >= 0) {
                    valid = false;
                    break;
                }
                model_to_det[model_idx] = det_idx;
            }
            if (!valid) continue;

            ++beam_final_states;
            try_add(model_to_det, model_to_det == direct);
        }

        LOG_DEBUG() << "matcher=single_board stage=assignment_beam status=ok"
                    << " detected=" << n
                    << " beam_width=" << beam_width
                    << " final_states=" << beam_final_states
                    << " survived=" << candidates.size();
    }

    if (candidates.empty()) return false;

    if (isometry_rejects > 0) {
        LOG_DEBUG() << "matcher=single_board stage=candidate_filter status=ok"
                    << " detected=" << n
                    << " isometry_rejects=" << isometry_rejects
                    << " survived=" << candidates.size();
    }

    std::sort(candidates.begin(), candidates.end(), candidateLess);

    const int kMaxCandidates = (n <= 5) ? 64 : 128;
    if (static_cast<int>(candidates.size()) > kMaxCandidates) candidates.resize(kMaxCandidates);
    return true;
}

bool generateBoardCandidates(const PointCloud& detected,
                             const std::vector<HoleConfig>& holes,
                             int min_required_holes,
                             std::vector<BoardCandidate>& candidates,
                             const SingleBoardCandidateSelectionOptions& options) {
    candidates.clear();
    const int det_n = static_cast<int>(detected.size());
    const int hole_n = static_cast<int>(holes.size());
    if (!isMinRequiredValid(min_required_holes, hole_n)) return false;
    // 为什么在匹配层再次校验最少数量：避免调用方绕过 detector 直接传入不足点数，
    // 让子集枚举白跑一遍，甚至产生“数量不够但几何偶然成立”的误导日志。
    if (det_n < min_required_holes || det_n > hole_n) return false;

    PointCloud model_pts;
    std::vector<int> model_ids;
    if (!buildModelByHoleId(holes, model_pts, model_ids)) return false;

    if (det_n == hole_n) {
        return generateCandidatesForModelSet(detected, model_pts, model_ids, candidates, options);
    }

    std::vector<int> comb(det_n);
    std::iota(comb.begin(), comb.end(), 0);

    // P1: 预计算检测点的排序成对距离，用于子集距离剪枝
    const int num_pairs = det_n * (det_n - 1) / 2;
    std::vector<float> det_sorted_dists;
    det_sorted_dists.reserve(num_pairs);
    for (int i = 0; i < det_n; ++i)
        for (int j = i + 1; j < det_n; ++j)
            det_sorted_dists.push_back((detected[i] - detected[j]).norm());
    std::sort(det_sorted_dists.begin(), det_sorted_dists.end());
    const float kSubsetDistTol = static_cast<float>(constants::kGeometryTolerance) * 3.0f;

    constexpr int kMaxSubsetCount = 2048;
    int subset_count = 0;
    int subset_pruned = 0;
    do {
        if (++subset_count > kMaxSubsetCount) break;

        // P1: 子集距离剪枝 — 比较排序后的距离多重集是否与检测点兼容。
        if (options.enable_subset_distance_prune) {
            std::vector<float> model_sorted_dists;
            model_sorted_dists.reserve(num_pairs);
            for (int a = 0; a < det_n; ++a)
                for (int b = a + 1; b < det_n; ++b)
                    model_sorted_dists.push_back(
                        (model_pts[comb[a]] - model_pts[comb[b]]).norm());
            std::sort(model_sorted_dists.begin(), model_sorted_dists.end());
            bool compatible = true;
            for (int k = 0; k < num_pairs; ++k) {
                if (std::abs(det_sorted_dists[k] - model_sorted_dists[k]) > kSubsetDistTol) {
                    compatible = false;
                    break;
                }
            }
            if (!compatible) {
                ++subset_pruned;
                continue;
            }
        }

        PointCloud sub_model_pts;
        std::vector<int> sub_model_ids;
        sub_model_pts.reserve(det_n);
        sub_model_ids.reserve(det_n);
        for (int idx : comb) {
            sub_model_pts.push_back(model_pts[idx]);
            sub_model_ids.push_back(model_ids[idx]);
        }

        std::vector<BoardCandidate> subset_candidates;
        if (generateCandidatesForModelSet(detected, sub_model_pts, sub_model_ids, subset_candidates,
                                          options)) {
            for (auto& c : subset_candidates) {
                candidates.push_back(std::move(c));
            }
        }
    } while (nextCombination(comb, hole_n));

    if (subset_pruned > 0) {
        LOG_DEBUG() << "matcher=single_board stage=subset_prune status=ok"
                    << " pruned=" << subset_pruned
                    << " total=" << (subset_count - 1)
                    << " reason=distance_multiset_check";
    }

    if (candidates.empty()) return false;

    std::sort(candidates.begin(), candidates.end(), candidateLess);

    const int kMaxMergedCandidates = (det_n <= 5) ? 256 : 512;
    if (static_cast<int>(candidates.size()) > kMaxMergedCandidates) {
        candidates.resize(kMaxMergedCandidates);
    }
    return true;
}

void emitCandidateToHoleMatch(const BoardCandidate& candidate,
                              SingleBoardHoleMatch& match) {
    match.valid = true;
    match.matched_lidar = candidate.lidar_pts;
    match.matched_hole_ids = candidate.hole_ids;
    match.model_to_det = candidate.model_to_det;
    match.T_lidar_to_board = candidate.T_lidar_to_board;
    match.signature_cost = candidate.signature_cost;
    match.board_rmse = candidate.board_rmse;
    match.is_direct = candidate.is_direct;
}

}  // namespace

bool resolveBoardXDirectionInLidarFrame(const std::string& board_name,
                                        Eigen::Vector3f& direction) {
    direction = Eigen::Vector3f::Zero();
    for (const auto& token : splitBoardNameTokens(board_name)) {
        if (token == "front") {
            direction = Eigen::Vector3f(0.0f, -1.0f, 0.0f);
            return true;
        }
        if (token == "rear" || token == "back") {
            direction = Eigen::Vector3f(0.0f, 1.0f, 0.0f);
            return true;
        }
        if (token == "left") {
            direction = Eigen::Vector3f(1.0f, 0.0f, 0.0f);
            return true;
        }
        if (token == "right") {
            direction = Eigen::Vector3f(-1.0f, 0.0f, 0.0f);
            return true;
        }
    }
    return false;
}

bool selectBestBoardHoleMatch(const PointCloud& detected,
                              const std::vector<HoleConfig>& holes,
                              int min_required_holes,
                              SingleBoardHoleMatch& best_match,
                              const SingleBoardCandidateSelectionOptions& options) {
    best_match = SingleBoardHoleMatch();

    if (options.require_equal_hole_count && detected.size() != holes.size()) {
        LOG_WARN() << "matcher=single_board stage=candidate_generation status=failed"
                   << " reason=detected_hole_count_mismatch"
                   << " detected=" << detected.size()
                   << " holes=" << holes.size();
        return false;
    }

    BoardCandidate direct_candidate;
    const bool has_direct_candidate =
        options.prefer_direct_order &&
        detected.size() == holes.size() &&
        buildDirectBoardCandidate(detected, holes, options, direct_candidate) &&
        (!options.enforce_final_rmse_gate || direct_candidate.board_rmse <= constants::kGeometryTolerance);
    if (has_direct_candidate) {
        LOG_DEBUG() << "matcher=single_board stage=candidate_generation status=ok"
                    << " reason=direct_order_candidate_prepared"
                    << " rmse_m=" << direct_candidate.board_rmse
                    << " map=" << formatDetToHoleMapping(direct_candidate);
    }

    const bool force_direct_candidate =
        has_direct_candidate &&
        detected.size() == holes.size();
    if (force_direct_candidate) {
        LOG_DEBUG() << "matcher=single_board stage=candidate_selection status=ok"
                    << " reason=force_direct_order_candidate"
                    << " rmse_m=" << direct_candidate.board_rmse
                    << " map=" << formatDetToHoleMapping(direct_candidate);
        emitCandidateToHoleMatch(direct_candidate, best_match);
        return true;
    }

    std::vector<BoardCandidate> candidates;
    const bool generated =
        generateBoardCandidates(detected, holes, min_required_holes, candidates, options);
    if (!generated && !has_direct_candidate) {
        LOG_WARN() << "matcher=single_board stage=candidate_generation status=failed"
                   << " reason=generation_failed"
                   << " detected=" << detected.size()
                   << " required=" << min_required_holes
                   << " holes=" << holes.size();
        return false;
    }

    if (has_direct_candidate) {
        appendCandidateIfUnique(direct_candidate, candidates);
    }
    std::sort(candidates.begin(), candidates.end(), candidateLess);
    if (candidates.empty()) {
        LOG_WARN() << "matcher=single_board stage=candidate_generation status=failed"
                   << " reason=empty_candidate_set";
        return false;
    }

    LOG_DEBUG() << "matcher=single_board stage=candidate_generation status=ok"
                << " candidate_count=" << candidates.size()
                << " detected=" << detected.size()
                << " required=" << min_required_holes
                << " holes=" << holes.size();
    const size_t preview_count = std::min<size_t>(3, candidates.size());
    for (size_t i = 0; i < preview_count; ++i) {
        const auto& c = candidates[i];
        LOG_DEBUG() << "matcher=single_board stage=candidate_generation status=ok"
                    << " candidate_index=" << i
                    << " direct=" << c.is_direct
                    << " rmse_m=" << c.board_rmse
                    << " signature=" << c.signature_cost
                    << " map=" << formatDetToHoleMapping(c);
    }

    const BoardCandidate* chosen = nullptr;
    if (options.enforce_final_rmse_gate) {
        for (const auto& c : candidates) {
            if (c.board_rmse <= constants::kGeometryTolerance) {
                chosen = &c;
                break;
            }
        }
    } else {
        chosen = &candidates.front();
    }

    if (!chosen) {
        LOG_WARN() << "matcher=single_board stage=candidate_selection status=failed"
                   << " reason=no_candidate_under_tolerance"
                   << " tolerance_m=" << constants::kGeometryTolerance
                   << " best_rmse_m=" << candidates.front().board_rmse
                   << " best_signature=" << candidates.front().signature_cost;
        LOG_DEBUG() << "matcher=single_board stage=diagnostic status=skip"
                    << " reason=best_candidate_rejected"
                    << " map=" << formatDetToHoleMapping(candidates.front());
        return false;
    }

    Eigen::Matrix4f T;
    if (estimateTransformation(chosen->lidar_pts, chosen->board_pts, T)) {
        const ResidualStats stats = computeResidualStats(chosen->lidar_pts, chosen->board_pts, T);
        LOG_DEBUG() << "matcher=single_board stage=candidate_selection status=ok"
                    << " direct=" << chosen->is_direct
                    << " rmse_m=" << stats.rmse
                    << " signature=" << chosen->signature_cost
                    << " map=" << formatDetToHoleMapping(*chosen);
        if (stats.max_index >= 0 &&
            stats.max_index < static_cast<int>(chosen->hole_ids.size()) &&
            stats.max_index < static_cast<int>(chosen->lidar_pts.size()) &&
            stats.max_index < static_cast<int>(chosen->board_pts.size()) &&
            stats.max_index < static_cast<int>(chosen->model_to_det.size())) {
            const int idx = stats.max_index;
            LOG_DEBUG() << "matcher=single_board stage=diagnostic status=ok"
                        << " det_index=" << chosen->model_to_det[idx]
                        << " hole_id=" << chosen->hole_ids[idx]
                        << " residual_m=" << stats.max_error
                        << " lidar=" << formatPoint(chosen->lidar_pts[idx])
                        << " board=" << formatPoint(chosen->board_pts[idx]);
        }
    }

    emitCandidateToHoleMatch(*chosen, best_match);
    return true;
}

bool selectBestBoardCandidate(const PointCloud& detected,
                              const std::vector<HoleConfig>& holes,
                              int min_required_holes,
                              const Eigen::Matrix4f& T_board_to_body,
                              SingleBoardCandidateMatch& best_match,
                              const SingleBoardCandidateSelectionOptions& options) {
    SingleBoardHoleMatch hole_match;
    if (!selectBestBoardHoleMatch(detected, holes, min_required_holes,
                                  hole_match, options)) {
        best_match = SingleBoardCandidateMatch();
        return false;
    }

    best_match = SingleBoardCandidateMatch();
    best_match.valid = hole_match.valid;
    best_match.matched_lidar = hole_match.matched_lidar;
    best_match.matched_hole_ids = hole_match.matched_hole_ids;
    best_match.model_to_det = hole_match.model_to_det;
    best_match.T_lidar_to_body = T_board_to_body * hole_match.T_lidar_to_board;
    best_match.signature_cost = hole_match.signature_cost;
    best_match.board_rmse = hole_match.board_rmse;
    best_match.is_direct = hole_match.is_direct;

    best_match.matched_body = buildBodyPointsByHoleId(holes, best_match.matched_hole_ids);
    if (best_match.matched_body.size() != best_match.matched_hole_ids.size()) {
        best_match = SingleBoardCandidateMatch();
        return false;
    }
    return true;
}

bool matchDetectedCentersToPoints(const PointCloud& detected,
                                  const PointCloud& target_points,
                                  const std::vector<int>& target_ids,
                                  int min_required_points,
                                  bool prefer_direct_order,
                                  PointCloud& matched_source,
                                  PointCloud& matched_target,
                                  std::vector<int>* matched_target_ids) {
    matched_source.clear();
    matched_target.clear();
    if (matched_target_ids) matched_target_ids->clear();

    if (target_points.size() != target_ids.size()) return false;
    if (detected.size() < static_cast<size_t>(min_required_points)) return false;
    if (detected.size() != target_points.size()) return false;

    PointCloud reordered_target_points;
    reordered_target_points.reserve(target_points.size());
    std::vector<int> hole_order(target_ids.size());
    std::iota(hole_order.begin(), hole_order.end(), 0);
    std::sort(hole_order.begin(), hole_order.end(), [&](int a, int b) {
        return target_ids[a] < target_ids[b];
    });
    std::vector<int> ordered_target_ids;
    ordered_target_ids.reserve(target_ids.size());
    for (int idx : hole_order) {
        reordered_target_points.push_back(target_points[idx]);
        ordered_target_ids.push_back(target_ids[idx]);
    }

    std::vector<HoleConfig> synthetic_holes;
    synthetic_holes.reserve(reordered_target_points.size());
    for (size_t i = 0; i < reordered_target_points.size(); ++i) {
        HoleConfig hole;
        hole.id = ordered_target_ids[i];
        hole.center_board = reordered_target_points[i].cast<double>();
        synthetic_holes.push_back(hole);
    }

    SingleBoardHoleMatch best_match;
    SingleBoardCandidateSelectionOptions options;
    options.prefer_direct_order = prefer_direct_order;
    options.require_equal_hole_count = true;
    options.enforce_final_rmse_gate = true;
    options.enable_isometry_prune = true;
    options.enable_subset_distance_prune = true;
    if (!selectBestBoardHoleMatch(detected, synthetic_holes, min_required_points,
                                  best_match, options)) {
        return false;
    }

    matched_source = best_match.matched_lidar;
    matched_target.clear();
    matched_target.reserve(best_match.matched_hole_ids.size());
    for (int hole_id : best_match.matched_hole_ids) {
        auto id_it = std::find(ordered_target_ids.begin(), ordered_target_ids.end(), hole_id);
        if (id_it == ordered_target_ids.end()) return false;
        const size_t idx = static_cast<size_t>(std::distance(ordered_target_ids.begin(), id_it));
        if (idx >= reordered_target_points.size()) return false;
        matched_target.push_back(reordered_target_points[idx]);
    }
    if (matched_target_ids) *matched_target_ids = best_match.matched_hole_ids;
    return true;
}

bool matchDetectedCentersToHoles(const PointCloud& detected,
                                 const std::vector<HoleConfig>& holes,
                                 int min_required_holes,
                                 bool prefer_direct_order,
                                 const Eigen::Matrix4f&,
                                 PointCloud& matched_lidar,
                                 PointCloud& matched_body,
                                 std::vector<int>* matched_hole_ids) {
    PointCloud body_target_points;
    std::vector<int> target_ids;
    body_target_points.reserve(holes.size());
    target_ids.reserve(holes.size());
    for (const auto& hole : holes) {
        body_target_points.emplace_back(hole.center_body.cast<float>(), 1.0f);
        target_ids.push_back(hole.id);
    }
    return matchDetectedCentersToPoints(detected,
                                        body_target_points,
                                        target_ids,
                                        min_required_holes,
                                        prefer_direct_order,
                                        matched_lidar,
                                        matched_body,
                                        matched_hole_ids);
}

std::vector<SensorObservation> buildLidarObservations(const std::string& lidar_name,
                                                      const std::vector<MatchedCenterRecord>& matched_records) {
    std::vector<SensorObservation> observations;
    observations.reserve(matched_records.size());
    for (const auto& record : matched_records) {
        observations.push_back(makeSensorObservation(lidar_name,
                                                     SensorKind::LIDAR,
                                                     record.board_name,
                                                     record.hole_id,
                                                     record.lidar));
    }
    return observations;
}

std::vector<SensorObservation> buildBodyReferenceObservations(const std::vector<MatchedCenterRecord>& matched_records) {
    std::vector<SensorObservation> observations;
    observations.reserve(matched_records.size());
    for (const auto& record : matched_records) {
        observations.push_back(makeSensorObservation("body",
                                                     SensorKind::BODY_REFERENCE,
                                                     record.board_name,
                                                     record.hole_id,
                                                     record.body));
    }
    return observations;
}

std::vector<SensorObservation> buildCameraObservations(const std::string& camera_name,
                                                       const std::vector<SensorCenterRecord>& center_records) {
    std::vector<SensorObservation> observations;
    observations.reserve(center_records.size());
    for (const auto& record : center_records) {
        const Eigen::Vector2f* pixel = record.has_pixel ? &record.pixel : nullptr;
        observations.push_back(makeSensorObservation(camera_name,
                                                     SensorKind::CAMERA,
                                                     record.board_name,
                                                     record.hole_id,
                                                     record.point,
                                                     pixel));
    }
    return observations;
}

bool buildCorrespondences(const std::vector<SensorObservation>& source_observations,
                          const std::vector<SensorObservation>& target_observations,
                          PointCorrespondenceSet& correspondences,
                          const std::set<std::string>* allowed_board_keys) {
    correspondences.clear();

    std::map<ObservationKey, SensorObservation> target_lookup;
    for (const auto& target : target_observations) {
        if (allowed_board_keys != nullptr && allowed_board_keys->count(target.key.board_key) == 0) continue;
        target_lookup[target.key] = target;
    }

    for (const auto& source : source_observations) {
        if (allowed_board_keys != nullptr && allowed_board_keys->count(source.key.board_key) == 0) continue;
        const auto target_it = target_lookup.find(source.key);
        if (target_it == target_lookup.end()) {
            ++correspondences.missing_pairs;
            continue;
        }

        PointCorrespondence pair;
        pair.key = source.key;
        pair.source_point = source.point;
        pair.target_point = target_it->second.point;
        pair.target_pixel = target_it->second.pixel;
        pair.has_target_pixel = target_it->second.has_pixel;
        correspondences.pairs.push_back(pair);
        correspondences.used_boards.insert(source.key.board_key);
    }

    correspondences.matched_pairs = correspondences.pairs.size();
    return !correspondences.pairs.empty();
}

bool registerCorrespondences(const PointCorrespondenceSet& correspondences,
                             RegistrationResult& result) {
    result = RegistrationResult{};
    result.matched_pairs = correspondences.pairs.size();
    result.used_boards = correspondences.used_boards;
    if (correspondences.pairs.size() < static_cast<size_t>(constants::kMinCentersForCalibration)) {
        return false;
    }

    std::vector<Eigen::Vector3f> source_points;
    std::vector<Eigen::Vector3f> target_points;
    source_points.reserve(correspondences.pairs.size());
    target_points.reserve(correspondences.pairs.size());
    for (const auto& pair : correspondences.pairs) {
        source_points.push_back(pair.source_point);
        target_points.push_back(pair.target_point);
    }

    const PointCloud source_cloud = toPointCloud(source_points);
    const PointCloud target_cloud = toPointCloud(target_points);
    if (!estimateTransformation(source_cloud, target_cloud, result.transform)) {
        return false;
    }

    result.rmse_m = computeRMSE(source_cloud, target_cloud, result.transform);
    const ResidualStats stats = computeResidualStats(source_cloud, target_cloud, result.transform);
    result.per_pair_errors_m.reserve(correspondences.pairs.size());
    for (const auto& pair : correspondences.pairs) {
        const Eigen::Vector4f p(pair.source_point.x(), pair.source_point.y(), pair.source_point.z(), 1.0f);
        const Eigen::Vector4f p_trans = result.transform * p;
        result.per_pair_errors_m.push_back((p_trans.head<3>() - pair.target_point).norm());
    }
    result.success = std::isfinite(result.rmse_m) && std::isfinite(stats.rmse);
    return result.success;
}

bool estimateTransformation(const PointCloud& source, const PointCloud& target, Eigen::Matrix4f& transformation) {
    if (source.size() != target.size()) return false;

    // 使用 Umeyama 算法求解刚体变换 (SVD)
    // Source: LiDAR, Target: Camera
    // T * source = target

    int n = source.size();
    Eigen::Matrix3Xf src_mat(3, n);
    Eigen::Matrix3Xf tgt_mat(3, n);

    for(int i=0; i<n; ++i) {
        src_mat.col(i) = source[i];
        tgt_mat.col(i) = target[i];
    }

    transformation = Eigen::umeyama(src_mat, tgt_mat, false); // false = no scaling
    return true;
}

double computeRMSE(const PointCloud& source, const PointCloud& target, const Eigen::Matrix4f& T) {
    double err_sum = 0;
    for(size_t i=0; i<source.size(); ++i) {
        Eigen::Vector4f p(source[i].x(), source[i].y(), source[i].z(), 1.0f);
        Eigen::Vector4f p_trans = T * p;
        Eigen::Vector3f diff = p_trans.head<3>() - target[i];
        err_sum += diff.squaredNorm();
    }
    return std::sqrt(err_sum / source.size());
}
