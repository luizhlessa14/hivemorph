#ifndef HIVEMORPH_RBF_FIELD_HPP
#define HIVEMORPH_RBF_FIELD_HPP

#include <array>
#include <cstddef>

namespace hivemorph {
constexpr std::size_t kMaxAnchors = 48;
constexpr std::size_t kMaxFieldNodes = 32;
using Vec3d = std::array<double, 3>;

struct RbfConfig {
    Vec3d sigma{0.02, 0.02, 0.02}; // residual acceleration noise, m/s²
    double length_space = 2.;      // m
    double length_time = 3.;       // s
    double signal_std = 1.;        // m/s²
    double jitter = 1e-8;          // (m/s²)²
    double max_age = 10.;          // s
    double max_distance = 20.;     // m
    // Explicit heuristic conversion from acceleration estimate to advection
    // velocity (seconds). This is not an identified wind-velocity model.
    double advection_scale_s = 0.;
};

struct RbfPrediction {
    Vec3d mean{}, variance{};
    std::size_t used{};
    std::array<std::size_t,3> used_axis{}, recent_validated_axis{};
};

struct RbfAnchorView {
    std::size_t owner{};
    Vec3d position{}, residual{};
    double timestamp{}, gamma{};
    std::array<bool,3> valid_axis{};
};

// Cholesky of the top-left n*n symmetric positive definite matrix.
using AnchorMatrix = std::array<std::array<double, kMaxAnchors>, kMaxAnchors>;
bool cholesky(const AnchorMatrix& matrix, std::size_t n, AnchorMatrix& lower) noexcept;

class RbfField {
public:
    explicit RbfField(RbfConfig config) noexcept : config_(config) {}
    bool valid() const noexcept;
    void reset() noexcept;
    // Insert candidate only after caller-side trust/physical checks.
    // owner is a stable index, not a Byzantine identity.
    bool add(std::size_t owner, const Vec3d& position, double timestamp,
             const Vec3d& residual, double gamma) noexcept;
    // Axis-invalid entries are absent observations, never numerical zero measurements.
    bool add_masked(std::size_t owner, const Vec3d& position, double timestamp,
                    const Vec3d& residual, double gamma, const std::array<bool,3>& valid_axis) noexcept;
    bool erase_owner_axis(std::size_t owner, std::size_t axis) noexcept;
    // Excludes all anchors from excluded_owner, including from advection estimate.
    bool predict(std::size_t excluded_owner, const Vec3d& position, double timestamp,
                 RbfPrediction& out) const noexcept;
    // Remove all anchors of a contradicted owner, preserving order.
    bool erase_owner(std::size_t owner) noexcept;
    std::size_t size() const noexcept { return count_; }
    // Read-only diagnostic copy, not a control input. Invalid axes are redacted.
    bool anchor(std::size_t index, RbfAnchorView& out) const noexcept;
private:
    struct Anchor { std::size_t owner{}; Vec3d position{}, residual{}; double t{}, gamma{}; std::array<bool,3> valid_axis{}; };
    RbfConfig config_;
    std::array<Anchor, kMaxAnchors> anchors_{};
    std::size_t count_{};
};
}
#endif
