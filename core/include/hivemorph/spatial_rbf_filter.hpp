#ifndef HIVEMORPH_SPATIAL_RBF_FILTER_HPP
#define HIVEMORPH_SPATIAL_RBF_FILTER_HPP
#include "hivemorph/rbf_field.hpp"
#include "hivemorph/spectral_filter.hpp"
#include <array>
#include <cstddef>

namespace hivemorph {
constexpr std::size_t kMaxHybridWindow = 64;
enum class SpatialMode : unsigned char { bulk, smooth, localized, rough, unsupported };
struct HybridConfig {
    std::size_t nodes{}, window{};
    Vec3d sigma{.1,.1,.1};
    double c_tw=2., length=2., radius=4., min_degree=.01;
    double max_energy=.35, max_divergence=3., max_innovation=3.;
    RbfConfig field{};
    bool robust_divergence = false;
    bool mask_fault_z = false; // optional policy; legacy defaults unchanged
};
struct HybridResult {
    std::size_t samples{}, anchors{};
    SpectralResult spectral{};
    std::array<std::array<double,kMaxDrones>,3> eigenvalues{}, dirichlet{};
    std::array<std::array<SpatialMode,kMaxDrones>,3> regime{};
    std::array<Vec3d,kMaxDrones> prediction{}, variance{}, innovation{}, divergence{};
    std::array<double,kMaxDrones> degree{}, gamma{};
    std::array<bool,kMaxDrones> suspicious{}, pending_scout{}, local_fault{};
};
// Research-only; synchronous, identity-stable measured samples. Local-fault
// flags must be derived from measured mixer residuals, never simulation truth.
// This conservative gate is a heuristic, not Byzantine consensus or a guarantee.
class SpatialRbfFilter {
public:
    explicit SpatialRbfFilter(const HybridConfig& config) noexcept;
    bool valid() const noexcept;
    void reset() noexcept;
    // Returns -1 invalid/no effect, 0 warming, 1 ready. All candidate LODO
    // predictions precede any insertion from the current batch.
    int update(const Vec3d* positions, const Vec3d* residuals, const bool* fault,
               std::size_t count, double timestamp, HybridResult& out) noexcept;
    bool predict(std::size_t owner, const Vec3d& position, double timestamp,
                 RbfPrediction& out) const noexcept;
    std::size_t size() const noexcept { return field_.size(); }
    bool anchor(std::size_t index, RbfAnchorView& out) const noexcept { return field_.anchor(index,out); }
private:
    int apply(const Vec3d*, const Vec3d*, const bool*, std::size_t, double, HybridResult&) noexcept;
    HybridConfig config_;
    SpectralFilter spectral_;
    SpectralFilter z_spectral_; // Z columns are discarded/reset as a whole on missing Z
    RbfField field_;
    std::array<bool,kMaxDrones> scout_pending_{};
    std::array<unsigned char,kMaxDrones> risk_count_{};
    double last_time_{};
    bool has_time_{};
};
}
#endif
