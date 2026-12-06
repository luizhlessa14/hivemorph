#ifndef HIVEMORPH_SPECTRAL_FILTER_HPP
#define HIVEMORPH_SPECTRAL_FILTER_HPP

#include <array>
#include <cstddef>

namespace hivemorph {
constexpr std::size_t kMaxDrones = 32;
constexpr std::size_t kMaxWindow = 128;
using SpectralMatrix = std::array<std::array<double, kMaxDrones>, kMaxDrones>;

// Symmetric cyclic Jacobi; columns of vectors correspond to sorted values.
// False means invalid input or nonconvergence; all storage is bounded.
bool jacobi_symmetric(const SpectralMatrix& input, std::size_t n,
                      std::array<double, kMaxDrones>& values, SpectralMatrix& vectors) noexcept;

struct SpectralResult {
    std::array<double, 3> wind{}, largest{}, critical{}, ipr{}, effective{};
    std::array<double, kMaxDrones> local_fault{}, anomaly{}, quarantined{};
    std::size_t samples{};
};

// Optional full eigensystems, axis / mode / node. Signs and bases within
// degenerate eigenspaces are arbitrary.
struct SpectralModes {
    std::array<std::array<double, kMaxDrones>, 3> eigenvalues{};
    std::array<std::array<std::array<double, kMaxDrones>, kMaxDrones>, 3> modes{};
};

// Simulation/research only. Input must be synchronous, uniformly sampled,
// independent noise with a calibrated per-axis sigma; no mean removal.
class SpectralFilter {
public:
    SpectralFilter(std::size_t nodes, std::size_t window, const std::array<double, 3>& sigma,
                   double c_tw, double alpha_collective, double local_max, double kappa) noexcept;
    bool valid() const noexcept;
    void reset() noexcept;
    // Input layout [node][axis], no missing values. 0 warming, 1 ready, -1 invalid.
    int update(const double* values, std::size_t count, SpectralResult& result) noexcept;
    int update(const double* values, std::size_t count, SpectralResult& result,
               SpectralModes* modes) noexcept;
private:
    std::size_t n_, t_, cursor_{}, filled_{};
    std::array<double, 3> sigma_;
    double c_, alpha_, local_max_, kappa_;
    std::array<std::array<std::array<double, kMaxDrones>, kMaxWindow>, 3> data_{};
    std::array<double, kMaxDrones> anomaly_{};
};
}
#endif
