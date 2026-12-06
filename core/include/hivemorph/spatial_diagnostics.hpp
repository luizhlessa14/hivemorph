#ifndef HIVEMORPH_SPATIAL_DIAGNOSTICS_HPP
#define HIVEMORPH_SPATIAL_DIAGNOSTICS_HPP
#include "hivemorph/spectral_filter.hpp"
#include "hivemorph/rbf_field.hpp"
#include <array>
#include <cstddef>

namespace hivemorph {
struct SpatialResult {
    double dirichlet{};
    std::array<double,kMaxDrones> degree{}, divergence{}, gamma{};
};
// Graph diagnostics of an explicitly supplied mode and standardized innovation.
// Positions must be measured; this primitive does not perform classification or
// peer admission. Isolated vertices contribute zero Laplacian energy and have
// no divergence estimate (gamma is capped, not a Byzantine verdict).
bool spatial_diagnostics(std::size_t n, const Vec3d* positions, const double* mode,
                         const double* innovation, double length, double radius,
                         double min_degree, SpatialResult& out) noexcept;
// Same graph, but divergence uses a deterministic weighted neighbor median.
bool spatial_diagnostics_robust(std::size_t n, const Vec3d* positions, const double* mode,
                                const double* innovation, double length, double radius,
                                double min_degree, SpatialResult& out) noexcept;
}
#endif
