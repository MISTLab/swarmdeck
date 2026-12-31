#pragma once

#include <cstddef>

namespace swarmdeck_mapping
{
/**
 * Bounded materialized point budget of a component map.
 *
 * Snapshot manifests may contain more historical raw returns than this
 * number. Native ingestion streams immutable chunks and deterministically
 * voxel-compacts component-frame returns before inserting MOLA keyframes.
 * Metric cells start at 5 cm and double up to 3.2 m when this budget fills.
 * Planner evidence is built independently from original returns at 20 cm:
 * this budget bounds its surface samples, never coarsens its safety grid.
 * Metadata/chunk declarations retain their own finite limits.
 */
inline constexpr std::size_t kMaxPointsPerMap = 4'000'000;
}  // namespace swarmdeck_mapping
