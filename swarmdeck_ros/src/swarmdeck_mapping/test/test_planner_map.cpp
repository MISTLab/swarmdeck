#include <swarmdeck_mapping/planner_map.hpp>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <map>
#include <set>
#include <tuple>
#include <vector>
#include <unistd.h>

namespace
{
using swarmdeck_mapping::Matrix4;
using swarmdeck_mapping::NativePlannerGrid;
using swarmdeck_mapping::PlannerVoxel;
using swarmdeck_mapping::PointXYZ;
using swarmdeck_mapping::SubmapInput;

void require(const bool condition, const char* message)
{
  if (!condition) throw std::runtime_error(message);
}

Matrix4 pose(const double x = 0, const double y = 0, const double z = 0)
{
  return {1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1};
}

swarmdeck_mapping::SolutionVersion version(
    const std::uint64_t revision, const char digit)
{
  return {"component:test", 1, revision, std::string(64, digit)};
}

swarmdeck_mapping::SnapshotIdentity identity(const char digit)
{
  return {
      std::string(64, digit), std::string(64, digit), std::string(64, digit),
      std::string(64, digit), std::string(64, digit), "component_test"};
}

bool contains(const std::vector<PlannerVoxel>& values, const PlannerVoxel& value)
{
  return std::binary_search(values.begin(), values.end(), value);
}

// One capture of `points`. A qualified capture proves a single sensor origin
// applies to all of its first returns, which is what admits its rays as
// free-space and see-through evidence.
SubmapInput capture(
    const char* external_id, const std::vector<PointXYZ>& points,
    const std::uint64_t observed_at_ns, const bool qualified)
{
  std::vector<PointXYZ> origins;
  if (qualified) origins.push_back({0.01F, 0.01F, 0.01F});
  return {external_id, points, pose(), origins, observed_at_ns, qualified};
}

std::vector<PointXYZ> patch(
    const float center_x, const float z, const float center_y = 0.1F)
{
  std::vector<PointXYZ> result;
  for (const float dx : {-0.2F, 0.0F, 0.2F})
    for (const float dy : {-0.2F, 0.0F, 0.2F})
      result.push_back({center_x + dx, center_y + dy, z});
  return result;
}

std::vector<double> heightsAt(const NativePlannerGrid& grid, const std::int64_t x)
{
  std::vector<double> result;
  for (const auto& sample : grid.surfaces)
    if (sample.x == x) result.push_back(sample.z);
  std::sort(result.begin(), result.end());
  return result;
}

bool sameSurfaces(
    const std::vector<swarmdeck_mapping::PlannerSurfaceSample>& lhs,
    const std::vector<swarmdeck_mapping::PlannerSurfaceSample>& rhs)
{
  return lhs.size() == rhs.size() &&
         std::equal(
             lhs.begin(), lhs.end(), rhs.begin(),
             [](const auto& left, const auto& right) {
               return left.x == right.x && left.y == right.y && left.z == right.z;
             });
}

std::uint32_t readU32(const std::string& bytes, const std::size_t offset)
{
  std::uint32_t result = 0;
  for (std::size_t index = 0; index < 4; ++index)
    result |= static_cast<std::uint32_t>(
                  static_cast<unsigned char>(bytes.at(offset + index)))
              << (8 * index);
  return result;
}

// `count` qualified keyframes of 4,096 floor endpoints each (the capture's
// configured maximum), one every 0.5 m along x, as a driving robot stores
// them. 245 of these hold 1,003,520 points: the count that froze robot_0's
// product on benchbot (mission 1a8cc114, 2026-09-19).
std::vector<SubmapInput> keyframeSweep(const std::size_t count)
{
  std::vector<SubmapInput> result;
  result.reserve(count);
  for (std::size_t index = 0; index < count; ++index)
  {
    std::vector<PointXYZ> points;
    points.reserve(4096);
    for (int row = 0; row < 64; ++row)
      for (int column = 0; column < 64; ++column)
        points.push_back(
            {0.5F + 0.1F * static_cast<float>(column),
             -3.2F + 0.1F * static_cast<float>(row), 0.0F});
    SubmapInput submap{
        "sweep-" + std::to_string(index), std::move(points),
        pose(0.5 * static_cast<double>(index)), {{0.0F, 0.0F, 0.5F}},
        1'000'000'000ULL * (index + 1), true};
    result.push_back(std::move(submap));
  }
  return result;
}

bool throwsWith(
    const std::function<void()>& action, const std::string& detail, const bool invalid)
{
  try
  {
    action();
    return false;
  }
  catch (const std::invalid_argument& error)
  {
    return invalid && std::string(error.what()).find(detail) != std::string::npos;
  }
  catch (const std::runtime_error& error)
  {
    return !invalid && std::string(error.what()).find(detail) != std::string::npos;
  }
}

// A plain, untiled replica of the accumulator as it stood before its evidence
// was partitioned into copy-on-write tiles (2026-11-20): ordered maps instead
// of tiles, the same per-voxel endpoint, ray and snapshot rules, and the same
// budget checks at the same voxel. The tiled accumulator must reproduce it
// record for record.
struct ReferenceAccumulator
{
  struct Evidence
  {
    std::uint64_t newest{};
    double high{-std::numeric_limits<double>::infinity()};
    std::uint32_t clearing{};
    double low{std::numeric_limits<double>::infinity()};
  };
  struct Point
  {
    double x{}, y{}, z{};
  };
  swarmdeck_mapping::PlannerGridLimits limits;
  std::map<PlannerVoxel, Evidence> occupied;
  std::set<PlannerVoxel> free;
  std::size_t samples{}, source_points{}, steps{}, qualified{};
  std::uint64_t newest{};

  explicit ReferenceAccumulator(const swarmdeck_mapping::PlannerGridLimits& value)
      : limits(value) {}
  ReferenceAccumulator(const ReferenceAccumulator& other) = default;

  static Point point(const Matrix4& m, const PointXYZ& p)
  {
    return {m[0]*p.x + m[1]*p.y + m[2]*p.z + m[3],
            m[4]*p.x + m[5]*p.y + m[6]*p.z + m[7],
            m[8]*p.x + m[9]*p.y + m[10]*p.z + m[11]};
  }
  static std::int64_t cell(const double value, const double resolution)
  {
    return static_cast<std::int64_t>(std::floor(value / resolution));
  }
  PlannerVoxel voxel(const Point& p) const
  {
    return {cell(p.x, limits.resolution_m), cell(p.y, limits.resolution_m),
            cell(p.z, limits.resolution_m)};
  }
  std::size_t residentUnits() const { return occupied.size() + free.size() + samples; }

  void endpoints(const SubmapInput& frame)
  {
    newest = std::max(newest, frame.observed_at_ns);
    source_points += frame.points_local.size();
    for (const auto& local : frame.points_local)
    {
      const auto p = point(frame.T_component_submap, local);
      const auto v = voxel(p);
      auto [it, inserted] = occupied.try_emplace(v);
      auto& e = it->second;
      const auto before = inserted ? 0U : (e.low == e.high ? 1U : 2U);
      e.low = std::min(e.low, p.z);
      e.high = std::max(e.high, p.z);
      if (frame.observed_at_ns >= e.newest)
      {
        e.newest = frame.observed_at_ns;
        e.clearing = 0;
      }
      samples += (e.low == e.high ? 1U : 2U) - before;
      free.erase(v);
      if (samples > limits.max_points || occupied.size() + free.size() > limits.max_voxels)
        throw std::runtime_error("planner materialized evidence budget exceeded");
    }
  }

  void rays(const SubmapInput& frame, std::size_t work_budget)
  {
    if (!frame.ray_evidence_qualified || frame.sensor_origins_local.size() != 1) return;
    ++qualified;
    const auto origin = point(frame.T_component_submap, frame.sensor_origins_local.front());
    std::map<std::pair<std::int64_t, std::int64_t>, std::pair<double, Point>> representatives;
    for (const auto& local : frame.points_local)
    {
      const auto p = point(frame.T_component_submap, local);
      const double dx = p.x-origin.x, dy = p.y-origin.y, dz = p.z-origin.z;
      const auto distance = std::sqrt(dx*dx + dy*dy + dz*dz);
      if (distance <= limits.resolution_m) continue;
      const std::pair<std::int64_t, std::int64_t> bin{
          cell(std::atan2(dy, dx), limits.ray_angular_resolution_rad),
          cell(std::asin(std::clamp(dz/distance, -1.0, 1.0)), limits.ray_angular_resolution_rad)};
      const auto it = representatives.find(bin);
      if (it == representatives.end() || distance > it->second.first ||
          (distance == it->second.first &&
           std::tie(p.x, p.y, p.z) <
               std::tie(it->second.second.x, it->second.second.y, it->second.second.z)))
        representatives[bin] = {distance, p};
    }
    // (additions, azimuth, elevation) is unique per bin, so this order is the
    // accumulator's sort order.
    std::vector<std::tuple<std::size_t, std::int64_t, std::int64_t, Point>> candidates;
    for (const auto& [bin, entry] : representatives)
    {
      const auto count = std::ceil(entry.first / (limits.resolution_m * limits.ray_step_fraction));
      if (!std::isfinite(count) || count > static_cast<double>(work_budget) + 1) continue;
      candidates.emplace_back(static_cast<std::size_t>(count) - 1, bin.first, bin.second, entry.second);
    }
    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) {
      return std::tie(std::get<0>(a), std::get<1>(a), std::get<2>(a)) <
             std::tie(std::get<0>(b), std::get<1>(b), std::get<2>(b));
    });
    const bool depth = frame.external_id.size() >= 6 &&
        frame.external_id.compare(frame.external_id.size() - 6, 6, "/depth") == 0;
    for (const auto& [additions, azimuth, elevation, endpoint] : candidates)
    {
      if (additions > work_budget) break;
      work_budget -= additions;
      steps += additions;
      PlannerVoxel previous{};
      bool have_previous = false, counted = false;
      auto found = occupied.end();
      for (std::size_t step = 1; step <= additions; ++step)
      {
        const double t = static_cast<double>(step) / (additions + 1);
        const Point sample{origin.x+(endpoint.x-origin.x)*t,
                           origin.y+(endpoint.y-origin.y)*t,
                           origin.z+(endpoint.z-origin.z)*t};
        const auto v = voxel(sample);
        if (!have_previous || !(previous == v))
        {
          previous = v; have_previous = true; counted = false;
          found = occupied.find(v);
          if (found == occupied.end())
          {
            free.insert(v);
            if (occupied.size() + free.size() > limits.max_voxels)
              throw std::runtime_error("planner materialized voxel budget exceeded");
          }
        }
        if (found != occupied.end() && !depth && !counted &&
            frame.observed_at_ns > found->second.newest &&
            sample.z <= found->second.high + limits.clearing_height_tolerance_m)
        {
          counted = true;
          if (found->second.clearing < limits.min_clearing_traversals) ++found->second.clearing;
        }
      }
    }
  }

  NativePlannerGrid snapshot() const
  {
    NativePlannerGrid result;
    result.source_stamp_ns = newest;
    result.resolution_m = limits.resolution_m;
    result.ray_angular_resolution_rad = limits.ray_angular_resolution_rad;
    result.ray_step_fraction = limits.ray_step_fraction;
    result.point_count = samples;
    result.ray_steps = steps;
    result.source_point_count = source_points;
    result.qualified_ray_keyframes = qualified;
    result.free.assign(free.begin(), free.end());
    for (const auto& [v, e] : occupied)
    {
      const bool two = e.low != e.high;
      if (e.clearing >= limits.min_clearing_traversals)
      {
        result.free.push_back(v);
        result.retired_count += two ? 2 : 1;
        continue;
      }
      result.occupied.push_back(v);
      result.surfaces.push_back({v.x, v.y, e.low});
      if (two) result.surfaces.push_back({v.x, v.y, e.high});
    }
    std::sort(result.free.begin(), result.free.end());
    std::sort(result.surfaces.begin(), result.surfaces.end());
    return result;
  }
};

bool sameGrid(const NativePlannerGrid& lhs, const NativePlannerGrid& rhs)
{
  return lhs.source_stamp_ns == rhs.source_stamp_ns &&
         lhs.resolution_m == rhs.resolution_m &&
         lhs.ray_angular_resolution_rad == rhs.ray_angular_resolution_rad &&
         lhs.ray_step_fraction == rhs.ray_step_fraction &&
         lhs.point_count == rhs.point_count &&
         lhs.source_point_count == rhs.source_point_count &&
         lhs.ray_steps == rhs.ray_steps &&
         lhs.qualified_ray_keyframes == rhs.qualified_ray_keyframes &&
         lhs.retired_count == rhs.retired_count && lhs.occupied == rhs.occupied &&
         lhs.free == rhs.free && sameSurfaces(lhs.surfaces, rhs.surfaces);
}

// Keyframes over x, y in about [-56, 46] m, tiles -5 to 3 of 12.8 m in both
// axes: a lattice of early, unqualified "bodies" at z = 0.5, then qualified
// lidar and depth keyframes whose horizontal rays see through them and
// through each other's endpoints, so retirement, reconfirmation and free
// space all cross tile boundaries and negative coordinates.
std::vector<SubmapInput> multiTileFrames()
{
  std::vector<SubmapInput> frames;
  std::vector<PointXYZ> bodies;
  for (int x = -40; x <= 40; x += 4)
    for (int y = -40; y <= 40; y += 4)
      bodies.push_back({static_cast<float>(x) + 0.05F, static_cast<float>(y) - 0.05F, 0.5F});
  frames.push_back({"bodies", bodies, pose(), {}, 1, false});
  const std::vector<std::pair<double, double>> origins{
      {-25, -25}, {-5, 20}, {20, -10}, {30, 30}, {0.1, 0.1}, {-40, 5},
      {12.7, -12.9}, {-12.9, 12.7}, {25.5, 0.3}, {-0.3, -30.1}, {5, 5}, {-20, -3}};
  std::uint64_t stamp = 10;
  for (std::size_t index = 0; index < origins.size(); ++index)
  {
    std::vector<PointXYZ> ring;
    const double radius = 12.0 + 1.5 * static_cast<double>(index % 4);
    for (int azimuth = 0; azimuth < 72; ++azimuth)
      for (const double z : {0.5, 0.45, 1.3})
      {
        const double a = (5.0 * azimuth + 2.5 + static_cast<double>(index)) * M_PI / 180.0;
        ring.push_back({static_cast<float>(radius * std::cos(a)),
                        static_cast<float>(radius * std::sin(a)), static_cast<float>(z)});
      }
    const auto id = (index % 5 == 3 ? "ring-" + std::to_string(index) + "/depth"
                                     : "ring-" + std::to_string(index));
    frames.push_back({id, ring, pose(origins[index].first, origins[index].second),
                      {{0.0F, 0.0F, 0.5F}}, stamp, index % 6 != 5});
    stamp += 10;
  }
  return frames;
}

swarmdeck_mapping::PlannerGridLimits tileTestLimits()
{
  swarmdeck_mapping::PlannerGridLimits limits;
  limits.min_clearing_traversals = 2;
  return limits;
}

// One generation: every frame's endpoints, then every frame's rays, as
// `PersistentMolaRuntime` appends keyframes.
template <typename Accumulator>
void appendGeneration(Accumulator& accumulator, const std::vector<SubmapInput>& frames)
{
  for (const auto& frame : frames) accumulator.endpoints(frame);
  for (const auto& frame : frames) accumulator.rays(frame, 100000);
}

NativePlannerGrid tiledSnapshot(const swarmdeck_mapping::NativePlannerAccumulator& accumulator)
{
  return *accumulator.snapshot(version(0, 't'), identity('t'));
}

// Both implementations throw `expected` at the same voxel and leave the same
// resident evidence behind.
bool sameBudgetFailure(
    const swarmdeck_mapping::PlannerGridLimits& limits,
    const std::vector<SubmapInput>& frames, const std::string& expected)
{
  swarmdeck_mapping::NativePlannerAccumulator tiled(limits);
  ReferenceAccumulator reference(limits);
  std::string tiled_error, reference_error;
  try { appendGeneration(tiled, frames); }
  catch (const std::runtime_error& error) { tiled_error = error.what(); }
  try { appendGeneration(reference, frames); }
  catch (const std::runtime_error& error) { reference_error = error.what(); }
  return tiled_error == expected && reference_error == expected &&
         tiled.residentUnits() == reference.residentUnits() &&
         sameGrid(tiledSnapshot(tiled), reference.snapshot());
}

void checkTiledAccumulator()
{
  using swarmdeck_mapping::NativePlannerAccumulator;
  const auto frames = multiTileFrames();
  const auto limits = tileTestLimits();

  // (a) Generation by generation, through copies as the runtime makes them,
  // the tiled accumulator equals the untiled replica.
  auto tiled = std::make_shared<NativePlannerAccumulator>(limits);
  auto reference = std::make_shared<ReferenceAccumulator>(limits);
  std::vector<NativePlannerGrid> generations;
  for (std::size_t begin = 0; begin < frames.size(); begin += 3)
  {
    const std::vector<SubmapInput> generation(
        frames.begin() + static_cast<std::ptrdiff_t>(begin),
        frames.begin() + static_cast<std::ptrdiff_t>(std::min(begin + 3, frames.size())));
    tiled = std::make_shared<NativePlannerAccumulator>(*tiled);
    reference = std::make_shared<ReferenceAccumulator>(*reference);
    reference->steps = 0;
    appendGeneration(*tiled, generation);
    appendGeneration(*reference, generation);
    generations.push_back(tiledSnapshot(*tiled));
    require(sameGrid(generations.back(), reference->snapshot()),
            "a tiled generation differs from the untiled accumulator");
    require(tiled->residentUnits() == reference->residentUnits(),
            "tiled resident units differ from the untiled accumulator");
  }
  const auto& last = generations.back();
  const auto has = [](const std::vector<PlannerVoxel>& voxels, const auto& predicate) {
    return std::any_of(voxels.begin(), voxels.end(), predicate);
  };
  require(last.retired_count > 0 &&
              has(last.occupied, [](const PlannerVoxel& v) { return v.x < -64 && v.y < -64; }) &&
              has(last.occupied, [](const PlannerVoxel& v) { return v.x >= 64 && v.y >= 64; }) &&
              has(last.free, [](const PlannerVoxel& v) { return v.x < 0 && v.y >= 0; }),
          "the tiling fixture does not retire and span negative and positive tiles");
  NativePlannerAccumulator fresh(limits);
  ReferenceAccumulator fresh_reference(limits);
  appendGeneration(fresh, frames);
  appendGeneration(fresh_reference, frames);
  require(sameGrid(tiledSnapshot(fresh), fresh_reference.snapshot()),
          "a tiled full build differs from the untiled accumulator");

  // (b) Copy-on-write. A copy shares the original's tiles and cached tile
  // snapshots; mutating either never shows in the other.
  NativePlannerAccumulator base(limits);
  ReferenceAccumulator base_reference(limits);
  const std::vector<SubmapInput> head(frames.begin(), frames.begin() + 7);
  appendGeneration(base, head);
  appendGeneration(base_reference, head);
  const auto base_grid = tiledSnapshot(base);
  NativePlannerAccumulator copy(base);
  ReferenceAccumulator copy_reference(base_reference);
  copy_reference.steps = 0;
  // One tile: endpoints at (2.05..2.95, 2.05..2.95) m, tile (0, 0), seen
  // through twice by later rays from (0.5, 2.5) m.
  const std::vector<PointXYZ> one_tile{{2.05F, 2.05F, 0.5F}, {2.95F, 2.95F, 0.5F}};
  const std::vector<SubmapInput> one_tile_frames{
      {"one-tile", one_tile, pose(), {}, 1000, false},
      {"one-tile-ray-a", {{6.0F, 2.5F, 0.5F}}, pose(), {{0.5F, 2.5F, 0.5F}}, 1001, true},
      {"one-tile-ray-b", {{6.0F, 2.5F, 0.5F}}, pose(), {{0.5F, 2.5F, 0.5F}}, 1002, true}};
  appendGeneration(copy, one_tile_frames);
  appendGeneration(copy_reference, one_tile_frames);
  require(sameGrid(tiledSnapshot(base), base_grid),
          "mutating a copy changed the original's snapshot");
  require(sameGrid(tiledSnapshot(copy), copy_reference.snapshot()),
          "a snapshot after mutating one tile differs from a full build");
  const auto copy_grid = tiledSnapshot(copy);
  const std::vector<SubmapInput> rest(frames.begin() + 7, frames.end());
  appendGeneration(base, rest);
  appendGeneration(base_reference, rest);
  require(sameGrid(tiledSnapshot(copy), copy_grid),
          "mutating the original changed its copy's snapshot");
  require(sameGrid(tiledSnapshot(base), base_reference.snapshot()),
          "the original diverged from a full build after its copy was mutated");
  NativePlannerAccumulator fresh_copy(limits);
  appendGeneration(fresh_copy, head);
  appendGeneration(fresh_copy, one_tile_frames);
  auto expected = tiledSnapshot(fresh_copy);
  expected.ray_steps = copy_grid.ray_steps;  // a copy restarts its ray step count
  require(sameGrid(copy_grid, expected),
          "a copy-on-write snapshot differs from a fresh full build");

  // (c) The budgets fire at the same voxel, with the same message, as the
  // untiled accumulator: endpoints, endpoint samples, and ray free space.
  ReferenceAccumulator sizing(limits);
  for (const auto& frame : frames) sizing.endpoints(frame);
  auto voxel_limits = limits;
  voxel_limits.max_voxels = sizing.occupied.size() / 2;
  require(sameBudgetFailure(voxel_limits, frames,
                            "planner materialized evidence budget exceeded"),
          "the endpoint voxel budget moved");
  auto point_limits = limits;
  point_limits.max_points = sizing.samples / 2;
  require(sameBudgetFailure(point_limits, frames,
                            "planner materialized evidence budget exceeded"),
          "the endpoint sample budget moved");
  auto ray_limits = limits;
  ray_limits.max_voxels = sizing.occupied.size() + sizing.free.size() + 5000;
  require(sameBudgetFailure(ray_limits, frames,
                            "planner materialized voxel budget exceeded"),
          "the ray free-space budget moved");
}
}  // namespace

int main()
{
  using namespace swarmdeck_mapping;

  checkTiledAccumulator();

  MolaSubmapBridge bridge;
  const std::vector<PointXYZ> wall{{2.1F, 0.1F, 0.5F}};
  bridge.replaceGeometrySnapshot(
      {{"wall", wall, pose(), {{0.1F, 0.1F, 0.5F}}, 100, true}},
      version(0, '0'), "{}", identity('a'));
  const auto snapshot0 = bridge.currentSnapshot();
  require(snapshot0.has_value(), "bridge produced no native snapshot");
  const auto grid0 = buildNativePlannerGrid(*snapshot0);
  require(grid0->qualified_ray_keyframes == 1, "qualified ray was not counted");
  require(contains(grid0->occupied, {10, 0, 2}), "wall endpoint is not occupied");
  require(contains(grid0->free, {5, 0, 2}), "qualified ray did not mark free space");
  require(!contains(grid0->free, {10, 0, 2}), "occupied endpoint remained free");

  bridge.applyPoseSolution(
      {{"wall", pose(2)}}, version(1, '1'), "{}", identity('b'));
  const auto corrected = buildNativePlannerGrid(*bridge.currentSnapshot());
  require(!contains(corrected->occupied, {10, 0, 2}), "old corrected wall remained");
  require(contains(corrected->occupied, {20, 0, 2}), "corrected wall is absent");
  require(contains(grid0->occupied, {10, 0, 2}), "held planner grid was mutated");

  // A full ray history must remain publishable at its work limit. Retain the
  // nearest measured ray from old, middle and new keyframes before spending
  // work on any keyframe's farther, individually admissible ray. Every
  // endpoint remains occupied, and input submap order cannot change the
  // selected free-space product.
  const SubmapInput old_rays{
      "old", {{0.42F, 0.01F, 0.5F}, {0.01F, 0.62F, 0.5F}}, pose(),
      {{0.01F, 0.01F, 0.5F}}, 100, true};
  const SubmapInput middle_rays{
      "middle", {{5.42F, 0.01F, 0.5F}, {5.01F, 0.62F, 0.5F}}, pose(),
      {{5.01F, 0.01F, 0.5F}}, 150, true};
  const SubmapInput new_rays{
      "new", {{10.42F, 0.01F, 0.5F}, {10.01F, 0.62F, 0.5F}}, pose(),
      {{10.01F, 0.01F, 0.5F}}, 200, true};
  const SubmapInput blocker{
      "blocker", {{0.31F, 0.01F, 0.5F}}, pose(), {}, 150, false};
  PlannerGridLimits selected_limits;
  selected_limits.max_ray_steps = 6;
  MolaSubmapBridge selected_bridge;
  selected_bridge.replaceGeometrySnapshot(
      {old_rays, new_rays, blocker, middle_rays}, version(0, '4'), "{}",
      identity('4'));
  const auto selected = buildNativePlannerGrid(
      *selected_bridge.currentSnapshot(), selected_limits);
  require(selected->ray_steps == 6, "selected rays did not consume the exact budget");
  require(
      selected->qualified_ray_keyframes == 3,
      "bounded selection lost qualified-keyframe accounting");
  require(
      contains(selected->free, {0, 0, 2}) &&
          contains(selected->free, {25, 0, 2}) &&
          contains(selected->free, {50, 0, 2}),
      "bounded selection starved an old, middle or new keyframe");
  require(
      !contains(selected->free, {0, 1, 2}) &&
          !contains(selected->free, {25, 1, 2}) &&
          !contains(selected->free, {50, 1, 2}),
      "bounded selection admitted a farther ray before near-field evidence");
  require(
      contains(selected->occupied, {1, 0, 2}) &&
          !contains(selected->free, {1, 0, 2}),
      "occupied evidence did not override a selected free ray");
  MolaSubmapBridge shuffled_bridge;
  shuffled_bridge.replaceGeometrySnapshot(
      {blocker, new_rays, middle_rays, old_rays}, version(0, '4'), "{}",
      identity('4'));
  const auto shuffled = buildNativePlannerGrid(
      *shuffled_bridge.currentSnapshot(), selected_limits);
  require(
      shuffled->ray_steps == selected->ray_steps &&
          shuffled->occupied == selected->occupied &&
          shuffled->free == selected->free &&
          sameSurfaces(shuffled->surfaces, selected->surfaces),
      "bounded ray selection depends on input submap order");

  MolaSubmapBridge unknown_bridge;
  unknown_bridge.replaceGeometrySnapshot(
      {{"legacy", wall, pose(), {{0.1F, 0.1F, 0.5F}}, 100, false}},
      version(0, '0'), "{}", identity('c'));
  const auto unknown = buildNativePlannerGrid(*unknown_bridge.currentSnapshot());
  require(unknown->occupied.size() == 1, "legacy return did not remain occupied");
  require(unknown->free.empty(), "unknown ray provenance carved free space");
  require(unknown->qualified_ray_keyframes == 0, "unknown ray was qualified");

  // Geometry replacement and retraction rebuild from the coherent MOLA
  // snapshot, so prior endpoint and ray contributions disappear together.
  bridge.replaceGeometrySnapshot(
      {{"wall", {{6.1F, 0.1F, 0.5F}}, pose(), {}, 200, false}},
      version(2, '2'), "{}", identity('d'));
  const auto replacement = buildNativePlannerGrid(*bridge.currentSnapshot());
  require(!contains(replacement->occupied, {20, 0, 2}), "replacement kept old wall");
  require(contains(replacement->occupied, {30, 0, 2}), "replacement endpoint missing");
  require(replacement->free.empty(), "replacement retained old free ray");
  bridge.replaceGeometrySnapshot({}, version(3, '3'), "{}", identity('e'));
  const auto retracted = buildNativePlannerGrid(*bridge.currentSnapshot());
  require(retracted->occupied.empty() && retracted->free.empty() &&
              retracted->surfaces.empty(),
          "retraction retained planner contributions");

  // Preserve exact endpoint heights for floor, curb, down-step/drop and
  // vertically stacked support surfaces. Terrain fitting remains shared with
  // the existing Python planner rather than being reimplemented here.
  std::vector<PointXYZ> terrain = patch(0.1F, 0.0F);
  const auto curb = patch(1.1F, 0.25F);
  const auto lower = patch(2.1F, -0.35F);
  const auto middle = patch(0.1F, 2.0F);
  const auto upper = patch(0.1F, 4.0F);
  terrain.insert(terrain.end(), curb.begin(), curb.end());
  terrain.insert(terrain.end(), lower.begin(), lower.end());
  terrain.insert(terrain.end(), middle.begin(), middle.end());
  terrain.insert(terrain.end(), upper.begin(), upper.end());
  MolaSubmapBridge terrain_bridge;
  terrain_bridge.replaceGeometrySnapshot(
      {{"terrain", terrain, pose(), {}, 300, false}}, version(0, '0'), "{}",
      identity('f'));
  const auto terrain_grid = buildNativePlannerGrid(*terrain_bridge.currentSnapshot());
  const auto stacked = heightsAt(*terrain_grid, 0);
  require(
      std::find(stacked.begin(), stacked.end(), 0.0) != stacked.end() &&
          std::find(stacked.begin(), stacked.end(), 2.0) != stacked.end() &&
          std::find(stacked.begin(), stacked.end(), 4.0) != stacked.end(),
      "stacked surface heights were flattened");
  const auto curb_heights = heightsAt(*terrain_grid, 5);
  const auto lower_heights = heightsAt(*terrain_grid, 10);
  require(!curb_heights.empty() && std::abs(curb_heights.front() - 0.25) < 1e-6,
          "curb height was lost");
  require(!lower_heights.empty() && std::abs(lower_heights.front() + 0.35) < 1e-6,
          "down-step surface height was lost");

  // Visibility retirement. A peer robot standing beside this one at a grouped
  // start enters the persistent product both as an occupied voxel and as
  // terrain surface samples. Obstacle expiry alone cannot prove an area clear,
  // so only repeated qualified rays that see through the same voxel, observed
  // later than every endpoint in it, may retire those endpoints.
  const std::vector<PointXYZ> body_points{{1.05F, 0.01F, 0.01F}};
  const std::vector<PointXYZ> beyond_points{{2.05F, 0.01F, 0.01F}};
  const PlannerVoxel body_voxel{5, 0, 0};
  const PlannerVoxel beyond_voxel{10, 0, 0};
  const auto clearing_grid = [](const std::vector<SubmapInput>& captures,
                                const PlannerGridLimits& limits = {}) {
    MolaSubmapBridge clearing_bridge;
    clearing_bridge.replaceGeometrySnapshot(
        captures, version(0, '5'), "{}", identity('5'));
    return buildNativePlannerGrid(*clearing_bridge.currentSnapshot(), limits);
  };

  // A parked 0.8 x 0.6 x 0.6 m robot is ordinary occupied geometry.
  // It persists through two later lidar traversals, then all its cells and
  // terrain extrema retire at the production threshold of three.
  std::vector<PointXYZ> robot_points;
  std::vector<PlannerVoxel> robot_voxels;
  for (int x = 5; x < 9; ++x)
    for (int y = 0; y < 3; ++y)
      for (int z = 0; z < 3; ++z)
      {
        robot_points.push_back({0.2F * x + 0.1F, 0.2F * y + 0.1F, 0.2F * z + 0.1F});
        robot_voxels.push_back({x, y, z});
      }
  std::vector<SubmapInput> robot_captures{capture("parked-robot", robot_points, 100, false)};
  NativePlannerAccumulator robot_accumulator(PlannerGridLimits{});
  robot_accumulator.endpoints(robot_captures.front());
  for (int traversal = 0; traversal <= 3; ++traversal)
  {
    if (traversal > 0)
      for (int y = 0; y < 3; ++y)
        for (int z = 0; z < 3; ++z)
        {
          const float cy = 0.2F * y + 0.1F, cz = 0.2F * z + 0.1F;
          SubmapInput through{
              "through-" + std::to_string(traversal) + "-" + std::to_string(y) + "-" + std::to_string(z),
              {{3.1F, cy, cz}}, pose(), {{0.1F, cy, cz}},
              static_cast<std::uint64_t>(100 + traversal), true};
          robot_captures.push_back(through);
          robot_accumulator.endpoints(through);
          robot_accumulator.rays(through, 1000);
        }
    const auto full = clearing_grid(robot_captures);
    const auto incremental = robot_accumulator.snapshot(version(0, '5'), identity('5'));
    for (const auto& grid : {full, incremental})
      for (const auto& voxel : robot_voxels)
      {
        require(contains(grid->occupied, voxel) == (traversal < 3),
                "robot blob occupancy did not follow three through-traversals");
        require(contains(grid->free, voxel) == (traversal == 3),
                "robot blob free space did not follow three through-traversals");
      }
    if (traversal == 3)
      for (int x = 5; x < 9; ++x)
        require(heightsAt(*full, x).empty() && heightsAt(*incremental, x).empty(),
                "retired robot blob retained terrain extrema");
  }

  // A newer depth return may clear unknown space, never retire lidar endpoints.
  const std::vector<SubmapInput> depth_captures{
      capture("body", body_points, 100, true),
      capture("a/depth", beyond_points, 200, true),
      capture("b/depth", beyond_points, 300, true),
      capture("c/depth", beyond_points, 400, true)};
  const auto depth_grid = clearing_grid(depth_captures);
  require(contains(depth_grid->occupied, body_voxel) && depth_grid->retired_count == 0,
          "depth rays retired a lidar occupied voxel in full rebuild");
  NativePlannerAccumulator depth_accumulator(PlannerGridLimits{});
  for (const auto& frame : depth_captures) depth_accumulator.endpoints(frame);
  for (const auto& frame : depth_captures) depth_accumulator.rays(frame, 10000);
  const auto depth_incremental = depth_accumulator.snapshot(version(1, 'a'), identity('a'));
  require(contains(depth_incremental->occupied, body_voxel) &&
              depth_incremental->retired_count == 0 &&
              contains(depth_incremental->free, PlannerVoxel{8, 0, 0}) &&
              contains(depth_grid->free, PlannerVoxel{8, 0, 0}) &&
              !contains(clearing_grid({depth_captures.front()})->free, PlannerVoxel{8, 0, 0}),
          "depth rays retired lidar or failed to clear unknown space incrementally");

  auto mixed_captures = depth_captures;
  mixed_captures.push_back(capture("lidar_a", beyond_points, 500, true));
  mixed_captures.push_back(capture("lidar_b", beyond_points, 600, true));
  const auto mixed_grid = clearing_grid(mixed_captures);
  NativePlannerAccumulator mixed_accumulator(PlannerGridLimits{});
  for (const auto& frame : mixed_captures) mixed_accumulator.endpoints(frame);
  for (const auto& frame : mixed_captures) mixed_accumulator.rays(frame, 10000);
  const auto mixed_incremental = mixed_accumulator.snapshot(version(1, 'b'), identity('b'));
  require(contains(mixed_grid->occupied, body_voxel) && mixed_grid->retired_count == 0 &&
              contains(mixed_incremental->occupied, body_voxel) && mixed_incremental->retired_count == 0,
          "depth traversals counted toward lidar retirement in mixed captures");

  const std::vector<SubmapInput> retiring_captures{
      capture("body", body_points, 100, true),
      capture("clear_a", beyond_points, 200, true),
      capture("clear_b", beyond_points, 300, true),
      capture("clear_c", beyond_points, 400, true)};
  const auto retired = clearing_grid(retiring_captures);
  require(retired->retired_count == 1, "a seen-through body was not retired");
  require(
      !contains(retired->occupied, body_voxel),
      "a retired body remained an occupied voxel");
  require(
      contains(retired->free, body_voxel),
      "a retired body that the rays carved did not become free");
  require(
      heightsAt(*retired, body_voxel.x).empty(),
      "a retired body kept its terrain surface sample");
  require(
      contains(retired->occupied, beyond_voxel),
      "the endpoint behind a retired body was lost");
  require(
      retired->point_count == 4 && retired->surfaces.size() == 3 &&
          retired->surfaces.size() + retired->retired_count ==
              retired->point_count,
      "retired surfaces do not account for every stored point");

  // The rays only prove the voxel was empty while they passed. A capture newer
  // than them puts the body back and keeps every endpoint in that voxel,
  // including the older ones the rays had otherwise disproved.
  auto returning_captures = retiring_captures;
  returning_captures.push_back(capture("body_again", body_points, 500, false));
  const auto returning = clearing_grid(returning_captures);
  require(
      returning->retired_count == 0,
      "a body observed after the clearing rays was retired");
  require(
      contains(returning->occupied, body_voxel),
      "a returning body is not occupied");
  require(
      heightsAt(*returning, body_voxel.x).size() == 2,
      "a returning body lost a terrain surface sample");

  // Rays terminate at what they hit, so a wall is never traversed however many
  // times it is measured.
  const auto repeated_wall = clearing_grid(
      {capture("hit_a", body_points, 100, true),
       capture("hit_b", body_points, 200, true),
       capture("hit_c", body_points, 300, true)});
  require(
      repeated_wall->retired_count == 0 &&
          contains(repeated_wall->occupied, body_voxel) &&
          heightsAt(*repeated_wall, body_voxel.x).size() == 3,
      "a repeatedly measured wall was retired");

  const std::vector<SubmapInput> stray_captures{
      capture("body", body_points, 100, true),
      capture("clear_a", beyond_points, 200, true)};
  const auto stray = clearing_grid(stray_captures);
  require(
      stray->retired_count == 0 && contains(stray->occupied, body_voxel),
      "a single stray traversal retired a body");
  PlannerGridLimits eager_clearing;
  eager_clearing.min_clearing_traversals = 1;
  const auto eager = clearing_grid(stray_captures, eager_clearing);
  require(
      eager->retired_count == 1 && !contains(eager->occupied, body_voxel),
      "min_clearing_traversals is not the retirement threshold");

  // A ray that passed before the body arrived proves nothing about it.
  const auto older_rays = clearing_grid(
      {capture("clear_a", beyond_points, 100, true),
       capture("clear_b", beyond_points, 200, true),
       capture("clear_c", beyond_points, 300, true),
       capture("body", body_points, 500, true)});
  require(
      older_rays->retired_count == 0 &&
          contains(older_rays->occupied, body_voxel),
      "traversals older than the endpoint retired it");

  const auto unqualified_clearing = clearing_grid(
      {capture("body", body_points, 100, false),
       capture("clear_a", beyond_points, 200, false),
       capture("clear_b", beyond_points, 300, false),
       capture("clear_c", beyond_points, 400, false)});
  require(
      unqualified_clearing->free.empty() && unqualified_clearing->ray_steps == 0,
      "captures without ray evidence carved free space");
  require(
      unqualified_clearing->retired_count == 0 &&
          contains(unqualified_clearing->occupied, body_voxel),
      "captures without ray evidence retired a body");

  // Height-aware clearing. A road surface is a sheet near the bottom of its
  // voxel, and rays from a lidar above the road that end far ahead cross the
  // road's own ground voxels above that sheet: they see nothing of it, and
  // counting them retired the lane ahead of a parked robot in bands (benchbot,
  // 2026-09-18). A traversal counts only where the ray is sampled no higher
  // than the voxel's highest endpoint plus `clearing_height_tolerance_m`.
  // The road voxel {5, 0, -2} spans x [1.0, 1.2), y [0, 0.2), z [-0.4, -0.2);
  // its samples top out at z = -0.34, so the default band ends at -0.29. A
  // horizontal ray keeps its origin height at every step, and steps 0.15 m
  // apart put at least one step inside a 0.2 m voxel the ray fully crosses
  // (here two, at x = 1.02 and x = 1.17).
  const std::vector<PointXYZ> road_points{
      {1.10F, 0.10F, -0.34F}, {1.06F, 0.06F, -0.35F}, {1.14F, 0.14F, -0.36F}};
  const PlannerVoxel road_voxel{5, 0, -2};
  const auto road_captures = [&road_points](
                                 const PointXYZ& origin, const PointXYZ& endpoint) {
    std::vector<SubmapInput> captures{capture("road", road_points, 100, false)};
    std::uint64_t stamp = 200;
    for (const char* id : {"later_a", "later_b", "later_c"})
    {
      captures.push_back({id, {endpoint}, pose(), {origin}, stamp, true});
      stamp += 100;
    }
    return captures;
  };

  const auto over_road = clearing_grid(
      road_captures({0.12F, 0.10F, -0.22F}, {3.12F, 0.10F, -0.22F}));
  require(
      over_road->qualified_ray_keyframes == 3 &&
          contains(over_road->free, {4, 0, -2}) &&
          contains(over_road->free, {6, 0, -2}) &&
          contains(over_road->occupied, {15, 0, -2}),
      "rays over the road did not carve the voxels on either side of it");
  require(
      over_road->retired_count == 0 && contains(over_road->occupied, road_voxel) &&
          !contains(over_road->free, road_voxel) &&
          heightsAt(*over_road, road_voxel.x).size() == 3,
      "rays passing 0.12 m above a road surface retired or freed it");

  const auto under_road = clearing_grid(
      road_captures({0.12F, 0.10F, -0.36F}, {3.12F, 0.10F, -0.36F}));
  require(
      under_road->retired_count == 3 && !contains(under_road->occupied, road_voxel) &&
          contains(under_road->free, road_voxel) &&
          heightsAt(*under_road, road_voxel.x).empty() &&
          contains(under_road->occupied, {15, 0, -2}),
      "rays passing 0.02 m below a road surface did not retire it");

  // The tolerance is the allowance above the highest endpoint that still
  // counts, and the comparison is inclusive.
  const auto near_road_captures =
      road_captures({0.12F, 0.10F, -0.30F}, {3.12F, 0.10F, -0.30F});
  const auto within_tolerance = clearing_grid(near_road_captures);
  require(
      within_tolerance->retired_count == 3,
      "rays 0.04 m above the surface, within the 0.05 m tolerance, did not count");
  PlannerGridLimits exact_height;
  exact_height.clearing_height_tolerance_m = 0;
  const auto above_exact = clearing_grid(near_road_captures, exact_height);
  require(
      above_exact->retired_count == 0 && contains(above_exact->occupied, road_voxel) &&
          !contains(above_exact->free, road_voxel),
      "clearing_height_tolerance_m is not the height allowance");
  const auto at_exact = clearing_grid(
      road_captures({0.12F, 0.10F, -0.34F}, {3.12F, 0.10F, -0.34F}), exact_height);
  require(
      at_exact->retired_count == 3,
      "a ray at exactly the highest endpoint height did not count with zero tolerance");
  PlannerGridLimits negative_tolerance;
  negative_tolerance.clearing_height_tolerance_m = -0.01;
  bool tolerance_rejected = false;
  try
  {
    (void)clearing_grid(near_road_captures, negative_tolerance);
  }
  catch (const std::invalid_argument&)
  {
    tolerance_rejected = true;
  }
  require(tolerance_rejected, "a negative clearing height tolerance was accepted");

  // A ray is examined at every step, not only where it enters a voxel: a
  // vertical 0.95 m ray takes 7 steps of 0.135714 m, so from z = 0.187143 its
  // third step lands in the road voxel at z = -0.22 (above the band) and its
  // fourth at z = -0.355714 (among the samples). The voxel counts once per ray.
  const auto descending = clearing_grid(
      road_captures({1.10F, 0.10F, 0.187143F}, {1.10F, 0.10F, -0.762857F}));
  require(
      descending->retired_count == 3 && contains(descending->free, road_voxel) &&
          contains(descending->free, {5, 0, -1}) &&
          contains(descending->occupied, {5, 0, -4}),
      "a ray that reached the samples after entering above them did not count");

  PlannerGridLimits tiny_ray_budget;
  tiny_ray_budget.max_ray_steps = 1;
  const auto bounded = buildNativePlannerGrid(*snapshot0, tiny_ray_budget);
  require(
      bounded->ray_steps <= tiny_ray_budget.max_ray_steps &&
          bounded->occupied == grid0->occupied &&
          sameSurfaces(bounded->surfaces, grid0->surfaces),
      "small ray budget rejected or discarded endpoint geometry");

  const auto selection_snapshot = selected_bridge.currentSnapshot();
  const auto rejects_with = [&selection_snapshot](
                                const PlannerGridLimits& limits,
                                const std::string& detail) {
    try
    {
      (void)buildNativePlannerGrid(*selection_snapshot, limits);
      return false;
    }
    catch (const std::runtime_error& error)
    {
      return std::string(error.what()).find(detail) != std::string::npos;
    }
  };
  PlannerGridLimits point_bounded;
  point_bounded.max_points = 1;
  require(
      rejects_with(point_bounded, "point budget"),
      "ray selection weakened the planner point bound");
  PlannerGridLimits voxel_bounded;
  voxel_bounded.max_voxels = 1;
  require(
      rejects_with(voxel_bounded, "occupied voxel budget"),
      "ray selection weakened the planner voxel bound");
  PlannerGridLimits time_bounded;
  time_bounded.max_build_s = std::numeric_limits<double>::min();
  require(
      rejects_with(time_bounded, "time budget"),
      "ray selection weakened the planner build deadline");

  // A product export failure is a before-commit failure: the corrected MOLA
  // pose and revision must remain unmodified.
  bool rejected = false;
  try
  {
    unknown_bridge.applyPoseSolution(
        {{"legacy", pose(9)}}, version(1, '1'), "{}", identity('c'),
        [](const NativeGeometrySnapshot& candidate) {
          const auto grid = buildNativePlannerGrid(candidate);
          (void)writeNativePlannerGrid(*grid, "/tmp/never-installed.sdmgrid", 1);
        });
  }
  catch (const std::runtime_error&)
  {
    rejected = true;
  }
  require(rejected, "bounded planner export unexpectedly succeeded");
  require(
      unknown_bridge.currentSnapshot()->graph_version.revision == 0 &&
          unknown_bridge.currentMap()->keyframePoses().at(0).x() == 0,
      "failed planner export committed a pose correction");

  const auto root = std::filesystem::temp_directory_path() /
                    ("swarmdeck-planner-grid-test-" + std::to_string(::getpid()));
  std::filesystem::create_directories(root);

  // One point budget. The grid build and the product share the loader's
  // `kMaxPointsPerMap`; until 2026-09-19 the build had its own 1,000,000
  // default, so a map of 245 full keyframes loaded but never produced a grid.
  static_assert(
      PlannerGridLimits{}.max_points == kMaxPointsPerMap,
      "the planner grid point budget must be the shared component budget");
  static_assert(kMaxPointsPerMap > 1'000'000, "the shared budget was not raised");
  MolaSubmapBridge sweep_bridge;
  sweep_bridge.replaceGeometrySnapshot(
      keyframeSweep(245), version(0, '6'), "{}", identity('6'));
  const auto sweep = buildNativePlannerGrid(*sweep_bridge.currentSnapshot());
  require(
      sweep->point_count == 1'003'520 &&
          sweep->surfaces.size() + sweep->retired_count == sweep->point_count &&
          sweep->qualified_ray_keyframes == 245,
      "245 full keyframes did not build with the default point budget");
  const auto sweep_artifact = writeNativePlannerGrid(*sweep, root / "sweep.sdmgrid");
  require(
      sweep_artifact.size_bytes > 24 * sweep->surfaces.size(),
      "245 full keyframes did not write with the default product budget");
  require(
      throwsWith(
          [&] {
            (void)writeNativePlannerGrid(
                *sweep, root / "never.sdmgrid", kMaxPlannerArtifactBytes,
                kMaxPlannerMetadataBytes, 1'000'000);
          },
          "product budget: 1003520 points, budget 1000000", true),
      "the product point budget is not the writer's max_points");
  // One keyframe (4,096 points) more than the shared budget holds.
  MolaSubmapBridge over_bridge;
  over_bridge.replaceGeometrySnapshot(
      keyframeSweep(977), version(0, '7'), "{}", identity('7'));
  require(
      throwsWith(
          [&] { (void)buildNativePlannerGrid(*over_bridge.currentSnapshot()); },
          "planner grid point budget exceeded: 4001792 points, budget 4000000",
          false),
      "a map over the shared budget was not refused with its numbers");
  PlannerGridLimits raised;
  raised.max_points = 4'001'792;
  require(
      buildNativePlannerGrid(*over_bridge.currentSnapshot(), raised)->point_count ==
          4'001'792,
      "a raised point budget did not admit the map");

  const auto first = writeNativePlannerGrid(*terrain_grid, root / "first.sdmgrid");
  const auto second = writeNativePlannerGrid(*terrain_grid, root / "second.sdmgrid");
  require(first.sha256 == second.sha256, "planner grid export is nondeterministic");
  std::ifstream input(root / "first.sdmgrid", std::ios::binary);
  const std::string bytes(
      (std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  require(bytes.substr(0, 8) == "SDMGRID1", "planner grid magic is invalid");
  const auto metadata_size = readU32(bytes, 8);
  const auto metadata = nlohmann::json::parse(bytes.substr(12, metadata_size));
  require(metadata.at("schema") == "swarmdeck.mola_planner_grid.v2",
          "planner grid schema is invalid");
  require(metadata.at("free_count") == 0, "explicit empty free count is absent");
  require(metadata.at("qualified_ray_keyframes") == 0,
          "qualified-ray count is incorrect");
  require(metadata.at("retired_count") == 0,
          "explicit empty retired count is absent");
  require(
      metadata.at("surface_count").get<std::size_t>() +
              metadata.at("retired_count").get<std::size_t>() ==
          metadata.at("point_count").get<std::size_t>(),
      "exported surface and retired counts do not cover the point count");
  require(first.size_bytes == bytes.size(), "reported planner byte size is wrong");

  // SDMGRID1 carries materialized retirement and independent raw provenance.
  (void)writeNativePlannerGrid(*retired, root / "retired.sdmgrid");
  std::ifstream retired_input(root / "retired.sdmgrid", std::ios::binary);
  const std::string retired_bytes(
      (std::istreambuf_iterator<char>(retired_input)),
      std::istreambuf_iterator<char>());
  const auto retired_metadata = nlohmann::json::parse(
      retired_bytes.substr(12, readU32(retired_bytes, 8)));
  require(
      retired_metadata.at("retired_count") == 1 &&
          retired_metadata.at("surface_count") == 3 &&
          retired_metadata.at("point_count") == 4,
      "exported retirement does not match the built product");

  NativePlannerGrid tampered = *retired;
  tampered.retired_count = 0;
  bool contract_rejected = false;
  try
  {
    (void)writeNativePlannerGrid(tampered, root / "tampered.sdmgrid");
  }
  catch (const std::invalid_argument&)
  {
    contract_rejected = true;
  }
  require(
      contract_rejected,
      "planner export accepted surface and retired counts below point_count");
  // Historical overlap must not consume the materialized endpoint budget.
  PlannerGridLimits compact_limits;
  compact_limits.max_points = 8;
  NativePlannerAccumulator compact(compact_limits);
  for (int i = 0; i < 1000; ++i)
    compact.endpoints(capture("overlap", {{0.91F, 0.01F, 0.01F}}, 1, false));
  auto compact_grid = compact.snapshot(version(1, 'a'), identity('a'));
  require(compact_grid->source_point_count == 1000 &&
              compact_grid->surfaces.size() == 1 &&
              contains(compact_grid->occupied, {4, 0, 0}),
          "overlapping history did not compact to its observed surface");
  for (std::uint64_t stamp = 2; stamp <= 4; ++stamp)
  {
    auto later = capture("clear", {{2.11F, 0.01F, 0.01F}}, stamp, true);
    compact.endpoints(later);
    compact.rays(later, 1000);
  }
  compact_grid = compact.snapshot(version(2, 'b'), identity('b'));
  require(!contains(compact_grid->occupied, {4, 0, 0}) &&
              contains(compact_grid->free, {4, 0, 0}) &&
              compact_grid->retired_count == 1,
          "compaction lost original later ray clearing evidence");
  compact.endpoints(capture("return", {{0.91F, 0.01F, 0.01F}}, 5, false));
  compact_grid = compact.snapshot(version(3, 'c'), identity('c'));
  require(contains(compact_grid->occupied, {4, 0, 0}) &&
              !contains(compact_grid->free, {4, 0, 0}),
          "new endpoint did not reconfirm a retired obstacle");
  (void)writeNativePlannerGrid(*compact_grid, root / "compact.sdmgrid");

  // A full rebuild carves every keyframe's rays however many keyframes the
  // map holds. Until 2026-09-26 the runtime shared `max_ray_steps` among a
  // rebuild's keyframes and dropped each keyframe's longest rays first, so
  // explored space turned unknown again as the map grew. Each keyframe here
  // casts 144 rays of 29.9 m (72 azimuth x 2 elevation bins, 28,656 steps);
  // 150 of them need 4.3 M steps, where the shared budget gave 26,666 each.
  const PlannerGridLimits rebuild_limits;
  require(
      plannerKeyframeRayBudget(rebuild_limits, 0) == 0 &&
          plannerKeyframeRayBudget(rebuild_limits, 1) == rebuild_limits.max_ray_steps &&
          plannerKeyframeRayBudget(rebuild_limits, 1737) == kPlannerRayStepsPerKeyframe,
      "a keyframe's ray budget is not the larger of its share and the floor");
  std::vector<PointXYZ> ring;
  for (int azimuth = 0; azimuth < 72; ++azimuth)
    for (const double elevation : {-2.5, 2.5})
    {
      const double a = (5.0 * azimuth + 2.5) * M_PI / 180.0;
      const double e = elevation * M_PI / 180.0;
      ring.push_back(
          {static_cast<float>(0.01 + 29.9 * std::cos(e) * std::cos(a)),
           static_cast<float>(0.01 + 29.9 * std::cos(e) * std::sin(a)),
           static_cast<float>(0.01 + 29.9 * std::sin(e))});
    }
  NativePlannerAccumulator single(rebuild_limits);
  single.endpoints(capture("ring-0", ring, 1, true));
  single.rays(capture("ring-0", ring, 1, true), plannerKeyframeRayBudget(rebuild_limits, 1));
  const auto keyframe_steps =
      single.snapshot(version(4, 'd'), identity('d'))->ray_steps;
  constexpr std::size_t kRebuildKeyframes = 150;
  require(
      keyframe_steps * kRebuildKeyframes > rebuild_limits.max_ray_steps &&
          keyframe_steps > rebuild_limits.max_ray_steps / kRebuildKeyframes,
      "the rebuild fixture does not exceed the shared ray budget");
  NativePlannerAccumulator rebuild(rebuild_limits);
  for (std::size_t index = 0; index < kRebuildKeyframes; ++index)
    rebuild.endpoints(capture("ring", ring, index + 1, true));
  const auto keyframe_budget =
      plannerKeyframeRayBudget(rebuild_limits, kRebuildKeyframes);
  for (std::size_t index = 0; index < kRebuildKeyframes; ++index)
    rebuild.rays(capture("ring", ring, index + 1, true), keyframe_budget);
  const auto rebuilt = rebuild.snapshot(version(5, 'e'), identity('e'));
  require(
      rebuilt->ray_steps == keyframe_steps * kRebuildKeyframes &&
          rebuilt->qualified_ray_keyframes == kRebuildKeyframes,
      "a full rebuild dropped rays");
  // Step 194 of each ray's 200, 29 m out: the far end the shared budget cut.
  const auto far_sample = [](const float endpoint) {
    const double origin = 0.01F;
    return static_cast<std::int64_t>(
        std::floor((origin + (endpoint - origin) * (194.0 / 200.0)) / 0.2));
  };
  for (const auto& endpoint : ring)
    require(
        contains(
            rebuilt->free,
            {far_sample(endpoint.x), far_sample(endpoint.y), far_sample(endpoint.z)}),
        "a full rebuild left a keyframe's far space unknown");
  // The product admits a rebuild's ray work, up to the per-keyframe budget.
  (void)writeNativePlannerGrid(*rebuilt, root / "rebuilt.sdmgrid");
  NativePlannerGrid overspent = *rebuilt;
  overspent.ray_steps = kRebuildKeyframes * kPlannerRayStepsPerKeyframe + 1;
  require(
      throwsWith(
          [&] { (void)writeNativePlannerGrid(overspent, root / "overspent.sdmgrid"); },
          "record count exceeds limit", true),
      "the product admitted more ray work than its keyframes' budget");

  // A pose revision may keep the previous carve only while no keyframe moved
  // any point of its bounds more than 0.2 m horizontally or 0.05 m
  // vertically from the pose it was carved at. The keyframe spans 20 m.
  NativePlannerAccumulator carve(rebuild_limits);
  carve.endpoints(
      {"carved", {{-10.0F, -10.0F, -1.0F}, {10.0F, 10.0F, 2.0F}}, pose(),
       {{0.0F, 0.0F, 0.5F}}, 1, true});
  const auto turned = [](const double yaw_deg, const double pitch_deg) {
    const double a = yaw_deg * M_PI / 180.0, b = pitch_deg * M_PI / 180.0;
    // Yaw about z after pitch about y, no translation.
    return Matrix4{std::cos(a) * std::cos(b), -std::sin(a), std::cos(a) * std::sin(b), 0,
                   std::sin(a) * std::cos(b), std::cos(a), std::sin(a) * std::sin(b), 0,
                   -std::sin(b), 0, std::cos(b), 0,
                   0, 0, 0, 1};
  };
  const auto near = [&carve](const Matrix4& moved) {
    return carve.carvedNear({{"carved", moved}, {"new", pose(50)}});
  };
  require(
      near(pose()) && near(pose(0.15)) && near(pose(0.1, 0.1)) &&
          near(pose(0, 0, 0.04)) && near(turned(0.5, 0)) && near(turned(0, 0.2)),
      "a correction within the carve reuse tolerance was refused");
  require(
      !near(pose(0.25)) && !near(pose(0.15, 0.15)) && !near(pose(0, 0, 0.06)) &&
          !near(turned(1.0, 0)) && !near(turned(0, 0.4)),
      "a correction beyond the carve reuse tolerance kept the carve");
  require(
      !carve.carvedNear({{"new", pose()}}),
      "a correction that dropped a carved keyframe kept the carve");
  const NativePlannerAccumulator carve_copy(carve);
  require(
      carve_copy.carvedNear({{"carved", pose(0.15)}}) &&
          !carve_copy.carvedNear({{"carved", pose(0.3)}}),
      "a copied accumulator lost the poses its keyframes were carved at");
  // Far rotation reuse bounds ray displacement near the robot to 0.2 m.
  const auto local_robot = pose(21.0);
  const auto boundary_robot = pose(20.0);
  const auto far = [&carve, &local_robot](const Matrix4& moved) {
    return carve.carvedNear({{"carved", moved}}, &local_robot);
  };
  require(far(turned(0.5, 0)) && far(turned(0, 0.5)),
          "far sub-degree rotation unnecessarily rebuilt long rays");
  require(!far(turned(1.01, 0)) && !far(turned(0, 1.01)),
          "far correction lost its rotation bound");
  require(far(pose(0.19)) && far(pose(0, 0, 0.049)) &&
              !far(pose(0.201)) && !far(pose(0, 0, 0.051)),
          "far correction lost the option-B origin bounds");
  require(!carve.carvedNear({{"carved", turned(0, 0.99)}}, &boundary_robot),
          "a keyframe within 20m bypassed its corner bounds");
  for (const double distance : {20.0001, 40.0})
  {
    const auto robot = pose(distance);
    const auto degrees = std::atan(0.2 / distance) * 180.0 / M_PI;
    require(carve.carvedNear({{"carved", turned(0, degrees * 0.99)}}, &robot),
            "far rotation below the displacement bound rebuilt unnecessarily");
    require(!carve.carvedNear({{"carved", turned(0, degrees * 1.01)}}, &robot),
            "far rotation exceeded 0.2m ray displacement at the robot");
  }
  std::filesystem::remove_all(root);
  return 0;
}
