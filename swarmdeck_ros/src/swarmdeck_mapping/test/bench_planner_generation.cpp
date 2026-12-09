// bench_planner_generation SNAPSHOT CHUNKS_DIR OUT_DIR [COPIES] [FRAMES_PER_GENERATION]
//
// Replays an archived robot snapshot into the planner accumulator one
// generation at a time, as PersistentMolaRuntime::apply does for an appended
// generation (copy the resident accumulator, append the new keyframes, take
// the snapshot, write the SDMGRID1 artifact), and prints the cost of each
// step against the map's size. COPIES > 1 replays the mission again shifted
// 1000 m east per copy (later stamps), to reach maps larger than one robot
// explores. The largest product of each copy is left in OUT_DIR.
#include <swarmdeck_mapping/planner_map.hpp>
#include <swarmdeck_mapping/snapshot_io.hpp>

#include <cstring>
#include <fstream>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

using namespace swarmdeck_mapping;
using Clock = std::chrono::steady_clock;

static double since(Clock::time_point t)
{
  return std::chrono::duration<double>(Clock::now() - t).count();
}

// The SDMGRID1 layout without the 2,000,000-voxel record check, for products
// larger than writeNativePlannerGrid admits (bench input for MGG only).
static void writeRaw(const NativePlannerGrid& grid, const std::filesystem::path& path)
{
  std::ofstream o(path, std::ios::binary);
  const std::string meta = "{\"bench\":true,\"occupied_count\":" + std::to_string(grid.occupied.size()) +
      ",\"free_count\":" + std::to_string(grid.free.size()) + ",\"surface_count\":" +
      std::to_string(grid.surfaces.size()) + ",\"resolution_m\":0.2}";
  o.write("SDMGRID1", 8);
  const std::uint32_t n = meta.size();
  o.write(reinterpret_cast<const char*>(&n), 4);
  o.write(meta.data(), n);
  for (const auto* cells : {&grid.occupied, &grid.free})
    for (const auto& v : *cells) o.write(reinterpret_cast<const char*>(&v), 24);
  for (const auto& s : grid.surfaces) o.write(reinterpret_cast<const char*>(&s), 24);
}

int main(int argc, char** argv)
{
  if (argc < 4) { std::fprintf(stderr, "usage: SNAPSHOT CHUNKS OUT [COPIES] [FRAMES]\n"); return 2; }
  const std::filesystem::path snapshot_path = argv[1], chunks = argv[2], out = argv[3];
  const int copies = argc > 4 ? std::stoi(argv[4]) : 1;
  const std::size_t per_generation = argc > 5 ? std::stoul(argv[5]) : 4;
  const auto parsed = parseComponentSnapshot(
      snapshot_path, boundedFileSha256(snapshot_path), kMaxSnapshotBytes, kMaxSubmapsPerMap,
      kMaxChunksPerMap, 64 * kMaxPointsPerMap);
  std::vector<const ParsedSubmap*> order;
  for (const auto& frame : parsed.submaps) order.push_back(&frame);
  std::sort(order.begin(), order.end(), [](auto* a, auto* b) { return a->observed_at_ns < b->observed_at_ns; });
  std::printf("keyframes %zu\n", order.size());
  PlannerGridLimits limits;
  limits.max_voxels = 64'000'000;
  limits.max_points = 64 * kMaxPointsPerMap;
  limits.max_build_s = 600;
  auto resident = std::make_shared<NativePlannerAccumulator>(limits);
  std::filesystem::create_directories(out);
  const std::uint64_t span = order.back()->observed_at_ns - order.front()->observed_at_ns + 1;
  std::printf("copy gen voxels_k  copy_s append_s snapshot_s write_s total_s\n");
  std::size_t generation = 0;
  for (int copy = 0; copy < copies; ++copy)
  {
    std::shared_ptr<const NativePlannerGrid> grid;
    for (std::size_t begin = 0; begin < order.size(); begin += per_generation)
    {
      const auto end = std::min(order.size(), begin + per_generation);
      const auto started = Clock::now();
      auto next = std::make_shared<NativePlannerAccumulator>(*resident);
      const double copy_s = since(started);
      auto t = Clock::now();
      std::vector<SubmapInput> frames;
      for (std::size_t i = begin; i < end; ++i)
      {
        auto frame = loadRawSubmap(*order[i], chunks, kMaxPointsPerMap);
        frame.external_id += "#" + std::to_string(copy);
        frame.T_component_submap[3] += 1000.0 * copy;
        frame.observed_at_ns += span * copy;
        frames.push_back(std::move(frame));
      }
      for (const auto& frame : frames) next->endpoints(frame);
      for (const auto& frame : frames) next->rays(frame, kPlannerRayStepsPerKeyframe);
      const double append_s = since(t);
      t = Clock::now();
      SolutionVersion version = parsed.graph_version;
      grid = next->snapshot(version, parsed.identity);
      const double snapshot_s = since(t);
      double write_s = 0;
      const bool sample = (generation % 25) == 0 || end == order.size();
      if (sample)
      {
        t = Clock::now();
        const auto path = out / ("gen-" + std::to_string(generation) + ".sdpg");
        std::filesystem::remove(path);
        // The real writer (with its SHA-256) up to its 2,000,000-voxel limit.
        if (grid->occupied.size() + grid->free.size() <= kMaxPlannerProductVoxels)
          writeNativePlannerGrid(*grid, path, 4ULL << 30, kMaxPlannerMetadataBytes, ~std::size_t{0});
        else
          writeRaw(*grid, path);
        write_s = since(t);
        if (end != order.size()) std::filesystem::remove(path);
        std::printf("%d %zu %zu %.3f %.3f %.3f %.3f %.3f\n", copy, generation,
                    (grid->occupied.size() + grid->free.size()) / 1000, copy_s, append_s,
                    snapshot_s, write_s, since(started));
        std::fflush(stdout);
      }
      resident = next;
      ++generation;
    }
  }
  return 0;
}
