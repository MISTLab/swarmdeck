#include <swarmdeck_mapping/persistent_mola_runtime.hpp>
#include <swarmdeck_mapping/snapshot_io.hpp>

#include <openssl/evp.h>
#include <nlohmann/json.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace swarmdeck_mapping
{
// Deterministic blocked task, so release is tested while a rebuild is running.
struct PersistentMolaRuntimeTestAccess
{
  static void block(PersistentMolaRuntime& runtime, std::shared_future<void> gate)
  {
    auto job = std::make_shared<PersistentMolaRuntime::PlannerRebuild>();
    job->result = std::async(std::launch::async, [gate]() {
      gate.wait();
      return std::make_shared<NativePlannerAccumulator>(PlannerGridLimits{});
    }).share();
    job->reserved_units = 1;
    runtime.resident_points_ += 1;
    runtime.planner_rebuilds_.push_back(job);
    runtime.contexts_.at("peer/fast").rebuild = job;
  }
  static void holdRebuild(PersistentMolaRuntime& runtime, const std::string& map_id,
                          std::shared_future<void> gate)
  {
    auto job = runtime.contexts_.at(map_id).rebuild;
    auto result = job->result.get();
    job->result = std::async(std::launch::async, [gate, result]() {
      gate.wait();
      return result;
    }).share();
  }
  static bool holdClippedRebuild(PersistentMolaRuntime& runtime, const std::string& map_id,
                                 std::shared_future<void> gate)
  {
    auto& context = runtime.contexts_.at(map_id);
    auto job = context.rebuild;
    if (!job) return false;
    // Park even a failed clipped-budget task before the runtime consumes it.
    // Preserve its real reservation; no worker can finish during the next apply.
    job->result.wait();
    job->result = std::async(std::launch::async, [gate, planner = context.planner]() {
      gate.wait();
      return planner;
    }).share();
    return true;
  }
  static void failRebuildBudget(PersistentMolaRuntime& runtime, const std::string& map_id)
  {
    auto job = runtime.contexts_.at(map_id).rebuild;
    job->result.wait();
    std::promise<std::shared_ptr<NativePlannerAccumulator>> failed;
    failed.set_exception(std::make_exception_ptr(
        std::length_error("planner rebuild exceeds reserved resident budget")));
    job->result = failed.get_future().share();
  }
  static std::weak_ptr<NativePlannerAccumulator> rebuildResult(
      PersistentMolaRuntime& runtime, const std::string& map_id)
  { return runtime.contexts_.at(map_id).rebuild->result.get(); }
  static bool installedAccountingExact(const PersistentMolaRuntime& runtime,
                                       const std::string& map_id)
  {
    const auto& context = runtime.contexts_.at(map_id);
    return runtime.planner_rebuilds_.empty() && !context.rebuild &&
           runtime.resident_points_ == context.planner->residentUnits() + context.point_count;
  }
  static auto retryAfter(const PersistentMolaRuntime& runtime, const std::string& map_id)
  { return runtime.contexts_.at(map_id).planner_rebuild_retry_after; }
  static void expireBackoff(PersistentMolaRuntime& runtime, const std::string& map_id)
  { runtime.contexts_.at(map_id).planner_rebuild_retry_after -= std::chrono::seconds(61); }
  static std::size_t reserved(const PersistentMolaRuntime& runtime)
  { return runtime.resident_points_; }
  static std::size_t cancelAndReap(PersistentMolaRuntime& runtime)
  {
    auto job = runtime.contexts_.at("peer/fast").rebuild;
    job->cancelled->store(true);
    job->result.wait();
    runtime.reapPlannerRebuilds();
    // A failed structural publication can leave the retired job in its old
    // context. Later result handling must not release its reservation twice.
    return job->reserved_units;
  }
};
}

namespace
{
using json = nlohmann::json;

void require(const bool condition, const char* message)
{
  if (!condition) throw std::runtime_error(message);
}

std::string sha256(const std::string& bytes)
{
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
  unsigned int length = 0;
  require(
      EVP_Digest(bytes.data(), bytes.size(), digest.data(), &length, EVP_sha256(), nullptr) == 1 &&
          length == 32,
      "SHA-256 failed");
  std::ostringstream text;
  text << std::hex << std::setfill('0');
  for (unsigned int index = 0; index < length; ++index)
    text << std::setw(2) << static_cast<unsigned int>(digest[index]);
  return text.str();
}

json pose(const double x)
{
  return json::array(
      {json::array({1, 0, 0, x}), json::array({0, 1, 0, 0}),
       json::array({0, 0, 1, 0}), json::array({0, 0, 0, 1})});
}

std::vector<std::uint8_t> xyzChunk(const float x)
{
  std::vector<std::uint8_t> bytes{'S', 'D', 'X', 'Y', 'Z', '1', 0, 0,
                                  1,   0,   0,   0,   0,   0,   0, 0};
  for (const float value : {x, 0.0F, 0.0F})
  {
    std::uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    for (std::size_t shift = 0; shift < 32; shift += 8)
      bytes.push_back(static_cast<std::uint8_t>(bits >> shift));
  }
  return bytes;
}

std::string writeChunk(const std::filesystem::path& directory, const float x)
{
  const auto bytes = xyzChunk(x);
  const auto digest = sha256(std::string(
      reinterpret_cast<const char*>(bytes.data()), bytes.size()));
  std::ofstream output(directory / digest, std::ios::binary);
  output.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
  return digest;
}

// A chunk of `count` floor points along a 41 m line from `x_offset`; the
// line keeps the voxel count small so only the point budget is exercised.
std::string writeChunkPoints(
    const std::filesystem::path& directory, const std::size_t count,
    const float x_offset)
{
  std::vector<std::uint8_t> bytes{'S', 'D', 'X', 'Y', 'Z', '1', 0, 0};
  for (std::size_t shift = 0; shift < 64; shift += 8)
    bytes.push_back(static_cast<std::uint8_t>(
        (static_cast<std::uint64_t>(count) >> shift) & 0xffU));
  bytes.reserve(16 + 12 * count);
  for (std::size_t index = 0; index < count; ++index)
  {
    const float x = x_offset + 0.01F * static_cast<float>(index % 4096);
    for (const float value : {x, 0.0F, 0.0F})
    {
      std::uint32_t bits = 0;
      std::memcpy(&bits, &value, sizeof(bits));
      for (std::size_t shift = 0; shift < 32; shift += 8)
        bytes.push_back(static_cast<std::uint8_t>(bits >> shift));
    }
  }
  const auto digest = sha256(std::string(
      reinterpret_cast<const char*>(bytes.data()), bytes.size()));
  std::ofstream output(directory / digest, std::ios::binary);
  output.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
  return digest;
}

// One submap whose chunks are `(digest, point_count)` pairs.
std::string writeChunkedSnapshot(
    const std::filesystem::path& path,
    const std::vector<std::pair<std::string, std::size_t>>& chunks,
    const char snapshot_digit)
{
  json chunk_list = json::array();
  json digests = json::array();
  for (const auto& [digest, count] : chunks)
  {
    chunk_list.push_back(
        {{"sha256", digest},
         {"encoding", "application/vnd.swarmdeck.xyz-f32.v1"},
         {"size_bytes", 16 + 12 * count},
         {"bounds", json::array({json::array({0, 0, 0}), json::array({100, 1, 1})})},
         {"point_count", count}});
    digests.push_back(digest);
  }
  const std::string stable_id = "robot/session/submap/0";
  const json geometry_members =
      json::array({json::array({stable_id, 0, digests})});
  const json graph{{"component_id", "component:test"}, {"epoch", 1}, {"revision", 0}};
  const json submap{
      {"submap_id", {{"robot_id", "robot"}, {"session_id", "session"}, {"seq", 0}}},
      {"geometry_revision", 0},
      {"pose_revision", graph},
      {"T_component_submap", pose(0)},
      {"keyframes", json::array({"robot/session/keyframe/0"})},
      {"chunks", chunk_list},
      {"bounds", json::array({json::array({0, 0, 0}), json::array({100, 1, 1})})},
      {"resolution_m", 0.2},
      {"observed_at_ns", 100},
      {"sensor_origins", json::array({json::array({0, 0, 0.5})})},
      {"ray_evidence",
       {{"return_semantics", "first_return"},
        {"deskew", "deskewed"},
        {"origin_association", "single_capture"}}}};
  const json manifest{
      {"map_id", "onboard"},
      {"layer_id", "persistent_geometry"},
      {"frame_id", "component_test"},
      {"graph_revision", graph},
      {"geometry_revision", sha256(geometry_members.dump())},
      {"submaps", json::array({submap})},
      {"chunks", chunk_list},
      {"tombstones", json::array()}};
  const json snapshot{
      {"schema", "swarmdeck.autonomy.v1"},
      {"snapshot_id", std::string(64, snapshot_digit)},
      {"generated_at_ns", 100},
      {"manifests", json::array({manifest})}};
  std::ofstream output(path, std::ios::binary);
  output << snapshot.dump();
  output.close();
  return swarmdeck_mapping::boundedFileSha256(path);
}

std::string writeSnapshot(
    const std::filesystem::path& path, const std::string& chunk_digest,
    const std::uint64_t revision, const double x, const char snapshot_digit)
{
  const json chunk{
      {"sha256", chunk_digest},
      {"encoding", "application/vnd.swarmdeck.xyz-f32.v1"},
      {"size_bytes", 28},
      {"bounds", json::array({json::array({0, 0, 0}), json::array({1, 1, 1})})},
      {"point_count", 1}};
  const json submap_id{
      {"robot_id", "robot"}, {"session_id", "session"}, {"seq", 0}};
  const std::string stable_id = "robot/session/submap/0";
  const json geometry_members = json::array(
      {json::array({stable_id, 0, json::array({chunk_digest})})});
  const auto geometry_revision = sha256(geometry_members.dump());
  const json graph{
      {"component_id", "component:test"}, {"epoch", 1}, {"revision", revision}};
  const json submap{
      {"submap_id", submap_id},
      {"geometry_revision", 0},
      {"pose_revision", graph},
      {"T_component_submap", pose(x)},
      {"keyframes", json::array({"robot/session/keyframe/0"})},
      {"chunks", json::array({chunk})},
      {"bounds", json::array({json::array({0, 0, 0}), json::array({1, 1, 1})})},
      {"resolution_m", 0.2},
      {"observed_at_ns", 100},
      {"sensor_origins", json::array({json::array({0, 0, 0})})},
      {"ray_evidence",
       {{"return_semantics", "first_return"},
        {"deskew", "deskewed"},
        {"origin_association", "single_capture"}}}};
  const json manifest{
      {"map_id", "onboard"},
      {"layer_id", "persistent_geometry"},
      {"frame_id", "component_test"},
      {"graph_revision", graph},
      {"geometry_revision", geometry_revision},
      {"submaps", json::array({submap})},
      {"chunks", json::array({chunk})},
      {"tombstones", json::array()}};
  const json snapshot{
      {"schema", "swarmdeck.autonomy.v1"},
      {"snapshot_id", std::string(64, snapshot_digit)},
      {"generated_at_ns", 100},
      {"manifests", json::array({manifest})}};
  std::ofstream output(path, std::ios::binary);
  output << snapshot.dump();
  output.close();
  return swarmdeck_mapping::boundedFileSha256(path);
}

std::string writeEmptySnapshot(
    const std::filesystem::path& path, const std::uint64_t revision,
    const char snapshot_digit)
{
  const json manifest{
      {"map_id", "onboard"},
      {"layer_id", "persistent_geometry"},
      {"frame_id", "component_test"},
      {"graph_revision",
       {{"component_id", "component:test"}, {"epoch", 1}, {"revision", revision}}},
      {"geometry_revision", sha256(json::array().dump())},
      {"submaps", json::array()},
      {"chunks", json::array()},
      {"tombstones", json::array({"robot/session/submap/0:retracted"})}};
  const json snapshot{
      {"schema", "swarmdeck.autonomy.v1"},
      {"snapshot_id", std::string(64, snapshot_digit)},
      {"generated_at_ns", 100},
      {"manifests", json::array({manifest})}};
  std::ofstream output(path, std::ios::binary);
  output << snapshot.dump();
  output.close();
  return swarmdeck_mapping::boundedFileSha256(path);
}

// The JSON metadata of an SDMGRID1 planner product.
json plannerMetadata(const std::filesystem::path& path)
{
  std::ifstream product(path, std::ios::binary);
  product.seekg(8);
  std::array<unsigned char, 4> length{};
  product.read(reinterpret_cast<char*>(length.data()), length.size());
  const std::uint32_t size = length[0] | (length[1] << 8) |
                             (length[2] << 16) | (length[3] << 24);
  std::string metadata(size, '\0');
  product.read(metadata.data(), metadata.size());
  return json::parse(metadata);
}

json manifestFrom(const std::filesystem::path& path)
{
  std::ifstream input(path);
  json snapshot;
  input >> snapshot;
  return snapshot.at("manifests").front();
}

std::string writePeerSnapshot(
    const std::filesystem::path& path, const std::vector<json>& manifests,
    const std::uint64_t generated_at_ns)
{
  json canonical = json::array();
  json nested = json::array();
  for (auto manifest : manifests)
  {
    manifest.erase("schema");
    nested.push_back(manifest);
    manifest["schema"] = "swarmdeck.autonomy.v1";
    canonical.push_back(std::move(manifest));
  }
  const json snapshot{
      {"schema", "swarmdeck.autonomy.v1"},
      {"snapshot_id", sha256(canonical.dump())},
      {"generated_at_ns", generated_at_ns},
      {"manifests", nested}};
  std::ofstream output(path, std::ios::binary);
  output << snapshot.dump();
  output.close();
  return swarmdeck_mapping::boundedFileSha256(path);
}
}  // namespace

int main()
{
  const auto root = std::filesystem::temp_directory_path() /
                    ("swarmdeck-mola-runtime-" + std::to_string(
                         std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(root / "chunks");
  try
  {
    const auto chunk0 = writeChunk(root / "chunks", 0.0F);
    const auto chunk1 = writeChunk(root / "chunks", 1.0F);
    swarmdeck_mapping::PersistentMolaRuntime runtime;

    const auto source0 = writeSnapshot(root / "snapshot0.json", chunk0, 0, 0, 'a');
    // Four distinct 5 cm metric voxels, but one 20 cm planner voxel. The
    // metric budget must coarsen, not freeze the independent planner product.
    auto compact_manifest = manifestFrom(root / "snapshot0.json");
    const auto frame_template = compact_manifest["submaps"][0];
    compact_manifest["submaps"] = json::array();
    json members = json::array();
    for (int i = 0; i < 4; ++i)
    {
      auto frame = frame_template;
      frame["submap_id"]["seq"] = i;
      frame["keyframes"] = json::array({"robot/session/keyframe/" + std::to_string(i)});
      frame["T_component_submap"] = pose(0.01 + i * 0.05);
      compact_manifest["submaps"].push_back(frame);
      members.push_back(json::array({"robot/session/submap/" + std::to_string(i),
                                    0, json::array({chunk0})}));
    }
    compact_manifest["geometry_revision"] = sha256(members.dump());
    const auto compact_sha = writePeerSnapshot(
        root / "compact.json", {compact_manifest}, 100);
    swarmdeck_mapping::RuntimeLimits compact_limits;
    compact_limits.max_points_per_map = 2;
    swarmdeck_mapping::PersistentMolaRuntime compact_runtime(compact_limits);
    const auto compact = compact_runtime.apply(
        {"compact", "peer/compact", swarmdeck_mapping::ApplyMode::Replace,
         root / "compact.json", compact_sha, root / "chunks",
         root / "compact.metricmap", {}, root / "compact.sdpg"});
    require(compact.point_count == 2 && compact.snapshot.compaction_resolution_m == 0.1,
            "metric cells above the budget did not coarsen");
    require(compact.planner_output_size_bytes > 0,
            "coarsened metric map did not publish its planner product");
    swarmdeck_mapping::PersistentMolaRuntime full_runtime;
    const auto full = full_runtime.apply(
        {"full", "peer/full", swarmdeck_mapping::ApplyMode::Replace,
         root / "compact.json", compact_sha, root / "chunks",
         root / "full.metricmap", {}, root / "full.sdpg"});
    require(full.point_count == 4 &&
                full.planner_output_sha256 == compact.planner_output_sha256,
            "metric coarsening changed the full-resolution planner evidence");
    compact_manifest["graph_revision"]["revision"] = 1;
    // A pose-only correction reloads raw geometry, but must not refine again.
    for (auto& frame : compact_manifest["submaps"])
    {
      frame["T_component_submap"] = pose(0.01);
      frame["pose_revision"] = compact_manifest["graph_revision"];
    }
    const auto corrected_sha = writePeerSnapshot(
        root / "compact-corrected.json", {compact_manifest}, 101);
    const auto compact_corrected = compact_runtime.apply(
        {"corrected", "peer/compact", swarmdeck_mapping::ApplyMode::PoseOnly,
         root / "compact-corrected.json", corrected_sha, root / "chunks",
         root / "corrected.metricmap", {}, root / "corrected.sdpg"});
    require(compact_corrected.snapshot.compaction_resolution_m == 0.1,
            "metric resolution oscillated after a correction");
    swarmdeck_mapping::PersistentMolaRuntime restarted_runtime;
    const auto restarted = restarted_runtime.apply(
        {"restart", "peer/compact", swarmdeck_mapping::ApplyMode::Replace,
         root / "compact-corrected.json", corrected_sha, root / "chunks",
         root / "restarted.metricmap", {}, root / "restarted.sdpg", 0.1});
    require(restarted.snapshot.compaction_resolution_m == 0.1,
            "metric resolution was lost on runtime restart");
    const auto duplicate_compact = restarted_runtime.apply(
        {"duplicate", "peer/compact", swarmdeck_mapping::ApplyMode::Replace,
         root / "compact-corrected.json", corrected_sha, root / "chunks",
         root / "duplicate-compact.metricmap", {}, root / "duplicate-compact.sdpg", 1.6});
    require(duplicate_compact.snapshot.compaction_resolution_m == 0.1,
            "restart hint relabeled a resident duplicate at another resolution");
    for (int i = 4; i < 6; ++i)
    {
      auto frame = frame_template;
      frame["submap_id"]["seq"] = i;
      frame["keyframes"] = json::array({"robot/session/keyframe/" + std::to_string(i)});
      frame["T_component_submap"] = pose(0.11 + (i - 4) * 0.1);
      compact_manifest["submaps"].push_back(frame);
      members.push_back(json::array({"robot/session/submap/" + std::to_string(i),
                                    0, json::array({chunk0})}));
    }
    compact_manifest["geometry_revision"] = sha256(members.dump());
    compact_manifest["graph_revision"]["revision"] = 2;
    for (auto& frame : compact_manifest["submaps"])
      frame["pose_revision"] = compact_manifest["graph_revision"];
    const auto compact_append_sha = writePeerSnapshot(root / "compact-append.json", {compact_manifest}, 102);
    const auto compact_appended = compact_runtime.apply(
        {"append", "peer/compact", swarmdeck_mapping::ApplyMode::Replace,
         root / "compact-append.json", compact_append_sha, root / "chunks",
         root / "compact-append.metricmap", {}, root / "compact-append.sdpg"});
    require(compact_appended.snapshot.compaction_resolution_m == 0.2 && compact_appended.point_count == 2,
            "append-only reuse did not coarsen again at the budget");
    // A subsequent planner-cap refusal must not change even the metric
    // resolution of the last successfully committed native snapshot.
    compact_manifest["graph_revision"]["revision"] = 3;
    for (auto& frame : compact_manifest["submaps"])
      frame["pose_revision"] = compact_manifest["graph_revision"];
    compact_manifest["submaps"][5]["T_component_submap"] = pose(1.0);
    // Changed capture evidence forces a synchronous, transactional rebuild.
    compact_manifest["submaps"][5]["observed_at_ns"] = 200;
    compact_manifest["submaps"][4]["T_component_submap"] = pose(0.3);
    const auto refused_sha = writePeerSnapshot(root / "refused.json", {compact_manifest}, 103);
    bool planner_refused = false;
    try
    {
      compact_runtime.apply(
          {"refused", "peer/compact", swarmdeck_mapping::ApplyMode::Replace,
           root / "refused.json", refused_sha, root / "chunks",
           root / "refused.metricmap", {}, root / "refused.sdpg"});
    }
    catch (const swarmdeck_mapping::RuntimeError& error)
    {
      planner_refused = std::string(error.what()).find("planner materialized") != std::string::npos;
    }
    require(planner_refused &&
                compact_runtime.currentSnapshot("peer/compact")->compaction_resolution_m == 0.2 &&
                !std::filesystem::exists(root / "refused.metricmap"),
            "failed planner build changed the published metric product");
    auto sparse = swarmdeck_mapping::parseComponentSnapshot(
        root / "compact.json", compact_sha);
    for (std::size_t i = 0; i < sparse.submaps.size(); ++i)
      sparse.submaps[i].T_component_submap[3] = 100.0 * i;
    bool bounded_coarsening = false;
    try { (void)swarmdeck_mapping::loadGeometry(sparse, root / "chunks", 2); }
    catch (const std::length_error& e)
    { bounded_coarsening = std::string(e.what()).find("maximum resolution") != std::string::npos; }
    require(bounded_coarsening, "metric coarsening did not stop at its resolution bound");

    (void)writeSnapshot(root / "partial-evidence.json", chunk1, 0, 0, '8');
    json partial_evidence;
    std::ifstream(root / "partial-evidence.json") >> partial_evidence;
    partial_evidence["manifests"][0]["submaps"][0]["ray_evidence"] =
        {{"return_semantics", "first_return"}};
    {
      std::ofstream output(root / "partial-evidence.json", std::ios::binary);
      output << partial_evidence.dump();
    }
    const auto partial_sha = swarmdeck_mapping::boundedFileSha256(
        root / "partial-evidence.json");
    const auto partial = swarmdeck_mapping::parseComponentSnapshot(
        root / "partial-evidence.json", partial_sha);
    require(!partial.submaps.front().ray_evidence_qualified,
            "partial ray evidence was treated as qualified");
    swarmdeck_mapping::MolaSubmapBridge partial_bridge;
    partial_bridge.replaceGeometrySnapshot(
        swarmdeck_mapping::loadGeometry(partial, root / "chunks"),
        partial.graph_version, partial.canonical_metadata_json, partial.identity);
    const auto partial_grid = swarmdeck_mapping::buildNativePlannerGrid(
        *partial_bridge.currentSnapshot());
    require(!partial_grid->occupied.empty() && partial_grid->free.empty(),
            "partial ray evidence did not remain occupied-only");
    partial_evidence["manifests"][0]["submaps"][0]["ray_evidence"]["deskew"] = "not_required";
    partial_evidence["manifests"][0]["submaps"][0]["ray_evidence"]["origin_association"] = "single_capture";
    {
      std::ofstream output(root / "instantaneous.json", std::ios::binary);
      output << partial_evidence.dump();
    }
    const auto instantaneous = swarmdeck_mapping::parseComponentSnapshot(
        root / "instantaneous.json",
        swarmdeck_mapping::boundedFileSha256(root / "instantaneous.json"));
    require(instantaneous.submaps.front().ray_evidence_qualified,
            "instantaneous first-return capture was not qualified");
    swarmdeck_mapping::MolaSubmapBridge instantaneous_bridge;
    instantaneous_bridge.replaceGeometrySnapshot(
        swarmdeck_mapping::loadGeometry(instantaneous, root / "chunks"),
        instantaneous.graph_version, instantaneous.canonical_metadata_json,
        instantaneous.identity);
    require(!swarmdeck_mapping::buildNativePlannerGrid(
                 *instantaneous_bridge.currentSnapshot())->free.empty(),
            "instantaneous first-return capture produced no measured free space");
    const auto first = runtime.apply(
        {"request-0", "peer/component", swarmdeck_mapping::ApplyMode::Replace,
         root / "snapshot0.json", source0, root / "chunks", root / "map0.metricmap",
         {}, root / "map0.sdmgrid"});
    require(first.result == "replaced", "initial geometry was not replaced");
    require(first.point_count == 1, "initial point count is wrong");
    require(first.planner_output_size_bytes > 0 &&
                first.planner_output_sha256.size() == 64 &&
                std::filesystem::exists(root / "map0.sdmgrid"),
            "initial planner product was not installed");
    const auto held = first.snapshot.geometry_map;
    auto provider = runtime.provider("peer/component");
    require(static_cast<bool>(provider), "runtime exposes no MOLA provider");
    std::size_t publications = 0;
    provider->subscribeToMapUpdates(
        [&publications, &runtime](const mola::MapSourceBase::MapUpdate& update) {
          require(
              static_cast<bool>(runtime.currentSnapshot("peer/component")),
              "MapSource callback deadlocked or could not inspect runtime snapshot");
          require(update.reference_frame == "component_test", "source frame_id was changed");
          ++publications;
        });
    // MOLA immediately replays the cached last map to a late subscriber.
    publications = 0;

    // Corrections rebuild from immutable measurements: a compacted representative
    // cannot recover endpoints previously hidden by an overlapping keyframe.
    const auto source1 = writeSnapshot(root / "snapshot1.json", chunk0, 1, 5, 'b');
    const auto corrected = runtime.apply(
        {"request-1", "peer/component", swarmdeck_mapping::ApplyMode::PoseOnly,
         root / "snapshot1.json", source1, root / "chunks", root / "map1.metricmap",
         {}, root / "map1.sdmgrid"});
    require(corrected.point_count == 1, "pose correction changed geometry count");
    require(corrected.planner_output_size_bytes > 0,
            "pose-only correction did not export resident planner geometry");
    require(
        corrected.snapshot.geometry_map->keyframePoses().at(0).x() == 5,
        "corrected pose is absent");
    require(held->keyframePoses().at(0).x() == 0, "held snapshot was mutated");
    require(publications == 1, "correction did not publish once");

    // A geometry replacement at the same graph revision is legal when the
    // pose solution agrees. It coherently drops the prior keyframe contents.
    const auto source2 = writeSnapshot(root / "snapshot2.json", chunk1, 1, 5, 'c');
    const auto replaced = runtime.apply(
        {"request-2", "peer/component", swarmdeck_mapping::ApplyMode::Replace,
         root / "snapshot2.json", source2, root / "chunks", root / "map2.metricmap"});
    require(replaced.result == "replaced", "same-graph geometry replacement failed");
    require(publications == 2, "replacement did not publish once");

    const auto conflict_source =
        writeSnapshot(root / "conflict.json", chunk1, 1, 6, 'f');
    bool rejected = false;
    try
    {
      runtime.apply(
          {"request-conflict", "peer/component", swarmdeck_mapping::ApplyMode::Replace,
           root / "conflict.json", conflict_source, root / "chunks",
           root / "conflict.metricmap"});
    }
    catch (const swarmdeck_mapping::RuntimeError& error)
    {
      rejected = error.code() == swarmdeck_mapping::RuntimeErrorCode::Conflict;
    }
    require(rejected, "same-graph conflicting common pose was accepted");
    require(publications == 2, "conflicting common pose published a map");

    const auto empty_source = writeEmptySnapshot(root / "empty.json", 1, '9');
    const auto retracted = runtime.apply(
        {"request-retract", "peer/component", swarmdeck_mapping::ApplyMode::Replace,
         root / "empty.json", empty_source, root / "chunks", root / "empty.metricmap"});
    require(retracted.point_count == 0, "same-graph retraction retained geometry");
    require(retracted.snapshot.submap_poses.empty(), "retraction retained membership");
    const auto readded = runtime.apply(
        {"request-readd", "peer/component", swarmdeck_mapping::ApplyMode::Replace,
         root / "snapshot2.json", source2, root / "chunks", root / "map2b.metricmap"});
    require(readded.point_count == 1, "same-graph addition did not restore geometry");
    require(publications == 4, "same-graph membership replacements did not publish");

    rejected = false;
    const auto stale_source = writeSnapshot(root / "stale.json", chunk1, 0, 0, 'd');
    try
    {
      runtime.apply(
          {"request-stale", "peer/component", swarmdeck_mapping::ApplyMode::PoseOnly,
           root / "stale.json", stale_source, root / "chunks", root / "stale.metricmap"});
    }
    catch (const swarmdeck_mapping::RuntimeError& error)
    {
      rejected = error.code() == swarmdeck_mapping::RuntimeErrorCode::Stale;
    }
    require(rejected, "stale request was not classified and rejected");
    require(publications == 4, "stale request published a map");

    // Artifact failure happens in the bridge's pre-commit hook. The revision
    // remains available for a clean retry and no success publication leaks.
    const auto source3 = writeSnapshot(root / "snapshot3.json", chunk1, 2, 8, 'e');
    std::ofstream(root / "occupied.metricmap") << "occupied";
    rejected = false;
    try
    {
      runtime.apply(
          {"request-fail", "peer/component", swarmdeck_mapping::ApplyMode::PoseOnly,
           root / "snapshot3.json", source3, root / "chunks", root / "occupied.metricmap"});
    }
    catch (const swarmdeck_mapping::RuntimeError& error)
    {
      rejected = error.code() == swarmdeck_mapping::RuntimeErrorCode::Io;
    }
    require(rejected, "artifact failure was not rejected");
    require(runtime.currentSnapshot("peer/component")->graph_version.revision == 1,
            "failed request consumed the graph revision");
    require(publications == 4, "failed request published success");
    std::filesystem::remove(root / "occupied.metricmap");
    const auto recovered = runtime.apply(
        {"request-retry", "peer/component", swarmdeck_mapping::ApplyMode::PoseOnly,
         root / "snapshot3.json", source3, root / "chunks", root / "map3.metricmap"});
    require(publications == 5, "recovered request did not publish once");

    require(runtime.release("peer/component"), "resident map was not released");
    require(!runtime.currentSnapshot("peer/component"), "released map remains visible");

    // A subscriber may invalidate its context synchronously. Publication does
    // not hold either the registry or mutation mutex.
    runtime.apply(
        {"request-callback-base", "peer/release", swarmdeck_mapping::ApplyMode::Replace,
         root / "snapshot2.json", source2, root / "chunks", {}});
    auto releasing_provider = runtime.provider("peer/release");
    bool callback_released = false;
    std::size_t release_callbacks = 0;
    releasing_provider->subscribeToMapUpdates(
        [&runtime, &callback_released, &release_callbacks](
            const mola::MapSourceBase::MapUpdate&) {
          if (++release_callbacks > 1)
            callback_released = runtime.release("peer/release");
        });
    runtime.apply(
        {"request-callback-update", "peer/release", swarmdeck_mapping::ApplyMode::PoseOnly,
         root / "snapshot3.json", source3, root / "chunks", {}});
    require(callback_released, "MapSource callback could not release its runtime context");
    require(!runtime.provider("peer/release"), "callback-released context remains registered");

    // An embedded owner may select its component from a whole-peer snapshot.
    // A source change confined to another component is a semantic duplicate
    // and must not read the selected component's resident chunks again.
    auto selected_manifest = manifestFrom(root / "snapshot2.json");
    auto unrelated_manifest = selected_manifest;
    unrelated_manifest["graph_revision"]["component_id"] = "component:other";
    unrelated_manifest["frame_id"] = "component_other";
    unrelated_manifest["submaps"][0]["pose_revision"]["component_id"] =
        "component:other";
    const auto peer0_sha = writePeerSnapshot(
        root / "peer0.json", {selected_manifest, unrelated_manifest}, 200);
    swarmdeck_mapping::PersistentMolaRuntime selection_runtime;
    const auto selected = selection_runtime.apply(
        {"request-select", "whole-peer/component", swarmdeck_mapping::ApplyMode::Auto,
         root / "peer0.json", peer0_sha, root / "chunks", {}, "component:test"});
    require(selected.result == "replaced", "whole-peer component was not selected");
    const auto first_source_id = selected.snapshot.identity.source_snapshot_id;

    unrelated_manifest["graph_revision"]["revision"] = 2;
    unrelated_manifest["submaps"][0]["pose_revision"]["revision"] = 2;
    const auto peer1_sha = writePeerSnapshot(
        root / "peer1.json", {selected_manifest, unrelated_manifest}, 300);
    std::filesystem::remove(root / "chunks" / chunk1);
    const auto unchanged = selection_runtime.apply(
        {"request-unrelated", "whole-peer/component", swarmdeck_mapping::ApplyMode::Auto,
         root / "peer1.json", peer1_sha, root / "chunks", {}, "component:test"});
    require(unchanged.result == "duplicate", "unrelated component rebuilt selected geometry");
    require(
        unchanged.snapshot.identity.source_snapshot_id != first_source_id,
        "whole-source snapshot identity was not refreshed");
    require(
        unchanged.snapshot.identity.source_sha256 == peer1_sha,
        "whole-source SHA was not retained exactly");

    swarmdeck_mapping::PersistentMolaRuntime incremental;
    incremental.apply(
        {"append-base", "peer/append", swarmdeck_mapping::ApplyMode::Auto,
         root / "snapshot0.json", source0, root / "chunks", {}, {},
         root / "append-base.sdmgrid"});
    auto appended_manifest = manifestFrom(root / "snapshot0.json");
    auto added = appended_manifest["submaps"][0];
    added["submap_id"]["seq"] = 1;
    added["chunks"] = manifestFrom(root / "snapshot2.json")["submaps"][0]["chunks"];
    added["observed_at_ns"] = 101;
    appended_manifest["submaps"].push_back(added);
    appended_manifest["chunks"].push_back(added["chunks"][0]);
    appended_manifest["geometry_revision"] = sha256(json::array({
        json::array({"robot/session/submap/0", 0, json::array({chunk0})}),
        json::array({"robot/session/submap/1", 0, json::array({chunk1})})}).dump());
    const auto append_sha = writePeerSnapshot(
        root / "append.json", {appended_manifest}, 101);
    std::filesystem::remove(root / "chunks" / chunk0);
    (void)writeChunk(root / "chunks", 1.0F);
    const auto appended = incremental.apply(
        {"append-new", "peer/append", swarmdeck_mapping::ApplyMode::Auto,
         root / "append.json", append_sha, root / "chunks", {}, {},
         root / "append-new.sdmgrid"});
    require(appended.point_count == 2 &&
                appended.snapshot.keyframes.size() == 2 &&
                std::filesystem::exists(root / "append-new.sdmgrid"),
            "append reread historical chunks or lost newly measured geometry");

    // A depth publication uses its latest lidar anchor's acquisition stamp.
    // Appending it must carve only its own rays, never the historical lidar.
    (void)writeChunk(root / "chunks", 0.0F);
    swarmdeck_mapping::PersistentMolaRuntime depth_runtime;
    depth_runtime.apply(
        {"depth-base", "peer/depth", swarmdeck_mapping::ApplyMode::Auto,
         root / "snapshot2.json", source2, root / "chunks", {}, {}, root / "depth-base.sdpg"});
    auto depth_manifest = manifestFrom(root / "snapshot2.json");
    const auto base_steps = plannerMetadata(root / "depth-base.sdpg").at("ray_steps").get<std::size_t>();
    require(base_steps > 0, "depth reuse fixture must carve rays");
    auto depth_frame = depth_manifest["submaps"][0];
    depth_frame["submap_id"]["source"] = "depth";
    depth_manifest["submaps"].push_back(depth_frame);
    depth_manifest["geometry_revision"] = sha256(json::array({
        json::array({"robot/session/submap/0", 0, json::array({chunk1})}),
        json::array({"robot/session/submap/0/depth", 0, json::array({chunk1})})}).dump());
    const auto depth_sha = writePeerSnapshot(root / "depth-append.json", {depth_manifest}, 102);
    depth_runtime.apply(
        {"depth-append", "peer/depth", swarmdeck_mapping::ApplyMode::Auto,
         root / "depth-append.json", depth_sha, root / "chunks", {}, {}, root / "depth-append.sdpg"});
    require(plannerMetadata(root / "depth-append.sdpg").at("ray_steps").get<std::size_t>() == base_steps,
            "depth caused a full historical re-carve instead of incremental reuse");

    // A pose revision keeps the previous carve while no keyframe moved more
    // than the carve reuse tolerance from the pose it was carved at; the
    // product's ray_steps count this build's rays only. Two 0.15 m
    // corrections add up to 0.3 m and rebuild.
    swarmdeck_mapping::PersistentMolaRuntime carve_runtime;
    const auto carve_steps = [&](const std::uint64_t revision, const double x,
                                 const char digit) {
      const auto name = "carve" + std::to_string(revision);
      const auto sha = writeSnapshot(root / (name + ".json"), chunk1, revision, x, digit);
      carve_runtime.apply(
          {name, "peer/carve", swarmdeck_mapping::ApplyMode::Auto,
           root / (name + ".json"), sha, root / "chunks", {}, {},
           root / (name + ".sdmgrid")});
      return plannerMetadata(root / (name + ".sdmgrid")).at("ray_steps").get<std::size_t>();
    };
    require(carve_steps(0, 0.0, 'd') > 0, "the first planner build carved no rays");
    require(
        carve_steps(1, 0.15, 'e') == 0,
        "a correction within the carve reuse tolerance rebuilt the planner grid");
    require(
        carve_steps(2, 0.3, '9') == 0,
        "a background rebuild blocked the incremental product");

    // The worker must poll pending rebuilds even while the source is parked.
    // The next apply swaps the fully built accumulator, never partial rays.
    bool swapped = false;
    std::filesystem::path swapped_path;
    for (std::uint64_t revision = 3; revision < 100 && !swapped; ++revision)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      carve_steps(revision, 0.3, 'a');
      const auto path = root / ("carve" + std::to_string(revision) + ".sdmgrid");
      const auto report = carve_runtime.apply(
          {"poll" + std::to_string(revision), "peer/carve", swarmdeck_mapping::ApplyMode::Auto,
           root / ("carve" + std::to_string(revision) + ".json"),
           swarmdeck_mapping::boundedFileSha256(root / ("carve" + std::to_string(revision) + ".json")),
           root / "chunks", {}, {}, root / ("poll" + std::to_string(revision) + ".sdpg")});
      swapped = !report.planner_rebuild_pending;
      swapped_path = root / ("poll" + std::to_string(revision) + ".sdpg");
    }
    require(swapped, "completed background rebuild was never installed");
    std::ifstream swapped_grid(swapped_path, std::ios::binary);
    // Find the first occupied voxel after SDMGRID1's bounded JSON header.
    swapped_grid.seekg(8);
    std::array<unsigned char, 4> header_bytes{};
    swapped_grid.read(reinterpret_cast<char*>(header_bytes.data()), 4);
    const std::uint32_t header_size = header_bytes[0] | (header_bytes[1] << 8) |
        (header_bytes[2] << 16) | (header_bytes[3] << 24);
    swapped_grid.seekg(12 + header_size);
    std::array<unsigned char, 8> x_bytes{};
    swapped_grid.read(reinterpret_cast<char*>(x_bytes.data()), 8);
    require(x_bytes[0] == 6, "completed rebuild did not move the endpoint from voxel 5 to 6");


    // Inject a budget-failed future: near-capacity launch policy can prevent
    // a tiny-budget task entirely, but real estimates may still fall short.
    swarmdeck_mapping::PersistentMolaRuntime failure_runtime;
    auto failure_apply = [&](int revision) {
      const auto source = revision == 0 ? "carve0.json" : "carve2.json";
      swarmdeck_mapping::ApplyRequest request{
          "failure", "peer/failure", swarmdeck_mapping::ApplyMode::Auto,
          root / source, swarmdeck_mapping::boundedFileSha256(root / source),
          root / "chunks", {}, {}, root / ("failure" + std::to_string(revision) + ".sdpg")};
      request.planner_only = true;
      return failure_runtime.apply(request);
    };
    failure_apply(0);
    require(failure_apply(1).planner_rebuild_pending, "no background failure was scheduled");
    swarmdeck_mapping::PersistentMolaRuntimeTestAccess::failRebuildBudget(
        failure_runtime, "peer/failure");
    require(!failure_apply(2).planner_rebuild_pending &&
                plannerMetadata(root / "failure2.sdpg").at("ray_steps") > 0,
            "backoff did not complete the correction in the failed-result apply");
    require(!failure_apply(3).planner_rebuild_pending &&
                plannerMetadata(root / "failure3.sdpg").at("ray_steps") == 0,
            "completed backoff correction redundantly carved again");

    const auto retry_after = swarmdeck_mapping::PersistentMolaRuntimeTestAccess::retryAfter(
        failure_runtime, "peer/failure");
    require(retry_after > std::chrono::steady_clock::now() &&
                retry_after <= std::chrono::steady_clock::now() + std::chrono::seconds(60),
            "budget failure did not set a bounded persistent backoff");
    for (int revision : {4, 5, 6})
    {
      if (revision == 6)
        swarmdeck_mapping::PersistentMolaRuntimeTestAccess::expireBackoff(failure_runtime, "peer/failure");
      const auto name = "backoff" + std::to_string(revision);
      const auto hash = writeSnapshot(root / (name + ".json"), chunk1, revision,
                                      0.3 * revision, 'b');
      swarmdeck_mapping::ApplyRequest request{
          name, "peer/failure", swarmdeck_mapping::ApplyMode::Auto,
          root / (name + ".json"), hash, root / "chunks", {}, {}, root / (name + ".sdpg")};
      request.planner_only = true;
      const auto report = failure_runtime.apply(request);
      if (revision == 6)
        require(report.planner_rebuild_pending, "expired backoff never resumed asynchronous carving");
      else
        require(!report.planner_rebuild_pending &&
                    plannerMetadata(root / (name + ".sdpg")).at("ray_steps") > 0 &&
                    swarmdeck_mapping::PersistentMolaRuntimeTestAccess::retryAfter(
                        failure_runtime, "peer/failure") == retry_after,
                "budget failures repeatedly relaunched a doomed asynchronous carve");
    }

    // At 2.5x planner units, holding the old clipped reservation starves an
    // append. The fixed policy defers synchronously instead of launching it.
    const auto write_tight_source = [&](const std::string& name, int count,
                                        int revision, bool evidence_change = false) {
      auto manifest = manifestFrom(root / "carve0.json");
      const auto prototype = manifest["submaps"][0];
      manifest["submaps"] = json::array();
      manifest["graph_revision"]["revision"] = revision;
      json members = json::array();
      for (int i = 0; i < count; ++i)
      {
        auto frame = prototype;
        frame["submap_id"]["seq"] = i;
        frame["observed_at_ns"] = 100 + i + (evidence_change && i == 0 ? 1 : 0);
        frame["T_component_submap"] = pose(10 * i + (revision > 1000 && i == 0 ? 0.3 : 0));
        frame["pose_revision"] = manifest["graph_revision"];
        manifest["submaps"].push_back(frame);
        members.push_back(json::array({"robot/session/submap/" + std::to_string(i),
                                       0, json::array({chunk1})}));
      }
      manifest["geometry_revision"] = sha256(members.dump());
      return writePeerSnapshot(root / (name + ".json"), {manifest}, revision);
    };
    const auto tight_sha = write_tight_source("tight-base", 8, 1000);
    write_tight_source("tight-correction", 8, 1001);
    write_tight_source("tight-append", 9, 1002);
    write_tight_source("tight-structural", 9, 1003, true);
    const auto tight_source = swarmdeck_mapping::parseComponentSnapshot(root / "tight-base.json", tight_sha);
    swarmdeck_mapping::NativePlannerAccumulator tight_measured(carve_runtime.plannerGridLimits());
    for (const auto& frame : tight_source.submaps)
      tight_measured.endpoints(swarmdeck_mapping::loadRawSubmap(frame, root / "chunks"));
    for (const auto& frame : tight_source.submaps)
      tight_measured.rays(swarmdeck_mapping::loadRawSubmap(frame, root / "chunks"), 100000);
    const auto tight_units = tight_measured.residentUnits();
    for (const auto maximum : {tight_units * 5 / 2, tight_units * 2})
    {
      swarmdeck_mapping::RuntimeLimits limits;
      limits.max_resident_points = maximum;
      swarmdeck_mapping::PersistentMolaRuntime tight_runtime(limits);
      const auto apply_tight = [&](const std::string& name) {
        swarmdeck_mapping::ApplyRequest request{
            name, "peer/tight", swarmdeck_mapping::ApplyMode::Auto,
            root / (name + ".json"), swarmdeck_mapping::boundedFileSha256(root / (name + ".json")),
            root / "chunks", {}, {}, root / (name + std::to_string(maximum) + ".sdpg")};
        request.planner_only = true;
        return tight_runtime.apply(request);
      };
      apply_tight("tight-base");
      require(apply_tight("tight-correction").planner_rebuild_pending,
              "near-capacity correction did not publish a pending incremental product");
      std::promise<void> tight_gate;
      const bool held = swarmdeck_mapping::PersistentMolaRuntimeTestAccess::holdClippedRebuild(
          tight_runtime, "peer/tight", tight_gate.get_future().share());
      try
      {
        if (maximum > tight_units * 2)
        {
          require(!apply_tight("tight-append").planner_rebuild_pending,
                  "near-capacity append did not complete synchronous recovery");
          require(!apply_tight("tight-structural").planner_rebuild_pending,
                  "near-capacity structural replacement did not publish");
          for (const std::string name : {"tight-append", "tight-structural"})
            require(plannerMetadata(root / (name + std::to_string(maximum) + ".sdpg"))
                        .at("source_point_count") == 9,
                    "near-capacity publication lost captures");
        }
        require(!held, "near-capacity correction reserved the headroom needed by publication");
      }
      catch (...) { tight_gate.set_value(); throw; }
      tight_gate.set_value();
    }

    // New captures keep appearing both in the launch product and after a
    // ready/running rebuild. They must be appended exactly once to either base.
    auto live_manifest = manifestFrom(root / "carve2.json");
    for (int count = 2; count <= 3; ++count)
    {
      live_manifest["graph_revision"]["revision"] = 200 + count;
      auto frame = live_manifest["submaps"][0];
      frame["submap_id"]["seq"] = count - 1;
      frame["observed_at_ns"] = 100 + count;
      frame["T_component_submap"] = pose(10 * count);
      live_manifest["submaps"].push_back(frame);
      json members = json::array();
      for (int i = 0; i < count; ++i)
      {
        live_manifest["submaps"][i]["pose_revision"] = live_manifest["graph_revision"];
        members.push_back(json::array({"robot/session/submap/" + std::to_string(i),
                                      0, json::array({chunk1})}));
      }
      live_manifest["submaps"][0]["T_component_submap"] = pose(0.6);
      live_manifest["geometry_revision"] = sha256(members.dump());
      const auto name = "live" + std::to_string(count);
      const auto hash = writePeerSnapshot(root / (name + ".json"), {live_manifest}, 200 + count);
      const auto live = carve_runtime.apply(
          {name, "peer/carve", swarmdeck_mapping::ApplyMode::Auto,
           root / (name + ".json"), hash, root / "chunks", {}, {}, root / (name + ".sdpg")});
      const auto meta = plannerMetadata(root / (name + ".sdpg"));
      require(meta.at("source_point_count") == count && meta.at("source_stamp_ns") == 100 + count,
              "background rebuild dropped or duplicated arriving captures");
      if (count == 2) require(live.planner_rebuild_pending, "correction launched no background rebuild");
    }

    // Hold a real launched job, including its production reservation. New
    // captures and structural replacements must publish while it is blocked.
    swarmdeck_mapping::PersistentMolaRuntime held_runtime;
    auto held_apply = [&](const std::string& source, const std::string& name) {
      swarmdeck_mapping::ApplyRequest request{
          name, "peer/held", swarmdeck_mapping::ApplyMode::Auto,
          root / source, swarmdeck_mapping::boundedFileSha256(root / source),
          root / "chunks", {}, {}, root / (name + ".sdpg")};
      request.planner_only = true;
      return held_runtime.apply(request);
    };
    held_apply("carve0.json", "held-initial");
    require(held_apply("carve2.json", "held-correction").planner_rebuild_pending,
            "held fixture did not start a real rebuild");
    std::promise<void> held_gate;
    swarmdeck_mapping::PersistentMolaRuntimeTestAccess::holdRebuild(
        held_runtime, "peer/held", held_gate.get_future().share());
    try
    {
      require(held_apply("live2.json", "held-append").planner_rebuild_pending,
              "append did not publish while the rebuild was held");
      require(plannerMetadata(root / "held-append.sdpg").at("source_point_count") == 2,
              "held rebuild lost the arriving keyframe");
      auto structural = manifestFrom(root / "live2.json");
      structural["graph_revision"]["revision"] = 204;
      for (auto& frame : structural["submaps"])
        frame["pose_revision"] = structural["graph_revision"];
      structural["submaps"][0]["observed_at_ns"] = 101;
      writePeerSnapshot(root / "held-structural.json", {structural}, 204);
      require(!held_apply("held-structural.json", "held-structural").planner_rebuild_pending,
              "structural change did not publish while the obsolete task was held");
      require(plannerMetadata(root / "held-structural.sdpg").at("source_point_count") == 2,
              "structural replacement lost evidence");
    }
    catch (...) { held_gate.set_value(); throw; }
    held_gate.set_value();

    swarmdeck_mapping::PersistentMolaRuntime install_runtime;
    swarmdeck_mapping::ApplyRequest install_request{
        "install", "peer/install", swarmdeck_mapping::ApplyMode::Auto,
        root / "carve0.json", swarmdeck_mapping::boundedFileSha256(root / "carve0.json"),
        root / "chunks", {}, {}, root / "install-initial.sdpg"};
    install_request.planner_only = true;
    install_runtime.apply(install_request);
    install_request.snapshot_path = root / "carve2.json";
    install_request.snapshot_sha256 = swarmdeck_mapping::boundedFileSha256(install_request.snapshot_path);
    install_request.planner_output_path = root / "install-pending.sdpg";
    require(install_runtime.apply(install_request).planner_rebuild_pending, "install fixture has no task");
    const auto retired_result = swarmdeck_mapping::PersistentMolaRuntimeTestAccess::rebuildResult(
        install_runtime, "peer/install");
    install_request.planner_output_path = root / "installed.sdpg";
    require(!install_runtime.apply(install_request).planner_rebuild_pending, "ready rebuild was not installed");
    require(retired_result.expired() &&
                swarmdeck_mapping::PersistentMolaRuntimeTestAccess::installedAccountingExact(
                    install_runtime, "peer/install"),
            "installed rebuild retained an unaccounted result or reservation");

    (void)writeChunk(root / "chunks", 0.0F);
    swarmdeck_mapping::PersistentMolaRuntime fast_runtime;
    swarmdeck_mapping::ApplyRequest fast_request{
        "fast", "peer/fast", swarmdeck_mapping::ApplyMode::Auto,
        root / "snapshot0.json", source0, root / "chunks", {}, {}, root / "fast.sdpg"};
    fast_request.planner_only = true;
    const auto fast = fast_runtime.apply(fast_request);
    require(fast.point_count == 0 && fast.planner_output_size_bytes > 0,
            "planner-only request materialized metric geometry or lost its grid");
    require(plannerMetadata(root / "fast.sdpg").at("source_point_count") == 1,
            "planner-only request lost source provenance");
    std::promise<void> release_gate;
    swarmdeck_mapping::PersistentMolaRuntimeTestAccess::block(
        fast_runtime, release_gate.get_future().share());
    auto release_task = std::async(std::launch::async, [&]() {
      return fast_runtime.release("peer/fast");
    });
    const bool release_did_not_join = release_task.wait_for(std::chrono::milliseconds(100)) ==
                                     std::future_status::ready;
    const auto held_reservation = release_did_not_join
        ? swarmdeck_mapping::PersistentMolaRuntimeTestAccess::reserved(fast_runtime) : 0;
    release_gate.set_value();
    require(release_task.get() && release_did_not_join,
            "release joined an abandoned rebuild under runtime locks");
    require(held_reservation == 1, "release lost the live worker reservation");
    fast_request.planner_output_path = root / "fast-readd.sdpg";
    fast_runtime.apply(fast_request);  // reap the retired task outside publication locks
    std::promise<void> abandon_gate;
    swarmdeck_mapping::PersistentMolaRuntimeTestAccess::block(
        fast_runtime, abandon_gate.get_future().share());
    auto changed_request = fast_request;
    changed_request.snapshot_path = root / "snapshot3.json";
    changed_request.snapshot_sha256 = source3;
    changed_request.planner_output_path = root / "abandon.sdpg";
    auto abandon_task = std::async(std::launch::async, [&]() {
      return fast_runtime.apply(changed_request);
    });
    const bool abandon_did_not_join = abandon_task.wait_for(std::chrono::milliseconds(500)) ==
                                     std::future_status::ready;
    abandon_gate.set_value();
    require(abandon_task.get().planner_output_size_bytes > 0 && abandon_did_not_join,
            "structural replacement joined its obsolete rebuild");
    fast_request = changed_request;
    std::promise<void> retired_gate;
    swarmdeck_mapping::PersistentMolaRuntimeTestAccess::block(
        fast_runtime, retired_gate.get_future().share());
    retired_gate.set_value();
    require(swarmdeck_mapping::PersistentMolaRuntimeTestAccess::cancelAndReap(fast_runtime) == 0,
            "a reaped reservation can be released again by its surviving context");
    fast_request.request_id = "mixed";
    fast_request.planner_only = false;
    fast_request.planner_output_path = root / "mixed.sdpg";
    bool mixed_rejected = false;
    try { fast_runtime.apply(fast_request); }
    catch (const swarmdeck_mapping::RuntimeError&) { mixed_rejected = true; }
    require(mixed_rejected, "a metadata-only context was exposed as a metric map");

    bool selection_rejected = false;
    try
    {
      selection_runtime.apply(
          {"request-missing", "whole-peer/missing", swarmdeck_mapping::ApplyMode::Auto,
           root / "peer1.json", peer1_sha, root / "chunks", {}, "component:missing"});
    }
    catch (const swarmdeck_mapping::RuntimeError& error)
    {
      selection_rejected =
          error.code() == swarmdeck_mapping::RuntimeErrorCode::InvalidRequest;
    }
    require(selection_rejected, "missing component selector was accepted");

    const auto duplicate_sha = writePeerSnapshot(
        root / "duplicate.json", {selected_manifest, selected_manifest}, 400);
    selection_rejected = false;
    try
    {
      selection_runtime.apply(
          {"request-duplicate", "whole-peer/duplicate", swarmdeck_mapping::ApplyMode::Auto,
           root / "duplicate.json", duplicate_sha, root / "chunks", {},
           "component:test"});
    }
    catch (const swarmdeck_mapping::RuntimeError& error)
    {
      selection_rejected =
          error.code() == swarmdeck_mapping::RuntimeErrorCode::InvalidRequest;
    }
    require(selection_rejected, "duplicate selected component was accepted");

    // The runtime's point budget is the planner grid's budget. Until
    // 2026-09-19 the grid build used its own 1,000,000 default whatever
    // `--max-points-per-map` said, so a component between the two budgets
    // loaded, serialized its metric map, and then failed the planner grid on
    // every build (benchbot mission 1a8cc114, robot_0 at 1,222,612 points).
    static_assert(
        swarmdeck_mapping::RuntimeLimits{}.max_points_per_map ==
                swarmdeck_mapping::kMaxPointsPerMap &&
            swarmdeck_mapping::PlannerGridLimits{}.max_points ==
                swarmdeck_mapping::kMaxPointsPerMap,
        "the loader and the planner grid must default to one point budget");
    const auto big_a = writeChunkPoints(root / "chunks", 550'000, 0.0F);
    const auto big_b = writeChunkPoints(root / "chunks", 550'000, 50.0F);
    const auto big_sha = writeChunkedSnapshot(
        root / "big.json", {{big_a, 550'000}, {big_b, 550'000}}, '3');
    swarmdeck_mapping::RuntimeLimits generous;
    generous.max_points_per_map = 1'200'000;
    generous.max_resident_points = 2'400'000;
    swarmdeck_mapping::PersistentMolaRuntime generous_runtime(generous);
    require(
        generous_runtime.plannerGridLimits().max_points == 1'200'000,
        "the planner grid budget does not follow max_points_per_map");
    const auto big = generous_runtime.apply(
        {"request-big", "peer/big", swarmdeck_mapping::ApplyMode::Replace,
         root / "big.json", big_sha, root / "chunks", root / "big.metricmap", {},
         root / "big.sdmgrid"});
    require(
        big.point_count < 5000 &&
            std::filesystem::exists(root / "big.sdmgrid"),
        "overlapping source history did not produce a bounded native product");
    {
      const auto header = plannerMetadata(root / "big.sdmgrid");
      require(header.at("source_point_count") == 1'100'000 &&
                  header.at("point_count").get<std::size_t>() < 5000,
              "compacted planner product lost exact source provenance");
    }
    swarmdeck_mapping::RuntimeLimits strict;
    strict.max_points_per_map = 1'000'000;
    swarmdeck_mapping::PersistentMolaRuntime strict_runtime(strict);
    bool resource_refused = false;
    try
    {
      strict_runtime.apply(
          {"request-strict", "peer/strict", swarmdeck_mapping::ApplyMode::Replace,
           root / "big.json", big_sha, root / "chunks", root / "strict.metricmap",
           {}, root / "strict.sdmgrid"});
    }
    catch (const swarmdeck_mapping::RuntimeError& error)
    {
      resource_refused =
          error.code() == swarmdeck_mapping::RuntimeErrorCode::ResourceLimit;
    }
    require(
        resource_refused &&
            !std::filesystem::exists(root / "strict.metricmap") &&
            !std::filesystem::exists(root / "strict.sdmgrid"),
        "a component over the budget was not refused by the loader with its limit");
    std::filesystem::remove_all(root);
    return 0;
  }
  catch (...)
  {
    std::filesystem::remove_all(root);
    throw;
  }
}
