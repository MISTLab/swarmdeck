#include <swarmdeck_mapping/persistent_mola_runtime.hpp>

#include <mrpt/io/CFileGZOutputStream.h>
#include <mrpt/serialization/CArchive.h>
#include <nlohmann/json.hpp>
#include <openssl/evp.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <regex>
#include <sstream>
#include <tuple>
#include <unordered_set>
#include <unistd.h>

namespace swarmdeck_mapping
{
namespace
{
std::atomic<std::uint64_t> temporary_sequence{};

bool sameGraphVersion(const SolutionVersion& lhs, const SolutionVersion& rhs)
{
  return lhs.component_id == rhs.component_id && lhs.epoch == rhs.epoch &&
         lhs.revision == rhs.revision;
}

bool commonPosesAgree(
    const ParsedComponentSnapshot& next, const NativeGeometrySnapshot& prior)
{
  std::unordered_map<std::string, Matrix4> previous;
  previous.reserve(prior.submap_poses.size());
  for (const auto& pose : prior.submap_poses)
    previous.emplace(pose.external_id, pose.T_component_submap);
  for (const auto& submap : next.submaps)
  {
    const auto found = previous.find(submap.external_id);
    if (found != previous.end() && found->second != submap.T_component_submap)
      return false;
  }
  return true;
}
// Every prior keyframe is still present with the same geometry, and, with
// `same_poses`, the same pose; any other submap of `next` is new.
bool appendedTo(
    const ParsedComponentSnapshot& next, const NativeGeometrySnapshot& prior,
    const bool same_poses)
{
  if (next.submaps.size() < prior.keyframes.size()) return false;
  std::unordered_map<std::string, const ParsedSubmap*> by_id;
  std::unordered_map<std::string, Matrix4> poses;
  for (const auto& submap : next.submaps) by_id.emplace(submap.external_id, &submap);
  for (const auto& pose : prior.submap_poses) poses.emplace(pose.external_id, pose.T_component_submap);
  for (const auto& keyframe : prior.keyframes)
  {
    const auto found = by_id.find(keyframe.external_id);
    const auto old_pose = poses.find(keyframe.external_id);
    if (found == by_id.end() || old_pose == poses.end()) return false;
    const auto& submap = *found->second;
    if (submap.geometry_revision != keyframe.geometry_revision ||
        (same_poses && submap.T_component_submap != old_pose->second) ||
        submap.chunks.size() != keyframe.chunk_fingerprints.size())
      return false;
    if (submap.observed_at_ns != keyframe.observed_at_ns ||
        submap.ray_evidence_qualified != keyframe.ray_evidence_qualified ||
        submap.sensor_origins_local.size() != keyframe.sensor_origins_local.size())
      return false;
    for (std::size_t i = 0; i < submap.sensor_origins_local.size(); ++i)
    {
      const auto& a = submap.sensor_origins_local[i];
      const auto& b = keyframe.sensor_origins_local[i];
      if (a.x != b.x || a.y != b.y || a.z != b.z) return false;
    }
    for (std::size_t i = 0; i < submap.chunks.size(); ++i)
      if (submap.chunks[i].fingerprint() != keyframe.chunk_fingerprints[i]) return false;
  }
  return true;
}
bool appendOnly(
    const ParsedComponentSnapshot& next, const NativeGeometrySnapshot& prior)
{
  return appendedTo(next, prior, true);
}

// Background rebuilds retain only source descriptors, not another metric map.
bool appendedTo(const ParsedComponentSnapshot& next, const std::vector<ParsedSubmap>& prior)
{
  std::unordered_map<std::string, const ParsedSubmap*> by_id;
  for (const auto& frame : next.submaps) by_id.emplace(frame.external_id, &frame);
  for (const auto& old : prior)
  {
    const auto found = by_id.find(old.external_id);
    if (found == by_id.end()) return false;
    const auto& frame = *found->second;
    if (frame.geometry_revision != old.geometry_revision ||
        frame.observed_at_ns != old.observed_at_ns ||
        frame.ray_evidence_qualified != old.ray_evidence_qualified ||
        frame.chunks.size() != old.chunks.size() ||
        frame.sensor_origins_local.size() != old.sensor_origins_local.size()) return false;
    for (std::size_t i = 0; i < frame.chunks.size(); ++i)
      if (frame.chunks[i].fingerprint() != old.chunks[i].fingerprint()) return false;
    for (std::size_t i = 0; i < frame.sensor_origins_local.size(); ++i)
    {
      const auto& a = frame.sensor_origins_local[i];
      const auto& b = old.sensor_origins_local[i];
      if (a.x != b.x || a.y != b.y || a.z != b.z) return false;
    }
  }
  return true;
}

void appendPlannerFrames(
    NativePlannerAccumulator& accumulator, const std::vector<const ParsedSubmap*>& frames,
    const std::filesystem::path& chunks, const RuntimeLimits& limits,
    const PlannerGridLimits& grid_limits, const std::size_t resident_budget,
    const std::shared_ptr<std::atomic_bool>& cancelled = {})
{
  const auto check = [&]() {
    if (accumulator.residentUnits() > resident_budget)
      throw std::length_error("planner rebuild exceeds reserved resident budget");
  };
  // Endpoints precede rays: later endpoint observations fence clearing.
  for (const auto* frame : frames)
  {
    if (cancelled && cancelled->load()) throw std::runtime_error("planner rebuild cancelled");
    accumulator.endpoints(loadRawSubmap(*frame, chunks, limits.max_points_per_map));
    check();
  }
  const auto ray_budget = plannerKeyframeRayBudget(grid_limits, frames.size());
  for (const auto* frame : frames)
  {
    if (cancelled && cancelled->load()) throw std::runtime_error("planner rebuild cancelled");
    accumulator.rays(loadRawSubmap(*frame, chunks, limits.max_points_per_map), ray_budget);
    check();
  }
}

void validateToken(
    const std::string& value, const char* field, const std::size_t maximum,
    const std::regex& pattern)
{
  if (value.empty() || value.size() > maximum || !std::regex_match(value, pattern))
    throw RuntimeError(RuntimeErrorCode::InvalidRequest, std::string("invalid ") + field);
}

void validatePath(const std::filesystem::path& path, const char* field)
{
  const auto text = path.string();
  if (text.empty() || text.size() > 4096 || text.find('\0') != std::string::npos ||
      text.find('\n') != std::string::npos || text.find('\r') != std::string::npos)
    throw RuntimeError(RuntimeErrorCode::InvalidRequest, std::string("invalid ") + field);
}

std::string sha256File(const std::filesystem::path& path)
{
  auto context = EVP_MD_CTX_new();
  if (!context) throw RuntimeError(RuntimeErrorCode::Internal, "OpenSSL SHA-256 allocation failed");
  const auto release = [&context]() { EVP_MD_CTX_free(context); };
  if (EVP_DigestInit_ex(context, EVP_sha256(), nullptr) != 1)
  {
    release();
    throw RuntimeError(RuntimeErrorCode::Internal, "OpenSSL SHA-256 initialization failed");
  }
  std::ifstream input(path, std::ios::binary);
  if (!input)
  {
    release();
    throw RuntimeError(RuntimeErrorCode::Io, "cannot reopen serialized metric map");
  }
  std::array<char, 1024 * 1024> buffer{};
  while (input)
  {
    input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const auto count = input.gcount();
    if (count > 0 &&
        EVP_DigestUpdate(context, buffer.data(), static_cast<std::size_t>(count)) != 1)
    {
      release();
      throw RuntimeError(RuntimeErrorCode::Internal, "OpenSSL SHA-256 update failed");
    }
  }
  if (!input.eof())
  {
    release();
    throw RuntimeError(RuntimeErrorCode::Io, "failed while hashing serialized metric map");
  }
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
  unsigned int length = 0;
  if (EVP_DigestFinal_ex(context, digest.data(), &length) != 1 || length != 32)
  {
    release();
    throw RuntimeError(RuntimeErrorCode::Internal, "OpenSSL SHA-256 finalization failed");
  }
  release();
  std::ostringstream text;
  text << std::hex << std::setfill('0');
  for (unsigned int index = 0; index < length; ++index)
    text << std::setw(2) << static_cast<unsigned int>(digest[index]);
  return text.str();
}

struct Artifact
{
  std::size_t size{};
  std::string sha256;
  bool installed{};
};

void removeQuietly(const std::filesystem::path& path)
{
  std::error_code ignored;
  std::filesystem::remove(path, ignored);
}

void serializeArtifact(
    const std::shared_ptr<const mola::KeyframePointCloudMap>& map,
    const std::filesystem::path& output, const std::size_t maximum,
    Artifact& artifact)
{
  if (std::filesystem::exists(output))
    throw RuntimeError(RuntimeErrorCode::Io, "output artifact already exists");
  auto temporary = output;
  temporary += ".tmp." + std::to_string(::getpid()) + "." +
               std::to_string(temporary_sequence.fetch_add(1));
  removeQuietly(temporary);
  try
  {
    {
      // MRPT's gzip container stays readable by existing consumers. Level 0
      // avoids spending ~1.5 s compressing every archival map on run-8 R3.
      mrpt::io::CFileGZOutputStream stream(temporary.string(), mrpt::io::OpenMode::TRUNCATE, 0);
      if (!stream.is_open())
        throw RuntimeError(RuntimeErrorCode::Io, "cannot open temporary metric map");
      auto archive = mrpt::serialization::archiveFrom(stream);
      archive << *map;
    }
    std::error_code error;
    const auto size = std::filesystem::file_size(temporary, error);
    if (error) throw RuntimeError(RuntimeErrorCode::Io, "cannot stat serialized metric map");
    if (size == 0 || size > maximum)
      throw RuntimeError(RuntimeErrorCode::ResourceLimit, "serialized metric map exceeds output limit");
    const auto digest = sha256File(temporary);
    std::filesystem::rename(temporary, output, error);
    if (error) throw RuntimeError(RuntimeErrorCode::Io, "cannot install serialized metric map");
    artifact = {static_cast<std::size_t>(size), digest, true};
  }
  catch (...)
  {
    removeQuietly(temporary);
    throw;
  }
}
}  // namespace

PersistentMolaRuntime::PersistentMolaRuntime(RuntimeLimits limits) : limits_(limits)
{
  if (limits_.max_line_bytes == 0 || limits_.max_snapshot_bytes == 0 ||
      limits_.max_response_bytes == 0 || limits_.max_maps == 0 ||
      limits_.max_submaps_per_map == 0 || limits_.max_chunks_per_map == 0 ||
      limits_.max_points_per_map == 0 || limits_.max_resident_points == 0 ||
      limits_.max_output_bytes == 0 || limits_.max_planner_output_bytes == 0)
    throw std::invalid_argument("runtime limits must be positive");
}

PlannerGridLimits PersistentMolaRuntime::plannerGridLimits() const noexcept
{
  // The grid build carried its own point default until 2026-09-19, half the
  // loader's, so a map the loader admitted could still fail to produce a
  // planner grid on every build (benchbot mission 1a8cc114). The loader's
  // budget is the only point budget.
  PlannerGridLimits limits;
  limits.max_points = limits_.max_points_per_map;
  return limits;
}

void PersistentMolaRuntime::reapPlannerRebuilds()
{
  std::vector<std::shared_ptr<PlannerRebuild>> finished;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto it = planner_rebuilds_.begin(); it != planner_rebuilds_.end();)
    {
      auto& job = *it;
      // An export failure may orphan a task before a context adopts it.
      if (job.use_count() == 1) job->cancelled->store(true);
      if (job->cancelled->load() &&
          job->result.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
      {
        resident_points_ -= job->reserved_units;
        job->reserved_units = 0;
        finished.push_back(std::move(job));
        it = planner_rebuilds_.erase(it);
      }
      else ++it;
    }
  }
  // Future destruction (and any final thread join) is outside all runtime locks.
}

ApplyReport PersistentMolaRuntime::apply(const ApplyRequest& request)
try
{
  reapPlannerRebuilds();
  static const std::regex request_pattern{"^[A-Za-z0-9][A-Za-z0-9._:-]{0,127}$"};
  static const std::regex map_pattern{"^[A-Za-z0-9][A-Za-z0-9._:/-]{0,511}$"};
  validateToken(request.request_id, "request_id", 128, request_pattern);
  validateToken(request.map_id, "map_id", 512, map_pattern);
  validatePath(request.snapshot_path, "snapshot_path");
  validatePath(request.chunks_dir, "chunks_dir");
  if (!request.output_path.empty()) validatePath(request.output_path, "output_path");
  if (!request.planner_output_path.empty())
    validatePath(request.planner_output_path, "planner_output_path");
  if (!request.output_path.empty() && request.output_path == request.planner_output_path)
    throw RuntimeError(
        RuntimeErrorCode::InvalidRequest,
        "geometry and planner output paths must differ");

  ParsedComponentSnapshot parsed;
  try
  {
    parsed = parseComponentSnapshot(
        request.snapshot_path, request.snapshot_sha256, limits_.max_snapshot_bytes,
        limits_.max_submaps_per_map, limits_.max_chunks_per_map,
        limits_.max_points_per_map, request.component_id);
  }
  catch (const nlohmann::json::exception& error)
  {
    throw RuntimeError(RuntimeErrorCode::InvalidRequest, error.what());
  }
  catch (const std::invalid_argument&)
  {
    throw;
  }
  catch (const std::exception& error)
  {
    throw RuntimeError(RuntimeErrorCode::Io, error.what());
  }

  std::lock_guard<std::mutex> publication_lock(publication_mutex_);
  std::unique_lock<std::mutex> operation_lock(operation_mutex_);
  std::shared_ptr<MolaSubmapBridge> provider;
  std::shared_ptr<NativePlannerAccumulator> previous_planner;
  std::shared_ptr<NativePlannerAccumulator> planner_state;
  std::shared_ptr<PlannerRebuild> previous_rebuild, planner_rebuild;
  std::optional<NativeGeometrySnapshot> prior;
  bool force_planner_rebuild = false;
  std::chrono::steady_clock::time_point planner_rebuild_retry_after{};
  std::size_t old_points = 0;
  std::size_t old_units = 0;
  std::size_t resident_points = 0;
  {
    std::lock_guard<std::mutex> registry_lock(mutex_);
    const auto found = contexts_.find(request.map_id);
    if (found == contexts_.end())
    {
      if (contexts_.size() >= limits_.max_maps)
        throw RuntimeError(RuntimeErrorCode::ResourceLimit, "runtime map count limit reached");
    }
    else
    {
      if (found->second.planner_only != request.planner_only)
        throw RuntimeError(RuntimeErrorCode::Conflict, "cannot mix planner-only and metric contexts");
      provider = found->second.provider;
      previous_planner = found->second.planner;
      previous_rebuild = found->second.rebuild;
      force_planner_rebuild = found->second.force_planner_rebuild;
      planner_rebuild_retry_after = found->second.planner_rebuild_retry_after;
      old_units = found->second.resident_units;
      old_points = found->second.point_count;
      prior = provider->currentSnapshot();
    }
    resident_points = resident_points_;
  }
  if (prior)
  {
    if (parsed.graph_version.component_id != prior->graph_version.component_id)
      throw RuntimeError(RuntimeErrorCode::Conflict, "map_id changed component_id");
    if (std::tie(parsed.graph_version.epoch, parsed.graph_version.revision) <
        std::tie(prior->graph_version.epoch, prior->graph_version.revision))
      throw RuntimeError(RuntimeErrorCode::Stale, "stale graph solution");
    if (sameGraphVersion(parsed.graph_version, prior->graph_version))
    {
      const bool geometry_changed = parsed.identity.native_geometry_digest !=
                                    prior->identity.native_geometry_digest;
      if (!geometry_changed &&
          parsed.graph_version.digest != prior->graph_version.digest)
        throw RuntimeError(RuntimeErrorCode::Conflict, "graph revision was reused with different poses");
      if (geometry_changed && !commonPosesAgree(parsed, *prior))
        throw RuntimeError(
            RuntimeErrorCode::Conflict,
            "geometry changed at the same graph revision with conflicting common poses");
      if (parsed.identity.native_geometry_digest == prior->identity.native_geometry_digest &&
          parsed.identity.canonical_manifest_digest !=
              prior->identity.canonical_manifest_digest)
        throw RuntimeError(RuntimeErrorCode::Conflict, "manifest identity changed at the same graph and geometry revision");
    }
  }

  auto mode = request.mode;
  if (mode == ApplyMode::Auto)
    mode = prior &&
                   parsed.identity.native_geometry_digest ==
                       prior->identity.native_geometry_digest
               ? ApplyMode::PoseOnly
               : ApplyMode::Replace;
  if (mode == ApplyMode::PoseOnly && !prior)
    throw RuntimeError(RuntimeErrorCode::CacheMiss, "pose-only request has no resident geometry");
  if (mode == ApplyMode::PoseOnly &&
      parsed.identity.native_geometry_digest != prior->identity.native_geometry_digest)
    throw RuntimeError(RuntimeErrorCode::Conflict, "pose-only request changed native geometry identity");
  const auto incremental_prior =
      prior && prior->compaction_resolution_m > 0 && appendOnly(parsed, *prior)
          ? &*prior
          : nullptr;
  const auto reported_mode = mode;
  // Compaction merges coincident geometry across frames. A real correction
  // must recover the raw source, not move a lossy representative alone.
  if (!request.planner_only && mode == ApplyMode::PoseOnly && prior->compaction_resolution_m > 0 &&
      !incremental_prior)
    mode = ApplyMode::Replace;

  std::size_t candidate_points = mode == ApplyMode::Replace ? 0 : old_points;

  const bool resident = static_cast<bool>(provider);
  if (!provider) provider = std::make_shared<MolaSubmapBridge>();
  Artifact artifact;
  PlannerGridArtifact planner_artifact;
  bool planner_installed = false;
  MolaSubmapBridge::BeforeCommit writer;
  if (!request.output_path.empty() || !request.planner_output_path.empty())
    writer = [&](const NativeGeometrySnapshot& candidate) {
      if (!request.output_path.empty())
        serializeArtifact(
            candidate.geometry_map, request.output_path, limits_.max_output_bytes,
            artifact);
      if (!request.planner_output_path.empty())
      {
        std::shared_ptr<const NativePlannerGrid> planner;
        try
        {
          // A changed membership/older capture cannot be appended safely: only
          // pose corrections run in the background. Retractions stay synchronous.
          bool reuse = !force_planner_rebuild && prior && previous_planner && appendedTo(parsed, *prior, false);
          force_planner_rebuild = false;
          auto base = previous_planner;
          std::unordered_set<std::string> previous_ids;
          if (reuse)
            for (const auto& frame : prior->keyframes) previous_ids.insert(frame.external_id);
          const auto abandon = [&]() {
            if (previous_rebuild)
            {
              previous_rebuild->cancelled->store(true);
              std::lock_guard<std::mutex> registry_lock(mutex_);
              auto& context = contexts_.at(request.map_id);
              if (context.rebuild == previous_rebuild) context.rebuild.reset();
            }
            planner_rebuild.reset();
          };
          planner_rebuild = previous_rebuild;
          if (!reuse || (planner_rebuild && !appendedTo(parsed, planner_rebuild->source)))
            abandon();
          if (planner_rebuild && planner_rebuild->result.wait_for(std::chrono::seconds(0)) ==
                                     std::future_status::ready)
          {
            try
            {
              base = planner_rebuild->result.get();
              previous_ids.clear();
              for (const auto& frame : planner_rebuild->source) previous_ids.insert(frame.external_id);
            }
            catch (const std::exception& error)
            {
              std::cerr << "planner background rebuild failed; next apply rebuilds synchronously: "
                        << error.what() << std::endl;
              force_planner_rebuild = true;
              if (dynamic_cast<const std::length_error*>(&error))
                planner_rebuild_retry_after = std::chrono::steady_clock::now() +
                                              std::chrono::seconds(60);
            }
            // A completed task owns no private accumulator beyond base. Drop
            // its reservation and failed future even if this publication fails.
            {
              std::lock_guard<std::mutex> registry_lock(mutex_);
              auto& context = contexts_.at(request.map_id);
              const auto reservation = planner_rebuild->reserved_units;
              context.rebuild.reset();
              context.force_planner_rebuild = force_planner_rebuild;
              context.planner_rebuild_retry_after = planner_rebuild_retry_after;
              resident_points_ -= reservation;
              resident_points -= reservation;
              planner_rebuild->reserved_units = 0;
              planner_rebuild->cancelled->store(true);
              planner_rebuilds_.erase(
                  std::remove(planner_rebuilds_.begin(), planner_rebuilds_.end(), planner_rebuild),
                  planner_rebuilds_.end());
            }
            // Local references keep the ready future alive until after mutex_
            // is released; the installed copy must not retain a second grid.
            previous_rebuild.reset();
            planner_rebuild.reset();
          }
          for (const auto& frame : parsed.submaps)
            if (reuse && !previous_ids.count(frame.external_id) &&
                frame.observed_at_ns < base->newestStamp()) reuse = false;
          if (!reuse) abandon();
          const ParsedSubmap* latest_local = nullptr;
          if (!request.local_robot_id.empty())
            for (const auto& frame : parsed.submaps)
              if (frame.external_id.rfind(request.local_robot_id + "/", 0) == 0 &&
                  (!latest_local || frame.observed_at_ns > latest_local->observed_at_ns))
                latest_local = &frame;
          bool needs_rebuild = reuse && !base->carvedNear(
              poseUpdates(parsed), latest_local ? &latest_local->T_component_submap : nullptr);
          if (needs_rebuild && std::chrono::steady_clock::now() < planner_rebuild_retry_after)
          {
            // Budget failures back off for this context, across successful
            // synchronous publications. Unchanged carves still reuse normally.
            reuse = false;
            needs_rebuild = false;
            force_planner_rebuild = false;
          }
          planner_state = reuse
              ? std::make_shared<NativePlannerAccumulator>(*base)
              : std::make_shared<NativePlannerAccumulator>(plannerGridLimits());
          std::vector<const ParsedSubmap*> pending;
          for (const auto& frame : parsed.submaps)
            if (!reuse || !previous_ids.count(frame.external_id)) pending.push_back(&frame);
          const auto available = limits_.max_resident_points -
              std::min(limits_.max_resident_points, resident_points);
          appendPlannerFrames(*planner_state, pending, request.chunks_dir, limits_,
                              plannerGridLimits(), available);
          const auto candidate_units = candidate.geometry_map->point_count() +
                                       planner_state->residentUnits();
          if (candidate_units > available)
            throw std::runtime_error("candidate evidence exceeds resident budget");
          if (needs_rebuild && !planner_rebuild && !force_planner_rebuild)
          {
            // Reserve the extra accumulator before starting it. Each context
            // owns at most one rebuild; no task references mutable runtime state.
            // Leave headroom for incremental/structural publications while
            // carving. An underestimate uses the synchronous failure fallback.
            const auto estimate = static_cast<std::size_t>(planner_state->residentUnits() * 1.25);
            const auto budget = std::min(available - candidate_units, estimate);
            if (budget == 0 || available - candidate_units < estimate + candidate_units)
            {
              // Do not consume the next publication's headroom. Publish this
              // incremental carve and let its pending flag schedule a sync retry.
              force_planner_rebuild = true;
            }
            else
            {
              planner_rebuild = std::make_shared<PlannerRebuild>();
              planner_rebuild->source = parsed.submaps;
              planner_rebuild->reserved_units = budget;
              const auto source = planner_rebuild->source;
              const auto chunks = request.chunks_dir;
              const auto limits = limits_;
              const auto grid_limits = plannerGridLimits();
              const auto cancelled = planner_rebuild->cancelled;
              planner_rebuild->result = std::async(std::launch::async,
                  [source, chunks, limits, grid_limits, budget, cancelled]() {
                    auto rebuilt = std::make_shared<NativePlannerAccumulator>(grid_limits);
                    std::vector<const ParsedSubmap*> frames;
                    for (const auto& frame : source) frames.push_back(&frame);
                    appendPlannerFrames(*rebuilt, frames, chunks, limits, grid_limits, budget, cancelled);
                    return rebuilt;
                  }).share();
              {
                std::lock_guard<std::mutex> registry_lock(mutex_);
                planner_rebuilds_.push_back(planner_rebuild);
                resident_points_ += budget;
              }
            }
          }
          planner = planner_state->snapshot(candidate.graph_version, candidate.identity);
        }
        catch (const std::length_error& error)
        {
          throw RuntimeError(RuntimeErrorCode::ResourceLimit, error.what());
        }
        catch (const std::invalid_argument& error)
        {
          throw RuntimeError(RuntimeErrorCode::Internal, error.what());
        }
        catch (const std::runtime_error& error)
        {
          throw RuntimeError(RuntimeErrorCode::ResourceLimit, error.what());
        }
        try
        {
          planner_artifact = writeNativePlannerGrid(
              *planner, request.planner_output_path,
              limits_.max_planner_output_bytes, kMaxPlannerMetadataBytes,
              limits_.max_points_per_map);
        }
        catch (const std::invalid_argument& error)
        {
          throw RuntimeError(RuntimeErrorCode::Internal, error.what());
        }
        catch (const std::runtime_error& error)
        {
          throw RuntimeError(RuntimeErrorCode::Io, error.what());
        }
        planner_installed = true;
      }
    };
  MolaSubmapBridge::ApplyResult apply_result;
  try
  {
    if (mode == ApplyMode::Replace)
    {
      std::vector<SubmapInput> geometry;
      // A published-product hint restores a fresh runtime only. A resident
      // duplicate must keep the resolution of the geometry it actually holds.
      double metric_resolution = prior ? prior->compaction_resolution_m
                                       : request.metric_resolution_m;
      try
      {
        if (request.planner_only)
        {
          // Retain pose/evidence identities for append and correction checks,
          // without reading, compacting or inserting metric point buffers.
          for (const auto& source : parsed.submaps)
          {
            SubmapInput frame{source.external_id, {}, source.T_component_submap,
                              source.sensor_origins_local, source.observed_at_ns,
                              source.ray_evidence_qualified, source.geometry_revision, {}};
            for (const auto& chunk : source.chunks)
              frame.chunk_fingerprints.push_back(chunk.fingerprint());
            geometry.push_back(std::move(frame));
          }
        }
        else
          geometry = loadGeometry(
              parsed, request.chunks_dir, limits_.max_points_per_map,
              incremental_prior, &metric_resolution);
      }
      catch (const std::length_error& error)
      {
        throw RuntimeError(RuntimeErrorCode::ResourceLimit, error.what());
      }
      catch (const std::invalid_argument&)
      {
        throw;
      }
      catch (const std::exception& error)
      {
        throw RuntimeError(RuntimeErrorCode::Io, error.what());
      }
      for (const auto& submap : geometry)
        candidate_points += submap.points_local.size();
      provider->setCompactionResolution(metric_resolution);
      if (candidate_points > limits_.max_resident_points -
                                 std::min(limits_.max_resident_points, resident_points))
        throw RuntimeError(RuntimeErrorCode::ResourceLimit, "candidate map exceeds resident point limit");
      apply_result = provider->replaceGeometrySnapshot(
          geometry, parsed.graph_version, parsed.canonical_metadata_json,
          parsed.identity, writer, false);
    }
    else
      apply_result = provider->applyPoseSolution(
          poseUpdates(parsed), parsed.graph_version, parsed.canonical_metadata_json,
          parsed.identity, writer, true, false);
  }
  catch (...)
  {
    provider->setCompactionResolution(prior ? prior->compaction_resolution_m : 0.0);
    if (artifact.installed) removeQuietly(request.output_path);
    if (planner_installed) removeQuietly(request.planner_output_path);
    throw;
  }

  const auto current = provider->currentSnapshot();
  if (!current)
  {
    if (artifact.installed) removeQuietly(request.output_path);
    if (planner_installed) removeQuietly(request.planner_output_path);
    throw RuntimeError(RuntimeErrorCode::Internal, "MOLA provider committed no snapshot");
  }
  {
    std::lock_guard<std::mutex> registry_lock(mutex_);
    const auto units = candidate_points +
                       (planner_state ? planner_state->residentUnits() : 0);
    if (!resident)
      contexts_.emplace(request.map_id, Context{provider, planner_state, candidate_points, units, planner_rebuild, request.planner_only});
    else
    {
      auto& context = contexts_.at(request.map_id);
      context.point_count = candidate_points;
      context.planner = planner_state;
      context.rebuild = planner_rebuild;
      context.force_planner_rebuild = force_planner_rebuild;
      context.planner_rebuild_retry_after = planner_rebuild_retry_after;
      context.resident_units = units;
    }
    resident_points_ = resident_points_ - old_units + units;
  }
  operation_lock.unlock();
  if (apply_result == MolaSubmapBridge::ApplyResult::Applied)
    provider->publishSnapshot(*current);

  return ApplyReport{
      request.request_id,
      request.map_id,
      reported_mode,
      apply_result == MolaSubmapBridge::ApplyResult::Duplicate
          ? "duplicate"
          : (reported_mode == ApplyMode::Replace ? "replaced" : "corrected"),
      *current,
      parsed.submaps.size(),
      current->geometry_map->point_count(),
      request.planner_only ? planner_artifact.size_bytes : artifact.size,
      request.planner_only ? planner_artifact.sha256 : artifact.sha256,
      planner_artifact.size_bytes,
      planner_artifact.sha256,
      static_cast<bool>(planner_rebuild) || force_planner_rebuild};
}
catch (const RuntimeError&)
{
  throw;
}
catch (const std::invalid_argument& error)
{
  throw RuntimeError(RuntimeErrorCode::InvalidRequest, error.what());
}
catch (const std::out_of_range& error)
{
  throw RuntimeError(RuntimeErrorCode::Conflict, error.what());
}
catch (const std::filesystem::filesystem_error& error)
{
  throw RuntimeError(RuntimeErrorCode::Io, error.what());
}
catch (const std::exception& error)
{
  throw RuntimeError(RuntimeErrorCode::Mola, error.what());
}

bool PersistentMolaRuntime::release(const std::string& map_id)
{
  static const std::regex map_pattern{"^[A-Za-z0-9][A-Za-z0-9._:/-]{0,511}$"};
  validateToken(map_id, "map_id", 512, map_pattern);
  std::lock_guard<std::mutex> operation_lock(operation_mutex_);
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = contexts_.find(map_id);
  if (found == contexts_.end()) return false;
  resident_points_ -= found->second.resident_units;
  if (found->second.rebuild) found->second.rebuild->cancelled->store(true);
  contexts_.erase(found);
  return true;
}

std::shared_ptr<MolaSubmapBridge> PersistentMolaRuntime::provider(
    const std::string& map_id) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = contexts_.find(map_id);
  return found == contexts_.end() ? nullptr : found->second.provider;
}

std::optional<NativeGeometrySnapshot> PersistentMolaRuntime::currentSnapshot(
    const std::string& map_id) const
{
  const auto source = provider(map_id);
  return source ? source->currentSnapshot() : std::nullopt;
}

std::vector<std::string> PersistentMolaRuntime::mapIds() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> result;
  result.reserve(contexts_.size());
  for (const auto& item : contexts_) result.push_back(item.first);
  std::sort(result.begin(), result.end());
  return result;
}

std::string applyModeName(const ApplyMode mode)
{
  switch (mode)
  {
    case ApplyMode::Auto:
      return "auto";
    case ApplyMode::Replace:
      return "replace";
    case ApplyMode::PoseOnly:
      return "pose_only";
  }
  return "auto";
}

std::string runtimeErrorCodeName(const RuntimeErrorCode code)
{
  switch (code)
  {
    case RuntimeErrorCode::InvalidRequest:
      return "invalid_request";
    case RuntimeErrorCode::CacheMiss:
      return "cache_miss";
    case RuntimeErrorCode::Stale:
      return "stale";
    case RuntimeErrorCode::Conflict:
      return "conflict";
    case RuntimeErrorCode::ResourceLimit:
      return "resource_limit";
    case RuntimeErrorCode::Io:
      return "io";
    case RuntimeErrorCode::Mola:
      return "mola";
    case RuntimeErrorCode::Internal:
      return "internal";
  }
  return "internal";
}
}  // namespace swarmdeck_mapping
