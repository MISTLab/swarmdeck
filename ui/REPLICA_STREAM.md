# Tactical 3D replica stream

The tactical map uses `/api/autonomy/replicas/components/stream/{session_id}`.
It does not fall back to the legacy full-view endpoint. Deploy it with the
stream-enabled server. The Inspector and 2D raster paths are unchanged.

- Pages resume from an in-memory cursor. Incomplete pages continue immediately;
  a complete stream is polled conditionally every 2 seconds.
- Each page and chunk has its own 15-second timeout. A failed request never
  clears arrived geometry. Chunk retries continue indefinitely while selected;
  failure-to-success transport transitions reactivate waiting retries. Healthy
  conditional polls do not reset a failing chunk's capped backoff.
- Chunk requests use the existing immutable URLs with `force-cache`, four at
  a time. The nearest bounds centre to the followed/camera focus is prioritized.
- A monotonic hash threshold bounds announced chunk bytes to 256 MiB and stays
  unchanged across quality tiers. During stream growth, point strides only
  double. Lowering quality compacts held point ranges in place with **zero new
  chunk requests**. Raising quality retains drawn terrain and fetches only
  chunks needing a finer point stride or missing from the worker cache, using
  `force-cache`. Full-detail chunks are not reread. Metadata, cursor and polling
  cadence stay unchanged.
- Points stay in local frames. Pose changes upload only the changed slot or
  placement matrix rows. The terrain worker retains raw local arrays under a
  separate 256 MiB guard, alongside its derived centroids and 16-metre tiles.
  Quality changes rebuild voxels and mesh from these arrays, replacing drawn
  tiles only when ready. Removed chunks release their arrays; guard evictions
  are reported so an upgrade can refill them instead of silently losing detail.
  The main thread retains only the selected, strided GPU point ranges.
- Selection and epoch changes fence worker replies by generation. Quality
  edits stay in the ordered worker sequence, preserving queued tile removals.
  Hidden views pause requests and resume their held cursor. Clearing a selection
  forgets its display state so selecting it again bootstraps. Owner removals stay
  in the current worker generation so queued tile tombstones remain applicable.
- The status displays known submaps, downloaded/selected chunks, loading state,
  and the number waiting to retry. There is no announced submap total in the
  frozen stream header.
- New views retain the automatic ceiling opening. Worker tiles carry weighted
  5-cm height histograms from their transformed centroids. The first available
  tile histogram estimates the floor's tenth percentile; the cut is then fixed.
  A manual ceiling adjustment always takes precedence.

## Checks

```
npm run check
npm test
npm run build
SWARMDECK_REPLICA_BASE_URL=https://example.invalid npm run test:replica-http
```

The opt-in HTTP checks must run against an existing service, not a simulation
started by this UI test suite. `replicaStreamFixtures.test.ts` reads the shared
C0 revision-3 fixtures under `server/tests/fixtures/replica_stream`, with an
independent model for composite, component-group and owner streams. Non-composite
group placements have null robot/run IDs; owner placements retain their run ID.
Placement and per-publisher solution orders may be null before optimization.

## Controller-approved design follow-ups

- Section 6.4's attribute accounting is **19 bytes per drawn point**, not 16:
  position 12, slot 4, and normalized RGB 3. The cost test measures these bytes.
- If selected nonempty chunks outnumber the point budget, index zero from each
  chunk necessarily survives every power-of-two stride. Stop at one per chunk
  and report partial; a separate chunk-count budget is a future contract decision.
- Worker quality edits, eviction feedback, generation fields and tile height
  histograms are UI-internal, not
  additions to the frozen HTTP protocol. The height percentile is approximate
  after local centroid reduction and pose tolerances.
- The controller owns updates to `docs/operations/replica-components.md` and
  `docs/operations/performance.md`, and live GPU/network validation.
