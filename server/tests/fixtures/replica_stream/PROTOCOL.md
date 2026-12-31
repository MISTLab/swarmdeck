<!-- Normative copy of section 1 of the map-streaming design (contract C0, revision 3). Do not edit without updating both server and UI. -->

## 1. Protocol

### 1.1 Endpoint

```
GET /api/autonomy/replicas/components/stream/{session_id}
    ?component_id=<catalogue component id | deployment:<session_id>>   required
    &robot_id=<robot>          optional: owner scope (that robot's own submaps in component_id)
    &cursor=<opaque>           optional: absent means bootstrap
    &max_records=<int>         optional: default 512, clamped to 1..4096
If-None-Match: "<cursor>"      the client sends its current cursor, if it has one
Accept-Encoding: gzip
```

It sits on the existing replica views router, next to `/components/view` in `replica_views.py`. The route inventory test gains the line.

**Rules for `max_records`**
- A page holds at most `max_records` *entries*. Every kind of change is an entry (§1.3): a placement upsert, a placement removal, a slot removal, a full submap record, or a transform-only change. Removals and placement operations are therefore bounded like everything else. Fixtures 08 to 10 pin a mass retirement paged at 2 entries.
- There is also a soft cap of 256 KB of uncompressed body, which covers all entries. The page is cut at the first entry that crosses it. A single entry larger than the cap is sent alone.
- The only content outside the count is:
  - the header;
  - the *carried placements*: the current state of each placement referenced by a full record in the page, if it changed after the pass base. There are at most as many as the page's records, and in practice one per robot.
- The cut is always between entries, never inside one.

**Responses**

| Status | When | Body | Headers |
|---|---|---|---|
| 200 | there is something to apply | a page (§1.2) | `ETag: "<page.cursor>"`, `Cache-Control: no-cache`; `Content-Encoding: gzip` when the body is over 1 KB and the client accepts it |
| 304 | the cursor is a delta cursor equal to `<epoch>.<head>`, and `If-None-Match` equals it | none | `ETag: "<cursor>"` |
| 400 | the cursor is malformed | `{"error"}` | |
| 404 | the component is unknown, or the composite has fewer than two members (as `/components/view` today) | `{"error"}` | |
| 409 | the component is syncing (publishers disagree on the solution) or conflicting (the same `LookupError`/`ValueError` rules as the catalogue) | `{"error", "retry_ms": 2000}` | The cursor stays valid; the client keeps what it shows. |
| 413 | a budget overflow, as today | `{"error"}` | |

A well-formed cursor from another epoch, or one the server can no longer serve, is **not** an error. The server answers 200 with `reset: true` and bootstrap page 1.

### 1.2 Page

This is the normative shape. The exact bytes are in `fixtures/*.json`.

```jsonc
{
  "version": 1,
  "kind": "replica_stream_page",
  "session_id": "…", "component_id": "deployment:…", "robot_id": null,
  "epoch": "E1",                 // opaque, [A-Za-z0-9]{1,32}
  "reset": false,                // true: drop every placement and slot before applying
  "cursor": "E1.2",              // send this next; opaque to the client
  "head": 2,                     // the server's newest batch when it answered
  "complete": true,              // false: request again at once with `cursor`
  "header": {                    // always present and current at `head`
    "frame_id": "deployment",
    "frame_revision": "deployment",   // changes iff the drawing frame changes (§1.7)
    "composite": true,
    "solution_order": null,           // same meaning as the view's field
    "solution_order_known": true,
    "solution_orders": {"robot_0": [5, 0]},   // non-composite streams only: {robot: [clock, id] | null}
    "snapshot_id": "<64 hex>",        // publication identity, for labels and tracing
    "sources": [{"robot_id", "session_id", "revision", "snapshot_id"}]
  },
  "placements": [{               // upserted by index; indices are never reused in an epoch
    "index": 0, "robot_id": "robot_0",       // string | null (a component group)
    "run_id": "…",                           // string | null (a component group)
    "component_id": "component:…",
    "solution_order": [5, 0],                // [clock, optimizer id] | null (no accepted solution)
    "T_world_component": [[4x4]], "T_world_navigation": [[4x4]]
  }],
  "removed_placements": [1],     // drops the placement AND every slot on it
  "removed": [0],                // slots removed one by one (tombstone, relay withdrawn)
  // Every list is in ascending index/slot order except `submaps`, which follows the entry
  // order (a delta pass: slot order; a bootstrap: newest first).
  "submaps": [{                  // upserted by slot; a slot is one submap_id for the epoch
    "slot": 3, "submap_id": "robot_0/<run>/submap/2", "owner": "robot_0", "placement": 0,
    "geometry_revision": 1, "observed_at_ns": 400, "resolution_m": 0.2,
    "bounds": [[x,y,z],[x,y,z]],  // in the submap frame
    "chunks": [{"sha256", "encoding", "size_bytes", "point_count", "bounds"}]
  }],
  "transforms": "<base64>"       // records of <u32 slot><12 x f32 T_component_submap rows 0..2>,
                                 // little-endian, 52 B each, in ascending slot order
}
```

**Removing something the client does not hold** (a slot or a placement) is a no-op. The server may send removals of things born and removed after the client's base, because it does not track what each client holds.

**Placements**
- A deployment composite has one placement per member robot run, with the same values as today's `members` records.
- A real (verified-merge) component, or an owner scope, has a single placement, index 0, with an identity `T_world_component` and `T_world_navigation`.
  - A component group (no `robot_id` in the request): the placement's `robot_id` and `run_id` are `null`, and its `solution_order` is the group's (`[clock, id]`, or `null` before an accepted solution).
  - An owner scope (`robot_id=` in the request): the placement's `robot_id` is the owner, its `run_id` the owner's run, and its `solution_order` the owner's own (`[clock, id]` or `null`).
- The header of a non-composite stream has `composite: false`, `solution_order` (`[clock, id]` or `null`), `solution_order_known`, and `solution_orders` (`{robot: [clock, id] | null}`, the publishers' own orders). `frame_revision` is an opaque string. A group's frame changes with its optimizer id (or when the pre-optimizer sentinel becomes known); an owner scope's with the owner's run or graph epoch (§1.7).
- A submap record's `owner` is always the submap's owner robot (the first segment of its id), also on a group placement whose `robot_id` is `null`.
- The client draws slot `s` with `T_world_component[placement(s)] · T_component_submap(s)`, composed in float64.

**Size**
- A submap record is about 400 to 600 B of JSON (fixtures: about 520 B), and a transform is 52 B (70 B in base64).
- At 5000 submaps a full bootstrap is about 2.6 MB uncompressed and about 0.8 MB gzipped, in 10 pages. The view today is 14 MB.
- A keyframe delta is about 0.6 KB plus 70 B for each submap that moved visibly.

### 1.3 Sequence, cursor, epoch and order (server rules)

The reference model is `StreamServer` in `make_fixtures.py`. The fixtures come from it, and its property check exercises these rules.

**State**

The index processes all changes gathered by one refresh as a single **batch**, and gives the batch the next `seq` (1, 2, …). `head` is the newest `seq`. The header may change on its own; a header-only batch still advances `head`.

Every changeable thing has an **order key**:

| Key | Thing |
|---|---|
| `(0, index)` | placement |
| `(1, slot)` | slot |

State kept per key:

| Key | Fields |
|---|---|
| Placement | `birth`, `seq` (last upsert), `removed` (seq, or none) |
| Slot | `birth`, `gseq` (last geometry or placement-index change), `pseq` (last change of the *published* transform, §2.4), `removed` (seq, or none), `implied` (removed because its placement was removed) |

The **change log** is an append-only list of `(seq, key)`, one entry per key changed in a batch. It is sorted by `seq` by construction, so "the keys changed after C" is a bisection plus a slice of the log, with no scan of the records. Compaction is exception E5: when the log exceeds 4 × live keys + 1024 entries, it is rebuilt from the per-key seqs. Removed keys keep their `(removed, key)` entry for the whole epoch, as plain ints.

**The entry for a key, relative to a base C** (at the moment the page is rendered)

| Key state | Entry |
|---|---|
| Placement, `removed > C` | `removed_placements` |
| Placement, removed at or before C | nothing |
| Placement, `seq > C` | a placement upsert |
| Slot, `removed > C`, not `implied` | `removed`. This does **not** depend on whether the client ever saw the slot: a client may hold slots born after its base, sent during a pass (reference-model finding). Removing an unknown slot is a no-op. |
| Slot, `implied` | nothing: the placement removal covers it |
| Slot, `gseq > C` | a **full record**, plus its transform |
| Slot, else `pseq > C` | a **transform-only** entry |
| Anything else | nothing (not counted) |

**A delta pass** (review C1)

A pass is defined by `(base C, pinned head T, position)`.

1. It starts from a cursor `<epoch>.<C>`. The server pins `T = head`.
2. **Every page of the pass is judged against the same base C.** Whether an entry is sent in full or as a transform only is decided against C, never against an advancing cursor.
3. A page takes the keys changed after C (from the log) that are greater than the position, in key order. It skips those whose entry is nothing, and takes up to `max_records` entries, within the byte cap.
4. If entries remain, the cursor is `<epoch>.d<C>.<T>.<k>.<n>`, where `(k, n)` is the last key sent, and `complete` is false.
5. When the keys are exhausted, the cursor becomes `<epoch>.<T>`, and `complete = (T == head)`.
6. A key that changed after the pass started, at a position already passed, has `seq > T`. The next pass, whose base is T, therefore sends it.
7. A key that changed after the pass started, at a position not yet passed, is sent in this pass with its current state (judged against C) and possibly again in the next pass. Application is idempotent.
8. Placement upserts sort before every slot (key `(0, …)`), and each page also carries any changed placement its records reference. So I3 holds even for a placement created mid-pass.

Review C1's exact case is fixture 05. Client at 2; A (slot 4) added at 3 and moved at 5; B (slot 5) added at 4; `max_records=1`.
- Revision 1 ordered entries by `max(gseq, pseq)` and advanced the base with the cursor. It sent B first, then A as transform-only, which breaks I2.
- Now the pass keeps base 2: A (key `(1,4)`) comes first and in full.
- Fixture 06 changes both A and B mid-pass, and B still arrives in full with its current transform.
- Fixture 07's next pass (base 5) sends transforms only.
- The reference model's negative control, where the base advances mid-pass, fails 100 of 100 random histories. The rule above passes 300 of 300.

**Bootstrap**
1. There is no cursor, a cursor from another epoch, or a `b` cursor.
2. `H` is pinned on page 1, which has `reset: true`.
3. Records alive with `birth ≤ H` are sent in full, newest first by `(observed_at_ns desc, slot desc)`, using the keyset position of the cursor `<epoch>.b<H>.<observed_at_ns>.<slot>`. Every bootstrap page carries all alive placements. They are outside the count and bounded by one per robot, because a robot has at most one alive placement.
4. When the keyset is exhausted, including on page 1 if everything fit, the cursor becomes `<epoch>.<H>` and `complete = (H == head)`. Changes after H then arrive through an ordinary pass with base H:
   - records born after H;
   - records whose geometry changed after H, including a changed `observed_at_ns` that moved their keyset position;
   - removals after H.

**Cursor grammar** (opaque to the client, at most 128 characters)

| Form | Meaning |
|---|---|
| `<epoch>.<C>` | everything up to C is applied; no pass is open |
| `<epoch>.d<C>.<T>.<k>.<n>` | a pass with base C and pinned head T, applied up to key `(k, n)` |
| `<epoch>.b<H>.<observed_at_ns>.<slot>` | a bootstrap pinned at H, up to that keyset position |

- A 304 is returned only for the form `<epoch>.<head>` when `If-None-Match` equals it.
- `<epoch>.<C>` with `C = head` and no `If-None-Match` gets a 200 with no entries.

**Page selection cost.** On a warm pass, a page costs O(changed keys after C that are greater than the position). The server keeps a small LRU of *pass plans* (the sorted key list per `(epoch, C, T)`), so a long catch-up is not re-sorted on every page. A plan is extended with the keys logged after T when a page is rendered. Bootstrap order is exception E2: sorted once per pinned H and cached in the same LRU.

**Slot and placement numbering**
- New placements in a batch get the next indices in ascending `robot_id` order.
- New records get the next slots in ascending `(placement index, submap_id)` order.
- Slots and indices are never reused within an epoch. A geometry replacement keeps its slot.

**Epoch**
- The production value is 16 hex characters of `sha256(process nonce, session, component_id, robot_id, frame_revision, generation)`.
- Tests inject a factory that returns `E1`, `E2`, ….

### 1.4 How the client applies a page (normative)

1. If `reset` is true, drop every placement and slot, and cancel downloads for chunks no slot still needs. Decoded chunk bytes are kept in the HTTP cache, not in the model.
2. Replace the header.
3. Upsert `placements` by `index`.
4. Apply `removed_placements`: drop each placement and every slot on it. An unknown index is a no-op.
5. Apply `removed`: drop each slot. An unknown slot is a no-op.
6. Upsert `submaps` by `slot`. Compare the held chunk list with the new one, **per chunk** (sha256):
   - keep the chunks in both lists;
   - release the chunks only in the old list;
   - queue the chunks only in the new list.

   A geometry replacement therefore removes exactly the old chunks' points and voxels (§3.5, §3.6).
7. Decode `transforms` and set `T_component_submap` for each slot.

The reference implementation is `StreamClient` in `make_fixtures.py`.

**Invariants**

| # | Invariant |
|---|---|
| I1 | Every submap record has its transform in the same page. |
| I2 | Every slot in `transforms` is held after step 6. |
| I3 | Every record's `placement` is held after step 4. |

If any of I1 to I3 fails, the client treats it as a protocol error: it drops its cursor and bootstraps again.

Further rules:
- A page is applied atomically. The cursor advances only after the whole page is applied.
- Applying a page twice is a no-op.

### 1.5 Priority: newest and nearest first

- **Server (metadata):** bootstrap pages are newest first. The newest submaps are where the robots are now, so the first page (about 1 s on a slow link) already describes the area around the fleet.
- **Client (chunks):** among the selected chunks not yet downloaded, it fetches first the chunk whose bounds centre is nearest the *focus*, placed by `T_world_component · T_component_submap`. Ties go to the newest `observed_at_ns`.
  - The focus is the followed robot, else the camera target.
  - The queue is re-sorted when the focus moves more than 5 m, or after 64 dequeues.
- Chunks are about 160 times heavier than their metadata, so nearest-first on the client decides what appears first. The server does not need to know the camera.

### 1.6 Resumption

- **Network failure, or a tab resuming from hidden:**
  - the client keeps its model and cursor, and retries the same cursor with backoff (1 s, 2 s, 4 s, up to 15 s);
  - a cursor stays valid for the whole epoch, so a reconnect gets exactly what it missed;
  - WebSocket reconnects are unrelated, because the stream is plain HTTP.
- **Server restart:** the epoch changes, so the next page is `reset: true` plus a bootstrap. The chunk bytes come back from the browser HTTP cache (`immutable` plus `force-cache`), so this costs about the metadata alone: roughly 0.8 MB gzipped at 5000 submaps.
- **Page reload:** the model is gone, so the client bootstraps, with the same cache benefit. The cursor is not persisted in `sessionStorage`: without the model it would be useless.

### 1.7 What invalidates the stream

| Event | Effect |
|---|---|
| New or replaced submap geometry | delta: a `submaps` entry, same slot |
| Submap tombstoned, run retired, relay withdrawn | delta: `removed` |
| **Owner authority change elsewhere**: the owner of a relayed submap starts or stops publishing it directly (in any component), its publication becomes invalid or valid again, it tombstones the id, or its run is retired | delta in **every** assembly that relays or tombstones that owner's ids (cross-component dependency, §2.4): `removed` for relays that must hide, full records for relays that become visible, and 409 for a group whose owner publication became invalid |
| SLAM correction moves a submap by ≥ 0.02 m (D3) | delta: a `transforms` entry only |
| Correction below 0.02 m | nothing; bounded drift (§2.4) |
| Composite member placement moves (`T_world_component`) | delta: that placement re-sent, exact. The client rewrites one placement row, which is O(1) (§3.5). The worker re-voxelises only if the move reaches half a voxel (exception E3). |
| Composite member joins | delta: new placement plus its submaps |
| Composite member leaves, or its run or component changes (robot map reset, joining a merge) | delta: `removed_placements`; a new placement index for the new run or component |
| Solution clock advances within one optimizer (`order[1]` unchanged) | delta: header only; transforms as they move |
| **Frame change** for a real component: `frame_id`, optimizer id `order[1]`, or the pre-optimizer sentinel becoming known | **new epoch**, `reset: true`, `header.frame_revision` changes, so the client resets the view |
| **Owner scope:** the robot's `run_id`, or its component's graph epoch, changes | **new epoch** (this was `frameKey` for robot scope) |
| Mission change | a different session, so a different stream. The old index is dropped. |
| `reset_optimized_maps` or a simulation reset; server restart | **new epoch** (the generation or the nonce changes) |
| Component syncing or conflicting | 409 with `retry_ms`; the cursor stays valid. When it recovers, the index emits the difference from the last consistent state. |
| Composite drops below two members | 404, as today. The client keeps its last display until the selection changes. |

The replica safety model is unchanged:

- mission and run fencing, map epochs, component identity and the solution-order rules are all enforced where they are today, in the normaliser and the assembly (§2.3, §2.4);
- chunks stay immutable and content-addressed. The server verifies sha256 on upload. The client keeps its size and point-count checks.

The stream carries no more authority than the view did. Goals still go through `/components/live/.../goal`, which fences them against the current index (§2.6).

### 1.8 Transport: paged polling, not HTTP streaming or WebSocket push

The facts that decide it:

- **nginx** (`deploy/docker/nginx.conf`, `location /api/`):
  - HTTP/1.1 to the upstream;
  - `proxy_buffering` on (the default);
  - `proxy_read_timeout 60s`;
  - no gzip.
- **The browser to nginx:** HTTP/1.1 (`listen 80`, no http2), so there are **6 connections per origin**. `/ws` already holds one, and the live, status, index and catalogue polls share the rest.
- **The operator's link** is an SSH tunnel with a 120 to 240 ms round trip. It drops (the diagnosis saw WebSocket gaps and closes).
- **Ownership:** `deploy/` belongs to neither lane. A design that needs an nginx change needs a third owner.

| | Paged polling (chosen) | Chunked HTTP stream | WebSocket push |
|---|---|---|---|
| nginx change | none | needs `X-Accel-Buffering: no` per response, heartbeats under 60 s, and `proxy_read_timeout` or `proxy_buffering` tuning to be reliable | a new `location` for a second socket, or sharing `/ws` |
| Slow or lossy link | every page is bounded and has its own timeout; a lost page is simply requested again with the same cursor | a broken stream loses whatever was in flight, so it needs the same cursor to resume; buffering adds latency | TCP head-of-line blocking: 512 KB of map on the telemetry socket delays telemetry by about 1.7 s at 300 KB/s. The flicker fix depends on fresh WebSocket telemetry, within the overlay's 3 s budget. A second socket needs its own backpressure and resume. |
| Connection budget (6) | one short request at a time | holds a connection for good | holds one; shares `/ws` or adds one |
| HTTP caching | ETag/304 when idle; chunks keep `immutable` | none | none |
| Idle cost | one 304 of about 200 B every 2 s, O(1) on the server | a heartbeat | a heartbeat |
| Change latency | at most the poll period (2 s), and 0 while `complete` is false | about 0 | about 0 |
| Testability | plain request and response, so golden fixtures work | harder | harder |

Map changes arrive at keyframe cadence (seconds), and the cursor makes a missed poll free, so a 2 s latency costs nothing. What decides the choice is resumability plus bounded requests. Streaming and WebSocket would both have to rebuild those, on top of an nginx change.

Long-polling can be added later without breaking compatibility, using a `wait_ms` parameter and an `asyncio.Event` per index. It is deliberately left out now, because it holds one of the 6 connections.

### 1.9 ETag and 304: where they help

| Resource | ETag | Effect |
|---|---|---|
| Stream page | `"<cursor>"` | Idle view: 304 of about 200 B, O(1) on the server (`head` is read without encoding). This replaces the idle refetch of 7 to 14 MB every second (cause 3). |
| Legacy full view `/components/view` | `"view-<nonce>-<identity>"`; the identity is the composite key or the component `snapshot_id` | 304 for the acceptance script and other old clients. The body is encoded once per identity, off the event loop (§2.6). |
| Catalogue `/components` | the sha256 of the encoded bytes (16 hex) | 304 on the 10 s poll when nothing changed (about 60 KB saved per poll). |
| 2D PNG `/api/map/optimized/{scope}` | already has one (`map_routes.py:457-480`) | The UI fetches only when `seq` moves and passes `no-store`. Switching to `no-cache` is optional and harmless. |
| Chunks | already `"<sha256>"` plus `immutable` | unchanged |

### 1.10 Chunk transport

The chunk transport is unchanged: `GET /api/autonomy/chunks/{sha256}`, cached by the browser.

- The client allows 4 downloads at once, up from 3. Six connections per origin, minus `/ws`, minus one for polls, leaves 4.
- A batch endpoint is deferred (D8). With the GIL no longer saturated, a chunk request should cost one round trip plus its transfer, not the 0.6 to 1 s seen during saturation. Measure first.
- If a batch endpoint is added later, the client can write each chunk into Cache Storage under its single-chunk URL. A reload would then still hit a cache.

---

