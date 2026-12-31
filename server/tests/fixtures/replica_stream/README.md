# Replica stream golden fixtures (contract C0, revision 3)

These are the shared contract between stream-server and stream-ui. The controller commits them once, at `server/tests/fixtures/replica_stream/`, before either lane starts. Neither lane edits them. A change needs the controller's approval and lands in both lanes.

Do not freeze C0 until the reviewer has re-checked revision 2. It adds the pagination and adversarial cases (05 to 10) that the review asked for.

Revision 3 adds the two non-composite streams (13 to 16): a component group and an owner scope, each before and after an accepted solution. Fixtures 01 to 12 are byte-identical to revision 2.

## Files

| File | Contents |
|---|---|
| `NN-*.json` | One request and its response. `request` has the method, path, query and `If-None-Match`. `response` has the status, the `ETag`, `Cache-Control`, and the body, which is `null` for a 304. The steps marked in the table below also carry `expected_client_state`. |
| `scenario.json` | The server-side inputs, in order: `batch` events (one index refresh, with its `seq`, header and ops), `request` events naming the fixture served at that point, one `restart` (a new epoch, E2), and one `new_epoch` (the group's frame change, G2). Events of the revision-3 streams carry `stream: {session_id, component_id, robot_id}`; events without it belong to the composite. The ops are at index level: `place`, `unplace`, `upsert`, `pose`, `remove`, with transforms as 4×4 rows. |
| `make_fixtures.py` (next to `design.md`; commit it here) | The reference model of design §1.3 and §1.4 (`StreamServer`, `StreamClient`) and the generator. `--check` runs the randomized property check: 300 histories with lost responses, reloads and page sizes of 1 to 3, where the client must equal the server after catch-up. It must be run from the repository root with `PYTHONPATH=.`, because it derives run ids and component ids from `autonomy`. |

## Scenario

- Mission `5f0e6a8c-1b2d-4c3e-9f40-0123456789ab`.
- The deployment composite of `robot_0`, placed at the origin, and `robot_1`, placed at x=10, y=5.
- Every chunk has 4 points (`xyzrgba`, 80 bytes).
- The display tolerance is 0.02 m.

| Step | What it pins |
|---|---|
| 01, 02 | The bootstrap: newest first, a keyset cursor, every alive placement on each page, and exhaustion leading to `E1.<pinned head>` |
| 03 | A delta, and the tolerance: 0.05 m is sent, 0.005 m is not |
| 04 | A 304 whose ETag equals the cursor |
| 05 to 07 | **Review C1.** A paged pass keeps its base. A (slot 4) arrives in full even though it moved after B was added. Changes made mid-pass are still delivered correctly. The next pass sends transforms only. |
| 08 to 10 | **Review I4.** A mass retirement is paged. Placement removal and upsert, then slot removals, all count toward `max_records` = 2. The carried placement 2 comes with slot 6. |
| 11 | A geometry replacement keeps its slot, and a resent record carries its exact source transform |
| 12 | A restart (epoch E2): a stale cursor gets `reset: true`, a fresh bootstrap, and renumbered slots |

Revision 3, mission `7a1c2e3d-4b5f-4a6b-8c7d-9e0f1a2b3c4d`, in the component anchored at `robot_0`:

| Step | Stream | What it pins |
|---|---|---|
| 13 | group (epoch G1) | A component group before any accepted solution: one placement, index 0, `robot_id` and `run_id` null, `solution_order` null; header `composite: false`, `solution_orders: {"robot_0": null}`; records' `owner` is the submap owner |
| 14 | group (epoch G2) | The accepted solution `[3, 0]` changes the group's frame: a G1 cursor gets `reset: true` and epoch G2 |
| 15 | owner scope `robot_1` (O1) | Only `robot_1`'s own submaps, on a placement naming `robot_1` and its run, `solution_order` null |
| 16 | owner scope `robot_1` (O1) | `robot_1` accepts `[3, 0]`: not a frame change for an owner scope, so a delta with the header and a placement upsert |

`expected_client_state` appears in 02, 03, 07, 10, 11, 12 and in 13 to 16. It is the state after applying every page **of the same stream** up to and including that step, in file order: 01 to 12 are the composite, 13 and 14 the group, 15 and 16 the owner scope, each applied to its own empty model. A 304 applies nothing. `T_component_submap_f32` is rows 0 to 2, row-major, as float32 values.

## How each side uses the fixtures

### stream-ui

1. Parse every non-null `response.body`.
2. Apply the bodies in file order to an empty model per stream (01 to 12, 13 to 14, 15 to 16), and assert `expected_client_state` where it is present.
3. Check that re-applying any page changes nothing.
4. Check the invariant checks with a hand-built page. For example, take the revision-1 answer to step 05: slot 5 in full, then slot 4 as transform-only. It must be rejected as an I2 protocol error, which forces a bootstrap.

### stream-server

1. Replay `scenario.json` through the real pipeline:
   - one or more store publications per `batch`, then one `ReplicaIndex.refresh()`, so each batch is exactly one `seq`;
   - placements injected through `deployment_placements`;
   - the epoch factory yields `E1`, then `E2` after `restart`, for the composite; `G1`, then `G2` at the frame change, for the group; `O1` for the owner scope;
   - a `place` op with a null `robot_id` is the group's placement: its `solution_order` is the one each publisher of that batch's upserts publishes (null publishes the pre-optimizer sentinel `[0, -1]`).
2. Serve each `request`, and assert the status, the `ETag` and the body.

Only these may be normalised:
- chunk `sha256` values are mapped to the placeholders in `scenario.json` `hash_placeholders` by first appearance, because the store computes real hashes from content;
- `header.snapshot_id` and `header.sources[].snapshot_id` are opaque. The server only checks that each is 64 lowercase hex characters.

The header fields `frame_id`, `frame_revision`, `composite`, `solution_order` and `solution_order_known` are literal. So are the placements' `run_id` and `component_id`, which are derived with `robot_run_id` and `component_id_for_anchor`.
