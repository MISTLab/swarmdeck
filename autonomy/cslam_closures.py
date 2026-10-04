"""One record per inter-robot closure decision of each Swarm-SLAM solve.

The gate decision, the trusted and final GNC weights and the consumer's
adoption outcome are independent facts and stay separate fields. A closure the
gate refused never reached the final GNC solve: its ``gnc_weight`` is None,
never a fabricated 0. ``status`` is a display classification of the final
weight, not an adoption or verification claim.
"""

import hashlib
import json
import math
from collections import deque

CLOSURE_PANEL_LIMIT = 100
# GNC weights at or above this display as accepted; display only.
CLOSURE_ACCEPTED_WEIGHT = 0.5
CLOSURE_STATUSES = ("accepted", "rejected_gnc", "rejected_gate", "unknown")
# How `Bridge.optimized` disposed of the solution carrying the decision.
CLOSURE_ADOPTION_STATUSES = ("adopted", "deferred", "unchanged", "rejected", "ignored")
CLOSURE_RECORD_FIELDS = (
    "id",
    "from",
    "to",
    "solution_order",
    "gate_decision",
    "gnc_weight",
    "trusted_weight",
    "status",
    "adoption_status",
    "first_link",
    "sim_s",
)
# Both map-authority consumers (`adapters/mapping_authority.py`,
# `adapters/peer_coordination.py`) drop a larger message whole.
AUTHORITY_MAX_BYTES = 32_768
_MAX_COUNTER = 2**53 - 1


def closure_id(mission_id, endpoint_from, endpoint_to, registration, solution_order):
    """Stable identity of one decision: mission, endpoints, registration, solve."""

    identity = json.dumps(
        [mission_id, list(endpoint_from), list(endpoint_to), registration]
        + [list(solution_order)],
        separators=(",", ":"),
    )
    return hashlib.sha256(identity.encode()).hexdigest()[:20]


def _endpoint(value):
    if (
        isinstance(value, list)
        and len(value) == 2
        and all(type(item) is int and 0 <= item <= _MAX_COUNTER for item in value)
    ):
        return value
    return None


def _weight(value):
    if type(value) in (int, float) and math.isfinite(value) and 0.0 <= value <= 1.0:
        return float(value)
    return None


def _weights(closures):
    weights = {}
    for closure in closures if isinstance(closures, list) else ():
        if not isinstance(closure, dict):
            continue
        first, second = _endpoint(closure.get("from")), _endpoint(closure.get("to"))
        if first is not None and second is not None:
            weights[(tuple(first), tuple(second))] = _weight(closure.get("weight"))
    return weights


def closure_status(gate_decision, gnc_weight):
    if gate_decision == "refused":
        return "rejected_gate"
    if gnc_weight is None:
        return "unknown"
    return "accepted" if gnc_weight >= CLOSURE_ACCEPTED_WEIGHT else "rejected_gnc"


def closure_records(diagnostics: dict, solution: dict) -> list[dict]:
    """Records for every inter-robot gate decision in one solve's diagnostics.

    ``solution`` carries ``mission_id``, ``solution_order`` ([clock,
    optimizer]), ``adoption_status`` and ``sim_s`` (None when unknown).
    Weights join on the candidates' normalized endpoints; each solve's own
    closure list, never factor indices across solves.
    """

    decisions = diagnostics.get("gate_decisions")
    if not isinstance(decisions, list):
        return []
    final = _weights(diagnostics.get("closures"))
    trusted_solve = diagnostics.get("trusted_pre_solve")
    trusted = _weights(
        trusted_solve.get("closures") if isinstance(trusted_solve, dict) else None
    )
    order = list(solution["solution_order"])
    records = []
    for decision in decisions:
        if not isinstance(decision, dict):
            continue
        first, second = _endpoint(decision.get("from")), _endpoint(decision.get("to"))
        if first is None or second is None or first[0] == second[0]:
            continue
        key = (tuple(first), tuple(second))
        gate_decision = decision.get("decision")
        if not isinstance(gate_decision, str):
            gate_decision = None
        # The gate kept a refused candidate out of the final solve.
        gnc_weight = None if gate_decision == "refused" else final.get(key)
        trusted_weight = None if gate_decision == "refused" else trusted.get(key)
        registration = decision.get("stamp_ns")
        if type(registration) is not int:
            registration = None
        records.append(
            {
                "id": closure_id(
                    solution["mission_id"], first, second, registration, order
                ),
                "from": list(first),
                "to": list(second),
                "solution_order": order,
                "gate_decision": gate_decision,
                "gnc_weight": gnc_weight,
                "trusted_weight": trusted_weight,
                "status": closure_status(gate_decision, gnc_weight),
                "adoption_status": solution["adoption_status"],
                "first_link": decision.get("first_link") is True,
                "sim_s": solution["sim_s"],
            }
        )
    return records


def fenced_closure_epochs(core, message):
    """The solution's epoch vector when it belongs to this lifetime, else None.

    Mission, this robot's own map epoch and every known peer epoch must hold;
    a solution built on an older peer graph is not a current decision.
    """

    if message.mission_id != core.mission_id:
        return None
    try:
        epochs = tuple(int(epoch) for epoch in message.robot_map_epochs)
    except (TypeError, ValueError):
        return None
    if (
        len(epochs) != len(core.robot_map_epochs)
        or epochs[core.robot_index] != core.map_epoch
        or any(
            epoch < core.robot_map_epochs.get(index, 0)
            for index, epoch in enumerate(epochs)
        )
    ):
        return None
    return epochs


class ClosureHistory:
    """The latest decisions for the panel, and a count of every one recorded."""

    def __init__(self, limit=CLOSURE_PANEL_LIMIT):
        self._entries = deque(maxlen=limit)
        # Every solve recorded under a still-current epoch vector. Optimizers
        # republish their cached result with its solve order, interleaved with
        # other optimizers' solves; each solve is still one set of decisions.
        self._solutions = set()
        self._pruned_for = None
        self.total = 0

    def add(self, epochs, solution_order, records):
        """Record one solve once; False when this solve was already recorded."""

        solution = (*epochs, *solution_order)
        if solution in self._solutions:
            return False
        self._solutions.add(solution)
        for record in records:
            self._entries.append((tuple(epochs), record))
        self.total += len(records)
        return bool(records)

    def panel(self, robot_map_epochs):
        """Records still valid for the current peer lifetimes, oldest first."""

        def current(epochs):
            return all(
                epoch >= robot_map_epochs.get(index, 0)
                for index, epoch in enumerate(epochs)
            )

        if robot_map_epochs != self._pruned_for:
            self._pruned_for = dict(robot_map_epochs)
            self._entries = deque(
                (entry for entry in self._entries if current(entry[0])),
                maxlen=self._entries.maxlen,
            )
            # A retired vector can never pass the fence again.
            width = len(robot_map_epochs)
            self._solutions = {
                solution for solution in self._solutions if current(solution[:width])
            }
        entries = [entry for entry in self._entries if current(entry[0])]
        return [record for _, record in entries]


def authority_json(message):
    """The map-authority wire text, as `Bridge._send_authority` serializes it."""

    return json.dumps(message, allow_nan=False)


def fit_closure_panel(message, records, total, max_bytes=AUTHORITY_MAX_BYTES):
    """``message`` with the newest closure records its transport can carry.

    Older records are left out before the authority itself would be dropped.
    """

    peer_slam = {**message["peer_slam"], "closures": [], "closure_total": total}
    size = len(authority_json({**message, "peer_slam": peer_slam}))
    kept = 0
    for record in reversed(records):
        size += len(authority_json(record)) + (2 if kept else 0)
        if size > max_bytes:
            break
        kept += 1
    peer_slam["closures"] = list(records[len(records) - kept :]) if kept else []
    return {**message, "peer_slam": peer_slam}


def _optional_weight(value):
    if value is None:
        return None
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("invalid closure weight")
    if not 0.0 <= value <= 1.0:
        raise ValueError("invalid closure weight")
    return value


def validate_closure_record(record):
    if not isinstance(record, dict) or set(record) != set(CLOSURE_RECORD_FIELDS):
        raise ValueError("invalid closure record")
    if not isinstance(record["id"], str) or not 0 < len(record["id"]) <= 128:
        raise ValueError("invalid closure id")
    for field in ("from", "to", "solution_order"):
        if _endpoint(record[field]) is None:
            raise ValueError("invalid closure endpoint")
    gate_decision = record["gate_decision"]
    if gate_decision is not None and (
        not isinstance(gate_decision, str)
        or not 0 < len(gate_decision) <= 32
        or not gate_decision.replace("_", "").isalpha()
        or not gate_decision.islower()
    ):
        raise ValueError("invalid closure gate decision")
    gnc_weight = _optional_weight(record["gnc_weight"])
    _optional_weight(record["trusted_weight"])
    status = record["status"]
    if status not in CLOSURE_STATUSES:
        raise ValueError("invalid closure status")
    # A refused closure never reached the final solve: no weight, and only
    # the gate's verdict. Every other status is the weight's classification.
    if (gate_decision == "refused" and gnc_weight is not None) or status != (
        closure_status(gate_decision, gnc_weight)
    ):
        raise ValueError("invalid closure status")
    if record["adoption_status"] not in CLOSURE_ADOPTION_STATUSES:
        raise ValueError("invalid closure adoption status")
    if type(record["first_link"]) is not bool:
        raise ValueError("invalid closure first link")
    sim_s = record["sim_s"]
    if sim_s is not None and (
        type(sim_s) not in (int, float) or not math.isfinite(sim_s) or sim_s < 0
    ):
        raise ValueError("invalid closure sim time")
    return dict(record)


def validate_closure_panel(closures, total):
    """Validate the peer report's optional ``closures``/``closure_total`` pair."""

    if not isinstance(closures, list) or len(closures) > CLOSURE_PANEL_LIMIT:
        raise ValueError("invalid peer closure records")
    if type(total) is not int or not len(closures) <= total <= _MAX_COUNTER:
        raise ValueError("invalid peer closure total")
    return [validate_closure_record(record) for record in closures]
