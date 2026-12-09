"""MGG's configuration setters reconciled against the configuration MGG
publishes (planner_config_state), level-triggered.

MGG is simulated per the contract: a setter request changes the planner's
configuration when it is delivered, and the planner then publishes its whole
configuration (a new generation when something changed); replies can be
lost, publications delayed, and a restart starts a fresh incarnation that
publishes its initial configuration.
"""

from types import SimpleNamespace as NS

import pytest

from adapters.planner_config import (
    NOT_APPLICABLE,
    UNKNOWN,
    PlannerConfigObserver,
    Reconciler,
)

REGION_OFF = (False, None, None)
BOX = (True, (5.0, -5.0, -8.7), (15.0, 5.0, 3.3))


class Future:
    def __init__(self):
        self._result = None
        self._error = None
        self._done = False

    def done(self):
        return self._done

    def result(self):
        if self._error is not None:
            raise self._error
        return self._result

    def reply(self, success=True, message=""):
        self._result = NS(success=success, message=message)
        self._done = True


def point(p):
    return NS(x=p[0], y=p[1], z=p[2])


class Service:
    def __init__(self, mgg, field):
        self.mgg = mgg
        self.field = field

    def service_is_ready(self):
        return self.mgg.ready and self.mgg.field_ready.get(self.field, True)

    def call_async(self, request):
        return self.mgg.request(self.field, request)


class SimulatedMgg:
    """One robot's MGG planner, as far as its configuration goes.

    `auto`: each request is handled as it is sent; otherwise it waits in
    `pending` for `deliver()`. `publish_delay`: publications wait in
    `unpublished` for `publish()`."""

    def __init__(self, auto=True, fleet_enabled=True):
        self.auto = auto
        # Per-field overrides of `auto` and of the services' readiness.
        self.field_auto = {}
        self.field_ready = {}
        self.fleet_enabled = fleet_enabled
        self.ready = True
        self.refuse = None
        self.hold_publications = False
        self.subscribers = []
        self.pending = []
        self.unpublished = []
        self.sent = {"region": [], "target": [], "leaving": []}
        self.futures = []
        self.most_outstanding = 0
        self.now_s = 100.0
        # The planner process's start, wall-clock nanoseconds (contract A1):
        # a later planner's is greater.
        self.incarnation = 1_790_000_000_000_000_000
        self._fresh()
        self.region_client = Service(self, "region")
        self.target_client = Service(self, "target")
        self.leave_client = Service(self, "leaving")

    def _fresh(self):
        self.generation = 1
        self.last_plan_generation = 0
        self.state = {"region": REGION_OFF, "target": None, "leaving": False}

    # The topic.
    def subscribe(self, callback):
        """A transient-local subscription: the latest state at once."""
        self.subscribers.append(callback)
        callback(self.message())

    def message(self, incarnation=None, stamp_s=None):
        region, target = self.state["region"], self.state["target"]
        stamp = self.now_s if stamp_s is None else stamp_s
        return NS(
            incarnation=self.incarnation if incarnation is None else incarnation,
            generation=self.generation,
            region_active=region[0],
            region_low=point(region[1] or (0.0, 0.0, 0.0)),
            region_high=point(region[2] or (0.0, 0.0, 0.0)),
            target_active=target is not None,
            target=point(target or (0.0, 0.0, 0.0)),
            leaving_fleet=self.state["leaving"] and self.fleet_enabled,
            fleet_enabled=self.fleet_enabled,
            last_plan_generation=self.last_plan_generation,
            stamp=NS(sec=int(stamp), nanosec=int((stamp % 1) * 1e9)),
        )

    def publish(self):
        """Send the publications held back, oldest first."""
        while self.unpublished:
            message = self.unpublished.pop(0)
            for callback in self.subscribers:
                callback(message)

    def _announce(self):
        self.now_s += 0.01
        self.unpublished.append(self.message())
        if not self.hold_publications:
            self.publish()

    # The services.
    def request(self, field, value):
        future = Future()
        self.sent[field].append(value)
        self.pending.append((field, value, future, self.incarnation))
        self.futures.append(future)
        outstanding = sum(not f.done() for f in self.futures)
        self.most_outstanding = max(self.most_outstanding, outstanding)
        if self.field_auto.get(field, self.auto):
            self.deliver(index=len(self.pending) - 1)
        return future

    def deliver(self, reply=True, index=0, field=None):
        """Handle a pending request (the oldest, or the oldest of `field`);
        `reply=False` loses its reply."""
        if field is not None:
            index = next(i for i, p in enumerate(self.pending) if p[0] == field)
        field, value, future, incarnation = self.pending.pop(index)
        if incarnation != self.incarnation:
            return  # sent to a planner that is gone
        if self.refuse is not None or (field == "leaving" and not self.fleet_enabled):
            future.reply(False, self.refuse or "fleet assignment is off")
            return
        if self.state[field] != value:
            self.state[field] = value
            self.generation += 1
        self._announce()  # published before the reply, under the mutex
        if reply:
            future.reply(True)

    def plan(self):
        """Answer an exploration plan request under the current
        configuration (contract A2): published only when that changes
        last_plan_generation, without a new generation."""
        if self.last_plan_generation != self.generation:
            self.last_plan_generation = self.generation
            self._announce()

    def restart(self):
        self.incarnation += 5_000_000_000  # started 5 s later
        self._fresh()
        self._announce()

    def view(self, field):
        return FieldView(self, field)


class FieldView:
    """One setting of a SimulatedMgg, as a server of its own."""

    def __init__(self, mgg, field):
        self.mgg = mgg
        self.field = field

    @property
    def state(self):
        return self.mgg.state[self.field]

    @property
    def sent(self):
        return self.mgg.sent[self.field]

    @property
    def pending(self):
        return [p for p in self.mgg.pending if p[0] == self.field]

    @property
    def auto(self):
        return self.mgg.field_auto.get(self.field, self.mgg.auto)

    @auto.setter
    def auto(self, value):
        self.mgg.field_auto[self.field] = value

    @property
    def ready(self):
        return self.mgg.field_ready.get(self.field, True)

    @ready.setter
    def ready(self, value):
        self.mgg.field_ready[self.field] = value

    def deliver(self, reply=True):
        self.mgg.deliver(reply, field=self.field)


def rig(mgg=None, field="leaving", **kwargs):
    mgg = mgg or SimulatedMgg()
    observer = PlannerConfigObserver()
    mgg.subscribe(observer.on_state)
    logs = []
    client = {
        "region": mgg.region_client,
        "target": mgg.target_client,
        "leaving": mgg.leave_client,
    }[field]
    reconciler = Reconciler(
        field,
        client,
        lambda value: value,
        observer.snapshot,
        field,
        logs.append,
        **kwargs,
    )
    return mgg, observer, reconciler, logs


def run(reconciler, start, end, mgg=None, step=0.1):
    """Tick from `start` to `end`, delivering whatever MGG has pending."""
    now = start
    while now <= end + 1e-9:
        reconciler.tick(now)
        if mgg is not None and mgg.auto is False:
            while mgg.pending:
                mgg.deliver()
        now = round(now + step, 6)
    return now


def test_a_value_is_confirmed_by_what_mgg_publishes_not_by_its_reply():
    mgg = SimulatedMgg()
    mgg.hold_publications = True
    mgg, _observer, leave, _logs = rig(mgg)
    leave.set(True, 0.0)
    assert mgg.sent["leaving"] == [True] and mgg.state["leaving"] is True
    leave.tick(0.1)
    assert not leave.is_confirmed(True)  # replied, not yet seen applied
    mgg.publish()
    leave.tick(0.2)
    assert leave.is_confirmed(True)
    run(leave, 0.3, 5.0)
    assert mgg.sent["leaving"] == [True]


def test_nothing_is_confirmed_or_sent_before_mgg_has_published_its_state():
    mgg = SimulatedMgg()
    observer = PlannerConfigObserver()
    leave = Reconciler(
        "leaving",
        mgg.leave_client,
        lambda v: v,
        observer.snapshot,
        "leaving",
        lambda _t: None,
    )
    leave.set(False, 0.0)
    run(leave, 0.0, 3.0)
    assert observer.leaving() is UNKNOWN
    assert not leave.is_confirmed(False) and mgg.sent["leaving"] == []
    leave.set(True, 3.0)
    run(leave, 3.0, 6.0)
    assert mgg.sent["leaving"] == []
    mgg.subscribe(observer.on_state)  # MGG comes up
    leave.tick(6.1)
    assert mgg.sent["leaving"] == [True] and leave.is_confirmed(True)


def test_an_opposing_write_in_flight_is_not_taken_for_the_wanted_value():
    """Review R2: False confirmed; True sent and applied, its reply late;
    False wanted again before any timeout. False is not confirmed (MGG
    holds True) and it is sent once the reply has come and settled."""
    mgg = SimulatedMgg(auto=False)
    mgg, _observer, leave, _logs = rig(mgg, settle_s=1.0)
    leave.set(True, 0.0)
    mgg.deliver(reply=False)  # applied and published, the reply delayed
    leave.set(False, 0.5)
    leave.tick(0.6)
    assert not leave.is_confirmed(False) and mgg.state["leaving"] is True
    mgg.futures[0].reply(True)
    leave.tick(0.7)
    leave.tick(1.6)
    assert len(mgg.sent["leaving"]) == 1  # settling
    leave.tick(1.8)
    assert mgg.sent["leaving"] == [True, False]
    mgg.deliver()
    leave.tick(1.9)
    assert mgg.state["leaving"] is False and leave.is_confirmed(False)


def test_an_old_write_executed_late_is_corrected():
    """Review R1: a write left unexecuted past its timeout runs after the
    newer one. Its effect shows in the published state, and is undone."""
    mgg = SimulatedMgg(auto=False)
    mgg, _observer, leave, _logs = rig(mgg, timeout_s=5.0, settle_s=1.0)
    leave.set(True, 0.0)
    leave.set(False, 1.0)
    leave.tick(5.1)  # the True request: no reply in 5 s
    leave.tick(6.2)  # settled: MGG still not leaving, but True was wanted...
    # ...False is wanted now, and MGG already holds False: nothing to send.
    assert mgg.sent["leaving"] == [True] and leave.is_confirmed(False)
    mgg.deliver()  # the old True runs now
    assert mgg.state["leaving"] is True
    run(leave, 6.3, 9.0, mgg)
    assert mgg.state["leaving"] is False and leave.is_confirmed(False)
    assert mgg.sent["leaving"] == [True, False]


def test_a_newer_write_overtaken_by_an_old_one_ends_on_the_newer_value():
    mgg = SimulatedMgg(auto=False)
    mgg, _observer, region, _logs = rig(mgg, field="region", timeout_s=2.0)
    region.set(BOX, 0.0)
    region.tick(2.1)  # no reply: given up
    region.set(REGION_OFF, 2.2)
    region.set(BOX, 2.3)
    run(region, 2.4, 3.5)
    assert mgg.sent["region"] == [BOX, BOX]
    mgg.deliver(index=1)  # the newer request first
    mgg.deliver()  # then the old one
    run(region, 3.6, 6.0, mgg)
    assert mgg.state["region"] == BOX and region.is_confirmed(BOX)


def test_a_lost_reply_is_no_matter_when_the_state_shows_the_write():
    mgg = SimulatedMgg(auto=False)
    mgg, _observer, leave, _logs = rig(mgg, timeout_s=5.0)
    leave.set(True, 0.0)
    mgg.deliver(reply=False)
    run(leave, 0.1, 20.0)
    assert leave.is_confirmed(True) and mgg.sent["leaving"] == [True]


def test_delayed_opposite_transitions_end_in_the_latest_wanted_state():
    mgg = SimulatedMgg(auto=False)
    mgg, _observer, leave, _logs = rig(mgg, timeout_s=1.0)
    wanted = [True, False, True, False, False, True, False]
    now = 0.0
    for value in wanted:
        leave.set(value, now)
        now += 1.7
        leave.tick(now)
        if mgg.pending:
            mgg.deliver(index=len(mgg.pending) - 1)  # newest first
        leave.tick(now + 0.1)
    run(leave, now, now + 20.0, mgg)
    assert mgg.state["leaving"] is wanted[-1] and leave.is_confirmed(wanted[-1])


def test_a_restarted_planner_is_brought_back_to_the_wanted_value():
    mgg, _observer, leave, _logs = rig()
    leave.set(True, 0.0)
    leave.tick(0.1)
    mgg.restart()  # a fresh planner: in the fleet
    leave.tick(0.2)
    assert mgg.state["leaving"] is True and mgg.sent["leaving"] == [True, True]


def test_a_restarted_planner_holding_the_wanted_value_is_left_alone():
    mgg, _observer, target, _logs = rig(field="target")
    target.set((1.0, 2.0, 3.0), 0.0)
    target.set(None, 0.1)
    run(target, 0.2, 2.0)
    mgg.restart()
    run(target, 2.1, 5.0)
    assert mgg.sent["target"] == [(1.0, 2.0, 3.0), None]


def test_only_a_new_incarnation_means_a_restart():
    """Review R3: service availability and other graph events say nothing
    about the planner's state; nothing is re-sent for them."""
    mgg, _observer, target, _logs = rig(field="target")
    target.set((1.0, 2.0, 3.0), 0.0)
    target.tick(0.1)
    mgg.ready = False
    target.tick(0.3)
    mgg.ready = True
    run(target, 0.5, 3.0)
    target.set(None, 3.0)  # the wanted value becomes the initial one
    run(target, 3.1, 5.0)
    assert mgg.sent["target"] == [(1.0, 2.0, 3.0), None]
    assert mgg.state["target"] is None and target.is_confirmed(None)


def test_a_late_message_from_an_older_planner_or_generation_is_ignored():
    mgg, observer, leave, _logs = rig()
    leave.set(True, 0.0)
    old = mgg.message()
    stale_generation = mgg.message()
    stale_generation.generation -= 1
    stale_generation.leaving_fleet = False
    observer.on_state(stale_generation)
    assert observer.leaving() is True
    mgg.restart()
    run(leave, 0.1, 1.5)
    assert observer.leaving() is True  # corrected on the new planner
    observer.on_state(old)  # the old planner's last state, delivered late
    assert observer.incarnation == mgg.incarnation
    assert observer.leaving() is True


def test_an_older_planner_never_seen_before_cannot_displace_the_current_one():
    """Review r2 F1: planner C is current; a delayed message from B, an
    older planner this observer never saw (an intermediate restart), comes
    in, then C's next message. B is stale by its incarnation (contract A1):
    ignored and logged; C stays authoritative."""
    mgg = SimulatedMgg()
    logs = []
    observer = PlannerConfigObserver(logs.append)
    mgg.restart()  # B
    from_b = mgg.message()
    from_b.leaving_fleet = True  # B's obsolete setting
    mgg.restart()  # C
    mgg.subscribe(observer.on_state)
    c = mgg.incarnation
    observer.on_state(from_b)
    assert observer.incarnation == c and observer.leaving() is False
    assert len(logs) == 1 and "older" in logs[0]
    observer.on_state(from_b)  # logged once per stale planner
    assert len(logs) == 1
    mgg.state["leaving"] = True
    mgg.generation += 1
    observer.on_state(mgg.message())  # C again
    assert observer.incarnation == c and observer.leaving() is True


def test_a_planner_restarted_with_its_clock_set_back_is_ignored_and_logged():
    """Contract A1's accepted risk: a planner started after its host's wall
    clock went back has a smaller incarnation for its whole life, and is
    ignored (with a log) until SwarmDeck or MGG restarts after the clock has
    caught up."""
    mgg = SimulatedMgg()
    logs = []
    observer = PlannerConfigObserver(logs.append)
    mgg.subscribe(observer.on_state)
    first = mgg.incarnation
    mgg.incarnation -= 10  # restarted with the clock set back
    mgg._fresh()
    mgg._announce()
    observer.on_state(mgg.message())
    assert observer.incarnation == first and logs


def test_a_restart_with_a_reset_clock_is_taken_over():
    """A simulation reset restarts the clock with the planner: the new
    planner's stamps may be older than the old one's."""
    mgg, observer, leave, _logs = rig()
    leave.set(True, 0.0)
    mgg.restart()
    fresh = mgg.message(stamp_s=0.5)
    observer.on_state(fresh)
    assert observer.incarnation == mgg.incarnation
    run(leave, 0.1, 2.0)
    assert mgg.state["leaving"] is True and leave.is_confirmed(True)


def test_a_republished_state_without_change_is_accepted():
    mgg, observer, leave, _logs = rig()
    leave.set(True, 0.0)
    again = mgg.message()
    observer.on_state(again)  # same generation: a republish
    assert leave.is_confirmed(True)


def test_repeated_mismatches_back_off_and_are_logged_once():
    mgg = SimulatedMgg()
    mgg.refuse = "busy"
    mgg, _observer, leave, logs = rig(mgg, settle_s=1.0, backoff_s=(0.5, 4.0))
    leave.set(True, 0.0)
    sent_at = [0.0]
    now = 0.0
    while len(sent_at) < 7:
        now = round(now + 0.1, 6)
        leave.tick(now)
        if len(mgg.sent["leaving"]) > len(sent_at):
            sent_at.append(now)
    gaps = [round(b - a, 6) for a, b in zip(sent_at, sent_at[1:])]
    # The refusal is read at the next tick (0.1 s), then at least the 1 s
    # settle window, then the backoff (0.5 s doubling to 4 s) if longer.
    assert gaps == [1.1, 1.1, 2.1, 4.1, 4.1, 4.1]
    assert len([line for line in logs if "busy" in line]) == 1
    mgg.refuse = None
    run(leave, now, now + 5.0)
    assert leave.is_confirmed(True)
    sent = len(mgg.sent["leaving"])
    mgg.restart()
    leave.tick(now + 5.1)  # the backoff was reset once matched
    assert len(mgg.sent["leaving"]) == sent + 1


def test_a_call_that_raises_counts_as_a_mismatching_round():
    mgg, _observer, leave, logs = rig(settle_s=1.0)

    def broken(_request):
        raise RuntimeError("DDS unavailable")

    mgg.leave_client.call_async = broken
    leave.set(True, 0.0)
    leave.tick(0.5)
    assert any("DDS unavailable" in line for line in logs)
    assert not leave.is_confirmed(True)


def test_leaving_needs_no_call_when_mgg_has_no_fleet():
    mgg = SimulatedMgg(fleet_enabled=False)
    mgg, observer, leave, _logs = rig(mgg)
    assert observer.leaving() is NOT_APPLICABLE
    leave.set(True, 0.0)
    run(leave, 0.0, 3.0)
    assert mgg.sent["leaving"] == [] and leave.is_confirmed(True)


def test_the_observed_region_and_target_are_the_published_values():
    mgg = SimulatedMgg()
    observer = PlannerConfigObserver()
    mgg.state["region"] = BOX
    mgg.state["target"] = (10.0, 0.0, 1.3)
    mgg.subscribe(observer.on_state)
    assert observer.region() == BOX
    assert observer.target() == (10.0, 0.0, 1.3)
    assert observer.leaving() is False


@pytest.mark.parametrize("backoff", [(0.0, 1.0), (2.0, 1.0)])
def test_the_backoff_must_be_positive_and_bounded_above_its_start(backoff):
    with pytest.raises(ValueError):
        rig(backoff_s=backoff)


def marks(observer):
    snapshot = observer.snapshot()
    return (snapshot.incarnation, snapshot.generation, snapshot.last_plan_generation)


def test_the_generation_a_plan_used_is_observed_without_a_new_generation():
    """Contract A2: last_plan_generation, published when a plan answered
    under a newer configuration than the last one."""
    mgg, observer, region, _logs = rig(field="region")
    assert marks(observer) == (mgg.incarnation, 1, 0)
    region.set(BOX, 0.0)
    assert marks(observer) == (mgg.incarnation, 2, 0)
    published = len(mgg.futures)
    mgg.plan()
    assert marks(observer) == (mgg.incarnation, 2, 2)
    mgg.plan()  # the same configuration again: nothing new
    assert marks(observer) == (mgg.incarnation, 2, 2)
    assert len(mgg.futures) == published
    fresh = PlannerConfigObserver()
    assert fresh.snapshot() is None


def test_a_snapshot_is_one_whole_observation_that_never_changes():
    """Review r3 finding 3: everything judged from MGG's state is judged
    from one immutable observation."""
    import dataclasses

    mgg, observer, region, _logs = rig(field="region")
    before = observer.snapshot()
    region.set(BOX, 0.0)
    after = observer.snapshot()
    assert before.region == REGION_OFF and before.generation == 1
    assert after.region == BOX and after.generation == 2
    assert after.incarnation == before.incarnation == mgg.incarnation
    assert (after.target, after.leaving, after.fleet_enabled) == (None, False, True)
    with pytest.raises(dataclasses.FrozenInstanceError):
        after.generation = 3
    assert region.is_confirmed(BOX, after) and not region.is_confirmed(BOX, before)
