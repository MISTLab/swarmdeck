"""One MGG service reconciled to the latest value the adapter wants.

The service here is simulated: a request changes the server's state when it
is delivered, its reply can be delayed or lost, and a restart forgets the
state and gives the server a new identity.
"""

from types import SimpleNamespace as NS

import pytest

from adapters.latest_request import LatestRequest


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

    def fail(self, error):
        self._error = error
        self._done = True


class Server:
    """A simulated MGG service holding one value.

    With `auto`, a request is applied and answered as it is sent; otherwise
    it waits in `pending` until the test delivers it."""

    def __init__(self, initial=False, auto=True):
        self.initial = initial
        self.state = initial
        self.ready = True
        self.incarnation = 1
        self.auto = auto
        self.refuse = None
        self.pending = []
        self.sent = []
        self.futures = []
        self.most_outstanding = 0

    # The client's side.
    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        future = Future()
        self.sent.append(request)
        self.pending.append((request, future, self.incarnation))
        self.futures.append(future)
        outstanding = sum(not f.done() for f in self.futures)
        self.most_outstanding = max(self.most_outstanding, outstanding)
        if self.auto:
            self.deliver()
        return future

    # The server's side.
    def deliver(self, reply=True):
        """Handle the oldest pending request; `reply=False` loses its reply."""
        request, future, incarnation = self.pending.pop(0)
        if self.refuse is not None:
            future.reply(False, self.refuse)
            return
        if incarnation == self.incarnation:
            self.state = request
        if reply:
            future.reply(True)

    def restart(self):
        self.incarnation += 1
        self.state = self.initial

    def key(self):
        return self.incarnation


def reconciler(server, logs=None, **kwargs):
    kwargs.setdefault("restart_key", server.key)
    return LatestRequest(
        "leave_fleet",
        server,
        lambda value: value,
        (logs if logs is not None else []).append,
        initial=server.initial,
        **kwargs,
    )


def test_a_value_is_sent_at_once_and_confirmed_by_a_successful_reply():
    server = Server()
    leave = reconciler(server)
    leave.set(True, 0.0)
    assert server.sent == [True] and server.state is True
    leave.tick(0.1)
    assert leave.is_confirmed(True) and server.sent == [True]
    leave.set(True, 0.2)
    leave.tick(0.3)
    assert server.sent == [True]


def test_calls_never_overlap_even_past_the_timeout_and_the_latest_value_wins():
    server = Server(auto=False)
    leave = reconciler(server, timeout_s=1.0)
    leave.set(True, 0.0)
    # The reply is late, past the timeout, while the wanted value flips.
    for now, value in ((0.5, False), (1.5, True), (3.0, False), (4.5, False)):
        leave.set(value, now)
        leave.tick(now)
    assert len(server.sent) == 1
    server.deliver()  # the late reply to True
    leave.tick(5.0)
    assert server.sent == [True, False]  # only the latest wanted value
    server.deliver()
    leave.tick(5.1)
    assert server.state is False and leave.is_confirmed(False)
    assert server.most_outstanding == 1


def test_a_lost_reply_to_false_then_true_wanted_sends_true_again():
    """Review I2: True was confirmed; False reached MGG but its reply was
    lost; landing wants True again. The unanswered False may have been
    applied, so True must be sent, not taken as still confirmed."""
    server = Server(auto=False)
    leave = reconciler(server, timeout_s=5.0, dead_after_s=30.0)
    leave.set(True, 0.0)
    server.deliver()
    leave.tick(0.1)
    leave.set(False, 1.0)
    server.deliver(reply=False)  # applied, answer lost
    assert server.state is False
    leave.set(True, 2.0)
    for now in (5.0, 10.0, 20.0, 30.0):
        leave.tick(now)
        assert len(server.sent) == 2  # never a second call in flight
    leave.tick(31.1)  # no reply for 30 s: the call is dead
    assert server.sent == [True, False, True]
    server.deliver()
    leave.tick(31.2)
    assert server.state is True and leave.is_confirmed(True)


def test_delayed_opposite_transitions_end_in_the_latest_wanted_state():
    server = Server(auto=False)
    leave = reconciler(server, timeout_s=1.0)
    wanted = [True, False, True, False, False, True, False]
    now = 0.0
    for value in wanted:
        leave.set(value, now)
        now += 1.7  # each reply later than the timeout
        leave.tick(now)
        if server.pending:
            server.deliver()
        leave.tick(now + 0.1)
    while server.pending or not leave.is_confirmed(wanted[-1]):
        now += 0.5
        leave.tick(now)
        if server.pending:
            server.deliver()
    assert server.state is wanted[-1]
    assert server.most_outstanding == 1


def test_a_restart_with_an_old_reply_outstanding_gets_the_value_again():
    """Review I3: the old planner's late 'success' must not confirm the value
    for the restarted one, which has forgotten it."""
    for reply_while_down in (True, False):
        server = Server(auto=False)
        leave = reconciler(server)
        leave.set(True, 0.0)
        server.ready = False
        leave.tick(0.2)
        server.restart()
        if reply_while_down:
            server.deliver()  # the old planner's reply
            leave.tick(0.4)
        server.ready = True
        leave.tick(0.6)
        if not reply_while_down:
            server.deliver()
            leave.tick(0.8)
        assert server.sent == [True, True], reply_while_down
        server.deliver()
        leave.tick(1.0)
        assert server.state is True and leave.is_confirmed(True)


def test_an_old_request_that_never_answers_is_given_up_after_a_restart():
    server = Server(auto=False)
    leave = reconciler(server, timeout_s=2.0, dead_after_s=30.0)
    leave.set(True, 0.0)
    server.restart()
    leave.tick(7.9)  # restarted, but not yet 4 timeouts
    assert len(server.sent) == 1
    leave.tick(8.1)
    assert len(server.sent) == 2
    server.pending.pop(0)  # the old planner's request is gone with it
    server.deliver()
    leave.tick(8.2)
    assert server.state is True


def test_a_restart_between_polls_is_reconciled():
    server = Server()
    leave = reconciler(server)
    leave.set(True, 0.0)
    leave.tick(0.1)
    server.restart()  # never seen unavailable
    assert server.state is False
    leave.tick(0.3)
    assert server.state is True and server.sent == [True, True]


def test_a_restarted_planner_is_not_told_what_it_starts_with():
    """After a restart the planner holds its initial value: a value equal to
    it is not sent again (a cleared target stays cleared)."""
    server = Server()
    leave = reconciler(server)
    leave.set(True, 0.0)
    leave.set(False, 0.1)
    server.restart()
    leave.tick(0.3)
    assert server.sent == [True, False]


def test_the_first_planner_seen_is_told_even_its_initial_value():
    """Whatever an earlier adapter left in a planner that kept running is
    unknown: the first value is sent, even the planner's initial one."""
    server = Server()
    server.state = True  # left behind by a previous adapter
    leave = reconciler(server)
    leave.set(False, 0.0)
    assert server.sent == [False] and server.state is False


def test_a_brief_unavailability_of_the_same_planner_is_not_a_restart():
    server = Server()
    leave = reconciler(server)
    leave.set(True, 0.0)
    leave.tick(0.1)
    server.ready = False
    leave.tick(0.3)
    server.ready = True
    leave.tick(0.5)
    assert server.sent == [True] and leave.is_confirmed(True)


def test_without_an_identity_every_return_of_the_service_is_a_restart():
    server = Server()
    leave = reconciler(server, restart_key=None)
    leave.set(True, 0.0)
    leave.tick(0.1)
    server.ready = False
    leave.tick(0.3)
    server.restart()
    server.ready = True
    leave.tick(0.5)
    assert server.sent == [True, True] and server.state is True


def test_a_refused_call_is_logged_once_and_retried_with_a_bounded_backoff():
    server = Server()
    server.refuse = "fleet assignment is off"
    logs = []
    leave = reconciler(server, logs, backoff_s=(0.5, 2.0))
    leave.set(True, 0.0)
    now = 0.0
    sent_at = [now]
    for _ in range(5):
        leave.tick(now)
        while len(server.sent) == len(sent_at):
            now = round(now + 0.1, 6)
            leave.tick(now)
        sent_at.append(now)
    gaps = [round(b - a, 6) for a, b in zip(sent_at, sent_at[1:])]
    assert gaps == [0.5, 1.0, 2.0, 2.0, 2.0]
    assert len(logs) == 1 and "fleet assignment is off" in logs[0]
    server.refuse = None
    while not leave.is_confirmed(True):
        now += 0.5
        leave.tick(now)
    assert server.state is True and "succeeded" in logs[-1]


def test_a_call_that_raises_is_retried_and_counts_as_uncertain():
    server = Server(auto=False)
    logs = []
    leave = reconciler(server, logs, backoff_s=(0.5, 8.0))
    leave.set(True, 0.0)
    server.pending.pop(0)[1].fail(RuntimeError("planner restarted"))
    leave.tick(0.1)
    leave.tick(0.7)
    assert len(server.sent) == 2
    assert any("planner restarted" in line for line in logs)
    assert not leave.is_confirmed(True)


def test_a_reply_late_past_the_timeout_is_logged_and_waited_for():
    server = Server(auto=False)
    logs = []
    leave = reconciler(server, logs, timeout_s=1.0)
    leave.set(True, 0.0)
    leave.tick(1.5)
    assert any("no reply" in line for line in logs)
    assert not leave.is_confirmed(True)
    server.deliver()
    leave.tick(1.6)
    assert leave.is_confirmed(True) and len(server.sent) == 1


def test_nothing_is_sent_to_a_service_that_is_not_there():
    server = Server()
    server.ready = False
    leave = reconciler(server)
    leave.set(True, 0.0)
    leave.tick(5.0)
    assert server.sent == []
    server.ready = True
    leave.tick(5.2)
    assert server.sent == [True]


@pytest.mark.parametrize("backoff", [(0.0, 1.0), (2.0, 1.0)])
def test_the_backoff_must_be_positive_and_bounded_above_its_start(backoff):
    with pytest.raises(ValueError):
        reconciler(Server(), backoff_s=backoff)


def test_the_planner_is_known_by_the_endpoints_of_a_topic_it_publishes():
    from adapters.latest_request import publisher_identity

    node = NS(
        get_publishers_info_by_topic=lambda topic: {
            "/r/mgg/tour": [NS(endpoint_gid=[3, 4]), NS(endpoint_gid=[1, 2])],
        }.get(topic, [])
    )
    assert publisher_identity(node, "/r/mgg/tour")() == ((1, 2), (3, 4))
    assert publisher_identity(node, "/r/mgg/other")() is None
