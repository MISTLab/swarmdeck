"""One MGG service driven to the latest value the adapter wants."""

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


class Client:
    def __init__(self, ready=True):
        self.ready = ready
        self.calls = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        future = Future()
        self.calls.append((request, future))
        return future

    def sent(self):
        return [request for request, _future in self.calls]

    def reply(self, success=True, message=""):
        self.calls[-1][1].reply(success, message)


def request(client, logs=None, **kwargs):
    return LatestRequest(
        "leave_fleet",
        client,
        lambda value: value,
        (logs if logs is not None else []).append,
        **kwargs,
    )


def test_a_value_is_sent_at_once_and_confirmed_by_a_successful_reply():
    client = Client()
    leave = request(client)
    leave.set(True, 0.0)
    assert client.sent() == [True]
    client.reply()
    leave.tick(0.1)
    assert leave.confirmed is True and client.sent() == [True]


def test_calls_never_overlap_and_the_latest_value_wins():
    client = Client()
    leave = request(client)
    leave.set(True, 0.0)
    leave.set(False, 0.05)
    leave.set(True, 0.06)
    leave.set(False, 0.07)
    leave.tick(0.1)
    assert client.sent() == [True]  # one call in flight
    client.reply()
    leave.tick(0.2)
    assert client.sent() == [True, False]  # the latest, not every step
    client.reply()
    leave.tick(0.3)
    assert leave.confirmed is False and len(client.calls) == 2


def test_a_value_already_confirmed_is_not_sent_again():
    client = Client()
    leave = request(client)
    leave.set(True, 0.0)
    client.reply()
    leave.tick(0.1)
    leave.set(True, 0.2)
    leave.tick(0.3)
    assert client.sent() == [True]


def test_a_refused_call_is_logged_and_retried_with_a_bounded_backoff():
    client = Client()
    logs = []
    leave = request(client, logs, backoff_s=(0.5, 2.0))
    leave.set(True, 0.0)
    now = 0.0
    sent_at = [now]
    for _ in range(5):
        client.reply(False, "fleet assignment is off")
        leave.tick(now)
        while len(client.calls) == len(sent_at):
            now = round(now + 0.1, 6)
            leave.tick(now)
        sent_at.append(now)
    gaps = [round(b - a, 6) for a, b in zip(sent_at, sent_at[1:])]
    assert gaps == [0.5, 1.0, 2.0, 2.0, 2.0]
    assert "fleet assignment is off" in logs[0]
    # A repeated failure is logged once, not every retry.
    assert len(logs) == 1
    client.reply()
    leave.tick(now + 0.1)
    assert leave.confirmed is True
    assert "succeeded" in logs[-1]


def test_a_call_that_raises_or_never_returns_is_retried():
    client = Client()
    logs = []
    leave = request(client, logs, timeout_s=3.0, backoff_s=(0.5, 8.0))
    leave.set(True, 0.0)
    leave.tick(2.9)
    assert len(client.calls) == 1
    leave.tick(3.1)  # no reply in 3 s: failed
    leave.tick(3.7)
    assert len(client.calls) == 2
    client.calls[-1][1].fail(RuntimeError("planner restarted"))
    leave.tick(3.8)
    leave.tick(4.9)
    assert len(client.calls) == 3
    assert any("no reply" in line for line in logs)
    assert any("planner restarted" in line for line in logs)


def test_nothing_is_sent_to_a_service_that_is_not_there_and_it_gets_the_value_when_it_comes():
    client = Client(ready=False)
    leave = request(client)
    leave.set(True, 0.0)
    leave.tick(5.0)
    assert client.calls == []
    client.ready = True
    leave.tick(5.2)
    assert client.sent() == [True]


def test_a_restarted_service_gets_the_confirmed_value_again():
    client = Client()
    leave = request(client)
    leave.tick(0.0)
    leave.set(True, 0.1)
    client.reply()
    leave.tick(0.2)
    client.ready = False  # MGG restarts: its fleet state is new
    leave.tick(1.0)
    client.ready = True
    leave.tick(1.2)
    assert client.sent() == [True, True]


def test_a_value_set_while_backing_off_waits_for_the_backoff():
    client = Client()
    leave = request(client, backoff_s=(1.0, 8.0))
    leave.set(True, 0.0)
    client.reply(False, "busy")
    leave.tick(0.1)
    leave.set(False, 0.2)
    assert len(client.calls) == 1
    leave.tick(1.2)
    assert client.sent() == [True, False]


@pytest.mark.parametrize("backoff", [(0.0, 1.0), (2.0, 1.0)])
def test_the_backoff_must_be_positive_and_bounded_above_its_start(backoff):
    with pytest.raises(ValueError):
        request(Client(), backoff_s=backoff)
