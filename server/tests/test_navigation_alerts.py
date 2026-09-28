import asyncio
from types import SimpleNamespace

import pytest

from adapters.goal_exploration import exploration_ended_reason, wedged_reason
from swarmdeck_server.api import state as app
from swarmdeck_server.api.navigation_alerts import explain_navigation_failure


def test_planner_reasons_become_actionable_explanations():
    assert "No known route" in explain_navigation_failure(
        "goal cannot be linked to the global graph; goal lattice: 812 vertices "
        "in 3 sweep(s), 640 reached from the goal, 0 bridge checks, none onto "
        "the robot's roadmap"
    )
    assert "not on mapped ground" in explain_navigation_failure(
        "no mapped ground under the goal"
    )
    assert "blocked or stuck" in explain_navigation_failure(
        "Failed to make progress; error_code=105"
    )
    assert explain_navigation_failure(
        "current pose cannot be linked to the global graph"
    ) == (
        "The planner can't connect the robot's position to its route map: it "
        "may be wedged, tilted, or right against an obstacle. Drive it a short "
        "way into open space, then retry."
    )
    assert "can't connect the robot's position" in explain_navigation_failure(
        "the local lattice holds no admissible cell"
    )
    assert explain_navigation_failure("the global graph is empty") == (
        "The planner has no route map yet. Let the robot explore a little, "
        "then retry."
    )
    assert "see the planner's reason" in explain_navigation_failure("odd new reason")
    assert "without a reported reason" in explain_navigation_failure(None)


@pytest.mark.parametrize(
    "reason",
    [
        "tilt 27° past the 25° limit (roll -27°, pitch 5°); replanning; "
        "tilt retreat aborted: no progress along its track for 3 s",
        "tilt 31° exceeds the 30° terminal limit during the tilt retreat",
    ],
)
def test_a_failed_tilt_retreat_says_the_robot_is_stopped_tipped(reason):
    assert explain_navigation_failure(reason) == (
        "The robot tipped past its tilt limit and could not back out along "
        "its own track, so it is stopped where it tipped. Check it on camera "
        "before driving it clear."
    )


@pytest.mark.parametrize("status", ["complete", "locally_exhausted"])
def test_exploring_toward_the_goal_running_out_says_it_may_be_unreachable(status):
    assert explain_navigation_failure(
        exploration_ended_reason(status, "no frontier left")
    ) == (
        "Explored toward the goal until there was nothing left to explore, "
        "without finding a route to it. It may be unreachable for this robot."
    )


def test_exploring_toward_the_goal_blocked_says_the_robot_may_be_wedged():
    assert explain_navigation_failure(
        exploration_ended_reason("blocked", "controller recovery exhausted")
    ) == (
        "Exploring toward the goal got stuck: the robot may be wedged or "
        "blocked. Drive it a short way into open space, then retry."
    )


def test_a_wedged_robot_on_an_empty_graph_is_told_to_drive_out():
    assert "Drive it a short way into open space" in explain_navigation_failure(
        wedged_reason("the global graph is empty")
    )
    assert explain_navigation_failure(
        wedged_reason("current pose cannot be linked to the global graph")
    ) == explain_navigation_failure("current pose cannot be linked")


def test_one_alert_per_failure_retired_when_the_robot_moves_on(monkeypatch):
    sent = []

    async def publish(message):
        sent.append(message)

    monkeypatch.setattr(app, "broadcast", publish)
    monkeypatch.setattr(app, "_alerts", {})
    monkeypatch.setattr(app, "_nav_failure_alerts", {})
    monkeypatch.setattr(app, "_alert_suppress_until", {})
    robot = SimpleNamespace(
        robot_id="robot_0", nav_status="failed", nav_failure_reason=None
    )

    async def scenario():
        await app.sync_navigation_alert(robot)
        (first,) = app._alerts.values()
        assert first["kind"] == "nav_failure" and first["detail"] is None
        # The planner's reason arrives with the next state message.
        robot.nav_failure_reason = "no mapped ground under the goal"
        await app.sync_navigation_alert(robot)
        (updated,) = app._alerts.values()
        assert updated["id"] == first["id"]
        assert updated["detail"] == "no mapped ground under the goal"
        assert "not on mapped ground" in updated["message"]
        # Repeated state messages do not re-raise it.
        count = len(sent)
        await app.sync_navigation_alert(robot)
        assert len(sent) == count
        # A new goal retires it; the next failure is a new alert.
        robot.nav_status, robot.nav_failure_reason = "active", None
        await app.sync_navigation_alert(robot)
        assert app._alerts == {}
        robot.nav_status = "failed"
        robot.nav_failure_reason = "controller recovery timed out"
        await app.sync_navigation_alert(robot)
        (second,) = app._alerts.values()
        assert second["id"] != first["id"]

    asyncio.run(scenario())
