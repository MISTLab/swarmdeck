"""Unit tests for the robot-side disconnect/reconnect exploration state machine."""

from __future__ import annotations

import pytest

from adapters.comms_recovery import (
    CommsRecoveryMachine,
    HoldForLink,
    HoldForTransfer,
    NavigateToPose,
    ResumeExplore,
    ReturnHome,
    STATE_DISCONNECTED_EXPLORING,
    STATE_IDLE,
    STATE_IDLE_WAITING_FOR_LINK,
    STATE_RETURNING_HOME,
    STATE_RETURNING_TO_LAST_LINK,
    STATE_TRANSFERRING_DATA,
    STATE_WAITING_FOR_LINK,
)


def _pose(x: float, y: float, z: float = 0.0) -> dict:
    return {"x": x, "y": y, "z": z, "yaw": 0.0, "frame_id": "robot_0/odom"}


def test_full_disconnect_wait_home_reconnect_transfer_resume():
    m = CommsRecoveryMachine(
        disconnect_explore_s=10.0,
        reconnect_wait_s=8.0,
        min_transfer_s=1.0,
        max_transfer_s=15.0,
    )
    # Record last connected pose while exploring.
    assert (
        m.tick(
            0.0,
            connected=True,
            exploring=True,
            pose=_pose(10.0, 2.0),
            nav_status="active",
            data_synced=True,
        )
        == []
    )
    assert m.state == STATE_IDLE
    assert m.last_connected_pose["x"] == 10.0

    # Disconnect at t=1.0 -> keep exploring for 10s.
    assert (
        m.tick(
            1.0,
            connected=False,
            exploring=True,
            pose=_pose(15.0, 2.0),
            nav_status="active",
            data_synced=False,
        )
        == []
    )
    assert m.state == STATE_DISCONNECTED_EXPLORING

    # Still disconnected at t=10.5 -> still exploring.
    assert (
        m.tick(
            10.5,
            connected=False,
            exploring=True,
            pose=_pose(25.0, 2.0),
            nav_status="active",
            data_synced=False,
        )
        == []
    )
    assert m.state == STATE_DISCONNECTED_EXPLORING

    # At t=11.0 (10s elapsed) -> navigate back to last connected pose.
    actions = m.tick(
        11.0,
        connected=False,
        exploring=True,
        pose=_pose(26.0, 2.0),
        nav_status="active",
        data_synced=False,
    )
    assert actions == [NavigateToPose(_pose(10.0, 2.0))]
    assert m.state == STATE_RETURNING_TO_LAST_LINK

    # Arrives at last connected pose at t=20.0 -> wait 8s for link.
    actions = m.tick(
        20.0,
        connected=False,
        exploring=False,
        pose=_pose(10.5, 2.0),
        nav_status="succeeded",
        data_synced=False,
    )
    assert actions == [HoldForLink()]
    assert m.state == STATE_WAITING_FOR_LINK

    # Still disconnected at t=27.9 -> keep waiting.
    assert (
        m.tick(
            27.9,
            connected=False,
            exploring=False,
            pose=_pose(10.5, 2.0),
            nav_status="idle",
            data_synced=False,
        )
        == []
    )
    assert m.state == STATE_WAITING_FOR_LINK

    # At t=28.0 -> start returning home.
    actions = m.tick(
        28.0,
        connected=False,
        exploring=False,
        pose=_pose(10.5, 2.0),
        nav_status="idle",
        data_synced=False,
    )
    assert actions == [ReturnHome()]
    assert m.state == STATE_RETURNING_HOME

    # Mid-way home at t=33.0, regains connection! -> hold for data transfer.
    actions = m.tick(
        33.0,
        connected=True,
        exploring=False,
        pose=_pose(4.0, 1.0),
        nav_status="active",
        data_synced=False,
    )
    assert actions == [HoldForTransfer()]
    assert m.state == STATE_TRANSFERRING_DATA

    # At t=34.5 data not yet synced -> keep holding.
    assert (
        m.tick(
            34.5,
            connected=True,
            exploring=False,
            pose=_pose(4.0, 1.0),
            nav_status="idle",
            data_synced=False,
        )
        == []
    )
    assert m.state == STATE_TRANSFERRING_DATA

    # At t=35.0 data synced -> resume exploring and return to IDLE.
    actions = m.tick(
        35.0,
        connected=True,
        exploring=False,
        pose=_pose(4.0, 1.0),
        nav_status="idle",
        data_synced=True,
    )
    assert actions == [ResumeExplore()]
    assert m.state == STATE_IDLE
    assert m.last_connected_pose["x"] == 4.0


def test_early_reconnect_during_explore_return_and_wait():
    # 1) Reconnect during DISCONNECTED_EXPLORING with data already synced -> stays exploring.
    m = CommsRecoveryMachine(disconnect_explore_s=10.0, reconnect_wait_s=5.0)
    m.tick(
        0.0,
        connected=True,
        exploring=True,
        pose=_pose(1.0, 0.0),
        nav_status="active",
        data_synced=True,
    )
    m.tick(
        1.0,
        connected=False,
        exploring=True,
        pose=_pose(5.0, 0.0),
        nav_status="active",
        data_synced=True,
    )
    assert m.state == STATE_DISCONNECTED_EXPLORING
    assert (
        m.tick(
            3.0,
            connected=True,
            exploring=True,
            pose=_pose(6.0, 0.0),
            nav_status="active",
            data_synced=True,
        )
        == []
    )
    assert m.state == STATE_IDLE

    # 2) Reconnect during RETURNING_TO_LAST_LINK -> transfer then resume.
    m.tick(
        4.0,
        connected=False,
        exploring=True,
        pose=_pose(12.0, 0.0),
        nav_status="active",
        data_synced=False,
    )
    assert m.tick(
        14.0,
        connected=False,
        exploring=True,
        pose=_pose(20.0, 0.0),
        nav_status="active",
        data_synced=False,
    ) == [NavigateToPose(_pose(6.0, 0.0))]
    assert m.tick(
        16.0,
        connected=True,
        exploring=False,
        pose=_pose(14.0, 0.0),
        nav_status="active",
        data_synced=False,
    ) == [HoldForTransfer()]
    assert m.state == STATE_TRANSFERRING_DATA

    # 3) Reconnect during WAITING_FOR_LINK -> transfer then resume.
    m2 = CommsRecoveryMachine(
        disconnect_explore_s=0.0, reconnect_wait_s=10.0, min_transfer_s=0.5
    )
    m2.tick(
        0.0,
        connected=True,
        exploring=True,
        pose=_pose(2.0, 0.0),
        nav_status="active",
        data_synced=True,
    )
    assert m2.tick(
        1.0,
        connected=False,
        exploring=True,
        pose=_pose(10.0, 0.0),
        nav_status="active",
        data_synced=False,
    ) == [NavigateToPose(_pose(2.0, 0.0))]
    assert m2.tick(
        5.0,
        connected=False,
        exploring=False,
        pose=_pose(2.1, 0.0),
        nav_status="active",
        data_synced=False,
    ) == [HoldForLink()]
    assert m2.state == STATE_WAITING_FOR_LINK
    assert m2.tick(
        7.0,
        connected=True,
        exploring=False,
        pose=_pose(2.1, 0.0),
        nav_status="idle",
        data_synced=True,
    ) == [HoldForTransfer()]
    assert m2.tick(
        7.6,
        connected=True,
        exploring=False,
        pose=_pose(2.1, 0.0),
        nav_status="idle",
        data_synced=True,
    ) == [ResumeExplore()]
    assert m2.state == STATE_IDLE


def test_drop_during_transfer_falls_back_to_waiting_for_link():
    m = CommsRecoveryMachine(
        disconnect_explore_s=0.0, reconnect_wait_s=5.0, min_transfer_s=2.0
    )
    m.tick(
        0.0,
        connected=True,
        exploring=True,
        pose=_pose(0.0, 0.0),
        nav_status="active",
        data_synced=True,
    )
    m.tick(
        1.0,
        connected=False,
        exploring=True,
        pose=_pose(8.0, 0.0),
        nav_status="active",
        data_synced=False,
    )
    m.tick(
        2.0,
        connected=True,
        exploring=False,
        pose=_pose(4.0, 0.0),
        nav_status="active",
        data_synced=False,
    )
    assert m.state == STATE_TRANSFERRING_DATA
    assert m.tick(
        2.5,
        connected=False,
        exploring=False,
        pose=_pose(4.0, 0.0),
        nav_status="idle",
        data_synced=False,
    ) == [HoldForLink()]
    assert m.state == STATE_WAITING_FOR_LINK


def test_navigation_failure_to_last_link_retries_once_then_waits():
    m = CommsRecoveryMachine(
        disconnect_explore_s=0.0,
        reconnect_wait_s=5.0,
        last_link_retry_backoff_s=2.0,
    )
    m.tick(
        0.0,
        connected=True,
        exploring=True,
        pose=_pose(0.0, 0.0),
        nav_status="active",
        data_synced=True,
    )
    assert m.tick(
        1.0,
        connected=False,
        exploring=True,
        pose=_pose(15.0, 0.0),
        nav_status="active",
        data_synced=False,
    ) == [NavigateToPose(_pose(0.0, 0.0))]
    # First failure schedules retry after 2s.
    assert (
        m.tick(
            2.0,
            connected=False,
            exploring=False,
            pose=_pose(15.0, 0.0),
            nav_status="failed",
            data_synced=False,
        )
        == []
    )
    assert m.tick(
        4.0,
        connected=False,
        exploring=False,
        pose=_pose(15.0, 0.0),
        nav_status="failed",
        data_synced=False,
    ) == [NavigateToPose(_pose(0.0, 0.0))]
    # Second failure advances to WAITING_FOR_LINK instead of deadlocking.
    assert m.tick(
        5.0,
        connected=False,
        exploring=False,
        pose=_pose(15.0, 0.0),
        nav_status="failed",
        data_synced=False,
    ) == [HoldForLink()]
    assert m.state == STATE_WAITING_FOR_LINK


def test_perfect_comms_debug_toggle_resumes_immediately():
    m = CommsRecoveryMachine(disconnect_explore_s=0.0, reconnect_wait_s=10.0)
    m.tick(
        0.0,
        connected=True,
        exploring=True,
        pose=_pose(0.0, 0.0),
        nav_status="active",
        data_synced=True,
    )
    m.tick(
        1.0,
        connected=False,
        exploring=True,
        pose=_pose(12.0, 0.0),
        nav_status="active",
        data_synced=False,
    )
    assert m.state == STATE_RETURNING_TO_LAST_LINK

    actions = m.configure(perfect_comms=True)
    assert actions == [ResumeExplore()]
    assert m.state == STATE_IDLE

    # While perfect_comms is True, disconnects do nothing.
    assert (
        m.tick(
            2.0,
            connected=False,
            exploring=True,
            pose=_pose(20.0, 0.0),
            nav_status="active",
            data_synced=False,
        )
        == []
    )
    assert m.state == STATE_IDLE


def test_operator_command_and_drone_can_act_yield_immediately():
    m = CommsRecoveryMachine(disconnect_explore_s=5.0, reconnect_wait_s=5.0)
    m.tick(
        0.0,
        connected=True,
        exploring=True,
        pose=_pose(0.0, 0.0),
        nav_status="active",
        data_synced=True,
    )
    m.tick(
        1.0,
        connected=False,
        exploring=True,
        pose=_pose(5.0, 0.0),
        nav_status="active",
        data_synced=False,
    )
    assert m.state == STATE_DISCONNECTED_EXPLORING

    m.cancel_for_operator()
    assert m.state == STATE_IDLE
    assert m.last_connected_pose is not None

    # Re-enter recovery, then drone enters battery-low landing (can_act=False).
    m.tick(
        2.0,
        connected=False,
        exploring=True,
        pose=_pose(6.0, 0.0),
        nav_status="active",
        data_synced=False,
    )
    assert m.state == STATE_DISCONNECTED_EXPLORING
    assert (
        m.tick(
            3.0,
            connected=False,
            exploring=False,
            pose=_pose(6.0, 0.0),
            nav_status="active",
            data_synced=False,
            can_act=False,
        )
        == []
    )
    assert m.state == STATE_IDLE


def test_dynamic_reconfiguration_of_timers_while_active():
    m = CommsRecoveryMachine(disconnect_explore_s=30.0, reconnect_wait_s=20.0)
    m.tick(
        0.0,
        connected=True,
        exploring=True,
        pose=_pose(0.0, 0.0),
        nav_status="active",
        data_synced=True,
    )
    m.tick(
        10.0,
        connected=False,
        exploring=True,
        pose=_pose(5.0, 0.0),
        nav_status="active",
        data_synced=False,
    )
    assert m.state == STATE_DISCONNECTED_EXPLORING

    # Operator shortens disconnect_explore_s to 5s -> deadline is now 15.0!
    assert m.configure(disconnect_explore_s=5.0) == []
    actions = m.tick(
        16.0,
        connected=False,
        exploring=True,
        pose=_pose(8.0, 0.0),
        nav_status="active",
        data_synced=False,
    )
    assert actions == [NavigateToPose(_pose(0.0, 0.0))]
    assert m.state == STATE_RETURNING_TO_LAST_LINK


def test_idle_disconnected_waits_returns_home_and_stays_idle_on_reconnect():
    m = CommsRecoveryMachine(
        disconnect_explore_s=30.0,
        reconnect_wait_s=10.0,
        min_transfer_s=1.0,
    )
    m.tick(
        0.0,
        connected=True,
        exploring=False,
        pose=_pose(20.0, 0.0),
        nav_status="idle",
        data_synced=True,
        is_idle=True,
    )
    # Disconnected while idle -> waits reconnect_wait_s without moving.
    assert (
        m.tick(
            5.0,
            connected=False,
            exploring=False,
            pose=_pose(20.0, 0.0),
            nav_status="idle",
            data_synced=False,
            is_idle=True,
        )
        == []
    )
    assert m.state == STATE_IDLE_WAITING_FOR_LINK

    # Still waiting at t=14.9.
    assert (
        m.tick(
            14.9,
            connected=False,
            exploring=False,
            pose=_pose(20.0, 0.0),
            nav_status="idle",
            data_synced=False,
            is_idle=True,
        )
        == []
    )
    assert m.state == STATE_IDLE_WAITING_FOR_LINK

    # At t=15.0 -> heads home until reconnected.
    actions = m.tick(
        15.0,
        connected=False,
        exploring=False,
        pose=_pose(20.0, 0.0),
        nav_status="idle",
        data_synced=False,
        is_idle=True,
    )
    assert actions == [ReturnHome()]
    assert m.state == STATE_RETURNING_HOME

    # Mid-way home at t=22.0, regains connection -> stops return-home to transfer.
    actions = m.tick(
        22.0,
        connected=True,
        exploring=False,
        pose=_pose(8.0, 0.0),
        nav_status="active",
        data_synced=False,
        is_idle=False,
    )
    assert actions == [HoldForTransfer()]
    assert m.state == STATE_TRANSFERRING_DATA

    # Once synced, transitions back to IDLE without emitting ResumeExplore!
    actions = m.tick(
        23.5,
        connected=True,
        exploring=False,
        pose=_pose(8.0, 0.0),
        nav_status="idle",
        data_synced=True,
        is_idle=True,
    )
    assert actions == []
    assert m.state == STATE_IDLE


def test_navigate_finishing_while_disconnected_then_waits_and_returns_home():
    m = CommsRecoveryMachine(reconnect_wait_s=5.0)
    # Disconnected while actively navigating an operator goal (is_idle=False) -> no recovery yet.
    assert (
        m.tick(
            1.0,
            connected=False,
            exploring=False,
            pose=_pose(30.0, 0.0),
            nav_status="active",
            data_synced=False,
            is_idle=False,
        )
        == []
    )
    assert m.state == STATE_IDLE

    # Goal finishes -> now idle while disconnected -> waits 5s then returns home.
    assert (
        m.tick(
            10.0,
            connected=False,
            exploring=False,
            pose=_pose(35.0, 0.0),
            nav_status="succeeded",
            data_synced=False,
            is_idle=True,
        )
        == []
    )
    assert m.state == STATE_IDLE_WAITING_FOR_LINK
    assert m.tick(
        15.0,
        connected=False,
        exploring=False,
        pose=_pose(35.0, 0.0),
        nav_status="succeeded",
        data_synced=False,
        is_idle=True,
    ) == [ReturnHome()]
    assert m.state == STATE_RETURNING_HOME


def test_idle_perfect_comms_cancels_return_home_without_exploring():
    m = CommsRecoveryMachine(reconnect_wait_s=0.0)
    assert m.tick(
        1.0,
        connected=False,
        exploring=False,
        pose=_pose(30.0, 0.0),
        nav_status="idle",
        data_synced=False,
        is_idle=True,
    ) == [ReturnHome()]
    assert m.state == STATE_RETURNING_HOME

    # Flipping perfect_comms stops the return-home without starting exploration.
    assert m.configure(perfect_comms=True) == [HoldForLink()]
    assert m.state == STATE_IDLE


def test_idle_reconnect_during_wait_returns_to_idle():
    m = CommsRecoveryMachine(reconnect_wait_s=10.0)
    m.tick(
        1.0,
        connected=False,
        exploring=False,
        pose=_pose(10.0, 0.0),
        nav_status="idle",
        data_synced=True,
        is_idle=True,
    )
    assert m.state == STATE_IDLE_WAITING_FOR_LINK
    assert (
        m.tick(
            3.0,
            connected=True,
            exploring=False,
            pose=_pose(10.0, 0.0),
            nav_status="idle",
            data_synced=True,
            is_idle=True,
        )
        == []
    )
    assert m.state == STATE_IDLE
