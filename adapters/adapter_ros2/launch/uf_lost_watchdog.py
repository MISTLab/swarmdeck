#!/usr/bin/env python3
"""Watchdog that resets UltraFusion if it stays wedged in tracking=Lost.

Subscribes to ``/ultrafusion/diagnostics``. If ``tracking`` remains ``Lost``
continuously for more than ``--lost-timeout-s`` (default 6 s), asynchronously
calls ``/ultrafusion/reset`` (``std_srvs/srv/Trigger``) with a cooldown so a
transient VectorNav USB serial hiccup never leaves the robot permanently
offline.
"""

from __future__ import annotations

import argparse
import sys
import time

from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class UfLostWatchdog(Node):
    def __init__(
        self,
        lost_timeout_s: float,
        cooldown_s: float,
        uninit_timeout_s: float = 20.0,
        clock_step_s: float = 10.0,
    ) -> None:
        super().__init__("uf_lost_watchdog")
        self.lost_timeout_s = lost_timeout_s
        self.cooldown_s = cooldown_s
        self.uninit_timeout_s = uninit_timeout_s
        self.clock_step_s = clock_step_s
        self._lost_since: float | None = None
        self._uninit_since: float | None = None
        self._last_reset_at = 0.0
        self._pending = None
        self._wall_minus_mono = time.time() - time.monotonic()
        self._reset_client = self.create_client(Trigger, "/ultrafusion/reset")
        self.create_subscription(
            DiagnosticArray, "/ultrafusion/diagnostics", self._on_diag, 10
        )
        self.create_timer(1.0, self._check_clock_step)
        self.get_logger().info(
            f"uf_lost_watchdog active (lost_timeout={lost_timeout_s:.1f}s, "
            f"uninit_timeout={uninit_timeout_s:.1f}s, cooldown={cooldown_s:.1f}s)"
        )

    def _trigger_reset(self, reason: str) -> bool:
        now = time.monotonic()
        if now - self._last_reset_at < self.cooldown_s:
            return False
        if self._pending is not None and not self._pending.done():
            return False
        if not self._reset_client.service_is_ready():
            return False
        self.get_logger().warn(f"{reason}; calling /ultrafusion/reset")
        self._last_reset_at = now
        self._pending = self._reset_client.call_async(Trigger.Request())
        self._pending.add_done_callback(self._on_reset_done)
        return True

    def _check_clock_step(self) -> None:
        cur = time.time() - time.monotonic()
        delta = cur - self._wall_minus_mono
        if abs(delta) > self.clock_step_s:
            self._wall_minus_mono = cur
            self._trigger_reset(
                f"System clock stepped by {delta:+.1f}s (NTP sync)"
            )

    def _on_diag(self, msg: DiagnosticArray) -> None:
        tracking = None
        detail = ""
        for status in msg.status:
            for kv in status.values:
                if kv.key == "tracking":
                    tracking = kv.value
                    detail = status.message
                    break
            if tracking is not None:
                break
        if tracking is None:
            return
        now = time.monotonic()
        if tracking == "Uninitialized":
            if self._uninit_since is None:
                self._uninit_since = now
            elif now - self._uninit_since >= self.uninit_timeout_s:
                if self._trigger_reset(
                    f"UltraFusion stuck in Uninitialized for {now - self._uninit_since:.1f}s"
                ):
                    self._uninit_since = now
        else:
            self._uninit_since = None

        if tracking != "Lost":
            if self._lost_since is not None:
                self.get_logger().info(f"UltraFusion recovered (tracking={tracking})")
            self._lost_since = None
            return
        if self._lost_since is None:
            self._lost_since = now
            self.get_logger().warn(f"UltraFusion entered Lost: {detail}")
            return
        if now - self._lost_since < self.lost_timeout_s:
            return
        self._trigger_reset(
            f"UltraFusion stuck in Lost for {now - self._lost_since:.1f}s"
        )

    def _on_reset_done(self, future) -> None:
        try:
            res = future.result()
            self.get_logger().info(
                f"/ultrafusion/reset returned success={res.success} msg={res.message!r}"
            )
        except Exception as exc:
            self.get_logger().error(f"/ultrafusion/reset call failed: {exc}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lost-timeout-s", type=float, default=6.0)
    parser.add_argument("--cooldown-s", type=float, default=15.0)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = UfLostWatchdog(
        lost_timeout_s=args.lost_timeout_s, cooldown_s=args.cooldown_s
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
