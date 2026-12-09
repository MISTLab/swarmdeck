"""Authority-fenced home connectivity, independent of navigation execution."""

import json


class HomeConnectivity:
    def __init__(self, authority):
        self.authority = authority
        self.message = None
        self.loss = None
        self.context = None

    def receive(self, message):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict) or value.get("status") not in (
                "pending",
                "available",
                "lost",
            ):
                return
            self.message = value
        except (ValueError, TypeError, AttributeError):
            return

    def status(self):
        current = self.authority.current()
        if current is None:
            return dict(self.loss, pending_verification=True) if self.loss else None
        context = (f"deployment:{current['mission_id']}", current["map_epoch"])
        if context != self.context:
            self.context, self.loss = context, None
        value = self.message or {}
        matches = (
            (value.get("deployment_frame"), value.get("map_epoch")) == context
            and value.get("component_id") == current.get("component_id")
            and value.get("mapping_graph_revision")
            == current.get("mapping_graph_revision")
            and value.get("geometry_revision") == current.get("geometry_revision")
            and "geometry_revision" in current
            and "mapping_graph_revision" in current
            and value.get("solution_order") == current.get("solution_order")
            and value.get("solution_origin") == current.get("solution_origin")
            and "solution_order" in current
            and "solution_origin" in current
        )
        if matches and value.get("status") == "available":
            self.loss = None
            return {"status": "available", "pending_verification": False}
        if (
            matches
            and value.get("status") == "lost"
            and value.get("reason")
            in ("odometry_gap", "restarted_away_from_home", "home_anchor_unavailable")
        ):
            self.loss = {
                "status": "lost",
                "reason": value["reason"],
                "pending_verification": False,
            }
            return dict(self.loss)
        # Pending or a corrected solution is not proof of restored home.
        return dict(self.loss, pending_verification=True) if self.loss else None
