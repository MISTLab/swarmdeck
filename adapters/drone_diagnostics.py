"""Bounded on-refusal evidence, transported via INFO logs, never state polls."""

WALL_REFUSAL_PREFIX = "SWARMDECK_WALL_REFUSAL "
# Leave headroom below Docker's 16 KiB log chunks, including logger metadata.
WALL_REFUSAL_EVENT_BYTES = 15 * 1024 - 1
WALL_REFUSAL_RUN_BYTES = 4 * 1024 * 1024
WALL_REFUSAL_PERIOD_S = 5.0
