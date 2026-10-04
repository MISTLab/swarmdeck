"""The exploration architecture switch (contract C3).

Every SwarmDeck consumer resolves the same top-level config key here, so a
deployment cannot run one component on ``v2`` and another on ``legacy``.
"""

from collections.abc import Mapping

ARCHITECTURES = ("legacy", "v2")
DEFAULT_ARCHITECTURE = "legacy"


def exploration_architecture(*configs) -> str:
    """``"legacy"`` or ``"v2"`` from the ``exploration_architecture`` key of
    every config mapping given.

    ``None`` configs and ``None`` values say nothing; with nothing said the
    result is ``"legacy"``. An unknown value, a non-mapping config, or two
    configs naming different architectures raise ``ValueError``.
    """
    chosen = None
    for config in configs:
        if config is None:
            continue
        if not isinstance(config, Mapping):
            raise ValueError("exploration_architecture config must be a mapping")
        value = config.get("exploration_architecture")
        if value is None:
            continue
        if not isinstance(value, str) or value not in ARCHITECTURES:
            raise ValueError(
                f"exploration_architecture must be one of {ARCHITECTURES}, "
                f"not {value!r}"
            )
        if chosen is not None and value != chosen:
            raise ValueError(
                f"exploration_architecture conflict: {chosen!r} and {value!r}"
            )
        chosen = value
    return chosen or DEFAULT_ARCHITECTURE
