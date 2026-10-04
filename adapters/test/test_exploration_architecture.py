"""The C3 architecture switch: one resolver for every SwarmDeck consumer."""

import pytest

from adapters.exploration_architecture import exploration_architecture


def test_default_is_legacy():
    assert exploration_architecture() == "legacy"
    assert exploration_architecture({}) == "legacy"
    assert exploration_architecture({"exploration_architecture": None}) == "legacy"
    assert exploration_architecture(None, {"fleet": {}}) == "legacy"


@pytest.mark.parametrize("value", ["v3", "V2", "", " v2", 2, True, ["v2"]])
def test_unknown_value_is_rejected(value):
    with pytest.raises(ValueError, match="exploration_architecture"):
        exploration_architecture({"exploration_architecture": value})


def test_conflicting_values_are_rejected():
    with pytest.raises(ValueError, match="conflict"):
        exploration_architecture(
            {"exploration_architecture": "v2"},
            {"exploration_architecture": "legacy"},
        )


def test_key_is_read_from_every_mapping_given():
    assert (
        exploration_architecture(
            {},
            None,
            {"exploration_architecture": None},
            {"exploration_architecture": "v2"},
        )
        == "v2"
    )
    assert (
        exploration_architecture(
            {"exploration_architecture": "v2"}, {"exploration_architecture": "v2"}
        )
        == "v2"
    )
    with pytest.raises(ValueError, match="exploration_architecture"):
        exploration_architecture({}, {"exploration_architecture": "v3"})
    with pytest.raises(ValueError):
        exploration_architecture({}, "v2")
