from pathlib import Path
import runpy

import pytest

REPO = Path(__file__).resolve().parents[2]
PATCHER = runpy.run_path(str(REPO / "deploy/patches/argos/apply_steps.py"))
patch_model = PATCHER["patch_model"]


def upstream_model() -> str:
    return """#include <algorithm>
void update() {
      cSettings.mMotionQuality = JPH::EMotionQuality::LinearCast;
      SetDriveVelocity(fLinear, fAngular);
}
"""


def test_existing_step_call_updates_limit_and_remains_idempotent():
    old = patch_model(upstream_model(), 0.10)
    updated = patch_model(old, 0.15)

    assert updated != old
    assert updated == old.replace(
        "cForward * (fLinear < 0 ? -distance : distance), 0.10f);",
        "cForward * (fLinear < 0 ? -distance : distance), 0.15f);",
    )
    assert updated.count('#include "swarmdeck_step.h"') == 1
    assert updated.count("SwarmDeckStep") == 1
    assert patch_model(updated, 0.15) == updated


@pytest.mark.parametrize(
    "malformed",
    [
        lambda source: source.replace(
            "cForward * (fLinear < 0 ? -distance : distance)",
            "JPH::Vec3::sZero()",
        ),
        lambda source: source.replace(
            "      SetDriveVelocity(fLinear, fAngular);",
            "      SwarmDeckStep();\n\n" "      SetDriveVelocity(fLinear, fAngular);",
        ),
    ],
)
def test_malformed_existing_step_call_fails_closed(malformed):
    existing = patch_model(upstream_model(), 0.10)

    with pytest.raises(
        ValueError, match="exactly one existing generated SwarmDeckStep call"
    ):
        patch_model(malformed(existing), 0.15)


def test_main_preserves_native_spot_and_other_platform_limits(tmp_path, monkeypatch):
    sources = {}
    for robot in ("bunker", "bunker-mini", "scout-mini", "spot"):
        folder = tmp_path / "src/plugins/robots" / robot / "simulator"
        folder.mkdir(parents=True)
        model = folder / f"jolt_{robot.replace('-', '_')}_model.cpp"
        source = upstream_model()
        if robot == "spot":
            source = source.replace(
                "      SetDriveVelocity(fLinear, fAngular);",
                "      SetDriveVelocity(fLinear, fAngular);\n      TryStartStep();",
            )
        model.write_text(source)
        sources[robot] = (model, source)
    monkeypatch.setattr("sys.argv", ["apply_steps.py", str(tmp_path)])
    PATCHER["main"]()
    for robot, (model, original) in sources.items():
        if robot == "spot":
            assert model.read_text() == original
            assert not (model.parent / "swarmdeck_step.h").exists()
        else:
            assert model.read_text() == patch_model(original, 0.15)
            assert (model.parent / "swarmdeck_step.h").read_bytes() == (
                REPO / "deploy/patches/argos/swarmdeck_step.h"
            ).read_bytes()
    first = {robot: model.read_bytes() for robot, (model, _) in sources.items()}
    PATCHER["main"]()
    assert first == {robot: model.read_bytes() for robot, (model, _) in sources.items()}
    assert PATCHER["STEP_LIMITS"] == {
        "bunker": 0.15,
        "bunker-mini": 0.15,
        "scout-mini": 0.15,
    }


@pytest.mark.parametrize("spot_present", [True, False])
def test_main_requires_native_spot_before_any_edits(
    tmp_path, monkeypatch, spot_present
):
    models = []
    for robot in ("bunker", "bunker-mini", "scout-mini", "spot"):
        folder = tmp_path / "src/plugins/robots" / robot / "simulator"
        folder.mkdir(parents=True)
        model = folder / f"jolt_{robot.replace('-', '_')}_model.cpp"
        if robot != "spot" or spot_present:
            model.write_text(upstream_model())  # Deliberately lacks TryStartStep.
            models.append(model)
    monkeypatch.setattr("sys.argv", ["apply_steps.py", str(tmp_path)])
    with pytest.raises(ValueError, match="native Spot.*TryStartStep"):
        PATCHER["main"]()
    assert all(model.read_text() == upstream_model() for model in models)
    assert not list(tmp_path.rglob("swarmdeck_step.h"))
