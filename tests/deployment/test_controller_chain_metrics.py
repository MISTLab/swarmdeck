import pytest
from tools.controller_chain_metrics import proc_sample, summarize


def test_process_stat_handles_spaces_and_parentheses():
    f = ["S"] + ["0"] * 21
    f[11] = "30"
    f[12] = "20"
    f[19] = "999"
    assert proc_sample("12 (controller (worker)) " + " ".join(f), 100) == {
        "cpu_s": 0.5,
        "start_ticks": 999,
    }


def rows():
    return [
        dict(kind="cpu", wall_s=0, cpu_s=0, start_ticks=1),
        dict(kind="cpu", wall_s=1, cpu_s=0.5, start_ticks=1),
        dict(kind="cpu", wall_s=3, cpu_s=2.5, start_ticks=1),
        dict(kind="message", topic="/clock", wall_s=0, sim_s=0),
        dict(kind="message", topic="/clock", wall_s=3, sim_s=3),
    ]


def test_cpu_is_interval_weighted_one_core_not_lifetime_or_core_divided():
    d = summarize(rows())
    assert d["recording_valid"]
    assert d["controller_process_cpu"]["mean_percent_one_core"] == pytest.approx(
        250 / 3
    )
    assert d["controller_process_cpu"]["p95_percent_one_core"] == 100
    assert not d["qualified"]


@pytest.mark.parametrize(
    "key,value", [("start_ticks", 2), ("wall_s", 0), ("cpu_s", -1)]
)
def test_cpu_restart_or_invalid_interval_rejected(key, value):
    r = rows()
    r[1][key] = value
    assert not summarize(r)["recording_valid"]


def test_clock_reset_rejected():
    r = rows()
    r[-1]["sim_s"] = -1
    assert not summarize(r)["recording_valid"]


def test_missing_cpu_or_clock_fails():
    assert not summarize([])["recording_valid"]


def test_smoother_rate_is_not_controller_deadline_claim():
    r = rows() + [
        dict(kind="message", topic="/robot_0/cmd_vel_adapter", wall_s=i * 0.05)
        for i in range(21)
    ]
    d = summarize(r)
    assert (
        d["topic_receipt_metrics"]["/robot_0/cmd_vel_adapter"]["observed_wall_rate_hz"]
        == 20
    )
    assert not d["qualified"]
    assert "not compute duration" in d["limitation"]
