import asyncio

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from agent_cortex import deployments


@pytest.fixture
def manager(tmp_path, monkeypatch):
    profiles = tmp_path / "deploy/robots"
    profiles.mkdir(parents=True)
    (profiles / "aslan.env").touch()
    monkeypatch.setenv("CORTEX_WORKSPACE", str(tmp_path))
    monkeypatch.setenv("CORTEX_DEPLOY_ENABLED", "true")
    manager = deployments.Deployments()
    monkeypatch.setattr(deployments, "manager", manager)
    return manager


def test_api_rejects_unknown_profiles_and_extra_command_arguments(manager):
    app = FastAPI()
    app.include_router(deployments.router)
    with TestClient(app) as client:
        assert (
            client.post(
                "/api/agent/deployments", json={"robot": "aslan; true"}
            ).status_code
            == 422
        )
        assert (
            client.post("/api/agent/deployments", json={"robot": "all"}).status_code
            == 422
        )
        assert (
            client.post(
                "/api/agent/deployments", json={"robot": "aslan", "args": "--no-build"}
            ).status_code
            == 422
        )
        assert (
            client.post(
                "/api/agent/deployments",
                json={"robot": "aslan"},
                headers={"Origin": "https://another-host.example"},
            ).status_code
            == 403
        )
        assert client.get("/api/agent/deployments").json()["profiles"] == ["aslan"]
    assert manager.jobs == {}


def test_disabled_deployment(manager, monkeypatch):
    monkeypatch.delenv("CORTEX_DEPLOY_ENABLED")

    async def run():
        with pytest.raises(deployments.HTTPException) as exc:
            await manager.start("aslan")
        assert exc.value.status_code == 503

    asyncio.run(run())
    assert manager.jobs == {}


def test_executes_full_make_command_and_records_failure(manager, monkeypatch):
    calls = []
    gate = asyncio.Event()

    class Output:
        count = 0

        async def read(self, size):
            await gate.wait()
            self.count += 1
            return b"x" * 70000 if self.count == 1 else b""

    class Process:
        stdout = Output()

        async def wait(self):
            return 7

    async def execute(*args, **kwargs):
        calls.append((args, kwargs))
        return Process()

    monkeypatch.setattr(asyncio, "create_subprocess_exec", execute)

    async def run():
        job = await manager.start("aslan")
        with pytest.raises(deployments.HTTPException) as exc:
            await manager.start("aslan")
        assert exc.value.status_code == 409
        gate.set()
        await manager.task
        assert job["status"] == "failed"
        assert job["exit_code"] == 7
        assert len(job["log"]) == 65536
        assert job["finished_at"] >= job["started_at"]

    asyncio.run(run())
    assert calls[0][0] == ("make", "deploy", "ROBOT=aslan")
    assert calls[0][1]["cwd"] == manager.workspace()


def test_missing_make_is_reported(manager, monkeypatch):
    async def execute(*args, **kwargs):
        raise FileNotFoundError("make")

    monkeypatch.setattr(asyncio, "create_subprocess_exec", execute)

    async def run():
        job = await manager.start("aslan")
        await manager.task
        assert job["status"] == "failed"
        assert "make" in job["log"]

    asyncio.run(run())
