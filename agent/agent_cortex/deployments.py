"""Operator-requested deployments, independent of the model/provider loop."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager, suppress
import os
import signal
from pathlib import Path
import time
import uuid
from urllib.parse import urlsplit

from fastapi import APIRouter, HTTPException, Request
from pydantic import BaseModel, ConfigDict


@asynccontextmanager
async def lifespan(_app):
    yield
    if manager.task and not manager.task.done():
        manager.task.cancel()
        with suppress(asyncio.CancelledError):
            await manager.task


router = APIRouter(prefix="/api/agent/deployments", lifespan=lifespan)


class DeployRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    robot: str


class Deployments:
    def __init__(self):
        self.jobs = {}
        self.task = None

    def workspace(self):
        return Path(os.environ.get("CORTEX_WORKSPACE", "/app"))

    def profiles(self):
        return sorted(
            p.stem for p in (self.workspace() / "deploy/robots").glob("*.env")
        )

    def enabled(self):
        return os.environ.get("CORTEX_DEPLOY_ENABLED", "false").lower() == "true"

    async def start(self, robot):
        if not self.enabled():
            raise HTTPException(
                503, "Robot deployment is not enabled on this operator host"
            )
        if robot not in self.profiles():
            raise HTTPException(422, "Unknown deployment profile")
        if self.task and not self.task.done():
            raise HTTPException(409, "A deployment is already running")
        job = {
            "id": uuid.uuid4().hex,
            "robot": robot,
            "status": "running",
            "started_at": time.time(),
            "finished_at": None,
            "exit_code": None,
            "log": "",
        }
        # Retain a bounded recent history, never evicting a running job.
        while len(self.jobs) >= 20:
            del self.jobs[next(iter(self.jobs))]
        self.jobs[job["id"]] = job
        self.task = asyncio.create_task(self.run(job))
        return job

    async def run(self, job):
        process = None
        try:
            process = await asyncio.create_subprocess_exec(
                "make",
                "deploy",
                f"ROBOT={job['robot']}",
                cwd=self.workspace(),
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.STDOUT,
                start_new_session=True,
            )
            while chunk := await process.stdout.read(4096):
                job["log"] = (job["log"] + chunk.decode(errors="replace"))[-65536:]
            job["exit_code"] = await process.wait()
            job["status"] = "succeeded" if job["exit_code"] == 0 else "failed"
        except asyncio.CancelledError:
            if process and process.returncode is None:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    await asyncio.wait_for(process.wait(), 5)
                except asyncio.TimeoutError:
                    os.killpg(process.pid, signal.SIGKILL)
                    await process.wait()
            job["status"] = "failed"
            job[
                "log"
            ] += "\nDeployment interrupted by Cortex shutdown. Check the robot before retrying."
            raise
        except Exception as exc:
            job["status"] = "failed"
            job["log"] += f"\nUnable to deploy: {exc}"
        finally:
            job["finished_at"] = time.time()


manager = Deployments()


@router.get("")
async def list_deployments():
    return {
        "enabled": manager.enabled(),
        "profiles": manager.profiles(),
        "jobs": list(manager.jobs.values()),
    }


@router.post("", status_code=202)
async def start_deployment(body: DeployRequest, request: Request):
    origin = request.headers.get("origin")
    if origin and urlsplit(origin).hostname != request.url.hostname:
        raise HTTPException(403, "Deployment must be requested from this dashboard")
    return await manager.start(body.robot)
