"""FastAPI + SQLite backend for IGNITE 2026 Drone Fleet Mission Simulator."""

from contextlib import asynccontextmanager
from datetime import datetime, timezone
import json
from pathlib import Path
import sqlite3
from typing import Any

from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel, Field

DB_PATH = Path(__file__).resolve().parent / "missions.db"


def get_conn() -> sqlite3.Connection:
    conn = sqlite3.connect(DB_PATH)
    conn.row_factory = sqlite3.Row
    return conn


def init_db() -> None:
    with get_conn() as conn:
        conn.execute(
            """
            CREATE TABLE IF NOT EXISTS runs (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                timestamp TEXT NOT NULL,
                mode TEXT NOT NULL,
                coverage REAL NOT NULL,
                completion_time INTEGER NOT NULL,
                energy INTEGER NOT NULL,
                conflicts INTEGER NOT NULL,
                nfz_violations INTEGER NOT NULL,
                runtime_ms REAL NOT NULL
            )
            """
        )
        conn.execute(
            """
            CREATE TABLE IF NOT EXISTS scenarios (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                name TEXT NOT NULL,
                payload TEXT NOT NULL,
                created_at TEXT NOT NULL
            )
            """
        )
        conn.commit()


@asynccontextmanager
async def lifespan(_: FastAPI):
    init_db()
    yield


app = FastAPI(
    title="IGNITE 2026 Drone Fleet API",
    version="1.0.0",
    lifespan=lifespan,
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=False,
    allow_methods=["*"],
    allow_headers=["*"],
)


class RunCreate(BaseModel):
    mode: str = Field(..., pattern="^(baseline|smart)$")
    coverage: float = Field(..., ge=0.0, le=100.0)
    completion_time: int = Field(..., ge=0)
    energy: int = Field(..., ge=0)
    conflicts: int = Field(..., ge=0)
    nfz_violations: int = Field(..., ge=0)
    runtime_ms: float = Field(..., ge=0.0)


class ScenarioCreate(BaseModel):
    name: str = Field(..., min_length=1, max_length=120)
    drones: list[dict[str, Any]]
    tasks: list[dict[str, Any]]
    noFly: list[int]


@app.get("/")
def health_check() -> dict[str, str]:
    return {"status": "ok", "service": "IGNITE 2026 Drone Fleet API"}


@app.post("/api/runs", status_code=201)
def create_run(run: RunCreate) -> dict[str, Any]:
    ts = datetime.now(timezone.utc).isoformat()
    with get_conn() as conn:
        cur = conn.execute(
            """
            INSERT INTO runs (
                timestamp, mode, coverage, completion_time,
                energy, conflicts, nfz_violations, runtime_ms
            ) VALUES (?, ?, ?, ?, ?, ?, ?, ?)
            """,
            (
                ts,
                run.mode,
                run.coverage,
                run.completion_time,
                run.energy,
                run.conflicts,
                run.nfz_violations,
                run.runtime_ms,
            ),
        )
        conn.commit()
        row_id = cur.lastrowid
    return {"id": row_id, "timestamp": ts, **run.model_dump()}


@app.get("/api/runs")
def list_runs() -> list[dict[str, Any]]:
    with get_conn() as conn:
        rows = conn.execute(
            """
            SELECT id, timestamp, mode, coverage, completion_time,
                   energy, conflicts, nfz_violations, runtime_ms
            FROM runs
            ORDER BY id DESC
            LIMIT 20
            """
        ).fetchall()
    return [dict(r) for r in rows]


@app.post("/api/scenarios", status_code=201)
def create_scenario(scenario: ScenarioCreate) -> dict[str, Any]:
    created_at = datetime.now(timezone.utc).isoformat()
    payload_str = json.dumps(
        {
            "drones": scenario.drones,
            "tasks": scenario.tasks,
            "noFly": scenario.noFly,
        }
    )
    with get_conn() as conn:
        cur = conn.execute(
            "INSERT INTO scenarios (name, payload, created_at) VALUES (?, ?, ?)",
            (scenario.name.strip(), payload_str, created_at),
        )
        conn.commit()
        row_id = cur.lastrowid
    return {
        "id": row_id,
        "name": scenario.name.strip(),
        "created_at": created_at,
    }


@app.get("/api/scenarios")
def list_scenarios() -> list[dict[str, Any]]:
    with get_conn() as conn:
        rows = conn.execute(
            """
            SELECT id, name, created_at
            FROM scenarios
            ORDER BY id DESC
            LIMIT 50
            """
        ).fetchall()
    return [dict(r) for r in rows]


@app.get("/api/scenarios/{scenario_id}")
def get_scenario(scenario_id: int) -> dict[str, Any]:
    with get_conn() as conn:
        row = conn.execute(
            "SELECT id, name, payload, created_at FROM scenarios WHERE id = ?",
            (scenario_id,),
        ).fetchone()
    if row is None:
        raise HTTPException(status_code=404, detail="Scenario not found")
    data = json.loads(row["payload"])
    return {
        "id": row["id"],
        "name": row["name"],
        "created_at": row["created_at"],
        **data,
    }
