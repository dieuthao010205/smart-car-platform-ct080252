import asyncio
import json
import os
import sqlite3
import time
from contextlib import asynccontextmanager
from typing import Any, Dict, Set

import paho.mqtt.client as mqtt
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

MQTT_HOST = os.getenv("MQTT_HOST", "broker.hivemq.com")
MQTT_PORT = int(os.getenv("MQTT_PORT", "1883"))
VEHICLE_ID = os.getenv("VEHICLE_ID", "CAR_VN_01")
DB_PATH = os.getenv("DB_PATH", "smart_car.db")

TOPIC_TELE = f"embedded_auto/{VEHICLE_ID}/telemetry"
TOPIC_CMD = f"embedded_auto/{VEHICLE_ID}/command"
TOPIC_ACK = f"embedded_auto/{VEHICLE_ID}/ack"

clients: Set[WebSocket] = set()
loop_ref: asyncio.AbstractEventLoop | None = None
mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)


def init_db() -> None:
    conn = sqlite3.connect(DB_PATH)
    conn.execute(
        """
        CREATE TABLE IF NOT EXISTS telemetry (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            ts REAL NOT NULL,
            lat REAL,
            lng REAL,
            speed_kmh REAL,
            rpm INTEGER,
            heading_deg REAL,
            door_locked INTEGER,
            headlights INTEGER,
            hazard INTEGER,
            overspeed INTEGER,
            sos INTEGER,
            raw_json TEXT
        )
        """
    )
    conn.execute(
        """
        CREATE TABLE IF NOT EXISTS events (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            ts REAL NOT NULL,
            kind TEXT NOT NULL,
            detail TEXT NOT NULL
        )
        """
    )
    conn.commit()
    conn.close()


async def broadcast(message: Dict[str, Any]) -> None:
    dead = []
    for ws in list(clients):
        try:
            await ws.send_json(message)
        except Exception:
            dead.append(ws)
    for ws in dead:
        clients.discard(ws)


def on_connect(client, userdata, flags, reason_code, properties):
    client.subscribe([(TOPIC_TELE, 0), (TOPIC_ACK, 0)])


def on_message(client, userdata, msg):
    payload_text = msg.payload.decode("utf-8", errors="ignore")
    now = time.time()
    try:
        data = json.loads(payload_text)
    except json.JSONDecodeError:
        data = {"raw": payload_text}

    if msg.topic == TOPIC_ACK:
        conn = sqlite3.connect(DB_PATH)
        conn.execute(
            "INSERT INTO events (ts, kind, detail) VALUES (?, ?, ?)",
            (now, "ACK", payload_text),
        )
        conn.commit()
        conn.close()
        event_msg = {"type": "ack", "ts": now, "data": data}
    else:
        lat = data.get("lat", data.get("latitude"))
        lng = data.get("lng", data.get("longitude"))
        speed = float(data.get("speed_kmh", 0.0) or 0.0)
        overspeed = int(bool(data.get("overspeed", speed > 80.0)))
        sos = int(bool(data.get("sos", False)))

        conn = sqlite3.connect(DB_PATH)
        conn.execute(
            """
            INSERT INTO telemetry (
                ts, lat, lng, speed_kmh, rpm, heading_deg,
                door_locked, headlights, hazard, overspeed, sos, raw_json
            ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
            """,
            (
                now,
                lat,
                lng,
                speed,
                data.get("rpm"),
                data.get("heading_deg"),
                int(bool(data.get("door_locked", False))),
                int(bool(data.get("headlights", False))),
                int(bool(data.get("hazard", False))),
                overspeed,
                sos,
                payload_text,
            ),
        )
        if overspeed:
            conn.execute(
                "INSERT INTO events (ts, kind, detail) VALUES (?, ?, ?)",
                (now, "OVERSPEED", f"speed_kmh={speed:.1f}"),
            )
        if sos:
            conn.execute(
                "INSERT INTO events (ts, kind, detail) VALUES (?, ?, ?)",
                (now, "SOS_ALERT", f"lat={lat}, lng={lng}"),
            )
        conn.commit()
        conn.close()
        event_msg = {"type": "telemetry", "ts": now, "data": data}

    if loop_ref and not loop_ref.is_closed():
        asyncio.run_coroutine_threadsafe(broadcast(event_msg), loop_ref)


@asynccontextmanager
async def lifespan(app: FastAPI):
    global loop_ref
    loop_ref = asyncio.get_running_loop()
    init_db()
    mqtt_client.on_connect = on_connect
    mqtt_client.on_message = on_message
    mqtt_client.connect(MQTT_HOST, MQTT_PORT, keepalive=60)
    mqtt_client.loop_start()
    yield
    mqtt_client.loop_stop()
    mqtt_client.disconnect()


app = FastAPI(title="Smart Car Server", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


class CommandIn(BaseModel):
    command: str
    value: Any = None


@app.get("/api/history")
def get_history(limit: int = 100):
    conn = sqlite3.connect(DB_PATH)
    conn.row_factory = sqlite3.Row
    rows = conn.execute(
        "SELECT ts, lat, lng, speed_kmh, rpm, heading_deg, door_locked, headlights, hazard, overspeed, sos FROM telemetry ORDER BY id DESC LIMIT ?",
        (min(limit, 1000),),
    ).fetchall()
    events = conn.execute(
        "SELECT ts, kind, detail FROM events ORDER BY id DESC LIMIT ?",
        (min(limit, 200),),
    ).fetchall()
    conn.close()
    return {
        "telemetry": [dict(r) for r in reversed(rows)],
        "events": [dict(e) for e in events],
    }


@app.post("/api/command")
def send_command(cmd: CommandIn):
    msg = {
        "vehicle_id": VEHICLE_ID,
        "command_id": str(int(time.time() * 1000)),
        "command": cmd.command,
        "value": cmd.value,
    }
    mqtt_client.publish(TOPIC_CMD, json.dumps(msg))
    return {"status": "queued", "payload": msg}


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    clients.add(ws)
    try:
        while True:
            await ws.receive_text()
    except WebSocketDisconnect:
        clients.discard(ws)
