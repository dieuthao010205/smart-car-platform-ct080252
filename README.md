# Smart Car Platform (CAR_VN_01)

- `server/`: FastAPI MQTT Bridge + SQLite lưu telemetry/sự kiện + WebSocket + `POST /api/command`.
- `web/`: Giao diện giám sát Leaflet nối tới Server.
- `firmware/`: Mã nguồn ESP32 (MQTT topic `embedded_auto/CAR_VN_01/...`).
