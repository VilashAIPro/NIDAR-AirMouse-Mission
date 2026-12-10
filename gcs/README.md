# NIDAR 2026-27 — MISSION 2 : AIRMOUSE (3D GCS Dashboard)

Interactive 3D Ground Control Station (GCS) Dashboard for **NIDAR 2026-27 — Mission 2: AIRMOUSE** (Autonomous Indoor Search, 3D SLAM Mapping, and Survivor Localization).

## Features
- **Guided Mission Lifecycle**: Step-by-step operator bar (`Connect` → `Pre-Flight` → `Takeoff` → `Explore` → `Return` → `Landed`) with plain-English prompts and tooltips.
- **Live Connection Gating**: Telemetry, map, hardware health, and camera feeds stay offline (`NO LINK`) until connected via the built-in **Live Simulator** or a **WebSocket telemetry bridge** (`ws://localhost:8765`).
- **Interactive 3D SLAM Map** (`map.js`): Custom 3D perspective renderer with mouse-drag 3D orbit, pan, zoom, `3D` / `ISO` / `2D` presets, extruded obstacle walls, indoor trajectory, 3D survivor beacons, and hovering drone with LiDAR FOV cone.
- **Live Multi-Sensor Camera Feeds** (`cameras.js`): Procedural 3D Front RGB-D corridor, Downward Optical Flow, and FLIR Ironbow Thermal IR feeds.

## Quick Start
```powershell
npm.cmd run dev
```
*(or `node server.js`)*

Then open **http://localhost:8080** in your browser.
