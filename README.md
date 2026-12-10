# NIDAR AirMouse Mission 2

GPS-denied indoor search-and-rescue drone software prototype.

## Project Modules

- ROS 2 Jazzy integration
- YOLO11 person detection
- ByteTrack object tracking
- Android IP Webcam integration
- ROS 2 vision and camera pipeline
- LiDAR driver integration
- Mapping and navigation packages
- Ground Control Station dashboard
- ROS-to-WebSocket communication bridge

## Architecture

Android Camera → ROS 2 → YOLO11 → ByteTrack → WebSocket → Ground Control Station

## Technology Stack

- Ubuntu 24.04
- ROS 2 Jazzy
- Python
- OpenCV
- YOLO11
- ByteTrack
- Node.js
- WebSocket
- HTML, CSS and JavaScript

## Current Prototype Status

Live phone-camera streaming and person detection are implemented.
Hardware-based flight, LiDAR mapping, autonomous navigation and SLAM require their respective hardware and integration validation.

## Repository Structure

- `ros2_ws/src/` — ROS 2 packages and drivers
- `gcs/` — Ground Control Station
- `ros_to_gcs.py` — ROS-to-GCS data bridge

## Developer

Kaku Vilash Kumar Reddy
