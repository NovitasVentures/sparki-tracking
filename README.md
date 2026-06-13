# sparki-gaze

A ROS2 system that tracks your face using a webcam and drives an ArcBotics Sparki robot to follow where you're looking. All intelligence runs on the PC; Sparki is a thin serial peripheral.

## What it does

A 720p webcam feed runs through MediaPipe's face landmarker at ~8Hz. The nose tip (landmark 1) is used as the gaze proxy — it moves reliably left and right as you turn your head, works through glasses, and is robust to lighting changes. When your nose drifts more than 3% of frame width from center (x = 0.5), Sparki turns to follow after a short dwell. Forward motion is continuous while a face is detected; the robot stops when gaze goes stale or the face disappears.

Obstacle avoidance runs independently: an ultrasonic sensor on Sparki suppresses forward motion and reverses briefly when anything comes within 12cm.

## Pipeline

```
Webcam (720p, ~8fps)
  └─ capture_node        publishes /camera/iris (640×360, throttled to 8fps)
       └─ iris_node      MediaPipe FaceLandmarker → nose tip x,y → /gaze/iris
            └─ intent_node   offset = nose_x − 0.5; dwell gate → /intent/drive
                 └─ planner_node   obstacle suppression → /cmd_vel
                      └─ sparki_bridge_node   serial → Sparki motors + servo
```

## Real-time dashboard

A browser dashboard streams all ROS topics over WebSocket and visualises them live:

- **Gaze crosshair** — nose tip position overlaid on a frame outline
- **Confidence** — face detection score
- **Head servo angle** — current servo command (±90°)
- **Drive intent** — linear and angular velocity from intent_node
- **cmd_vel** — final motor command after obstacle suppression
- **Ultrasonic range** — Sparki's front distance sensor

Launch the stack then open `http://localhost:8080` in a browser.

## Quick start

```bash
# Attach USB devices (PowerShell on Windows, each session)
usbipd attach --wsl --busid 3-3   # webcam
usbipd attach --wsl --busid 4-1   # Sparki

# Build and run
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws && colcon build
source install/setup.bash
ros2 launch sparki_gaze sparki_gaze.launch.py
```

See `docs/every-session.md` for the full per-session checklist and `docs/setup.md` for first-time setup.

## Key parameters (`config/params.yaml`)

| Parameter | Default | Effect |
|---|---|---|
| `capture_node/iris_fps` | 8 | Frames/sec sent to face detector |
| `intent_node/yaw_deadzone` | 0.03 | Dead band around center (fraction of frame width) |
| `intent_node/dwell_ms` | 100 | How long nose must stay off-center before turning |
| `intent_node/angular_scale` | 1.2 | Turn speed multiplier |
| `intent_node/linear_speed` | 0.3 | Forward speed |
| `planner_node/obstacle_cm` | 12.0 | Stop distance (cm) |

## Architecture notes

- **No encoders**: Sparki has no wheel encoders; control is purely reactive, no odometry.
- **USB-IP latency**: at 720p over WSL2 USB passthrough the webcam delivers ~7-8fps. Dropping to lower resolutions helps; going above 1080p degrades throughput significantly on this link.
- **Nose tip vs iris**: iris landmark tracking fails with glasses. Nose tip (landmark 1 of the 478-point mesh) is stable across glasses, lighting, and moderate head angles.
- **MediaPipe at 640×360**: the full FaceLandmarker model runs in ~1.3ms/frame at this resolution — fast enough to process every camera frame without a queue backlog.

## Repo layout

```
sparki_gaze/
  sparki_gaze/
    capture_node.py       Webcam capture, publishes /camera/iris and /camera/full
    iris_node.py          MediaPipe face landmarker → /gaze/iris
    intent_node.py        Gaze → drive intent with dwell gate
    planner_node.py       Obstacle suppression → /cmd_vel
    sparki_bridge_node.py Serial bridge to Sparki, sensor uplink
    servo_node.py         Iris x → head servo angle
    dashboard_node.py     WebSocket dashboard server (port 8080)
  arduino/
    sparki_gaze_firmware/ Arduino firmware for Sparki
  config/params.yaml      All node parameters
  launch/                 ROS2 launch file
  models/                 MediaPipe model files (not in git — see docs/setup.md)
  docs/                   Setup and debug guides
```
