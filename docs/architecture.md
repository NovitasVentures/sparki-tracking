# System architecture

## Overview

All intelligence runs on the PC. Sparki is a dumb serial peripheral — it receives motor and servo commands and sends back sensor readings.

```
Webcam (1280x720 MJPG @ ~8fps)
  └── capture_node
        ├── /camera/full     (on-demand, for future nodes)
        ├── /camera/preview  (on-demand, for future nodes)
        └── /camera/iris     (640x360, throttled to 8fps) ──► iris_node
                                                                    │
                                                           /gaze/iris  (nose tip x,y)
                                                           /gaze/confidence
                                                                    │
                                                      ┌─────────────┴─────────────┐
                                                 servo_node                intent_node
                                                      │                         │
                                             /sparki/head_cmd           /intent/drive
                                                      │                         │
                                              sparki_bridge_node         planner_node
                                                      │                 (+ /sparki/ultrasonic)
                                                      │                         │
                                                      └──────── /cmd_vel ───────┘
                                                                    │
                                                          sparki_bridge_node
                                                            (serial → Sparki)
```

---

## Topics

| Topic | Type | Publisher | Subscriber(s) | Content |
|---|---|---|---|---|
| `/camera/full` | `sensor_msgs/Image` | capture_node | — | Full-res bgr8, on-demand only |
| `/camera/preview` | `sensor_msgs/Image` | capture_node | — | 1920x1080 bgr8, on-demand only |
| `/camera/iris` | `sensor_msgs/Image` | capture_node | iris_node | 640x360 bgr8, ~8fps |
| `/gaze/iris` | `geometry_msgs/Vector3` | iris_node | servo_node, intent_node | Nose tip x,y normalized [0,1] |
| `/gaze/confidence` | `std_msgs/Float32` | iris_node | — | 1.0 = face detected, 0.0 = no face |
| `/sparki/head_cmd` | `std_msgs/Int16` | servo_node | sparki_bridge_node | Servo angle ±90° |
| `/intent/drive` | `geometry_msgs/Twist` | intent_node | planner_node | Dwell-gated drive Twist |
| `/sparki/ultrasonic` | `sensor_msgs/Range` | sparki_bridge_node | planner_node | Distance in metres |
| `/cmd_vel` | `geometry_msgs/Twist` | planner_node | sparki_bridge_node | Final drive command |

All image topics use BEST_EFFORT QoS to prevent head-of-line blocking on late-joining subscribers.

---

## Nodes

### capture_node
- Opens `/dev/video0` with `CAP_V4L2` + MJPG fourcc (required — YUYV caps at 640x480; GStreamer backend ignores MJPG requests)
- Runs in a background thread — `cap.read()` is blocking I/O that would stall the ROS executor if called from a timer callback
- Publishes full/preview only when subscribers are present (avoids encoding overhead when unused)
- Throttles `/camera/iris` to `iris_fps` (default 8) via monotonic timestamp check

### iris_node
- Receives 640x360 frames on `/camera/iris`
- Runs MediaPipe FaceLandmarker in a daemon background thread with a single-slot drop queue — the ROS callback deposits the latest frame; the worker always processes the freshest one
- Tracks **nose tip** (landmark 1 of 478) — robust through glasses, always visible, moves ±0.065 normalized units across a full head turn
- Publishes nose x,y on `/gaze/iris`; 1.0/0.0 confidence on `/gaze/confidence`

### servo_node
- Maps nose x → head servo angle with exponential curve
- ±10% center deadband = 0°; edges = ±90° fast slew
- Confidence gates slew rate

### intent_node
- Computes `offset = nose_x − 0.5` (0.5 is frame center)
- Deadzone: ±0.03 (3% of frame width) — calibrated to the actual nose tip travel range
- Dwell gate: 100ms hold before committing a turn
- Stale timeout: stops output 500ms after last iris message
- Publishes `Twist` on `/intent/drive`

### planner_node
- Receives `/intent/drive` and `/sparki/ultrasonic`
- Blocks forward motion and commands backup when ultrasonic < 12cm
- Outputs final `Twist` on `/cmd_vel` at 10Hz

### sparki_bridge_node
- Converts `/cmd_vel` Twist → `M<left>,<right>` serial command:
  - `left  = (linear.x - angular.z) * 100`
  - `right = (linear.x + angular.z) * 100`
- Converts `/sparki/head_cmd` Int16 → `H<angle>` serial command
- Reads `US<cm>` uplink → `/sparki/ultrasonic`
- Auto-reconnects serial port every 3s if disconnected

### dashboard_node
- FastAPI + WebSocket server on port 8080
- Subscribes to all control topics and broadcasts JSON updates to connected browsers
- Serves a single-page dashboard showing gaze crosshair, confidence, servo angle, drive intent, cmd_vel, and ultrasonic range

---

## Coordinate conventions

- Nose x: `0.0` = left edge of frame, `1.0` = right edge, `0.5` = center
- Servo angle: `0` = forward, positive = right, negative = left
- Twist `linear.x`: positive = forward; `angular.z`: positive = turn left (ROS convention)
- Gaze right (nose x > 0.5) → `angular.z` negative → Sparki turns right

---

## Sparki serial protocol

```
# PC → Sparki
M<left>,<right>\n      motor speeds, each in [-100, 100], positive = forward
H<angle>\n             head servo, angle in [-80, 80] degrees (firmware clamps to ±80)
S\n                    stop motors immediately

# Sparki → PC  (~10 Hz)
US<cm>\n               ultrasonic distance (999 = no return)
IR<left>,<center>,<right>\n    IR line sensors (~0 = black/line, ~1000 = white/open)
```

Baud: 115200. Port: `/dev/ttyACM0` (CDC ACM driver — not FTDI/ttyUSB0).

---

## Known limitations

- Sparki has no motor encoders — dead-reckoning is unreliable; planner does obstacle avoidance only, not navigation.
- `usbipd attach` must be re-run after every WSL restart or USB reconnect. The serial bridge auto-reconnects; the webcam requires a stack restart.
- MediaPipe FaceLandmarker in WSL2 has no GPU acceleration — runs on CPU at ~1.3ms/frame at 640x360.
