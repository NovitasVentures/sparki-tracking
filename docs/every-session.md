# Every session checklist

Do this every time you open WSL and want to run the robot.

---

## Step 1 — Attach USB devices (PowerShell on Windows)

```powershell
usbipd attach --wsl --busid 3-3   # Anker PowerConf C200 webcam
usbipd attach --wsl --busid 4-1   # Sparki USB serial
```

Run `usbipd list` first to confirm busids haven't shifted. Re-run after any USB reconnect or WSL restart.

---

## Step 2 — Verify devices appeared in WSL

```bash
ls /dev/video0        # webcam
ls /dev/ttyACM0       # Sparki
```

If `/dev/video0` is missing: webcam not attached — go back to Step 1.
If `/dev/ttyACM0` is missing: Sparki not attached or not powered on.

---

## Step 3 — Build (only needed after code changes)

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

---

## Step 4 — Launch

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch sparki_gaze sparki_gaze.launch.py
```

Watch for:
- `Camera /dev/video0 opened at 1280x720` — webcam good
- `Connected to Sparki on /dev/ttyACM0` — robot good
- `Serial connect failed` — Sparki not attached; re-attach and bridge auto-reconnects within 3s

---

## Step 5 — Open the dashboard

Navigate to `http://localhost:8080` in a browser. Shows gaze position, confidence, drive intent, cmd_vel, and ultrasonic range live.

---

## Step 6 — Verify topics (optional, second terminal)

```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash

ros2 topic echo /gaze/confidence --once  # 1.0 = face detected, 0.0 = no face
ros2 topic echo /gaze/iris --once        # nose x≈0.5 when centered
ros2 topic echo /intent/drive --once     # linear.x=0.3 when driving forward
ros2 topic echo /cmd_vel --once          # same after obstacle filter
```

---

## How gaze control works

- **Look straight**: Sparki drives forward
- **Look left/right**: nose offset > 3% from frame center (x=0.5) for 100ms → Sparki turns
- **Face lost**: Sparki stops within 500ms
- **Obstacle < 12cm**: Sparki backs up regardless of gaze

---

## Manual test commands

```bash
# Drive forward
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}" --once

# Turn right
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{angular: {z: -1.0}}" --once

# Stop
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{}" --once

# Head servo right 45°
ros2 topic pub /sparki/head_cmd std_msgs/msg/Int16 "{data: 45}" --once

# Head servo center
ros2 topic pub /sparki/head_cmd std_msgs/msg/Int16 "{data: 0}" --once
```

---

## If Sparki disconnects mid-session

Re-attach from PowerShell:
```powershell
usbipd attach --wsl --busid 4-1
```

The bridge node auto-reconnects within 3 seconds — no stack restart needed.
