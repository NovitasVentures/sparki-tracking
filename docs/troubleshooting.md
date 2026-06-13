# Troubleshooting

## No /dev/video0

1. Check `usbipd list` in PowerShell — webcam must show `Attached`
2. If `Shared` but not `Attached`: `usbipd attach --wsl --busid 3-3`
3. If `Not shared`: `usbipd bind --busid 3-3` (admin PowerShell), then attach
4. If attached but still no device:
   ```bash
   zcat /proc/config.gz | grep CONFIG_USB_VIDEO_CLASS
   # Must be =y — if not, rebuild the custom kernel (see setup.md)
   ```

## Camera opens at wrong resolution

OpenCV fell back to GStreamer or YUYV. Capture node requires all three of:
- `cv2.VideoCapture('/dev/video0', cv2.CAP_V4L2)` — path string, not integer index
- `cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))` before any read
- YUYV only supports up to 640x480 on the Anker C200; MJPG supports 1280x720+

Verify what the camera advertises:
```bash
v4l2-ctl --device=/dev/video0 --list-formats-ext
```

## Sparki not connecting: `could not open port /dev/ttyACM0`

1. Is Sparki powered on?
2. `usbipd list` in PowerShell — Sparki must show `Attached` on busid 4-1
3. If not attached: `usbipd attach --wsl --busid 4-1`
4. Confirm device: `ls /dev/ttyACM*`
5. Check dialout group: `groups` — must include `dialout`
   If not: `sudo usermod -aG dialout $USER` then log out/in

The bridge auto-reconnects within 3s if Sparki disconnects mid-session — just re-attach via usbipd.

## Sparki not moving

Work through the pipeline:

```bash
# 1. Is face detected?
ros2 topic echo /gaze/confidence --once
# 1.0 = yes, 0.0 = no face

# 2. Is nose position publishing?
ros2 topic echo /gaze/iris --once
# x should be ~0.5 when looking straight

# 3. Is intent flowing?
ros2 topic echo /intent/drive --once
# linear.x should be 0.3 when face detected

# 4. Is cmd_vel nonzero?
ros2 topic echo /cmd_vel --once
# linear.x=0.0 means planner blocked it

# 5. Is an obstacle blocking forward motion?
ros2 topic echo /sparki/ultrasonic --once
# range < 0.12m triggers backup mode
```

## Face detected but Sparki won't turn

- Turn threshold is ±3% of frame width from center (x=0.5). You need a deliberate head turn — looking left or right, not just moving your eyes.
- Hold the turn for 100ms before Sparki commits.
- Check actual nose x values:
  ```bash
  ros2 topic echo /gaze/iris
  # x > 0.53 = turn right signal, x < 0.47 = turn left signal
  ```

## No face detected (confidence always 0.0)

- Needs reasonable ambient light; strong backlighting confuses the detector
- Check what the camera actually sees:
  ```bash
  source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
  python3 - << 'EOF'
  import rclpy, cv2
  from rclpy.node import Node
  from sensor_msgs.msg import Image
  from cv_bridge import CvBridge
  from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
  rclpy.init()
  node = Node('snap')
  bridge = CvBridge()
  saved = [False]
  qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
  def on_frame(msg):
      if saved[0]: return
      cv2.imwrite('/tmp/view.jpg', bridge.imgmsg_to_cv2(msg, 'bgr8'))
      print('saved /tmp/view.jpg')
      saved[0] = True
      rclpy.shutdown()
  node.create_subscription(Image, '/camera/iris', on_frame, qos)
  rclpy.spin(node)
  EOF
  ```
  Open `/tmp/view.jpg` in Windows Explorer (`\\wsl$\Ubuntu\tmp\view.jpg`) to see what the camera sees.

## iris_node crashes: `AttributeError: module 'mediapipe' has no attribute 'solutions'`

mediapipe 0.10+ dropped `mp.solutions`. The node uses `mp.tasks.vision.FaceLandmarker`.
```bash
python3 -c "import mediapipe; print(mediapipe.__version__)"
pip3 install --upgrade mediapipe
```

## face_landmarker model missing

```
FileNotFoundError: .../face_landmarker.task
```

The model is not in git (binary, 3.6MB). Download and rebuild:
```bash
wget -O ~/ros2_ws/src/sparki_gaze/models/face_landmarker.task \
  https://storage.googleapis.com/mediapipe-models/face_landmarker/face_landmarker/float16/latest/face_landmarker.task
source /opt/ros/jazzy/setup.bash && cd ~/ros2_ws && colcon build
```

## Wrong WSL kernel still loading

`uname -r` always shows the same version string — it's not a reliable check. Use:
```bash
zcat /proc/config.gz | grep CONFIG_USB_VIDEO_CLASS
# =y  → custom kernel active
# not present → still on stock kernel
```

If still stock: verify `.wslconfig` uses double backslashes, the file is at the right path, and you ran `wsl --shutdown` in PowerShell before reopening.

## colcon build errors after code changes

```bash
source /opt/ros/jazzy/setup.bash   # must come before colcon
cd ~/ros2_ws
colcon build
source install/setup.bash          # must re-source after every build
```

Skipping `source install/setup.bash` after a build runs the previously installed code.

## Topic rates lower than expected

At 720p the camera delivers ~8fps through USB-IP. This is the USB passthrough bottleneck, not a software issue. MediaPipe FaceLandmarker runs in ~1.3ms/frame at 640x360, so it's not the bottleneck.

```bash
ros2 topic hz /camera/iris    # expect ~7-8 Hz
ros2 topic hz /gaze/iris      # same as above when face detected
ros2 topic hz /cmd_vel        # expect 10 Hz (planner timer)
```
