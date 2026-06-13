# Setup from scratch

Everything you need to go from bare WSL2 to a running sparki_gaze stack.

---

## 1. Custom WSL2 kernel (one-time)

The stock Microsoft WSL2 kernel has no USB video class (UVC) support, so webcams don't exist inside WSL. You need to build a custom one.

### Verify the custom kernel is active

```bash
zcat /proc/config.gz | grep CONFIG_USB_VIDEO_CLASS
# Must show: CONFIG_USB_VIDEO_CLASS=y
```

Note: `uname -r` shows the same version string for both stock and custom kernels — the grep above is the only reliable check.

### Build the kernel (new machine)

```bash
sudo apt install build-essential flex bison libssl-dev libelf-dev bc git dwarves

git clone https://github.com/microsoft/WSL2-Linux-Kernel.git --depth=1 -b linux-msft-wsl-5.15.y
cd WSL2-Linux-Kernel

zcat /proc/config.gz > .config

scripts/config --enable CONFIG_USB_VIDEO_CLASS
scripts/config --enable CONFIG_MEDIA_SUPPORT
scripts/config --enable CONFIG_VIDEO_V4L2
scripts/config --enable CONFIG_VIDEO_DEV
scripts/config --enable CONFIG_MEDIA_USB_SUPPORT

make olddefconfig
make -j$(nproc)

cp arch/x86/boot/bzImage /mnt/c/Users/<yourname>/wsl_kernel
```

`C:\Users\<yourname>\.wslconfig`:
```ini
[wsl2]
localhostForwarding=true
kernel=C:\\Users\\<yourname>\\wsl_kernel
```

Then in PowerShell: `wsl --shutdown`, reopen WSL.

---

## 2. ROS2 Jazzy (one-time)

Ubuntu 24.04, ROS2 Jazzy Jalisco:

```bash
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo sh -c 'echo "deb http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2.list'
sudo apt update
sudo apt install ros-jazzy-desktop ros-dev-tools
sudo apt install ros-jazzy-cv-bridge python3-cv-bridge
```

### Python deps (system Python 3.12 — do NOT use a venv)

```bash
pip3 install mediapipe opencv-python pyserial fastapi uvicorn
```

ROS2 nodes run under system Python. A virtualenv will hide `rclpy` and break imports.

---

## 3. usbipd-win (one-time, on Windows)

Download from: https://github.com/dorssel/usbipd-win/releases

Bind devices once (admin PowerShell — binding is permanent):
```powershell
usbipd bind --busid 3-3   # webcam (check your busid with: usbipd list)
usbipd bind --busid 4-1   # Sparki USB serial
```

Attaching must be done every session. See `every-session.md`.

---

## 4. MediaPipe model (one-time, or after fresh clone)

The face landmarker model is not in git (binary, 3.6MB). Download it:

```bash
mkdir -p ~/ros2_ws/src/sparki_gaze/models
wget -O ~/ros2_ws/src/sparki_gaze/models/face_landmarker.task \
  https://storage.googleapis.com/mediapipe-models/face_landmarker/face_landmarker/float16/latest/face_landmarker.task
```

Then rebuild so it gets installed to the share directory:
```bash
source /opt/ros/jazzy/setup.bash && cd ~/ros2_ws && colcon build
```

---

## 5. Workspace setup (one-time, or after fresh clone)

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <repo-url> sparki_gaze

# Download the model (see section 4 above)

source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

---

## 6. Flash Sparki firmware (one-time, or after firmware changes)

See `flashing-sparki.md`.
