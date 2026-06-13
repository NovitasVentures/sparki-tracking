# Flashing the Sparki firmware

The sketch is at `arduino/sparki_gaze_firmware/sparki_gaze_firmware.ino` in this repo.

On Windows it's accessible at:
`\\wsl$\Ubuntu\home\<yourname>\ros2_ws\src\sparki_gaze\arduino\sparki_gaze_firmware\sparki_gaze_firmware.ino`

---

## One-time Arduino IDE setup

1. Install Arduino IDE 2.x from https://www.arduino.cc/en/software

2. Install the Sparki board package:
   - File → Preferences → Additional boards manager URLs, add:
     `https://raw.githubusercontent.com/ArcBotics/Sparki/master/package_sparki_index.json`
   - Tools → Board → Boards Manager → search "Sparki" → Install

3. Install the Sparki library:
   - Tools → Manage Libraries → search "Sparki" → Install

---

## Flash procedure

1. **Detach Sparki from WSL first** (can only be owned by one side at a time):

   In PowerShell:
   ```powershell
   usbipd detach --busid 4-1
   ```

2. Open the sketch in Arduino IDE: `File → Open → sparki_gaze_firmware.ino`

3. Select board and port:
   - Tools → Board → Sparki (or ArcBotics Sparki)
   - Tools → Port → whichever COM port Sparki is on (check Device Manager)

4. Click Upload. Wait for "Done uploading."

5. **Re-attach Sparki to WSL**:
   ```powershell
   usbipd attach --wsl --busid 4-1
   ```

6. Verify in WSL:
   ```bash
   python3 -c "
   import serial, time
   s = serial.Serial('/dev/ttyACM0', 115200, timeout=2)
   time.sleep(2)
   for _ in range(6):
       print(repr(s.readline().decode('ascii', errors='ignore').strip()))
   s.close()
   "
   ```

   Expected output (roughly 10Hz sensor uplink):
   ```
   'US32.4'
   'IR245,800,230'
   'US32.5'
   'IR245,800,230'
   ```

---

## Protocol reference

| Direction | Message | Meaning |
|---|---|---|
| PC → Sparki | `M<left>,<right>\n` | Motor speeds, each in [-100, 100] |
| PC → Sparki | `H<angle>\n` | Head servo angle in [-80, 80] degrees |
| PC → Sparki | `S\n` | Stop motors immediately |
| Sparki → PC | `US<cm>\n` | Ultrasonic distance in cm (999 = no return) |
| Sparki → PC | `IR<l>,<c>,<r>\n` | IR sensors, ~0 = line/black, ~1000 = open/white |

Baud: **115200**. Port: `/dev/ttyACM0`.

---

## Notes

- Servo is clamped to ±80° in firmware (hardware limit; ±90° strips the gears).
- `sparki.ping()` returns -1 on timeout; firmware maps that to 999 cm.
- The correct motor direction constants for forward motion are `DIR_CCW` on the left wheel and `DIR_CW` on the right — this is the opposite of what you might expect from the name.
