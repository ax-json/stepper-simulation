# Stepper Motor + ROS 2 + Wokwi — Internship Project Plan

Goal: simulate a stepper motor that moves to precise angles, first from a console, then
commanded by **ros2_control**, and finally driven by a **camera gesture node**
(open palm → angle A, closed palm → angle B). Runs on macOS **and Windows** — every
tool in the stack (VS Code, PlatformIO, Wokwi, RoboStack) ships for both, and the
hardware-interface code compiles on both (Winsock on Windows). The motor lives inside
the **Wokwi** simulator; ROS 2 talks to it over the simulated **WiFi** link.

---

## 0. Research summary (verified 2026-08-11)

### Wokwi: CLI vs VS Code vs browser

| Option | Verdict |
|---|---|
| **Wokwi for VS Code** (extension) | **Use this.** Free license (F1 → "Wokwi: Request a new License"). Simulates your *precompiled* firmware — you build with PlatformIO, Wokwi runs the binary. Includes a **bundled Private IoT Gateway**: the simulated ESP32's WiFi can reach your Mac and your LAN. |
| **wokwi-cli** | Exists (`curl -L https://wokwi.com/ci/install.sh \| sh`, token from wokwi.com → Dashboard → CI). Headless, made for automated tests in CI ("expect this serial output"). Not interactive — wrong tool for typing angles / live demos. Optional later for regression tests. |
| **wokwi.com** (browser) | Compiles for you, but local-network access needs the *paid* Private Gateway. The VS Code extension bundles that gateway for free — so VS Code wins. |

### The critical networking fact

- Simulated ESP32 joins the virtual AP **`Wokwi-GUEST`** (open, channel 6).
- With the VS Code extension, firmware can reach services on this Mac at the special
  hostname **`host.wokwi.internal`** (resolve it with `WiFi.hostByName`).
- Wokwi's network stack supports **TCP and UDP** (no ICMP/ping).
- `wokwi.toml` `[[net.forward]]` can also forward host ports → simulated device (TCP),
  but we don't need it: our firmware always initiates the traffic (NAT-friendly).

### ros2_control in one paragraph

`ros2_control` (github.com/ros-controls/ros2_control, docs at control.ros.org) splits
robot control into: **controller_manager** (runs a real-time update loop),
**controllers** (generic algorithms, e.g. `position_controllers/JointGroupPositionController`),
and **hardware interfaces** — plugins you write by subclassing
`hardware_interface::SystemInterface` with `read()` / `write()` methods. The framework
never cares whether `read()`/`write()` talk to a real motor driver or a simulator.
That is exactly how ROS 2 connects to *any* simulation environment: Gazebo
(`gz_ros2_control`), Webots (`webots_ros2`), Isaac — each just swaps in a different
hardware-interface plugin. **Our Wokwi ESP32 is "the hardware": we write a small
SystemInterface that exchanges UDP packets with the firmware.** Later, the *same
firmware flashed on a real ESP32* on the same WiFi works with zero ROS-side changes —
only the host IP changes. That's the internship story.

### ROS 2 on macOS

ROS 2 is Tier-3 on macOS; building from source is pain. **RoboStack** ships prebuilt
conda packages (Jazzy) for Apple Silicon, including `ros-jazzy-ros2-control` and
`ros-jazzy-ros2-controllers`. Docker was rejected: the mac webcam is not reachable from
containers, and DDS discovery between a container and the host is broken on macOS.
Native RoboStack keeps camera + ROS + UDP socket all in one place.

### Why NOT micro-ROS (for now)

micro-ROS (`micro_ros_platformio`) would make the ESP32 a first-class ROS 2 node over
WiFi/UDP — it works and is a known-good pattern. But it needs the micro-ROS **Agent**,
which on macOS realistically means Docker (`microros/micro-ros-agent … udp4 --port 8888`),
which splits the DDS graph from the host (see above). It also bypasses the
ros2_control hardware-interface learning goal. Keep it as a documented alternative for
when the project moves to a Linux machine.

---

## 1. Architecture (final state, Phase C)

```
                 Mac (native, RoboStack ROS 2 Jazzy)                    Wokwi (VS Code ext.)
┌──────────────────────────────────────────────────────────┐   WiFi    ┌──────────────────────┐
│  webcam → gesture_node (MediaPipe: open/closed palm)     │  (UDP)    │  ESP32 firmware      │
│              │  /hand_state (std_msgs/String)            │           │   - WiFi: Wokwi-GUEST│
│              ▼                                           │  state    │   - resolves         │
│  gesture_to_angle  → /position_controller/commands       │ ◄──────── │     host.wokwi.      │
│              │        (Float64MultiArray, radians)       │  50 ms    │     internal         │
│              ▼                                           │           │   - AccelStepper     │
│  controller_manager                                      │  command  │       │ STEP/DIR     │
│    ├─ joint_state_broadcaster → /joint_states            │ ────────► │   A4988 driver       │
│    └─ position_controller (JointGroupPositionController) │           │       │              │
│              │                                           │           │   NEMA-17 stepper    │
│              ▼                                           │           │   (angle shown on    │
│  stepper_hardware/StepperSystem (custom SystemInterface) │           │    motor face)       │
│    UDP server on :8899  — "the driver"                   │           │                      │
└──────────────────────────────────────────────────────────┘           └──────────────────────┘
```

UDP protocol (plain text, one datagram per line):
- ESP32 → Mac, every 50 ms: `S <position_deg> <target_deg> <moving 0|1>`
- Mac → ESP32, every control cycle: `C <target_deg>`
The ESP32 always sends first, so the hardware interface learns its address (no inbound
port-forwarding needed through the Wokwi gateway).

Angles are **absolute multi-turn degrees** on the wire (type `90` → go to 90°; `450` →
one extra full turn), matching ros2_control position-interface semantics (radians on
the ROS side; the hardware interface converts).

Precision: A4988 at 1/16 microstepping → 3200 steps/rev → **0.1125°/step**.

---

## 2. One-time setup (macOS or Windows)

### Both platforms

1. **VS Code extensions**: install "PlatformIO IDE" and "Wokwi Simulator" from the
   marketplace. Then F1 → `Wokwi: Request a new License` (free, needs a wokwi.com login).

### macOS

2. **RoboStack ROS 2 Jazzy** (native, no Docker):
   ```bash
   curl -L -O "https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-$(uname)-$(uname -m).sh"
   bash Miniforge3-$(uname)-$(uname -m).sh -b
   ~/miniforge3/bin/conda init zsh && exec zsh
   conda create -n ros2 -c conda-forge -c robostack-jazzy \
     ros-jazzy-desktop ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
     compilers cmake pkg-config colcon-common-extensions
   conda activate ros2
   ```
   (Reference: robostack.github.io/GettingStarted.html)

### Windows

2. **Visual Studio 2022 Community** with the **"Desktop development with C++"**
   workload — MSVC compiles the ros2_control plugin (conda's `compilers` package does
   not cover Windows).
3. **Miniforge**: download and run `Miniforge3-Windows-x86_64.exe` from
   github.com/conda-forge/miniforge/releases.
4. Open the **Miniforge Prompt** (Start menu) and run the same `conda create …`
   command as macOS above (drop `compilers` from the list — Visual Studio provides
   the compiler), then `conda activate ros2`.
5. Build with `colcon build --merge-install` (avoids Windows path-length limits) and
   source the workspace with `call install\setup.bat` instead of
   `source install/setup.zsh`.
6. On first launch, **allow the Windows Defender Firewall prompt** for
   `ros2_control_node` — it must receive UDP :8899 from the simulated stepper.

### Phase C extras (both platforms)

Inside the `ros2` env: `pip install mediapipe`

### Optional CI tool (both platforms)

`wokwi-cli` — install script at wokwi.com/ci, token from wokwi.com → Dashboard → CI.

---

## 3. Phase A — console-driven stepper in Wokwi

**Code: `firmware/phase-a-console/`** (complete, in this repo).

ESP32 + A4988 + NEMA-17 in `diagram.json` (motor face displays live angle). Firmware
reads a line from the serial console, parses it as degrees, validates, and runs
`AccelStepper` with smooth accel to the exact microstep.

Steps:
1. Open `firmware/phase-a-console/` as its own VS Code window (File → Open Folder —
   Wokwi and PlatformIO both want the project at the workspace root).
2. PlatformIO: Build (✓ in the status bar). Produces `.pio/build/esp32dev/firmware.bin`.
3. F1 → `Wokwi: Start Simulator`. Type `90`, `45.5`, `-30`, `450` into the serial
   monitor; watch the angle readout on the motor.
   - If the panel's serial monitor won't take keyboard input: `wokwi.toml` already
     exposes the UART on TCP 4000 (RFC2217) — connect with PlatformIO's monitor:
     `pio device monitor --port rfc2217://localhost:4000 --baud 115200` while the sim runs.

**Acceptance**: typed angle N° → motor face reads N° (±0.12°), smooth ramp, garbage
input rejected with a helpful message.

## 4. Phase B — ros2_control decides the angle

**Code: `firmware/phase-b-wifi/` + `ros2_ws/src/stepper_hardware` + `ros2_ws/src/stepper_bringup`** (complete, in this repo).

Firmware = Phase A + WiFi: joins Wokwi-GUEST, resolves `host.wokwi.internal`, streams
state at 20 Hz, applies `C` commands. Serial console still works as a debug override.

ROS side:
- `stepper_hardware` — C++ `SystemInterface` plugin: UDP server on :8899,
  `read()` drains state packets → joint position (rad); `write()` sends the commanded
  position (deg) back. On first contact it seeds the command with the current position
  so nothing jumps.
- `stepper_bringup` — URDF (`base_link` → continuous `stepper_joint` with the
  `<ros2_control>` block), `controllers.yaml` (50 Hz, joint_state_broadcaster +
  position_controller), launch file.

Steps:
1. macOS (terminal) / Windows (Miniforge Prompt):
   ```bash
   conda activate ros2
   cd stepper-ros2/ros2_ws              # wherever you cloned it
   colcon build --symlink-install       # Windows: colcon build --merge-install
   source install/setup.zsh             # Windows: call install\setup.bat
   ros2 launch stepper_bringup stepper.launch.py
   ```
2. Build + start the Phase B firmware in Wokwi (same flow as Phase A, from
   `firmware/phase-b-wifi/`). Watch its serial log: WiFi up → host resolved →
   "link up". The launch terminal logs "stepper connected from …".
3. Command an angle (radians; 1.5708 = 90°):
   ```bash
   ros2 topic pub --once /position_controller/commands \
     std_msgs/msg/Float64MultiArray "{data: [1.5708]}"
   ros2 topic echo /joint_states          # live position from the sim
   ros2 control list_controllers          # both controllers active
   ```

**Acceptance**: published radian target → motor in Wokwi settles on the matching
degrees; `/joint_states` tracks the move; killing the sim only logs a stale-link
warning (no crash), and reconnect resumes cleanly.

## 5. Phase C — camera gesture picks the angle

**Code: `ros2_ws/src/hand_gesture_control/`** (complete, in this repo).

- `gesture_node` — grabs the Mac webcam with OpenCV, runs MediaPipe Hands, classifies
  **open** (≥3 fingers extended) vs **closed** (fist), debounces over 5 frames,
  publishes `/hand_state`. Preview window shows landmarks + state (param
  `show_preview:=false` to disable). macOS will prompt for camera permission for
  VS Code/terminal — allow it.
- `gesture_to_angle` — maps open → `open_angle_deg` (default 90), closed →
  `closed_angle_deg` (default 0), publishes to `/position_controller/commands` only on
  state *change*.

Steps (with Phase B stack + sim already running):
```bash
ros2 run hand_gesture_control gesture_node
ros2 run hand_gesture_control gesture_to_angle --ros-args -p open_angle_deg:=90.0 -p closed_angle_deg:=0.0
```

**Acceptance**: open palm → motor sweeps to 90°, fist → back to 0°, no chatter when the
hand flickers or leaves the frame (state "none" holds last angle).

---

## 6. Risks & fallbacks

| Risk | Fallback |
|---|---|
| `diagram.json` pin-name mismatch (names were written from docs, not loaded in the editor) | Wokwi shows the offending pin on load; hover parts in the diagram editor for exact names and fix the one string. |
| VS Code serial monitor won't accept typing | RFC2217 fallback already configured (TCP 4000) — see Phase A step 3. |
| `WiFi.hostByName("host.wokwi.internal")` fails | Log prints it clearly. Retry after gateway warm-up (firmware retries); worst case hardcode the Mac's LAN IP in `main.cpp` (same as real-hardware mode). |
| RoboStack package gaps / solver conflicts | Channels must be exactly `conda-forge` + `robostack-jazzy`, fresh env. Nuclear option: Ubuntu VM (UTM) with apt ROS 2. |
| `pip install mediapipe` wheel issue | RoboStack Jazzy uses Python 3.11 — wheels exist. If broken: pin `mediapipe==0.10.14`. |
| Wokwi sim runs slower than real time | Fine for this project — UDP protocol is stateless (latest packet wins), nothing depends on wall-clock. |
| Windows: no state packets ever arrive | Windows Defender Firewall blocked UDP :8899 — allow `ros2_control_node` (or add an inbound UDP rule for port 8899). |
| Windows: webcam won't open | gesture_node already falls back to the DirectShow backend; also check Settings → Privacy → Camera → allow desktop apps. |
| Later: real ESP32 | Flash `phase-b-wifi` with real SSID/password + Mac's LAN IP instead of `host.wokwi.internal`. ROS side unchanged. |

## 7. References

- ros2_control: https://github.com/ros-controls/ros2_control · https://control.ros.org
- Custom hardware-interface examples: https://github.com/ros-controls/ros2_control_demos (example_7)
- Wokwi VS Code: https://docs.wokwi.com/vscode/getting-started · https://docs.wokwi.com/vscode/project-config
- Wokwi ESP32 WiFi/gateway: https://docs.wokwi.com/guides/esp32-wifi · https://github.com/wokwi/wokwigw
- Wokwi parts: https://docs.wokwi.com/parts/wokwi-a4988 · https://docs.wokwi.com/parts/wokwi-stepper-motor
- Wokwi CLI: https://docs.wokwi.com/wokwi-ci/getting-started
- RoboStack: https://robostack.github.io/GettingStarted.html
- micro-ROS alternative: https://github.com/micro-ROS/micro_ros_platformio
