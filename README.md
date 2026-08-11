# stepper-simulation

Stepper motor simulation (Wokwi ESP32 + A4988 + NEMA-17) driven over WiFi by
ROS 2 / ros2_control, with a camera gesture node on top. Works on macOS and Windows.

```
git clone https://github.com/ax-json/stepper-simulation.git
```

**Read `PLAN.md` first** — it has the research, architecture, full macOS setup and
per-phase run instructions.

```
firmware/
  phase-a-console/      ESP32: type an angle into the serial console → motor moves there
  phase-b-wifi/         ESP32: same motor, commanded over WiFi/UDP by ros2_control
ros2_ws/src/
  stepper_hardware/     C++ ros2_control SystemInterface (UDP server :8899)
  stepper_bringup/      URDF + controllers.yaml + launch
  hand_gesture_control/ MediaPipe palm open/closed → target angle
```

Quick start (details in PLAN.md):
1. VS Code: install "PlatformIO IDE" + "Wokwi Simulator" extensions, request free Wokwi license.
2. Open `firmware/phase-a-console/` as a folder, PlatformIO Build, F1 → "Wokwi: Start Simulator", type `90`.
3. Install RoboStack ROS 2 Jazzy (PLAN.md §2), `colcon build` in `ros2_ws`, `ros2 launch stepper_bringup stepper.launch.py`, start the phase-b sim.
4. `ros2 run hand_gesture_control gesture_node` + `gesture_to_angle`.
