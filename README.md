# damvi_ws
ros workspace of damvi

download and install code : 
<br>
```
git clone https://github.com/rcv-formula/damvi_ws.git
cd damvi_ws
git checkout red_damvi
git submodule update --init --force --recursive
rosdep update
cd ../..
rosdep install --from-paths src -i -y
```

## RP2350-Zero steering actuator (branch `feature/rp2350-steering`, C++17)

This branch keeps `red_damvi`'s VESC motor path and adds a small steering-only hardware actuator:

- `damvi_steering/` — ROS 2 Jazzy **C++17** package. `damvi_steering_node` subscribes to `/commands/servo/position` (`std_msgs/Float64`, the normalized steering topic consumed by `vesc_driver`) and sends ASCII pulse-width commands over USB CDC to the RP2350. Default calibration follows DAMVI SRX's measured B200 endpoints: `750..2250 µs` with the vehicle `vesc.yaml` limits `servo_min=0.15`, `servo_max=0.85` → `975..2025 µs`, center `1500 µs`. Parameters are read-only at runtime (edit YAML and restart). See [damvi_steering/README.md](damvi_steering/README.md).
- `firmware/rp2350_steering/` — **C++17** single-file Pico SDK firmware for the Waveshare RP2350-Zero. Hardware PWM on GPIO15 (PCB marking `15`) at default 50 Hz, dim green onboard WS2812 status LED on GPIO16, hardware watchdog. Output is **OFF (GPIO low, no pulses)** before the first valid command, on USB disconnect, and 250 ms after the last valid command; it does not return to a neutral pulse. Prebuilt UF2/ELF/BIN/HEX with SHA-256 are in `firmware/rp2350_steering/prebuilt/`. See [firmware/rp2350_steering/README.md](firmware/rp2350_steering/README.md).
- `damvi/launch/bringup_launch.py` — starts the C++ bridge with the same `vesc_config` YAML as the VESC nodes. `rp2350_steering_port:=auto` by default; pass `/dev/serial/by-id/...` to pin the port, or `rp2350_steering_port:=''` to disable. `damvi/package.xml` declares the runtime dependency on `damvi_steering`.

```bash
source /opt/ros/jazzy/setup.bash
cd damvi_ws
colcon build --packages-select damvi_steering
source install/setup.bash
# flash firmware/rp2350_steering/prebuilt/damvi_steering_rp2350.uf2 in BOOTSEL mode, then:
ros2 launch damvi_steering damvi_steering.launch.xml
# or the integrated red_damvi bring-up:
ros2 launch damvi bringup_launch.py
```

All steering node and RP2350 runtime code is C++17. ASCII commands are `HELLO`, `Pdddd`, `OFF`, `STATUS`; the firmware replies `DAMVI_STEERING 1` to `HELLO`. Signal loss disables the servo pulse output rather than commanding a servo position. UF2 SHA-256: `43ed51f67037aafded6b2537ebff5900e520dc3895bc0778c1343670b56cde2d`.
