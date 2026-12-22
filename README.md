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

This branch keeps `red_damvi`'s VESC motor path and adds a steering-only hardware actuator:

- `damvi_steering/` — ROS 2 Jazzy **C++** package. `damvi_steering_node` subscribes to `/commands/servo/position` (`std_msgs/Float64`, the normalized steering topic consumed by `vesc_driver`) and sends CRC-protected USB-CDC frames to the RP2350. It uses the same steering-related parameter names/defaults as `f1tenth_stack/config/vesc.yaml` (`steering_angle_to_servo_gain`, `steering_angle_to_servo_offset`, `servo_min`, `servo_max`) and the VESC servo constants (50 Hz, 1000–2000 µs). Valid parameters can be tuned live with `ros2 param set` and are pushed to the firmware. See [damvi_steering/README.md](damvi_steering/README.md).
- `firmware/rp2350_steering/` — **C++17** Pico SDK firmware for the Waveshare RP2350-Zero. It receives the USB-CDC protocol, outputs servo PWM on GPIO15 (PCB marking `15`, PWM slice 7B), lights the onboard WS2812 status LED (GPIO16), and returns to neutral on link/command timeout. Source, host tests and prebuilt `.uf2/.elf/.bin/.hex` are included. See [firmware/rp2350_steering/README.md](firmware/rp2350_steering/README.md).
- `damvi/launch/bringup_launch.py` — starts `damvi_steering_node` alongside the existing nodes by default (`use_rp2350_steering:=true`; set `false` to keep only the stock VESC servo output).

Typical bring-up on Ubuntu 24.04 with ROS 2 Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
cd damvi_ws
colcon build --packages-select damvi_steering
source install/setup.bash
# 1) flash firmware/rp2350_steering/prebuilt/damvi_steering_rp2350.uf2 in BOOTSEL mode, then:
ros2 launch damvi_steering damvi_steering.launch.xml
# or the integrated red_damvi bring-up:
ros2 launch damvi bringup_launch.py
```

모든 조향 노드/펌웨어 런타임 코드는 C++17입니다. 펌웨어 설치 상태와 실제 하드웨어 검증 범위는 최종 전달 내용을 확인하세요.
