# DAMVI SRX

ROS 2 Jazzy 워크스페이스의 `src/` 디렉터리에서 이 브랜치와 하위 모듈을 받습니다.

```bash
git clone --branch srx --recurse-submodules https://github.com/rcv-formula/damvi_ws.git
```

워크스페이스 최상위에서 빌드하고 bringup을 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
ros2 launch damvi bringup_launch.py
```

bringup은 조향 브리지를 시작하고 RP2350-Zero의 USB 포트를 자동으로 찾습니다. 보드가 여러 개라면 `rp2350_steering_port:=/dev/serial/by-id/<device>`로 포트를 지정하세요. 조향 패키지와 펄스 설정은 [rp2350_steering 서브모듈](rp2350_steering)에 있고, 보드 설치와 조정 방법은 [펌웨어 안내](firmware/rp2350_steering/README.md)에 있습니다.
