# damvi_steering — ROS 2 Jazzy C++ steering bridge

`red_damvi`의 VESC로 들어가던 조향 토픽을 RP2350-Zero USB-CDC로 넘겨 실제 서보 PWM을 만들게 하는 **C++17 ROS 2 Jazzy 패키지**입니다. 노드 코드는 `src/steering_node.cpp` 한 파일과 헤더 `include/damvi_steering/steering_math.hpp`로 구성된 작은 브리지입니다. 모터 명령과 VESC 시리얼 경로는 건드리지 않습니다.

```
/cmd_vel -> drive_publisher -> ackermann_mux -> ackermann_to_vesc
                                                   |-- commands/motor/speed -> VESC -> 구동 모터
                                                   `-- commands/servo/position (std_msgs/Float64)
                                                           |-- vesc_driver -> VESC (기존)
                                                           `-- damvi_steering_node (C++) -> USB CDC -> RP2350 GPIO15 -> 서보
```

## 동작

- `/commands/servo/position` (`std_msgs/msg/Float64`, 정규화 서보 위치 0..1)만 구독합니다.
- `ackermann_to_vesc`가 이미 적용한 `steering_angle_to_servo_gain`/`offset`을 다시 적용하지 않습니다. 이 두 값은 상위 VESC 변환기가 `vesc.yaml`에서 그대로 사용합니다.
- 노드는 `servo_min`/`servo_max`로 위치를 클램프한 뒤 `pulse_min_us + position * (pulse_max_us - pulse_min_us)` µs를 계산합니다.
- 기본값은 `vesc.yaml`의 `servo_min=0.15`, `servo_max=0.85`와 DAMVI SRX B200 실측 보정 `750..2250 µs`입니다. 따라서 실제 기본 출력은 `975..2025 µs`, 중앙은 `1500 µs`입니다. 정규화 `0.24`는 `1110 µs`입니다.
- USB CDC에는 LF로 끝나는 ASCII만 사용합니다. `HELLO\n` → `DAMVI_STEERING 1\n` 핸드셰이크 뒤 20 ms마다 `P1110\n` 같은 펄스 폭 명령을 보냅니다.
- **신호가 없거나 유효하지 않으면 중립 위치를 명령하지 않고 `OFF\n`을 보내 펄스 출력을 끕니다.** 첫 명령 전, NaN 입력, `command_timeout_s` 초과, 노드 종료/연결 해제가 모두 여기에 해당합니다. 펌웨어도 별도로 250 ms 무명령·USB 단절 시 출력을 끕니다.

## 파라미터 (`config/damvi_steering.yaml`, 모두 시작 시 고정)

| 파라미터 | 기본값 | 설명 |
|---|---:|---|
| `serial_port` | `auto` | DAMVI RP2350 CDC 포트. `auto`는 VID `2e8a`, PID `2350`인 장치가 정확히 하나일 때만 선택하며, 여러 개면 명시 지정을 요구합니다. |
| `servo_min` | `0.15` | 정규화 조향 하한. 브링업/런치에서 `vesc.yaml`의 같은 값을 전달받습니다. `0 <= min <= max <= 1` |
| `servo_max` | `0.85` | 정규화 조향 상한. `vesc.yaml`에서 전달됩니다. |
| `pulse_min_us` | `750` | 위치 0에 대응하는 펄스. B200 링크 분리 실측 시작값. `500 <= min < max <= 2500` |
| `pulse_max_us` | `2250` | 위치 1에 대응하는 펄스. B200 링크 분리 실측 끝값. |
| `command_timeout_s` | `0.25` | 유효한 조향 메시지가 이 시간 동안 없으면 `OFF`. 유한한 양수. |

보정값은 런타임 `ros2 param set` 대상이 아니며 YAML을 고친 뒤 노드를 재시작합니다. `pulse_min_us`/`pulse_max_us`를 바꾸면 `command_timeout_s`와 함께 `config/damvi_steering.yaml`을 수정하세요. 차량 장착 시 링크를 연결한 상태에서 기구 간섭이 없는 범위인지 확인해야 합니다. 노드는 ROS가 아닌 `std::chrono::steady_clock`과 20 ms 주기로 동작합니다.

## 빌드 / 테스트 (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
source /opt/ros/jazzy/setup.bash
cd damvi_ws
colcon build --packages-select damvi_steering
source install/setup.bash
colcon test --packages-select damvi_steering --event-handlers console_direct+
colcon test-result --verbose
```

의존성은 `rclcpp`, `std_msgs`, `rcl_interfaces`, 빌드 도구 `ament_cmake`/`ament_cmake_gtest`, 런치 시 `f1tenth_stack`입니다. 시리얼은 POSIX termios를 직접 사용하므로 pyserial이 필요 없습니다. GoogleTest는 보정 매핑과 허용 범위를 검증합니다.

## 실행

```bash
# 단독 실행: vesc.yaml을 함께 읽어 servo_min/servo_max와 보정값을 적용
ros2 launch damvi_steering damvi_steering.launch.xml
ros2 launch damvi_steering damvi_steering.launch.xml serial_port:=/dev/ttyACM0

# 통합 브링업 (damvi/launch/bringup_launch.py를 수정)
ros2 launch damvi bringup_launch.py
ros2 launch damvi bringup_launch.py rp2350_steering_port:=/dev/serial/by-id/usb-RCV_Formula_Damvi_Steering_RP2350_...
ros2 launch damvi bringup_launch.py rp2350_steering_port:=''   # RP2350 브리지 비활성화
```

통합 브링업은 `steering_config`로 펄스 보정 YAML을, 기존 `vesc_config`를 그대로 `damvi_steering_node`에 넘깁니다. `damvi/package.xml`에 `damvi_steering` 실행 의존성을 추가했습니다.

## 부팅·연결 상태

펌웨어는 부팅 후 첫 유효 명령 전까지 GPIO15 LOW(OFF)이고 내장 LED만 흐린 녹색으로 켜집니다. 노드는 1초 핸드셰이크 제한과 1초 재연결 간격을 가지며, 연결 실패는 5초에 한 번만 경고합니다. `/dev/serial/by-id/` 이름이나 `/dev/ttyACM*` 경로를 `serial_port`/`rp2350_steering_port`로 지정할 수 있습니다.

이 브리지의 `OFF`는 **서보 위치 유지 명령이 아니라 펄스 신호 제거**입니다. 서보가 신호 상실 시 토크를 풀고 자유 회전하는지, 일정 위치를 유지하는지는 서보 모델에 따라 다릅니다.
