# damvi_steering — ROS 2 Jazzy C++ steering bridge

`red_damvi`의 기존 구동 경로에서 **조향 명령만** 분리해 RP2350-Zero USB-CDC 액추에이터로 전달하는 C++17 ROS 2 Jazzy 패키지입니다. 모터 속도/전류 명령과 VESC 시리얼 경로는 건드리지 않습니다.

```
/cmd_vel (Twist)
  -> f1tenth_stack/drive_publisher -> /drive
  -> ackermann_mux -> AckermannDriveStamped
  -> vesc_ackermann/ackermann_to_vesc
       normalized = steering_angle_to_servo_gain * steering_angle + steering_angle_to_servo_offset
  -> commands/servo/position (std_msgs/Float64, VESC로 들어가던 조향 토픽)
       |
       +--[기존]--> vesc_driver -> VESC fail-safe 수신 (모터/서보 출력)
       |
       +--[신규]--> damvi_steering_node (C++) --USB CDC binary frame--> RP2350-Zero GPIO15 PWM --> 서보
```

## 무엇을 하는가

- 기본 구독 토픽: `/commands/servo/position` (`std_msgs/msg/Float64`)
  - `ackermann_to_vesc`가 이미 정규화한 VESC 서보 위치(0.0~1.0, 0.5 중립)입니다.
  - 기본 모드에서는 `servo_min`/`servo_max`로 클램프한 뒤 RP2350으로 전송합니다. `steering_angle_to_servo_gain/offset`은 업스트림에서 이미 적용됐으므로 **두 번 적용하지 않습니다**.
- 선택 모드: `input_mode: steering_angle`
  - `ackermann_msgs/msg/AckermannDriveStamped`의 `drive.steering_angle`만 사용하고 `speed`는 무시합니다.
  - 노드가 `gain * angle + offset`을 직접 적용합니다. `ros2 param set`으로 gain/offset을 실시간 조정하면 다음 heartbeat부터 즉시 반영됩니다.
- RP2350 전송: 설정 프레임(`SET_CONFIG`)을 보내고 펌웨어 ACK를 확인한 뒤에만 `SET_STEER`를 50 Hz로 전송합니다. 프레임은 CRC-16/CCITT-FALSE로 보호됩니다.
- 안전 동작:
  - 펌웨어는 부팅 즉시 중립(기본 1500 µs) PWM을 출력하고, 내장 WS2812 LED를 녹색으로 켭니다.
  - 업스트림 입력이 `command_timeout_s` 동안 없으면 노드가 중립을 지령합니다. `0`이면 마지막 명령을 유지합니다.
  - USB/노드가 끊겨 `servo_timeout_ms` 동안 유효한 프레임이 없으면 펌웨어가 스스로 중립으로 복귀합니다. `0`이면 펌웨어 타임아웃 비활성화.
  - 잘못된 CRC/버전/길이/비유한 값은 거부합니다. 잘못된 설정은 원자적으로 거부되어 이전 설정과 출력이 유지됩니다.

## C++ 소스 구성

| 파일 | 역할 |
|---|---|
| `include/damvi_steering/steering.hpp`, `src/steering.cpp` | VESC/red_damvi와 동일한 조향 캘리브레이션, 클램프, 펄스 변환 (ROS 비의존 순수 C++17) |
| `include/damvi_steering/protocol.hpp`, `src/protocol.cpp` | RP2350 펌웨어와 동일한 바이너리 프레임 인코더/스트림 파서 |
| `include/damvi_steering/serial_link.hpp`, `src/serial_link.cpp` | POSIX 논블로킹 시리얼(`/dev/ttyACM*`), USB VID/PID 자동 탐색, `socket://host:port` 벤치 전송 |
| `src/steering_node.cpp` | `rclcpp` 노드: 구독, 파라미터 동적 튜닝, USB 링크 상태머신, 텔레메트리 발행 |
| `test/test_steering.cpp`, `test/test_protocol.cpp` | GoogleTest 17개 테스트 |

패키지 런타임/테스트 코드는 모두 C++이며 Python 런타임 의존성이 없습니다. 런치 파일은 ROS 2 XML 형식입니다.

## 빌드 / 테스트 (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
source /opt/ros/jazzy/setup.bash
cd ~/damvi_ws
rosdep install --from-paths damvi_steering -i -y --rosdistro jazzy
colcon build --packages-select damvi_steering --symlink-install
source install/setup.bash
colcon test --packages-select damvi_steering --event-handlers console_direct+
colcon test-result --verbose
```

의존성: `rclcpp`, `std_msgs`, `rcl_interfaces`, `ackermann_msgs`, `ament_cmake`, `ament_cmake_gtest`. 시리얼 접근은 POSIX termios만 사용하므로 `libserialport`/`pyserial`이 필요 없습니다.

## 실행

단독 실행:

```bash
ros2 launch damvi_steering damvi_steering.launch.xml
# 또는
ros2 run damvi_steering damvi_steering_node --ros-args \
  --params-file $(ros2 pkg prefix damvi_steering)/share/damvi_steering/config/damvi_steering.yaml
```

통합 브링업(이 브랜치에서 수정됨): `damvi/launch/bringup_launch.py`가 `damvi_steering_node`를 함께 실행합니다.

```bash
ros2 launch damvi bringup_launch.py
# RP2350 조향 노드 비활성화(기존 VESC 서보 출력만 사용):
ros2 launch damvi bringup_launch.py use_rp2350_steering:=false
# 별도 파라미터 파일:
ros2 launch damvi bringup_launch.py steering_config:=/abs/path/damvi_steering.yaml
```

USB 포트는 기본 `serial_port: auto`로 VID `2e8a`, PID `2350`인 장치를 찾습니다. udev by-id 이름(`Damvi_Steering_RP2350`) 또는 `/sys/class/tty/ttyACM*/device`의 VID/PID를 사용합니다. 명시 지정 예: `/dev/ttyACM0`, `COM3`(Windows 네이티브는 대상 아님), `socket://127.0.0.1:5555`(벤치/브리지).

## 파라미터 — red_damvi VESC 설정과 동일한 이름/기본값

`config/damvi_steering.yaml` 참고. `steering_angle_to_servo_gain`, `offset`, `servo_min`, `servo_max`는 `f1tenth_stack/config/vesc.yaml`과 같은 키/값입니다. 펄스/주파수 기본값은 VESC 펌웨어 `conf_general.h`의 `SERVO_OUT_PULSE_MIN_US=1000`, `MAX_US=2000`, `RATE_HZ=50`과 같습니다.

| 파라미터 | 기본값 | 설명 / 허용 범위 |
|---|---:|---|
| `input_mode` | `servo_position` | `servo_position`(VESC-bound 토픽) 또는 `steering_angle`(직접 Ackermann) — 시작 시 고정 |
| `servo_position_topic` | `commands/servo/position` | 기본 구독 토픽 — 시작 시 고정 |
| `ackermann_topic` | `ackermann_cmd` | angle 모드 구독 토픽 — 시작 시 고정 |
| `steering_angle_to_servo_gain` | `-0.52` | `ackermann_to_vesc`와 동일 식. angle 모드에서만 노드가 적용, 런타임 튜닝 가능 |
| `steering_angle_to_servo_offset` | `0.50` | 위와 동일. 런타임 튜닝 가능 |
| `servo_min` | `0.15` | 정규화 서보 위치 하한, `[0,1)`. 런타임 튜닝 가능 |
| `servo_max` | `0.85` | 정규화 서보 위치 상한, `(0,1]`. 런타임 튜닝 가능 |
| `neutral_position` | `0.50` | 중립 위치, `[servo_min, servo_max]` 안이어야 함. 런타임 튜닝 가능 |
| `pwm_frequency_hz` | `50` | 서보 PWM 주파수, 정수 `40..400`. 런타임 튜닝 가능 |
| `pulse_min_us` | `1000` | 정규화 0→최소 펄스, 정수 `500..2500`. 런타임 튜닝 가능 |
| `pulse_max_us` | `2000` | 최대 펄스, 정수 `500..2500`, `pulse_min < pulse_max`, 듀티 ≤95%. 런타임 튜닝 가능 |
| `servo_timeout_ms` | `500` | 펌웨어 USB 워치독(ms), 정수 `0..60000`, 0=비활성. 런타임 튜닝 가능 |
| `command_timeout_s` | `0.5` | 업스트림 입력 무입력 시 중립까지 시간, `0..60`, 0=마지막 유지. 런타임 튜닝 가능 |
| `command_rate_hz` | `50.0` | 노드→RP2350 heartbeat/명령 주기, `1..200` — 시작 시 고정 |
| `serial_port` | `auto` | `auto` 또는 장치 경로/URL — 시작 시 고정 |
| `serial_baudrate` | `115200` | USB CDC 논리 라인레이트(실제 USB 전송률과 무관) — 시작 시 고정 |

기본 한계에서 `servo_min=0.15 → 1150 µs`, `neutral 0.5 → 1500 µs`, `servo_max=0.85 → 1850 µs`이며, 들어온 정규화 값이 0 미만/1 초과여도 `[servo_min, servo_max]`로 클램프됩니다. 예: angle 모드 `+0.5 rad → -0.52*0.5+0.5 = 0.24 → 1240 µs`.

런타임 튜닝 예:

```bash
ros2 param set /damvi_steering_node servo_max 0.80
ros2 param set /damvi_steering_node pwm_frequency_hz 100
ros2 param set /damvi_steering_node servo_min 0.20
ros2 param set /damvi_steering_node steering_angle_to_servo_gain -0.60   # angle 모드
```

유효한 변경만 수락되며, 노드는 새 설정을 USB `SET_CONFIG`로 보내 펌웨어 ACK를 받은 후 새 설정으로 조향 프레임을 보냅니다. 잘못된 조합(예: `servo_min >= servo_max`, 중립이 범위 밖, 듀티 초과)은 거부되고 이전 값이 유지됩니다. 시작 시 고정 파라미터는 `ros2 param set`이 거부되며 재시작 후 반영됩니다.

## 피드백 토픽 (노드 private namespace, 기본 노드명 `/damvi_steering_node`)

- `/damvi_steering_node/applied_position` — `std_msgs/Float64`: 펌웨어가 실제 적용한 정규화 위치(클램프 후)
- `/damvi_steering_node/applied_pulse_us` — `std_msgs/UInt16`: 실제 적용 펄스 폭(µs)
- `/damvi_steering_node/failsafe_active` — `std_msgs/Bool`: 펌웨어 링크 워치독 중립 상태(정상 프레임 수신 중에는 false)
- `/damvi_steering_node/link_ready` — `std_msgs/Bool`: 설정 ACK 후 링크 사용 가능 상태

펌웨어 텔레메트리의 `status_led_on` 플래그(내장 LED 점등) 여부는 노드 첫 텔레메트리 로그에 출력됩니다.

## red_damvi 연결 시 참고

이 브랜치의 `damvi/launch/bringup_launch.py`는 요청대로 `commands/servo/position`을 구독하는 C++ 노드를 기본으로 함께 실행합니다. 저장소에 기록된 업스트림 launch는 `ackermann_mux` 출력을 `ackermann_drive`로 리맵하지만 `ackermann_to_vesc`는 `ackermann_cmd`를 구독하므로, 실제 실행에서 `/commands/servo/position`에 메시지가 보이지 않는다면 업스트림 토픽 연결(리맵)을 확인하세요. 이 경우 노드의 선택 모드를 사용할 수 있습니다.

```bash
ros2 launch damvi_steering damvi_steering.launch.xml params_file:=/abs/path.yaml
# /abs/path.yaml: input_mode: "steering_angle", ackermann_topic: "ackermann_drive"
```

전체 브링업에서 선택 모드를 쓰려면 `steering_config` 인자로 별도 YAML을 넘기거나 `ros2 param set`(단, `input_mode`/`ackermann_topic`은 시작 시 고정) 대신 YAML을 사용하세요. 이 노드는 모터 토픽을 발행하지 않으므로 VESC 속도 제어 경로는 기존과 독립적으로 동작합니다.
