# DAMVI RP2350-Zero 조향

```text
/cmd_vel → /drive → ackermann_mux → ackermann_cmd → ackermann_to_vesc
                                                      ├─ commands/motor/speed → VESC → 구동 모터
                                                      └─ commands/servo/position → rp2350_steering → USB CDC → GP15 → 조향 서보
```

`rp2350_steering`은 VESC 드라이버와 같은 `commands/servo/position` 토픽의 `std_msgs/msg/Float64`를 구독합니다. 조향 서보의 신호선은 RP2350-Zero의 PCB에 `15`로 표시된 `GP15`에 연결합니다. 서보 전원은 제품 정격에 맞는 별도 전원에서 공급하고 서보와 보드의 GND를 공통으로 연결합니다. 서보가 3.3 V 신호를 인식하는지 사양을 확인하세요. [RP2350-Zero 핀맵](https://www.waveshare.com/wiki/RP2350-Zero)

## 펌웨어 설치 및 빌드

동봉 [UF2](rp2350_steering.uf2)는 Waveshare RP2350-Zero용 50 Hz 빌드입니다. BOOT 버튼을 누른 채 RESET 버튼을 눌렀다 떼고 BOOT를 놓습니다. 나타난 `RP2350` 드라이브에 UF2를 복사하면 보드가 USB 직렬 장치로 다시 열립니다. [Waveshare 설치 지침](https://www.waveshare.com/wiki/RP2350-Zero)

펌웨어가 부팅되면 GP16의 내장 RGB LED가 희미한 초록색으로 켜집니다. 이 LED는 부팅 상태를 표시하며 USB 연결이나 조향 명령의 수신 여부와 관계없이 켜져 있습니다.

Ubuntu에서 다시 빌드하려면 저장소 최상위 디렉터리에서 다음을 실행합니다.

```bash
sudo apt install git cmake build-essential gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-dev
git clone --branch 2.2.0 --depth 1 https://github.com/raspberrypi/pico-sdk.git ../pico-sdk
git -C ../pico-sdk submodule update --init --depth 1 lib/tinyusb
cmake -S firmware/rp2350_steering -B build/rp2350_steering \
  -DPICO_SDK_PATH="$(realpath ../pico-sdk)" -DCMAKE_BUILD_TYPE=Release
cmake --build build/rp2350_steering -j
```

산출물은 `build/rp2350_steering/rp2350_steering.uf2`입니다. 사용 중인 서보에 다른 주파수가 지정되어 있으면 CMake의 `-DSERVO_PWM_HZ=<Hz>`를 지정해 다시 빌드합니다. [Pico SDK 설치 안내](https://github.com/raspberrypi/pico-sdk#quick-start-your-own-project) · [picotool 빌드 안내](https://github.com/raspberrypi/picotool/blob/master/BUILDING.md)

## ROS 2 Jazzy 실행

기존 DAMVI ROS 워크스페이스에서 서브모듈과 의존성을 설치한 다음 패키지를 빌드합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to damvi
source install/setup.bash
```

DAMVI bringup은 조향 브리지를 시작하고 연결된 Pico USB CDC 포트가 하나면 자동으로 선택합니다. 하나로 특정할 수 없거나 포트를 고정하려면 `rp2350_steering_port`에 `/dev/serial/by-id/`의 보드 경로를 지정합니다. `rp2350_steering_port:=''`을 사용하면 브리지를 비활성화할 수 있습니다.

```bash
ros2 launch damvi bringup_launch.py
```

기존 bringup이 실행 중이면 브리지만 추가로 시작할 수 있습니다.

```bash
ros2 launch rp2350_steering steering.launch.py serial_port:=/dev/ttyACM0
```

두 런치 모두 `vesc_config:=/path/to/vesc.yaml`을 지원합니다. 브리지를 단독으로 실행하면서 별도 파일을 사용한다면 기존 VESC 노드에도 같은 파일을 지정하세요.

## 보정과 타임아웃

| `vesc.yaml` 파라미터 | `red_damvi` 기본값 | 적용 |
| --- | ---: | --- |
| `steering_angle_to_servo_gain` | `-0.52` | `ackermann_to_vesc`에서 각도(rad)를 정규화할 때 사용 |
| `steering_angle_to_servo_offset` | `0.50` | `ackermann_to_vesc`에서 중앙 위치를 설정 |
| `servo_min` | `0.15` | VESC 드라이버와 USB 브리지에서 조향 하한을 제한 |
| `servo_max` | `0.85` | VESC 드라이버와 USB 브리지에서 조향 상한을 제한 |

브리지는 상위 노드가 변환한 값을 `servo_min`과 `servo_max` 사이로 제한하고 `pulse_min_us + 위치 × (pulse_max_us - pulse_min_us)`로 펄스 폭을 구합니다. 조향 링크를 분리한 상태에서 B200이 부드럽게 움직인 `750–2250 µs`를 [ROS 노드 설정](https://github.com/rcv-formula/rp2350_steering/blob/main/config/steering.yaml)에 기본값으로 기록했습니다. 차량의 기본 제한 `0.15–0.85`를 적용하면 `975–2025 µs`가 출력되며, 0.50은 `1500 µs`입니다. 차량에 사용할 때는 링크를 연결한 상태에서 기구 간섭이 없는 조향 한계를 확인하세요.

보드에 맞춘 `pulse_min_us`, `pulse_max_us`, `command_timeout_s`는 같은 YAML에 아래 블록을 추가해 설정합니다. `servo_min`과 `servo_max`의 공통 설정은 기존 `/**` 블록을 편집하고, 변경 후 관련 노드를 다시 시작합니다.

```yaml
rp2350_steering:
  ros__parameters:
    pulse_min_us: 750
    pulse_max_us: 2250
    command_timeout_s: 0.25
```

새 조향 메시지가 기본 0.25초 동안 없거나 유효하지 않은 값을 받으면 브리지가 펄스 출력을 끕니다. 펌웨어도 USB 연결이 끊기거나 유효한 펄스 명령이 250 ms 동안 없으면 출력을 끕니다. 첫 명령이 오기 전과 USB 재연결 직후에도 GP15는 LOW를 유지합니다. 이 동작에서 서보가 현재 위치를 유지하는지는 서보 모델에 따라 다릅니다.

### USB 프로토콜

USB CDC에 LF(`\n`)로 끝나는 ASCII 프레임을 보냅니다. `HELLO`의 응답은 `DAMVI_STEERING 1`이며 조향 세션을 시작합니다. 이후 `P1500`은 1500 µs를 설정하고 `OFF`는 출력을 끕니다. `STATUS` 응답 `PWM 50 1500`은 주파수(Hz)와 PWM에 설정된 펄스 폭(µs)입니다. `PWM 50 0`은 출력이 꺼진 상태입니다. 이 응답으로 확인하는 것은 PWM 설정값입니다.
