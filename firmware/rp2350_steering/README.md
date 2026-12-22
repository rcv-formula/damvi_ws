# damvi_steering_rp2350 — RP2350-Zero C++ servo steering firmware

`red_damvi`의 VESC-bound 조향 토픽을 USB로 받아 실제 서보용 PWM을 만드는 **C++17 Pico SDK 펌웨어**입니다. 대상 보드는 `waveshare_rp2350_zero`(RP2350A, 4 MB flash)입니다.

## 담당 범위 / 배선

- **서보 신호: PCB 마킹 `15` → GPIO15 → PWM slice 7, channel B**. 펌웨어가 이 핀에 서보 펄스를 하드웨어 PWM으로 지속 출력합니다.
- **상태 LED: 내장 WS2812 RGB, GPIO16**. Pico SDK `pico_status_led`로 부팅 시 점등합니다. 현재 색은 녹색 계열(`RGB 0x00,0x60,0x18`)이며 텔레메트리 flags의 `STATUS_LED_ON` 비트(bit4)로도 상태를 보고합니다.
- **USB: RP2350 USB-C**. USB CDC(`stdio_usb`)만 사용하며 UART는 비활성화합니다. VID/PID `2e8a:2350`, 제조사 `RCV Formula`, 제품명 `Damvi Steering RP2350`.
- 서보 전원은 서보 규격에 맞는 외부 전원을 사용하고 RP2350과 GND를 공통으로 연결하세요. GPIO는 로직 신호만 출력합니다. 모터 드라이버(VESC) 제어는 이 펌웨어의 범위가 아닙니다.

## 출력 사양 (VESC `pwm_servo.c`와 동일)

- 기본 주파수 **50 Hz** (VESC `SERVO_OUT_RATE_HZ=50`). clk_sys 150 MHz에서 PWM 분주 100 → 카운터 1.5 MHz(틱 0.667 µs), 주기 30,000틱, wrap 29,999.
- 기본 펄스 범위 **1000–2000 µs** (VESC `SERVO_OUT_PULSE_MIN_US/MAX_US`), 중립 1500 µs.
- 정규화 위치 `p`는 `[servo_min, servo_max]`로 클램프 후 `pulse = pulse_min_us + p*(pulse_max_us - pulse_min_us)` µs로 선형 변환합니다. 기본 `servo_min=0.15`, `servo_max=0.85` → 1150–1850 µs.
- `pwm_frequency_hz` 변경 시 분주 100을 유지한 채 wrap을 재계산하고 slice를 재구성합니다. 정수 틱 반올림 때문에 333 Hz 같은 값은 실제 주파수가 미세하게 근사됩니다(예: 1500000/4505 ≈ 332.96 Hz). 50/40/100/200/400 Hz는 정확한 정수 틱입니다.

## C++ 소스 구성

| 파일 | 역할 |
|---|---|
| `include/damvi_steering/steering.hpp`, `src/steering.cpp` | 순수 C++ 설정 검증/클램프/펄스·틱 계산. SDK 비의존 |
| `include/damvi_steering/protocol.hpp`, `src/protocol.cpp` | CRC-16/CCITT-FALSE, 프레임 인코더, incremental `Parser` 클래스. SDK 비의존 |
| `src/main.cpp` | `ServoActuator` 클래스: PWM/status LED 초기화, USB CDC RX/TX, 설정 적용, 중립 failsafe, 100 ms 텔레메트리 |
| `tests/test_steering.cpp`, `tests/test_protocol.cpp` | 호스트 C++17 단위 테스트 (GoogleTest 불필요, 자체 체크) |
| `prebuilt/` | 빌드 완료된 `.uf2`, `.elf`, `.bin`, `.hex` 및 SHA-256 |

애플리케이션 소스는 모두 `.cpp`/`.hpp`이며 C++17로 컴파일됩니다. Pico SDK 자체의 C 시작 코드/드라이버는 링크만 됩니다.

## 빌드

요구 사항: Pico SDK 2.x(RP2350 지원; 본 빌드 2.3.1, tinyusb 서브모듈 포함), ARM GNU Toolchain(Cortex-M33, 본 빌드 xPack GCC 14.2.1), CMake ≥3.13, Ninja. Pico SDK 2.x는 `pico_status_led`(WS2812)와 RP2350 PWM API를 사용합니다.

```bash
# Pico SDK 예 (tinyusb 서브모듈 포함)
git clone -b 2.3.1 --depth 1 --recurse-submodules --shallow-submodules https://github.com/raspberrypi/pico-sdk.git
export PICO_SDK_PATH=$PWD/pico-sdk
# ARM GCC bin 디렉터리를 PATH에 추가

cmake -S firmware/rp2350_steering -B build/rp2350_steering -G Ninja \
      -DCMAKE_BUILD_TYPE=Release -DPICO_BOARD=waveshare_rp2350_zero
cmake --build build/rp2350_steering --parallel 8
```

생성물: `build/rp2350_steering/damvi_steering_rp2350.uf2`(및 `.elf`, `.bin`, `.hex`, `.dis`, `.map`). 본 저장소의 검증된 바이너리는 `prebuilt/`에 커밋되어 있습니다. 빌드는 재현 가능하며 `prebuilt/SHA256SUMS`로 무결성을 확인할 수 있습니다.

### 호스트 단위 테스트

```bash
g++ -std=c++17 -Wall -Wextra -Wpedantic -Ifirmware/rp2350_steering/include \
    firmware/rp2350_steering/tests/test_steering.cpp firmware/rp2350_steering/src/steering.cpp \
    -o /tmp/test_steering && /tmp/test_steering
g++ -std=c++17 -Wall -Wextra -Wpedantic -Ifirmware/rp2350_steering/include \
    firmware/rp2350_steering/tests/test_protocol.cpp firmware/rp2350_steering/src/protocol.cpp \
    -o /tmp/test_protocol && /tmp/test_protocol
```

## 플래시 방법 (보드 접근 권한이 있는 경우)

1. **BOOTSEL 진입 (가장 확실한 방법)**: RP2350-Zero의 `BOOT` 버튼을 누른 상태에서 `RESET`을 짧게 누르거나, `BOOT`을 누른 채 USB를 다시 연결합니다. RP2350 부트롬이 USB 대용량 저장소(RPI-RP2/RP2350 드라이브)로 열립니다.
2. **UF2 복사**: `prebuilt/damvi_steering_rp2350.uf2`를 열린 드라이브 루트로 복사하면 자동으로 플래시되고 재부팅됩니다.
3. 또는 장치가 BOOTSEL에 있고 `picotool`이 설치된 경우:

   ```bash
   picotool load -v -x firmware/rp2350_steering/prebuilt/damvi_steering_rp2350.uf2
   picotool reboot -u   # 펌웨어가 실행 중일 때 다음 업데이트를 위한 BOOTSEL 재진입(지원되는 경우)
   ```

4. 확인: 장치가 VID/PID `2e8a:2350`, 제품 문자열 `Damvi Steering RP2350`인 CDC 장치로 열거되고 `/dev/serial/by-id/*Damvi_Steering_RP2350*`(Linux)가 생깁니다. ROS 2 노드를 실행하면 첫 텔레메트리에서 `firmware v1.0`, `status_led_on=true`, 50 Hz/1000–2000 µs 설정이 확인됩니다.

> 주의: 임의의 기존 펌웨어가 USB 제어 요청에 응답하지 않는 경우 소프트웨어 재부팅 요청만으로는 BOOTSEL에 진입하지 않을 수 있습니다. 위 물리적 BOOT+RESET(또는 BOOT 누른 채 전원/USB 재연결)가 표준 복구 방법입니다. 이 브랜치의 작업 세션에서는 보드 설치가 완료되지 않았고, 최종 바이너리는 `prebuilt/`에만 있습니다.

## USB CDC 프로토콜 (리틀 엔디언)

프레임: `SOF0=0xA5 | SOF1=0x5A | version=0x01 | type(u8) | seq(u16) | length(u16) | payload[length] | crc16(u16)`. CRC-16/CCITT-FALSE(poly 0x1021, init 0xFFFF)를 `version..payload`에 대해 계산합니다. 최대 payload 64바이트.

| type | 방향 | payload | 설명 |
|---|---|---|---|
| `0x01 SET_STEER` | host→RP2350 | `float32 position` (4 B) | 정규화 서보 위치. 유한값만 허용, 클램프 후 펄스 적용. ACK 및 유효 프레임 타이머 갱신 |
| `0x02 SET_CONFIG` | host→RP2350 | `u16 pwm_frequency_hz, u16 pulse_min_us, u16 pulse_max_us, u16 servo_timeout_ms, f32 servo_min, f32 servo_max, f32 neutral_position` (20 B) | 전체 설정 검증 후 원자적 적용, ACK. 실패 시 이전 설정 유지 |
| `0x03 PING` | host→RP2350 | 없음 | 상태 ACK |
| `0x81 ACK` | RP2350→host | `u8 acked_type, u8 status, u16 applied_pulse_us, f32 applied_position, u16 pwm_frequency_hz, u8 flags, u8 reserved` (12 B) | 요청 seq를 그대로 echo |
| `0x82 TELEMETRY` | RP2350→host | `u32 uptime_ms, u8 flags, u8 last_error, u16 fw_version, u16 applied_pulse_us, f32 applied_position, f32 servo_min, f32 servo_max, f32 neutral_position, u16 pwm_frequency_hz, u16 pulse_min_us, u16 pulse_max_us, u16 servo_timeout_ms, u32 good_frames, u32 crc_errors` (42 B) | 100 ms 주기 상태 |

상태 코드: `0 OK`, `1 ERR_LENGTH`, `2 ERR_VALUE`, `3 ERR_CONFIG`, `4 ERR_UNSUPPORTED`.
flags: bit0 `OUTPUT_ENABLED`, bit1 `FAILSAFE_ACTIVE`, bit2 `STEER_RECEIVED`, bit3 `USB_CONNECTED`, bit4 `STATUS_LED_ON`.

설정 검증 범위(펌웨어/ROS 노드 동일):

- `pwm_frequency_hz`: 정수 40–400 Hz
- `pulse_min_us`, `pulse_max_us`: 정수 500–2500 µs, `min < max`, 최대 듀티 ≤95% (`pulse_max_us * freq * 1000 <= 950 * 1e6`)
- `servo_min`, `servo_max`, `neutral_position`: 유한값, `0 <= servo_min < servo_max <= 1`, `servo_min <= neutral_position <= servo_max`
- `servo_timeout_ms`: 정수 0–60000 (0은 펌웨어 자동 중립 비활성화)

## 시작/안전/실패 동작

- `main()`은 USB 초기화보다 먼저 `ServoActuator::beginHardware()`를 호출해 PWM과 LED를 즉시 구동합니다. 호스트가 없어도 서보는 중립 펄스로 유지됩니다.
- 유효한 `SET_STEER`를 한 번도 받지 못했거나, 마지막 유효 명령 후 `servo_timeout_ms`(기본 500 ms)가 지나면 `FAILSAFE_ACTIVE`가 되고 중립 `neutral_position`을 출력합니다. USB 케이블 분리나 노드 종료도 같은 경로로 중립 복귀합니다.
- `SET_STEER`가 다시 유효하게 들어오면 failsafe 해제 후 즉시 반영합니다.
- `SET_CONFIG`로 주파수가 바뀌면 PWM을 재구성한 뒤 현재 유효 목표(명령 중이면 마지막 요청을 새 한계로 클램프, failsafe면 새 중립)를 재적용합니다. 한계/중립/펄스만 바뀌면 카운터를 유지하면서 목표만 재적용합니다.
- 수신 버퍼가 넘쳐도 루프당 최대 512바이트만 읽어 failsafe 마감 시간을 보장합니다. CRC 오류는 `crc_errors`로 누적됩니다.

## 빌드 산출물 정보 (커밋된 `prebuilt/`)

- 애플리케이션: `damvi_steering_rp2350` v1.0, Pico SDK 2.3.1, board `waveshare_rp2350_zero`, ARM Secure, Release, GCC 14.2.1 (2024-11-19)
- ELF 링크 확인: `status_led_init`, `colored_status_led_set_on_with_color`, `ws2812_program`, `stdio_usb_init`, `damvi::protocol::Parser::feed` 포함
- UF2 SHA-256: `7C8C22A7E6AC3F7D986DA2DD2C42F893BAA924824CE06C55887CE88E4A904108`
