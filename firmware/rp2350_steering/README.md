# damvi_steering_rp2350 — RP2350-Zero C++ servo steering firmware

Waveshare RP2350-Zero용 **C++17 Pico SDK 펌웨어**입니다. `src/main.cpp` 한 파일이 USB CDC 명령을 받아 GPIO15 서보 PWM과 GPIO16 내장 LED를 제어합니다.

## 하드웨어

- **서보 신호: PCB 마킹 `15` = GPIO15**. 하드웨어 PWM으로 펄스를 출력합니다. 서보 전원은 서보 정격에 맞는 별도 전원을 사용하고 RP2350과 GND를 공통 연결하세요. GPIO는 3.3 V 로직 신호만 출력합니다.
- **상태 LED: GPIO16 내장 WS2812**. Pico SDK `pico_status_led`로 부팅 시 흐린 녹색(`RGB 0x00,0x10,0x00`)으로 켜지며 USB 연결이나 명령 수신 여부와 무관하게 켜져 있습니다.
- **USB**: VID/PID `2e8a:2350`, 제조사 `RCV Formula`, 제품명 `Damvi Steering RP2350`인 CDC 장치입니다. `picotool info`에 GPIO15 `Steering servo PWM`, GPIO16 `Run indicator WS2812`가 표시됩니다.

## PWM과 안전 동작

- 기본 **50 Hz**. 카운터를 1 MHz(1틱=1 µs)로 설정하므로 50 Hz 주기는 20,000틱, wrap 19,999입니다. 명령의 펄스 폭(µs)을 그대로 비교 레지스터에 넣습니다.
- 주파수는 빌드 시 `-DSERVO_PWM_HZ=<Hz>`로 정할 수 있습니다. 기본 50, 허용 범위 25..333 Hz(최대 펄스 2500 µs보다 주기가 길도록 제한). 사용 서보의 정격 주파수를 확인해 재빌드하세요.
- 부팅 직후 출력 레벨 0이라 **펄스가 나가지 않습니다**. `OFF`도 같은 0% 듀티 상태로 GPIO15를 LOW로 유지합니다. 중립 펄스를 능동적으로 보내는 동작은 없습니다.
- 유효한 `Pxxxx` 명령 뒤 250 ms 동안 새 유효 명령이 없거나 USB가 분리되면 출력을 끕니다. USB 재연결 후에는 다시 `HELLO` 핸드셰이크를 해야 명령을 받습니다.
- 1초 하드웨어 워치독을 매 루프 갱신합니다. USB 송신 타임아웃은 2000 µs로 짧게 제한해 호스트가 USB를 읽지 않아도 제어 루프가 오래 막히지 않습니다. 루프는 1 ms sleep하며, 한 번에 최대 32바이트만 읽어 타임아웃 처리를 보장합니다.

## USB CDC ASCII 프로토콜

LF(`\n`)로 끝나는 짧은 ASCII 줄입니다. 바이너리·CRC·ACK·텔레메트리는 없습니다.

| 송신(host→RP2350) | 동작 / 응답 |
|---|---|
| `HELLO\n` | 핸드셰이크. 출력 OFF, 식별 상태로 전환, `DAMVI_STEERING 1\n` 응답 |
| `P1500\n` | `HELLO` 이후에만 수락. 4자리 펄스 폭이 500..2500 µs이면 출력과 명령 시각 갱신 |
| `OFF\n` | 출력 OFF |
| `STATUS\n` | `PWM <주파수Hz> <설정된 펄스µs>\n` 응답. `PWM 50 0`은 출력 OFF |

잘못된 길이·문자·범위의 `P` 명령과 알 수 없는 줄은 무시합니다. 이 응답은 소프트웨어가 설정한 값이며 실제 파형을 계측한 값은 아닙니다. ASCII는 시리얼 터미널로 직접 디버깅하기 쉽지만, 호스트는 펌웨어가 명령을 실제 적용했는지 별도 피드백 없이 핸드셰이크와 쓰기 성공만으로 판단합니다.

## 빌드

요구 사항: Pico SDK 2.x(RP2350 지원, tinyusb 서브모듈 포함; 본 빌드 2.3.1), ARM GNU Toolchain(Cortex-M33, GCC 14.2.1), CMake ≥3.20, Ninja. `pico_status_led`의 WS2812 드라이버를 사용합니다.

```bash
git clone -b 2.3.1 --depth 1 --recurse-submodules --shallow-submodules https://github.com/raspberrypi/pico-sdk.git
export PICO_SDK_PATH=$PWD/pico-sdk
# ARM GCC bin 디렉터리를 PATH에 추가한 뒤 저장소 루트에서:
cmake -S firmware/rp2350_steering -B build/rp2350_steering -G Ninja \
      -DCMAKE_BUILD_TYPE=Release -DPICO_BOARD=waveshare_rp2350_zero
cmake --build build/rp2350_steering --parallel 8
# 다른 서보 주파수가 필요하면 예: -DSERVO_PWM_HZ=333 (50 Hz 기본값은 지정 생략)
```

산출물은 `build/rp2350_steering/damvi_steering_rp2350.uf2`(및 `.elf`, `.bin`, `.hex` 등)입니다. 커밋된 `prebuilt/`는 Pico SDK 2.3.1, 보드 `waveshare_rp2350_zero`, Release, v1.1.0으로 빌드한 결과입니다.

- UF2 포함 파일 체크섬: `prebuilt/SHA256SUMS`
- UF2 SHA-256: `43ed51f67037aafded6b2537ebff5900e520dc3895bc0778c1343670b56cde2d`

## 플래시 (보드 접근 권한이 있는 경우)

1. RP2350-Zero의 `BOOT` 버튼을 누른 채 `RESET`을 짧게 누르거나 `BOOT`을 누른 상태에서 USB를 재연결합니다.
2. 열린 `RP2350`/`RPI-RP2` 드라이브에 `prebuilt/damvi_steering_rp2350.uf2`를 복사합니다. 자동으로 플래시·재부팅됩니다.
3. 또는 BOOTSEL 상태에서 `picotool load -v -x firmware/rp2350_steering/prebuilt/damvi_steering_rp2350.uf2`.

이 작업 세션에서는 사용자 지시에 따라 보드에 접근하지 않았으므로, 커밋된 펌웨어는 빌드·검증만 완료된 상태이며 실제 보드 설치와 실서보 구동은 아직 하지 않았습니다.
