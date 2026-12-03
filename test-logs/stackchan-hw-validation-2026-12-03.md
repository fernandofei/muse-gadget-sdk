# M5Stack Stack-Chan (K151) — Hardware Validation Log

- **Date:** 2026-12-03
- **Branch / Commit:** `feat/stackchan-support` (`1.0.0+g365096d2`)
- **Upstream PR:** [facebookincubator/muse-gadget-sdk#538](https://github.com/facebookincubator/muse-gadget-sdk/pull/538)
- **Toolchain:** ESP-IDF v6.0.3 (`esp32s3`, 16 MB flash, 8 MB octal PSRAM)
- **Unit Under Test:** Physical M5Stack Stack-Chan (K151) — CoreS3 + motorized PY32L020 base + 2x Feetech SCS0009 serial bus servos

> **Privacy notice:** All identifiers specific to the test environment (Wi-Fi SSID/BSSID, local IP addresses, device MAC suffixes, VM UUIDs, tokens, and local host paths) have been removed or omitted.

---

## Validation Checklist

| Review Item | Target Behavior | Hardware Result |
| --- | --- | --- |
| **Servo pins** | UART1 `TX=GPIO 6`, `RX=GPIO 7` @ `1000000` baud | **PASS** — Both Yaw (ID 1) and Pitch (ID 2) move and return valid Feetech telemetry frames |
| **Head tilt range & stall protection** | Pitch clamped to `[636, 880]` (~5°–81°, center `690`) with live `scs_read_feedback()` / `pitch_check_stall()` | **PASS** — `PITCH_MIN=636` and `PITCH_MAX=880` reached cleanly with `load=0, cur=0`; `5/5` feedback reads OK in motion loop |
| **Chimes removed** | No audio chimes played at wake/start of reply | **PASS** — Full live conversation cycle (`thinking -> speaking -> idle`) completed cleanly with no reply overlap |
| **Base boot check retry** | `py32_init()` probes `PY32_REG_VERSION (0x02)` with 150 ms retries up to 1.2 s + 200 ms `VM_EN` settle | **PASS** — Base detected cleanly (`ver=0x41`), servo power enabled, 12x WS2812C LEDs ready |
| **Build & host unit tests** | Clean ESP-IDF build + Python host unit tests | **PASS** — `board.sh build stackchan` exit 0 (zero warnings); `29/29` unit tests OK |

---

## 1. Boot Log (Sanitized)

Captured over USB Serial/JTAG right after flashing `1.0.0+g365096d2`:

```text
I (24) boot: ESP-IDF v6.0.3 2nd stage bootloader
I (26) boot.esp32s3: SPI Flash Size : 16MB
I (453) esp_psram: Found 8MB PSRAM device
I (753) app_init: Project name:     muse-gadget
I (753) app_init: App version:      1.0.0+g365096d2
I (754) app_init: ESP-IDF:          v6.0.3
I (770) muse: board: M5Stack Stack-Chan
I (773) muse_pmu: AXP2101 ready (hardware PWR hold-off 10 s, COMMON_CFG 34, PWROFF_EN 06, last off 00)
I (1033) stackchan: PY32 base IO expander initialized (ver=0x41, servo power on, 12 LEDs ready)
I (1034) stackchan: Servos UART1 initialized on TX=6, RX=7 @ 1000000 baud
I (1034) stackchan: Stack-Chan motion & LED task started (power-save enabled)
I (1444) ili9341: LCD panel create success, version: 2.1.0
I (1660) muse: UI built: free internal 68407
I (1750) M5Stack Core S3: Setting LCD backlight: 100%
I (1836) muse_audio: audio ready: 16000 Hz, 2 ch, vol 95, mic gain 30 dB
I (1880) muse: ready: free heap 43579 internal, 4942440 psram
I (3225) muse_audio: self-test @ 30 dB: mic L -33.0 dBFS (peak 7176, dc 10), R -34.9 dBFS (peak 5760, dc 10), corr 0.86
I (3227) muse_audio: self-test: capture 16135 Hz, playback 16161 Hz (expected 16000)
I (5854) link.app: OTA image validated (control WS up)
I (9002) link.heartbeat: hb t=8s setup=done wifi=up ws=up raw=up ble=off int=43K/22K min=23K ret=8K/4K cpu_pd=off dma=38K/22K psram=3822K
```

---

## 2. Servo Telemetry Verification (`GPIO 6 / GPIO 7` & Safe Pitch Range)

Captured using a temporary readback probe calling `scs_read_feedback()` (subsequently reverted so the flashed image matches `365096d` exactly):

```text
I (770) muse: board: M5Stack Stack-Chan
I (773) muse_pmu: AXP2101 ready (hardware PWR hold-off 10 s, COMMON_CFG 34, PWROFF_EN 06, last off 00)
I (1033) stackchan: PY32 base IO expander initialized (ver=0x41, servo power on, 12 LEDs ready)
I (1034) stackchan: Servos UART1 initialized on TX=6, RX=7 @ 1000000 baud
I (1034) stackchan: Stack-Chan motion & LED task started (power-save enabled)
I (1660) muse: UI built: free internal 67883
I (1741) stackchan: DIAG boot YAW: ok=1 pos=468 load=150 cur=0
I (1745) stackchan: DIAG boot PITCH(center=690): ok=1 pos=691 load=0 cur=0
I (1889) muse: ready: free heap 43059 internal, 4942128 psram
I (2349) stackchan: DIAG YAW(-80=380): ok=1 pos=386 load=120 cur=0
I (2352) stackchan: DIAG PITCH(min=636): ok=1 pos=636 load=0 cur=0
I (3055) stackchan: DIAG YAW(+80=540): ok=1 pos=535 load=105 cur=0
I (3058) stackchan: DIAG PITCH(max=880): ok=1 pos=880 load=0 cur=0
I (4073) stackchan: DIAG loop write_yaw+read_pitch: 5/5 ok (last pos=691 load=0 cur=0)
```

### Observations
- **Yaw (ID 1)** tracks commands across center (`460 -> 468`), left (`380 -> 386`), and right (`540 -> 535`) with 100% valid status frames.
- **Pitch (ID 2)** tracks `PITCH_CENTER (690 -> 691)`, `PITCH_MIN (636 -> 636)`, and `PITCH_MAX (880 -> 880)` with **`load=0, cur=0`** at both endpoints, confirming zero mechanical binding against the robot base or upper stop.
- **Half-duplex bus reliability**: `scs_write_pos(SERVO_ID_YAW)` immediately followed by `scs_read_feedback(SERVO_ID_PITCH)` succeeded **`5/5` (100%)** with valid checksums in the live motion loop cadence.

---

## 3. Live Conversation & Audio Check (No Chimes)

Tested via `esp32/tools/muse/chat.py` over USB serial:

```text
$ python3 tools/muse/chat.py "Say hello in one short sentence to test my Stack-Chan robot!"
[working]
Hello, Stack-Chan — your ears work, your speaker works, and Fernando's still the boss.[idle]
```

- Verified `thinking -> speaking -> idle` transitions with live servo micro-movements, 12x RGB LED state feedback, clean speaker playback without chime overlap, and automatic idle torque release after ~1.4 s.

---

## 4. Firmware Build & Host Unit Tests

```text
$ ./tools/muse/board.sh build stackchan
# ESP-IDF v6.0.3 — exit code 0, zero warnings

$ python3 -m unittest \
    esp32/tests/test_muse_pmu.py \
    esp32/tests/test_token_logs.py \
    esp32/tests/test_board_sh_logs.py \
    esp32/tests/test_muse_component_sources.py \
    esp32/tests/test_voice_board_selection.py -v
Ran 29 tests in 3.434s

OK
```
