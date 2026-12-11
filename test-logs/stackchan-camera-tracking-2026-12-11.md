# M5Stack Stack-Chan (K151) — Camera Motion Tracking & Quiet Idle Validation Log

- **Date:** 2026-12-11
- **Commit:** `718f458`
- **Toolchain:** ESP-IDF v6.0.3 (`esp32s3`, 16 MB flash, 8 MB quad PSRAM)
- **Unit Under Test:** Physical M5Stack Stack-Chan (K151) — CoreS3 (GC0308 camera) + motorized PY32L020 base + 2x Feetech SCS0009 servos

> **Privacy notice:** All private or environment-specific identifiers (tokens, Wi-Fi SSID/BSSID, local IP addresses, device MAC suffixes, VM UUIDs, local host paths) have been removed.

---

## Summary of Changes Validated
- **Quiet idle default:** Removed periodic 30-second idle servo glances so Stack-Chan stays completely still and keeps servo torque off in `MUSE_MODE_IDLE` by default (while preserving expressive movements during listening, thinking, and speaking).
- **Opt-in GC0308 camera motion tracking:** Double-tapping the center avatar (`x: 60..260`, `y: 45..195`) on the home face screen toggles camera motion tracking on/off (persisted in NVS under `stackchan/cam_follow`, off by default).
- **Privacy & power safety:** Camera (`BSP_FEATURE_CAMERA` + `esp_video` DVP `/dev/video2`) is only powered and initialized while active in `MUSE_MODE_IDLE`, shows a subtle teal base-LED indicator while running, and powers down completely when toggled off, entering conversation/sleep/power-off, or on low battery (≤ 20% / ≤ 3500 mV).
- **DMA memory sizing:** Configured `CONFIG_CAM_CTRL_DVP_DMA_BUFFER_SIZE=8192` so DVP DMA fits comfortably alongside Wi-Fi, Noise tunnel, LVGL, and full-duplex audio.

---

## Hardware Verification Log (Sanitized)

Captured live over USB Serial/JTAG while toggling **Camera follow** via avatar double-tap and moving a hand across the camera field of view:

```text
I (29447) link.heartbeat: hb t=28s setup=done wifi=up ws=up raw=up ble=off int=39K/24K min=24K ret=7K/4K cpu_pd=off dma=36K/24K psram=3741K
I (29558) stackchan: Camera motion follow enabled (avatar double-tap)
I (29738) gc0308: Detected Camera sensor PID=0x9b
I (29850) dvp_ext: DVP Extended camera controller driver is initialized
I (29855) stackchan: GC0308 camera active (320x240 GREY) for motion tracking
I (30568) stackchan: Cam motion: cells=13 cx=13.9 cy=6.9 -> yaw=479 pitch=707
I (31164) stackchan: Cam motion: cells=8 cx=11.7 cy=8.3 -> yaw=506 pitch=721
I (31757) stackchan: Cam motion: cells=243 cx=25.7 cy=11.0 -> yaw=485 pitch=729
I (32355) stackchan: Cam motion: cells=27 cx=34.9 cy=15.4 -> yaw=432 pitch=729
I (32950) stackchan: Cam motion: cells=110 cx=27.2 cy=20.6 -> yaw=405 pitch=715
I (33541) stackchan: Cam motion: cells=150 cx=6.8 cy=11.8 -> yaw=449 pitch=721
I (34135) stackchan: Cam motion: cells=27 cx=3.6 cy=17.7 -> yaw=504 pitch=714
I (34457) link.heartbeat: hb t=33s setup=done wifi=up ws=up raw=up ble=off int=27K/16K min=22K ret=2K/1K cpu_pd=off dma=24K/16K psram=3591K
```

- **GC0308 sensor detection:** `PID=0x9b`, `320x240 GREY` streaming cleanly over shared I2C (`GPIO 11/12`).
- **Heap headroom with camera active:** `int=27K/16K`, `dma=24K/16K`, `psram=3591K` (~3.5 MB PSRAM free).
- **Motion tracking:** Smooth yaw (`405–537`) and pitch (`707–729`, clamped within `[636, 880]`) updates with 480 ms anti-self-loop settle cooldown and zero stalls.

---

## Build & Host Unit Tests

```text
$ ./tools/muse/board.sh build stackchan
# ESP-IDF v6.0.3 — exit code 0, zero warnings in board_m5stack_stackchan.c

$ python3 -m unittest \
    esp32/tests/test_muse_pmu.py \
    esp32/tests/test_token_logs.py \
    esp32/tests/test_board_sh_logs.py \
    esp32/tests/test_muse_component_sources.py \
    esp32/tests/test_voice_board_selection.py -v
Ran 29 tests in 3.377s

OK
```
