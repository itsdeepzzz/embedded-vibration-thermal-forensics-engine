# Embedded Vibration & Thermal Forensics Engine

i built this project for my embedded/ECE portfolio because i wanted to go past basic blink/sensor demos and actually see what happens *before* and *after* a fault in a machine. the idea is simple: keep a rolling history of sensor data (`200 Hz` in my desktop test), watch for shocks/heat/sensor drops, latch a safe cutoff state, and dump a CSV so i can inspect it later.

## how the files fit together
- `ring_buffer.hpp` — fixed `128`-sample circular buffer (`0.64 s` at `200 Hz`). no `malloc`/heap growth after start, overwrites oldest data in `O(1)`.
- `dsp_anomaly.hpp` — checks vibration RMS, recent peak/crest factor, `dT/dt`, and invalid/`NaN` readings to pick a state (`NORMAL`, `WARNING`, `FAULT_CAPTURED`, `SENSOR_FAULT`).
- `embedded_hal.hpp` — my mock hardware boundary (`onDmaIrqSample`, `applySafeOutput` latching `CUTOFF`, watchdog feed hooks) so the math isn't glued to one chip.
- `main.cpp` — runs 5 scenarios (`NORMAL`, `IMPULSE_SHOCK`, `BEARING_DRIFT`, `THERMAL_SPIKE`, `SENSOR_DROPOUT`), measures per-step time, and writes CSVs.

## what actually worked vs what broke when i ran it
- `NORMAL` stayed clean (`0` triggers, `NOMINAL`).
- `IMPULSE_SHOCK` triggered and saved pre + post samples (`CUTOFF`).
- `BEARING_DRIFT` did **not** trigger in my baseline run — slow wear is still a blind spot for simple thresholds.
- `max_us` spiked above `5000 us` (`5 ms` at `200 Hz`) on my Windows/OneDrive laptop, which shows host OS jitter, not hard real-time proof.
- `feedWatchdog()` logic in the harness still needs stricter separation from fault states on real silicon.

## assumptions & notes
- gravity removal uses `|sqrt(ax^2+ay^2+az^2) - 9.81|` (fine for quick tests, not full IMU calibration).
- `STM32F446RE` parts here are HAL-style hooks/stubs; the live Wokwi demo uses an ESP32-style proxy because full `STM32` + `IWDG` pin sim isn't what i tested on hardware yet.

## next things i want to implement:
1. add spectral/band features for slow bearing drift.
2. test real concurrency/locking before putting `onDmaIrqSample` inside a real ISR.

## Live Wokwi Simulation (ESP32 Proxy)
- Interactive simulation: [Open Wokwi ESP32 Demo](https://wokwi.com/projects/483960470980305921)
- What to test: rotate the potentiometer past threshold or press `DROP` to verify `CUTOFF` latching and `wdg` freeze (`678` in my run)[cite: 14, 17, 18].
