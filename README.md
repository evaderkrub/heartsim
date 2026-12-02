# heartsim — BLE heart rate monitor simulator

A FREE-WILi 2 app that pretends to be a Bluetooth LE chest-strap heart rate
monitor. Phones and fitness apps pair with it like a real sensor, while the
display shows a pulsing heart and a live ECG trace.

![heartsim running](docs/screenshots/heartsim-2-workout-bpm82.png)

Two halves, one UF2:

- **DISPLAY half** (`main.c`, built by wilibsp): simulates a heart and draws
  it — pulsing heart, big BPM readout, sweeping ECG (P-QRS-T per beat, PVCs in
  arrhythmia mode), RR interval, energy expended, battery, BLE link state.
- **ESP32 half** (`esp32/`, ESP-IDF 6.0+ project): a standard Bluetooth LE
  Heart Rate sensor that phones and fitness apps recognise.
  - 0x180D Heart Rate: 0x2A37 Measurement (notify; contact status, energy, RR
    intervals), 0x2A38 Body Sensor Location (chest), 0x2A39 Control Point
    (0x01 resets energy expended)
  - 0x180F Battery: 0x2A19 (read, notify)
  - 0x180A Device Information
  - Advertises as `HeartSim`, appearance 0x0341 (heart rate belt)

The ESP32's RGB LED flashes red on each beat (amber on a PVC beat); the
DISPLAY half holds its rail (RGB_LEDS, zone 10).

The halves talk over OneWili peer streams (protocol in the header of `main.c`).

## Controls

| Button | Action |
| --- | --- |
| grey | MODE: steady → workout (2-minute interval, +0..90 BPM) → arrhythmia |
| yellow / green | base BPM −5 / +5 (30..220) |
| blue | CONTACT: skin contact on/off (off sends 0 BPM, "contact not detected") |
| red | BLE: advertising/connection on/off |
| nav up/down, left/right | ±1, ∓10 BPM |
| OK / nav centre | reset energy expended |
| hold HOME 5 s / PAGE 5 s | exit / About |

Touching a bottom-row label does the same as its button. RTT bench commands:
`stats`, `bpm <n>`, `mode <0..2>`, `contact <0|1>`, `ble <0|1>`, `reset`.

## Getting the source

This folder is an app for [wilibsp](https://github.com/freewili/wilibsp).
Clone it into the BSP's `apps/` folder and add it to the BSP build:

```bash
git clone --recursive https://github.com/freewili/wilibsp.git
cd wilibsp
git clone https://github.com/evaderkrub/heartsim.git apps/heartsim
echo 'add_subdirectory(apps/heartsim)' >> CMakeLists.txt
```

## Build

```bash
# ESP32 half (needs ESP-IDF 6.0+; never `idf.py flash`)
cd apps/heartsim/esp32 && idf.py -B build -D IDF_TARGET=esp32c5 build && cd ../../..
# DISPLAY half with the ESP32 half bundled
cmake -B build -DFW2_ESP32_APP_heartsim="$PWD/apps/heartsim/esp32/build"
tools/fw build heartsim
tools/fw install-app build/apps/heartsim/heartsim.uf2
```

Starting the ESP32 half from a bundled UF2 needs MAIN/ESP32 firmware newer
than the current release (see `docs/app-esp32-bundle.md`). On released
firmware the DISPLAY half runs alone and shows "NO ESP32 HALF".

## Screenshots

| | |
| --- | --- |
| ![start](docs/screenshots/heartsim-1-start.png) | ![arrhythmia](docs/screenshots/heartsim-3-arrhythmia.png) |
| ![no contact, BLE off](docs/screenshots/heartsim-4-nocontact-bleoff.png) | ![phone connected](docs/screenshots/heartsim-9-phone-connected.png) |

## License

MIT, see [LICENSE](LICENSE).
