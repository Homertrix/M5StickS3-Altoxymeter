# M5StickS3 ENV Pro + Heart HAT CSV Logger

Firmware for an M5StickS3 that checks for both add-ons before logging:

- M5Stack ENV Pro Unit / BME688 on Port A
- M5Stack Heart Rate HAT / MAX30102 on the HAT I2C pins

The CSV is stored in internal flash through LittleFS at:

```text
/env_heart_log.csv
```

If the previous flash filesystem is corrupted or contains an incompatible format, the firmware formats the filesystem on first boot and recreates the CSV header.

## Build

This project is set up for PlatformIO.

```bash
pio run -e m5sticks3
pio run -e m5sticks3 -t upload
pio device monitor -b 115200
```

## Flashing

If you use PlatformIO upload, PlatformIO flashes the bootloader, partition table, and app at the correct offsets:

```bash
pio run -e m5sticks3 -t upload
```

If you use another flashing tool, use the merged image and flash it at offset `0x0`:

```text
m5sticks3-envpro-heart-full-flash.bin -> 0x0
```

Do not flash `.pio/build/m5sticks3/firmware.bin` at `0x0`; that file is only the application image and belongs at `0x10000` when flashing separate bootloader/partition/app files manually.

## Serial Commands

Open the serial monitor at `115200` baud.

- `d` dumps the CSV to Serial between `--- BEGIN CSV ---` and `--- END CSV ---`
- `e` erases the CSV and recreates the header

## Pause Logging

The firmware starts paused so warm-up readings are not recorded. Press Button A to start CSV logging, then press Button A again to pause or resume. Sensor readings and the display continue updating while paused, but no CSV rows are appended.

The firmware uses `M5.BtnA.isPressed()` in the main loop with non-blocking debounce. It does not read GPIO39 directly because GPIO39 is used by the StickS3 LCD SPI MOSI signal in the M5GFX StickS3 display profile.

## Display

The built-in screen uses the known-good StickS3 landscape rotation with a larger vertically stacked layout and simple drawn icons for heart rate, SpO2, altitude, and logging state.

![M5StickS3 Altoxymeter display screenshot](docs/screenshot.svg)

## Pin Notes

The firmware forces M5Unified's fallback board profile to `board_M5StickS3` and sets the display brightness explicitly. This avoids the ESP32-S3 default fallback profile being used if board auto-detection misses the StickS3.

The firmware also enables the M5StickS3 external 5V output before sensor initialization:

```cpp
M5.Power.setExtOutput(true);
```

This powers the Grove / Port A and Top HAT external 5V interfaces when no external 5V input supply is present.

The ENV Pro uses the M5StickS3 Port A I2C pins through M5HAL, so Arduino `Wire` remains available for the Top HAT:

```cpp
Wire.begin(9, 10);
```

The Heart Rate HAT uses Arduino `Wire` on the Top HAT I2C pins:

```cpp
Wire.begin(8, 0);
```

On startup, the serial monitor should show lines like:

```text
Detected board id: ...
ENV Pro initialized on Port A SDA=9 SCL=10.
Checking Top HAT MAX30102 at 0x57 SDA=8 SCL=0... found
Heart Rate HAT initialized on SDA=8 SCL=0.
```

## CSV Columns

```text
millis,heart_rate_bpm,heart_rate_valid,spo2_percent,spo2_valid,altitude_ft,pressure_hpa,temperature_c,humidity_percent,gas_ohms,ir,red
```

Heart rate uses the beat-detection rolling average style from M5Stack's MAX30102 HAT example. The firmware waits for multiple beat intervals before marking BPM valid, drains queued sensor samples each loop, and only falls back to the Maxim 100-sample heart-rate value after consistent plausible results. SpO2 requires a stable finger position and enough samples to fill the MAX30102 calculation buffer. Until then, the firmware logs `-1` with validity fields set to `0`.
