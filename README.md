# Air-Quality Sensor Node — ESP32-C6

An unattended indoor air-quality station. A Seeed XIAO ESP32-C6 reads three I2C sensors plus its own
supply rail, averages everything over 10-minute windows, and posts the averages to ThingSpeak.

| Sensor | Measures | Sample interval | Samples / window |
|---|---|---|---|
| Bosch BME688 | temperature, humidity, pressure/altitude | 200 ms | ~3000 |
| Plantower PMSA003I | particulate counts | 1 s | ~600 |
| Sensirion SCD30 | CO₂ (NDIR) | ~2 s (sensor-paced) | ~300 |
| ESP32 ADC | supply-rail voltage | 200 ms | ~3000 |

## Design notes

- **Each sensor is sampled at its own fastest *useful* rate.** I measured these on the bench by
  timing each read call with `micros()`, then checked them against the datasheets:
  - The BME688's 150 ms gas-heater soak plus its conversion time sets a floor of about 200 ms.
  - The PMSA003I only emits a new frame about once a second, so reading faster just returns
    duplicates.
  - The SCD30 is never polled on a timer. The loop checks its data-ready flag, which is a single
    register read, and takes a sample only when the sensor has one.
- **Averaging instead of snapshots.** One 50 ms tick schedules everything, and each sensor feeds its
  own running accumulator. An upload sends the window's mean, not a single noisy reading.
- **Built to run headless.**
  - Wi-Fi connects with a timeout.
  - A failed upload keeps the window's data.
  - A software watchdog reboots the board after three missed windows (30 min) with no successful
    upload. The timeout is deliberately longer than one window, so an ordinary Wi-Fi hiccup doesn't
    reboot the board every cycle.
- **Sensor health flags.** Each sensor reports whether it initialized, and a dead sensor doesn't
  stop the others from uploading.

## Build

1. Arduino IDE with the ESP32 board package, board **XIAO_ESP32C6**.
2. Libraries: Adafruit BME680, Adafruit PM25 AQI, Sensirion I2C SCD30.
3. `cp air_quality_node/secrets.example.h air_quality_node/secrets.h` and fill in your Wi-Fi details
   and ThingSpeak write key.
4. Flash, then open Serial at 115200 to see live readings.
