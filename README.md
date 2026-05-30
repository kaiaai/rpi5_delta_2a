# rpi5_delta_2a

Read distance data from a **3irobotix Delta-2A** 2D LiDAR on a Raspberry Pi 5 (or
Pi 4) in Python — including spinning its motor, which the Delta-2A can't do itself.

Like the Xiaomi LDS02RR, the Delta-2A has no onboard motor controller: it only
spins, and only streams data, while the host holds it at about **6 Hz**. An adapter
circuit takes a `MOT_EN` PWM input and drives the motor; the [Maker's Pet ESP32
driver board](https://makerspet.com/product/driver-board-for-esp32-doit-devkit-v1-brushed-dc-motors-and-lidar/)
has that exact circuit built in. This code runs a **PID loop** that reads the speed
the Delta reports and trims the `MOT_EN` duty cycle to hold the target speed.

`delta_2a_pi.py` does it all in one file: parse the data, run the PID, drive the PWM.

## Tutorial

- **Connect & read the Delta-2A on a Raspberry Pi:** https://makerspet.com/blog/tutorial-connect-3irobotix-delta-2a-lidar-to-raspberry-pi-python/

## Hardware

- 3irobotix Delta-2A LiDAR — https://makerspet.com/product/3irobotix-delta-2a-lidar-distance-sensor-used-refurb/
- Maker's Pet ESP32 driver board (has the LiDAR motor-driver circuit built in) — https://makerspet.com/product/driver-board-for-esp32-doit-devkit-v1-brushed-dc-motors-and-lidar/
- A Raspberry Pi 4 or Pi 5 on Raspberry Pi OS (Bookworm or newer)
- A strong 5V Pi power supply — the LiDAR motor draws up to ~1A peak

No ESP32 is needed: the Pi drives `MOT_EN` and reads the data directly.

## Wiring (driver board ↔ Pi)

The Delta-2A plugs into the board's LiDAR connector. Four wires go to the Pi:

| Board signal | Pi GPIO | Board pin | Purpose |
|---|---|---|---|
| MOT_EN     | a PWM GPIO   | GPIO18 / pin 12 | motor PWM out (3.3V, several kHz) |
| LiDAR TX   | GPIO15 / RXD | pin 10 | LiDAR data in (3.3V, read-only) |
| 5V         | 5 V          | pin 2 or 4 | LiDAR power (~1A peak) |
| GND        | GND          | pin 6 | common ground |

3.3V logic on both sides — no level shifter needed.

## One-time Pi setup

**Serial port (same as the rest of the series):** enable the GPIO UART and free it
from the serial console; add yourself to `dialout`. See the tutorial for the steps.
The Delta-2A runs at **115200 baud** (some units are 230400 — use `--baud 230400`).

**Choose how to drive MOT_EN** (the code supports both, `--pwm`):

- **Software PWM** (default) — any GPIO via `gpiozero`, no config change. Tested.
- **Hardware PWM** — cleaner multi-kHz; add `dtoverlay=pwm-2chan` to
  `/boot/firmware/config.txt` and reboot (Pi 5 may need `--pwm-chip 2`). Not yet verified.

```
sudo apt install python3-serial
pip install gpiozero rpi-hardware-pwm
```

## Usage

```
# software PWM on GPIO18 (header pin 12), summarized output
python3 delta_2a_pi.py

# one line per measurement point
python3 delta_2a_pi.py --raw

# just the speed-control loop, for tuning the spin-up
python3 delta_2a_pi.py --spin

# 230400-baud Delta-2A variant
python3 delta_2a_pi.py --baud 230400

# tune the PID or target speed
python3 delta_2a_pi.py --target-hz 6 --kp 0.3 --ki 0.1 --kd 0
```

The motor is stopped automatically on Ctrl-C.

## Motor control reference

| Setting | Value | Source |
|---|---|---|
| Target speed | 6 Hz (360 RPM) | Delta-2A default |
| PID Kp / Ki / Kd | 0.3 / 0.1 / 0 (in Hz) | [kaiaai/LDS](https://github.com/kaiaai/LDS) |
| PID sample period | 20 ms | kaiaai/LDS |
| PWM duty range | 0.0 – 1.0 | — |
| Initial duty | 0.6 | kaiaai/LDS |
| PWM frequency | 10 kHz | "several kHz" |

The PID reads the scan frequency the Delta reports inside its packets
(`scan_freq_x20 / 20`) and adjusts the `MOT_EN` duty to chase 6 Hz. The Delta
packet format and PID constants are derived from the open-source
[kaiaai/LDS](https://github.com/kaiaai/LDS) library, which drives this same LiDAR
family on microcontrollers. Arduino/ESP32 instructions for the Delta family are
[here](https://makerspet.com/blog/connect-delta-2g-lidar-to-makerspet-esp32-boards/).

## License

Apache License 2.0 — see [LICENSE](LICENSE).
