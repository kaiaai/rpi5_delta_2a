#!/usr/bin/env python3
"""3irobotix Delta-2A 2D LiDAR — read data while driving its motor on a Raspberry Pi.

Like the Xiaomi LDS02RR, the Delta-2A has no onboard motor controller: it only
spins (and only outputs data) while the host holds it at ~6 Hz. An adapter circuit
takes a MOT_EN PWM input and drives the motor; the Maker's Pet ESP32 driver board
has that circuit built in. This script runs a PID loop that reads the speed the
Delta reports and trims the MOT_EN PWM duty to hold the target speed.

    sudo apt install python3-serial
    pip install gpiozero rpi-hardware-pwm   # gpiozero usually preinstalled

    python3 delta_2a_pi.py                    # default: software PWM on GPIO18
    python3 delta_2a_pi.py --raw              # one line per measurement point
    python3 delta_2a_pi.py --spin             # show only the control loop (tuning)
    python3 delta_2a_pi.py --baud 230400      # for the 230400-baud Delta-2A variant

WIRING (Maker's Pet ESP32 driver board, no ESP32 needed):
    board MOT_EN  -> Pi PWM GPIO (e.g. GPIO18 / pin 12)   motor PWM, 3.3V
    board LiDAR TX-> Pi GPIO15 / RXD (pin 10)             LiDAR data, read-only
    board 5V      <- Pi 5V  (pin 2/4)                     LiDAR power (~1A peak)
    board GND     <- Pi GND (pin 6)
The Delta-2A plugs into the board's LiDAR connector.

Part of the Delta-2A + Raspberry Pi series at makerspet.com.
"""

import sys
import time
import argparse

import serial

# --- Delta-2A protocol ---
DEFAULT_PORT = "/dev/serial0"
DEFAULT_BAUD = 115200          # the Delta-2A 230400 variant uses --baud 230400
START_BYTE = 0xAA
PROTOCOL_VERSION = 0x01
PACKET_TYPE = 0x61
DT_SPEED_MEAS = 0xAD           # speed + measurements
DT_SPEED_ONLY = 0xAE           # speed only, no points
HEADER_LEN = 13                # 0xAA .. start_angle_x100, before the samples
PACKETS_PER_SCAN = 16
MAX_PACKET_LEN = 220

# --- motor control defaults (ported from kaiaai/LDS) ---
TARGET_HZ = 6.0                # the Delta-2A needs ~6 rev/s to keep streaming
PID_KP = 0.3                   # PID runs in Hz here (matches the C++ Delta driver)
PID_KI = 0.1
PID_KD = 0.0
PID_SAMPLE_MS = 20
PWM_INITIAL_DUTY = 0.6
DEFAULT_PWM_FREQ = 10000       # "several kHz"


def u16(b, i):                 # big-endian, as the Delta wire format uses
    return (b[i] << 8) | b[i + 1]


def decode_delta(buf, packets_per_scan=PACKETS_PER_SCAN):
    """Yield (scan_freq_hz, [(angle, dist_mm, quality), ...]) per complete packet."""
    while True:
        i = buf.find(b"\xAA")
        if i < 0:
            buf.clear()
            return
        if i > 0:
            del buf[:i]
        if len(buf) < 6:
            return
        if buf[3] != PROTOCOL_VERSION or buf[4] != PACKET_TYPE or \
                buf[5] not in (DT_SPEED_MEAS, DT_SPEED_ONLY):
            del buf[:1]
            continue
        packet_length = u16(buf, 1)
        if not (HEADER_LEN <= packet_length <= MAX_PACKET_LEN):
            del buf[:1]
            continue
        total = packet_length + 2          # + 2-byte checksum
        if len(buf) < total:
            return
        pkt = bytes(buf[:total])
        if (sum(pkt[:packet_length]) & 0xFFFF) != u16(pkt, packet_length):
            del buf[:1]                    # bad checksum: resync
            continue
        del buf[:total]

        scan_freq_hz = pkt[8] * 0.05
        if pkt[5] != DT_SPEED_MEAS:
            yield scan_freq_hz, []         # 0xAE: speed only
            continue
        data_length = u16(pkt, 6)
        sample_count = (data_length - 5) // 3
        if sample_count <= 0 or HEADER_LEN + sample_count * 3 > packet_length:
            continue
        start_angle = u16(pkt, 11) * 0.01
        coeff = 360.0 / (packets_per_scan * sample_count)
        points = []
        for idx in range(sample_count):
            off = HEADER_LEN + idx * 3
            quality = pkt[off]
            dist_mm = int(round(u16(pkt, off + 1) * 0.25))
            angle = (start_angle + idx * coeff) % 360.0
            points.append((angle, dist_mm, quality))
        yield scan_freq_hz, points


class PID:
    """Brett Beauregard's PID v1 (derivative-on-measurement, integral clamp),
    ported from kaiaai/LDS. Output is the MOT_EN duty cycle in [out_min, out_max]."""

    def __init__(self, kp, ki, kd, setpoint, out_min, out_max, sample_ms):
        sample_s = sample_ms / 1000.0
        self.kp = kp
        self.ki = ki * sample_s
        self.kd = kd / sample_s if sample_s else 0.0
        self.setpoint = setpoint
        self.out_min, self.out_max = out_min, out_max
        self.sample_s = sample_s
        self.i_term = 0.0
        self.last_input = 0.0
        self.last_time = time.monotonic() - sample_s

    def initialize(self, current_input, current_output):
        self.i_term = min(max(current_output, self.out_min), self.out_max)
        self.last_input = current_input

    def compute(self, current_input):
        now = time.monotonic()
        if now - self.last_time < self.sample_s:
            return None
        error = self.setpoint - current_input
        self.i_term = min(max(self.i_term + self.ki * error, self.out_min), self.out_max)
        d_input = current_input - self.last_input
        output = self.kp * error + self.i_term - self.kd * d_input
        output = min(max(output, self.out_min), self.out_max)
        self.last_input = current_input
        self.last_time = now
        return output


# --- PWM back ends; both expose set_duty(0..1) / close() ---

class SoftwarePWM:
    """gpiozero software PWM on any GPIO pin. Simplest setup, more jitter."""

    def __init__(self, pin, freq):
        from gpiozero import PWMOutputDevice
        self.dev = PWMOutputDevice(pin, frequency=freq)

    def set_duty(self, duty):
        self.dev.value = min(max(duty, 0.0), 1.0)

    def close(self):
        self.dev.value = 0.0
        self.dev.close()


class HardwarePWM:
    """Pi hardware PWM (clean multi-kHz). Needs 'dtoverlay=pwm-2chan' + reboot;
    on the Pi 5 you may need --pwm-chip 2. Not yet hardware-verified here."""

    def __init__(self, channel, freq, chip):
        from rpi_hardware_pwm import HardwarePWM as HW
        kwargs = {"pwm_channel": channel, "hz": freq}
        if chip is not None:
            kwargs["chip"] = chip
        self.pwm = HW(**kwargs)
        self.pwm.start(0)

    def set_duty(self, duty):
        self.pwm.change_duty_cycle(min(max(duty, 0.0), 1.0) * 100.0)

    def close(self):
        self.pwm.change_duty_cycle(0)
        self.pwm.stop()


def make_pwm(args):
    if args.pwm == "software":
        print(f"PWM: software on GPIO{args.pwm_pin} @ {args.pwm_freq} Hz", file=sys.stderr)
        return SoftwarePWM(args.pwm_pin, args.pwm_freq)
    print(f"PWM: hardware channel {args.pwm_channel} @ {args.pwm_freq} Hz", file=sys.stderr)
    return HardwarePWM(args.pwm_channel, args.pwm_freq, args.pwm_chip)


def run(args):
    pwm = make_pwm(args)
    pid = PID(args.kp, args.ki, args.kd, args.target_hz, 0.0, 1.0, PID_SAMPLE_MS)
    pid.initialize(0.0, PWM_INITIAL_DUTY)
    pwm.set_duty(PWM_INITIAL_DUTY)

    measured_hz = 0.0
    duty = PWM_INITIAL_DUTY
    last_print = 0.0
    buf = bytearray()

    if not args.spin and not args.raw:
        print(f"{'angle':>13}  {'hz':>5}  {'duty':>5}  "
              f"{'min_mm':>7}  {'max_mm':>7}  {'n_valid':>7}")

    ser = serial.Serial(args.port, args.baud, timeout=0.01)
    print(f"Delta-2A: reading {args.port} @ {args.baud} baud, target "
          f"{args.target_hz:.1f} Hz  (Ctrl-C to stop)", file=sys.stderr)
    try:
        while True:
            chunk = ser.read(256)
            if chunk:
                buf.extend(chunk)
                for scan_freq_hz, points in decode_delta(buf):
                    if scan_freq_hz > 0:
                        measured_hz = scan_freq_hz
                    if args.raw:
                        for angle, dist, q in points:
                            if dist:
                                print(f"{angle:13.2f}  {dist:7d}  {q:7d}")
                    elif not args.spin and points:
                        valid = [d for _, d, _ in points if d > 0]
                        if valid:
                            a0, a1 = points[0][0], points[-1][0]
                            print(f"{a0:6.1f}-{a1:<6.1f} {measured_hz:5.1f}  {duty:5.2f}  "
                                  f"{min(valid):7d}  {max(valid):7d}  {len(valid):7d}")

            out = pid.compute(measured_hz)
            if out is not None:
                duty = out
                pwm.set_duty(duty)

            if args.spin:
                now = time.monotonic()
                if now - last_print >= 0.25:
                    last_print = now
                    print(f"\rhz {measured_hz:5.2f} / {args.target_hz:.1f}"
                          f"   duty {duty:4.2f}   ", end="", file=sys.stderr, flush=True)
    except KeyboardInterrupt:
        print("\nStopping motor.", file=sys.stderr)
    finally:
        pwm.close()      # duty -> 0, motor off
        ser.close()


def main():
    ap = argparse.ArgumentParser(description="Delta-2A read + motor PID on Raspberry Pi")
    ap.add_argument("port", nargs="?", default=DEFAULT_PORT)
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                    help="115200 (default) or 230400 for that Delta-2A variant")
    ap.add_argument("--raw", action="store_true", help="one line per measurement point")
    ap.add_argument("--spin", action="store_true",
                    help="show only the speed-control loop (for tuning)")
    ap.add_argument("--target-hz", type=float, default=TARGET_HZ,
                    help="target scan rate in Hz (default 6)")
    ap.add_argument("--pwm", choices=["hardware", "software"], default="software")
    ap.add_argument("--pwm-pin", type=int, default=18,
                    help="BCM GPIO for software PWM (default 18 = header pin 12)")
    ap.add_argument("--pwm-channel", type=int, default=0,
                    help="hardware PWM channel (default 0)")
    ap.add_argument("--pwm-chip", type=int, default=None,
                    help="hardware PWM chip (Pi 5 often needs 2)")
    ap.add_argument("--pwm-freq", type=int, default=DEFAULT_PWM_FREQ)
    ap.add_argument("--kp", type=float, default=PID_KP)
    ap.add_argument("--ki", type=float, default=PID_KI)
    ap.add_argument("--kd", type=float, default=PID_KD)
    args = ap.parse_args()
    run(args)


if __name__ == "__main__":
    main()
