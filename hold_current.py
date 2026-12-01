#!/usr/bin/env python3
"""
hold_current.py - send a constant current to one CubeMars motor and HOLD it
until a new value is typed.

Purpose: find the minimum current/torque the motor can produce and what it
feels like to the user, before moving on to gravity compensation.

How it works
------------
* A background thread resends the current setpoint at --rate Hz (default 50,
  same as gravity_controller.py). This keeps the command alive even if the
  motor or the Pi bridge has a "no command received -> stop" watchdog.
  Use --no-keepalive to send only when the value changes. That lets you check
  whether a keepalive is needed at all: if the motor drops out after a moment
  with --no-keepalive, it has a watchdog.
* The setpoint is always clamped to +/- --limit amps.
* Optional slew limit (--slew, A/s) so a step change does not jolt the user.
* The motor is zeroed on quit, Ctrl-C, or any crash.
* Optional --sensor: listens on the UDP sensor stream (port 5005) so you can
  see elevation and pressure while you hold a current. It also adds them to the log.
* Optional --log file.csv: records time, target, sent current, elevation, pressure.

Commands (type, then Enter)
---------------------------
  <number>      set the target current in amps, e.g. 0.15 or -0.3
  (empty)       ZERO the motor (just press Enter, fastest way to stop)
  + / -         step the target up / down by the step size
  step <x>      change the step size (A)
  p             print the latest sensor reading (needs --sensor)
  s             print status
  q             zero and quit

Sign convention: this script sends the value you type as-is.
gravity_controller.py sends -commanded_current, so "-0.5" here is
the same direction as "+0.5" in the controller.
"""

import argparse
import csv
import json
import math
import select
import socket
import threading
import time


# ============================================================
# DEFAULTS
# ============================================================

PI_IP = "10.100.161.178"
PI_PORT = 8008
MOTOR_ID = 3
UDP_PORT = 5005

DEFAULT_LIMIT = 2.0      # A, hard clamp on any command
DEFAULT_RATE = 50.0      # Hz, keepalive resend rate
DEFAULT_SLEW = 4.0       # A/s, 0 = no slew limit (instant steps)
DEFAULT_STEP = 0.05      # A, for + / - commands


# ============================================================
# PI CLIENT (same protocol as gravity_controller.py)
# ============================================================

class PiClient:

    def __init__(self, host, port, timeout=2.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock = None
        self.lock = threading.Lock()   # sender thread + zero-on-exit share it

    def connect(self):
        self.close()
        self.sock = socket.create_connection(
            (self.host, self.port), timeout=self.timeout
        )
        self.sock.settimeout(self.timeout)

    def close(self):
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
        self.sock = None

    def _drain(self):
        # The bridge may send replies we never read. Throw them away so
        # the TCP receive buffer cannot fill up during long holds.
        # select() works on Windows, Linux and macOS.
        try:
            while self.sock:
                ready, _, _ = select.select([self.sock], [], [], 0)
                if not ready:
                    break
                chunk = self.sock.recv(4096)
                if not chunk:          # bridge closed the connection
                    self.close()
                    break
        except Exception:
            self.close()

    def _send_no_wait(self, obj):
        line = (json.dumps(obj) + "\n").encode()
        with self.lock:
            for _ in range(2):
                try:
                    if not self.sock:
                        self.connect()
                    self.sock.sendall(line)
                    self._drain()
                    return "TX_ONLY"
                except Exception:
                    self.close()
            return "ERR:no-connection"

    def servo_current(self, motor_id, current_a):
        return self._send_no_wait({
            "mode": "proto",
            "proto": "servo_current",
            "payload": {
                "motor_id": int(motor_id),
                "current_a": float(current_a),
            },
        })


# ============================================================
# SENSOR LISTENER (optional, same packet format as elevation_test.py)
# ============================================================

def quaternion_to_elevation(q):
    i, j, k, r = q["i"], q["j"], q["k"], q["r"]
    z_world = 2.0 * (i * k - r * j)
    z_world = max(-1.0, min(1.0, z_world))
    # 0 = arm down, 90 = horizontal, 180 = arm up (assumes +Z is up)
    return math.degrees(math.asin(z_world)) + 90.0


class SensorListener(threading.Thread):

    def __init__(self, port):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.sock.settimeout(0.5)
        self.lock = threading.Lock()
        self.latest = None        # (time, elevation, pressure dict)
        self.running = True

    def run(self):
        while self.running:
            try:
                data, _ = self.sock.recvfrom(4096)
                packet = json.loads(data.decode("utf-8"))
                elev = quaternion_to_elevation(packet["quaternion"])
                with self.lock:
                    self.latest = (time.monotonic(), elev,
                                   packet.get("pressure", {}))
            except socket.timeout:
                continue
            except Exception:
                continue   # skip bad packets

    def snapshot(self):
        with self.lock:
            return self.latest

    def stop(self):
        self.running = False
        try:
            self.sock.close()
        except Exception:
            pass


# ============================================================
# HOLD-CURRENT SENDER THREAD
# ============================================================

class CurrentHolder(threading.Thread):

    def __init__(self, pi, motor_id, limit, rate, slew,
                 keepalive, dry_run, sensor=None, log_path=None):
        super().__init__(daemon=True)
        self.pi = pi
        self.motor_id = motor_id
        self.limit = abs(limit)
        self.period = 1.0 / rate
        self.slew = abs(slew)
        self.keepalive = keepalive
        self.dry_run = dry_run
        self.sensor = sensor

        self.lock = threading.Lock()
        self.target = 0.0
        self.sent = 0.0
        self.last_response = "-"
        self.error_count = 0
        self.running = True

        self.log_file = None
        self.log_writer = None
        if log_path:
            self.log_file = open(log_path, "w", newline="")
            self.log_writer = csv.writer(self.log_file)
            self.log_writer.writerow([
                "t_s", "target_a", "sent_a", "elevation_deg",
                "pressure_json", "response"
            ])
        self.t0 = time.monotonic()

    def clamp(self, value):
        return max(-self.limit, min(self.limit, value))

    def set_target(self, value):
        value = self.clamp(value)
        with self.lock:
            self.target = value
        return value

    def get_state(self):
        with self.lock:
            return self.target, self.sent, self.last_response, self.error_count

    def _send(self, current):
        if self.dry_run:
            return "DRY RUN"
        return self.pi.servo_current(self.motor_id, current)

    def run(self):
        last_sent_value = None
        next_time = time.monotonic()

        while self.running:
            with self.lock:
                target = self.target
                sent = self.sent

            # Slew-limit toward the target
            if self.slew > 0:
                max_step = self.slew * self.period
                delta = max(-max_step, min(max_step, target - sent))
                new_value = sent + delta
            else:
                new_value = target
            new_value = self.clamp(new_value)

            should_send = (
                self.keepalive
                or last_sent_value is None
                or new_value != last_sent_value
            )

            response = None
            if should_send:
                response = self._send(new_value)
                last_sent_value = new_value

            with self.lock:
                self.sent = new_value
                if response is not None:
                    self.last_response = response
                    if response.startswith("ERR"):
                        self.error_count += 1

            if self.log_writer and response is not None:
                elev, pressure = "", ""
                if self.sensor:
                    snap = self.sensor.snapshot()
                    if snap:
                        elev = f"{snap[1]:.2f}"
                        pressure = json.dumps(snap[2])
                self.log_writer.writerow([
                    f"{time.monotonic() - self.t0:.4f}",
                    f"{target:.4f}", f"{new_value:.4f}",
                    elev, pressure, response
                ])

            # Fixed-rate timing (no drift)
            next_time += self.period
            sleep_time = next_time - time.monotonic()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                next_time = time.monotonic()   # fell behind, resync

    def stop_and_zero(self):
        """Stop the thread, then send zero a few times to be sure."""
        self.running = False
        if self.is_alive():
            self.join(timeout=1.0)
        for _ in range(5):
            response = self._send(0.0)
            time.sleep(0.02)
        with self.lock:
            self.target = 0.0
            self.sent = 0.0
        if self.log_file:
            self.log_file.close()
        return response


# ============================================================
# MAIN
# ============================================================

def print_status(holder, sensor, step):
    target, sent, resp, errs = holder.get_state()
    line = (f"  target {target:+.3f} A | sent {sent:+.3f} A | "
            f"step {step:.3f} A | last tx: {resp} | errors: {errs}")
    print(line)
    if sensor:
        print_sensor(sensor)


def print_sensor(sensor):
    snap = sensor.snapshot()
    if not snap:
        print("  sensor: no data yet")
        return
    t, elev, pressure = snap
    age = time.monotonic() - t
    parts = [f"elevation {elev:6.1f} deg (age {age*1000:.0f} ms)"]
    for ch, v in pressure.items():
        try:
            parts.append(f"{ch.upper()} {v['percentage']:5.1f}%")
        except Exception:
            pass
    print("  sensor: " + " | ".join(parts))


def main():
    p = argparse.ArgumentParser(
        description="Send and hold a constant current on a CubeMars motor."
    )
    p.add_argument("--pi", default=PI_IP, help="Pi CAN bridge IP")
    p.add_argument("--pi-port", type=int, default=PI_PORT)
    p.add_argument("--motor", type=int, default=MOTOR_ID)
    p.add_argument("--limit", type=float, default=DEFAULT_LIMIT,
                   help="hard clamp on |current| in A (default 2.0)")
    p.add_argument("--rate", type=float, default=DEFAULT_RATE,
                   help="keepalive resend rate in Hz (default 50)")
    p.add_argument("--slew", type=float, default=DEFAULT_SLEW,
                   help="max current change in A/s, 0 = instant (default 4)")
    p.add_argument("--step", type=float, default=DEFAULT_STEP,
                   help="step size for + / - commands in A (default 0.05)")
    p.add_argument("--no-keepalive", action="store_true",
                   help="only send when the value changes (watchdog test)")
    p.add_argument("--sensor", action="store_true",
                   help="also listen to the UDP sensor stream on port 5005")
    p.add_argument("--udp-port", type=int, default=UDP_PORT)
    p.add_argument("--log", default=None, help="CSV log file path")
    p.add_argument("--dry-run", action="store_true",
                   help="do not talk to the motor")
    args = p.parse_args()

    pi = PiClient(args.pi, args.pi_port)

    sensor = None
    if args.sensor:
        sensor = SensorListener(args.udp_port)
        sensor.start()

    holder = CurrentHolder(
        pi, args.motor, args.limit, args.rate, args.slew,
        keepalive=not args.no_keepalive, dry_run=args.dry_run,
        sensor=sensor, log_path=args.log,
    )

    step = abs(args.step)

    print("=" * 60)
    print("            HOLD-CURRENT TEST")
    print("=" * 60)
    print(f"Pi bridge:   {args.pi}:{args.pi_port}")
    print(f"Motor ID:    {args.motor}")
    print(f"Limit:       +/-{abs(args.limit):.3f} A")
    print(f"Keepalive:   {'OFF (send on change)' if args.no_keepalive else f'{args.rate:.0f} Hz'}")
    print(f"Slew:        {'off' if args.slew == 0 else f'{args.slew:.2f} A/s'}")
    print(f"Sensor:      {'port ' + str(args.udp_port) if sensor else 'off'}")
    print(f"Log:         {args.log or 'off'}")
    print(f"Dry run:     {args.dry_run}")
    print()
    print("Type a current in A and press Enter. Press Enter on an empty line to zero.")
    print("+ / - to step, 'step <x>' sets the step, p = sensor, s = status, q = quit")
    print()

    holder.start()

    try:
        while True:
            try:
                raw = input("current> ").strip().lower()
            except EOFError:
                break

            if raw == "":
                holder.set_target(0.0)
                print("  ZERO")
                continue

            if raw in ("q", "quit", "exit"):
                break

            if raw == "s":
                print_status(holder, sensor, step)
                continue

            if raw == "p":
                if sensor:
                    print_sensor(sensor)
                else:
                    print("  sensor not enabled (run with --sensor)")
                continue

            if raw.startswith("step"):
                try:
                    step = abs(float(raw.split()[1]))
                    print(f"  step = {step:.3f} A")
                except (IndexError, ValueError):
                    print("  usage: step 0.02")
                continue

            if raw in ("+", "-"):
                target, _, _, _ = holder.get_state()
                new = target + step if raw == "+" else target - step
                applied = holder.set_target(new)
                print(f"  target {applied:+.3f} A")
                continue

            try:
                value = float(raw)
            except ValueError:
                print("  ? unknown command")
                continue

            applied = holder.set_target(value)
            note = "  (clamped)" if abs(applied - value) > 1e-9 else ""
            print(f"  target {applied:+.3f} A{note}")

    except KeyboardInterrupt:
        print("\n[ctrl] Ctrl-C")

    finally:
        resp = holder.stop_and_zero()
        print(f"[safe-zero] motor {args.motor}: {resp}")
        if sensor:
            sensor.stop()
        pi.close()
        print("[done]")


if __name__ == "__main__":
    main()
