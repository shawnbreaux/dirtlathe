"""A simulated machine for ArduPilot's simulator (its JSON interface), worked by the controls a real one has.

ArduPilot's own simulated rover takes "left" and "right" and turns at once. This one is given the pulses of the
autopilot's outputs, moves an actuator for each at a limited speed, and drives as the controls then stand:

* `one`:    output 1 pushes and pulls, output 3 turns; it turns on the spot;
* `wheel`:  output 1 sets the angle of the steering, output 3 a travel lever that also stops it;
* `pedals`: output 1 steers, 3 is a pedal, 4 the selector, 5 the brake (applied at its low end). With the pedal released
  it rolls on, and only the brake stops it, as with a torque converter;
* `dozer`:  the same on tracks: output 1 moves the joystick aside, 3 is the decelerator (pressed at its low end). In
  neutral, brake off, the joystick turns it on the spot; with the brake on it does not turn.

The ground is flat, or (`slope`) one plane that falls away to the east, and the tracks never slip. A machine with one
lever or a travel lever is held by its drive on a slope, so only the other two feel it. The figures are not those of any
machine: top speed 4 m/s and 14 m/s2, as ArduPilot's simulated rover has, 3 m/s2 for the brake, an actuator that takes
0.5 s from neutral to one end, and a brake that a spring puts fully on in 0.5 s.
"""
from __future__ import annotations

import json
import math
import socket
import struct
import threading

TOP, ACCEL, TURN = 4.0, 14.0, math.radians(140.0)        # m/s, m/s2, rad/s: ArduPilot's rover-skid
BRAKE, ROLL = 3.0, 0.1                                   # m/s2: the brake fully on; and what rolling costs
G = 9.80665                                              # m/s2
STROKE_S = 0.5                                           # an actuator from neutral to one end
BRAKE_ON_S = 0.5                                         # the brake from off to fully on
MIN_RADIUS = 5.0                                         # m, the tightest circle of the machines that steer


class Machine(threading.Thread):
    """Answers the simulator, frame by frame, until `end`."""

    def __init__(self, kind: str, stroke_s: float = STROKE_S, slope: float = 0.0):
        """`kind`: `one`, `wheel`, `pedals` or `dozer`. `slope`: how much the ground falls for each metre to the east.
        `port` is where the simulator has to send its pulses."""
        super().__init__(daemon=True)
        self.kind, self.stroke_s, self.slope = kind, stroke_s, slope
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self.running = True
        self.at = [0.0] * 16                             # where each actuator is: -1 to 1, 0 at 1500 us
        self.pwm: tuple[int, ...] = (0,) * 16
        self.t = self.north = self.east = self.yaw = self.v = 0.0
        self.pitch = self.roll = 0.0                     # nose down and right side down along the slope: - and +
        self.shifted_moving = 0.0                        # the fastest it went as a gear was engaged: must stay ~0
        self.gear = 0

    def step(self, dt: float) -> tuple[float, float]:
        """Move the actuators and the machine by `dt`; returns its acceleration and its rate of turn."""
        for i, p in enumerate(self.pwm):
            if p:                                        # no pulse: the actuator stays where it is
                want = max(-1.0, min(1.0, (p - 1500) / 400.0))
                spring = self.kind in ("pedals", "dozer") and i == 4 and want < self.at[i]
                far = dt / (BRAKE_ON_S / 2 if spring else self.stroke_s)
                self.at[i] += max(-far, min(far, want - self.at[i]))
        before = self.v
        if self.kind in ("pedals", "dozer"):
            pedal, brake = (self.at[2] + 1) / 2, (1 - self.at[4]) / 2
            gear = 1 if self.at[3] > 0.5 else -1 if self.at[3] < -0.5 else 0
            if gear != self.gear:
                if gear:
                    self.shifted_moving = max(self.shifted_moving, abs(self.v))
                self.gear = gear
            push = gear * pedal * ACCEL / 4
            drag = BRAKE * brake + ROLL + push * self.v / TOP * (push * self.v > 0)
            self.v += (push - G * math.sin(self.pitch)) * dt                    # the pull of the slope with it
            self.v -= math.copysign(min(abs(self.v), drag * dt), self.v)        # this never turns it round
        else:
            lever = self.at[0 if self.kind == "one" else 2]
            self.v += max(-ACCEL * dt, min(ACCEL * dt, lever * TOP - self.v))
        if self.kind == "one":
            turn = self.at[2] * TURN
        elif self.kind == "dozer":
            turn = self.at[0] * TURN * (1 + self.at[4]) / 2
        else:
            turn = self.v / MIN_RADIUS * self.at[0]
        self.yaw = (self.yaw + turn * dt + math.pi) % (2 * math.pi) - math.pi
        self.pitch = -math.atan(self.slope * math.sin(self.yaw))
        self.roll = math.atan(self.slope * math.cos(self.yaw))
        flat = self.v * math.cos(self.pitch)
        self.north += flat * math.cos(self.yaw) * dt
        self.east += flat * math.sin(self.yaw) * dt
        return (self.v - before) / dt, turn

    def run(self) -> None:
        """One answer to each packet of pulses."""
        while self.running:
            try:
                data, sender = self.sock.recvfrom(256)
            except TimeoutError:
                continue
            except OSError:
                return
            if len(data) < 40:                           # not the simulator's
                continue
            magic, rate, _, *pwm = struct.unpack("<HHI16H", data[:40])
            if magic != 18458:
                continue
            self.pwm = tuple(pwm)
            dt = 1.0 / max(rate, 50)
            self.t += dt
            accel, turn = self.step(dt)
            flat, down = self.v * math.cos(self.pitch), -self.v * math.sin(self.pitch)
            pull = (-math.sin(self.pitch), math.sin(self.roll) * math.cos(self.pitch),
                    math.cos(self.roll) * math.cos(self.pitch))                 # which way is down, from the machine
            state = {"timestamp": self.t, "position": [self.north, self.east, self.slope * self.east],
                     "attitude": [self.roll, self.pitch, self.yaw],
                     "velocity": [flat * math.cos(self.yaw), flat * math.sin(self.yaw), down],
                     "imu": {"gyro": [0.0, 0.0, turn], "accel_body": [
                         accel - G * pull[0], self.v * turn - G * pull[1], -G * pull[2]]}}
            self.sock.sendto(b"\n" + json.dumps(state).encode() + b"\n", sender)

    def end(self) -> None:
        """Stop answering."""
        self.running = False
        self.join(2)
        self.sock.close()
