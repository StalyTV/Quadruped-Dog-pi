#!/usr/bin/env python3
"""Read an Xbox controller and send twist commands to the Mega.

Wire format is defined in docs/protocol.md, which is duplicated from the
firmware repository (StalyTV/Quadruped-Dog-ino). Both sides must agree on
every byte there; change it in the firmware repo first.

This process owns the controller mapping, the deadzones and the failsafe.
It sends normalised intent only, as percentages of maxima that live on the
Mega. It knows nothing about link lengths, stride length or gait.
"""

from __future__ import annotations

import argparse
import math
import signal
import struct
import sys
import time
from dataclasses import dataclass

import pygame
import serial

# Wire constants, see docs/protocol.md section 3.
SYNC0 = 0xA5
SYNC1 = 0x51          # Pi to Mega, version 1
FRAME_LEN = 12
PAYLOAD = struct.Struct("<B6bBB")   # seq, 6 signed fields, buttons, mode

BTN_ESTOP = 1 << 0

MODE_IDLE = 0
MODE_CRAWL = 1
MODE_TROT = 2


def crc8(data: bytes) -> int:
    """CRC-8/SMBUS: poly 0x07, init 0x00, MSB first, no reflection or xorout.

    Must stay byte-identical to the reference in docs/protocol.md section 4.
    """
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def clamp_i8(value: float) -> int:
    """Round half away from zero, then clamp to the protocol's -100..100 range.

    Not round(), which in Python is banker's rounding and sends 0.5 to 0 while
    every other implementation of this protocol sends it to 1. The difference
    is a single count and only at exact halves, but two implementations of one
    wire format disagreeing is a defect whatever its size. docs/protocol.md
    section 3 now says which way.
    """
    rounded = math.floor(value + 0.5) if value >= 0 else math.ceil(value - 0.5)
    return max(-100, min(100, int(rounded)))


@dataclass
class Command:
    vx: float = 0.0        # -1..1, forward positive
    vy: float = 0.0        # -1..1, left positive
    omega: float = 0.0     # -1..1, counter-clockwise positive
    roll: float = 0.0      # -1..1, left side up positive
    pitch: float = 0.0     # -1..1, nose down positive
    height: float = 0.0    # -1..1, negative crouches
    estop: bool = False
    mode: int = MODE_IDLE

    def frame(self, seq: int) -> bytes:
        payload = PAYLOAD.pack(
            seq & 0xFF,
            clamp_i8(self.vx * 100.0),
            clamp_i8(self.vy * 100.0),
            clamp_i8(self.omega * 100.0),
            clamp_i8(self.roll * 100.0),
            clamp_i8(self.pitch * 100.0),
            clamp_i8(self.height * 100.0),
            BTN_ESTOP if self.estop else 0,
            self.mode,
        )
        return bytes((SYNC0, SYNC1)) + payload + bytes((crc8(payload),))


def radial_deadzone(x: float, y: float, dz: float) -> tuple[float, float]:
    """Deadzone the stick as a vector, not per axis.

    design.md section 2 asks for this specifically. Deadzoning each axis on
    its own squares off the centre of the stick's travel and bends diagonal
    headings toward the nearest axis, which matters here because the heading
    the robot walks is the direction of this vector.

    Magnitude is rescaled so it still reaches 1.0 at full deflection, rather
    than jumping from 0 to dz the moment the stick leaves the deadzone.
    """
    mag = math.hypot(x, y)
    if mag <= dz:
        return 0.0, 0.0
    # mag can exceed 1.0 on the diagonal, since SDL gates the stick to a
    # square. The min() clamps that back to the unit circle.
    scaled = min((mag - dz) / (1.0 - dz), 1.0)
    k = scaled / mag
    return x * k, y * k


def axis_deadzone(value: float, dz: float) -> float:
    """Deadzone a single axis used on its own, such as the turn stick."""
    if abs(value) <= dz:
        return 0.0
    scaled = min((abs(value) - dz) / (1.0 - dz), 1.0)
    return math.copysign(scaled, value)


@dataclass
class PadState:
    lx: float = 0.0     # -1..1, right positive
    ly: float = 0.0     # -1..1, up positive
    rx: float = 0.0
    ry: float = 0.0
    lt: float = 0.0     # 0..1
    rt: float = 0.0
    dx: int = 0         # -1, 0, 1: D-pad left/right
    dy: int = 0         # -1, 0, 1: D-pad down/up
    a: bool = False
    b: bool = False
    x: bool = False
    y: bool = False
    start: bool = False


class Pad:
    """An Xbox pad, read through SDL's game controller mapping where possible.

    Raw joystick axis indices are not stable. They move between SDL versions,
    between wired and Bluetooth, and between platforms, so the old hardcoded
    get_axis(3) and get_axis(4) were only ever correct by coincidence. SDL's
    game controller database maps a device to named axes and buttons, which is
    the layer that is meant to absorb exactly that variation.

    The raw joystick path below is a fallback for a pad SDL does not recognise.
    Its indices are the standard SDL2 Xbox layout and may need adjusting; if
    they do, the better fix is to add the pad to SDL_GAMECONTROLLERCONFIG so
    the named path works.
    """

    def __init__(self) -> None:
        self._controller = None
        self._joystick = None
        self.open()

    def open(self) -> bool:
        if pygame.joystick.get_count() == 0:
            return False
        try:
            from pygame._sdl2 import controller as sdl_controller

            sdl_controller.init()
            if sdl_controller.is_controller(0):
                self._controller = sdl_controller.Controller(0)
                print(f"Controller: {self._controller.name} (SDL mapping)")
                return True
        except (ImportError, AttributeError, pygame.error):
            pass

        self._joystick = pygame.joystick.Joystick(0)
        self._joystick.init()
        print(
            f"Controller: {self._joystick.get_name()} "
            f"(raw joystick, axis indices assumed)"
        )
        return True

    @property
    def connected(self) -> bool:
        return self._controller is not None or self._joystick is not None

    def close(self) -> None:
        self._controller = None
        self._joystick = None

    def read(self) -> PadState:
        if self._controller is not None:
            return self._read_controller()
        if self._joystick is not None:
            return self._read_joystick()
        return PadState()

    def _read_controller(self) -> PadState:
        c = self._controller
        # SDL reports these as raw int16. Triggers use 0..32767.
        def ax(name: str) -> float:
            return c.get_axis(getattr(pygame, name)) / 32767.0

        def btn(name: str) -> bool:
            return bool(c.get_button(getattr(pygame, name)))

        return PadState(
            lx=ax("CONTROLLER_AXIS_LEFTX"),
            ly=-ax("CONTROLLER_AXIS_LEFTY"),
            rx=ax("CONTROLLER_AXIS_RIGHTX"),
            ry=-ax("CONTROLLER_AXIS_RIGHTY"),
            lt=max(0.0, ax("CONTROLLER_AXIS_TRIGGERLEFT")),
            rt=max(0.0, ax("CONTROLLER_AXIS_TRIGGERRIGHT")),
            dx=btn("CONTROLLER_BUTTON_DPAD_RIGHT") - btn("CONTROLLER_BUTTON_DPAD_LEFT"),
            dy=btn("CONTROLLER_BUTTON_DPAD_UP") - btn("CONTROLLER_BUTTON_DPAD_DOWN"),
            a=btn("CONTROLLER_BUTTON_A"),
            b=btn("CONTROLLER_BUTTON_B"),
            x=btn("CONTROLLER_BUTTON_X"),
            y=btn("CONTROLLER_BUTTON_Y"),
            start=btn("CONTROLLER_BUTTON_START"),
        )

    def _read_joystick(self) -> PadState:
        j = self._joystick
        hat = j.get_hat(0) if j.get_numhats() > 0 else (0, 0)

        def trigger(index: int) -> float:
            # Raw joystick reports triggers as -1 released to 1 pressed.
            return max(0.0, (j.get_axis(index) + 1.0) / 2.0)

        return PadState(
            lx=j.get_axis(0),
            ly=-j.get_axis(1),
            rx=j.get_axis(3),
            ry=-j.get_axis(4),
            lt=trigger(2),
            rt=trigger(5),
            dx=hat[0],
            dy=hat[1],
            a=bool(j.get_button(0)),
            b=bool(j.get_button(1)),
            x=bool(j.get_button(2)),
            y=bool(j.get_button(3)),
            start=bool(j.get_button(7)),
        )


class Mapper:
    """Turns a PadState into a Command, holding the latched state.

    Mode and estop are levels, not events: the current value goes out in every
    frame. The Mega therefore needs no edge detection and recovers its full
    view of the operator's intent from any single frame.
    """

    def __init__(self, deadzone: float, trigger_deadzone: float) -> None:
        self.deadzone = deadzone
        self.trigger_deadzone = trigger_deadzone
        self.mode = MODE_IDLE
        self.estop = False

    def update(self, pad: PadState) -> Command:
        # Estop latches. Releasing the button must not resume walking, so it
        # is cleared deliberately with Start and by nothing else.
        if pad.b:
            self.estop = True
        if pad.start:
            self.estop = False

        if pad.a:
            self.mode = MODE_IDLE
        elif pad.x:
            self.mode = MODE_CRAWL
        elif pad.y:
            self.mode = MODE_TROT

        # Left stick is a heading vector, so it is deadzoned as one.
        lx, ly = radial_deadzone(pad.lx, pad.ly, self.deadzone)

        # Body frame: x forward, y to the robot's left. Stick right is stick
        # +x, which is the robot's -y.
        vx, vy = ly, -lx

        # Positive omega is counter-clockwise, which turns the robot left, so
        # pushing the stick right has to produce a negative omega.
        omega = -axis_deadzone(pad.rx, self.deadzone)

        # Triggers are one bipolar height axis. Right raises, left crouches.
        lt = axis_deadzone(pad.lt, self.trigger_deadzone)
        rt = axis_deadzone(pad.rt, self.trigger_deadzone)
        height = rt - lt

        # D-pad commands the lean directly: held means leaning, released means
        # level. The alternative is to trim a lean incrementally while held,
        # which is finer but adds state the Mega cannot see. Direct is
        # stateless, and the command filter on the Mega softens the step.
        # Roll and pitch are right-handed about the body x and y axes, so
        # positive roll raises the left side and positive pitch drops the nose.
        # D-pad up should raise the nose, hence the negation.
        roll = float(-pad.dx)
        pitch = float(-pad.dy)

        if self.estop:
            return Command(estop=True, mode=self.mode)

        return Command(
            vx=vx, vy=vy, omega=omega,
            roll=roll, pitch=pitch, height=height,
            estop=False, mode=self.mode,
        )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="/dev/serial0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--rate", type=float, default=50.0,
                    help="frames per second, see protocol.md section 6")
    ap.add_argument("--deadzone", type=float, default=0.12)
    ap.add_argument("--trigger-deadzone", type=float, default=0.05)
    ap.add_argument("--verbose", action="store_true",
                    help="print the outgoing command once per second")
    args = ap.parse_args()

    pygame.init()
    pygame.joystick.init()

    ser = serial.Serial(args.port, args.baud, timeout=0, write_timeout=0.5)
    pad = Pad()
    mapper = Mapper(args.deadzone, args.trigger_deadzone)

    if not pad.connected:
        print("No controller yet, sending zero commands until one appears.")

    running = True

    def stop(_signum, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    seq = 0
    period = 1.0 / args.rate
    next_tick = time.monotonic()
    last_report = next_tick
    print(f"Sending {args.rate:g} Hz frames to {args.port} at {args.baud} baud.")

    try:
        while running:
            next_tick += period

            for event in pygame.event.get():
                if event.type == pygame.JOYDEVICEADDED and not pad.connected:
                    pad.open()
                elif event.type == pygame.JOYDEVICEREMOVED:
                    # Zero the command but keep transmitting. The link is
                    # healthy, the operator is simply gone, and a standing
                    # robot is the right response to that.
                    print("Controller disconnected, holding zero.")
                    pad.close()

            command = mapper.update(pad.read()) if pad.connected else Command()

            try:
                ser.write(command.frame(seq))
            except serial.SerialTimeoutException:
                print("Serial write timed out, is the Mega listening?",
                      file=sys.stderr)
            seq = (seq + 1) & 0xFF

            now = time.monotonic()
            if args.verbose and now - last_report >= 1.0:
                last_report = now
                print(f"vx={command.vx:+.2f} vy={command.vy:+.2f} "
                      f"omega={command.omega:+.2f} height={command.height:+.2f} "
                      f"mode={command.mode} estop={int(command.estop)}")

            sleep = next_tick - now
            if sleep > 0:
                time.sleep(sleep)
            else:
                # Fell behind. Resync rather than accumulating a deficit and
                # then bursting frames to catch up.
                next_tick = now
    finally:
        # The Mega's 200 ms timeout is the safety net, not the normal exit
        # path. Say stop explicitly, and repeat it because this is the one
        # message that must not be the one that gets corrupted.
        idle = Command()
        for _ in range(5):
            try:
                ser.write(idle.frame(seq))
            except serial.SerialException:
                break
            seq = (seq + 1) & 0xFF
            time.sleep(0.005)
        ser.close()
        pygame.quit()
        print("Stopped.")

    return 0


if __name__ == "__main__":
    sys.exit(main())
