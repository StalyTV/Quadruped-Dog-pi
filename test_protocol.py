"""Host-side checks for the wire format, with pygame and serial stubbed out.

No controller, no serial port and no dependencies. Run it before touching
anything in controller_read.py that the Mega has to parse:

    python3 test_protocol.py

The parser below is a line-for-line port of the C reference in
docs/protocol.md section 5, so a change that breaks the firmware breaks
this first.
"""
import sys, types, random, math, os

for name in ("pygame", "pygame._sdl2", "pygame._sdl2.controller", "serial"):
    mod = types.ModuleType(name)
    sys.modules[name] = mod
sys.modules["pygame"].init = lambda: None
sys.modules["pygame"].joystick = types.SimpleNamespace(init=lambda: None, get_count=lambda: 0)
sys.modules["pygame"].error = Exception
sys.modules["serial"].SerialTimeoutException = Exception
sys.modules["serial"].SerialException = Exception

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import controller_read as cr

fails = []
def check(label, cond):
    print(("  ok   " if cond else "  FAIL ") + label)
    if not cond:
        fails.append(label)

print("CRC-8/SMBUS")
check("check value over '123456789' is 0xF4", cr.crc8(b"123456789") == 0xF4)
check("empty is 0x00", cr.crc8(b"") == 0x00)

print("Frame layout")
c = cr.Command(vx=1.0, vy=-1.0, omega=0.5, roll=0.0, pitch=-1.0, height=0.25,
               estop=True, mode=cr.MODE_TROT)
f = c.frame(seq=7)
check("length is 12", len(f) == cr.FRAME_LEN)
check("sync bytes", f[0] == 0xA5 and f[1] == 0x51)
check("seq at byte 2", f[2] == 7)
check("vx=+100 at byte 3", f[3] == 100)
check("vy=-100 at byte 4", (f[4] - 256) == -100)
check("omega=+50 at byte 5", f[5] == 50)
check("pitch=-100 at byte 7", (f[7] - 256) == -100)
check("height=+25 at byte 8", f[8] == 25)
check("estop bit set at byte 9", f[9] == cr.BTN_ESTOP)
check("mode at byte 10", f[10] == cr.MODE_TROT)
check("crc over bytes 2..10", f[11] == cr.crc8(f[2:11]))
check("seq wraps at 256", cr.Command().frame(258)[2] == 2)
check("out-of-range clamps, not wraps", cr.Command(vx=5.0).frame(0)[3] == 100)

print("Reference parser from protocol.md section 5")
class Parser:
    """Sliding window, byte-for-byte equivalent to the C frame_push()."""
    def __init__(self):
        self.w = bytearray(12)
    def push(self, b):
        self.w[:11] = self.w[1:]
        self.w[11] = b
        if self.w[0] == 0xA5 and self.w[1] == 0x51 and cr.crc8(self.w[2:11]) == self.w[11]:
            return bytes(self.w)
        return None

def stream(frames):
    return b"".join(frames)

frames = [cr.Command(vx=i / 100, vy=-i / 100, omega=i / 200, mode=i % 3).frame(i)
          for i in range(200)]

p = Parser()
got = [f for b in stream(frames) for f in [p.push(b)] if f]
check("clean stream: all 200 frames recovered", got == frames)

# Drop one byte in the middle of frame 50.
corrupt = bytearray(stream(frames))
del corrupt[50 * 12 + 5]
p = Parser()
got = [f for b in bytes(corrupt) for f in [p.push(b)] if f]
check("dropped byte: the damaged frame is rejected", frames[50] not in got)
check("dropped byte: resyncs, loses at most 2 frames", len(got) >= 198)
check("dropped byte: every accepted frame is intact", all(g in frames for g in got))

# Insert a garbage byte.
corrupt = bytearray(stream(frames))
corrupt.insert(50 * 12 + 5, 0xA5)
p = Parser()
got = [f for b in bytes(corrupt) for f in [p.push(b)] if f]
check("inserted byte: resyncs, loses at most 2 frames", len(got) >= 198)
check("inserted byte: every accepted frame is intact", all(g in frames for g in got))

# A sync pattern occurring inside payload data must not desync the stream.
planted = [cr.Command(vx=-0.91, vy=0.81, omega=-0.91).frame(i) for i in range(100)]
check("payload can contain the sync pattern", b"\xa5\x51" in stream(planted)[2:])
p = Parser()
got = [f for b in stream(planted) for f in [p.push(b)] if f]
check("false sync in payload: all frames still recovered", got == planted)

# Single-bit flips anywhere in the frame must be caught.
random.seed(1)
missed = 0
for _ in range(4000):
    f = bytearray(cr.Command(vx=random.uniform(-1, 1), vy=random.uniform(-1, 1),
                             omega=random.uniform(-1, 1)).frame(random.randint(0, 255)))
    i, bit = random.randrange(2, 12), random.randrange(8)
    f[i] ^= 1 << bit
    if f[0] == 0xA5 and f[1] == 0x51 and cr.crc8(f[2:11]) == f[11]:
        missed += 1
check("4000 single-bit flips, none accepted", missed == 0)

print("Radial deadzone")
check("centre is dead", cr.radial_deadzone(0.05, 0.05, 0.12) == (0.0, 0.0))
check("just outside is near zero, not a jump to 0.12",
      math.hypot(*cr.radial_deadzone(0.13, 0.0, 0.12)) < 0.02)
check("full deflection still reaches 1.0",
      abs(math.hypot(*cr.radial_deadzone(1.0, 0.0, 0.12)) - 1.0) < 1e-9)
check("square-gated diagonal clamps to the unit circle",
      abs(math.hypot(*cr.radial_deadzone(1.0, 1.0, 0.12)) - 1.0) < 1e-9)
dx, dy = cr.radial_deadzone(0.6, 0.3, 0.12)
check("heading is preserved", abs(math.atan2(dy, dx) - math.atan2(0.3, 0.6)) < 1e-12)
check("a small push on one axis is not killed by the other axis",
      cr.radial_deadzone(0.11, 0.5, 0.12)[0] > 0.0)

print("Mapper sign conventions")
m = cr.Mapper(0.12, 0.05)
cmd = m.update(cr.PadState(ly=1.0))
check("stick up walks forward (+vx)", cmd.vx > 0.9 and abs(cmd.vy) < 1e-9)
cmd = m.update(cr.PadState(lx=1.0))
check("stick right strafes right (-vy)", cmd.vy < -0.9)
cmd = m.update(cr.PadState(rx=1.0))
check("right stick right turns right (-omega)", cmd.omega < -0.9)
cmd = m.update(cr.PadState(lt=1.0))
check("left trigger crouches (-height)", cmd.height < -0.9)
cmd = m.update(cr.PadState(rt=1.0))
check("right trigger raises (+height)", cmd.height > 0.9)
cmd = m.update(cr.PadState(dy=1))
check("D-pad up raises the nose (-pitch)", cmd.pitch < 0)

print("Estop and mode latching")
m = cr.Mapper(0.12, 0.05)
m.update(cr.PadState(y=True))
check("Y selects trot", m.mode == cr.MODE_TROT)
cmd = m.update(cr.PadState(b=True, ly=1.0))
check("B latches estop and zeroes the twist", cmd.estop and cmd.vx == 0.0)
cmd = m.update(cr.PadState(ly=1.0))
check("releasing B does not resume walking", cmd.estop and cmd.vx == 0.0)
check("mode survives the estop", cmd.mode == cr.MODE_TROT)
cmd = m.update(cr.PadState(start=True, ly=1.0))
check("Start clears the estop", not cmd.estop)

print()
print(f"{len(fails)} failed" if fails else "all checks passed")
sys.exit(1 if fails else 0)
