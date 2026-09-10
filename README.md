# Quadruped Dog, Raspberry Pi side

Reads an Xbox controller over Bluetooth and sends twist commands to the
Arduino Mega over UART. The firmware, the design documentation and the
canonical copy of the wire protocol live in
[StalyTV/Quadruped-Dog-ino](https://github.com/StalyTV/Quadruped-Dog-ino).

This side owns the controller mapping, the deadzones and the failsafe. It
sends normalised intent only, as percentages of maxima configured on the
Mega, and knows nothing about link lengths, gait or kinematics. The split is
described in `design.md` section 2 of the firmware repository.

## Running

    pip3 install -r requirements.txt
    python3 controller_read.py

Options: `--port` (default `/dev/serial0`), `--baud` (115200), `--rate`
(50 Hz), `--deadzone` (0.12), `--verbose` to print the outgoing command once
a second.

## Controls

| Input             | Effect                                          |
|-------------------|-------------------------------------------------|
| Left stick        | Body velocity. Direction and speed are continuous |
| Right stick x     | Turn rate. Combines with the left stick          |
| Triggers          | Body height. Right raises, left crouches         |
| D-pad up/down     | Pitch lean                                       |
| D-pad left/right  | Roll lean                                        |
| A / X / Y         | Mode: idle, crawl, trot                          |
| B                 | Estop. Latches                                   |
| Start             | Clear the estop                                  |

Everything combines. There is no separate walk or turn mode, because turning
falls out of the twist rather than being a special case; see `kinematics.md`
section 5.2 in the firmware repository.

## Protocol

`docs/protocol.md` is a copy. The firmware repository holds the canonical
version, and changes go there first.

## Tests

    python3 test_protocol.py

Checks the CRC, the frame layout, resynchronisation after a dropped or
inserted byte, the deadzone, and the sign conventions. No controller, no
serial port and no dependencies needed.
