#!/usr/bin/env python3
"""Acts as a Driver Station for the simulator: enables teleop and drives a fixed script.

Talks to WPILib's halsim_ds_socket extension over UDP (port 1110), using the same packet
format as the real Driver Station. Needs nothing but Python 3.
"""
import socket
import struct
import sys
import time

ROBOT_ADDRESS = ("127.0.0.1", 1110)
PACKET_PERIOD_SECS = 0.02
CONTROL_ENABLED = 0x04
ALLIANCE_BLUE_1 = 3
JOYSTICK_TAG = 0x0C
XBOX_AXIS_COUNT = 6
XBOX_BUTTON_COUNT = 10
LEFT_X, LEFT_Y, RIGHT_X = 0, 1, 4
BUTTON_B = 2

# (seconds, enabled, {axis: value}, [pressed buttons]) - stick values are -1..1
DRIVE_SCRIPT = [
    (1.0, False, {}, []),
    (2.0, True, {LEFT_Y: -0.8}, []),  # forward
    (2.0, True, {LEFT_X: -0.6}, []),  # strafe right
    (2.0, True, {RIGHT_X: -0.7}, []),  # turn counter-clockwise
    (0.2, True, {}, [BUTTON_B]),  # re-zero heading
    (2.0, True, {LEFT_Y: -0.6, RIGHT_X: 0.5}, []),  # forward while turning clockwise
    (1.0, False, {}, []),
]


def axis_byte(value):
    clamped = max(-1.0, min(1.0, value))
    return struct.pack("b", round(clamped * 127))


def joystick_tag(axes, buttons):
    axis_bytes = b"".join(axis_byte(axes.get(i, 0.0)) for i in range(XBOX_AXIS_COUNT))
    button_mask = sum(1 << (button - 1) for button in buttons)
    button_bytes = button_mask.to_bytes((XBOX_BUTTON_COUNT + 7) // 8, "big")
    body = (
        bytes([JOYSTICK_TAG, XBOX_AXIS_COUNT])
        + axis_bytes
        + bytes([XBOX_BUTTON_COUNT])
        + button_bytes
        + bytes([0])  # no POV hats
    )
    return bytes([len(body)]) + body


def packet(sequence, enabled, axes, buttons):
    control = CONTROL_ENABLED if enabled else 0
    header = struct.pack(">HBBBB", sequence & 0xFFFF, 0x01, control, 0, ALLIANCE_BLUE_1)
    return header + joystick_tag(axes, buttons)


def run_script():
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sequence = 0
    for duration, enabled, axes, buttons in DRIVE_SCRIPT:
        step_end = time.monotonic() + duration
        while time.monotonic() < step_end:
            sender.sendto(packet(sequence, enabled, axes, buttons), ROBOT_ADDRESS)
            sequence += 1
            time.sleep(PACKET_PERIOD_SECS)
    print(f"ds_drive: sent {sequence} packets", file=sys.stderr)


if __name__ == "__main__":
    run_script()
