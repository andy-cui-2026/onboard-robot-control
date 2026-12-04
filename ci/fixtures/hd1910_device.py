# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""HD1910 register model for isolated device fixtures."""

import struct

# Register layout from board-control/tests/hd1910_control.rs.
TORQUE = 40
GOAL = 42
POSITION = 56
INITIAL_POSITION = 2048


def register_file(device):
    regs = bytearray(80)
    regs[:6] = bytes([3, 46, 0, 10, 0, device])
    regs[8] = 1
    struct.pack_into("<HH", regs, 9, 300, 3900)
    regs[18], regs[30], regs[33] = 52, 1, 4
    struct.pack_into("<HHH", regs, GOAL, INITIAL_POSITION + 2, 300, 50)
    struct.pack_into("<HH", regs, POSITION, INITIAL_POSITION, 0)
    regs[62:64] = bytes([112, 33])
    return regs


def handle(frame, registers):
    if len(frame) < 8 or frame[:2] != b"\xff\xff" or sum(frame[2:]) % 256 != 255:
        raise ValueError(f"Invalid instruction frame {frame.hex()}")
    device, _, instruction, address, width = frame[2:7]
    data = frame[7:-1]
    replies, updates = [], []
    if not width or address + width > len(next(iter(registers.values()))):
        raise ValueError(f"Invalid register window {frame.hex()}")
    if instruction in (0x02, 0x82):
        if instruction == 0x02 and data:
            raise ValueError("Unexpected parameters in unicast read")
        if instruction == 0x82 and (device != 254 or not data or len(set(data)) != len(data)):
            raise ValueError("Invalid group read")
        for member in reversed([device] if instruction == 0x02 else data):
            body = bytes([member, width + 2, 0]) + registers[member][address:address + width]
            replies.append(b"\xff\xff" + body + bytes([~sum(body) & 255]))
    elif device == 254 and instruction == 0x83:
        if (address, width) not in ((TORQUE, 1), (GOAL, 2)) or not data or len(data) % (width + 1):
            raise ValueError(f"Unexpected sync write {frame.hex()}")
        members = data[::width + 1]
        if len(set(members)) != len(members):
            raise ValueError("Duplicate write target")
        for offset in range(0, len(data), width + 1):
            member = data[offset]
            value = data[offset + 1:offset + 1 + width]
            if address == TORQUE and value not in (b"\x00", b"\x01"):
                raise ValueError("Invalid torque command")
            registers[member][address:address + width] = value
            updates.append({"id": member, "register": address, "value": int.from_bytes(value, "little")})
    else:
        raise ValueError(f"Unsupported instruction {frame.hex()}")
    return replies, updates
