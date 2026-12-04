# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Isolated G474 CDC endpoint and wire model for control fixtures."""

import os
import pty
import select
import struct
import subprocess
from threading import Event, Thread
from time import monotonic_ns
import tty
import zlib


def encode(kind, generation, seq, payload):
    raw = struct.pack("<BBHQI", 2, kind, len(payload), generation, seq) + payload
    raw += struct.pack("<I", zlib.crc32(raw))
    encoded = bytearray(b"\0")
    start = 0
    for byte in raw:
        if byte:
            encoded.append(byte)
        if not byte or len(encoded) - start == 255:
            encoded[start] = len(encoded) - start
            start = len(encoded)
            encoded.append(0)
    encoded[start] = len(encoded) - start
    return encoded + b"\0"


def decode(encoded):
    raw = bytearray()
    while encoded:
        count = encoded[0]
        assert 0 < count <= len(encoded)
        raw.extend(encoded[1:count])
        encoded = encoded[count:]
        if count != 255 and encoded:
            raw.append(0)
    version, kind, length, generation, sequence = struct.unpack("<BBHQI", raw[:16])
    assert version == 2 and len(raw) == length + 20
    assert struct.unpack("<I", raw[-4:])[0] == zlib.crc32(raw[:-4])
    return kind, generation, sequence, raw[16:-4]


class Cdc:
    def __init__(self, directory, endpoint, firmware):
        self.endpoint = endpoint
        self.firmware = firmware
        class_path = directory / "tty"
        self.node = class_path / "ttyACM0"
        self.node.mkdir(parents=True)
        usb = directory / "usb"
        interface = usb / "interface"
        interface.mkdir(parents=True)
        for path, devtype in ((usb, "usb_device"), (interface, "usb_interface")):
            (path / "subsystem").symlink_to("/sys/bus/usb")
            (path / "uevent").write_text(f"DEVTYPE={devtype}\n")
        (interface / "driver").symlink_to("/sys/bus/usb/drivers/cdc_acm")
        (self.node / "device").symlink_to(interface)
        for name, value in (("idVendor", "0483"), ("idProduct", "5740"), ("serial", "fixture-g474")):
            (usb / name).write_text(value)
        subprocess.run(["mount", "--bind", class_path, "/sys/class/tty"], check=True)
        self.events = []
        self.heartbeats = []
        self.home_received = Event()
        self.drop_home = False
        self.drop_stop = False
        self.extended_reports = False
        self.periodic_status = True
        self.stop_received_at = None
        self.stop_ack_after = None
        self.reconnect()

    def reconnect(self):
        self.master, self.slave = pty.openpty()
        os.set_blocking(self.master, False)
        tty.setraw(self.slave)
        self.endpoint.unlink(missing_ok=True)
        self.endpoint.symlink_to(os.ttyname(self.slave))
        rdev = os.fstat(self.slave).st_rdev
        (self.node / "dev").write_text(f"{os.major(rdev)}:{os.minor(rdev)}\n")
        self.stop_thread = Event()
        self.thread = Thread(target=self.serve)
        self.thread.start()

    def disconnect(self):
        self.stop_thread.set()
        self.thread.join()
        os.close(self.master)
        os.close(self.slave)
        self.master = None

    def close(self):
        if self.master is not None:
            self.disconnect()
        subprocess.run(["umount", "/sys/class/tty"], check=True)

    def serve(self):
        sequence = 0
        generation = None
        request = 0
        calibrated = 0
        subscribed = False
        position = (0.0, 0.0)
        pending = b""

        def send(kind, payload):
            nonlocal sequence
            sequence += 1
            if select.select([], [self.master], [], 0)[1]:
                packet = encode(kind, generation, sequence, payload)
                assert os.write(self.master, packet) == len(packet)

        def status():
            payload = bytearray(280 if subscribed else 268)
            payload[2] = calibrated
            struct.pack_into("<I", payload, 8, request)
            struct.pack_into("<fff", payload, 12 + 4 * 52, *position, 1.25)
            struct.pack_into("<f", payload, 12 + 4 * 56, float(bool(calibrated)))
            struct.pack_into("<f", payload, 12 + 4 * 63, 2.0)
            send(6, payload)

        while not self.stop_thread.is_set():
            if select.select([self.master], [], [], 0.010)[0]:
                pending += os.read(self.master, 4096)
            while pending:
                separator = b"\n" if pending.startswith(b"G") else b"\0"
                packet, found, rest = pending.partition(separator)
                if not found:
                    break
                pending = rest
                if separator == b"\n":
                    magic, nonce, watchdog = packet.decode().split()
                    assert magic == "GIMBAL2" and watchdog == "200"
                    generation, sequence, request, calibrated = int(nonce, 16), 0, 0, 0
                    subscribed = False
                    self.events.append(("hello", generation))
                    capabilities = 127 | (0xC00 if self.extended_reports else 0)
                    send(1, struct.pack("<BBHI40s", 2, 0, capabilities, 200, self.firmware.encode()))
                    status()
                    continue
                kind, original, command_sequence, payload = decode(packet)
                assert original == generation
                if kind == 5:
                    self.events.append(("heartbeat", command_sequence))
                    self.heartbeats.append(monotonic_ns())
                    continue
                if kind == 25:
                    assert self.extended_reports and not payload
                    self.events.append(("extended-status", command_sequence))
                    subscribed = True
                    status()
                    continue
                assert kind == 2
                code = payload[0]
                self.events.append((code, command_sequence))
                if code == 14 and self.drop_home:
                    self.home_received.set()
                    continue
                if code == 1:
                    self.stop_received_at = monotonic_ns()
                    if self.drop_stop:
                        continue
                    if self.stop_ack_after is not None:
                        remaining = max(0, self.stop_ack_after - self.stop_received_at)
                        if self.stop_thread.wait(remaining / 1e9):
                            return
                request = command_sequence
                if code == 1:
                    calibrated = 0
                    position = (0.0, 0.0)
                elif code == 12:
                    calibrated = 3
                elif code == 13:
                    position = struct.unpack_from("<ff", payload, 2)
                elif code == 14:
                    position = (0.0, 0.0)
                else:
                    raise AssertionError(f"Unexpected G474 command {code}")
                send(3, struct.pack("<IBBBB", request, 1, 0, 0, calibrated))
                status()
            if generation is not None and self.periodic_status:
                status()
