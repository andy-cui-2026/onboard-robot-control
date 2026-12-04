#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Exercise the G474 service in a private sysfs mount namespace."""

from contextlib import closing
import fcntl
import json
from copy import deepcopy
import os
from pathlib import Path
import select
import socket
import sqlite3
import subprocess
import sys
from tempfile import TemporaryDirectory
import termios
import time

from g474_device import Cdc
from rig import Rig, acquire, await_result, deadline, query, release, submit
from managed_fleet import profile, span
from observation_stream import connect, frame


class ManagedGimbal(Rig):
    def __init__(self, binaries, directory, cdc, operator, command_budget_ms=800,
                 service_period_ms=12, status_budget_ms=10):
        super().__init__(binaries, directory)
        self.operator = operator
        config = profile(self, "independent")
        config["hardware"] = dict(endpoint=str(cdc.endpoint), baud=115200, vid=0x0483, pid=0x5740,
                                   serial="fixture-g474", firmware=cdc.firmware, watchdog_ms=200,
                                   adoption_bound=span(40), ack_wait=span(140), receipt_capacity=32)
        control = config["control"]
        control["device"] = {"resource": "g474"}
        discrete = control["modes"][0]
        del discrete["synchronized_feedback"]
        discrete["scope"] = dict(
            yaw_deg=[-30, 20], pitch_deg=[-10, 12],
            service_period=span(service_period_ms), status_budget=span(status_budget_ms),
            command_budget=span(command_budget_ms))
        control["modes"].append(discrete | {"name": "fine", "scope": discrete["scope"] | {"yaw_deg": [-10, 15]}})
        control["sources"][0]["modes"].append("fine")
        self.observation = self.directory / "run" / "gimbal-feedback.sock"
        config["control"]["observation_readers"] = 1
        config["sockets"]["observations"] = [
            dict(path=str(self.observation), uid=os.getuid(), feedback=True,
                 receipts=False, capacity=8, check_period=span(10))]
        self.config = self.directory / "runtime.json"
        self.config.write_text(json.dumps(config))
        self.control = Path(config["sockets"]["control"])

    @property
    def socket(self):
        return self.control

    def start(self, expected="Standby"):
        self.server = subprocess.Popen(self.command("serve"), stdout=subprocess.PIPE,
                                       stderr=subprocess.PIPE, text=True)
        assert select.select([self.server.stdout], [], [], 5)[0]
        ready = self.server.stdout.readline()
        assert ready, self.server.communicate(timeout=2)[1]
        assert json.loads(ready)["state"] == expected

    def client(self):
        client = subprocess.Popen([self.operator, "--socket", self.socket, "session"],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, text=True)
        self.clients.append(client)
        return client

    def command(self, action):
        return [gimbal_control, action, "--config", self.config]


def grant_request(rig, client, number):
    mode = rig.call(client, {"QueryMode": {"binding": "fixture-binding", "mode": "discrete"}})["Mode"]
    gimbal = mode["gimbal_control"]
    assert gimbal["yaw_deg"] == [-30, 20] and gimbal["pitch_deg"] == [-10, 12]
    request = acquire(number)
    request["Acquire"].update(resources=[gimbal["resource"]], until=gimbal["grant_until"])
    return request


def establish(rig, client, number):
    return rig.call(client, grant_request(rig, client, number))["Granted"]


def command(rig, owner, number, grant, action):
    request = submit(number, grant["grant"], {"Gimbal": action})
    request["Submit"]["until"] = grant["until"]
    return request, rig.call(owner, request)


def management(rig, action="status"):
    return json.loads(subprocess.check_output(rig.command(action), text=True, timeout=2))


def expect_body(rig, expected):
    end = time.monotonic() + 2
    while True:
        report = management(rig)
        if report.get("body_feedback_available") is expected:
            return
        assert time.monotonic() < end, report
        time.sleep(0.01)


def check_body_status(rig, hardware, joints):
    config = json.loads(rig.config.read_text())
    config["hardware"]["body"] = hardware
    config["control"]["modes"][0]["scope"]["body_joints"] = joints
    rig.config.write_text(json.dumps(config))

    def send(connection, record):
        payload = json.dumps(record).encode()
        connection.sendall(len(payload).to_bytes(4, "little") + payload)

    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as provider:
        provider.bind(hardware["attitude"]["socket"])
        provider.listen(1)
        provider.settimeout(2)
        rig.start()
        connection, _ = provider.accept()
        with connection:
            expect_body(rig, False)
            sample = {
                "version": 2, "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                "time_namespace": os.stat("/proc/self/ns/time").st_ino, "source_generation": 1,
                "orientation_wxyz": [1.0, 0.0, 0.0, 0.0],
                "angular_velocity_rad_per_s": [0.0, 0.0, 0.0], "projected_gravity": [0.0, 0.0, -1.0],
            }

            def refresh():
                now = time.monotonic_ns()
                send(connection, sample | {"first_observed_ns": now, "last_observed_ns": now})
                expect_body(rig, True)

            refresh()
            send(connection, None)
            expect_body(rig, False)
            refresh()
            expect_body(rig, False)
            refresh()
        expect_body(rig, False)
        assert "body_feedback_available" not in management(rig, "drain")
    rig.server.terminate()
    assert rig.server.wait(timeout=4) == 0
    print("G474 management read the configured attitude's readiness, withdrawal, expiry and EOF", flush=True)


def check_extended_pitch(rig, cdc, hardware, joints):
    config = json.loads(rig.config.read_text())
    config["hardware"]["body"] = hardware
    config["control"]["modes"][0]["scope"]["body_joints"] = joints
    rig.config.write_text(json.dumps(config))

    cdc.extended_reports = True
    marker = len(cdc.events)
    rig.start()
    owner = rig.client()
    mode = rig.call(owner, {"QueryMode": {"binding": "fixture-binding", "mode": "fine"}})
    scope = mode["Mode"]["gimbal_control"]
    assert "roll_deg" not in scope, scope
    request = acquire(1)
    request["Acquire"].update(mode="fine", resources=[scope["resource"]], until=scope["grant_until"])
    grant = rig.call(owner, request)["Granted"]
    with connect(rig.operator, rig.observation) as watch:
        try:
            assert "Started" in frame(watch)
            for number in range(1, 9):
                _, calibrated = command(rig, owner, number, grant, "Calibrate")
                if calibrated != {"Denied": "gimbal device owner is busy"}:
                    break
                time.sleep(0.005)
            assert calibrated["GimbalSubmitted"]["adoption"] == "Adopted", calibrated
            for _ in range(20):
                feedback = frame(watch)["GimbalFeedback"]
                if feedback["estimate"]:
                    break
            assert feedback["grant"] == grant["grant"], feedback
            assert feedback["device_generation"] == grant["device_generation"], feedback
            assert feedback["estimate"]["pitch_reference"] == "CommandCenter", feedback
            assert "body_joints" not in feedback and "body_joints_supported" not in feedback, feedback
            stop, original = command(rig, owner, 9, grant, "Stop")
            assert original["GimbalSubmitted"]["adoption"] == "Adopted", original
            assert rig.call(owner, query("Submit", 9)) == rig.call(owner, stop) == original
            assert [kind for kind, _ in cdc.events[marker:] if kind != "heartbeat"] == [
                "hello", "extended-status", 12, 1,
            ]
            closed = rig.call(owner, release(1, "Grant", grant["grant"]))
            assert closed["Closed"]["handed_back"], closed
            assert closed["Closed"]["device_generation"] == grant["device_generation"], closed
            assert rig.call(owner, query("Acquire", 1)) == rig.call(owner, query("Release", 1)) == closed
        finally:
            watch.terminate()
    rig.server.terminate()
    assert rig.server.wait(timeout=4) == 0
    print("G474 extended status retained the command-center pitch zero without a body companion", flush=True)


binaries = Path(sys.argv[1])
operator = Path(sys.argv[2]).resolve()
gimbal_control = Path(sys.argv[3]).resolve(strict=True)

with TemporaryDirectory(prefix="managed-g474-") as work:
    root = Path(work)
    (root / "fleet").mkdir()
    (root / "gimbal").mkdir()
    with (
        closing(Cdc(root, root / "g474-endpoint", "fixture-main")) as cdc,
        closing(ManagedGimbal(binaries, root / "gimbal", cdc, operator)) as rig,
        closing(Rig(binaries, root / "fleet")) as fleet,
    ):
        slow_dir = root / "slow-service"
        slow_dir.mkdir()
        with closing(ManagedGimbal(binaries, slow_dir, cdc, operator,
                                   service_period_ms=30, status_budget_ms=10)) as slow:
            rejected = subprocess.run(slow.command("serve"), capture_output=True, text=True, timeout=3)
            assert rejected.returncode != 0 and "hardware service window" in rejected.stderr
            assert not cdc.events, cdc.events
            print(json.dumps({"slow_service_period_ms": 30, "status_budget_ms": 10,
                              "qualification": rejected.stderr.strip(), "wire": cdc.events}), flush=True)
        idle_dir = root / "idle-service"
        idle_dir.mkdir()
        with closing(ManagedGimbal(binaries, idle_dir, cdc, operator)) as idle:
            idle_config = json.loads(idle.config.read_text())
            idle_config["control"].update(valid_for=span(250), reclaim_after=span(1250))
            idle.config.write_text(json.dumps(idle_config))
            idle.start()
            assert "body_feedback_available" not in management(idle)
            time.sleep(1.3)
            observer = idle.client()
            mode = idle.call(observer, {"QueryMode": {"binding": "fixture-binding", "mode": "fine"}})
            assert 0 < mode["Mode"]["gimbal_control"]["grant_until"]["ns"] - time.monotonic_ns() <= 250_000_000
            with connect(operator, idle.observation) as watch:
                assert "Started" in frame(watch)
                watch.terminate()
            assert not cdc.events
            idle.server.terminate()
            assert idle.server.wait(timeout=4) == 0
            print(json.dumps({"gimbal_binding_survived_original_window": True,
                              "observer_joined": True, "device_frames": 0}), flush=True)
        valid = json.loads(rig.config.read_text())
        rig.config.write_text(json.dumps(valid | {"hardware": {"buses": []}}))
        for action in ("serve", "status"):
            rejected = subprocess.run(rig.command(action), capture_output=True, text=True, timeout=3)
            assert rejected.returncode == 1 and "unknown field `buses`" in rejected.stderr, rejected
        assert not cdc.events
        for container, field, value in (
            (lambda config: config["control"]["device"], "max_feedback_age", span(500)),
            (lambda config: config["control"]["modes"][0], "synchronized_feedback", False),
            (lambda config: config["control"]["modes"][0]["scope"], "resource", "g474"),
            (lambda config: config["control"]["modes"][0]["scope"], "calibration", "fixture-calibration"),
        ):
            stale = deepcopy(valid)
            container(stale)[field] = value
            rig.config.write_text(json.dumps(stale))
            rejected = subprocess.run(rig.command("serve"), capture_output=True, text=True, timeout=3)
            assert rejected.returncode == 1 and f"unknown field `{field}`" in rejected.stderr, rejected
            assert not cdc.events
        body = deepcopy(valid)
        body["hardware"]["body"] = {
            "attitude": {"socket": str(root / "board-attitude.sock"), "provider_uid": os.getuid()},
            "reference": {
                "gimbal_to_base_wxyz": [1.0, 0.0, 0.0, 0.0], "maximum_age_ms": 180,
                "maximum_prediction_ms": 20, "maximum_uncertainty_us": 10000,
                "clock_refresh": span(80), "maximum_clock_drift_ppm": 50,
            },
        }
        mode = body["control"]["modes"][0]["scope"]
        mode["body_joints"] = {"roll_deg": [-10, 10], "max_report_age": span(41)}
        rig.config.write_text(json.dumps(body))
        subprocess.run(rig.command("check-config"), capture_output=True, text=True, timeout=3, check=True)
        for report_age_ms in (39, 40):
            mode["body_joints"]["max_report_age"] = span(report_age_ms)
            rig.config.write_text(json.dumps(body))
            for action in ("check-config", "serve"):
                rejected = subprocess.run(rig.command(action), capture_output=True, text=True, timeout=3)
                assert rejected.returncode == 1 and "must exceed the adoption bound" in rejected.stderr, rejected
                assert not cdc.events and not Path(body["ledger"]).exists()
        print("G474 body report age qualified before device access or ledger creation", flush=True)
        mode["body_joints"]["max_report_age"] = span(41)
        for field, value, reason in (
            ("gimbal_to_base_wxyz", [0.0] * 4, "invalid G474 body mounting or timing qualification"),
            ("maximum_age_ms", 40, "G474 body maximum age must exceed the qualified adoption bound"),
        ):
            invalid_body = deepcopy(body)
            invalid_body["hardware"]["body"]["reference"][field] = value
            rig.config.write_text(json.dumps(invalid_body))
            for action in ("check-config", "serve"):
                rejected = subprocess.run(rig.command(action), capture_output=True, text=True, timeout=3)
                assert rejected.returncode == 1 and reason in rejected.stderr, rejected
                assert not cdc.events and not Path(body["ledger"]).exists()
                assert not Path(body["sockets"]["lock"]).exists()
        print("G474 body mounting and maximum age rejected by cold check and serve", flush=True)
        body_dir = root / "body-status"
        body_dir.mkdir()
        with closing(ManagedGimbal(binaries, body_dir, cdc, operator)) as body_status:
            check_body_status(body_status, body["hardware"]["body"],
                              mode["body_joints"] | {"max_report_age": span(41)})
        assert not cdc.events
        rig.config.write_text(json.dumps(valid))
        rig.start()
        assert not cdc.events
        fleet.start()
        f = fleet.client()
        fleet_grant = fleet.call(f, acquire(1))["Granted"]["grant"]
        assert "Submitted" in fleet.call(f, submit(1, fleet_grant, "HoldAndEnable"))

        owner, reviewer = rig.client(), rig.client()
        fine = rig.call(owner, {"QueryMode": {"binding": "fixture-binding", "mode": "fine"}})["Mode"]["gimbal_control"]
        assert fine["resource"] == "g474" and fine["yaw_deg"] == [-10, 15]
        wrong = grant_request(rig, owner, 50)
        wrong["Acquire"].update(mode="fine", resources=["other-gimbal"])
        assert "Denied" in rig.call(owner, wrong) and not cdc.events
        grant = establish(rig, owner, 1)
        rejected = {"Relative": {"yaw_deg": 21, "pitch_deg": 0}}
        assert "Denied" in command(rig, owner, 1, grant, rejected)[1]
        with connect(operator, rig.observation) as watch:
            try:
                assert "Started" in frame(watch)
                uncalibrated = frame(watch)["GimbalFeedback"]
                assert uncalibrated["grant"] == grant["grant"] and uncalibrated["estimate"] is None
                for number, action in enumerate(("Calibrate", "Home", {"Relative": {"yaw_deg": 5, "pitch_deg": -2}}), 2):
                    request, receipt = command(rig, owner, number, grant, action)
                    assert receipt["GimbalSubmitted"]["adoption"] == "Adopted", receipt
                    assert rig.call(reviewer, query("Submit", number)) == receipt
                    before = [event for event in cdc.events if isinstance(event[0], int)]
                    assert rig.call(owner, request) == receipt
                    assert [event for event in cdc.events if isinstance(event[0], int)] == before
                for _ in range(20):
                    status = frame(watch)["GimbalFeedback"]
                    if status["estimate"] == {"yaw_deg": 5.0, "pitch_deg": -2.0, "yaw_rate_deg_per_s": 1.25}:
                        assert status["grant"] == grant["grant"]
                        break
                else:
                    raise AssertionError("Missing qualified G474 feedback")

                heartbeat_start = len(cdc.heartbeats)
                heartbeat_limit = time.monotonic() + 0.4
                while len(cdc.heartbeats) < heartbeat_start + 3 and time.monotonic() < heartbeat_limit:
                    time.sleep(0.002)
                heartbeats = cdc.heartbeats[heartbeat_start:]
                assert len(heartbeats) >= 3, cdc.events
                print(json.dumps({"active_heartbeat_rx_monotonic_ns": heartbeats}), flush=True)

                cdc.drop_home = True
                blocked = submit(5, grant["grant"], {"Gimbal": "Home"})
                blocked["Submit"]["until"] = grant["until"]
                rig.send(owner, blocked)
                assert cdc.home_received.wait(2)
                move = submit(2, fleet_grant, {"Positions": [{"joint": "elbow", "rad": 0.125}]})
                assert fleet.call(f, move)["Submitted"]["axes"][0]["adoption"] == "Adopted"
                closed = rig.call(reviewer, release(1, "Grant", grant["grant"]))
                assert closed["Closed"]["handed_back"], closed
                original = rig.receive(owner)
                assert original["GimbalSubmitted"]["transmission"] == "Sent"
                assert original["GimbalSubmitted"]["adoption"] == "Unknown"
                assert rig.call(reviewer, query("Release", 1)) == closed
                assert rig.call(reviewer, query("Submit", 5)) == original
                assert rig.call(owner, blocked) == original
                assert [event for event, _ in cdc.events if isinstance(event, int)] == [12, 14, 13, 14, 1]
                heartbeat_count = len(cdc.heartbeats)
                time.sleep(0.06)
                assert len(cdc.heartbeats) == heartbeat_count
                assert fleet.call(f, query("Acquire", 1))["Granted"]["grant"] == fleet_grant
                assert fleet.call(f, release(1, "Grant", fleet_grant))["Closed"]["handed_back"]
                print(json.dumps({"commands": cdc.events, "feedback": status, "interrupted": original,
                                  "release": closed, "independent_fleet_writes": fleet.writes()}), flush=True)
            finally:
                watch.terminate()

        cdc.drop_home = False
        second = establish(rig, owner, 2)
        original_command, original_calibration = command(rig, owner, 6, second, "Calibrate")
        assert original_calibration["GimbalSubmitted"]["adoption"] == "Adopted"
        boundary = len(cdc.events)
        rig.crash()
        fcntl.ioctl(cdc.slave, termios.TIOCNXCL)
        rig.start("NeedsSettlement")
        recovered = rig.client()
        old = rig.call(recovered, query("Acquire", 2))["Closed"]
        assert not old["handed_back"] and old["device_generation"] == second["device_generation"]
        assert rig.call(recovered, original_command) == original_calibration
        assert not any(event == "hello" or isinstance(event, int) for event, _ in cdc.events[boundary:])
        cdc.drop_stop = True
        first_release = release(2, "Grant", second["grant"])
        unresolved = rig.call(recovered, first_release)
        assert not unresolved["Closed"]["handed_back"]
        assert rig.call(recovered, first_release) == unresolved
        cdc.drop_stop = False
        retry = release(3, "Grant", second["grant"])
        settled = rig.call(recovered, retry)
        assert settled["Closed"]["handed_back"]
        assert settled["Closed"]["device_generation"] == second["device_generation"]
        assert "fresh recovery handshake" in settled["Closed"]["evidence"]
        assert rig.call(recovered, query("Acquire", 2)) == settled
        assert rig.call(recovered, retry) == settled
        assert rig.call(recovered, original_command) == original_calibration
        recovery = [(event, sequence) for event, sequence in cdc.events[boundary:] if event != "heartbeat"]
        assert [event for event, _ in recovery] == ["hello", 1, 1], recovery
        print(json.dumps({"recovery_wire": recovery, "first_release": unresolved, "original_close": settled,
                          "original_submission": original_calibration}), flush=True)

        detached = establish(rig, recovered, 3)
        _, enabled = command(rig, recovered, 7, detached, "Calibrate")
        assert enabled["GimbalSubmitted"]["adoption"] == "Adopted"
        marker = len(cdc.events)
        recovered.stdin.close()
        recovered.stdin = None
        assert recovered.wait(timeout=3) == 0
        inspector = rig.client()
        ended = await_result(rig, inspector, query("Acquire", 3), time.monotonic() + 3)
        assert ended["Closed"]["handed_back"]
        assert [kind for kind, _ in cdc.events[marker:] if kind != "heartbeat"] == [1]

        broken = establish(rig, inspector, 4)
        command_before_disconnect, saved = command(rig, inspector, 8, broken, "Calibrate")
        assert saved["GimbalSubmitted"]["adoption"] == "Adopted"
        marker = len(cdc.events)
        cdc.disconnect()
        old = await_result(rig, inspector, query("Acquire", 4), time.monotonic() + 3)
        assert not old["Closed"]["handed_back"]
        cdc.reconnect()
        assert rig.call(inspector, query("Submit", 8)) == saved
        assert rig.call(inspector, command_before_disconnect) == saved
        status_req = subprocess.run(rig.command("status"), check=True, capture_output=True, text=True, timeout=3)
        assert json.loads(status_req.stdout)["state"] == "NeedsSettlement"
        assert cdc.events[marker:] == []
        explicit = release(4, "Grant", broken["grant"])
        fixed = rig.call(inspector, explicit)
        wire = cdc.events[marker:]
        print(json.dumps({"live_disconnect_prior": old, "live_recovery": fixed, "wire": wire}), flush=True)
        assert fixed["Closed"]["handed_back"]
        assert rig.call(inspector, query("Acquire", 4)) == rig.call(inspector, explicit) == fixed
        assert rig.call(inspector, query("Submit", 8)) == saved
        assert [kind for kind, _ in wire] == ["hello", 1]

        durable_retry = establish(rig, inspector, 5)
        ledger_path = json.loads(rig.config.read_text())["ledger"]
        marker = len(cdc.events)
        with closing(sqlite3.connect(ledger_path)) as ledger:
            ledger.execute("""
                CREATE TRIGGER fail_handoff BEFORE UPDATE OF occupies ON operations
                WHEN OLD.kind = 'acquire' AND OLD.occupies = 1 AND NEW.occupies = 0
                BEGIN SELECT RAISE(ABORT, 'fixture handoff commit failure'); END;
            """)
            closer = rig.client()
            rig.send(closer, release(5, "Grant", durable_retry["grant"]))
            assert closer.wait(timeout=3) != 0 and not closer.stdout.read()
            assert [kind for kind, _ in cdc.events[marker:] if kind != "heartbeat"] == [1]
            assert ledger.execute("SELECT occupies FROM operations WHERE id = ?",
                                  (durable_retry["grant"],)).fetchone() == (1,)
            assert rig.call(inspector, query("Release", 5)) == "NotFound"
            ledger.execute("DROP TRIGGER fail_handoff")
        first, second = rig.client(), rig.client()
        retry_first = release(6, "Grant", durable_retry["grant"])
        retry_second = release(7, "Grant", durable_retry["grant"])
        rig.send(first, retry_first)
        rig.send(second, retry_second)
        outcomes = [rig.receive(first), rig.receive(second)]
        durable = rig.call(inspector, query("Acquire", 5))
        assert durable["Closed"]["handed_back"]
        assert durable["Closed"]["device_generation"] == durable_retry["device_generation"]
        assert all(outcome in ("Pending", durable) for outcome in outcomes), outcomes
        for number, request in ((6, retry_first), (7, retry_second)):
            assert rig.call(inspector, query("Release", number)) == rig.call(inspector, request) == durable
        retry_wire = [kind for kind, _ in cdc.events[marker:] if kind != "heartbeat"]
        assert retry_wire == [1], retry_wire
        print(json.dumps({"confirmed_stop_after_failed_commit": durable, "retries": outcomes,
                          "wire": retry_wire}), flush=True)

        stopped_grant = establish(rig, inspector, 6)
        heartbeat_start = len(cdc.heartbeats)
        for number in range(20, 28):
            armed_request = submit(number, stopped_grant["grant"], {"Gimbal": "Calibrate"})
            armed_request["Submit"]["until"] = deadline(0.330)
            armed = rig.call(inspector, armed_request)
            if armed != {"Denied": "gimbal device owner is busy"}:
                break
            time.sleep(0.005)
        assert armed.get("GimbalSubmitted", {}).get("adoption") == "Adopted", armed
        # This short fixture lease makes the command expiry, rather than the
        # watchdog measured from the last heartbeat, the earlier cutoff.
        old_renewal_cutoff = armed_request["Submit"]["until"]["ns"] - 240_000_000
        while len(cdc.heartbeats) == heartbeat_start and time.monotonic_ns() < old_renewal_cutoff:
            time.sleep(0.002)
        assert len(cdc.heartbeats) > heartbeat_start, cdc.events
        cdc.periodic_status = False
        cdc.stop_ack_after = old_renewal_cutoff + 15_000_000
        try:
            marker = len(cdc.events)
            stop_issued = time.monotonic_ns()
            stop_request, stopped = command(rig, inspector, 10, stopped_grant, "Stop")
            stop_receipt = time.monotonic_ns()
            stop_wire = [(kind, seq) for kind, seq in cdc.events[marker:] if kind != "heartbeat"]
            grant_after_stop = rig.call(inspector, query("Acquire", 6))
            print(json.dumps({"ordinary_stop": stopped, "wire": stop_wire, "issued_ns": stop_issued,
                              "stop_rx_ns": cdc.stop_received_at, "receipt_ns": stop_receipt,
                              "old_renewal_cutoff_ns": old_renewal_cutoff,
                              "grant_after_stop": grant_after_stop}), flush=True)
            assert stop_issued <= cdc.stop_received_at < old_renewal_cutoff < stop_receipt
            assert stopped["GimbalSubmitted"]["adoption"] == "Adopted", stopped
            assert len(stop_wire) == 1 and stop_wire[0][0] == 1, stop_wire
            assert rig.call(inspector, query("Submit", 10)) == stopped
            assert rig.call(inspector, stop_request) == stopped
            assert [(kind, seq) for kind, seq in cdc.events[marker:] if kind != "heartbeat"] == stop_wire
            assert grant_after_stop == {"Granted": stopped_grant}
        finally:
            cdc.periodic_status = True
            cdc.stop_ack_after = None
        _, restarted = command(rig, inspector, 11, stopped_grant, "Calibrate")
        assert restarted["GimbalSubmitted"]["adoption"] == "Adopted", restarted
        assert rig.call(inspector, release(8, "Grant", stopped_grant["grant"]))["Closed"]["handed_back"]

        dr = subprocess.run(rig.command("drain"), check=True, capture_output=True, text=True, timeout=3)
        assert json.loads(dr.stdout)["state"] == "Drained"
        rig.server.terminate()
        assert rig.server.wait(timeout=3) == 0

        invalid_dir = root / "invalid-budget"
        invalid_dir.mkdir()
        fcntl.ioctl(cdc.slave, termios.TIOCNXCL)
        with closing(ManagedGimbal(binaries, invalid_dir, cdc, operator, command_budget_ms=100)) as invalid:
            invalid.start()
            rejected = invalid.client()
            request = grant_request(invalid, rejected, 1)
            marker = len(cdc.events)
            cdc.drop_stop = True
            opening = invalid.call(rejected, request)["Closed"]
            assert opening["device_generation"] is not None and not opening["handed_back"]
            assert "negotiated watchdog" in opening["evidence"]
            assert "Denied" in invalid.call(rejected, grant_request(invalid, rejected, 2))
            status_req = subprocess.run(invalid.command("status"), check=True,
                                        capture_output=True, text=True, timeout=3)
            assert json.loads(status_req.stdout)["state"] == "NeedsSettlement"
            assert [kind for kind, _ in cdc.events[marker:]] == ["hello", 1]
            cdc.drop_stop = False
            settled = invalid.call(rejected, release(1, "Grant", opening["grant"]))["Closed"]
            assert settled["handed_back"] and settled["device_generation"] == opening["device_generation"]
            assert [kind for kind, _ in cdc.events[marker:]] == ["hello", 1, 1]
            print(json.dumps({"rejected_opening": opening, "settled": settled,
                              "wire": cdc.events[marker:]}), flush=True)

        extended_dir = root / "extended-pitch"
        extended_dir.mkdir()
        fcntl.ioctl(cdc.slave, termios.TIOCNXCL)
        with closing(ManagedGimbal(binaries, extended_dir, cdc, operator)) as extended:
            check_extended_pitch(extended, cdc, body["hardware"]["body"],
                                 mode["body_joints"] | {"max_report_age": span(41)})
