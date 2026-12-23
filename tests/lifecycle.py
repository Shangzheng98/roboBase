"""Start the production thread loop against a fake camera and a private PTY."""

import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import tempfile
import time

app, config = sys.argv[1:]


def expect(condition, detail):
    if not condition:
        raise AssertionError(detail)


def run(*args, stream=True):
    env = dict(os.environ, ROBOBASE_FAKE_STREAM="1" if stream else "0")
    return subprocess.run([app, *args], env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, timeout=4)


def check_startup():
    result = run("--welcome")
    expect(result.returncode == 0 and b"VT Robogrinder" in result.stdout, result)
    result = run("--check", config)
    expect(result.returncode == 0 and b"calibration OK" in result.stdout, result)
    result = run("--config", config, "--serial", "/dev/null", stream=False)
    expect(result.returncode == 1 and b"Cannot initialize Daheng" in result.stderr, result)
    expect(b"Ready." not in result.stdout, "started workers without a camera")
    result = run("--config", config, "--serial", "/dev/null")
    expect(result.returncode == 1 and b"Cannot open serial" in result.stderr, result)
    expect(b"Ready." not in result.stdout, "started workers without a serial device")

    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "invalid.json"
        expect(run("--check", str(path)).returncode == 1, "accepted missing config")
        valid = json.loads(Path(config).read_text())
        for content in ("{", "{}", json.dumps(dict(valid, distCoeffs=[1, 2])),
                        json.dumps(dict(valid, cameraMatrix=[0] * 9)),
                        json.dumps(dict(valid, distCoeffs=[0, 0, "bad", 0, 0]))):
            path.write_text(content)
            result = run("--config", str(path), "--serial", "/dev/null")
            expect(result.returncode == 1 and b"serial" not in result.stderr, result)


def check_runtime(action):
    master, slave = os.openpty()
    cmd = [app, "--config", config, "--serial", os.ttyname(slave)]
    env = dict(os.environ, ROBOBASE_FAKE_STREAM="1")
    if action == "timeout":
        env["ROBOBASE_FAKE_TIMEOUT"] = "1"
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    try:
        output = b""
        deadline = time.monotonic() + 4
        while b"Ready." not in output:
            ready, _, _ = select.select([proc.stdout], [], [], max(0, deadline - time.monotonic()))
            expect(ready, ("startup timed out", output))
            block = os.read(proc.stdout.fileno(), 4096)
            if not block:
                raise AssertionError((output, proc.stderr.read()))
            output += block
        os.close(slave)
        slave = None

        if action == "disconnect":
            os.close(master)
            master = None
        elif action == "active":
            # Blank frames must produce no output until a complete mode packet arrives.
            packet = bytes([0xaf, 3, 0, 1, 1, 0, 0, 0, 0, 0])
            os.write(master, packet)
            expect(not select.select([master], [], [], 0.2)[0], "ignored switching pause")
            expect(select.select([master], [], [], 3)[0], "consumer did not process frames")
            expect(os.read(master, 6) == bytes([0xaf, 1, 0, 0, 0, 0]), "unexpected blank-frame output")
            proc.send_signal(signal.SIGTERM)
        elif action == "idle":
            proc.send_signal(signal.SIGINT)  # consumer asleep, serial line silent

        _, errors = proc.communicate(timeout=5)
        if action == "disconnect":
            expect(proc.returncode == 1 and b"Serial connection lost" in errors, errors)
        elif action == "timeout":
            expect(proc.returncode == 1 and b"No valid camera frame" in errors, errors)
        else:
            expect(proc.returncode == 0, (proc.returncode, errors))
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        for fd in (master, slave):
            if fd is not None:
                os.close(fd)


check_startup()
for case in ("idle", "active", "disconnect", "timeout"):
    check_runtime(case)
