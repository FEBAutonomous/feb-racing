"""Run one attempt: start the racing container, start the simulator against it, watch
the lap and collision telemetry from inside the container, record a bag, tear down.

Used by the organiser's `feb-race` (headless Linux build, submitted images) and by the
members' `feb practice` (their window, their devkit container with ./stack mounted).
"""
import datetime as dt
import hashlib
import json
import shlex
import os
import pathlib
import socket
import subprocess
import time

from . import results, rules as rules_mod

ROS_ENV = "source /opt/ros/humble/setup.bash && source /home/autodrive_devkit/install/setup.bash"
PROBE = pathlib.Path(__file__).with_name("probe.py")
PROXY = pathlib.Path(__file__).with_name("proxy.py")
PROXY_IMAGE = os.environ.get("FEB_DEVKIT_IMAGE", "ghcr.io/febautonomous/feb-devkit:latest")
BRIDGE_RATE = 10.0   # Hz delivered to every scored container: what a laptop with a window gets
BAG_TOPICS = ["lidar", "imu", "left_encoder", "right_encoder", "steering", "throttle", "steering_command",
              "throttle_command", "ips", "lap_count", "collision_count", "last_lap_time"]


PYDEPS_DIR = ".pydeps"       # a workspace's pip dependencies, installed beside the code so they survive resets and travel with it


def requirement_files(ws):
    """Every `requirements.txt` that sits beside a `package.xml` under ws (not in build/, install/ or .pydeps/)."""
    ws = pathlib.Path(ws)
    out = []
    for p in sorted(ws.rglob("package.xml")):
        s = str(p)
        if "/build/" in s or "/install/" in s or f"/{PYDEPS_DIR}/" in s:
            continue
        r = p.parent / "requirements.txt"
        if r.is_file():
            out.append(r)
    return out


def install_pydeps(ws, container_ws, pip, log=print):
    """pip-install each package's requirements.txt under ws into ws/.pydeps, through `pip` (a command prefix that
    runs pip3 in a container seeing ws at container_ws). Versions the image already has are pinned by a constraints
    file taken from that image (pip freeze), so a copy in .pydeps never shadows a system package with another
    version. Stamped by the files' contents: nothing runs when nothing changed. Returns the container path to put
    on PYTHONPATH, or None when no package has a requirements.txt."""
    ws = pathlib.Path(ws).resolve()
    files = requirement_files(ws)
    if not files:
        return None
    deps = ws / PYDEPS_DIR
    deps.mkdir(exist_ok=True)
    target = f"{container_ws}/{PYDEPS_DIR}"
    stamp = hashlib.sha1(b"".join(f.relative_to(ws).as_posix().encode() + f.read_bytes() for f in files)).hexdigest()
    stamp_file = deps / "stamp"
    if stamp_file.is_file() and stamp_file.read_text().strip() == stamp:
        return target
    frozen = subprocess.run(pip + ["freeze"], capture_output=True, text=True)
    (deps / "constraints.txt").write_text(frozen.stdout if frozen.returncode == 0 else "")
    for f in files:
        rel = f.relative_to(ws).as_posix()
        log(f"installing {rel} into {PYDEPS_DIR}/ ...")
        r = subprocess.run(pip + ["install", "--quiet", "--no-warn-script-location", "--upgrade", "--target", target,
                                  "-c", f"{target}/constraints.txt", "-r", f"{container_ws}/{rel}"])
        if r.returncode != 0:
            raise RuntimeError(f"pip install -r {rel} failed (exit {r.returncode}): fix the file and run again")
    stamp_file.write_text(stamp)
    return target


class Attempt:
    def __init__(self, image, track, sim_exe, team="unknown", event="practice", rules=None, port=4568,
                 headless=True, stack_dir=None, stack_cmd="", runs_dir=pathlib.Path("runs"), adapter=""):
        self.image, self.track, self.sim_exe = image, pathlib.Path(track).resolve(), sim_exe
        self.team, self.event, self.rules = team, event, rules or rules_mod.Rules()
        self.port, self.headless, self.stack_dir, self.stack_cmd = port, headless, stack_dir, stack_cmd
        self.adapter = adapter
        self.id = dt.datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + team.replace(" ", "_")
        self.dir = pathlib.Path(runs_dir) / self.id
        self.container = "feb-run-" + self.id
        self.proxy = "feb-rate-" + self.id
        self.proxy_port = port + 20

    # ------------------------------------------------------------ lifecycle

    def run(self, on_event=print):
        self.dir.mkdir(parents=True, exist_ok=True)
        started = dt.datetime.now(dt.timezone.utc)
        sim = None
        events = []
        try:
            self._start_container()
            self._wait_port()
            self._exec_detached(f"ros2 bag record -o /tmp/feb_bag " + " ".join("/autodrive/roboracer_1/" + t for t in BAG_TOPICS))
            self._start_rate_proxy()
            sim = self._start_sim()
            for ev in self._probe():
                events.append(ev)
                on_event(json.dumps(ev))
        finally:
            if sim is not None:
                sim.terminate()
            self._collect_and_stop()
        result = results.build(self, events, started)
        (self.dir / "result.json").write_text(json.dumps(result, indent=1))
        return result

    def _start_container(self):
        # ROS_LOCALHOST_ONLY: containers on the same Docker network would otherwise discover each
        # other's identically named topics (two cars, two bridges) and drive each other's car.
        cmd = ["docker", "run", "-d", "--rm", "--name", self.container, "-p", f"{self.port}:4567", "-e", "ROS_LOCALHOST_ONLY=1",
               "-e", "FEB_FOXGLOVE=0"]
        if self.stack_dir:
            stack = pathlib.Path(self.stack_dir).resolve()
            mount = f"{stack}:/home/autodrive_devkit/src/stack"
            cmd += ["-v", mount, "-e", f"FEB_LAUNCH={self.stack_cmd}", "-e", f"FEB_ADAPTER={self.adapter}"]
            # the stack's pip dependencies (each package's requirements.txt), installed beside it before the build
            target = install_pydeps(stack, "/home/autodrive_devkit/src/stack",
                                    ["docker", "run", "--rm", "-v", mount, "--entrypoint", "pip3", self.image])
            if target:
                cmd += ["-e", f"PYTHONPATH={target}"]
        subprocess.run(cmd + [self.image], check=True, stdout=subprocess.DEVNULL)
        subprocess.run(["docker", "cp", str(PROBE), f"{self.container}:/tmp/feb_probe.py"], check=True)

    def _wait_port(self, timeout=120):
        deadline = time.time() + timeout
        while time.time() < deadline:
            with socket.socket() as s:
                s.settimeout(0.5)
                if s.connect_ex(("127.0.0.1", self.port)) == 0:
                    return
            if not subprocess.run(["docker", "ps", "-q", "-f", f"name=^{self.container}$"], capture_output=True, text=True).stdout.strip():
                raise RuntimeError("container exited before the bridge came up")
            time.sleep(1)
        raise RuntimeError(f"bridge did not open port {self.port} within {timeout} s")

    def _start_rate_proxy(self):
        """The simulator talks to a proxy that feeds the container at BRIDGE_RATE, so a headless
        run on a fast PC scores the same way as a laptop with a window."""
        # the proxy's port is published, not host networking: Docker Desktop keeps host networking inside
        # its VM, so a Mac's simulator could never reach it. The proxy reaches the devkit container's
        # published port through the laptop's gateway address.
        subprocess.run(["docker", "run", "-d", "--rm", "--name", self.proxy, "-p", f"{self.proxy_port}:{self.proxy_port}",
                        "--add-host", "host.docker.internal:host-gateway",
                        "-v", f"{PROXY}:/tmp/proxy.py:ro", "--entrypoint", "python3", PROXY_IMAGE, "-u", "/tmp/proxy.py",
                        "--port", str(self.proxy_port), "--devkits", str(self.port), "--rate", str(BRIDGE_RATE),
                        "--host", "host.docker.internal"],
                       check=True, stdout=subprocess.DEVNULL)
        time.sleep(3)

    def _start_sim(self):
        cmd = [str(self.sim_exe), "--track", str(self.track), "--connect", f"127.0.0.1:{self.proxy_port}",
               "--mode", "autonomous", "-logFile", str(self.dir / "sim.log")]
        if self.headless:
            cmd += ["-batchmode", "-nographics"]
        return subprocess.Popen(cmd)

    def _probe(self):
        cmd = f"python3 /tmp/feb_probe.py --laps {self.rules.total_laps} --timeout {self.rules.timeout_s}"
        timing = json.loads((self.track / "track.json").read_text()).get("timing")
        if timing:
            cmd += " --timing " + shlex.quote(json.dumps(timing))
        proc = subprocess.Popen(["docker", "exec", self.container, "bash", "-c", f"{ROS_ENV} && {cmd}"],
                                stdout=subprocess.PIPE, text=True)
        for line in proc.stdout:
            line = line.strip()
            if line.startswith("{"):
                yield json.loads(line)
        proc.wait()

    def _exec_detached(self, cmd):
        subprocess.run(["docker", "exec", "-d", self.container, "bash", "-c", f"{ROS_ENV} && {cmd}"], check=True)

    def _collect_and_stop(self):
        if self.proxy:
            subprocess.run(["docker", "rm", "-f", self.proxy], capture_output=True)
        subprocess.run(["docker", "exec", self.container, "pkill", "-INT", "-f", "ros2 bag record"], capture_output=True)
        time.sleep(2)
        subprocess.run(["docker", "cp", f"{self.container}:/tmp/feb_bag", str(self.dir / "bag")], capture_output=True)
        with open(self.dir / "container.log", "w") as log:
            subprocess.run(["docker", "logs", self.container], stdout=log, stderr=subprocess.STDOUT)
        subprocess.run(["docker", "rm", "-f", self.container], capture_output=True)

    def image_digest(self):
        out = subprocess.run(["docker", "image", "inspect", "--format", "{{index .RepoDigests 0}} {{.Id}}", self.image],
                             capture_output=True, text=True).stdout.split()
        return out[0] if out and "@" in out[0] else (out[-1] if out else "")
