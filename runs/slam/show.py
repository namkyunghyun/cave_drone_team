"""Fly one mission with both viewers on it: the standard one (viewer/) and ours (viewer_team1/).

    python runs/slam/show.py <seed> [target_error_m] [--agent agents.team1] [--speed 1] [--only team1|standard]

--only opens just one viewer (to record each on its own flight; same code and seed = the same flight).

The simulator waits (--wait) until a viewer connects. Ours opens first, so it sees every replan from the start;
the standard viewer joins a second later and replays what it missed from the server's history.
"""
import argparse
import subprocess
import sys
import time
import webbrowser

ap = argparse.ArgumentParser()
ap.add_argument("seed", type=int)
ap.add_argument("terr", type=float, nargs="?", default=0.0)
ap.add_argument("--agent", default="agents.team1")
ap.add_argument("--speed", default="1")
ap.add_argument("--http-port", default="8000")
ap.add_argument("--ws-port", default="8765")
ap.add_argument("--only", choices=["team1", "standard"])
a = ap.parse_args()

sim = subprocess.Popen([sys.executable, "-m", "cavesim.run", "--agent", a.agent, "--map", "rescue_easy",
                        "--drones", "1", "--lidar", "lite", "--seed", str(a.seed), "--target-error", str(a.terr),
                        "--speed", a.speed, "--wait", "--no-browser",
                        "--http-port", a.http_port, "--ws-port", a.ws_port])
import socket
for _ in range(120):                            # the servers take ~15-20 s (map load): open the tabs only then
    try:
        socket.create_connection(("localhost", int(a.http_port)), timeout=1).close()   # not the ws port: a connect there could start the flight
        break
    except OSError:
        time.sleep(0.5)
time.sleep(1)
base = f"http://localhost:{a.http_port}"
if a.only != "standard":
    webbrowser.open(f"{base}/viewer_team1/?ws={a.ws_port}")
    time.sleep(1.5)
if a.only != "team1":
    webbrowser.open(f"{base}/viewer/?ws={a.ws_port}")
try:
    sim.wait()
except KeyboardInterrupt:
    sim.terminate()
