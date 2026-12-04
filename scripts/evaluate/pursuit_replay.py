"""Replay a recorded clip through the full pursuer (on_drone.main) and check what it commands.

A stand-in tango fly holds the mode switch low for 3 s, then high. The script samples
the pursuer's feed (/state.json) and reports how often it locked and flew, whether
every yaw command turned toward the drone's side of the frame, and the modes it went
through. Nothing is sent to an aircraft (null FC backend).

  python scripts/evaluate/pursuit_replay.py PYTHON REPO CLIP WEIGHTS SECONDS
  FAKE_VLM=drone|bird ...   # VLM check on, with a stand-in verdict (default: --no-verify)
"""
import json, os, socket, subprocess, sys, threading, time, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
FAKE = os.environ.get("FAKE_VLM")  # "drone" or "bird": stand-in VLM verdict; unset = --no-verify
if FAKE:
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a): pass
        def _ok(self, body):
            self.send_response(200); self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
        def do_GET(self): self._ok(b'{"ok":true}')
        def do_POST(self):
            self.rfile.read(int(self.headers.get("Content-Length", 0)))
            self._ok(json.dumps({"is_drone": FAKE == "drone", "label": FAKE}).encode())
    srv = ThreadingHTTPServer(("127.0.0.1", 8002), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
if len(sys.argv) != 6:
    sys.exit(__doc__)
py, repo, clip, weights, secs = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], float(sys.argv[5])
p = subprocess.Popen([py, "-u", "-m", "on_drone.main", "--source", clip, "--weights", weights, *([] if FAKE else ["--no-verify"]),
                      "--http", "18090", "--hfov", "60"], cwd=repo, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.setblocking(False)
seq, t0, samples, statuses = 0, time.time(), [], []
next_poll = 0
while time.time() - t0 < secs and p.poll() is None:
    seq += 1
    switch = time.time() - t0 > 3.0  # switch low for 3 s (re-arm), then high
    s.sendto(json.dumps({"v": 1, "type": "sticks", "t": time.time(), "seq": seq, "connected": True, "roll": 0,
                         "pitch": 0, "yaw": 0, "throttle": 0.5, "autonomous": switch, "deflection": 0.0}).encode(),
             ("127.0.0.1", 47014))
    try:
        while True:
            statuses.append(json.loads(s.recvfrom(4096)[0]))
    except BlockingIOError:
        pass
    if time.time() >= next_poll:
        next_poll = time.time() + 0.25
        try:
            st = json.loads(urllib.request.urlopen("http://127.0.0.1:18090/state.json", timeout=1).read())
            samples.append(st)
        except Exception:
            pass
    time.sleep(0.02)
p.terminate()
out = p.communicate(timeout=10)[0]
modes = [l for l in out.splitlines() if l.startswith("mode ")]
print("program log (mode changes):", *modes[:12], sep="\n  ")
locked = [x for x in samples if x.get("status") == "LOCKED"]
fly = [x for x in locked if x["pursuit"].get("mode") == "autonomous"]
print(f"\nframes sampled {len(samples)}, with a locked drone {len(locked)}, flying on it {len(fly)}")
agree = total = 0
for x in fly:
    b = x["pursuit"].get("bbox"); yaw = x["pursuit"]["sticks"]["yaw"]
    if not b: continue
    off = b[0] + b[2] / 2 - 0.5
    if abs(off) > 0.05 and abs(yaw) > 0.02:
        total += 1; agree += (off > 0) == (yaw > 0)
print(f"yaw toward the drone's side of the frame: {agree}/{total}")
unlocked_cmds = [x for x in samples if x.get("status") != "LOCKED" and x["pursuit"].get("mode") == "autonomous"
                 and x["pursuit"].get("reason") == "tracking"]
verdicts = sorted({(x.get("primary") or {}).get("verification", {}).get("status") for x in locked} - {None})
print("verdicts on locked boxes:", verdicts)
print(f"'tracking' with no locked box: {len(unlocked_cmds)}")
ranges = [x["pursuit"]["estimate"]["range_m"] for x in fly if x["pursuit"]["estimate"]["range_m"]]
if ranges: print(f"range estimates (m): min {min(ranges)} median {sorted(ranges)[len(ranges)//2]} max {max(ranges)}")
reasons = sorted({(st['mode'], st['reason']) for st in statuses})
print("status reasons seen:", reasons)
fps = [x["fps"] for x in samples if x.get("fps")]
if fps: print(f"vision fps median {sorted(fps)[len(fps)//2]}")
for x in fly[:3]: print("sample:", x["pursuit"]["sticks"], x["pursuit"]["bbox"], x["pursuit"]["estimate"])
