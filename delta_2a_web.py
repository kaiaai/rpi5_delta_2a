#!/usr/bin/env python3
"""3irobotix Delta-2A — live web radar for a headless Raspberry Pi.

Like the LDS02RR web radar, the background reader also runs the motor PID/PWM loop
(the Delta-2A needs the host to spin it). Open the radar from any browser; no
desktop on the Pi. Motor is stopped on Ctrl-C or any termination signal.

    pip install flask gpiozero rpi-hardware-pwm
    python3 delta_2a_web.py --pwm software --pwm-pin 18   # then http://<pi-ip>:8080
"""

import sys
import json
import signal
import argparse
import threading

import serial
from flask import Flask, Response

import delta_2a_pi

DEFAULT_HTTP_PORT = 8080
BINS = 360

_PWM = None   # module-level so the signal handler can always stop the motor


class ScanState:
    def __init__(self, bins=BINS):
        self.bins = bins
        self.dist = [0] * bins
        self.intensity = [0] * bins
        self.freq_hz = 0.0
        self.error = None
        self.lock = threading.Lock()

    def update(self, angle_deg, dist_mm, inten):
        i = int(angle_deg) % self.bins
        with self.lock:
            self.dist[i] = dist_mm
            self.intensity[i] = inten

    def snapshot(self):
        with self.lock:
            points = [(a, self.dist[a], self.intensity[a])
                      for a in range(self.bins) if self.dist[a] > 0]
            return {"freq_hz": round(self.freq_hz, 1), "points": points, "error": self.error}


def reader(state, args):
    """Background thread: drive the motor (PID/PWM) and feed the live scan."""
    global _PWM
    try:
        pwm = delta_2a_pi.make_pwm(args)
        _PWM = pwm
        pid = delta_2a_pi.PID(args.kp, args.ki, args.kd, args.target_hz,
                              0.0, 1.0, delta_2a_pi.PID_SAMPLE_MS)
        pid.initialize(0.0, delta_2a_pi.PWM_INITIAL_DUTY)
        pwm.set_duty(delta_2a_pi.PWM_INITIAL_DUTY)

        measured_hz = 0.0
        buf = bytearray()
        ser = serial.Serial(args.port, args.baud, timeout=0.01)
        while True:
            chunk = ser.read(256)
            if chunk:
                buf.extend(chunk)
                for scan_freq_hz, points in delta_2a_pi.decode_delta(buf):
                    if scan_freq_hz > 0:
                        measured_hz = scan_freq_hz
                        state.freq_hz = scan_freq_hz
                    for angle, dist, inten in points:
                        state.update(angle, dist, inten)
            out = pid.compute(measured_hz)
            if out is not None:
                pwm.set_duty(out)
    except Exception as exc:
        state.error = f"{type(exc).__name__}: {exc}"


PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Delta-2A LiDAR Radar</title>
<style>
 html,body{margin:0;height:100%;background:#0b0e14;color:#9aa4b2;
   font-family:system-ui,-apple-system,sans-serif;overflow:hidden}
 #hud{position:fixed;top:10px;left:14px;font-size:13px;line-height:1.6}
 #hud b{color:#cdd6e4} .err{color:#ff6b6b}
 canvas{display:block;margin:auto}
</style></head><body>
<div id="hud"><b>Delta-2A LiDAR</b><br>
 <span id="hz">– Hz</span><br><span id="cnt">– points</span><br>
 <span id="rng">– m full scale</span><br><span id="err" class="err"></span></div>
<canvas id="c"></canvas>
<script>
const cv=document.getElementById('c'),ctx=cv.getContext('2d');
function resize(){const s=Math.min(innerWidth,innerHeight);cv.width=s;cv.height=s;}
addEventListener('resize',resize);resize();
let maxRange=4000;
function draw(d){
 const W=cv.width,H=cv.height,cx=W/2,cy=H/2,R=Math.min(W,H)/2-12;
 ctx.clearRect(0,0,W,H);
 if(d.points.length){
   const ds=d.points.map(p=>p[1]).sort((a,b)=>a-b);
   const p95=ds[Math.floor(ds.length*0.95)];
   const target=Math.max(1000,Math.ceil(p95/1000)*1000);
   maxRange+=(target-maxRange)*0.2;
 }
 ctx.strokeStyle='#1b2230';ctx.fillStyle='#3a4658';ctx.font='11px system-ui';
 for(let k=1;k<=4;k++){const rr=R*k/4;ctx.beginPath();ctx.arc(cx,cy,rr,0,Math.PI*2);ctx.stroke();
   ctx.fillText((maxRange*k/4/1000).toFixed(1)+'m',cx+4,cy-rr+12);}
 ctx.beginPath();ctx.moveTo(cx-R,cy);ctx.lineTo(cx+R,cy);
 ctx.moveTo(cx,cy-R);ctx.lineTo(cx,cy+R);ctx.stroke();
 for(const p of d.points){
   const ang=p[0]*Math.PI/180,rr=Math.min(p[1]/maxRange,1)*R;
   const x=cx+rr*Math.sin(ang),y=cy-rr*Math.cos(ang);
   const g=Math.max(70,Math.min(255,p[2]));
   ctx.fillStyle='rgb('+(255-g)+','+g+',90)';
   ctx.fillRect(x-1.5,y-1.5,3,3);
 }
 ctx.fillStyle='#4da3ff';ctx.beginPath();ctx.arc(cx,cy,4,0,Math.PI*2);ctx.fill();
 document.getElementById('rng').textContent=(maxRange/1000).toFixed(1)+' m full scale';
}
async function tick(){
 try{
  const d=await (await fetch('/scan')).json();
  draw(d);
  document.getElementById('hz').textContent=d.freq_hz.toFixed(1)+' Hz';
  document.getElementById('cnt').textContent=d.points.length+' points';
  document.getElementById('err').textContent=d.error||'';
 }catch(e){document.getElementById('err').textContent=e;}
 setTimeout(tick,100);
}
tick();
</script></body></html>"""


app = Flask(__name__)
STATE = ScanState()


@app.route("/")
def index():
    return Response(PAGE, mimetype="text/html")


@app.route("/scan")
def scan():
    return Response(json.dumps(STATE.snapshot()), mimetype="application/json")


def _shutdown(*_):
    if _PWM is not None:
        _PWM.close()       # duty -> 0, motor off
    import os
    os._exit(0)


def main():
    ap = argparse.ArgumentParser(description="Delta-2A live web radar")
    ap.add_argument("port", nargs="?", default=delta_2a_pi.DEFAULT_PORT)
    ap.add_argument("--baud", type=int, default=delta_2a_pi.DEFAULT_BAUD)
    ap.add_argument("--http-port", type=int, default=DEFAULT_HTTP_PORT)
    ap.add_argument("--target-hz", type=float, default=delta_2a_pi.TARGET_HZ)
    ap.add_argument("--pwm", choices=["hardware", "software"], default="software")
    ap.add_argument("--pwm-pin", type=int, default=18)
    ap.add_argument("--pwm-channel", type=int, default=0)
    ap.add_argument("--pwm-chip", type=int, default=None)
    ap.add_argument("--pwm-freq", type=int, default=delta_2a_pi.DEFAULT_PWM_FREQ)
    ap.add_argument("--kp", type=float, default=delta_2a_pi.PID_KP)
    ap.add_argument("--ki", type=float, default=delta_2a_pi.PID_KI)
    ap.add_argument("--kd", type=float, default=delta_2a_pi.PID_KD)
    args = ap.parse_args()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    threading.Thread(target=reader, args=(STATE, args), daemon=True).start()
    print(f"Delta-2A web radar: open http://<pi-ip>:{args.http_port}/  (Ctrl-C to stop)",
          file=sys.stderr)
    app.run(host="0.0.0.0", port=args.http_port, threaded=True)


if __name__ == "__main__":
    main()
