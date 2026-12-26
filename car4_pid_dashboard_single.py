#!/usr/bin/env python3
"""
Car-4 simple PID dashboard
Raspberry Pi 3B+ + TB6612FNG, direct GPIO motor control.

Motor pins (BCM):
 Left:  PWMA=6, AIN1=4, AIN2=5, STBY=24
 Right: PWMB=16, BIN1=20, BIN2=21, STBY=26

Encoder inputs are ASSUMED to be BCM GPIO17 (left) and GPIO27 (right).
Verify the physical wiring before enabling encoder PID. If ticks remain zero,
the PID cannot balance wheel speeds; use dashboard in monitor mode only.
"""
import atexit
import signal
import threading
import time
from flask import Flask, jsonify, render_template_string, request

app = Flask(__name__)

# ---------- GPIO configuration ----------
LEFT_PWM_PIN = 6
LEFT_IN1_PIN = 4
LEFT_IN2_PIN = 5
LEFT_STBY_PIN = 24

RIGHT_PWM_PIN = 16
RIGHT_IN1_PIN = 20
RIGHT_IN2_PIN = 21
RIGHT_STBY_PIN = 26

LEFT_ENCODER_PIN = 17
RIGHT_ENCODER_PIN = 27

PWM_FREQUENCY = 1000
CONTROL_PERIOD = 0.10
MAX_PWM = 70          # conservative cap, percent
DEFAULT_BASE_PWM = 25
KP = 0.8
KI = 0.0
KD = 0.0
MAX_CORRECTION = 15

# Set to False until encoder wiring is verified and tick counts change.
PID_ENABLED_BY_DEFAULT = False

lock = threading.RLock()
state = {
    "running": False,
    "mode": "stopped",
    "base_pwm": DEFAULT_BASE_PWM,
    "left_pwm": 0.0,
    "right_pwm": 0.0,
    "left_ticks": 0,
    "right_ticks": 0,
    "left_rate": 0.0,
    "right_rate": 0.0,
    "error": 0.0,
    "correction": 0.0,
    "kp": KP, "ki": KI, "kd": KD,
    "pid_enabled": PID_ENABLED_BY_DEFAULT,
    "gpio_ok": False,
    "gpio_message": "GPIO not initialized",
    "last_update": time.time(),
}

gpio_available = False
GPIO = None
left_pwm = right_pwm = None
left_encoder = right_encoder = None
motor_lock = threading.RLock()
left_total = 0
right_total = 0
stop_event = threading.Event()
control_thread = None
integral = 0.0
previous_error = 0.0
previous_left = 0
previous_right = 0

def _left_edge():
    global left_total
    with lock:
        left_total += 1

def _right_edge():
    global right_total
    with lock:
        right_total += 1

def setup_gpio():
    global GPIO, gpio_available, left_pwm, right_pwm, left_encoder, right_encoder
    try:
        from gpiozero import DigitalOutputDevice, PWMOutputDevice, DigitalInputDevice
        # Motor outputs are initialized in safe/disabled state.
        # STBY low keeps the TB6612 outputs disabled until a drive command.
        left_stby = DigitalOutputDevice(LEFT_STBY_PIN, initial_value=False)
        right_stby = DigitalOutputDevice(RIGHT_STBY_PIN, initial_value=False)
        left_in1 = DigitalOutputDevice(LEFT_IN1_PIN, initial_value=False)
        left_in2 = DigitalOutputDevice(LEFT_IN2_PIN, initial_value=False)
        right_in1 = DigitalOutputDevice(RIGHT_IN1_PIN, initial_value=False)
        right_in2 = DigitalOutputDevice(RIGHT_IN2_PIN, initial_value=False)
        left_pwm = PWMOutputDevice(LEFT_PWM_PIN, frequency=PWM_FREQUENCY, initial_value=0)
        right_pwm = PWMOutputDevice(RIGHT_PWM_PIN, frequency=PWM_FREQUENCY, initial_value=0)

        # Store motor controls in a dictionary so helper functions can access them.
        app.config["CAR4_MOTOR_DEVICES"] = {
            "left_stby": left_stby, "right_stby": right_stby,
            "left_in1": left_in1, "left_in2": left_in2,
            "right_in1": right_in1, "right_in2": right_in2,
        }

        # Floating inputs with explicit active_state is rejected by some gpiozero versions.
        # Use pull-up for open-collector encoders ONLY if hardware supports 3.3V pull-up.
        left_encoder = DigitalInputDevice(LEFT_ENCODER_PIN, pull_up=True, bounce_time=None)
        right_encoder = DigitalInputDevice(RIGHT_ENCODER_PIN, pull_up=True, bounce_time=None)
        left_encoder.when_activated = _left_edge
        left_encoder.when_deactivated = _left_edge
        right_encoder.when_activated = _right_edge
        right_encoder.when_deactivated = _right_edge

        gpio_available = True
        with lock:
            state["gpio_ok"] = True
            state["gpio_message"] = "GPIO initialized; motors remain stopped"
    except Exception as exc:
        gpio_available = False
        with lock:
            state["gpio_ok"] = False
            state["gpio_message"] = f"GPIO setup failed: {exc}"

def set_motor(left_percent, right_percent, forward=True):
    if not gpio_available:
        raise RuntimeError("GPIO is not available; see dashboard status.")
    devices = app.config["CAR4_MOTOR_DEVICES"]
    left_percent = max(0.0, min(MAX_PWM, float(left_percent)))
    right_percent = max(0.0, min(MAX_PWM, float(right_percent)))
    with motor_lock:
        devices["left_stby"].on()
        devices["right_stby"].on()
        # Right motor is inverted according to the user's earlier configuration.
        if forward:
            devices["left_in1"].on(); devices["left_in2"].off()
            devices["right_in1"].off(); devices["right_in2"].on()
        else:
            devices["left_in1"].off(); devices["left_in2"].on()
            devices["right_in1"].on(); devices["right_in2"].off()
        left_pwm.value = left_percent / 100.0
        right_pwm.value = right_percent / 100.0
    with lock:
        state["left_pwm"] = round(left_percent, 1)
        state["right_pwm"] = round(right_percent, 1)

def stop_motors():
    if gpio_available:
        try:
            devices = app.config["CAR4_MOTOR_DEVICES"]
            with motor_lock:
                left_pwm.value = 0
                right_pwm.value = 0
                devices["left_stby"].off()
                devices["right_stby"].off()
        except Exception:
            pass
    with lock:
        state["running"] = False
        state["mode"] = "stopped"
        state["left_pwm"] = 0.0
        state["right_pwm"] = 0.0

def control_loop():
    global integral, previous_error, previous_left, previous_right
    last_time = time.monotonic()
    with lock:
        previous_left = left_total
        previous_right = right_total
    while not stop_event.wait(CONTROL_PERIOD):
        now = time.monotonic()
        dt = max(0.001, now - last_time)
        last_time = now
        with lock:
            running = state["running"]
            pid_on = state["pid_enabled"]
            base = float(state["base_pwm"])
            lt, rt = left_total, right_total
            kp, ki, kd = state["kp"], state["ki"], state["kd"]
        dl, dr = lt - previous_left, rt - previous_right
        previous_left, previous_right = lt, rt
        left_rate, right_rate = dl / dt, dr / dt
        error = left_rate - right_rate
        correction = 0.0
        if running and pid_on:
            # Avoid meaningless correction when neither encoder is producing pulses.
            if dl != 0 or dr != 0:
                integral += error * dt
                derivative = (error - previous_error) / dt
                correction = kp * error + ki * integral + kd * derivative
                correction = max(-MAX_CORRECTION, min(MAX_CORRECTION, correction))
            else:
                correction = 0.0
            previous_error = error
            left_cmd = max(0, min(MAX_PWM, base - correction))
            right_cmd = max(0, min(MAX_PWM, base + correction))
            try:
                set_motor(left_cmd, right_cmd, forward=True)
            except Exception as exc:
                with lock:
                    state["gpio_message"] = str(exc)
                stop_motors()
        with lock:
            state["left_ticks"] = lt
            state["right_ticks"] = rt
            state["left_rate"] = round(left_rate, 2)
            state["right_rate"] = round(right_rate, 2)
            state["error"] = round(error, 2)
            state["correction"] = round(correction, 2)
            state["last_update"] = time.time()

def start_control_thread():
    global control_thread
    if control_thread is None or not control_thread.is_alive():
        stop_event.clear()
        control_thread = threading.Thread(target=control_loop, daemon=True)
        control_thread.start()



DASHBOARD_HTML = r'''\
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Car-4 PID Dashboard</title>
<style>
:root{color-scheme:dark;--bg:#0b1220;--panel:#131e30;--line:#26364d;--text:#e8eef7;--muted:#9eb0c7;--blue:#69a7ff;--green:#55d6a0;--red:#ff6b75;--amber:#ffcc66}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:15px/1.5 system-ui,Segoe UI,Arial}
header{padding:22px max(18px,calc((100% - 1100px)/2));background:#101a2b;border-bottom:1px solid var(--line)}
h1{margin:0;font-size:25px}header p{margin:5px 0 0;color:var(--muted)}
main{max-width:1100px;margin:20px auto;padding:0 16px 30px;display:grid;gap:16px;grid-template-columns:repeat(12,1fr)}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:17px;min-width:0}
.span8{grid-column:span 8}.span4{grid-column:span 4}.span12{grid-column:span 12}
h2{font-size:17px;margin:0 0 13px}.metrics{display:grid;grid-template-columns:repeat(4,1fr);gap:10px}
.metric{background:#0e1726;border:1px solid var(--line);border-radius:10px;padding:12px}
.metric small{display:block;color:var(--muted)}.metric strong{font-size:25px;font-variant-numeric:tabular-nums}
.row{display:flex;gap:10px;align-items:center;flex-wrap:wrap;margin:10px 0}
button{border:0;border-radius:9px;padding:11px 16px;font-weight:700;cursor:pointer;background:var(--blue);color:#07101d}
button.stop{background:var(--red)}button.secondary{background:#26364d;color:var(--text)}
label{color:var(--muted)}input[type=range]{width:100%}input[type=number]{width:90px;padding:8px;border-radius:7px;border:1px solid var(--line);background:#0b1220;color:var(--text)}
.status{padding:10px;border-radius:8px;background:#0e1726;color:var(--muted);overflow-wrap:anywhere}
.good{color:var(--green)}.bad{color:var(--red)}.warn{color:var(--amber)}
.bar{height:9px;background:#26364d;border-radius:99px;overflow:hidden;margin-top:7px}.bar span{display:block;height:100%;width:0;background:var(--blue);transition:width .15s}
canvas{width:100%;height:220px;background:#0e1726;border-radius:9px}
table{border-collapse:collapse;width:100%}td,th{text-align:left;border-bottom:1px solid var(--line);padding:8px}th{color:var(--muted);font-weight:500}
@media(max-width:760px){.span8,.span4{grid-column:span 12}.metrics{grid-template-columns:repeat(2,1fr)}}
</style>
</head>
<body>
<header><h1>Car-4 · PID Monitor</h1><p>Raspberry Pi 3B+ · TB6612FNG · live encoder and motor feedback</p></header>
<main>
<section class="panel span12">
 <div class="row" style="justify-content:space-between"><h2>Control</h2><div id="mode" class="status">Connecting…</div></div>
 <div class="row"><button id="start">START FORWARD</button><button id="stop" class="stop">STOP</button><button id="reset" class="secondary">RESET TICK COUNTS</button></div>
 <div class="row" style="width:100%;display:block"><label for="base">Base motor PWM: <b id="baseVal">25</b>%</label><input id="base" type="range" min="10" max="70" value="25"></div>
 <div class="row"><label><input id="pid" type="checkbox"> Enable encoder PID</label><span class="warn">Keep PID disabled until encoder ticks visibly change.</span></div>
 <div id="message" class="status">Waiting for Pi GPIO status…</div>
</section>
<section class="panel span8">
<h2>Live readings</h2>
<div class="metrics">
 <div class="metric"><small>Left total ticks</small><strong id="lt">0</strong></div>
 <div class="metric"><small>Right total ticks</small><strong id="rt">0</strong></div>
 <div class="metric"><small>Left ticks/sec</small><strong id="lr">0</strong></div>
 <div class="metric"><small>Right ticks/sec</small><strong id="rr">0</strong></div>
</div>
<div class="row"><div style="flex:1;min-width:130px">Left PWM <b id="lp">0</b>%<div class="bar"><span id="lbar"></span></div></div><div style="flex:1;min-width:130px">Right PWM <b id="rp">0</b>%<div class="bar"><span id="rbar"></span></div></div></div>
<h2 style="margin-top:18px">Encoder rate history</h2><canvas id="chart" width="900" height="220"></canvas>
</section>
<section class="panel span4">
<h2>PID parameters</h2>
<div class="row"><label>Kp <input id="kp" type="number" min="0" max="10" step="0.1" value="0.8"></label></div>
<div class="row"><label>Ki <input id="ki" type="number" min="0" max="10" step="0.01" value="0"></label></div>
<div class="row"><label>Kd <input id="kd" type="number" min="0" max="10" step="0.01" value="0"></label></div>
<button id="apply" class="secondary">Apply settings</button>
<p class="status">PID compares left and right encoder tick rates. If both encoders report zero, no useful speed correction is possible.</p>
</section>
<section class="panel span12">
<h2>Hardware pin map (BCM numbering)</h2>
<table><tr><th>Signal</th><th>GPIO</th><th>Physical pin</th></tr>
<tr><td>Left PWM / AIN1 / AIN2 / STBY</td><td>6 / 4 / 5 / 24</td><td>31 / 7 / 29 / 18</td></tr>
<tr><td>Right PWM / BIN1 / BIN2 / STBY</td><td>16 / 20 / 21 / 26</td><td>36 / 38 / 40 / 37</td></tr>
<tr><td>Left / Right encoder (assumed)</td><td>17 / 27</td><td>11 / 13</td></tr></table>
<p class="status warn">Safety: test with wheels lifted off the floor, use low PWM, and keep a hand near STOP. Encoder GPIO mapping is assumed and must match your PCB. Stop immediately if a motor runs unexpectedly.</p>
</section>
</main>
<script>
const $=id=>document.getElementById(id);
const historyL=[],historyR=[];
function draw(){
 const c=$('chart'),ctx=c.getContext('2d'),w=c.width,h=c.height;
 ctx.clearRect(0,0,w,h);ctx.strokeStyle='#26364d';ctx.lineWidth=1;
 for(let i=1;i<5;i++){let y=h*i/5;ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke();}
 let max=Math.max(5,...historyL,...historyR);
 function line(arr,color){ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath();arr.forEach((v,i)=>{let x=i*(w-8)/Math.max(1,arr.length-1),y=h-8-(v/max)*(h-16);if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y)});ctx.stroke();}
 line(historyL,'#69a7ff');line(historyR,'#55d6a0');
}
async function post(url,data={}){const r=await fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});const d=await r.json().catch(()=>({message:'Request failed'}));if(!r.ok)throw Error(d.message||'Request failed');return d;}
$('base').addEventListener('input',()=> $('baseVal').textContent=$('base').value);
$('start').onclick=async()=>{try{await post('/api/start',{base_pwm:+$('base').value});}catch(e){$('message').textContent=e.message;}};
$('stop').onclick=async()=>{try{await post('/api/stop');}catch(e){$('message').textContent=e.message;}};
$('reset').onclick=async()=>{try{await post('/api/reset');}catch(e){$('message').textContent=e.message;}};
$('pid').onchange=async()=>{try{await post('/api/settings',{pid_enabled:$('pid').checked});}catch(e){$('message').textContent=e.message;}};
$('apply').onclick=async()=>{try{await post('/api/settings',{base_pwm:+$('base').value,pid_enabled:$('pid').checked,kp:+$('kp').value,ki:+$('ki').value,kd:+$('kd').value});}catch(e){$('message').textContent=e.message;}};
async function refresh(){
 try{
  const r=await fetch('/api/status',{cache:'no-store'}),d=await r.json();
  $('lt').textContent=d.left_ticks;$('rt').textContent=d.right_ticks;
  $('lr').textContent=d.left_rate;$('rr').textContent=d.right_rate;
  $('lp').textContent=d.left_pwm;$('rp').textContent=d.right_pwm;
  $('lbar').style.width=Math.min(100,d.left_pwm/70*100)+'%';$('rbar').style.width=Math.min(100,d.right_pwm/70*100)+'%';
  $('mode').textContent=d.mode+' · '+(d.gpio_ok?'GPIO ready':'GPIO unavailable');
  $('mode').className='status '+(d.gpio_ok?'good':'bad');
  $('message').textContent=d.gpio_message;
  $('pid').checked=d.pid_enabled;
  historyL.push(d.left_rate);historyR.push(d.right_rate);if(historyL.length>80){historyL.shift();historyR.shift();}draw();
 }catch(e){$('message').textContent='Cannot reach dashboard API: '+e.message;}
}
refresh();setInterval(refresh,500);
</script>
</body>
</html>

'''

@app.route("/")
def index():
    return render_template_string(DASHBOARD_HTML)

@app.route("/api/status")
def api_status():
    with lock:
        payload = dict(state)
        payload["uptime"] = round(time.time() - app.config["START_TIME"], 1)
        payload["left_encoder_pin"] = LEFT_ENCODER_PIN
        payload["right_encoder_pin"] = RIGHT_ENCODER_PIN
        payload["motor_pins"] = {
            "PWMA": LEFT_PWM_PIN, "AIN1": LEFT_IN1_PIN, "AIN2": LEFT_IN2_PIN,
            "STBY_LEFT": LEFT_STBY_PIN, "PWMB": RIGHT_PWM_PIN,
            "BIN1": RIGHT_IN1_PIN, "BIN2": RIGHT_IN2_PIN,
            "STBY_RIGHT": RIGHT_STBY_PIN
        }
        return jsonify(payload)

@app.route("/api/start", methods=["POST"])
def api_start():
    data = request.get_json(silent=True) or {}
    with lock:
        state["base_pwm"] = max(10, min(MAX_PWM, float(data.get("base_pwm", state["base_pwm"]))))
        if not gpio_available:
            return jsonify(ok=False, message=state["gpio_message"]), 503
        if state["pid_enabled"] and left_total == 0 and right_total == 0:
            # Allow start, but prominently warn: no encoder pulses means no useful PID feedback.
            state["gpio_message"] = "Started with PID requested, but no encoder pulses have been seen yet."
        state["running"] = True
        state["mode"] = "forward PID" if state["pid_enabled"] else "forward open-loop"
    start_control_thread()
    try:
        set_motor(state["base_pwm"], state["base_pwm"], forward=True)
    except Exception as exc:
        stop_motors()
        return jsonify(ok=False, message=str(exc)), 500
    return jsonify(ok=True, message="Car started at low speed.")

@app.route("/api/stop", methods=["POST"])
def api_stop():
    stop_motors()
    return jsonify(ok=True, message="Motors stopped.")

@app.route("/api/settings", methods=["POST"])
def api_settings():
    data = request.get_json(silent=True) or {}
    with lock:
        if "base_pwm" in data:
            state["base_pwm"] = max(10, min(MAX_PWM, float(data["base_pwm"])))
        if "pid_enabled" in data:
            state["pid_enabled"] = bool(data["pid_enabled"])
        for key in ("kp", "ki", "kd"):
            if key in data:
                state[key] = max(0.0, min(10.0, float(data[key])))
        state["mode"] = "forward PID" if state["running"] and state["pid_enabled"] else ("forward open-loop" if state["running"] else "stopped")
    return jsonify(ok=True)

@app.route("/api/reset", methods=["POST"])
def api_reset():
    global left_total, right_total, integral, previous_error, previous_left, previous_right
    with lock:
        left_total = right_total = 0
        integral = previous_error = 0.0
        previous_left = previous_right = 0
        state["left_ticks"] = state["right_ticks"] = 0
        state["left_rate"] = state["right_rate"] = 0.0
        state["error"] = state["correction"] = 0.0
    return jsonify(ok=True)

def shutdown(*_args):
    stop_event.set()
    stop_motors()

app.config["START_TIME"] = time.time()
setup_gpio()
atexit.register(shutdown)
signal.signal(signal.SIGTERM, shutdown)
signal.signal(signal.SIGINT, shutdown)

if __name__ == "__main__":
    print("Car-4 PID dashboard: open http://<PI-IP>:5000")
    print("Motors remain stopped until Start is clicked.")
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)
