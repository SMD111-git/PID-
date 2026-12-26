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

