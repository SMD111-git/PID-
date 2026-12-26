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
