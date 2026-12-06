"""Own one simulation process group; never leave duplicate ROS bridges behind."""
import os
import signal
import subprocess
import sys
import time

stopping = False

def request_stop(*_):
    global stopping
    stopping = True

def reset_child_signals():
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)

signal.signal(signal.SIGINT, request_stop)
signal.signal(signal.SIGTERM, request_stop)
child = subprocess.Popen(sys.argv[1:], start_new_session=True,
                         preexec_fn=reset_child_signals)

def send_group(sig):
    try:
        os.killpg(child.pid, sig)
    except ProcessLookupError:
        pass

try:
    while child.poll() is None and not stopping:
        time.sleep(.2)
finally:
    send_group(signal.SIGINT)
    try:
        child.wait(timeout=8)
    except subprocess.TimeoutExpired:
        pass
    # The group can still contain children after its leader has exited.
    send_group(signal.SIGTERM)
    time.sleep(1)
    send_group(signal.SIGKILL)
sys.exit(0 if stopping else (child.returncode or 0))
