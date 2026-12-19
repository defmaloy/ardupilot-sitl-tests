import time


# Reads heartbeats until system_status equals the expected state or time runs out; returns the last state seen
def wait_for_system_status(mav, expected_state, timeout_s):
    deadline = time.monotonic() + timeout_s
    last_state = None
    while time.monotonic() < deadline:
        heartbeat = mav.wait_heartbeat(timeout=1)
        if heartbeat is None:
            continue
        last_state = heartbeat.system_status
        if last_state == expected_state:
            break
    return last_state