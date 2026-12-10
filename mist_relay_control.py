"""mist_relay_control.py — mist maker control, by hand or from the dashboard.

    python3 mist_relay_control.py 60      # mist for 60 seconds, then stop
    python3 mist_relay_control.py on      # mist until something says otherwise
    python3 mist_relay_control.py off     # stop misting
    python3 mist_relay_control.py serve   # obey the dashboard (systemd runs this)
    python3 mist_relay_control.py flip    # one raw pulse, see "Drift" below

Shares the sensor Pi clients' config format, device_uuid.txt and
networkList.txt by IMPORTING them from `pi_common`, not by copying them - this
file used to carry its own config parser, its own UUID reader and a third
implementation of backend discovery, all of which could drift from the sensors'
while every docstring claimed they matched.

What it deliberately does NOT have, because a command is not data: no clock
sync of its own, no tick scheduler, no background thread.

WHEN IT ACTUALLY SWITCHED
    Every change of the relay is stamped with the Pi's corrected clock the
    moment the pulse has been sent, queued in mist_state.json, and sent with
    the next state report, where it becomes a RESPONSE row in the log. See
    pi_common/responses.py. That covers changes no command asked for too: the
    timer ending a run, the forced OFF at startup, the OFF on shutdown, and
    bench runs.

    "Exact" has a hardware limit here: the board has no readback, so the time
    is when the Pi finished sending the pulse, not proof the mister started.

Every trigger is still sent by launching mist_trigger.py as a separate
process. A fresh process start-to-exit is what reliably produces one trigger
event on this board, and that has not changed. The pin comes from `GPIO:` in
config.txt and is passed to it as an argument.

THE BOARD TOGGLES
    It is edge-triggered and latching: no "set ON", no "set OFF", just one
    input that flips it to whatever it was not. There is no readback either -
    nothing here can ask the board what state it is in.

    The dashboard, meanwhile, is level-based: GET /api/actuatorCommand re-serves
    the latest command on every poll. Acting on that directly would pulse the
    relay every few seconds and the mister would strobe.

    So we track a believed state on disk and fire only on a transition. That
    is set_state(), and it is the ONLY thing allowed to call fire() in normal
    operation. Add a second caller and the belief silently drifts away from
    the hardware.

DRIFT
    A missed pulse, a power glitch, someone pressing the button on the board -
    the belief can end up wrong and nothing in software can detect it. The
    dashboard then confidently shows the opposite of what the mister is doing.

    With two states, a disagreement is always exactly one toggle out, so one
    pulse fixes it: stop the service, run `mist_relay_control.py flip`, start it
    again. The relay ends up matching what the dashboard already said. Rare
    enough that a bench command beats building UI for it.

RUNS WITH NO DEADLINE
    An ON that names no duration has no end time. It mists until an OFF
    reaches it - from the dashboard, from `off` at the bench, or from the
    shutdown handler below. A duration is still honoured when one is given,
    and still clamped to MaxRun; untimed is the deliberate second form.

    It costs exactly the thing the timer used to buy, and this is worth
    reading twice: if the backend or the network disappears during an untimed
    run, the OFF can never be delivered and NOTHING here will stop the
    mister. It mists until someone presses Stop, restarts the service or
    unplugs it. Untimed runs are for when a person is watching; a duration is
    the form that survives an outage.

LET IT CRASH
    systemd restarts this with Restart=always, so there is no retry ladder and
    no catch-all here. Only network errors are swallowed; anything else should
    kill the process and get restarted clean. One consequence, and it is the
    right one: a crash mid-run leaves the mister OFF and does not resume it.
    Someone presses Start again.
"""

import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import requests

from pi_common.config import load_config_data, to_number
from pi_common.discovery import find_backend as _find_backend
from pi_common.discovery import resolve_network_list
from pi_common.identity import get_device_uuid
from pi_common import responses

# Anchored to this folder, not the cwd, so launching from somewhere else
# cannot quietly create a second identity or a second state file.
BASE_DIR = Path(__file__).resolve().parent

TRIGGER = BASE_DIR / "mist_trigger.py"
STATE_FILE = BASE_DIR / "mist_state.json"
CONFIG_FILE = Path(os.environ.get("MIST_CONFIG", BASE_DIR / "config.txt"))
# One networkList.txt per Pi, in the same flat directory as this script. The
# sensor clients read the same file - the repo's pi/sensor / pi/actuator
# split does not survive deployment. $MIST_NETWORK_LIST overrides it.
NETWORK_LIST = resolve_network_list(
    BASE_DIR / "networkList.txt", env_var="MIST_NETWORK_LIST"
)

# One UUID per physical Pi. The sensor clients read this same file - the Pi's
# directory is flat, so there is nothing to keep in step and nothing to symlink.
UUID_FILE = Path(os.environ.get("SENSOR_UUID_FILE", BASE_DIR / "device_uuid.txt"))

USAGE = """usage: mist_relay_control.py <mode>

  serve    poll the dashboard and obey it (this is what systemd runs)
  <n>      mist for n seconds, then stop
  on       start misting and exit, with NO timer - it keeps going until
           `off`, the dashboard, or the service switches it back
  off      stop misting
  flip     send one raw pulse, to bring a drifted relay back into
           agreement with what the dashboard shows

There is no default mode - see the note at the bottom of this file."""

BACKEND_PORT = 5000
DEFAULT_POLL_SECONDS = 5
DEFAULT_MAX_RUN_SECONDS = 600
DEFAULT_GPIO = "D17"

# Which pin mist_trigger.py should pulse. Read from `GPIO:` in config.txt at
# startup, for every mode - a bench run has to hit the same pin the service
# does, or testing proves nothing about the deployed behaviour.
GPIO_PIN = DEFAULT_GPIO

# What we last drove the board to, mirrored to STATE_FILE. lastActionID is what
# makes polling a level endpoint safe: a command is applied once and never
# re-applied, so our own auto-off is not undone on the next cycle by the stale
# ON still sitting at the top of the log.
#
# events: relay changes the backend has not acknowledged yet, oldest first.
# On disk so a restart or an outage does not lose when the relay switched.
STATE = {"believed": "OFF", "lastActionID": None, "events": []}

# Held at module level purely so the shutdown handler can file a last report.
LINK = {"base_url": None, "actuatorID": None}

# Whether the "cannot read networkList.txt" message has already been printed
# for the current outage. Reset the moment the file reads again.


# ---------------------------------------------------------------------------
# The relay
# ---------------------------------------------------------------------------

def fire() -> None:
    """Send exactly one trigger to the relay board."""
    subprocess.run([sys.executable, str(TRIGGER), GPIO_PIN], check=True, timeout=30)


def load_state() -> None:
    """Read the believed state, defaulting to OFF."""
    try:
        data = json.loads(STATE_FILE.read_text())
    except (OSError, ValueError):
        # No state file, or an unreadable one. Reset rather than keeping
        # whatever happens to be in memory - "defaulting to OFF" has to be
        # true on every path, not just the first call.
        #
        # OFF is the only assumption that cannot itself turn the mister on.
        # But the board keeps its own state across a reboot, so if it really
        # is running, nothing here will notice. That is what `flip` is for,
        # and why this prints rather than failing quietly.
        STATE["believed"] = "OFF"
        STATE["lastActionID"] = None
        STATE["events"] = []
        print(f"[mist] no usable {STATE_FILE.name} - assuming the relay is OFF, "
              f"check the hardware")
        return

    STATE["believed"] = data.get("believed") if data.get("believed") in ("ON", "OFF") else "OFF"
    STATE["lastActionID"] = data.get("lastActionID")
    # A state file from before events existed simply has none queued.
    events = data.get("events")
    STATE["events"] = events if isinstance(events, list) else []


def save_state() -> None:
    """Persist atomically. A half-written state file is worse than none,
    because it would be trusted."""
    tmp = STATE_FILE.with_suffix(".tmp")
    tmp.write_text(json.dumps(STATE))
    os.replace(tmp, STATE_FILE)


def set_state(target: str, cause: str, action_id=None) -> bool:
    """Drive the board to `target`, firing at most once. Returns True if it
    actually pulsed.

    The moment is stamped straight after fire() returns - that is the time
    the change happened - and queued with the new belief in one save, so the
    file never holds one without the other.

    Persisting happens BEFORE the caller reports anything: report first and
    crash, and the dashboard would claim ON while the file says OFF.
    """
    if STATE["believed"] == target:
        return False

    fire()
    event = responses.stamp(target, cause, action_id)

    STATE["believed"] = target
    responses.enqueue(STATE["events"], event, "mist")
    save_state()
    print(f"[mist] relay -> {target} ({cause}, {event['timeConfidence']} "
          f"{event['executedAt']})")
    return True


def acknowledge(target: str, action_id) -> None:
    """Answer a command that found the relay already at `target`.

    Nothing is pulsed, but the command WAS carried out, and it gets a RESPONSE
    like any other. That is what lets the dashboard read "no RESPONSE" as
    "this command never ran" (superseded before the Pi polled) rather than
    also meaning "it ran, but nothing needed switching". The time is when the
    Pi applied it; the relay's real switch is the earlier RESPONSE.
    """
    responses.enqueue(STATE["events"], responses.stamp(target, "COMMAND", action_id), "mist")
    save_state()
    print(f"[mist] already {target} - command {action_id} acknowledged")


def run_for(seconds: float) -> None:
    """Start the loop, wait, stop it.

    Goes through set_state() rather than fire() so a bench run leaves the state
    file correct and switching back to serve mode does not inherit a stale
    belief. The try/finally still matters for the same reason it always did:
    without it a Ctrl-C during the wait would skip the stop and leave the board
    looping with nothing tracking it.
    """
    set_state("ON", "BENCH")
    print(f"started — running for {seconds:.0f}s")
    try:
        time.sleep(seconds)
    finally:
        set_state("OFF", "BENCH")
        print("stopped")


def switch(target: str) -> None:
    """Drive the relay to `target` and return. No timer, no waiting.

    The bench twin of an untimed dashboard run, and possible for the same
    reason: the board latches, so the mister keeps going after this process
    exits. Nothing is left watching it - `off` (or the dashboard, or the
    service starting up) is what ends the run.

    Goes through set_state() rather than fire() so the state file stays true
    and serve mode does not inherit a stale belief, which is the same reason
    run_for() does.
    """
    if not set_state(target, "BENCH"):
        print(f"[mist] already {target} - nothing to do")

    if target == "ON":
        print("running with no timer - stop it with "
              "`mist_relay_control.py off` or the dashboard")


def flip() -> None:
    """One raw pulse, leaving the believed state alone.

    For when the belief and the hardware have come apart. With only two states
    any disagreement is exactly one toggle, so a single pulse is enough - and
    it is the HARDWARE that moves, because the belief is what the dashboard is
    already showing.

    Deliberately does not touch the belief. Pulsing and inverting would move
    both, leaving them exactly as far apart as they started:

        drifted        believed OFF, actually ON
        after fire()   believed OFF, actually OFF   <- already correct
        after invert   believed ON,  actually OFF   <- broken again

    This is the only place other than set_state() allowed to call fire().
    """
    fire()
    print(f"[mist] pulsed - the relay should now be {STATE['believed']}, "
          f"which is what the dashboard shows")


# ---------------------------------------------------------------------------
# Config - format and parsing shared with the sensors via pi_common.config
# ---------------------------------------------------------------------------

def _load_config_data():
    """The file, parsed. JSON or `key: value`, same as the sensors."""
    return load_config_data(CONFIG_FILE)


def read_gpio():
    """Just the pin name.

    Separate from read_config() and deliberately forgiving: a bench run of
    `mist_relay_control.py 60` should still work on a Pi where config.txt has not
    been filled in yet, and the pin is the one setting that run genuinely
    needs. Everything else read_config() validates is about registration.
    """
    try:
        data = _load_config_data()
    except OSError:
        return DEFAULT_GPIO

    return data.get("GPIO") or data.get("gpio") or DEFAULT_GPIO


def read_config():
    """JSON or `key: value` text, same as the sensors."""
    try:
        data = _load_config_data()
    except OSError as e:
        raise SystemExit(f"[mist] cannot read {CONFIG_FILE}: {e}")

    actuator_type = data.get("Type") or data.get("actuatorType")
    location = data.get("Location") or data.get("locationName")

    # /api/registerActuator rejects a payload without these, and an actuator
    # that never registers just polls nothing forever. Failing here names the
    # file instead of leaving a 400 to be traced back from the dashboard.
    if not actuator_type or not location:
        raise SystemExit(
            f"[mist] {CONFIG_FILE}: 'Type' and 'Location' are required "
            f"(got Type={actuator_type!r}, Location={location!r})"
        )

    return {
        "deviceUUID": device_uuid(),
        "actuatorType": actuator_type,
        "locationName": location,
        "actuatorName": data.get("Name") or data.get("actuatorName"),
        "description": data.get("description") or data.get("Description"),
        "gpio": data.get("GPIO") or data.get("gpio") or DEFAULT_GPIO,
        "pollSeconds": to_number(data.get("Poll"), DEFAULT_POLL_SECONDS),
        "maxRunSeconds": to_number(data.get("MaxRun"), DEFAULT_MAX_RUN_SECONDS),
    }


def device_uuid():
    """This Pi's UUID - the same file and the same meaning as the sensors.
    See pi_common.identity for the warning about symlinking it BEFORE the first
    start on a Pi that runs both."""
    return get_device_uuid(UUID_FILE)


# ---------------------------------------------------------------------------
# Backend
# ---------------------------------------------------------------------------

def find_backend():
    """First address in networkList.txt that answers /api/time, or None.

    The search itself is pi_common.discovery, shared with the sensor clients -
    this used to be a third hand-written copy of it. The once-per-outage logging
    lives there too: discovery runs on every poll while the backend is missing,
    and logging per attempt would put one identical line in the journal every
    few seconds, the same reason C5A.py logs a failed serial open once.
    """
    return _find_backend(str(NETWORK_LIST), port=BACKEND_PORT)


def register(base_url, config):
    r = requests.post(
        f"{base_url}/api/registerActuator",
        json={
            "deviceUUID": config["deviceUUID"],
            "actuatorType": config["actuatorType"],
            "locationName": config["locationName"],
            "actuatorName": config["actuatorName"],
            "description": config["description"],
        },
        timeout=5,
    )
    r.raise_for_status()
    return r.json().get("actuatorID")


def report() -> bool:
    """Tell the backend what the hardware is doing, plus the queued moments it
    changed. Returns True when there is no point sending it again.

    It is NOT a heartbeat - liveness belongs to the device agent, which runs
    once per Pi and reports for the whole box. So this runs on a state change,
    or while events are still queued, and an idle relay writes nothing.

    A 404 means the backend has no place for this actuatorID (swapped out, or
    a rebuilt database): the ID is dropped, the next cycle registers again,
    and the events stay queued until then.
    """
    if LINK["base_url"] is None or LINK["actuatorID"] is None:
        return False

    sending = responses.batch(STATE["events"])

    r = requests.post(
        f"{LINK['base_url']}/api/actuatorState",
        json={
            "actuatorID": LINK["actuatorID"],
            "state": STATE["believed"],
            "events": sending,
        },
        timeout=5,
    )

    if responses.settle(STATE["events"], len(sending), r.status_code, "mist"):
        print(f"[mist] backend has no actuator {LINK['actuatorID']} - re-registering")
        LINK["actuatorID"] = None

    save_state()

    # Done unless it is worth sending again: a 5xx may pass, and after a 404
    # the state goes up again once the actuator has registered. Another 4xx
    # would only be refused again every poll.
    return r.status_code < 500 and r.status_code != 404


# ---------------------------------------------------------------------------
# Serve mode
# ---------------------------------------------------------------------------

def apply_command(cmd, max_run, off_at):
    """Act on a command we have not seen before. Returns the new off_at."""
    action = cmd.get("action")

    action_id = cmd.get("actionID")

    if action == "ON":
        if not set_state("ON", "COMMAND", action_id):
            acknowledge("ON", action_id)

        # No duration means no end time - the run lasts until an OFF arrives.
        # See RUNS WITH NO DEADLINE at the top: this is the form that does NOT
        # survive the backend going away mid-run, and it is chosen on purpose.
        #
        # Only a missing duration means that. A present-but-unusable one (a
        # zero, a negative, a string that is not a number) is a malformed
        # request rather than a request for no timer, so it falls back to
        # max_run instead of silently becoming run-forever.
        requested = cmd.get("durationSeconds")

        if requested is None:
            return None

        seconds = to_number(requested, max_run)

        if seconds <= 0:
            seconds = max_run

        return time.monotonic() + min(seconds, max_run)

    if action == "OFF":
        if not set_state("OFF", "COMMAND", action_id):
            acknowledge("OFF", action_id)
        return None

    # SET_SPEED belongs to the fan. Return off_at unchanged rather than None -
    # clearing a live timer here would strand the relay ON with nothing left to
    # switch it off.
    print(f"[mist] ignoring action {action!r}")
    return off_at


def _shutdown(signum, frame):
    """Never leave the mister running because the service stopped."""
    print(f"[mist] signal {signum} - stopping")

    try:
        set_state("OFF", "SHUTDOWN")
        report()
    except Exception as e:
        print("[mist] shutdown report failed:", e)

    sys.exit(0)


def serve():
    config = read_config()
    poll = config["pollSeconds"]
    max_run = config["maxRunSeconds"]

    print(f"[mist] {config['actuatorType']} @ {config['locationName']}, "
          f"pin {config['gpio']}, poll {poll}s, max run {max_run}s")

    # The board keeps its physical state across a restart, so a state file
    # saying ON means it is probably still misting. Converge before doing
    # anything else - this is what makes Restart=always safe.
    if STATE["believed"] == "ON":
        print("[mist] state file says ON after a restart - forcing OFF")
        set_state("OFF", "STARTUP")

    signal.signal(signal.SIGTERM, _shutdown)
    signal.signal(signal.SIGINT, _shutdown)

    # Report the converged state once at startup, so the dashboard is right
    # from the first poll rather than after the first command.
    report_pending = True

    off_at = None

    while True:
        # Before the network, always: the auto-off has to fire whether or not
        # the backend is reachable.
        if off_at is not None and time.monotonic() >= off_at:
            print("[mist] run finished")
            set_state("OFF", "TIMER")
            off_at = None
            report_pending = True

        try:
            if LINK["base_url"] is None:
                LINK["base_url"] = find_backend()

                if LINK["base_url"] is None:
                    print("[mist] backend unavailable")
                    time.sleep(poll)
                    continue

                print("[mist] backend:", LINK["base_url"])
                LINK["actuatorID"] = None

            if LINK["actuatorID"] is None:
                LINK["actuatorID"] = register(LINK["base_url"], config)
                print("[mist] registered actuatorID:", LINK["actuatorID"])

            r = requests.get(
                f"{LINK['base_url']}/api/actuatorCommand",
                params={"actuatorID": LINK["actuatorID"]},
                timeout=5,
            )

            # No place for this actuator any more: register again rather
            # than reading the error body as a command. Its actionID would be
            # None, which would look like a new command.
            if r.status_code == 404:
                print(f"[mist] backend has no actuator {LINK['actuatorID']} - re-registering")
                LINK["actuatorID"] = None
                time.sleep(poll)
                continue

            cmd = r.json()

            if cmd.get("actionID") != STATE["lastActionID"]:
                STATE["lastActionID"] = cmd.get("actionID")
                off_at = apply_command(cmd, max_run, off_at)
                save_state()
                report_pending = True

            # ON STATE CHANGE, or while events are queued. A relay sitting idle
            # writes nothing - the device agent reports liveness. Retried on the
            # next poll until the backend takes it, which is why it is a flag
            # and a queue and not a single call.
            if report_pending or STATE["events"]:
                if report():
                    report_pending = False

        except requests.RequestException as e:
            # Network trouble only. Anything else is a real bug: let it crash
            # and let systemd restart us clean.
            print("[mist] backend error:", e)
            LINK["base_url"] = None

        time.sleep(poll)


if __name__ == "__main__":
    # Arguments first, before reading any file, so a usage error is not buried
    # under startup chatter about missing config or state.
    #
    # No default mode on purpose. The original single-mode script treated a
    # bare call as "mist for 60 seconds", which is now a trap: someone
    # expecting the service types `mist_relay_control.py`, gets a silent 60-second
    # run, and sees no attempt to reach the backend. Nothing here touches the
    # hardware unless it was asked to.
    if len(sys.argv) < 2:
        raise SystemExit(USAGE)

    arg = sys.argv[1]
    seconds = None

    if arg not in ("serve", "flip", "on", "off"):
        try:
            seconds = float(arg)
        except ValueError:
            raise SystemExit(f"[mist] unknown mode {arg!r}\n\n{USAGE}")

        if seconds <= 0:
            raise SystemExit(f"[mist] run length must be positive, got {seconds}")

    # Every mode, not just serve: a bench run must pulse the same pin the
    # service does.
    GPIO_PIN = read_gpio()

    load_state()

    if arg == "serve":
        serve()
    elif arg == "flip":
        flip()
    elif arg in ("on", "off"):
        switch(arg.upper())
    else:
        run_for(seconds)
