# Link

The project ships as four repos:

| Part | Repo | Latest release |
| ---- | ---- | -------------- |
| Dashboard + database | [sp_dashboard](https://github.com/Korawit-chn/sp_dashboard) | [v2.4.0](https://github.com/Korawit-chn/sp_dashboard/tree/v2.4.0) |
| Pi sensor node | [sp_piSensor](https://github.com/Korawit-chn/sp_piSensor) | [v2.2.0](https://github.com/Korawit-chn/sp_piSensor/tree/v2.2.0) |
| Pi actuator node **(this repo)** | [sp_piActuator](https://github.com/Korawit-chn/sp_piActuator) | [v1.2.0](https://github.com/Korawit-chn/sp_piActuator/tree/v1.2.0) |
| Shared Pi environment | [sp_piAll](https://github.com/Korawit-chn/sp_piAll) | [v1.0.0](https://github.com/Korawit-chn/sp_piAll/tree/v1.0.0) |

# Mist maker

Relay-driven mist maker, controlled from the dashboard. Built to match the
sensor Pi clients — same `config.txt` format, same `device_uuid.txt`, same
`networkList.txt`, same register-then-poll shape.

| File | |
|------|--|
| `mist_trigger.py` | Fires exactly one trigger and exits. Takes the pin as an argument; nothing else in it should change. |
| `mist_relay_control.py` | Everything else: manual runs, dashboard control, registration, status reporting. |
| `config.txt` | Type, location, poll interval, run cap. |
| `networkList.txt` | Candidate backend addresses, tried in order. |
| `deploy/mist.service` | systemd unit. |

## Running it

```
python3 mist_relay_control.py 60      # mist for 60 seconds, then stop
python3 mist_relay_control.py serve   # obey the dashboard (this is what systemd runs)
python3 mist_relay_control.py flip    # one raw pulse - see "When the relay is out of sync"
```

The pin comes from `GPIO:` in `config.txt` and is passed through to
`mist_trigger.py`, which also runs standalone if you want to test the board
without any of the rest:

```
python3 mist_trigger.py          # one pulse on D17, the default
python3 mist_trigger.py D27      # one pulse on D27
```

`read_gpio()` resolves the pin for every mode, not just `serve`, so a bench run
hits the same pin the service does. It falls back to `D17` if the key or the
whole config file is missing.

No new dependencies: `requests` is already in the sensor venv.

```
source ~/venv/bin/activate
python3 mist_relay_control.py serve
```

## The board toggles — why that shapes everything

The relay board is edge-triggered and latching. It has no "set ON" and no
"set OFF", only a single input that flips it to whatever it was not, and there
is no way to read back what state it is in.

The dashboard is the opposite: `GET /api/actuatorCommand` re-serves the latest
command on every poll. Acting on that directly would pulse the relay every few
seconds and the mister would strobe.

So `mist_relay_control.py` keeps a **believed state** in `mist_state.json` and fires
only on a transition. `set_state()` is the only function allowed to trigger the
board in normal operation. If you add code that calls `fire()` directly, the
belief drifts away from the hardware and stays wrong.

`mist_state.json` also holds `lastActionID`. A command is applied once and
never re-applied — without that, the stale `ON` sitting at the top of the log
would undo the Pi's own auto-off on the very next poll.

## Safety

Three rules, none of which need the network:

1. **Every run has an end time.** There is no run-forever mode. An `ON` gets
   either the duration the dashboard asked for or `MaxRun` from `config.txt`,
   whichever is smaller. This is also the whole network-failure story: if the
   backend disappears mid-run, the timer still fires.
2. **Start-up converges to OFF.** If `mist_state.json` says `ON`, the board is
   probably still misting from before the restart, so the service fires once
   and reports OFF. This is what makes `Restart=always` safe.
3. **Clean shutdown turns it off.** SIGTERM fires a last pulse if the relay is
   believed ON. The unit allows 20 s for it — a stop that gets SIGKILLed would
   leave the mister running.

Set `MaxRun` from how long the unit tolerates running dry, not from how long a
typical run is. It is the outer bound on every failure mode above.

**Do not run `serve` and a manual `mist_relay_control.py 60` at the same time.**
Manual runs go through `set_state()` so the belief stays correct, but two
processes racing on one state file and one relay is still a mess.
`sudo systemctl stop mist` first.

## When the relay is out of sync

A missed pulse, a power glitch, or someone pressing the button on the board
itself will leave the belief wrong, and with no readback nothing can detect
that. The dashboard will confidently show the opposite of what the mister is
doing.

With only two states, a disagreement is always exactly **one toggle** out. So
one raw pulse fixes it, and it is the hardware that moves — the belief is what
the dashboard is already showing.

```
sudo systemctl stop mist
python3 mist_relay_control.py flip     # one pulse, belief left alone
sudo systemctl start mist
```

`flip` deliberately does **not** change the stored belief. Pulsing *and*
inverting would move both and leave them just as far apart:

| | believed | actually |
|---|---|---|
| drifted | OFF | ON |
| after the pulse | OFF | OFF — correct |
| if it also inverted | ON | OFF — broken again |

If `mist_state.json` is missing entirely, the script assumes OFF and says so on
startup. That is the only assumption that cannot itself turn the mister on, but
it is an assumption — check the hardware.

## Device UUID

`device_uuid.txt` means the same thing here as on the sensor Pis: **one UUID
per physical Pi.** It is created on first run if absent.

If this Pi also runs sensors, there is nothing to link: every script sits in
the same flat directory (`INSTALL.md` step 5), so they all read the same
`device_uuid.txt` and the box has one identity in both tables.

Worth knowing: a sensor is identified by `(deviceUUID, typeID, locationID)`, so
one Pi can own several `Sensor` rows. `Actuator.deviceUUID` is `UNIQUE` on its
own, so **one Pi can own exactly one actuator row.** Fine for the mist maker
today. The day this Pi also drives the fan, the second registration will
silently land on the mist row — the fix then is a composite key on `Actuator`,
not a second UUID file.

## Running as a service

```
sudo cp deploy/mist.service /etc/systemd/system/
sudo nano /etc/systemd/system/mist.service     # check WorkingDirectory and the venv path

sudo systemctl daemon-reload
sudo systemctl enable --now mist.service
```

Check it:

```
systemctl status mist
journalctl -u mist -f
```

## What it talks to

| Call | When |
|------|------|
| `GET /api/time` | backend discovery, one per address in `networkList.txt` |
| `POST /api/registerActuator` | once, on first contact — find-or-create by `deviceUUID` |
| `GET /api/actuatorCommand` | every `Poll` seconds |
| `POST /api/actuatorState` | mister: on every state change. Fan: only when it has an event to send (a command applied, a run ending, start-up, shutdown, a stall or recovery), one poll after the change so the event carries the rpm at the new duty. Either way it carries the queued `events`; an idle fan sends nothing |

Nothing here schedules by the wall clock, so a wrong clock cannot misfire the
relay. The one timestamp it writes, when the hardware switched, uses the same
corrected clock as the sensors: the offset `device_agent.py` publishes. With
the agent running the time is marked `SYNCED`; without it, `ESTIMATED`.

The backend writes a command into `actuatorlog` (`MANUAL` or `AUTOMATION`)
when it is issued. The Pi answers with when it actually switched: each time
the relay or the fan duty changes, it stamps the time with its own clock
straight after the hardware call, keeps the event in its state file
(`mist_state.json` / `fan_state.json`), and sends it in `events` on the next
`POST /api/actuatorState`. The backend stores each one as a `RESPONSE` row
with `responseTo` set to the command it carried out (empty for a timer
ending, a startup or a shutdown), and the dashboard shows "ran at" from it.

That queue is the only thing kept through an outage, and it is kept because
the times are facts that do not go stale. Commands are not: one missed during
an outage is stale by the time the link is back, so nothing is replayed.

Every command applied gets an event, even one that changes nothing (Stop on a
mister that is already off), so a command with no `RESPONSE` is one that never
ran. If the place has been given to another device, the backend answers 404;
the client then drops its actuatorID, re-registers, and keeps its events.

## Automation

Climate rules exist in the database (`ClimateRules`, `ClimateRuleActuator`) but
nothing evaluates them yet. When that lands, this script needs no change: it
obeys the latest command regardless of `triggerSource`, so `AUTOMATION` rows
are picked up by exactly the same poll that handles `MANUAL`.
