# Teleoperation

OpenMBot can be driven three ways: the terminal app (`scripts/teleop.py`), the browser app
(`scripts/teleop_web.py`), or autonomously via the arena scripts. This page covers the two
"human drives" modes, with focus on the browser app (keyboard, gamepad, phone).

Safety model (both apps): **hold to drive, release to stop.** The browser resends the current
command every 50 ms; if that stops (tab hidden, page closed, network gap) the robot stops within
300 ms. The robot's own lease stops it if the server dies. Blur / `visibilitychange` and Space
keyboard / B gamepad all clear the command immediately.

## Keyboard (terminal, `scripts/teleop.py`)

`ros2 teleop_twist_keyboard` layout plus arrows; hold several keys to blend forward and turn:

```
u i o        forward-right, forward, forward-left
j   l        turn left, turn right
m , .        back-left, back, back-right
```

| Key | Action |
| --- | --- |
| arrows, `u i o j k l m , .` | hold a direction to drive |
| `k` or Space | stop |
| `q` / `z` | faster / slower (both, 10 %) |
| `w` / `x` | linear faster / slower |
| `e` / `c` | angular faster / slower |
| `1`-`9`, `0` | speed limit 1-10 |
| `Esc` / Ctrl-C | quit (terminal only) |

Start it with `python scripts/teleop.py` (Wi-Fi) or `--usb /dev/ttyUSB0`.

## Browser app (`scripts/teleop_web.py`)

One responsive page: status pill (DRIVING / STOPPED / REFUSED / NO LINK / MAINTENANCE), link dot with RTT, battery, a large joystick (mouse or touch), an always-visible STOP button, commanded-vs-measured velocity bars (measured from the encoder deltas in the `/cmd` reply), a 10 s speed chart, slow/normal/fast presets and the Debug table. `--fake` shows the link as `sim/fake`. On phones the settings sit in a drawer; landscape works.

![Desktop](img/teleop-desktop.png)
![Phone](img/teleop-phone.png)
![Phone landscape](img/teleop-landscape.png)

```
python scripts/teleop_web.py            # http://127.0.0.1:8080
python scripts/teleop_web.py --fake     # UI only, no robot
python scripts/teleop_web.py --listen 0.0.0.0:8080   # phones on the same Wi-Fi/hotspot
```

The page has a 3x3 on-screen pad (mouse or touch), the two limit sliders (max speed m/s, turn
rate rad/s), and a big status banner. Commands are sent as analog floats in `[-1, 1]`:
`linear = forward * max speed`, `angular = turn * turn rate`.

### Gamepad (browser Gamepad API)

Press a button on the gamepad first so the browser reports it. The page polls
`navigator.getGamepads()` every 50 ms, applies a 0.12 deadzone (with rescaling), and gamepad
input wins over keys while a stick is outside the deadzone. "Gamepad: \<id\>" appears in the
status area when connected.

| Input | Action |
| --- | --- |
| Left stick Y | forward / back (up = forward) |
| Right stick X (or left stick X if the pad has only 2 axes) | turn (left = positive) |
| RT / R2 | boost: max speed = the slider value (otherwise 60 % of the slider) |
| A / cross | nothing |
| B / circle | stop |

### Phone (touch joystick)

1. Put the phone and the robot's Wi-Fi on the same network (or the robot's hotspot).
2. Start the server on the laptop/Pi with `--listen 0.0.0.0:8080`. A non-loopback listen
   requires an access token: one is generated (8 random chars) unless you pass `--token XYZ`.
   The startup line prints the full URL, e.g. `http://192.168.4.23:8080/?token=Ab12Cd34`.
3. Open that exact URL (token included) on the phone. The page then sends the token with every
   command; a `/cmd` without the right token (header `X-Teleop-Token` or JSON field `token`) is
   rejected with 403. Loopback (`127.0.0.1`) needs no token.
4. The touch/mouse joystick is the main control (the old 3x3 pad is gone; keys still work): drag the knob to drive (up = forward, right = turn right), release and the knob
   springs back to zero. Page scrolling during the drag is suppressed.

Firewall: the teleop web server is **TCP**, not UDP, so open the TCP port:

```
sudo firewall-cmd --zone=nm-shared --add-port=8080/tcp
```

(`--add-port=8080/udp` is NOT it — UDP would never match this server.) Loopback-only usage needs
no firewall change.

### Safety notes

- 300 ms deadman: the page resends every 50 ms; any gap stops the robot within 0.3 s.
- Releasing all input, Space, B, window blur, or a hidden tab stops the robot.
- The speed/turn sliders cap the limits; the host and firmware clamp on top of those.
- Anyone with the URL and token can drive the robot — treat a non-loopback `--listen` as
  "trusted LAN/hotspot only", and keep the default `--listen 127.0.0.1:8080` otherwise.