Butt Heat Controller
====================

Custom physical controller for Haval Dargo's seat heaters, A/C temperature and airflow.

Hardware and connections
------------------------

This shall run on ESP32C3 board with TJA1050 (5V power supply) or similar module, like TJA1051/3 (5V supply and 3V3 logic supported).
Connect to 5V supply (or more likely IGN 12V) and BD-CAN-1 (see the car schematics which is publicly available).

Controls: three rotary encoders — `(K1) [display] (K2) (K3)`, K3 is the farthest from the driver —
and an SSD1306 0.91" 128x32 display which fits above the "MODE" knob in the car.

Control scheme (K1 = left/driver, K2 = right/passenger, K3 = fan). Rows marked "(planned)" are
not implemented yet; see `main/controls.c` for what is actually wired.

| Gesture | K1 (driver) | K2 (passenger) | K3 (fan) |
|---|---|---|---|
| Rotate | Driver A/C temperature | Passenger A/C temperature | Fan speed |
| Click | Driver seat heat `3→2→1→0→3`; if vent is on, step vent down to 0 | Passenger seat heat, same | **(planned)** Massage: off → restore last mode & intensity (default: waves, max); on → cycle `3→2→1→0` |
| Press + Rotate | **(planned)** Massage mode, prepared and applied on release | **(planned)** Airflow direction | **(planned)** Seat vent, prepared and applied on release: left = driver vent max, right = passenger vent max, one step back = cancel |
| Long-press | Seat memory recall (stages 1–3) | Disable two-zone A/C (stage 1) | **(reserved)** Settings menu (later); nothing for now |

Massage intensity follows the seat-heating order (highest first), unlike the stock UI.
"Prepared" actions show a hint in parentheses while the knob is held; the hint disappears
when the action is cancelled. Releasing the knob applies whatever is still prepared.

Power (IGN) connection:
H08/P08 pin29 wire A239 R-Y, IG1, fuse F122 10A
(H08/P08 pin32 wire A221 <s> ACC?)

BD-CAN-1 connection:
H104/P104 pin1,pin2 (Green-Red, Blue-Black)

"Montage map" from some alarm systems vendor: https://integrator.tecel.ru/api/attachment/181021
(it describes how to access the connectors under left kick panel)

Thingiverse project with a better description: https://www.thingiverse.com/thing:7438047

Logic
-----

1. Listen for 2D1#00xx000000000000 messages, where `xx` is a heater status byte. They come like 10 per second.
2. Control: send 36D#00yy200000000040, where yy is a heater status *with offset*.
3. After sending a message, do not change internal state for external messages for e.g. 500ms, so that the machine will have time to react.
4. Bus error state: show "spinner" with LEDs.

Tasks:

1. Bus RX. Also responsible for bus reconnects?
2. Bus TX. Not sure if it is really required though.
3. Router task. Gets events from rotary-encoder queue (the driver uses single queue for everything) and routes them to the respective tasks.
4. Button and rotary encoders input. Also sends CAN msgs? One task per button and per encoder. Each task gets events from both input and can and is responsible for interpreting them and notifying the display.
5. Display output task.

Communication:
RX -> Button (separate task per each)
Button -> TX (or just send directly?)
Button -> Display
RX -> Display (error state)

Types:
- ac_temp_t (LO, HI, unknown, half-degrees)
- butt_temp_t (0, 1, 2, 3, unknown)

States:
1. Loading, or bus error. Spinner. Denoted by spinner_sem taken by non-LED task.
2. Normal: show info based on led_from_can_queue.
3. Input (250ms after button press): show info based on led_from_btn_queue


What can go wrong
-----------------

The PCB schematics' maximum input voltage is 18V. Anything below is okay — so jump starting the car should not damage this device.
What happens if this voltage is exceeded for some reason? At 20-26V, D3 will die, together with a fuse. Recovery: replace D3 and fuse.
Above 40V: U4 and C3 may also die.

CAN bus. This device is connected to BD-CAN-1 — one of the 6 CAN buses in Haval Dargo. PCB version uses TJA1051T/3 chip — it has a built-in timeout, so even if MCU hangs, CAN bus is never held busy.
If another CAN chip is used in your build, *and* MCU hangs in CAN-low condition (never occured on the prototype) — in the worst case BD-CAN-1 will become irresponsible. What does it mean for the car? This bus is used for the following devices, which will stop communicating with each other:
- Multimedia system
- Front doors (buttons)
- Front seats (seat moving buttons)
- Wireless phone charger
- Climate control system
- KBCM module
- Most noticeable: multi-switch under steering wheel

Note: nothing critical (steering, brake, ignition) is affected.

How to fix this if it ever happens? Power cycle will most likely help. If it doesn't then disconnect the device. That's why the device should be connected with a detachable connector rather than wired in directly.

Firmware updates
----------------

Two ways, neither needs an ESP-IDF install:

**OTA (in the car):** hold the left knob's button while switching ignition on.
The display shows an AP name, a password and `192.168.4.1`. Join the
`ButtHeat-OTA` Wi-Fi from a phone or laptop (password is on the display), open
<http://192.168.4.1> and upload the `buttheat.bin` from the
[releases page](https://github.com/MarSoft/Haval-ButtHeat/releases).
The page is served by the device, so the phone needs no internet during the
upload — but download the `.bin` beforehand (Android keeps LTE alive on this
AP; iPhones go offline). Power-cycle to leave OTA mode.

**USB (first flash / recovery):** open the
[web installer](https://marsoft.github.io/Haval-ButtHeat/) in desktop
Chrome/Edge/Firefox or Chrome on Android, connect the board over USB, click
Install. iOS browsers have no USB-serial access — use OTA there. The installer
reflashes bootloader + partition table + app in one go.

Safety net: an update is written to the inactive slot, and the bootloader
rolls back to the previous image unless the new one runs for 5 seconds after a
normal boot. Every release contains the OTA code itself, so an update can't
lock you out of updating again. Versioning: `v0.9.x` pre-release, `v1.0.0` =
first hardware/PCB generation (prototype hardware = `v0.1`).
