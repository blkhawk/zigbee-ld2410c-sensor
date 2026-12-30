# Zigbee presence sensor: XIAO ESP32-C6 + HLK-LD2410C

A Zigbee end device that reports occupancy from an HLK-LD2410C 24 GHz radar.

It joins as a mains-powered end device, not a router, so no other Zigbee devices route their traffic through it. This is to prevent reliability issues with the firmware impacting other devices in the network. I didn't feeel that this is tested enough for it to be a routing element. 

Its receiver stays on, so settings written from ZHA arrive immediately.

Presence is read from the radar's **UART report frames**. The OUT pin is not used.

## Wiring

| LD2410C pin | XIAO ESP32-C6       | Notes                              |
|-------------|---------------------|------------------------------------|
| VCC         | 5V                  | The radar needs 5 V (≈80 mA)       |
| GND         | GND                 |                                    |
| TX          | D7 / GPIO17 (RX)    | 3.3 V logic, connect directly      |
| RX          | D6 / GPIO16 (TX)    |                                    |
| OUT         | not connected       |                                    |

Optional external button (same function as BOOT): D1 / GPIO1 → push button → GND. This is generally not needed if you can just powercycle the device. the case has an optional indentation for a larger pushbutton. 

Light sensor (optional, for "only switch on when dark"): an LDR as a voltage divider into A0. The one used here is about 100 kΩ in a brightly lit room and in the megaohm range in the dark. for a more common 10K LDR divide the other resistors by 10. 

```
3V3 ── LDR ──┬── D0 / A0
             ├── 470 kΩ ── GND
             └── 100 nF ── GND
```

Approximate levels with 470 kΩ: 100 kΩ (bright room) ≈ 820, 300 kΩ ≈ 610, 1 MΩ (dim) ≈ 320, 5 MΩ (dark) ≈ 85. A 100 kΩ resistor would squeeze the whole dim-to-dark range into roughly 20–250. The 100 nF capacitor is needed with resistances this high: the ADC draws a little current while sampling, and the capacitor supplies it, so the reading stays accurate and steady.

UART: 256000 baud, 8N1. This is the module's factory default. If you changed the baud rate in the HLKRadarTool app, change `RADAR_BAUD`.

## What the firmware does

1. At boot it enters config mode and reads the firmware version and the current parameters.
2. If the parameters differ from the settings below, it writes them, reads them back and prints them. The radar stores them in its own flash, so they are only written when something changes.
3. It leaves config mode and parses the basic report frames, about 10 per second.
4. Occupancy is set when the target state is anything other than "none". The radar's own no-one duration decides when the state goes back to clear.
5. If no reports arrive for 3 s, presence is reported **clear** (so lights don't stay on forever) and the set-up is run again every 3 s. You can plug the radar in while the board is running.
6. The occupancy state is sent to the hub on every change, and again every 5 minutes, so a lost report doesn't stick.
7. A second endpoint sends On/Off commands to directly bound lights or groups (see below).

## Settings (top of `src/main.cpp`)

| Constant            | Value        | Meaning                                                          |
|---------------------|--------------|------------------------------------------------------------------|
| `DEFAULT_MAX_GATE`  | 5            | Range until changed from ZHA: detection ends at (gate + 1) × 0.75 m, so 5 = 4.5 m |
| `MOVING_THRESHOLD`  | factory      | Energy threshold 0–100 per gate. **Lower = more sensitive**      |
| `STATIC_THRESHOLD`  | factory      | The same for stationary targets (gates 0 and 1 are not settable) |
| `DEFAULT_NO_ONE_SECONDS` | 30      | Clear delay until changed from ZHA (see below)                   |
| `LOG_TARGET`        | 1            | Print `[target]` lines on serial                                 |

The current set-up is **range up to about 4.5 m, factory thresholds and a 30 s clear delay**:

- **Thresholds.** Very low thresholds (around 10) make the radar pick up the background: in testing, a static echo of energy 11–12 stayed at 2.6 m with nobody there. If it never clears, raise the thresholds on the gates that show energy with nobody present. Look at the `e=` values in the `[target]` lines to find them.
- **Clear delay of 30 s.** The radar goes back to clear 30 s after the last detection, so someone sitting very still does not make it flicker to clear. You can change it from ZHA without reflashing (see "Clear delay from ZHA").

The factory defaults for comparison: moving thresholds 50 50 40 30 20 15 15 15 15, static thresholds – – 40 40 30 30 20 20 20, no-one duration 5 s.

## Serial log (115200 baud)

```
[radar] firmware V2.04.23022511
[radar] current: max gate moving 8 static 8, no-one 5 s
[radar]   moving thresholds:  50  50  40  30  20  15  15  15  15
[radar]   static thresholds:   0   0  40  40  30  30  20  20  20
[radar] writing settings
[radar] now: max gate moving 8 static 8, no-one 30 s
[radar]   moving thresholds:  10  10  10  10  10  10  10  10  10
[radar]   static thresholds:   0   0  10  10  10  10  10  10  10
[radar] ready
[target] moving            moving  120 cm e= 64 | stationary  118 cm e= 40 | distance  120 cm
[presence] OCCUPIED
[target] none              ...
[presence] clear
```

`[target]` lines are printed on each state change, and once a second while someone is present.

BOOT button: a short press prints a status line (Zigbee, presence, radar, report and bad-frame counts). Holding it for 3 s does a Zigbee factory reset (leave the network and pair again).

External button: the XIAO's own BOOT button is tiny and can't be reached in the case, so a push button between **D1 (GPIO1) and GND** does the same thing. It uses the internal pull-up, so no resistor is needed.

## Build and flash

```bash
pio run -t upload -t monitor
```

The PlatformIO setup is the same as in the other XIAO ESP32-C6 projects: pioarduino platform, Zigbee end-device mode (`ZIGBEE_MODE_ED`) and the `zigbee.csv` partition table.

## Pairing with Home Assistant (ZHA)

In ZHA, choose **Add device**, then power the board (or hold BOOT for 3 s if it was paired before). The onboard LED blinks while searching for a network. Once the board has joined, the LED shows the occupancy state.

It uses standard clusters only, so ZHA needs no quirk:

| Endpoint | Cluster                   | Role                                  |
|----------|---------------------------|---------------------------------------|
| 10       | Occupancy Sensing (0x0406) | server: the occupancy binary sensor   |
| 11       | On/Off (0x0006)            | client: sends On/Off for direct binding |
| 12       | Analog Output (0x000D)     | server: detection range in metres     |
| 13       | Illuminance Measurement (0x0400) | server: LDR light level         |
| 14       | Analog Output (0x000D)     | server: dark threshold                |

Model ID `ZBRadarLD2410C`, manufacturer `DIY`.

If the board was paired before this firmware added endpoints 11 to 14, remove the device from ZHA and pair it again (hold BOOT for 3 s), so ZHA reads the new endpoint.

## Detection range from ZHA

Endpoint 12 is a standard Analog Output that ZHA shows as a number entity, **Detection range**, in metres (2.25–6.0 m in 0.75 m steps).

- The radar only works in 0.75 m steps, so other values are rounded to the nearest step and the rounded value is reported back to ZHA.
- The same limit applies to moving and stationary targets. The firmware writes it to the radar and stores it in the ESP's flash, so it survives reboots and wins over `DEFAULT_MAX_GATE`.
- Log: `[settings] detection range 4.00 m requested by the hub -> 3.75 m (gate 4)`, then the radar's `writing settings` lines.

## Clear delay from ZHA

The occupancy endpoint has the standard **PIR occupied to unoccupied delay** attribute (Occupancy Sensing 0x0406, attribute 0x0010, seconds). ZHA shows it on the device page under **Configuration** as a number, "Occupied to unoccupied delay".

- When it is changed, the firmware writes the new value to the radar as its no-one duration and stores it in the ESP's flash. It survives reboots and wins over `DEFAULT_NO_ONE_SECONDS`.
- Log: `[settings] occupied to unoccupied delay set to 60 s by the hub`, then the radar's `writing settings` / `now:` lines.
- 0 clears as soon as the radar stops seeing anyone. The upper limit is 65534 s.
- A Zigbee factory reset (BOOT for 3 s) keeps the stored value. Change it from ZHA again if needed.

If the entity doesn't appear, remove the device from ZHA and pair it again, so ZHA reads the new attribute.

### Switching from the earlier router firmware

The device type is decided when it joins, so after flashing:

1. Remove the device in ZHA.
2. Hold the button (BOOT or the external one) for 3 s to leave the old network.
3. Pair it again with **Add device**.

Devices that used it as their parent will find another router by themselves. A battery device that stays offline may need a button press or a re-pair. The radar settings set from ZHA (clear delay, range, dark threshold) are kept: the flash area that stores them didn't move.

## Direct binding to a light

With a binding, the sensor switches a light, relay or group itself. The commands don't pass through Home Assistant, so it keeps working if Home Assistant is down.

1. In Home Assistant, open the sensor's device page, then **⋮ → Manage Zigbee device → Bindings**.
2. Bind to a device (the light or relay) or to a ZHA group. For a group, select the **On/Off** cluster.
3. Check the serial log: a BOOT short press shows `switch bound`, and every presence change logs `[switch] sending On/Off to bound devices`.

How it behaves:

- On is sent when presence starts and Off when it clears. Nothing is repeated, so a light switched by hand stays that way until presence changes again.
- With an LDR fitted, On is only sent when it's dark (see below).
- The switch endpoint only uses bindings made from the hub. The library would otherwise bind it automatically to lights it finds; this is turned off.
- When the radar is lost, Off is sent as well.

## Light level and dark threshold

The LDR level is a **relative value from 0 (dark) to 1000 (bright)**, not calibrated lux. ZHA shows it as an illuminance sensor in "lx", but read the number as the relative level. It is measured every 0.5 s without smoothing. It is sent to ZHA when it changes by 20 or more (at most every 10 s), and at least every 5 minutes, so ZHA can lag the real level by up to 10 s.

**Dark threshold** (ZHA number, 0–1000): it counts as dark when the level is at or below the threshold.

- The default is 1000, which means "always dark", so there is no light gating until you set it. It is stored in flash like the other settings.
- To set it: at the light level where the lamp should start switching on, read the level (ZHA's illuminance sensor, the `[light]` log lines, or a BOOT short press) and set the threshold to that value.

How it gates the direct binding:

- **Presence starts and it's dark:** On is sent.
- **Presence starts and it's bright:** nothing is sent (the log shows `[switch] bright …, not switching on`).
- **It gets dark while someone is present** (dark for 10 s, so a passing shadow doesn't count): On is sent once. Set `DUSK_SWITCH_ON` to `false` to turn this off.
- **Presence clears:** Off is always sent.
- **Re-entry within 30 s of that Off** (if the lamp had been switched on by the sensor): it counts as dark without asking the LDR, so On is sent straight away. The LDR takes a few seconds to go dark after the lamp turns off and would otherwise still read "bright". Change `RETRIGGER_WINDOW_MS` to adjust.
- Brightness never sends Off. Otherwise the lamp would switch itself off as soon as it lit up the LDR.
- The occupancy sensor in ZHA is never gated, so Home Assistant automations still see every presence change.

Mount the LDR so it doesn't look straight at the lamp. Gating still works if it does, because the level is only checked before the lamp is on, but the reading in Home Assistant is more useful that way.

## Corner case (OpenSCAD)

`case/corner_case.scad` is a two-part case for a vertical room corner. The front face is at 45° to both walls, so the radar looks along the corner's bisector and its ~120° field of view covers the 90° of the room. It is 80 mm wide at the front, 64 mm tall and 40 mm deep.

- **front:** the front plate carries everything.
  - The radar sits in a rim behind a 1.2 mm window, antenna side facing out.
  - The XIAO (22.2 × 18 × 3.5 mm) sits on a raised pad, with the USB-C end pointing down. A separate **clamp bar** (5 mm wide, 3 mm thick) presses on the middle of it. The bar is held by two **M3 × 6** screws into posts with **4 mm M3 heat-set inserts**. It only touches the middle 12 mm, and is relieved over the edge pads so it doesn't press on soldered wires. The bar's underside sits 0.2 mm below the XIAO's 3.5 mm height (`clamp_press`), so it clamps the board when tightened.
  - The LDR sits in a sleeve beside the radar.
  - The plate is held by 3 **M3 × 8 cylinder-head screws** (DIN 912 / ISO 4762), 2 from below and 1 from above. They go into **M3 heat-set inserts** in the plate's tabs. Press each insert in from the tab's outer face, the side the screw comes from. Hole sizes: 3.45 mm screw clearance, 5.7 mm head counterbore, 4.175 mm insert hole. The insert length is 5.7 mm (`insert_l`; the tabs grow with it). The bottom and top of the body are 4.5 mm thick, so the heads sit in 3.2 mm counterbores just below flush.
- **body:** the back walls, bottom and top.
  - The **USB-C opening and the 5 V cable hole are both in the bottom**. The cable hole is next to the corner so the cable can run down the corner.
  - Two countersunk screw holes per wall for mounting. Double-sided tape works too.
  - **Button pocket in the top** for a 12 × 12 mm SMD tactile switch (wired to D1 and GND): 12.2 × 12.2 mm and 3 mm deep, so the base sits flush and only the plunger sticks out. Two 6.2 × 1.7 mm slots sit just outside two opposite sides of the base (15.6 mm across, for a switch that is 15 mm wide over its contacts). They are open from the top surface down into the case, so the contacts drop into them and the wires go straight inside. The top wall is thickened underneath to make room for the pocket. It is 20 mm behind the front face, clear of the top screw. Glue the switch into the pocket.

```bash
openscad -o body.stl  -D 'part="body"'  case/corner_case.scad
openscad -o front.stl -D 'part="front"' case/corner_case.scad
openscad -o clamp.stl -D 'part="clamp"' case/corner_case.scad
```

The exported parts are already turned for printing. Print the body with the open front on the bed: the back walls then lean at 45° and need no supports. Print the plate outer face down. `part="assembly"` shows both with board stand-ins.

Values marked MEASURE in the file come from datasheets, so check them against your boards: the LD2410C board (22 × 16 mm), the XIAO's PCB thickness and how far its USB-C socket sticks out. If the USB plug doesn't seat fully, adjust `usb_gap` / `usb_overhang`.

**Do not power from USB and the 5 V cable at the same time.** As far as I know, the XIAO's 5V pin connects straight to the USB 5 V line without a diode (check Seeed's schematic), so the supply would feed into the computer's USB port. Unplug the 5 V supply before connecting USB, or put a Schottky diode in the supply's + line.

## Files

- `src/ld2410_proto.h`: frame builder and parser for the LD2410 UART protocol. It has no Arduino dependency and can be tested on a PC.
- `src/main.cpp`: radar set-up, presence logic, Zigbee (occupancy and switch endpoints) and the button/LED handling.
- `case/corner_case.scad`: the corner case.
