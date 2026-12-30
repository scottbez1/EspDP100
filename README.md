# EspDP100

A touch screen remote for the ALIENTEK DP100 power supply. An ESPHome component makes an ESP32-P4 the USB host, as
[webdp100](https://github.com/scottbez1/webdp100) does with a browser, and LVGL does the rest in YAML. It works on its
own: no PC, no Home Assistant.

<img src="docs/photo.jpg" width="400" alt="The remote standing behind a DP100: both show 2.48 V and 0.004 A, with the current being limited" />

> **Status:** runs on real hardware, as in the photo. Try it without a load first.

https://github.com/user-attachments/assets/c48dbdc4-aab7-4a24-838a-5bd8816cd13e

![Four screens: the readout lit amber with the output on; the current highlighted while it is being limited; keypad; presets](docs/screens.png)

- Voltage, current, power, CV/CC, input voltage and temperature
- Graph of the last minute, 10 minutes or hour, showing peaks as short as one reading
- Charge, energy and time counters
- Setpoints by keypad or with − and +, in steps to choose
- All ten presets: view, load, overwrite
- OVP, OCP, OPP, OTP and the DP100's other settings
- Says which protection tripped, and clears it
- The off button is on every page

## Getting started

[`examples/guition-jc4880p443.yaml`](examples/guition-jc4880p443.yaml) is a complete configuration for the Guition
JC4880P443. Provide the secrets it names and flash it. For chips before revision 3, set `engineering_sample: true`.
Use ESPHome 2026.12.3 or later.

![Wiring: the Guition board gets power through its upper, full speed USB-C port. A USB-A to USB-C cable goes from its lower, high speed USB-C port to the USB-A port on the right side of the DP100. The DP100 gets its own power through the USB-C port above that.](docs/wiring.svg)

1. **Power the board through its full speed USB-C port.**
2. **Check that the DP100's screen shows USBD,** which is the default. If it shows USBH, double-tap ◀ to switch before
   connecting anything: in that mode its USB-A port supplies 5 V, which would then meet the board's own 5 V.
3. **Connect the DP100's USB-A port to the board's high speed USB-C port** with an ordinary USB-A to USB-C cable, without
   a hub.

## Using it

- **Hold the button to turn on:** it fills up, and the output comes on when it is full. Turning off takes a touch.
- **Tap a setpoint** for the keypad, or *step* for another step size. Hold − or + to keep going.
- **The readout lights up amber while the output is on**, and red when a protection has tripped. The current is shown
  inverted while it is being limited.
- **CV or CC shows next to the value that is being held.** The bars behind the setpoints fill with what is measured, so
  the full one is in charge. A tripped protection shows next to its value too.
- **Tap the readout** for another graph time span. **Hold it** to reset the counters.
- **Loading a preset turns the output off.**
- **OVP and OCP belong to the active preset.** Changing them stores them there, with the present voltage and current.
- **The DP100's own buttons are locked** while it is being read. *Settings → Hand over* releases them.
- **If the cable comes out, the output stays as it is.** Turn it off on the DP100. The remote never turns the output on
  by itself after reconnecting.

## Your own configuration

The screen is a package for 480x800 displays, in [`ui/dp100-480x800.yaml`](ui/dp100-480x800.yaml). Its colors and fonts
are substitutions. The component can also be used without it:

```yaml
external_components:
  - source: github://scottbez1/EspDP100
    components: [dp100]

dp100:
  id: psu
  update_interval: 100ms # default
  simulate: false # true: a made up DP100, for trying things out
  on_message: # x says what went wrong
    - logger.log:
        format: "%s"
        args: [x.c_str()]
  on_reading:
    - lambda: |-
        // Stop after 2 Ah
        if (id(psu).output_on() && id(psu).totals().amp_hours() >= 2.0f)
          id(psu).set_output(false);
```

[`dp100.h`](components/dp100/dp100.h) lists what lambdas can use. There are no Home Assistant entities, but a template
sensor makes one:

```yaml
sensor:
  - platform: template
    name: Output Voltage
    unit_of_measurement: V
    accuracy_decimals: 3
    update_interval: 5s
    lambda: return id(psu).voltage();
```

## How it works

| | |
|---|---|
| `protocol.h` | Frames. [docs/protocol.md](docs/protocol.md) describes them, with sources. |
| `driver.cpp` | Reads the state and carries out commands. No ESPHome in here. |
| `simulator.h` | A DP100 for the tests and for `simulate: true` |
| `usb_link.cpp` | Connects the driver to ESPHome's `usb_host` |

The DP100 acknowledges writes even if it ignores them, and each write carries the output state along with all setpoints.
So the driver reads the state right before each write and checks the result after it. Turning off goes ahead of
everything else, and a command that fails takes those waiting behind it with it.

## Tests

```sh
tests/run.sh                 # driver against the simulator
esphome run tests/host.yaml  # the whole screen in a window on a PC; needs SDL2
```

## Credits

[dp100-studio](https://github.com/slastra/dp100-studio) for its protocol description, and the other projects listed in
[docs/protocol.md](docs/protocol.md#sources).
