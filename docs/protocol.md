# DP100 USB protocol

What this component relies on, and where it comes from. ALIENTEK does not publish the protocol. None of this has been
checked on hardware by this project yet.

The most thorough source is [dp100-studio](https://github.com/slastra/dp100-studio/blob/main/docs/PROTOCOL.md), which
verified its description on a real unit (hardware 1.4, firmware 1.5). The command layout was also compared with the
bytecode of ALIENTEK's `ATK-DP100DLL(x64)_2.0.dll`.

## Transport

USB HID, `2e3c:af01`, one interface with a 64 byte interrupt endpoint in each direction and no report IDs. The host asks,
the DP100 answers. It has to be in USBD mode.

| Byte | |
|---|---|
| 0 | `FB` to the DP100, `FA` from it |
| 1 | Command |
| 2 | Sequence, `0` |
| 3 | Length of the data |
| 4… | Data, little endian |
| then 2 | CRC-16/MODBUS of everything before it, low byte first |

A write is answered with one byte: `1` accepted, `0` refused. Accepted does not mean that anything happened.

## Commands

| Command | | Data |
|---|---|---|
| `10` | Device info | |
| `30` | Measurements | |
| `35` | Setpoints and presets | see below |
| `40` | System settings | none to read, the settings to write |

`45` is called SYSTEM_SET in the DLL's list of commands, but the DLL writes the settings with `40`. `11` to `15` update
the firmware; this component does not contain them.

### `35`: setpoints and presets

10 bytes: selector, output on, voltage (mV), current (mA), OVP (mV), OCP (mA). The high half of the selector says what
to do, the low half is the preset:

| Selector | |
|---|---|
| `0n`, alone | Read preset n |
| `80`, alone | Read the setpoints in use, and which preset is active |
| `2n` | Output on or off, voltage and current. **OVP and OCP are ignored.** |
| `4n` | Store preset n. For the active preset this also applies OVP and OCP, at once. The DLL sends `6n`. |
| `An` | Switch to preset n; the rest of the data is 0. Turns the output off. |

## Differences from webdp100

[webdp100](https://github.com/scottbez1/webdp100) already had the frame, the measurements, `80` and `2n`. The other
sources add:

- **Changing OVP and OCP.** webdp100 sends them with `2n`, which does not change them. They have to be stored.
- Presets: reading, storing and switching.
- System settings: OPP, OTP, backlight, volume, reverse polarity protection, output at power-up.
- Byte 15 of the measurements is the protection that tripped: 1 OVP, 2 OCP, 3 OPP, 4 OTP, 5 REP, 6 UVP.
- The output state that comes with the setpoints can be wrong. The mode in the measurements is right.
- Timeouts, and reading back after each write.

## Things to work around

| The DP100… | The driver… |
|---|---|
| takes up to about 100 ms to carry out a write | waits before it reads back |
| acknowledges writes that it ignores | compares, and tries again up to three times |
| replaces all setpoints and the output state with each write | reads them right before |
| remembers changed setpoints per preset until it loses power | writes the stored ones after switching |
| is said to turn the output on when leaving preset 0, with some firmware | turns the output off before and, if needed, after |
| locks its buttons while a host talks to it | stops talking when told to hand over |

## Sources

- [dp100-studio](https://github.com/slastra/dp100-studio)
- [EspUsbHost](https://github.com/tanakamasayuki/EspUsbHost/tree/main/examples/HID/EspUsbHostDp100Power), which
  controls a DP100 from an ESP32-S3
- [DP100-Lab](https://github.com/aIeXoid/DP100-Lab), [dp100-cli](https://github.com/AndySze/dp100-cli),
  [open_dp100](https://github.com/lessu/open_dp100), [webdp100](https://github.com/scottbez1/webdp100)
- [DP100-PyQt5-GUI](https://github.com/ElluIFX/DP100-PyQt5-GUI), for the DLL
