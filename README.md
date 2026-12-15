# esp-uhubctl

[uhubctl](https://github.com/mvp/uhubctl) for the ESP32-S3: turn power on and off for the
individual ports of a USB hub. The ESP32-S3 acts as the USB host instead of a PC.

The firmware gives you a serial console with a `uhubctl` command. It takes the same options
and prints the same output as the desktop tool.

```
uhubctl> uhubctl
Current status for hub 1-1 [2109:2817 VIA Labs, Inc. USB2.0 Hub, USB 2.10, 4 ports, ppps]
  Port 1: 0103 power enable connect
  Port 2: 0100 power
  Port 3: 0100 power
  Port 4: 0100 power
uhubctl> uhubctl -p 1 -a cycle -d 3
```

## How it works

- The ESP32-S3 USB OTG controller runs in host mode. The firmware drives it through ESP-IDF's
  low-level host controller driver (HCD, a private API, tested with ESP-IDF v5.5) instead of
  the USB Host Library.
- The ESP32-S3 has only 8 host channels. The standard stack assigns one to every pipe, and a hub
  needs two (control + interrupt). A 16-port hub contains 5 hub chips, so the standard stack
  cannot handle it. This firmware uses **one control pipe for all devices**: before each
  request it points the pipe at the target address. Hub interrupt endpoints are not used;
  every hub's ports are polled with `GET_STATUS` instead (every 500 ms by default).
- Every device found is enumerated (address, descriptors, strings), so port lines show what is
  attached, as uhubctl does. Hubs are configured and their ports powered.
- Port power uses the same hub class requests uhubctl sends through libusb:
  `GET_STATUS(port)` and `SET_FEATURE`/`CLEAR_FEATURE(PORT_POWER)`.

Example with a 16-port hub (5 chained RTS5411 hubs):

```
uhubctl> uhubctl -l 1-1.4
Current status for hub 1-1.4 [0bda:5411 Generic USB2.1 Hub, USB 2.10, 4 ports, ppps]
  Port 1: 0103 power enable connect [1915:c00a Nordic Semiconductor nRF52 Connectivity C8C715759851]
  ...
uhubctl> uhubctl -l 1-1.4 -p 4 -a cycle -d 2
```

## Hardware

| What | Connection |
|---|---|
| Hub upstream port | ESP32-S3 USB OTG: GPIO19 (D−) and GPIO20 (D+). On ESP32-S3-DevKitC-1 this is the port labelled **USB** |
| Console | UART0 (GPIO43 TX / GPIO44 RX). On DevKitC-1 this is the port labelled **UART** (CP210x/CH343 bridge), 115200 baud |
| VBUS for the hub | The ESP32-S3 cannot switch 5 V on the OTG port, and many boards (including DevKitC-1 by default) do not output 5 V there. Use a **self-powered hub** (recommended), or check your board's schematic for a VBUS-out option |

Port power switching works only on hubs that really switch VBUS per port ("ppps").
See uhubctl's [list of compatible hubs](https://github.com/mvp/uhubctl#compatible-usb-hubs).
The ESP32-S3 host is Full Speed only, which is fine for controlling a USB 2.0 hub.

USB-Serial-JTAG shares its PHY with USB OTG, so it is unavailable while this firmware runs.
Flash through the UART port, or hold BOOT while resetting to get the ROM bootloader.

## Build and flash

ESP-IDF v5.5 (the HCD API used is private, so other versions may need small changes). Locally:

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/cu.usbserial-XXXX flash monitor
```

Or with Docker, without installing ESP-IDF:

```sh
docker run --rm -v "$PWD":/project -w /project espressif/idf:v5.5 idf.py build
```

## Usage

All the uhubctl options that make sense on this hardware are supported:

| Option | Meaning |
|---|---|
| `-a, --action off\|on\|cycle\|toggle\|flash` (or `0..4`) | action for the selected ports |
| `-p, --ports 1,3-4` | ports to operate on [all] |
| `-l, --location 1-1.3` | limit by hub location |
| `-L, --level 2` | limit by location level |
| `-n, --vendor 2109` | limit by VID:PID prefix |
| `-H, --searchhub text` | limit by hub description |
| `-s, --search text` | limit by attached device description (selects its hub and port) |
| `-d, --delay 2` | off time for cycle / on time for flash, seconds |
| `-r, --repeat 1` | send the power-off request N times |
| `-w, --wait 20` | ms between repeated power-off requests |
| `-f, --force` | operate on ganged / non-switching hubs too |
| `-R, --reset` | reset (re-enumerate) the hub after power-on |
| `-e`, `-N` | accepted for compatibility, no effect |
| `-v`, `-h` | version, help |

Examples:

```
uhubctl                         # status of all ports
uhubctl -l 1-1.3 -p 2 -a off    # port 2 of hub 1-1.3 off
uhubctl -l 1-1.4 -p 2-4 -a on   # ports 2..4 of hub 1-1.4 on
uhubctl -s C8C715759851 -a cycle  # find a device by serial and power-cycle its port
uhubctl -l 1-1 -a cycle -d 5    # all ports of hub 1-1 off for 5 s, then on
uhubctl -l 1-1 -p 1 -a toggle
```

Other console commands: `help`, `restart`.

## Configuration (`idf.py menuconfig` → *uhubctl configuration*)

| Option | Default | |
|---|---|---|
| `UHUBCTL_POWER_ON_ATTACH` | y | Power all ports when a hub is attached (switching hubs start with every port off; the Linux hub driver normally does this) |
| `UHUBCTL_PERSIST_STATE` | y | Save each hub's (by location) port power state to NVS after every action and restore it when the hub is attached again, including after an ESP32-S3 reboot |
| `UHUBCTL_CONFIGURE_DEVICES` | y | Send SET_CONFIGURATION to non-hub devices, as a PC would, so they may draw full current |
| `UHUBCTL_SCAN_INTERVAL_MS` | 500 | How often hub ports are polled for attach/detach |
| `UHUBCTL_CTRL_TIMEOUT_MS` | 500 | Timeout for control requests |

## Differences from desktop uhubctl

- Hubs on the ESP32-S3 OTG port only: `1-1` is the first hub, `1-1.N` a hub on its port N, and so on.
- Full Speed only (the ESP32-S3 host has no High Speed), and no USB 3, so `-e` has no effect.
- Low-speed devices (keyboards, mice) are detected on their port but not enumerated, so they show
  no description and cannot be found with `-s`.
- `-R` resets the hub with a port reset from its parent (or a root port reset for `1-1`) and enumerates it again.
- The saved power state is keyed by hub location (e.g. `1-1.3`), since the chips inside one
  hub usually share a VID:PID.

## License

GPL-2.0, same as uhubctl. See [LICENSE](LICENSE) and [COPYING](COPYING).
