# esphome-uhubctl

[uhubctl](https://github.com/mvp/uhubctl) for [ESPHome](https://esphome.io): switch the power of
individual USB hub ports from Home Assistant. An ESP32-S3 (or S2) acts as the USB host for
the hub, the way a PC does for desktop uhubctl.

For every hub port you can expose:

| Platform | Entity | What it does |
|---|---|---|
| `switch` | USB n power | Port power on/off (`uhubctl -a on/off`), state restored after reboot |
| `button` | USB n power cycle | Off, wait `off_time`, on (`uhubctl -a cycle`) |
| `binary_sensor` | USB n connected | A device is connected to the port |
| `text_sensor` | USB n device | What is on the port: `1915:c00a Nordic Semiconductor nRF52 Connectivity C8C715759851`, `empty`, `off` |

Chained hubs work, including 16-port hubs built from 5 hub chips.

## Hardware

- **ESP32-S3** (or ESP32-S2) board. The hub goes on the **USB OTG** port: GPIO19 (D−) and GPIO20 (D+).
  On ESP32-S3-DevKitC-1 that is the connector labelled **USB**.
- **Hub with per-port power switching** ("ppps"). See uhubctl's
  [compatible hubs](https://github.com/mvp/uhubctl#compatible-usb-hubs). Many cheap hubs report
  ppps without real power switches: the port reports "off" but the device stays powered.
- **5 V for the hub.** Most boards do not output 5 V on the OTG connector. Use a self-powered hub,
  or a board option that feeds the board's 5 V to that connector (some ESP32-S3 boards have a
  `USB-OTG` solder jumper).
- **Logging** must use UART0 (the **UART** connector on DevKitC boards). The chip has one internal
  USB PHY, and the hub takes it over. The component refuses a config that logs over the
  built-in USB port.

## Install

```yaml
esp32:
  board: esp32-s3-devkitc-1
  variant: esp32s3
  framework:
    type: esp-idf

logger:
  hardware_uart: UART0

external_components:
  - source: github://Anat01y/esphome-uhubctl
    components: [uhubctl]

uhubctl:

switch:
  - platform: uhubctl
    name: "USB 1 power"
    location: "1-1"
    port: 1

button:
  - platform: uhubctl
    name: "USB 1 power cycle"
    location: "1-1"
    port: 1
    off_time: 2s

binary_sensor:
  - platform: uhubctl
    name: "USB 1 connected"
    location: "1-1"
    port: 1

text_sensor:
  - platform: uhubctl
    name: "USB 1 device"
    location: "1-1"
    port: 1
```

Complete configs: [examples/basic.yaml](examples/basic.yaml), and
[examples/16-port-hub.yaml](examples/16-port-hub.yaml) with
[examples/usb-port.yaml](examples/usb-port.yaml), which puts all 16 ports of a 16-port hub in
Home Assistant using one package per port.

### Finding locations

Ports are addressed like uhubctl: `location` is the hub and `port` its port number.
`1-1` is the hub on the ESP32's USB port, `1-1.3` is a hub on port 3 of that hub, and so on.
Hubs with more than 4 or 7 ports are usually several hub chips chained inside one case. Flash
once with just `uhubctl:` and read the log:

```
[I][uhubctl.bus]: Attached: 1-1 [0bda:5411 Generic USB2.1 Hub, USB 2.10, 4 ports, ppps]
[I][uhubctl.bus]: Attached: 1-1.3 [0bda:5411 Generic USB2.1 Hub, USB 2.10, 4 ports, ppps]
[I][uhubctl.bus]: Attached: 1-1.4 [0bda:5411 Generic USB2.1 Hub, USB 2.10, 4 ports, ppps]
[I][uhubctl.bus]: Attached: 1-1.4.2 [1915:c00a Nordic Semiconductor nRF52 Connectivity D9A4B05E035A]
```

Here `1-1.4.2` means the device is on hub `1-1.4`, port `2`. Plug a device into each physical
port in turn to map the printed numbers on the case. Do not create switches for the ports that
link to the internal hub chips (`1-1` ports 3 and 4 above): turning one off cuts 4 or more ports.

## Configuration

### `uhubctl:`

| Option | Default | |
|---|---|---|
| `scan_interval` | `500ms` | How often hub ports are polled for attach/detach (min 100 ms) |
| `control_timeout` | `500ms` | Timeout for one USB control request |
| `configure_devices` | `true` | Send SET_CONFIGURATION to devices on the ports, as a PC would, so they may draw full current |
| `default_port_power` | `true` | Power of ports without a switch, and of switches whose restore mode yields no state |

### Port platforms

All four take `location` (required), `port` (required, 1–14) and the usual entity options
(`name`, `id`, `icon`, `internal`, ...).

- `switch`: also `restore_mode`, default `RESTORE_DEFAULT_ON`. The restored state is applied
  when the hub is enumerated, so a port that should stay off does not get switched on at boot.
  The switch shows the power you asked for. If the hub cuts the power itself (over-current
  protection), the switch stays on and the device sensor shows `off`; toggle the switch to power
  the port again.
- `button`: also `off_time`, default `2s`. While a cycle runs, the switch keeps showing "on".
  On a port that is switched off the button does nothing.

## How it works

- The component drives the ESP32-S3 USB OTG controller in host mode through ESP-IDF's HCD (host
  controller driver), one layer below the public USB Host Library.
- The controller has 8 host channels. The USB Host Library assigns one channel to every pipe,
  and a hub needs two, so a 16-port hub (5 hub chips) does not fit. This component uses **one**
  control pipe for every device and points it at the target address before each request.
  Hub interrupt endpoints are not used; ports are polled with `GET_STATUS` instead.
- Every device found is enumerated (address, descriptors, strings), so the text sensor can show
  what is attached. Hubs are configured and their ports powered.
- Port power uses the same USB 2.0 hub class requests that uhubctl sends through libusb:
  `GET_STATUS(port)` and `SET_FEATURE`/`CLEAR_FEATURE(PORT_POWER)`.
- A hub that stops answering while still attached is dropped after 3 failed scans (its ports
  show `hub not found`) and reset and enumerated again. The device on the ESP32's port is retried
  every 10 s for as long as it stays attached and does not enumerate.
- All USB work runs in its own FreeRTOS task. ESPHome's main loop only reads a snapshot and
  queues commands, so it never blocks on USB.

## Limitations

- ESP-IDF framework only, ESP32-S2/S3 only, and ESP-IDF **5.5.6 or a later 5.5.x** (ESPHome
  2026.11's default). The HCD is a private ESP-IDF API: `hcd.h` and `usb_private.h` are bundled
  unchanged from ESP-IDF 5.5.6 (Apache-2.0, © Espressif) and must match the IDF version.
- Cannot be combined with ESPHome's `usb_host` component (both need the OTG controller).
- Full Speed only (the ESP32-S2/S3 host has no High Speed), and no USB 3.
- Low-speed devices (keyboards, mice) behind a hub are shown as `connected` but not identified.

## License

GPL-2.0, as uhubctl. See [LICENSE](LICENSE) and [COPYING](COPYING).
`hcd.h` and `usb_private.h` are Apache-2.0, © Espressif Systems.
