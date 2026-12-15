# esphome-uhubctl

`usb_hub_power`: [uhubctl](https://github.com/mvp/uhubctl) for [ESPHome](https://esphome.io). Switch the
power of individual USB hub ports from Home Assistant. An ESP32-S3 (or S2) acts as the USB host for
the hub, the way a PC does for desktop uhubctl.

![Ports 1 and 2 switched off and on from Home Assistant: their LEDs on the 16-port hub follow](docs/demo.gif)

For every hub port you can expose:

| Platform | Entity | What it does |
|---|---|---|
| `switch` | USB n power | Port power on/off (`uhubctl -a on/off`), state restored after reboot |
| `button` | USB n power cycle | Off, wait `off_time`, on (`uhubctl -a cycle`) |
| `binary_sensor` | USB n connected | A device is connected to the port |
| `text_sensor` | USB n device | What is on the port: `1915:c00a Nordic Semiconductor nRF52 Connectivity C8C715759851`, `empty`, `off` |

Chained hubs work, including 16-port hubs built from 5 hub chips. Entities are created for every
port from just the port count, or listed one by one; either way the device log shows the hub tree
and a ready-to-copy config.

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

Add the component and pick one of two setups.

```yaml
esp32:
  board: esp32-s3-devkitc-1
  variant: esp32s3
  framework:
    type: esp-idf

logger:
  hardware_uart: UART0      # the USB OTG port is taken by the hub
  tx_buffer_size: 2048      # the generated config fits in one log message

external_components:
  - source: github://Anat01y/esphome-uhubctl
    components: [usb_hub_power]
```

### Automatic: give the number of ports

```yaml
usb_hub_power:
  ports: 16
```

This creates, for each port `nn` from 01 to 16, the entities
`USB nn power`, `USB nn connected`, `USB nn device` and `USB nn power cycle`
(ids `usb_nn_power`, `usb_nn_connected`, `usb_nn_device`, `usb_nn_power_cycle` for automations),
plus a `Re-learn port mapping` button.

At first boot the component maps the slots to the hub's ports:

1. It finds the hub's own chips. Multi-port hubs (7, 10, 16 ports) are several hub chips in one
   case; the ports that link the chips are internal and get no slot. The chips are the hub on the
   ESP32's port and the hubs of the same model chained below it, or, if that does not give
   `ports` ports, every hub below it (hubs with chips of different models).
2. If the number of remaining ports equals `ports`, slots are assigned in tree order (a chip's
   ports 1, 2, ..., descending into internal links in place) and the mapping is saved to flash.
   If it does not match, nothing is mapped (the device sensors show `not mapped`) and the log says
   what was found. A hub plugged into one of the ports while the mapping is learned adds ports, so
   the count does not match: unplug it, or use `order:`.
3. On later boots the saved mapping is used right away, so each port gets its switch state as soon
   as its chip appears. Once the hub has settled the mapping is checked against it; if it does not
   match (another hub, even with the same chip), it is learned again. `Re-learn port mapping` does
   the same on request. While a mapping is learned, every port is powered, so that chips behind a
   port switched off by the old mapping show up; if learning fails, those ports are switched off
   again. A hub plugged into a port after the mapping was learned is fine: the port stays a slot.

USB cannot tell which socket on the case is "7", so slot `USB 07` is always the same socket but
not necessarily the one labelled 7. To find out, plug a device into each socket and watch which
`USB nn connected` turns on, then rename the entities in Home Assistant. Or fix the order in
YAML: the log prints the learned mapping as a ready-to-edit `order:` list.

```yaml
usb_hub_power:
  ports: 16
  order: ["1-1:1", "1-1:2", "1-1.3:1", "1-1.3:2",            # USB 01-04
          "1-1.3.3:1", "1-1.3.3:2", "1-1.3.3:3", "1-1.3.3:4",  # USB 05-08
          ...]
```

### Manual: list the ports

Flash once with just `usb_hub_power:` and open the device logs (Home Assistant: ESPHome → device →
Logs). The component prints the hub tree and the config for it, ready to copy:

```
USB topology: 5 hub chips, 16 ports for devices
1-1  0bda:5411 Generic USB2.1 Hub, USB 2.10, 4 ports, ppps
  port 1: 1915:c00a Nordic Semiconductor nRF52 Connectivity F45973FADC57
  port 2: empty
  port 3: hub chip 1-1.3 (internal link)
  ...
Or manual: one package per port (renumber n to match the hub's labels):
usb_hub_power:

packages:
  usb_ports:
    url: https://github.com/Anat01y/esphome-uhubctl
    files:
      - { path: examples/usb-port.yaml, vars: { n: "01", location: "1-1", port: 1 } }
      ...
```

The report is printed at boot, when the hubs change, and whenever a log viewer connects. With the
default `tx_buffer_size` (512) a long config is split over several log messages: drop the
`[I][usb_hub_power:...]` lines when copying, or set `tx_buffer_size: 2048`.

Each port can also be written out by hand. `location` is the hub in uhubctl's format (`1-1` is
the hub on the ESP32's port, `1-1.3` the hub on its port 3) and `port` its port number:

```yaml
usb_hub_power:

switch:
  - platform: usb_hub_power
    name: "USB 1 power"
    location: "1-1"
    port: 1

button:
  - platform: usb_hub_power
    name: "USB 1 power cycle"
    location: "1-1"
    port: 1
    off_time: 2s

binary_sensor:
  - platform: usb_hub_power
    name: "USB 1 connected"
    location: "1-1"
    port: 1

text_sensor:
  - platform: usb_hub_power
    name: "USB 1 device"
    location: "1-1"
    port: 1
```

Do not add switches for the internal links (`hub chip ... (internal link)` in the report):
turning one off cuts 4 or more ports.

Complete configs: [examples/16-port-hub.yaml](examples/16-port-hub.yaml) (automatic),
[examples/16-port-hub-manual.yaml](examples/16-port-hub-manual.yaml) with
[examples/usb-port.yaml](examples/usb-port.yaml) (manual), and
[examples/basic.yaml](examples/basic.yaml) (one port).

## Configuration

### `usb_hub_power:`

| Option | Default | |
|---|---|---|
| `ports` | | Automatic mode: number of ports to create entities for (1–48) |
| `order` | | Automatic mode: fixed mapping instead of the learned one, `"location:port"` per slot, slot 1 first |
| `off_time` | `2s` | Automatic mode: off time of the power-cycle buttons |
| `scan_interval` | `500ms` | How often hub ports are polled for attach/detach (min 100 ms) |
| `control_timeout` | `500ms` | Timeout for one USB control request |
| `configure_devices` | `true` | Send SET_CONFIGURATION to devices on the ports, as a PC would, so they may draw full current |
| `default_port_power` | `true` | Power of ports without a switch (manual mode), and of switches whose restore mode yields no state |

### Port platforms (manual mode)

All four take `location` (required), `port` (required, 1–14) and the usual entity options
(`name`, `id`, `icon`, `internal`, ...).

- `switch`: also `restore_mode`, default `RESTORE_DEFAULT_ON`. The restored state is applied
  when the hub is enumerated, so a port that should stay off does not get switched on at boot.
- `button`: also `off_time`, default `2s`.

### Behaviour

- The switch shows the power you asked for. If the hub cuts the power itself (over-current
  protection), the switch stays on and the device sensor shows `off`; toggle the switch to power
  the port again.
- While a power cycle runs, the switch keeps showing "on". On a port that is switched off the
  power-cycle button does nothing.
- Device sensor values: the device (`vid:pid manufacturer product serial`), `empty`, `off`,
  `connected` (a device that could not be identified), `hub not found`, or `not mapped`
  (automatic mode, mapping not learned).

## How it works

- The component drives the ESP32-S3 USB OTG controller in host mode through ESP-IDF's HCD (host
  controller driver), one layer below the public USB Host Library.
- The controller has 8 host channels. The USB Host Library assigns one channel to every pipe,
  and a hub needs two, so a 16-port hub (5 hub chips) does not fit. This component uses **one**
  control pipe for every device and points it at the target address before each request.
  Hub interrupt endpoints are not used; ports are polled with `GET_STATUS` instead.
- After a change the tree must be quiet for 2 s before the topology is reported or the automatic
  mapping is learned.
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
- Cannot be combined with ESPHome's `usb_host` component, so `usb_uart` and other USB device
  components cannot talk to devices on the hub. See below.
- Full Speed only (the ESP32-S2/S3 host has no High Speed), and no USB 3.
- Low-speed devices (keyboards, mice) behind a hub are shown as `connected` but not identified.

## ESPHome's `usb_host` component

`usb_hub_power` has its own small USB host and cannot be used together with ESPHome's
`usb_host` (the build refuses the combination). Both drive the same USB OTG controller, and
there is only one.

A backend built on `usb_host` is technically possible: with `enable_hubs: true`, ESP-IDF's USB
Host Library enumerates hubs; this component could register as one more client, rebuild the
locations from each device's parent hub and port, and send the same `SET_FEATURE` /
`CLEAR_FEATURE(PORT_POWER)` requests to the hubs. It would let `usb_uart` and similar components
use the devices on the hub. It is not implemented, because of a hardware limit:

- The ESP32-S2/S3 USB OTG controller has **8 host channels**. The USB Host Library keeps one
  channel per open pipe for as long as a device is attached: a hub takes 2 (control and status
  interrupt), every other device at least 1, and a serial device (`usb_uart`) about 4
  (control, bulk in, bulk out, interrupt).
- So under `usb_host` a single 4-port hub with two or three simple devices, or with one serial
  device, already uses most of the channels. A 16-port hub, which is 5 hub chips, needs 10
  channels for its chips alone and cannot even be enumerated completely.
- `usb_hub_power` avoids the limit by using a single control pipe for every device (one
  channel), switched to each device's address before a request, and by polling hub ports
  instead of keeping their interrupt pipes open. That works for hubs and power control, but
  leaves no way to run class drivers such as serial.

Also untested: the USB Host Library's own hub driver tracks each port's state, and switching a
port's power behind its back would have to look to it like an unplug and re-plug.

## License

GPL-2.0, as uhubctl. See [LICENSE](LICENSE) and [COPYING](COPYING).
`hcd.h` and `usb_private.h` are Apache-2.0, © Espressif Systems.
