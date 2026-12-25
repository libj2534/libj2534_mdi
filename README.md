# libj2534_mdi

A native Linux [SAE J2534-1](https://en.wikipedia.org/wiki/SAE_J2534) v04.04
PassThru driver for the first generation **GM MDI** (Bosch / Vetronix,
`USB 0525:a4a2`) and its clones, in plain C.

The MDI is a small Linux computer that shows up as a USB network adapter. It
runs the diagnostics itself, and a PC talks to it over TCP. So there is no
libusb, no kernel module and no udev rule here, only sockets. See
[PROTOCOL.md](PROTOCOL.md) for what goes over them.

> ⚠️ **This software talks to vehicle control modules.** Reading, writing, or
> reflashing an ECU can render it inoperable. Provided **as is, with no
> warranty**. You are solely responsible for how you use it.

## Status

| | Tested on |
|---|---|
| CAN: receive, transmit, filters, loopback, periodic messages | Trionic 7, KWP2000 session |
| ISO14230: fast init, with and without the L line | Trionic 7, same reads as over CAN |
| ISO9141: 5 baud init | Trionic 7, keywords only |
| ISO15765: single frame sent, missing flow control reported | bus without an ISO15765 module, so nothing received |
| SW-CAN, FT-CAN, J1850VPW, J1850PWM, GM UART | channel opens, no traffic |
| SW-CAN high voltage and speed change, functional addressing, segmented ISO15765 | fake MDI only (`make test`) |
| Programming voltage | fake MDI only |

The real MDI had firmware 2.5.33.78. `test_bench.py` has the read-only Trionic 7
checks.

A queued CAN write takes 1.5 ms, a confirmed one 2.1 ms. The USB link loses about
one packet in 700 and TCP sends it again. The driver has that done after 10 ms,
which needs Linux 6.15; older kernels take 200 ms.

`READ_PROG_VOLTAGE` with no programming voltage switched on is refused by the
real MDI (PDU error 0x50) and returns `ERR_NOT_SUPPORTED`.

MDI 2 is a different device and is not covered.

## Network setup

The MDI is always 192.168.171.2 and does not hand out addresses, so the PC side
needs a fixed one. With NetworkManager, once:

```sh
sudo nmcli connection add type ethernet con-name gm-mdi ifname '*' \
    match.driver cdc_subset connection.autoconnect-priority 10 \
    ipv4.method manual ipv4.addresses 192.168.171.30/24 ipv4.never-default yes \
    ipv6.method disabled
```

It matches on the driver, so it works in every USB port. Check with
`ping 192.168.171.2`.

## Build and install

```sh
make            # libj2534_mdi.so
make test       # against a fake MDI, no hardware needed
make install    # ~/.passthru/libj2534_mdi.so and ~/.passthru/mdi.json
```

## Use

Applications that scan `~/.passthru/*.json` find it by themselves. The exports
are cdecl with a 32-bit `unsigned long`, like the other Linux J2534 drivers.

- `PassThruOpen` takes an IPv4 address as `pName`. Without one it uses
  `$MDI_ADDR`, else 192.168.171.2.
- `MDI_DEBUG=1` logs refused parameters and bus errors to stderr.

| Protocol | Pins |
|---|---|
| `CAN`, `ISO15765` | 6 and 14 |
| `CAN_PS`, `ISO15765_PS`, `FT_CAN_PS`, `FT_ISO15765_PS` | set `J1962_PINS` |
| `SW_CAN_PS`, `SW_ISO15765_PS` | set `J1962_PINS` = `0x0100` |
| `ISO9141`, `ISO14230` and `_PS` | 7 and 15, or `J1962_PINS`; `ISO9141_K_LINE_ONLY` drops the L line |
| `J1850VPW` and `_PS` | 2, or `J1962_PINS` |
| `J1850PWM` and `_PS` | 2 and 10, or `J1962_PINS` |
| `GM_UART_PS` | set `J1962_PINS` |

Not implemented: SCI, J1708, UART echo byte (KW71 / KW81 / KW82), CAN FD and
the MDI's own Ethernet and WiFi connections.

A write to a K-line channel before `FAST_INIT` or `FIVE_BAUD_INIT` starts
communication without an init.
