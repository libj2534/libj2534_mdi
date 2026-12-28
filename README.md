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
| KW71, KW81, KW82: init, blocks both ways, repeated init | fake modules on a MongoosePro's K-line, not a car |
| KW82 over ISO9141 without checksum | the same fake module |
| SW-CAN, FT-CAN, J1850VPW, J1850PWM, GM UART | channel opens, no traffic |
| SW-CAN high voltage and speed change, functional addressing, segmented ISO15765 | fake MDI only (`make test`) |
| SCI, J1708, J1939, UART_ECHO_BYTE, HONDA_DIAGH, KW1281, KW309, DS2, SDL, Fiat, Subaru | fake MDI only, never opened on a real one |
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
| `KW71_PS` 0x10001 | `J1962_PINS` = `0x0300` or `0x0700`, the MDI has no others |
| `KW81_PS` 0x10003, `KW82_PS` 0x10004 | `J1962_PINS` = K pin << 8: 3, 6, 7, 8, 9, 12, 13 or 15 |
| `SCI_A_ENGINE`, `SCI_A_TRANS`, `SCI_B_ENGINE`, `SCI_B_TRANS` | 6/7, 14/7, 12/7, 9/15 (transmit/receive); the MDI does not list 14/7 |
| `J2610_PS` | `J1962_PINS` = `0x0607`, `0x0C07` or `0x090F` |
| `J1708_PS` | `J1962_PINS` = `0x070F` or `0x020A` |
| `J1939_PS` | `J1962_PINS` = `0x060E`, `0x030B` or another CAN pair |
| `UART_ECHO_BYTE_PS` | as `KW71_PS` |
| `HONDA_DIAGH_PS` | `J1962_PINS` = `0x0E00`, `0x0100` or `0x0700` |
| `KW1281_PS` 0x10005 | `J1962_PINS` = `0x0700` or `0x070F` |
| `KW309_PS` 0x10006 | `J1962_PINS` = `0x030F` |
| `DS2_PS` 0x10007 | `J1962_PINS` = `0x0700` or `0x0800` |
| `SDL_PS` 0x10008 | `J1962_PINS` = `0x0900` or `0x0700` |
| `FIAT_PS` 0x10009 | `J1962_PINS` = `0x0300`, `0x0700`, `0x070F` or `0x030D` |
| `SUBARU_PS` 0x1000A | `J1962_PINS` = `0x0D0C` |

Not implemented: CAN FD and the MDI's own Ethernet and WiFi connections. The MDI
has no CCD.

`KW71_PS`, `KW81_PS` and `KW82_PS` are not J2534 protocols, the ids are this
driver's own (0x10001 is the same as in openCDP). Connect, set `J1962_PINS`, a
pass filter and `FIVE_BAUD_INIT`; the baud rate comes from the module's sync byte
and on KW81 and KW82 `DATA_RATE` reads it back afterwards. A message is one whole block with its
length byte and, on KW81 and KW82, its checksum: nothing is added or removed. On
KW71 the MDI acknowledges the bytes, block counters and ACK blocks are the
caller's. A write returns when the MDI has taken the block, not when it is sent.
`P4_MAX` is accepted on KW71 but does nothing, and a `P4_MIN` of 0 becomes 0.5 ms.

The other 0x1000x ids are this driver's own too:

- `KW1281_PS` works like `KW71_PS`, `KW309_PS` like `KW82_PS`.
- `DS2_PS`, `SDL_PS` and `SUBARU_PS` need no init and pass whole messages through,
  checksum included. On DS2 the MDI only lets the address of the last write answer.
- `FIAT_PS` is `ISO9141_PS` with the MDI's Fiat protocol number.

`UART_ECHO_BYTE_PS` runs on the MDI's KW71 engine, so a message has to be a block
with a length byte and `03` at the end. `UEB_T5_MAX` and `UEB_T6_MAX` do nothing.

`J1708_PS` takes the message priority 1 to 8 from TxFlags bits 16 to 19, 8 if they
are 0. The checksum is added and removed unless the channel has the no checksum
flag. The MDI splits a message of more than 20 bytes, checksum included, with the
J1587 transport protocol.

`J1939_PS` messages are the CAN id, one byte of destination address and up to 1785
bytes of data. The MDI does the segmenting. More than 8 bytes can only be sent from
an address claimed with the `PROTECT_J1939_ADDR` ioctl (address and 8 byte NAME),
and it holds one address per channel. The claim opens the link again, so do it
before starting periodic messages. A claimed or lost address is reported as a
message with only that address and RxStatus 0x10000 or 0x20000. The J1939 timing
parameters have different numbers in different vendors' drivers and are not
supported.

A write to a K-line channel before `FAST_INIT` or `FIVE_BAUD_INIT` starts
communication without an init.

## License

Apache-2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE).
