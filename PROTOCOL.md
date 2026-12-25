# What the GM MDI speaks

Sources: the data comes from the vendor's J2534 and D-PDU DLLs (decompiled) and
from the MDI itself. Items marked (seen) have been exchanged with a real unit,
firmware 2.5.33.78. The rest is read from the DLLs.

USB `0525:a4a2` is the Linux USB network gadget; the kernel binds `cdc_subset`.
The MDI is 192.168.171.2. (seen)

All records are little endian: `u32 length` (header included), `u32 opcode`,
body. The reply is opcode + 1 and starts with an `i32` status, 0 = ok. A blob is
`u32 length` + bytes.

## Management, TCP 9000 and 9002

Works in clear text (seen). The vendor's software encrypts it and sets 0x8000 in
the opcode; that is not needed.

- 9000 `0x82E` `u32 1`: list of applications, answered with `0x842` (seen).
- The diagnostic server has to be started after power up (seen):
  9002 `0x834` registers an owner and returns a handle, 9000 `0x830` with
  `APP_NAME=PDU`, `COMMAND=START` and that handle starts it, 9002 `0x836`
  releases the handle. TCP 10123 accepts connections shortly after.

## Diagnostics, TCP 10123

A D-PDU API (ISO 22900-2) with its calls put into records. The numbers for
primitives, items, statuses and ComParam classes are the ones from that
standard.

| Request | Body |
|---|---|
| `0x884` register (seen) | `u32 1, u32 session (0 = new), u32 timeout ms`; the last u32 of the reply is the session |
| `0x886` release (seen) | `u32 1, u32 session` |
| `0x888` heartbeat (seen) | empty, about once a second |
| `0x44F` create link (seen) | `link, u8 1, bus, protocol, npins, npins × (pin, type), 0xFFFFFFFE, u8 1, blob flags` |
| `0x451` destroy, `0x45F` connect, `0x461` disconnect (seen) | `link` |
| `0x459` set ComParam (seen) | `link, type, 0x1200, u8 1, 0x1200, id, type, class, u8 1, value` |
| `0x45D` response table (seen) | `link, 0x1700, 0x1700, n, n × (id, nparams, params)` |
| `0x463` start primitive (seen) | `link, token, type, blob data, u8 1, time ms, send cycles, receive cycles, temporary params, blob flags, n, expected responses` |
| `0x465` cancel (seen) | `link, token` |
| `0x467` ioctl (seen for the battery voltage) | `link or 0xFFFFFFFF, command, u8 present, item` |

Fields without a type are u32. The host picks the link and token numbers.

A second connection registers with the session of the first and gets the events:
`0x863` (several items for one link), `0x5E1` result or status, `0x5E3` info,
`0x5DF` error. (seen)

A link receives nothing until its response table has an entry. Received messages
belong to an endless primitive: send cycles 0, receive cycles -1.

## KW71, KW81, KW82

Bus type 8 (KW_UART), protocols 23, 24 and 25. (all seen, against fake modules)

- They have no CP_InitializationSettings: STARTCOMM always does a 5 baud init. Its
  first result is the two keywords. On KW81 and KW82 CP_Baudrate then reads the
  measured rate, on KW71 it keeps its default.
- STARTCOMM or a new send ends the running receive primitive. Start a receive after
  the init, and let each send go on receiving (send cycles 1, receive cycles -1).
- KW71: STARTCOMM goes on after the keywords. It delivers the ID blocks under its own
  token, acknowledges them itself and holds every send back until the module has no
  more. Cancel it as soon as the keywords are there to do that from the host.
- KW71: a send needs the whole block with its end byte `03`, else event error 0x101
  with 0x5F. With CP_P4Min at 0 the end byte of a received block is lost and nothing
  is sent any more. 500 us is fine.
- CP_P3Min also applies to the module: bytes that come sooner after the MDI's own are
  ignored.
- A second STARTCOMM on a link often fails with event error 0x101, also after
  STOPCOMM or a reconnect. The driver builds a new link for every further init.
- `0x457` get ComParam: `link, id`. Reply: `status, u8 1`, then what `0x459` takes
  after the link. A parameter the protocol lacks gives 0x63.
- After cancelling two KW82 sends that waited for a silent module the PDU server was
  gone, and only a power cycle brought it back. (once, cause not known) Without the
  cancel such sends end with event error 0x103 and the server stays up.
