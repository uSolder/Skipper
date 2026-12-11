# Skipper bus protocol

This is the protocol SkipperBusCore speaks. If your module firmware
follows it, a Skipper can manage it.


## Physical layer

The bus is CAN FD only: ISO frames with bit rate switching, 500 kbit/s
arbitration at an 87.5 % sample point and 5 Mbit/s data at 75 %.
Transmitter delay compensation is on. Put a 120 ohm terminator at each end.

Frames are padded with zeros up to the next CAN FD size (12, 16, 20, 24, 32,
48 or 64 bytes), so take the length from the message itself, not from the
DLC.

## CAN IDs

The protocol only uses 11-bit IDs.

| ID | Use |
|---|---|
| 000h | NMT |
| 080h | SYNC, from the manager |
| 081h-0FFh | EMCY, 080h + node ID |
| 100h | TIME (not yet) |
| 181h-1FFh, 281h..., 381h..., 481h... | TPDO 1-4, + node ID |
| 481h | Bus time, from the manager (its TPDO 4) |
| 201h-27Fh, 301h..., 401h..., 501h... | RPDO 1-4, + node ID |
| 581h-5FFh | USDO reply, 580h + server node ID |
| 601h-67Fh | USDO request, 600h + client node ID |
| 680h-6DFh | Free for raw CAN |
| 701h-77Fh | Heartbeat and boot-up, 700h + node ID |
| 7E4h | LSS reply |
| 7E5h | LSS request |

All 29-bit IDs are free for raw CAN too.

## Node IDs

Node ID 1 is the manager, which is a Skipper running SkipperBus. Modules
get 2 to 127. SkipperBus hands out 2, 3, 4 and so on in the order the
modules are declared in the sketch.

FFh means unconfigured. An unconfigured node only answers LSS. It sends no
heartbeat and ignores NMT and PDOs.

A node keeps its node ID in flash (LSS store) and uses it again after a
power cycle.

## NMT and heartbeat

NMT is `[command, node ID]` on 000h. Node ID 0 means every node. The
commands are 01h start, 02h stop, 80h pre-operational, 81h reset node and
82h reset communication.

After reset communication a node sends `[00h]` on 700h + node ID (boot-up).
After that it sends `[state]` on the same ID every 100 ms (1017h), where the
state is 04h stopped, 05h operational or 7Fh pre-operational. If nothing
comes from a node for 250 ms, it counts as gone.

Modules start in pre-operational and wait for NMT start. Firmware can make
a module start by itself, but that is off by default. In pre-operational
there are no PDOs. A stopped node only handles NMT, heartbeat and LSS.

If a declared module sends a boot-up message, the manager sends it NMT
start again, so a module that reboots carries on.

## PDOs

The mapping is fixed: each module type has one layout per PDO, up to 64
bytes, and it's written down in the module's documentation (and its XDD).

TPDO n is on `180h + 100h * (n - 1) + node ID` and RPDO n on
`200h + 100h * (n - 1) + node ID`. PDOs above 4 have no default ID.

A node sends its TPDOs only when operational. It sends one when its event
timer runs out (1800h+n-1 sub 5, in ms) or when the application asks. The
inhibit time (sub 3, in 100 µs) is the shortest gap allowed between two
sends of the same PDO. The transmission type (sub 2) has to be FEh or FFh
for now. Both mean event driven. The SYNC types (0 to F0h) aren't there yet.

The CAN ID of a PDO can be changed over the bus (sub 1 of 1400h+n-1 or
1800h+n-1). That's how the manager links one module's TPDO to another
module's RPDO. Setting bit 31 turns the PDO off. The mapping itself can't
be changed.

An RPDO that is shorter than its layout is thrown away and the node sends
EMCY 8210h, once. A longer one is used, since it may just be padding, but if
it's longer than the next CAN FD size the node sends EMCY 8220h.

## Bus time

The bus has one clock, the manager's. Every node keeps its own copy of it,
steered to match, so things on different modules can happen at the same
moment: LEDs blinking together, samples taken together, outputs
switched together. Between two Skippers the copies agree to within about
20 ns.

The manager sends SYNC on 080h every 100 ms (1006h), with no data. It notes
the moment the frame left its CAN controller, and straight after sends that
moment in its own time on 481h:

| Byte | |
|---|---|
| 0-3 | Bus time in µs, low 32 bits (1013h) |
| 4-5 | ns past that µs, 0-999 |
| 6-7 | Bus time in µs, bits 32-47 |

With all 48 bits every node has the same full time, so it never wraps
between boards (2^48 µs is about 9 years).

Every other node notes the moment the SYNC arrived, on its own clock. When
the time follows, it compares the two. The first time it simply takes the
manager's time. After that it changes the rate of its copy a little at each
SYNC so the difference goes to zero and stays there, which also takes care
of the two crystals running at slightly different speeds. If it ever finds
itself more than 1 ms out, it takes the manager's time again.

Both moments come from the CAN interrupt, which reads the core's cycle
counter first thing. The interrupt has the highest priority and runs from
RAM, so the gap between the frame and the reading is short and the same
every time.
What is left over is a fixed offset between the sending and the receiving
side, set once for the hardware (`SB_TIME_RX_OFFSET_NS`).

Bus time never stops. A node that hasn't heard SYNC yet counts from its
own start. If the SYNC stops (the manager unplugged), the nodes carry on at
the rate they learnt; between two Skippers that came to about 250 ns of
drift after 15 s. When the manager comes back they are pulled in again
without a jump. A manager whose time is more than 1 ms away (one that
restarted, say) is taken over straight away, and that is a jump.

For CANopen tools this is the usual SYNC, and the time is 1013h in a PDO on
481h. Bytes 4-7 are extra.

### Timers at bus times

A node can run code at a bus time, or every period from a start time.
Every board that asks for the same times runs at the same moment. A Skipper
uses TIM5 as its clock: the alarm is a compare on that timer, set from the
bus time, so it doesn't wait for the main loop. The timer interrupt sits
just below the CAN interrupt.

The alarm goes off 2 µs early (`SB_TIMER_LEAD_NS`). The interrupt then
waits on the timer count for the exact tick and calls the callback. A
callback starts about 0.3 µs after its bus time, and the delay varies by
only a few ns from one call to the next. If a CAN interrupt lands at that
moment, the callback can start up to about 0.3 µs later.

```cpp
Bus.at(5000000, flash);             // once, at bus time 5 s
Bus.every(1000, 5145134, sample);   // every 1 ms, the first at 5145134 µs
Bus.every(500000, 0, blink);        // every half second, on whole half seconds

void blink(uint64_t time) {         // time: the bus time it was set for, µs
  digitalWrite(LED_BUILTIN, (time / 500000) % 2);
}
```

A start time already past is fine: the timer starts on the next time in
step with it. If bus time jumps (a new manager), timers stay in step with
the new bus time.

## Object dictionary

| Index | Sub | Type | Access | |
|---|---|---|---|---|
| 1000h | 0 | u32 | ro | Device type |
| 1001h | 0 | u8 | ro | Error register (bit 0: generic error) |
| 1010h | 1 | u32 | rw | Write `65766173h` ("save") to store the communication settings |
| 1005h | 0 | u32 | rw | SYNC CAN ID, 80h. Bit 30 set: this node sends SYNC and bus time |
| 1006h | 0 | u32 | rw | SYNC period, µs (whole ms; 0 = none). 100000 |
| 1011h | 1 | u32 | rw | Write `64616F6Ch` ("load") to go back to the defaults at the next reset |
| 1013h | 0 | u32 | ro | Bus time, µs |
| 1017h | 0 | u16 | rw | Heartbeat period, ms |
| 1018h | 1-4 | u32 | ro | Vendor ID, product code, revision, serial number |
| 1400h-140Fh | 0 | u8 | ro | 2 |
| 1400h-140Fh | 1 | u32 | rw | RPDO CAN ID |
| 1400h-140Fh | 2 | u8 | rw | RPDO transmission type (FEh) |
| 1800h-180Fh | 0 | u8 | ro | 6 |
| 1800h-180Fh | 1 | u32 | rw | TPDO CAN ID |
| 1800h-180Fh | 2 | u8 | rw | TPDO transmission type (FEh) |
| 1800h-180Fh | 3 | u16 | rw | TPDO inhibit time, 100 µs |
| 1800h-180Fh | 5 | u16 | rw | TPDO event timer, ms |
| 1800h-180Fh | 6 | u8 | rw | SYNC start value, 0-240 (stored, not used yet) |
| 2000h-5FFFh | | | | The module's own objects |

The vendor ID in 1018h is `55534F4Ch` for now. It's a placeholder, and
third-party modules use their own. The product code is one per module type,
and the Skipper board itself is 1. The serial number is the board ID printed
on the module. A Skipper doesn't have one printed, so it uses a 32-bit
FNV-1a hash of the chip's 96-bit unique ID.

Board IDs must be unique on a bus.

## USDO

USDO reads and writes objects of any length. The client sends requests on
600h + its own node ID. The server replies, and sends its aborts, on 580h +
its own node ID. So the CAN ID always says who sent the frame, and byte 0
says who it's for. Numbers are little-endian.

Every USDO frame starts with the same three bytes:

| Byte | |
|---|---|
| 0 | Destination node ID |
| 1 | Command |
| 2 | Session ID. The client picks it (1-255) and the server echoes it |

Up to 56 bytes fit in a single frame each way:

| Command | Bytes 3 and up | Length |
|---|---|---|
| 11h read | 3 sub-index, 4-5 index | 6 |
| 31h read reply | 3 sub-index, 4-5 index, 6 data type, 7 size, 8- data | 8 + size |
| 01h write | 3 sub-index, 4-5 index, 6 data type, 7 size, 8- data | 8 + size |
| 21h write reply | 3 sub-index, 4-5 index | 6 |

Anything longer goes in segments of 60 bytes:

| Command | Bytes 3 and up | Length |
|---|---|---|
| 11h read | same as above | 6 |
| 32h read reply | 3 sub-index, 4-5 index, 6 data type, 7 0, 8-11 total size | 12 |
| 13h next segment please | 3 counter | 4 |
| 33h segment | 3 counter, 4-63 data | 64 |
| 34h last segment | 3 n, then the last n bytes (0-60) | 4 + n |
| 02h write | 3 sub-index, 4-5 index, 6 data type, 7 0, 8-11 total size | 12 |
| 22h write reply | 3 sub-index, 4-5 index | 6 |
| 03h segment | 3 counter, 4-63 data | 64 |
| 23h segment reply | 3 counter | 4 |
| 04h last segment | 3 n, then the last n bytes (1-60) | 4 + n |
| 24h done | | 3 |

The counter goes up by one for each segment. SkipperBusCore starts it at 0,
but a server accepts whatever number the first segment has and counts on
from there.

The data type byte is the object's type code: 01h bool, 02h-04h and 15h
signed 8/16/32/64-bit, 05h-07h and 1Bh unsigned, 08h float, 11h double,
09h text, 0Ah bytes, 0Fh domain. A writer that doesn't know the type sends
0. Servers don't check the type on a write, only the size.

Either side can stop a transfer with an abort: 7Fh, then 3 sub-index, 4-5
index, 6 abort code, 7 bytes in all. A client sends its abort on 600h + its
node ID.

| Abort code | |
|---|---|
| 10h | General error |
| 11h | Protocol error (a reply that wasn't expected) |
| 12h | Timeout |
| 13h | Unknown command |
| 14h | Wrong segment counter |
| 15h | Wrong data size |
| 16h | Out of memory |
| 1Eh | Frame too short |
| 21h | Unknown session |
| 31h | Write only |
| 32h | Read only |
| 33h | No such object |
| 34h | No such sub-index |
| 36h | Wrong length |
| 37h | Too long |
| 38h | Too short |
| 40h | Bad value |
| 60h | Can't store |
| 62h | Not possible in this state |
| 70h | Busy |

The client waits 100 ms for each reply. A server drops a segmented transfer
that has had nothing for 1 s. Each client and each server does one transfer
at a time.

Bulk transfers (06h-08h) and routed requests (81h-FFh) get abort 13h.
Requests sent to broadcast or group addresses are ignored.

Firmware updates don't go over the bus.

## EMCY

A node sends a 20-byte EMCY on 080h + node ID when an error happens. Once
all its errors are gone it sends error code 0000h with error register 0.

| Byte | |
|---|---|
| 0 | Logical device (0) |
| 1 | 0 |
| 2-3 | Which document defines the error code: 1301 (515h) |
| 4-5 | Error code |
| 6 | Error register (1001h) |
| 7-11 | Device specific. SkipperBusCore puts 32 bits of extra information in 7-10 |
| 12 | Status (0) |
| 13 | 0 |
| 14-17 | Time of day, ms after midnight (bits 0-27) |
| 18-19 | Days since 1 January 1984 |

Bytes 4 to 11 are laid out like a classic 8-byte EMCY. There is no TIME
message on the bus yet, so for now the time is just how long the node has
been running.

SkipperBusCore sends these codes by itself:

| Code | |
|---|---|
| 0000h | No errors left |
| 8110h | Received frames were lost |
| 8150h | Another node sends heartbeats with this node's ID |
| 8160h | Another node uses this node's ID for USDO |
| 8210h | RPDO too short, not used |
| 8220h | RPDO longer than expected |

For application errors, use 1000h generic, 2000h current, 3000h voltage,
4000h temperature, 5000h device hardware, 6000h software, 8000h monitoring
or FF00h device specific.

Some codes are reserved for later: 8120h error passive, 8130h heartbeat
lost, 8140h recovered from bus-off, 8250h RPDO timeout, and 8F01h-8F7Fh
heartbeat lost from node 1-127.

## LSS

LSS messages are 8 bytes in a CAN FD frame, with the command in byte 0.
Requests go on 7E5h and replies on 7E4h. A node's LSS address is its
128-bit identity from 1018h.

These commands are supported:

* 04h switch state global
* 40h-43h switch state selective (reply 44h)
* 11h configure node ID (FFh allowed)
* 13h configure bit timing, which is always refused because the bit rates
  are fixed
* 17h store configuration
* 5Ah-5Dh inquire identity, 5Eh inquire node ID
* 51h fastscan (reply 4Fh)

Only unconfigured nodes in waiting state answer fastscan.

One thing differs from plain LSS. When a node leaves configuration state
with a different node ID from the one it's using, it switches to the new
one straight away (reset communication). An unconfigured node that gets an
ID starts up at once, and a configured node that's set to FFh goes quiet.

## What the manager does at start-up

1. Sends NMT reset communication to all and waits 300 ms for boot-up
   messages.
2. Reads 1018h:4 at each declared node ID (2, 3, ...). If the board ID is
   the right one, that module is done.
3. Reads the identity of every other node that has an ID, selects it over
   LSS and sets its node ID to FFh. If its board ID isn't declared at all,
   it stores FFh too, so the node stays unconfigured.
4. If a declared module is still missing, runs fastscan until no
   unconfigured node answers, then gives each declared module its node ID
   and stores it.
5. Sends NMT start to each declared module.

If every module already has the right ID this takes about 0.3 s. Each
module that has to be found with fastscan adds about 0.6 s.

If some node is using node ID 1, it clashes with the manager. The manager
then sets every LSS node to FFh and starts the assignment again.
