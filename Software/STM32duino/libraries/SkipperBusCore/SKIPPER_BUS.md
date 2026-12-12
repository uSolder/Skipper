# Skipper bus protocol

This is the protocol SkipperBusCore speaks. If your module firmware
follows it, a Skipper can manage it.


## Physical layer

The bus is CAN FD only: ISO frames with bit rate switching, the
arbitration phase at an 87.5 % sample point and the data phase at 75 %.
Transmitter delay compensation is on for data rates of 1 Mbit/s and up.
Put a 120 ohm terminator at each end.

### Bit rates

The bus runs at one of these pairs. No node sets it, not even the
manager: every node finds it, and any node can move the whole bus to
another.

| Entry | Arbitration | Data |
|---|---|---|
| 0 (default) | 100 kbit/s | 1 Mbit/s |
| 1 | 125 kbit/s | 1 Mbit/s |
| 2 | 250 kbit/s | 1 Mbit/s |
| 3 | 250 kbit/s | 2 Mbit/s |
| 4 | 500 kbit/s | 2 Mbit/s |
| 5 | 500 kbit/s | 5 Mbit/s |
| 6 | 1 Mbit/s | 2 Mbit/s |
| 7 | 1 Mbit/s | 5 Mbit/s |

The default is slow on purpose, so a new bus works on long or rough
wiring; move it up with a rate change once the wiring is known to take
it.

At start a node listens on each entry in turn for 250 ms, beginning with
the one it used last (entry 0 if none), in restricted operation: it
acknowledges frames it receives without error and sends nothing else, not
even an error flag, so a wrong guess doesn't disturb the bus. A frame
received without error ends the search; the node stores the entry and
starts as usual (boot-up message). Heartbeats every 100 ms mean each guess
sees at least two frames on a running bus, so one round of the table
takes at most 2 s.

If a whole round brings no frame and no error, the bus is quiet rather
than at another rate, and the node starts at the entry it began with. The
round's last entry gets a random 0-499 ms more, so of boards switched on
together one starts first and the others find it. Once started, a node
that sees errors and receives nothing for 500 ms searches again.

Boards stored at different rates and switched on together could keep
missing each other. A node that lost the bus twice without hearing a frame
in between starts a quiet bus at entry 0 instead, so they meet there if
not before. In simulation two such boards met within 9 s.

**Changing the rate.** Any node can move the bus: it sends `[entry, delay
in ms (u16)]` on 6E0h, with a delay of 200 ms. Every node that hears it
switches to that entry when the delay is up, stores it, keeps its node ID
and state, and sends a heartbeat straight away. If the node that asked
hears nothing at the new rate within 1 s, nobody followed: it goes back to
the last rate it heard frames at, and stores that again. A node that
missed the request, or was off at the time, finds the new rate by
searching.

Firmware can also fix a node's rate; such a node never searches and never
follows a change.

A frame nobody acknowledges is cancelled within a millisecond, not sent
again and again as CAN otherwise would. A node that has just switched to a
slower rate waits for 11 of its own recessive bits before it takes part,
and the few bits between two tries at a faster rate are never enough: a
node left at the old rate would lock out one at the new rate, which would
never be heard. It also keeps a node alone on the bus from filling
it.

Frames are padded with zeros up to the next CAN FD size (12, 16, 20, 24, 32,
48 or 64 bytes), so take the length from the message itself, not from the
DLC.

## CAN IDs

The protocol only uses 11-bit IDs.

| ID | Use |
|---|---|
| 000h | NMT |
| 080h | SYNC, from the time producer |
| 081h-0FFh | EMCY, 080h + node ID |
| 100h | TIME (not yet) |
| 181h-1FFh, 281h..., 381h..., 481h... | TPDO 1-4, + node ID |
| 481h | Bus time, from the time producer (see Bus time) |
| 201h-27Fh, 301h..., 401h..., 501h... | RPDO 1-4, + node ID |
| 581h-5FFh | USDO reply, 580h + server node ID |
| 601h-67Fh | USDO request, 600h + client node ID |
| 680h-6DFh | Free for raw CAN |
| 6E0h | Bit rate change: entry, delay in ms (see Bit rates) |
| 701h-77Fh | Heartbeat and boot-up, 700h + node ID |
| 7E4h | LSS reply |
| 7E5h | LSS request |

All 29-bit IDs are free for raw CAN too.

## Node IDs

A node's real name is its 128-bit identity from 1018h: vendor, product
code, revision and serial number. A Skipper's serial number comes from its
chip's unique ID, and is the board ID printed on a module. The node ID is
only the node's address on the bus: 7 bits, so it fits in the 11-bit CAN
IDs. It can differ from one start to the next.

Node ID 1 is fixed for the manager. Firmware can fix any other node ID
too. Every other node claims one of 2 to 127 itself:

1. It listens for 250 ms, plus 0 to 63 ms worked out from its serial number
   and the time, so nodes that start together don't claim together. Every
   heartbeat it hears marks that node ID as taken.
2. It takes the node ID it had last time if that's free. The first time, it
   tries 2 + (serial number mod 126). If that's taken, it takes the next
   free one after it, going round from 127 to 2.
3. It stores the ID and starts (boot-up message).

While listening the node ID is FFh (unconfigured): the node sends nothing
and only takes part in LSS.

Two nodes can still end up with the same ID, if they claim at the same
moment or a node comes back with an ID that someone took while it was
away. Each hears the other's heartbeat on its own ID, since a CAN node
never receives its own frames. The node with the lower serial number keeps
the ID. The other one takes the next free ID, stores it, and
starts again with a new boot-up message. A node whose ID is fixed always
keeps it, and so does a node whose heartbeat doesn't say who it is
(plain CANopen). If two nodes with fixed IDs clash, both send EMCY 8150h.

Anyone who needs a particular module finds it by its serial number in the
heartbeats, never by a node ID kept from before.

## NMT and heartbeat

NMT is `[command, node ID]` on 000h. Node ID 0 means every node. The
commands are 01h start, 02h stop, 80h pre-operational, 81h reset node and
82h reset communication.

After reset communication a node sends a boot-up message on 700h + node ID.
After that it sends a heartbeat on the same ID every 100 ms (1017h). Both
are 6 bytes, which CAN FD sends as 8:

| Bytes | Content |
|---|---|
| 0 | State: 00h boot-up, 04h stopped, 05h operational, 7Fh pre-operational |
| 1-4 | Serial number (1018h:4) |
| 5 | Flags. Bit 0: the node ID is fixed, so the node can't move |

The rest of the identity (vendor, product code, revision) is in 1018h, for
anyone who reads it.

A plain CANopen heartbeat with only the state byte is understood too. If
nothing comes from a node for 250 ms, it counts as gone.

Modules start in pre-operational and wait for NMT start. Firmware can make
a module start by itself, but that is off by default. In pre-operational
there are no PDOs. A stopped node only handles NMT, heartbeat and LSS.

If a declared module sends a boot-up message, the manager sends it NMT
start again, so a module that reboots, or moves to another node ID, carries
on.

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

The bus has one clock, the time producer's. Every node keeps its own copy of it,
steered to match, so things on different modules can happen at the same
moment: LEDs blinking together, samples taken together, outputs
switched together. Between two Skippers the copies agree to within about
20 ns.

The producer sends SYNC on 080h every 100 ms (1006h), with no data. It notes
the moment the frame left its CAN controller, and straight after sends that
moment in its own time on 481h, 17 bytes (sent as 20):

| Byte | |
|---|---|
| 0-3 | Bus time in µs, low 32 bits (1013h) |
| 4-5 | ns past that µs, 0-999 |
| 6-7 | Bus time in µs, bits 32-47 |
| 8-15 | The producer's quality as a time source, lower is better (see below) |
| 16 | Epoch: goes up by one each time the producer sets the time |

With all 48 bits every node has the same full time, so it never wraps
between boards (2^48 µs is about 9 years).

Every other node notes the moment the SYNC arrived, on its own clock. When
the time follows, it compares the two. The first time it simply takes the
producer's time. After that it changes the rate of its copy a little at
each SYNC so the difference goes to zero and stays there, which also takes
care of the two crystals running at slightly different speeds. If it ever
finds itself more than 1 ms out, it takes the producer's time again.

Both moments come from the CAN interrupt, which reads the core's cycle
counter first thing. The interrupt has the highest priority and runs from
RAM, so the gap between the frame and the reading is short and the same
every time.
What is left over is a fixed offset between the sending and the receiving
side, set once for the hardware (`SB_TIME_RX_OFFSET_NS`).

Bus time never stops. A node that hasn't heard SYNC yet counts from its
own start. If the SYNC stops (the producer unplugged), the nodes carry on
at the rate they learnt; between two Skippers that came to about 250 ns of
drift after 15 s, and another node takes over producing (below). A
producer whose time is more than 1 ms away (one that restarted, say) is
taken over straight away, and that is a jump.

For CANopen tools this is the usual SYNC, and the time is 1013h in a PDO on
481h. Bytes 4 onwards are extra.

### Who produces

No node has to produce; any node can. Each node that may is a time
source, with a quality: a 64-bit number, lower is better, made of

| Bits | |
|---|---|
| 56-63 | Priority, set by the firmware. 255: never produces |
| 48-55 | Clock class: 0 locked to GPS, PPS or another reference, 1 was locked and runs free since, 2 TCXO or oven crystal, 3 crystal, 4 RC or not known |
| 32-47 | Accuracy of the clock, in 0.01 ppm |
| 0-31 | Serial number, so no two are equal |

The manager is a time source with priority 128, crystal, 20 ppm, unless
its firmware says otherwise. Every other Skipper board is one too, with
priority 200, so a bus with no manager still has a clock; plain firmware
built on the core is not one unless it says so. A time node with a better clock, a GPS module for
instance, would use a priority below 128.

Every node hears every time frame, and with it the quality of the node
that sent it:

* A time source listens for three SYNC periods (300 ms). If it heard no
  better producer in that time, it starts producing.
* A producer that hears a better one stops straight away, and follows it.
* A source that hears a worse one producing waits 2 s before it starts, so
  a board that starts and stops doesn't pull the time around.
* The others follow the best producer they hear. They follow a worse one
  only once the best has been quiet for three SYNC periods.

A new producer carries on the bus time it was following, so a handover
moves nothing. Two producers can overlap for a moment; nodes follow the
better one meanwhile.

The producer can set the bus time, a jump forward or back (GPS time
arriving, say). It adds one to the epoch in its time frames, so every node
takes the new time at the next SYNC, however far it moved, and tells the
firmware how far its time jumped. Timers set for bus times then run at the
new times, so firmware with timers set should check what the jump means
for them.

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
step with it. If bus time jumps (the producer sets it, or a new producer
more than 1 ms away), timers stay in step with the new bus time.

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
| 8150h | Another node sends heartbeats with this node's fixed ID |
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
* 11h configure node ID. The node starts with it at once, and keeps it if
  stored; FFh makes it claim a new one.
* 13h configure bit timing, which is always refused: nodes find the bit
  rate by listening, and change it with 6E0h (see Bit rates)
* 17h store configuration
* 5Ah-5Dh inquire identity, 5Eh inquire node ID
* 51h fastscan (reply 4Fh)

Only unconfigured nodes in waiting state answer fastscan. Since nodes claim
their own IDs, that is only while they listen before claiming.

One thing differs from plain LSS. When a node leaves configuration state
with a different node ID from the one it's using, it switches to the new
one straight away (reset communication).

## What the manager does at start-up

The manager doesn't set the bit rate or hand out node IDs. SkipperBus
finds each declared module by its board ID:

1. Finds the bit rate, like every node: a fraction of a second on a running
   bus, up to about 2.5 s on a quiet one.
2. Waits until a heartbeat with each declared board ID has been heard, or
   long enough for a module starting with the manager to claim its ID and
   send its boot-up message: 250 + 64 + 200 + 50 ms. If the bus isn't at
   the default bit rate, it waits up to 2 s more, for new modules still
   finding the rate.
3. Reads the identity (1018h) of each module found.
4. Sends NMT start to each one.

If every module is already running this is immediate. A module that turns
up later, or moves to another node ID, is noticed from its boot-up message:
SkipperBus points its PDOs at the new ID and starts it.
