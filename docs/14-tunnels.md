# 14 - Tunnels

A tunnel is a **reliable, ordered byte stream between two members of one ring**.
Bytes written at one end are read at the other exactly once and in order, across
lost and damaged frames, or the tunnel says it has `Failed`.

Everything else on BeeBus is a value or a request: a topic, a register, an
answer. A tunnel is the one thing that is a stream, and it exists for one job
above all: a **gateway relaying an engineering tool's session** to a controller
that is only on the RS485 segment. The tool's protocol has its own framing,
checks and sequence numbers; BeeBus carries its bytes and does not look inside
them. See [11 - Gateways](11-gateways.md#relaying-a-session-through-a-tunnel).

## Using one

```cpp
// The controller: accept sessions (purpose 1) from whoever opens one.
int session = -1;
plc.onTunnelOpen([&](int handle, uint8_t fromNode, uint8_t purpose) {
    if (purpose != 1 || session >= 0) return false;   // refuse anything else
    session = handle;
    return true;
});

// The gateway: open a tunnel, then write and read as the session runs.
int h = gateway.tunnelOpen(PLC_NODE, 1);   // >= 0, or BEEBUS_TUNNEL_ERR_*

void loop() {
    gateway.loop();
    switch (gateway.tunnelState(h)) {
        case BeeBusTunnelState::Open: {
            sent += gateway.tunnelWrite(h, request + sent, requestLength - sent);
            uint8_t reply[512];
            size_t n = gateway.tunnelRead(h, reply, sizeof(reply));
            if (n) handleReply(reply, n);
            break;
        }
        case BeeBusTunnelState::Refused:
        case BeeBusTunnelState::Failed:
        case BeeBusTunnelState::Closed:
            gateway.tunnelRelease(h);   // or tunnelClose(h): frees an ended tunnel
            h = -1;
            break;
        default:
            break;   // Opening or Closing
    }
}
```

Nothing blocks. `tunnelWrite()` takes as much as the send buffer has room for and
says how much; `tunnelRead()` takes what has arrived. `tunnelWritable()` and
`tunnelReadable()` say how much there is room for, and how much is waiting.
Data written while the tunnel is still `Opening` is held and goes once it opens.

The open handler runs inside `loop()`, and the handle it is given is already
usable: it may write a greeting before it returns. Without a handler, every
OPEN is refused.

### States

```
              tunnelOpen()                  OPEN_OK
   Free ──────────────────► Opening ─────────────────► Open
                              │  REFUSE                  │ tunnelClose()
                              ▼                          ▼
                           Refused                    Closing ──► Closed
                                                         (everything written delivered)

   any live state ──► Failed   (peer left the ring or restarted, peer reset it,
                                retries ran out, or this node left the ring)
   the other end's CLOSE ──► Closed
```

| State | |
| --- | --- |
| `Free` | Not a tunnel: never opened, or released. What an unknown or stale handle reports. |
| `Opening` | OPEN sent, waiting for the other end. |
| `Open` | Both ways. |
| `Closing` | `tunnelClose()` was called: what was written is being delivered, then CLOSE. |
| `Closed` | Ended in order by either end. Everything this end wrote was delivered. |
| `Refused` | The other end said no; `tunnelRefuseReason()` says why: its handler (`BEEBUS_TUN_REFUSED_BY_PEER`), no handler (`_NO_HANDLER`), or every channel in use (`_NO_CHANNEL`). |
| `Failed` | The other end left the ring, restarted or reset the tunnel, or stopped acknowledging. |

A **close is a full close**, as both directions end together: when one end
closes, whatever the other had not yet sent is discarded, and what it had
already received stays to be read. A session protocol that needs the last word
from both sides says so in its own bytes before either closes.

### Handles

A handle stays the application's until it is let go. After `Closed`, `Refused`
or `Failed`, the state and anything left to read are still there, so an
application polling the state never misses the end. Then:

- `tunnelClose(h)` on an ended tunnel frees it;
- `tunnelRelease(h)` frees it at any time; a tunnel still running is reset
  (the other end sees `Failed`, unsent data is dropped).

A freed slot is reused by a later open under a **new handle** (the handle
carries a generation count beside the slot number), so a handle kept by mistake
after its release reports `Free` and finds nothing, rather than reaching
somebody else's tunnel.

## On the wire

A tunnel section is an ordinary section ([04](04-frame-format.md#sections)) with
`PDU TYPE` 2, `DEST` the other end, and this after `DEST`:

```
CHAN u8 │ KIND u8 │ SEQ u16 │ ACK u16 │ WIN u16 │ DATA ...
```

| Field | |
| --- | --- |
| `CHAN` | The channel number, chosen by the end that opened the tunnel. |
| `KIND` | Low three bits: the kind (below). `0x80` `OPENER`: the sender is the end that opened it. `0x40` `ACKREQ`: answer with an acknowledgement even though this section carries no data. `0x38` reserved, sent as zero. |
| `SEQ` | Sequence number of the first byte of `DATA`, or of the `OPEN`, `OPEN_OK` or `CLOSE` the section is. Counts bytes, big-endian, wrapping at 2^16. |
| `ACK` | The next sequence number the sender expects from the other end: everything before it has arrived. Not meaningful on `OPEN`. |
| `WIN` | How many bytes past `ACK` the sender can still take: the free space in its receive buffer. The other end never sends beyond `ACK + WIN`. |
| `DATA` | Up to 502 bytes (`BEEBUS_TUNNEL_SEGMENT_MAX`: the section's 511 less `DEST` and the 8-byte header). |

A tunnel is named by **(the other node, `CHAN`, who opened it)**. The `OPENER`
bit is what lets both ends number their channels independently: node 1's
channel 0 to node 2 and node 2's channel 0 to node 1 are different tunnels.

| Kind | | `DATA` |
| --- | --- | --- |
| `0` `DATA` | Bytes, or none: an acknowledgement alone (with `ACKREQ`, a question to a shut window) | the bytes |
| `1` `OPEN` | Opens a tunnel; `SEQ` is the opener's initial sequence number | 3 bytes: the purpose, then the opener's session (u16) |
| `2` `OPEN_OK` | Accepts it; `SEQ` is the acceptor's initial number, `ACK` acknowledges the OPEN | 2 bytes: the acceptor's session (u16) |
| `3` `REFUSE` | Refuses it; `ACK` names the OPEN refused | 1 byte: why (`BEEBUS_TUN_REFUSED_*`) |
| `4` `CLOSE` | Everything before `SEQ` was the last of it | none |
| `5` `RESET` | No such tunnel here, or it was abandoned | none |

`OPEN`, `OPEN_OK` and `CLOSE` each take one sequence number, as SYN and FIN do
in TCP, so they are acknowledged and sent again by exactly the rules data is.
Initial sequence numbers are drawn at random, so a section left over from an
earlier tunnel on the same channel cannot be taken for one of the new tunnel's.

The session in `OPEN` and `OPEN_OK` is the one every node announces when it
starts (`SESSION`, [05](05-topic-pdu.md)): which instance of the node the tunnel is with. A
node that receives a new one from a peer treats the peer as restarted on the
spot, before the tunnel is set up: what it held of the old instance goes,
tunnels included. A gateway opens a tunnel to a node the moment it is back in
the ring, and the node's own announcement of its new session can arrive a turn
or two after the `OPEN_OK`; learnt only from that, the restart would end the
new tunnel with the old ones. For the same reason a restart spares our own
`OPEN`s the peer had not yet answered: the new instance answers them.

A section for a tunnel the receiver does not know is answered with `RESET`,
which ends the sender's retrying at once. A `RESET` or `REFUSE` is never
answered, or two nodes that had both forgotten a tunnel would argue for ever.

### Worked example: an OPEN, then two full segments

Node 1 opens a tunnel to node 2 on its channel 0, for purpose 1, with an initial
sequence number of `0x3A10` and 4096 bytes of receive buffer:

```
7E 01 02 08            FLAG, SRC 1, NEXT 2, FLAGS HAS_SECTIONS
04 0C                  section: PDU TYPE 2, LENGTH 12
02                     DEST 2
00 81                  CHAN 0, KIND OPEN | OPENER
3A 10 00 00 10 00      SEQ 0x3A10, ACK 0, WIN 4096
01                     purpose 1
5E 21                  node 1's session, 0x5E21
CC CC 7E               CRC, FLAG
```

Once node 2's `OPEN_OK` is back (say with `SEQ` `0x9C02`, so node 1 expects
`0x9C03` next), a turn of node 1's with plenty to send carries two full segments
in one frame:

```
7E 01 02 08
05 FF 02  00 80  3A 11  9C 03  10 00  [502 bytes]     SEQ 0x3A11 .. 0x3C06
05 FF 02  00 80  3C 07  9C 03  10 00  [502 bytes]     SEQ 0x3C07 .. 0x3DFC
CC CC 7E
```

That is 1 + 3 + 2 × 513 + 2 = 1032 bytes before escaping, and since a frame is
at most 1024 the second segment is in fact a little shorter: the builder takes
what fits, on the wire as well once escaped, where `maxFrameBytes` is lower
(200 on a link that loses longer writes).

## How segments are sent

**Where they go.** Tunnel segments go into a frame after the node's operations
and the answers it owes, into whatever room is left, so a stream never delays
a request or an answer. Several tunnels share that room in turn, the turn
starting one channel further along each frame, so one busy tunnel cannot keep
the others out. A segment is at most 502 bytes, and a scrap at the end of a
frame (under 32 bytes, when more is waiting) is left for the next frame, which
will carry it whole. A node with nothing but tunnel work still sends a data
frame, not a bare token: [`haveWork`](09-operations.md) counts tunnel data and
acknowledgements owed.

**Acknowledgements** are cumulative and ride on every tunnel section. An end
with only an acknowledgement to give sends a section with no data (11 bytes).
A reader that frees buffer space says so once the room is worth a segment (a
quarter of the buffer, up to 502 bytes), not for every byte read.

**Flow control.** An end never sends past `ACK + WIN`, so a reader that does
not read stalls the writer and nothing is lost: the writer's buffer fills and
`tunnelWrite()` takes nothing. When the window is shut, the writer asks
(`ACKREQ`, an empty `DATA`) every `rotationsTunnelResend` of its own turns, so a
lost window update cannot leave both ends waiting for ever. It does not count
those questions as retries: a reader that is slow is not a reader that is gone.

**In flight.** At most `tunnelWindow` segments (default 4) are sent and not yet
acknowledged. On a ring of two that is two frames' worth, which is what keeps
the line full; on a bigger ring the acknowledgement comes round within a
rotation anyway.

## Timing and failure

Timeouts are counted the way the rest of BeeBus counts them: in rotations, here
the sender's own turns ([03](03-how-the-ring-works.md#measured-timing)).

- **Resend.** What is still unacknowledged after `rotationsTunnelResend` (2) of
  this node's own fresh turns is sent again from the oldest unacknowledged byte
  (go-back-N). One turn is the round trip, since the other end's turn comes
  before ours does; two allow the acknowledgement itself a loss.
- **Give up.** After `tunnelRetries` (8) resends in a row with nothing
  acknowledged between them, the tunnel is `Failed`: about 18 of the sender's
  turns of silence. If all that was missing was the acknowledgement of our own
  `CLOSE` (every byte had been delivered), it is `Closed` instead.
- **The peer leaves.** A peer that leaves the ring, is removed from it, or
  restarts (a new session, from its announcement or its `OPEN`/`OPEN_OK`)
  fails its tunnels at once, on every node that hears it: nothing more it is
  sent will be acknowledged. Our own `OPEN`s it had not answered are the
  exception on a restart, since the new instance answers them. A peer that goes silent is
  removed by the ring's own membership rules, which on a wired ring at 115200
  baud takes about half a second (a few rotations); the retries above are the
  backstop.
- **This node leaves.** `disconnect()`, a rejoin or a standing-down fails every
  tunnel this node has: a tunnel is a conversation with a ring it is leaving.
- **Duplicates.** A segment that arrives twice, or ahead of a gap, is not
  delivered twice or out of order: the receiver takes only the byte it expects
  next, and acknowledges what it has. Data is delivered exactly once, in order.

A node standing back for somebody else's [bulk transfer](#bulk-mode) sends its
tunnels' acknowledgements and nothing else, and counts none of its turns
towards a resend: it is holding its data back, not losing it.

The failure rule leans on the ring rather than on a timer of its own, on
purpose. The ring already knows, within a few rotations, whether a node is
there; a tunnel second-guessing that with its own clock would only disagree
with it.

## Configuration

| `BeeBusConfig` | Default | |
| --- | --- | --- |
| `tunnelChannels` | 4 on a host, 2 on a board | Tunnels open at once, 1..32; `BEEBUS_TUNNEL_NONE` (255) for none |
| `tunnelBufferBytes` | 4096 on a host, 2048 on a board | Each direction, each channel; 64..16384 |
| `tunnelWindow` | 4 | Segments in flight, 1..16 |
| `rotationsTunnelResend` | 2 | Own turns before resending |
| `tunnelRetries` | 8 | Resends without progress before `Failed` |

Every buffer is taken once, at `begin()`: `tunnelChannels × tunnelBufferBytes ×
2` bytes, 8 KB on a board by default, and no allocation after that however
often tunnels are opened. A buffer is held to 16 KB so a stream's window stays
inside half the 16-bit sequence space. See
[10 - Configuration](10-configuration.md#tunnels).

## Bulk mode

A gateway moving a program to a controller wants the ring to itself for the few
seconds it takes. `setBulk(peer)` asks for that: every frame it sends carries
`BULK` and the peer's ID, and every other member stands back (sends only
answers, acknowledgements and urgent topics, starts no new operations, solicits
nobody) until it has not heard it for two rotations. It holds for 16 of the
holder's own turns unless asked for more (at most 64); renew it while the
transfer runs. A gateway that dies holds the ring for two rotations and no
longer. See
[03 - How the ring works](03-how-the-ring-works.md#bulk-mode).

```cpp
gateway.setBulk(PLC_NODE);   // before a download; renew while it runs
...
gateway.clearBulk();                // when it is done
```

## What it achieves

Measured on the simulated bus the tests use (`tests/test_bulk.cpp`,
`tunnel_throughput`, and `tests/test_tunnel.cpp`), at 115200 baud, 8N1, with
1024-byte frames and the default configuration:

| | One way, 64 KB |
| --- | --- |
| 2 nodes, bulk off | about 10.6 KB/s, the line 97% busy |
| 2 nodes, bulk on | about 10.8 KB/s |
| 10 nodes (8 idle), bulk off | about 10.0 KB/s |
| 10 nodes (8 idle), bulk on | about 10.1 KB/s |
| 4 nodes, both ways at once, 5% of frames damaged at every receiver, topic and Modbus traffic alongside | about 4.5 KB/s each way |

The line carries 11.5 KB/s at 115200 baud, so a tunnel gets about nine tenths
of it on an otherwise idle ring. A frame carries two segments; the other
direction's acknowledgements ride on the far end's frames, which are small.
Bulk mode changes little on an idle ring; it is what keeps a transfer's share
when the others have something to say.

## Limits

- One frame per turn. A node does not send several frames in a row, so a
  tunnel's share of the line is its node's share of the turns.
- A tunnel connects two members of **one ring**. A gateway relays between rings
  (or between a ring and a TCP or MQTT session) in its application, reading one
  side and writing the other.
- No encryption or authentication, like the rest of BeeBus. The `purpose` byte
  is a label, not a credential: refuse in the open handler what you do not
  expect.
