# Changelog

## 0.3.0

Radio modems with a packet limit. On the wire as 0.2.x: they mix on a segment.
`BeeBusResult::TooLarge` is new.

### Changed

- **`maxFrameBytes` counts bytes on the wire**, escapes, CRC and both flags
  included, and no frame passes it: tunnel data is cut to what fits once
  escaped, and a section larger than the frames carried so far goes alone up to
  `maxFrameBytes`, no further. Before, it bounded the bytes before escaping, and
  a section larger than it went alone at any size. A modem that loses a longer
  write (Ebyte's E52 at 200 bytes) lost those frames whole, and every resend of
  them. Its least value is now 32 (`BEEBUS_FRAME_MIN_WIRE_BYTES`).
- **An operation that cannot fit even alone** is given up with
  `BeeBusResult::TooLarge`, and `onError` says so (`BufferOverflow`). An answer
  that large is dropped.

### Tests

- `tunnel_over_e52`: the E52 as measured on the bench (115200 to the modem,
  62.5 kbit/s on the air, ~150 ms a hop, a 200-byte write limit) with
  `maxFrameBytes` 200: no write over the limit, 8 KB each way at 177 B/s.
  Without the setting the same link loses 37 frames whole and the transfer
  crawls at 5 B/s.
- `operation_larger_than_link_given_up`.

## 0.2.2

Windows of several rotations. On the wire as 0.2.0 and 0.2.1; they mix on a
segment.

### Changed

- **A window of *k* rotations counts the spread once**: `k × mean + 4 × spread
  × √k` (`BeeBusEstimator::timeoutOver`), not *k* times a one-rotation timeout,
  which allowed for every rotation being at its worst at once. Over the radio
  tests a dead peer is noticed 13–18% sooner on average and the longest wait
  falls from 594 s to 418 s; a lost token is made again after 25 s instead of
  37 s.
- **Never shorter than the ring as it is now made up**: such a window is at
  least every current member's hop added up, spreads combined the same way.

### Fixed

- A clean rotation measured while the ring was small clamped every observed
  rotation of the ring it grew into, so liveness windows stayed those of a
  ring of one or two. Over a five-node mesh, members were removed while the
  ring formed. The clamp is now never below the hops of the current members.

## 0.2.1

Slow and high-latency links: radio modems, meshes, 1200 baud. On the wire as
0.2.0, so the two mix on a segment; `setBulk()` changes in the API.

### Changed

- **`setBulk(peer, turns)`** holds the ring for this node's own turns, not for
  milliseconds: `BEEBUS_AUTO` for 16 (`BEEBUS_ROTATIONS_BULK_HOLD`), at most 64.
  The hold lasts as many frames on a slow radio as on a fast wire.
  `BEEBUS_BULK_MAX_MS` is gone.
- **Frames start small and grow** (`BEEBUS_FRAME_START_BYTES`, 128): the limit
  doubles each time a pass after a full frame is taken first time by the
  successor, once what a byte costs has been measured, and halves when one is
  retried. `BeeBusConfig::maxFrameBytes` is the ceiling, for a modem that drops
  the end of a frame longer than its buffer.
- **What a byte costs is measured** from how hop times grow with frame length
  (`BeeBusRateFit`), from hops between other nodes or, in a ring of two, from
  this node's own passes. A modem whose air is slower than its serial side no
  longer has every allowance priced at the serial rate.
- **A lost token is made again sooner**: once the ring has been quiet for one
  wait for a pass plus `rotationsReclaim`, not the whole retry budget, and
  tested on every poll. It used to be possible for it to take nearly twice
  that, and on a slow radio to come after members had been dropped.

### Added

- `getTokenReclaimTimeout()`, `getCarriedByteTimeUs()`, `getFrameLimit()`.
- Tests: a tunnel over a radio (9600 serial, 1200 air, 300 ms, jitter, 5% loss),
  at 1200 on both sides, over a five-node mesh with a second between modems,
  and with nothing lost; a token lost with its holder, on a wire and on a radio.

### Fixed

- A node stood down from holding the token when it heard a `REPEAT` of an
  earlier pass, and a late `REPEAT` confirmed a pass of its own that nobody had
  taken. Either left the ring with no token.
- Two tokens were never detected, since 0.1.0: the turn was recorded as heard
  before the test for a fresh one.
- A frame that arrived late, from before this node's pass, confirmed that pass.
- Genuine turns were taken for copies when the rotation estimate was stale.
- A node a slow hop skips (token share) was never visited: the count advanced
  on every poll instead of every turn.

## 0.2.0

**Breaking: not compatible with 0.1.x on the wire.** Every node on a segment
must run 0.2.0. Frames are longer than a 0.1.x receiver accepts, and tunnel
sections and the `BULK` header byte mean nothing to it.

### Added

- **Tunnels** (PDU type 2): a reliable, ordered byte stream between two members
  of one ring, for relaying an engineering tool's session through a gateway or
  moving a program to a controller. `tunnelOpen()`, `onTunnelOpen()`,
  `tunnelWrite()` / `tunnelWritable()`, `tunnelRead()` / `tunnelReadable()`,
  `tunnelState()`, `tunnelPeer()`, `tunnelPurpose()`, `tunnelRefuseReason()`,
  `tunnelClose()`, `tunnelRelease()` and `tunnelRetransmissions()`. Cumulative
  acknowledgements, a receive window the sender never exceeds, resends counted
  in the sender's own turns, and failure when the peer leaves the ring. Buffers
  taken once at `begin()`: `BeeBusConfig::tunnelChannels`, `tunnelBufferBytes`,
  `tunnelWindow`, `rotationsTunnelResend`, `tunnelRetries`. See
  [docs/14-tunnels.md](docs/14-tunnels.md).
- **Bulk mode** (`FLAGS` bit `0x40` and one byte, the transfer's peer):
  `setBulk(peer, ms)` (capped at 30 s), `clearBulk()`, `bulkActive()`,
  `bulkHolder()`, `bulkPeer()`. Every other member stands back while it hears
  it: it sends only what it owes and urgent topics, starts no operations (held
  ones do not age) and nobody solicits. It lapses two rotations after it was
  last heard.
- **Urgent topics**: `setTopicUrgent()` and `BeeBusServe::urgent`, published
  even during somebody else's bulk transfer.
- **Tests** in `tests/`, built by default at top level (`BEEBUS_BUILD_TESTS`):
  several nodes in one process on a simulated bus with line timing, loss and
  collisions, and a small runner with no framework to fetch.

### Changed

- **Frames of up to 1024 bytes** (`BEEBUS_MAX_TX_BUFFER` / `BEEBUS_MAX_RX_BUFFER`,
  both overridable at build time for a whole segment), so a frame carries two
  full tunnel segments. Sections stay at most 511 bytes; a long frame carries
  several. `BEEBUS_MAX_RX_BYTES_PER_LOOP` is one longest wire frame, and
  datagram transports receive frames of up to `BEEBUS_MAX_WIRE_FRAME` (2050).
  `BeeBusIO` grows by about 4 KB.
- After a node's operations and answers, a frame is filled with tunnel segments.

### Fixed

- A token pass is timed from the end of the holder's own frame and does not
  expire while a frame is arriving. Before, a pass carrying a large frame
  timed out while still on the line and was repeated over the successor's
  answer.
- Hops timed per peer leave out the line time of the frames, so a node that
  sends full frames is no longer taken for a slow link and visited less often
  (which starved a node running a transfer out of the ring).
- The observed-rotation estimate restarts from the first clean one when the
  rotations seen while the ring formed would otherwise keep every liveness
  window minutes long, so a node that falls silent is let go in a few
  rotations on a ring that was busy from the start.
- A node's first turn after it joins is not timed as a rotation. Timed from
  when it began listening, it made every liveness window derived from the
  observed rotation about a minute long for a while after the ring formed.
- A successor never timed is retried only while it is still within the
  membership window. One that died before its first hop was measured was
  retried for ever, and the ring stopped behind it.
- A tunnel opened to a node the moment it is back after a restart is not ended
  when the restart is noticed: `OPEN` and `OPEN_OK` carry the sender's session,
  so the restart is known before the tunnel is set up, and a restart spares
  our own `OPEN`s not yet answered.
- A subscriber that restarts gets its topics again at once. The publisher,
  not yet aware of the restart, went on sending to the old instance, and the
  new one counted those values as the start of the stream: every value of
  its own subscription was then discarded as a stale copy until the count
  came round, 128 values later. The first answer to a subscription now
  starts its count.
- The frame debug decoder shows the `BULK` byte and its peer.
- `removeTopic()` on a served topic unserves it; the same id could not be
  served again before.
- A topic taken down and put back under the same id and type keeps its
  subscribers, who are sent the new variable's value.
