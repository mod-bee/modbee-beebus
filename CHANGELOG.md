# Changelog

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
