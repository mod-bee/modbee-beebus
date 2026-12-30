# Changelog

## 0.1.16

### Fixed

- A node whose list of topics is replaced while it runs kept only 64 of the
  subscriptions the others hold on it; the rest got no more values until the
  subscriber restarted. All of them are kept now, up to 2048.

## 0.1.15

### Fixed

- A node serving many topics went through all of them on every `loop()`, also
  those nobody subscribes to: with 500 of them most of a millisecond each time
  on a small CPU. The ones with a subscriber or a buffer are listed now, and
  only those are looked at. `BEEBUS_TOPIC_WALK_PER_LOOP` is gone with the walk.

## 0.1.14

### Fixed

- Subscriptions held back for peers that are not in the ring are gone through
  again only when the ring changes, not on every `loop()`.

## 0.1.13

### Fixed

- A node with many bound variables compared all of them on every `loop()`, with
  a search and a membership lookup for each: a hundred of them took a third of a
  small CPU core. A `loop()` now compares a slice, eight of them or a 32nd of a
  longer table (`BEEBUS_BIND_SLICE`, `BEEBUS_BIND_LOOPS`), and all of them at once
  only when the ring's members have changed. `bindChanged()` sends at once, as
  before.

## 0.1.12

### Fixed

- A node with many subscriptions to a peer that is not in the ring asked for
  each of them on every `loop()` whether the peer is a member. With 190 of them
  that was a third of the time of a small CPU core; now it is asked once.

## 0.1.11

### Fixed

- **Two tokens went round for good over a radio.** They arise while a ring
  forms over a link with delay, or when an answer comes a moment after its pass
  was repeated, and the rule that ends it (a node that hears another pass while
  it holds a token drops its own) never applied there, since a node holds a
  token for a moment. Each pass then waits behind the other token's frames. The
  lowest member now sees it from the order of the turns and lets one go.
  `second_token_let_go_over_radio` checks it: 5 of 16 rings at 9600 baud and
  50 ms had more than one token after ten minutes, now 1.
- A frame marked as a repeated pass is recognised as one for a whole rotation.
  A copy that arrived a little more than a hop late was taken for a new turn and
  made the second token in the first place.

## 0.1.10

### Fixed

- **A pass was repeated into the middle of a neighbour's long frame.** On a link
  that carries a long frame as several packets and is slower than its serial
  side shows, a node allowed for an answer as long as its *own* frames. One that
  only passed the token on gave its neighbour's 1 KB frame the time of a
  128-byte one, sent the pass again between two packets of it and spoiled it at
  every receiver, rotation after rotation, until the tunnel over it failed. The
  wait now allows for the longest frame heard on the segment, and a pause
  between two packets no longer looks like the end of the frame.
  `bystander_waits_for_long_answers_over_radio` checks it: 28 passes given up
  around 161 long frames before, none now. Nothing changes on a wire; on such a
  slow link a dead node is noticed later by up to one long frame's time.
- A topic a peer announces with `registerTopicWith` settles a subscription it
  refused while the topic was missing.
- A topic list longer than a page is walked once.
- `BEEBUS_RESULT_COUNT` counts `TooLarge`.

## 0.1.9

### Changed

- **Licence: plain AGPL-3.0-only.** The non-commercial additional terms at the end of
  LICENSE are removed.

## 0.1.8

### Removed

- **Token sharing** (`tokenShareMinRatio`, `tokenShareMax`): a member whose hop
  was many times the rest was given the token only every Nth rotation. Off by
  default since 0.1.5: on a link with delay it read a ring of equal hops as
  uneven and skipped members in turn, and with a transparent radio modem on a
  wired line every frame of the line goes on the air anyway, so a fast wired
  rotation would flood the radio. Every member gets the token every rotation;
  a segment that must stay fast is a ring of its own, joined to the slow one by
  a node in both (docs: Uneven links).

## 0.1.7

### Fixed

- **A node that started after its ring was running never joined over UDP.**
  Since 0.1.5 a running ring stops inviting, and a newcomer asks to join right
  after a frame instead; that request waited to know the line's byte time,
  which a datagram never gives. Over UDP a controller that restarted stayed
  out of its ring. A transport now says when it hands over whole frames
  (`BeeBusTransport::deliversWholeFrames()`, true for both UDP transports), and
  then the request goes without one. `late_node_joins_over_datagrams` checks it.

## 0.1.6

### Added

- **`answerGap`** (milliseconds, default 0): silence every node keeps after
  each frame before anybody transmits. For a medium that sends every frame
  again by itself shortly after it was carried, as a relaying radio mesh does:
  a node answering the token at once went on the air under that repeat, and
  the pass was lost although both ends saw it go. Measured on three such
  modems side by side, a token was retried about once in every 120 hops; with
  the modems' random wait at 20 ms and a 50 ms gap, once in 1500, and each hop
  was faster. A request to join waits the gap too, then goes into the line's
  gap as before. 0 changes nothing on a line.
- The test radio can repeat every packet from every other modem
  (`SimRadio::repeatWithinUs`), and `answer_gap_over_repeating_radio` checks
  the ring and a late joiner over it with and without the gap.

## 0.1.5

**Breaking on the wire: every node on a segment must run 0.1.5.** The
announcement byte is gone and the `SESSION` section is longer.

### Changed

- **Joining a running ring is by request.** A node that wants in sends a join
  request with its ID in the gap after the pass that goes over its address;
  every member that hears it takes it in, and the member below it hands it the
  token on its next turn. A ring of two or more no longer invites: no
  `SOLICIT`, no response window, no pause in the rotation. Only a node alone on
  the bus still invites. Before, the member owning a gap invited it on every
  rotation wherever the announcement byte could not be heard, and held the ring
  silent for the window each time: about a second in every rotation on a slow
  link. A node arriving at a ring is in after two to four rotations.
- The `SESSION` section is padded with zeros to 64 bytes. A node's first frames
  in a ring then differ from tokens in length by more than a control frame, so
  every node can measure what a byte costs the link before data depends on it.
- Every liveness window allows one full-length frame on top of its rotations:
  on a fast ring sixteen rotations came to less than one frame, and a member
  was removed while its frame was still arriving.
- Token sharing is off unless `tokenShareMax` is set above 1. On a link with
  delay a node times its own pass as a round trip and other hops differently,
  and the ratio between them skipped members of rings whose hops all cost the
  same.

### Removed

- The announcement byte (`0x55`), `BeeBusConfig::announceAttempts` and
  `announceRearmFrames`.

### Fixed

- The timing estimator kept whole milliseconds and moved an eighth of the way
  to each sample, so an estimate under 8 ms never came down and none rose by
  less than 4 ms. It now keeps sixteenths. A wired ring was timed at its first
  few hops for good.
- The rotation built from hops counted a peer timed once, so a peer just back
  in the ring stood in for every member at whatever its first hop measured, and
  capped every pass at a few milliseconds.
- A pass needing a retry let the backoff decay, so a link slower than the
  first guess was retried on every pass and never timed. The backoff now decays
  only after a pass that went through first time.
- The pass allowance includes the answer's own transit time where the link
  holds a frame back until all of it has arrived.

### Added

- Tests: a node joining a running ring with no solicitation on the bus (wire and
  slow link); the packet-limited link at 7 kbit/s.

## 0.1.4

**Breaking on the wire: every node on a segment must run 0.1.4.** Frames are
longer than 0.1.3 accepts, and tunnel sections and the `BULK` header byte mean
nothing to it. `setBulk()` changes in the API; `BeeBusResult::TooLarge` is new.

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

- `getTokenReclaimTimeout()`, `getCarriedByteTimeUs()`, `getFrameLimit()`.
- Tests: a tunnel over a radio (9600 serial, 1200 air, 300 ms, jitter, 5% loss),
  at 1200 on both sides, over a five-node mesh with a second between modems,
  and with nothing lost; a token lost with its holder, on a wire and on a radio.

### Changed

- **Frames of up to 1024 bytes** (`BEEBUS_MAX_TX_BUFFER` / `BEEBUS_MAX_RX_BUFFER`,
  both overridable at build time for a whole segment), so a frame carries two
  full tunnel segments. Sections stay at most 511 bytes; a long frame carries
  several. `BEEBUS_MAX_RX_BYTES_PER_LOOP` is one longest wire frame, and
  datagram transports receive frames of up to `BEEBUS_MAX_WIRE_FRAME` (2050).
  `BeeBusIO` grows by about 4 KB.
- After a node's operations and answers, a frame is filled with tunnel segments.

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

- **A window of *k* rotations counts the spread once**: `k × mean + 4 × spread
  × √k` (`BeeBusEstimator::timeoutOver`), not *k* times a one-rotation timeout,
  which allowed for every rotation being at its worst at once. Over the radio
  tests a dead peer is noticed 13–18% sooner on average and the longest wait
  falls from 594 s to 418 s; a lost token is made again after 25 s instead of
  37 s.
- **Never shorter than the ring as it is now made up**: such a window is at
  least every current member's hop added up, spreads combined the same way.

- **`maxFrameBytes` counts bytes on the wire**, escapes, CRC and both flags
  included, and no frame passes it: tunnel data is cut to what fits once
  escaped, and a section larger than the frames carried so far goes alone up to
  `maxFrameBytes`, no further. Before, it bounded the bytes before escaping, and
  a section larger than it went alone at any size. A link that loses a longer
  write lost those frames whole, and every resend of them. Its least value is now 32 (`BEEBUS_FRAME_MIN_WIRE_BYTES`).
- **An operation that cannot fit even alone** is given up with
  `BeeBusResult::TooLarge`, and `onError` says so (`BufferOverflow`). An answer
  that large is dropped.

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

- A node stood down from holding the token when it heard a `REPEAT` of an
  earlier pass, and a late `REPEAT` confirmed a pass of its own that nobody had
  taken. Either left the ring with no token.
- Two tokens were never detected, since 0.1.0: the turn was recorded as heard
  before the test for a fresh one.
- A frame that arrived late, from before this node's pass, confirmed that pass.
- Genuine turns were taken for copies when the rotation estimate was stale.
- A node a slow hop skips (token share) was never visited: the count advanced
  on every poll instead of every turn.

- A clean rotation measured while the ring was small clamped every observed
  rotation of the ring it grew into, so liveness windows stayed those of a
  ring of one or two. Over a five-node mesh, members were removed while the
  ring formed. The clamp is now never below the hops of the current members.

### Tests

- `tunnel_over_packet_limit`: a slow link with a write limit (115200 to it,
  62.5 kbit/s between its ends, ~150 ms a hop, a 200-byte write limit) with
  `maxFrameBytes` 200: no write over the limit, 8 KB each way at 177 B/s.
  Without the setting the same link loses 37 frames whole and the transfer
  crawls at 5 B/s.
- `operation_larger_than_link_given_up`.
