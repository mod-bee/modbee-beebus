# 03 - How the ring works

This is the part of BeeBus you never call directly, and the part that decides
whether your network is any good. It is worth understanding even if you never
touch it.

## The shape of the thing

Every node keeps a list of the nodes it has heard taking part. It hands the
token to **the smallest member ID above its own, wrapping at the top**.

That is the entire ring construction. Nobody agrees on it, nobody is elected to
decide it, and nothing is negotiated. Two nodes with the same membership list
compute the same successor, so they compute the same ring.

Members 1, 4, 7, 20 give you:

```
   1  ──►  4  ──►  7  ──►  20
   ▲                        │
   └────────────────────────┘
```

Node 7 leaves. Every node notices, drops it from its list, and node 4 now
computes 20 as its successor. Nothing was renegotiated; the ring closed because
the rule produced a different answer from a shorter list.

A node alone on the bus is a ring of one. Its successor is itself. This is a
working state, not a failure — and it is also the bootstrap, which is why
starting a network needs no special case anywhere in the code.

## Holding the token

Only the node holding the token may transmit. When it has the token it:

1. Releases anything owed from a store-and-forward buffer.
2. Packs every queued operation and reply it can fit into one frame.
3. Names its successor in that frame's header, which *is* the token pass.
4. Waits for evidence the successor took it.

Step 2 is where the efficiency comes from. A node with a reading for node 4, a
setpoint for node 7 and a reply owed to node 20 sends **one frame** carrying all
three, each in its own length-prefixed section. See
[09 - Operations and framing](09-operations.md).

Every frame is both data and token. There is no separate token frame unless
there is genuinely nothing to say.

What goes into the frame is, in order: the operations this node is starting,
the answers it owes, then [tunnel](14-tunnels.md) segments in whatever room is
left, up to 1024 bytes in all, or the link's `maxFrameBytes` on the wire. Tunnels go last because a stream has no deadline
the way a request or an answer does, and on a frame of that size there is
usually most of a kilobyte left over.

## Confirming the pass

The successor's own next transmission is the confirmation. There is no ack for
the token.

Any token frame heard from anywhere in the ring is accepted as confirmation,
not just one from the successor. That looks loose and is deliberate: if the
successor's first frame is lost, the next frame heard is from further round the
ring, and it still proves the token moved. Narrowing this to the successor alone
turns a single lost frame into a retry, and a retry into a duplicate token.

Only the successor's *own* frame is used to **time** the link, though —
measuring against somebody else's frame would be measuring whatever that node
was doing.

### The turn bit

The header carries an alternating `TURN` bit that flips each time a node takes
the token afresh, and stays the same across retransmissions. It answers a
question the successor cannot otherwise answer: *is this a new turn, or a second
copy of the one I already took?*

A frame marked `REPEAT` counts as such a copy for a whole rotation, an unmarked
one for about a hop. Acting on a duplicate would hand out a token that is already elsewhere in the
ring. The `REPEAT` bit is set alongside it, so a retransmission is also
distinguishable from a duplicate created by the medium.

### When a pass does not land

The holder retries, with a per-peer allowance and jitter. The allowance runs
from when the holder's own frame has finished going out (a write only queues
it, and a full frame at 115200 baud is most of 100 ms on the line), and it does
not expire while a frame is arriving, since that may be the answer: it is
judged when it ends, up to the longest a frame can last. The jitter matters:
two nodes backing off on identical timers collide again on every attempt.

If retries run out, the ring does **not** immediately evict the node.

- **First failure:** go *round* it. The token is passed to the member after it
  instead. The node stays a member and is offered the token again next rotation.
  One rotation of failed passes is thin evidence on a link that loses frames,
  and evicting costs an announcement, a solicitation cycle and a rejoin.
- **Second failure in a row, and silent:** now it is removed, and the departure
  is announced in the header so everybody's list agrees.

A node that is still being heard from — even if it is refusing the token — is
never removed by the retry path. Silence removes nodes, not retries.

### If the token is lost entirely

The lowest-numbered member regenerates it, so two members never do it at once.
It does so when the ring has been *quiet* for longer than any pass may
legitimately take: one wait for a pass to be taken (`rotationsTokenGiveUp`) plus
a margin (`rotationsReclaim`), counted in rotations as measured. Retries do not
add up, because a node retrying a pass transmits each time, and every frame
starts the quiet over; regenerating underneath it would put a second token on
the bus. `getTokenReclaimTimeout()` says how long that is on a given ring.

That is well inside the window after which a silent member is dropped, so a
token lost with the node that held it comes back before anyone has been given
up on. If the lowest member is the one that died, the others drop it when that
window runs out, and the next lowest then reclaims. Every other member rejoins
if no turn has come for `rotationsRejoin` rotations.

If two tokens do end up circulating — say a frame was lost at exactly the wrong
moment — a node that hears somebody else passing the token while it holds one
drops its own. Not for a `REPEAT`: that is a pass made earlier, sent again
because its sender has not yet heard it taken, and on a link that queues frames
it can arrive after the token has moved on. It says nothing about a second
token. For the same reason a repeat never confirms that a pass of ours was
taken, unless it is addressed to us. The other token is demonstrably circulating; ours is the
expendable one. IEEE 802.4 resolves it the same way.

Over a link with delay that rarely happens: a node holds a token for a moment,
and the other one is always in the air. So the lowest-numbered member also
watches the order of the turns. Between its pass and its next turn the members
speak once each, in ring order; a frame it misses leaves a gap in that order but
never turns it round. A member that speaks after one that comes later in the
ring was given another token. Seen again and again, the lowest member lets the
next token handed to it go. Whoever passed it hears the other token move on,
which confirms the pass; hearing nothing, it repeats the pass, and that one is
taken.

## Joining: gap solicitation

A node alone on the bus finds the others by inviting them; a ring of two or
more is joined by asking (below).

A node passing the token to its successor is asserting something: *the address
space between me and my successor is empty*. Set the `SOLICIT` bit on that pass
and the assertion becomes an invitation:

> Anybody whose ID lies strictly between me and my successor may answer now.
> Successor: wait out the response window before using this token.

The gap needs no field of its own — it is already implied by the two node IDs in
the header. And because every member owns the gap between itself and its
successor, **the members' gaps tile the entire address space.** One rotation
invites every unused address in parallel.

A node alone on a silent bus is a ring of one whose successor is itself, so its
gap is *everything*. The bootstrap is the ordinary case.

The invitation carries two bytes: a **round number** and the **response
window**.

### Two nodes answer at once

They destroy each other's frames. The soliciting node sees a CRC error on an
otherwise quiet bus — nothing else can produce that during a window it opened
itself — and that is proof the gap is occupied.

The round number is what narrows the contention. A node answers a given round
**once**, and picks its moment inside the window from a hash of its own address
and that round number. Whoever speaks first wins the round; the rest stand down
until the next one, which re-rolls their positions because the round number
changed. So each round admits one node and the set still contending is strictly
smaller, however the addresses happen to fall.

A collision is the one case where backing off is exactly wrong, so it returns
the gap's owner to inviting on every rotation until a round finds nobody.

### Agreeing on the window

The window is **stated on the wire**, not worked out at each end. Both sides
must agree on it or an answer lands after the solicitor has stopped listening,
and two nodes measuring independently will not match: one that has just powered
up has timed nothing like as much as the ring it is joining. Stating it makes
the agreement structural and leaves the value free to be measured.

One byte carries it — a 3-bit exponent and 5-bit mantissa spanning 1 ms to about
4 seconds — so it costs the same on a wired segment holding a few milliseconds
and a radio holding hundreds.

### Asking in, which is how a ring is joined

Invitations are for a node alone on the bus, which has nobody else to hear it.
A ring of two or more never holds itself quiet for somebody who may be waiting:
every pass is the token and nothing else, so the ring turns as fast as its
members answer.

A node that wants in asks instead. Once a rotation the token is passed over its
address, from the member below it to the member above. In the gap after that
pass it sends a join request with its own ID (see
[04 - Frame format](04-frame-format.md)). Every member that hears the request
takes the node into its list, and the member below it hands it the token on its
next turn. The joining node needs nothing more: it was waiting for its turn,
and that turn is its first as a member.

The request does not collide with the answer to the pass it follows. No node
starts a frame until the line has been quiet for a whole gap, so once the
request's first byte is on the line the successor waits until it has finished.
A request that is lost costs one rotation: the pass over the node's address
comes round again, and it asks again. Two nodes waiting in the same gap pick
different chances from their own IDs, so one asks first and is in before the
other's turn comes up.

### The joining sequence, end to end

```
Node powers up
   │
   ├─ Listening ──── heard traffic? ─── yes ──► Joining
   │                                 no  ──► start a ring of one
   │                                          (after a staggered wait)
   │
   ├─ Joining ────── a pass over our ID? ──► ask in the gap after it
   │                 a lone node's invitation? ──► Requesting
   │                 nothing for a long time? ──► back to Listening
   │
   ├─ Requesting ─── wait for our contention slot, send a join request
   │                 ──► back to Joining
   │
   └─ Joining ────── handed the token ──► Member
```

The proof of a successful join is **being handed the token**. Until then the
node is a candidate, free to answer the next solicitation if its request was
lost or collided. A join request that is destroyed by a collision needs no
special handling: nobody heard it, so nothing changed, and the next solicitation
comes round.

The initial listen period is staggered per node ID, so a panel of nodes powered
up together do not all decide the bus is silent at the same instant and all
start rings.

## Failure and recovery

BeeBus has three separate ways of noticing something is wrong, because they are
three genuinely different faults.

**A peer went quiet.** Every node is handed the token once per rotation, so
being heard from is continuous evidence. A member not heard from for
16 rotations is removed. Nothing polls for this.

**The token went round without us.** A member is handed the token once per
rotation; hearing it go past repeatedly without arriving is proof the ring is
running without us. After roughly 8 passes per member the node drops its
membership and rejoins. This is checked in every ring state — including while
stalled on a pass — because a node evicted mid-pass would otherwise sit retrying
to a successor that will never confirm, and it cannot be solicited back in while
it still believes it is a member.

**We can transmit but not receive.** A node with a failed receiver would keep
transmitting for ever as its own ring of one, and unguarded those frames would
confirm token passes that never happened. So: no valid frame from anybody for
32 rotations, and the node withdraws and starts again from Listening.

That last one is also why almost everything in the receive path is guarded by
*is the sender a member of our ring*. A node shouting on the segment cannot
write itself into your membership with one frame.

### Two networks meeting

Two rings can end up on one bus — a cable is reconnected, a repeater comes back,
two halves of a plant are joined.

The rule: **the ring containing the lowest node ID absorbs the other.** Both
sides can evaluate that from what they can already see, both always reach the
same answer, and exactly one of them stands down and rejoins. Nothing has to be
said on the wire.

A node only concludes it is seeing a *different* ring when it recognises neither
end of a token pass. Knowing either end means this is plausibly our own ring
seen a moment out of date, and standing down on that would turn every lost frame
into a rejoin.

### Duplicate node IDs

A frame carrying our own address that we did not send means another node is
using it. This is checked before anything else is learnt from the frame, because
nothing downstream can make sense of a bus in that state.

The node that is already carrying the ring's traffic keeps the address; the
other stands down, and `DuplicateNodeID` is reported. Standing both down would
take out the working half of a commissioning mistake. The node that stood down
comes back by itself once the address has been quiet for long enough — usually
because the other device was taken off the network — or on the next
`connect()`, and `hasDuplicateNodeID()` says whether it is stood down now.

## Measured timing

**Every timeout in BeeBus is a number of token rotations, and a rotation is
measured, not configured.**

This is the design decision that makes one configuration suit a wired hop at
115200 baud and the same hop over a long-range radio.

### What is measured

| | |
| --- | --- |
| `T_rot` | A full rotation. Ring-wide. Drives membership, isolation, operation and response timeouts. |
| `T_hop[n]` | How long node *n* takes to accept the token. Per link, so a fast peer and a slow peer each get the timeout they deserve. |

**Every node times every hop, not only its own.** A pass to B followed by a
frame from B bounds that hop for anybody listening, and every frame reaches
every node, so each member keeps an estimate for each of the others rather than
for the one it happens to sit next to. The table is indexed by node ID and holds
the whole address space: an estimate evicted to make room is the one the ring is
about to need.

That table is the single source the rest of the timing is drawn from, and it is
open to callers — `getMemberAt()` walks the ring in token order, `getHopTime()`
gives a peer's mean and `getHopTimeout()` its allowance. Together they are a
latency and health map of the whole network, and a peer whose hop is
lengthening is a link going bad before it is a member gone.

Both are smoothed with TCP's round-trip estimator (RFC 6298) in integer
arithmetic: a mean, plus a variance term, with the timeout set at the mean plus
four times the observed spread. The variance term is what makes it fit a radio,
whose collision avoidance gives a modest mean and a wide spread.

A hop is the successor's **turnaround**: the time from the end of the frame
that passed the token to the start of the successor's answer, with the line
time of both frames taken off. How long a peer's frame takes to arrive is how
much it had to say, not how slowly it answers; left in, a node carrying a
tunnel's full frames would look like a slow link, just when it has the most to
send.

While a pass is waiting to be taken, that line time is added back where nothing
can be heard of it. On a wire the answer's first bytes show that it is coming.
A link that hands a frame over only once a packet of it has crossed shows
nothing until then, so the wait allows for a frame as long as the longest heard
on the segment, whoever sent it: the length of the answer is the successor's
choice, and a node that only passes the token on would otherwise repeat its
pass into the middle of a neighbour's long frame. Once the answer has begun, a
silence inside it counts as its end only after twice the longest silence seen
inside a long frame. On such a link a dead successor is noticed later by the
time that one long frame takes; on a wire neither changes anything.

A hop closed by a frame carrying `REPEAT` is not timed (Karn's rule again). A
node repeats only after waiting out its own timeout, so that interval holds the
timeout as well as the hop; timed, every lost frame would feed the estimate its
own timeout, and under steady loss the estimate would climb until the ring
turned once every few seconds.

Two rotation estimates are kept, for two different jobs:

- **Clean rotations** — any rotation that spanned a retry, a reclaim or a
  membership change is discarded (Karn's rule). This is the ring's true speed,
  and it is what `getRotationTime()` reports and what operation and retry timing
  is built from. It is also **computed** rather than measured end to end: the
  hops around the ring added up, each with its own spread. Hops have the
  response window taken off them, so a rotation summed from hops cannot contain
  a stall — which an interval measured from token to token would.
- **Observed rotations** — every rotation as it comes. This is what the ring is
  *managing right now*, and it drives the liveness windows, so a ring running
  slower widens its own failure-detection windows instead of tearing itself
  apart.

Because hops are measurable from outside the ring, a node that has never held
the token can still estimate a rotation before it joins.

The observed rotations taken while a ring forms (a lone node's solicitation
windows, joins) are long. When the first clean estimate arrives and the
observed one is still far above what it would have allowed, the observed
estimate restarts from the clean one, so a ring busy from the start does not
spend its first minute with liveness windows so wide that a node going silent
is never let go.

An observed rotation many times longer than the clean one was a recovery and
is clamped, but never below the ring as it is now made up: the hops of its
current members added up. A clean rotation measured while the ring was one or
two nodes would otherwise hold every rotation of the grown ring down to the
small one's.

### Windows of several rotations

A window of *k* rotations is *k* times the mean rotation plus four times its
spread counted **once**, for the whole span — `k × mean + 4 × spread × √k` —
not *k* times a one-rotation timeout. Independent variations partly cancel, so
the spread of a sum grows with the square root of how many it adds. Counted per
rotation, sixteen rotations allowed for every one of them being at its worst at
once, and on a slow radio a dead node took minutes longer to be noticed.

Such a window is also never shorter than the ring as it is now made up: every
current member's hop mean added up, their spreads combined the same way. The
rotation estimates trail the ring when it grows; hops are known per peer the
moment a newcomer is heard. This applies to every window that counts rotations:
membership, still-there, isolation, rejoin, reclaim, operations and streams.

### The rotation counts

Dimensionless on purpose — none of them changes when you add a node or a link
slows down.

| Constant | Rotations | What it bounds |
| --- | --- | --- |
| `BEEBUS_ROTATIONS_MEMBERSHIP` | 16 | Silence before a peer is gone |
| `BEEBUS_ROTATIONS_ISOLATION` | 32 | Silence before we conclude *we* are the problem |
| `BEEBUS_ROTATIONS_TOKEN_GIVEUP` | 2 | One wait for a successor to accept the token |
| `BEEBUS_ROTATIONS_STILL_THERE` | 4 | Silence before a peer refusing the token counts as gone |
| `BEEBUS_ROTATIONS_RECLAIM` | 4 | Dead air before regenerating the token, over and above one wait for a pass |
| `BEEBUS_ROTATIONS_REJOIN` | 30 | Grace for a ring healing itself |
| `BEEBUS_ROTATIONS_OPERATION` | 16 | Round trip for a request |
| `BEEBUS_ROTATIONS_RETRY` | 1 | Backoff between attempts |
| `BEEBUS_ROTATIONS_FLUSH_SETTLE` | 4 | Settling time after joining before a buffer is emptied |
| `BEEBUS_PASSES_WITHOUT_TURN` | 8 (per member) | Passes heard with none for us before rejoining |

Because a node transmits at least once per rotation, surviving *k* rotations of
silence means surviving *k* consecutive losses. That is what these numbers
actually say.

Every derived timeout is clamped between a **floor** and **60 s at the top**.
The floor is what this node can be relied on to schedule within, so a fast
wired ring does not derive a timeout that ordinary loop jitter trips. It is
measured from how often the node actually services the bus — 50 ms stands in
until that is known, and it never goes below 5 ms — so a node running a tight
loop gets a tighter floor than one carrying heavy application code. The
ceiling stops one pathological sample from stretching failure detection out of
usefulness.

### Uneven links

Every member is handed the token every rotation, so one slow hop paces the
whole ring. A segment that must stay fast while another is slow is a ring of
its own: put the wired nodes on one line and the radio on another, and join
them with a node that is a member of both (two `BeeBusAPI` instances), which
serves and subscribes what has to cross. A transparent radio modem on a wired
line would carry every frame of that line on the air anyway, so a fast wired
rotation sharing it would flood the radio.

### What you can see

```cpp
bb_time_t rotation = beebus.getRotationTime();       // ms, 0 until measured
bb_time_t hop      = beebus.getHopTime(PEER_ID);     // ms, 0 until measured
bb_time_t silence  = beebus.silenceFor(PEER_ID);     // ms since anything heard
bool      alive    = beebus.isAlive(PEER_ID);
```

`getRotationTime()` is the honest answer to "how quickly can this network
respond". `getHopTime()` is where a slow link on an otherwise fast ring shows
up — if one peer's hop time is ten times everybody else's, that is your radio,
or your wiring fault.

Both return 0 until the node has seen enough clean rotations to be sure of them
(four samples).

## Bulk mode

A node running a large transfer (a gateway downloading a program to a
controller through a [tunnel](14-tunnels.md)) can ask the rest of the ring to
stand back for a while:

```cpp
gateway.setBulk(CONTROLLER);   // renew while the transfer runs
...
gateway.clearBulk();           // or let it run out
```

While it is set, every frame the holder sends carries `BULK` and the peer's ID
in its header ([04](04-frame-format.md#flags)). Every other member that hears it:

- sends only what it **owes**: answers to requests, acknowledgements, tunnel
  acknowledgements, and topics marked **urgent** (`setTopicUrgent()`, or
  `BeeBusServe::urgent`);
- starts **no new operations**. They wait in its queue, and do not age while
  they wait, so nothing it was asked to send times out for the transfer's sake;
- **invites nobody**: no node solicits while a transfer is running, since a
  response window holds the whole ring quiet, transfer included. A node that
  wants in waits the few seconds a transfer takes.

The two ends of the transfer carry on as normal. Everybody else still takes
and passes the token, so the ring stays whole, membership stays alive and an
urgent value still gets through within a rotation; what changes is that their
frames shrink to a few bytes and the transfer gets nearly the whole line.

A member lets bulk mode go **two rotations** after it last heard it (from the
measured rotation, with the usual floor and ceiling), or at once when a frame
from the holder no longer carries it. A gateway that dies mid-transfer
therefore holds the ring for two rotations and no longer. `bulkActive()`,
`bulkHolder()` and `bulkPeer()` say whether a transfer has the ring and whose
it is, on any node.

## Pinning a timing value

Every adaptive timing field in `BeeBusConfig` defaults to `BEEBUS_AUTO`. Setting
one to a number pins that field and switches adaptation off **for it alone**; the rest of
the node keeps tuning itself.

```cpp
BeeBusConfig config;
config.nodeTimeout = 30000;         // Pin one thing
beebus.begin(&transport, 1, config);
```

A pinned field states one member of its family, and the others keep their
proportion to it. Pinning `nodeTimeout` does not collapse "is this peer gone"
and "has this peer refused the token twice" onto the same test.

**You should almost never need this.** The measured values are better than a
guess, they follow the network as it changes, and they do not need revisiting
when you add a node. See [10 - Configuration](10-configuration.md).

## Next

- [04 - Frame format](04-frame-format.md) — the bytes that carry all of the above.
- [09 - Operations and framing](09-operations.md) — what rides along with the token.
</content>
