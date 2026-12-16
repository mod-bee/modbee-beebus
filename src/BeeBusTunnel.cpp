#include "BeeBusGlobal.h"
#include "BeeBusNoExcept.h"
#include "BeeBusFrame.h"

// Tunnels: a byte stream with TCP's bones, sized for a token ring.
//
// What makes a ring different from a network is that the round trip is known
// in advance. A segment goes out on the sender's turn, and the receiver's turn
// comes round before the sender's next one, so an acknowledgement is either
// back by then or the frame carrying one of the two was lost. Timeouts are
// therefore counted in the sender's own turns, not in milliseconds, and need
// no estimator: two turns is a lost frame on any medium at any speed.
//
// Retransmission is go-back-N from the oldest unacknowledged byte. Sequence
// numbers count bytes, so a resend may cut the stream differently from the
// first send, and the receiver takes whatever part of a segment it has not yet
// had. Out-of-order segments are dropped rather than held: on a ring they only
// follow a loss, which the resend repairs in the order it happened.

namespace {

inline int16_t seqDiff(uint16_t a, uint16_t b) { return (int16_t)(uint16_t)(a - b); }

template <typename T>
inline T clampTo(T value, T low, T high) {
    return value < low ? low : (value > high ? high : value);
}

// Below this, a segment is not worth starting at the end of a frame: it would
// spend a place in the window on a few bytes the next frame carries anyway.
const uint16_t BEEBUS_TUNNEL_SEGMENT_MIN = 32;

}  // namespace

// --- Storage ---

bool BeeBusTunnels::configure(const BeeBusConfig& config) {
    uint8_t channels = config.tunnelChannels == BEEBUS_AUTO ? BEEBUS_TUNNEL_CHANNELS
                       : config.tunnelChannels == BEEBUS_TUNNEL_NONE ? 0
                       : config.tunnelChannels;
    if (channels > BEEBUS_TUNNEL_CHANNELS_MAX) channels = BEEBUS_TUNNEL_CHANNELS_MAX;

    const uint16_t buffer = clampTo<uint16_t>(
        bb_setting<uint16_t>(config.tunnelBufferBytes, BEEBUS_TUNNEL_BUFFER),
        BEEBUS_TUNNEL_BUFFER_MIN, BEEBUS_TUNNEL_BUFFER_MAX);
    _window = clampTo<uint8_t>(bb_setting<uint8_t>(config.tunnelWindow, BEEBUS_TUNNEL_WINDOW), 1,
                               BEEBUS_TUNNEL_WINDOW_MAX);
    _resendTurns = bb_setting<uint8_t>(config.rotationsTunnelResend,
                                       BEEBUS_ROTATIONS_TUNNEL_RESEND);
    _retryLimit = bb_setting<uint8_t>(config.tunnelRetries, BEEBUS_TUNNEL_RETRIES);

    if (channels == _count && buffer == _bufferBytes && (_count == 0 || _channels != nullptr)) {
        reset();
        return true;
    }

    release();
    _bufferBytes = buffer;
    if (channels == 0) return true;

    // One block for every buffer, taken once: nothing on the running path
    // allocates, however many tunnels come and go.
    _channels = new (std::nothrow) Channel[channels];
    _memory = new (std::nothrow) uint8_t[(size_t)channels * 2u * buffer];
    if (_channels == nullptr || _memory == nullptr) {
        release();
        return false;
    }
    _count = channels;
    for (uint8_t i = 0; i < _count; i++) {
        _channels[i].tx = _memory + (size_t)i * 2u * buffer;
        _channels[i].rx = _channels[i].tx + buffer;
    }
    reset();
    return true;
}

void BeeBusTunnels::release() {
    delete[] _channels;
    delete[] _memory;
    _channels = nullptr;
    _memory = nullptr;
    _count = 0;
    _replyCount = 0;
}

void BeeBusTunnels::reset() {
    for (uint8_t i = 0; i < _count; i++) {
        Channel& c = _channels[i];
        if (c.state != BeeBusTunnelState::Free) {
            c.gen = (uint8_t)((c.gen % 127) + 1);
        }
        clearChannel(c);
    }
    _replyCount = 0;
    _next = 0;
}

size_t BeeBusTunnels::heapBytes() const {
    return (size_t)_count * (sizeof(Channel) + 2u * _bufferBytes);
}

void BeeBusTunnels::clearChannel(Channel& c) {
    // Everything but where the buffers are and which generation the slot is on.
    uint8_t* const tx = c.tx;
    uint8_t* const rx = c.rx;
    const uint8_t gen = c.gen;
    c = Channel();
    c.tx = tx;
    c.rx = rx;
    c.gen = gen;
}

// --- Handles ---
//
// A handle is the slot and the slot's generation, so one kept after release
// finds nothing rather than whichever tunnel has the slot now.

int BeeBusTunnels::handleOf(uint8_t slot) const {
    return (int)(((unsigned)_channels[slot].gen << 8) | slot);
}

BeeBusTunnels::Channel* BeeBusTunnels::channel(int handle) {
    return const_cast<Channel*>(static_cast<const BeeBusTunnels*>(this)->channel(handle));
}

const BeeBusTunnels::Channel* BeeBusTunnels::channel(int handle) const {
    if (handle < 0 || _channels == nullptr) return nullptr;
    const unsigned slot = (unsigned)handle & 0xFFu;
    const unsigned gen = ((unsigned)handle >> 8) & 0x7Fu;
    if (slot >= _count || ((unsigned)handle >> 15) != 0) return nullptr;
    const Channel& c = _channels[slot];
    if (c.gen != gen || c.state == BeeBusTunnelState::Free) return nullptr;
    return &c;
}

BeeBusTunnels::Channel* BeeBusTunnels::find(uint8_t peer, uint8_t chan, bool opener) {
    for (uint8_t i = 0; i < _count; i++) {
        Channel& c = _channels[i];
        if (c.state == BeeBusTunnelState::Free || c.detached) continue;
        if (c.peer == peer && c.chan == chan && c.opener == opener) return &c;
    }
    return nullptr;
}

int BeeBusTunnels::allocate() {
    for (uint8_t i = 0; i < _count; i++) {
        if (_channels[i].state == BeeBusTunnelState::Free) {
            clearChannel(_channels[i]);
            return handleOf(i);
        }
    }
    return -1;
}

uint16_t BeeBusTunnels::newIsn() {
    // Far from wherever the slot's last tunnel had got to, so nothing left over
    // from it lands inside the new one's window.
    _isnCounter = (uint16_t)(_isnCounter + 0x6F1Bu);
    return (uint16_t)(bb_entropy() ^ _isnCounter);
}

// --- The application's side ---

int BeeBusTunnels::open(uint8_t node, uint8_t purpose) {
    if (_count == 0) return BEEBUS_TUNNEL_ERR_DISABLED;
    if (node < BEEBUS_NODE_ID_MIN || node > BEEBUS_NODE_ID_MAX || node == _protocol.getNodeID()) {
        return BEEBUS_TUNNEL_ERR_BAD_NODE;
    }
    if (!_protocol.isAlive(node)) return BEEBUS_TUNNEL_ERR_NOT_CONNECTED;

    const int handle = allocate();
    if (handle < 0) return BEEBUS_TUNNEL_ERR_NO_CHANNEL;

    Channel& c = _channels[handle & 0xFF];
    c.state = BeeBusTunnelState::Opening;
    c.peer = node;
    c.chan = (uint8_t)(handle & 0xFF);   // Ours to number: we are opening it
    c.opener = true;
    c.purpose = purpose;
    c.isn = newIsn();
    c.txBase = (uint16_t)(c.isn + 1);
    c.sndMax = c.isn;
    c.synDue = true;
    return handle;
}

size_t BeeBusTunnels::write(int handle, const uint8_t* data, size_t length) {
    Channel* c = channel(handle);
    if (c == nullptr || data == nullptr || length == 0) return 0;
    if (c->state != BeeBusTunnelState::Opening && c->state != BeeBusTunnelState::Open) return 0;

    const size_t room = (size_t)(_bufferBytes - c->txLen);
    const uint16_t n = (uint16_t)(length < room ? length : room);
    uint16_t at = (uint16_t)((c->txHead + c->txLen) % _bufferBytes);
    for (uint16_t done = 0; done < n;) {
        const uint16_t run = (uint16_t)(_bufferBytes - at < n - done ? _bufferBytes - at : n - done);
        memcpy(c->tx + at, data + done, run);
        done = (uint16_t)(done + run);
        at = (uint16_t)((at + run) % _bufferBytes);
    }
    c->txLen = (uint16_t)(c->txLen + n);
    return n;
}

size_t BeeBusTunnels::writable(int handle) const {
    const Channel* c = channel(handle);
    if (c == nullptr) return 0;
    if (c->state != BeeBusTunnelState::Opening && c->state != BeeBusTunnelState::Open) return 0;
    return (size_t)(_bufferBytes - c->txLen);
}

size_t BeeBusTunnels::read(int handle, uint8_t* buffer, size_t max) {
    Channel* c = channel(handle);
    if (c == nullptr || buffer == nullptr || max == 0) return 0;

    const uint16_t n = (uint16_t)(max < c->rxLen ? max : c->rxLen);
    for (uint16_t done = 0; done < n;) {
        const uint16_t run = (uint16_t)(_bufferBytes - c->rxHead < n - done ? _bufferBytes - c->rxHead
                                                                            : n - done);
        memcpy(buffer + done, c->rx + c->rxHead, run);
        done = (uint16_t)(done + run);
        c->rxHead = (uint16_t)((c->rxHead + run) % _bufferBytes);
    }
    c->rxLen = (uint16_t)(c->rxLen - n);
    if (n != 0) maybeAdvertise(*c);
    return n;
}

size_t BeeBusTunnels::readable(int handle) const {
    const Channel* c = channel(handle);
    return c ? c->rxLen : 0;
}

BeeBusTunnelState BeeBusTunnels::state(int handle) const {
    const Channel* c = channel(handle);
    return c ? c->state : BeeBusTunnelState::Free;
}

uint8_t BeeBusTunnels::peer(int handle) const {
    const Channel* c = channel(handle);
    return c ? c->peer : 0;
}

uint8_t BeeBusTunnels::purpose(int handle) const {
    const Channel* c = channel(handle);
    return c ? c->purpose : 0;
}

uint8_t BeeBusTunnels::refuseReason(int handle) const {
    const Channel* c = channel(handle);
    return c ? c->refuseReason : 0;
}

void BeeBusTunnels::close(int handle) {
    Channel* c = channel(handle);
    if (c == nullptr) return;

    // Already over: closing it again is letting it go.
    if (bb_tunnelEnded(c->state)) {
        releaseHandle(handle);
        return;
    }

    // Graceful. What has been written still goes, then CLOSE; a tunnel still
    // opening finishes opening first, so nothing written to it is lost.
    if (c->state == BeeBusTunnelState::Opening || c->state == BeeBusTunnelState::Open) {
        c->finWanted = true;
        c->state = BeeBusTunnelState::Closing;
    }
}

void BeeBusTunnels::releaseHandle(int handle) {
    Channel* c = channel(handle);
    if (c == nullptr) return;

    // A tunnel let go while the other end still thinks it is running is told
    // so, rather than left to find out by retrying into silence.
    if (isLive(*c) && !c->detached && (c->synSent || !c->opener)) {
        queueReply(c->peer, c->chan,
                   (uint8_t)(BEEBUS_TUN_RESET | (c->opener ? BEEBUS_TUN_F_OPENER : 0)), 0, 0);
    }
    c->state = BeeBusTunnelState::Free;
    c->gen = (uint8_t)((c->gen % 127) + 1);
}

// --- Sequence arithmetic ---

uint16_t BeeBusTunnels::una(const Channel& c) const {
    // The oldest sequence number not yet acknowledged: the OPEN itself until
    // that is, then the first byte held.
    return c.synAcked ? c.txBase : c.isn;
}

uint16_t BeeBusTunnels::advertised(const Channel& c) const {
    return (uint16_t)(_bufferBytes - c.rxLen);
}

uint16_t BeeBusTunnels::usableWindow(const Channel& c) const {
    if (!c.limitKnown) return 0;
    const int16_t room = seqDiff(c.peerLimit, (uint16_t)(c.txBase + c.txSent));
    return room > 0 ? (uint16_t)room : 0;
}

bool BeeBusTunnels::somethingInFlight(const Channel& c) const {
    return (c.synSent && !c.synAcked) || c.inflight > 0;
}

bool BeeBusTunnels::canSendSyn(const Channel& c, bool quiet) const {
    // An OPEN is new work and waits while someone else's transfer runs; an
    // OPEN_OK answers one, and answers are always sent.
    return c.synDue && isLive(c) && !c.synAcked && !(quiet && c.opener);
}

bool BeeBusTunnels::canSendData(const Channel& c, bool quiet) const {
    return !quiet && c.synAcked &&
           (c.state == BeeBusTunnelState::Open || c.state == BeeBusTunnelState::Closing) &&
           c.txSent < c.txLen && c.inflight < _window && usableWindow(c) > 0;
}

bool BeeBusTunnels::canSendFin(const Channel& c, bool quiet) const {
    return !quiet && c.state == BeeBusTunnelState::Closing && c.finWanted && !c.finSent &&
           c.synAcked && c.txSent == c.txLen && c.inflight < _window;
}

bool BeeBusTunnels::hasChannelWork(const Channel& c, bool quiet) const {
    if (c.state == BeeBusTunnelState::Free) return false;
    if ((c.ackDue || c.probeDue) && c.rcvSynced && !c.detached) return true;
    return canSendSyn(c, quiet) || canSendData(c, quiet) || canSendFin(c, quiet);
}

bool BeeBusTunnels::hasWork(bool quiet) const {
    if (_replyCount != 0) return true;
    for (uint8_t i = 0; i < _count; i++) {
        if (hasChannelWork(_channels[i], quiet)) return true;
    }
    return false;
}

// --- Timing ---

void BeeBusTunnels::tick(bool quiet) {
    for (uint8_t i = 0; i < _count; i++) {
        Channel& c = _channels[i];
        if (!isLive(c) || quiet) continue;

        if (somethingInFlight(c)) {
            c.probeTurns = 0;
            if (++c.turnsWaiting < _resendTurns) continue;
            c.turnsWaiting = 0;

            if (++c.retries > _retryLimit) {
                // Nothing acknowledged through every resend: the other end is
                // gone or cannot hear us. Except where all that is missing is
                // the acknowledgement of our CLOSE: every byte written was
                // delivered, which is what Closed promises.
                const bool delivered = c.synAcked && c.txLen == 0 && c.finWanted;
                end(c, delivered ? BeeBusTunnelState::Closed : BeeBusTunnelState::Failed);
                continue;
            }
            goBack(c);
            _retransmissions++;
            continue;
        }

        c.turnsWaiting = 0;

        // A shut window is reopened by the other end telling us so, and that
        // message is as losable as any other. Ask now and then while it stays
        // shut and there is something to send. Not counted against the
        // retries: a reader that is not reading is not a fault.
        if (c.synAcked && c.txSent < c.txLen && usableWindow(c) == 0) {
            if (++c.probeTurns >= _resendTurns) {
                c.probeTurns = 0;
                c.probeDue = true;
            }
        } else {
            c.probeTurns = 0;
        }
    }
}

void BeeBusTunnels::noteSegment(Channel& c, uint16_t end) {
    // The window caps inflight below the array's size, so this never overruns.
    c.segEnd[(uint8_t)((c.segHead + c.inflight) % BEEBUS_TUNNEL_WINDOW_MAX)] = end;
    c.inflight++;
}

void BeeBusTunnels::goBack(Channel& c) {
    c.txSent = 0;
    c.inflight = 0;
    c.segHead = 0;
    if (c.synSent && !c.synAcked) c.synDue = true;
    if (c.finSent && !c.finAcked) c.finSent = false;
}

void BeeBusTunnels::end(Channel& c, BeeBusTunnelState state) {
    c.state = state;
    c.probeDue = false;
    c.synDue = false;

    // Nothing more goes out for it but the acknowledgements a Closed tunnel
    // still owes the other end's CLOSE. What was received stays to be read.
    c.txLen = 0;
    c.txSent = 0;
    c.inflight = 0;
    c.segHead = 0;
    if (state != BeeBusTunnelState::Closed) {
        c.detached = true;
        c.ackDue = false;
    }
}

// --- Building ---

uint16_t BeeBusTunnels::fitWire(const Channel& c, uint16_t offset, uint16_t n, uint16_t room) const {
    if (_bufferBytes == 0) return 0;
    uint16_t from = (uint16_t)((c.txHead + offset) % _bufferBytes);
    uint16_t cost = 0;
    for (uint16_t i = 0; i < n; i++) {
        const uint8_t b = c.tx[from];
        const uint16_t one = (b == BEEBUS_FLAG || b == BEEBUS_ESC) ? 2 : 1;
        if ((uint32_t)cost + one > room) return i;
        cost = (uint16_t)(cost + one);
        from = (uint16_t)(from + 1 == _bufferBytes ? 0 : from + 1);
    }
    return n;
}

bool BeeBusTunnels::emit(uint8_t* buffer, uint16_t& pos, uint16_t limit, uint16_t& wireRoom,
                         Channel& c, uint8_t kind, uint16_t seq, uint16_t dataOffset,
                         uint16_t dataLength, const uint8_t* extra, uint16_t extraLength) {
    const uint16_t sectionLength =
        (uint16_t)(1 + BEEBUS_TUNNEL_HDR_BYTES + dataLength + extraLength);
    if (sectionLength > BEEBUS_SECTION_MAX_LEN || (uint32_t)pos + 2u + sectionLength > limit) {
        return false;
    }

    bb_packBE16(&buffer[pos],
                (uint16_t)(((uint16_t)BEEBUS_PDU_TUNNEL << BEEBUS_SECTION_PDU_SHIFT) | sectionLength));
    uint16_t at = (uint16_t)(pos + 2);
    buffer[at++] = c.peer;
    buffer[at++] = c.chan;
    buffer[at++] = (uint8_t)(kind | (c.opener ? BEEBUS_TUN_F_OPENER : 0));
    bb_packBE16(&buffer[at], seq);
    at = (uint16_t)(at + 2);
    bb_packBE16(&buffer[at], c.rcvSynced ? c.rcvNext : 0);
    at = (uint16_t)(at + 2);
    const uint16_t window = advertised(c);
    bb_packBE16(&buffer[at], window);
    at = (uint16_t)(at + 2);

    // The bytes from the send buffer, which wraps.
    uint16_t from = (uint16_t)((c.txHead + dataOffset) % (_bufferBytes ? _bufferBytes : 1));
    for (uint16_t done = 0; done < dataLength;) {
        const uint16_t run = (uint16_t)(_bufferBytes - from < dataLength - done ? _bufferBytes - from
                                                                               : dataLength - done);
        memcpy(&buffer[at], c.tx + from, run);
        at = (uint16_t)(at + run);
        done = (uint16_t)(done + run);
        from = (uint16_t)((from + run) % _bufferBytes);
    }
    if (extraLength != 0) {
        memcpy(&buffer[at], extra, extraLength);
        at = (uint16_t)(at + extraLength);
    }
    const uint16_t cost = BeeBusFrame::wireCost(&buffer[pos], (uint16_t)(at - pos));
    if (cost > wireRoom) return false;   // Written past pos, but not taken
    wireRoom = (uint16_t)(wireRoom - cost);
    pos = at;

    // Every section carries the acknowledgement, so whatever was owed has gone.
    c.ackDue = false;
    if (c.rcvSynced) c.lastAdvertised = window;
    return true;
}

uint16_t BeeBusTunnels::appendSections(uint8_t* buffer, uint16_t& pos, uint16_t limit,
                                       uint16_t& wireRoom, bool quiet) {
    uint16_t appended = 0;

    // Answers for tunnels that are not ours first: they are small, and each is
    // somebody else's tunnel waiting to be told.
    while (_replyCount > 0) {
        const Reply& r = _replies[0];
        const uint16_t sectionLength = (uint16_t)(1 + BEEBUS_TUNNEL_HDR_BYTES +
                                                  ((r.kind & BEEBUS_TUN_KIND_MASK) == BEEBUS_TUN_REFUSE ? 1 : 0));
        if ((uint32_t)pos + 2u + sectionLength > limit) return appended;
        bb_packBE16(&buffer[pos],
                    (uint16_t)(((uint16_t)BEEBUS_PDU_TUNNEL << BEEBUS_SECTION_PDU_SHIFT) | sectionLength));
        uint16_t at = (uint16_t)(pos + 2);
        buffer[at++] = r.peer;
        buffer[at++] = r.chan;
        buffer[at++] = r.kind;
        bb_packBE16(&buffer[at], 0);
        bb_packBE16(&buffer[at + 2], r.ack);
        bb_packBE16(&buffer[at + 4], 0);
        at = (uint16_t)(at + 6);
        if ((r.kind & BEEBUS_TUN_KIND_MASK) == BEEBUS_TUN_REFUSE) buffer[at++] = r.reason;
        const uint16_t cost = BeeBusFrame::wireCost(&buffer[pos], (uint16_t)(at - pos));
        if (cost > wireRoom) return appended;
        wireRoom = (uint16_t)(wireRoom - cost);
        pos = at;
        appended++;
        for (uint8_t i = 1; i < _replyCount; i++) _replies[i - 1] = _replies[i];
        _replyCount--;
    }

    // Channels in turn, starting one further along each frame, so one busy
    // tunnel cannot keep the others out of a frame it fills.
    bool full = false;
    for (uint8_t k = 0; k < _count && !full; k++) {
        Channel& c = _channels[(uint8_t)((_next + k) % _count)];
        if (c.state == BeeBusTunnelState::Free) continue;

        if (canSendSyn(c, quiet)) {
            // OPEN carries the purpose, and both carry the sender's session:
            // which instance of the node this tunnel is with (see receive).
            const uint8_t kind = c.opener ? BEEBUS_TUN_OPEN : BEEBUS_TUN_OPEN_OK;
            uint8_t extra[3];
            uint16_t extraLength = 0;
            if (c.opener) extra[extraLength++] = c.purpose;
            bb_packBE16(&extra[extraLength], _protocol.session());
            extraLength = (uint16_t)(extraLength + 2);
            if (!emit(buffer, pos, limit, wireRoom, c, kind, c.isn, 0, 0, extra, extraLength)) {
                full = true;
                break;
            }
            c.synDue = false;
            c.synSent = true;
            if (seqDiff((uint16_t)(c.isn + 1), c.sndMax) > 0) c.sndMax = (uint16_t)(c.isn + 1);
            appended++;
        }

        while (canSendData(c, quiet)) {
            const uint16_t overhead = (uint16_t)(2 + 1 + BEEBUS_TUNNEL_HDR_BYTES);
            if ((uint32_t)pos + overhead >= limit) {
                full = true;
                break;
            }
            uint16_t n = (uint16_t)(limit - pos - overhead);
            const uint16_t pendingBytes = (uint16_t)(c.txLen - c.txSent);
            const uint16_t usable = usableWindow(c);
            if (n > BEEBUS_TUNNEL_SEGMENT_MAX) n = BEEBUS_TUNNEL_SEGMENT_MAX;
            if (n > pendingBytes) n = pendingBytes;
            if (n > usable) n = usable;
            // And what fits on the wire, escapes counted, after the section's
            // header and the acknowledgement fields escaped at worst.
            const uint16_t headWire = (uint16_t)(2 * overhead);
            n = fitWire(c, c.txSent, n, wireRoom > headWire ? (uint16_t)(wireRoom - headWire) : 0);

            // The end of a frame is no place for a scrap of a segment that the
            // next frame would carry whole.
            const uint16_t worth = pendingBytes < BEEBUS_TUNNEL_SEGMENT_MIN ? pendingBytes
                                                                            : BEEBUS_TUNNEL_SEGMENT_MIN;
            if (n < worth && n < usable) {
                full = true;
                break;
            }

            const uint16_t seq = (uint16_t)(c.txBase + c.txSent);
            if (!emit(buffer, pos, limit, wireRoom, c, BEEBUS_TUN_DATA, seq, c.txSent, n, nullptr, 0)) {
                full = true;
                break;
            }
            c.txSent = (uint16_t)(c.txSent + n);
            const uint16_t end = (uint16_t)(seq + n);
            noteSegment(c, end);
            if (seqDiff(end, c.sndMax) > 0) c.sndMax = end;
            appended++;
        }
        if (full) break;

        if (canSendFin(c, quiet)) {
            const uint16_t finSeq = (uint16_t)(c.txBase + c.txLen);
            if (!emit(buffer, pos, limit, wireRoom, c, BEEBUS_TUN_CLOSE, finSeq, 0, 0, nullptr, 0)) {
                full = true;
                break;
            }
            c.finSent = true;
            noteSegment(c, (uint16_t)(finSeq + 1));
            if (seqDiff((uint16_t)(finSeq + 1), c.sndMax) > 0) c.sndMax = (uint16_t)(finSeq + 1);
            appended++;
        }

        // An acknowledgement nothing above carried, or a question for a shut
        // window: a DATA section with no data.
        if ((c.ackDue || c.probeDue) && c.rcvSynced && !c.detached) {
            const uint8_t kind = (uint8_t)(BEEBUS_TUN_DATA | (c.probeDue ? BEEBUS_TUN_F_ACKREQ : 0));
            if (!emit(buffer, pos, limit, wireRoom, c, kind, (uint16_t)(c.txBase + c.txSent), 0, 0, nullptr,
                      0)) {
                full = true;
                break;
            }
            c.probeDue = false;
            appended++;
        } else if (!c.rcvSynced) {
            c.ackDue = false;
        }
    }

    if (_count != 0) _next = (uint8_t)((_next + 1) % _count);
    return appended;
}

void BeeBusTunnels::queueReply(uint8_t peer, uint8_t chan, uint8_t kind, uint16_t ack,
                               uint8_t reason) {
    for (uint8_t i = 0; i < _replyCount; i++) {
        const Reply& r = _replies[i];
        if (r.peer == peer && r.chan == chan && r.kind == kind) return;   // Said once is enough
    }
    if (_replyCount >= MAX_REPLIES) return;
    _replies[_replyCount++] = Reply{peer, chan, kind, ack, reason};
}

// --- Receiving ---

void BeeBusTunnels::maybeAdvertise(Channel& c) {
    // A reader that has made room says so once the room is worth a segment,
    // not for every byte taken: a window reopened a byte at a time fills the
    // ring with sections carrying a byte each.
    if (!c.rcvSynced || c.detached) return;
    uint16_t threshold = (uint16_t)(_bufferBytes / 4);
    if (threshold > BEEBUS_TUNNEL_SEGMENT_MAX) threshold = BEEBUS_TUNNEL_SEGMENT_MAX;
    if ((uint32_t)advertised(c) >= (uint32_t)c.lastAdvertised + threshold) c.ackDue = true;
}

void BeeBusTunnels::acceptAck(Channel& c, uint16_t ack, uint16_t win) {
    if (!c.synSent) return;

    // Anything from before what is already acknowledged, or past anything ever
    // sent, belongs to some other exchange and says nothing about this one.
    const uint16_t oldest = una(c);
    const int16_t advance = seqDiff(ack, oldest);
    if (advance < 0 || seqDiff(ack, c.sndMax) > 0) return;

    if (advance > 0) {
        if (!c.synAcked && seqDiff(ack, c.isn) >= 1) c.synAcked = true;

        if (c.synAcked) {
            int16_t bytes = seqDiff(ack, c.txBase);
            if (bytes > (int16_t)c.txLen) bytes = (int16_t)c.txLen;
            if (bytes > 0) {
                const uint16_t n = (uint16_t)bytes;
                c.txHead = (uint16_t)((c.txHead + n) % _bufferBytes);
                c.txLen = (uint16_t)(c.txLen - n);
                c.txBase = (uint16_t)(c.txBase + n);
                c.txSent = c.txSent > n ? (uint16_t)(c.txSent - n) : 0;
            }
            // The CLOSE is the sequence number after the last byte. Nothing
            // past what was sent is ever acknowledged, so an acknowledgement
            // beyond the last byte is of the CLOSE, however many times it went.
            if (c.finWanted && c.txLen == 0 && seqDiff(ack, c.txBase) >= 1) c.finAcked = true;
        }

        // Segments wholly acknowledged leave the window. One the other end took
        // only part of (its buffer filled) stays in it until the rest is.
        while (c.inflight > 0 && seqDiff(c.segEnd[c.segHead], ack) <= 0) {
            c.segHead = (uint8_t)((c.segHead + 1) % BEEBUS_TUNNEL_WINDOW_MAX);
            c.inflight--;
        }

        c.retries = 0;
        c.turnsWaiting = 0;

        if (c.finAcked && c.state == BeeBusTunnelState::Closing) {
            end(c, BeeBusTunnelState::Closed);
        }
    }

    c.peerLimit = (uint16_t)(ack + win);
    c.limitKnown = true;
}

void BeeBusTunnels::takeData(Channel& c, uint16_t seq, const uint8_t* data, uint16_t length) {
    c.ackDue = true;
    if (c.state != BeeBusTunnelState::Open && c.state != BeeBusTunnelState::Closing) return;

    // Only the next bytes in order. A segment from beyond a gap follows a lost
    // one, and the acknowledgement this sends is what brings the gap back.
    const int16_t offset = seqDiff(c.rcvNext, seq);
    if (offset < 0 || offset >= (int16_t)length) return;

    uint16_t n = (uint16_t)(length - (uint16_t)offset);
    const uint16_t room = (uint16_t)(_bufferBytes - c.rxLen);
    if (n > room) n = room;

    uint16_t at = (uint16_t)((c.rxHead + c.rxLen) % _bufferBytes);
    const uint8_t* from = data + offset;
    for (uint16_t done = 0; done < n;) {
        const uint16_t run = (uint16_t)(_bufferBytes - at < n - done ? _bufferBytes - at : n - done);
        memcpy(c.rx + at, from + done, run);
        done = (uint16_t)(done + run);
        at = (uint16_t)((at + run) % _bufferBytes);
    }
    c.rxLen = (uint16_t)(c.rxLen + n);
    c.rcvNext = (uint16_t)(c.rcvNext + n);
}

void BeeBusTunnels::handleOpen(uint8_t src, uint8_t chan, uint16_t seq, const uint8_t* data,
                               uint16_t length) {
    Channel* known = find(src, chan, false);
    if (known != nullptr) {
        // Our OPEN_OK was lost, so the same OPEN came again: answer it again.
        if (known->rcvSynced && (uint16_t)(seq + 1) == known->rcvNext) {
            if (!known->synAcked && isLive(*known)) known->synDue = true;
            else known->ackDue = true;
            return;
        }
        // A new tunnel on a channel number we still hold: the old one is
        // over, whatever we thought, since its opener has moved on.
        if (isLive(*known)) end(*known, BeeBusTunnelState::Failed);
        known->detached = true;
    }

    if (!_openHandler) {
        queueReply(src, chan, BEEBUS_TUN_REFUSE, (uint16_t)(seq + 1), BEEBUS_TUN_REFUSED_NO_HANDLER);
        return;
    }
    const int handle = allocate();
    if (handle < 0) {
        queueReply(src, chan, BEEBUS_TUN_REFUSE, (uint16_t)(seq + 1), BEEBUS_TUN_REFUSED_NO_CHANNEL);
        return;
    }

    // Set up whole before the handler sees it, which may write to it at once.
    Channel& c = _channels[handle & 0xFF];
    c.state = BeeBusTunnelState::Open;
    c.peer = src;
    c.chan = chan;
    c.opener = false;
    c.purpose = length != 0 ? data[0] : 0;
    c.isn = newIsn();
    c.txBase = (uint16_t)(c.isn + 1);
    c.sndMax = c.isn;
    c.synDue = true;
    c.rcvNext = (uint16_t)(seq + 1);
    c.rcvSynced = true;
    c.lastAdvertised = advertised(c);

    // A copy, so a handler that installs another handler does not destroy the
    // one that is running.
    const BeeBusTunnelOpenHandler handler = _openHandler;
    const bool accepted = handler(handle, src, c.purpose);

    if (channel(handle) == nullptr) return;   // Released inside the handler
    if (!accepted) {
        c.state = BeeBusTunnelState::Free;
        c.gen = (uint8_t)((c.gen % 127) + 1);
        queueReply(src, chan, BEEBUS_TUN_REFUSE, (uint16_t)(seq + 1), BEEBUS_TUN_REFUSED_BY_PEER);
    }
}

void BeeBusTunnels::receive(uint8_t srcNodeID, const uint8_t* pdu, uint16_t length) {
    if (pdu == nullptr || length < BEEBUS_TUNNEL_HDR_BYTES) return;

    const uint8_t chan = pdu[0];
    const uint8_t kindByte = pdu[1];
    const uint8_t kind = (uint8_t)(kindByte & BEEBUS_TUN_KIND_MASK);
    const bool senderOpened = (kindByte & BEEBUS_TUN_F_OPENER) != 0;
    const uint16_t seq = bb_unpackBE16(&pdu[2]);
    const uint16_t ack = bb_unpackBE16(&pdu[4]);
    const uint16_t win = bb_unpackBE16(&pdu[6]);
    const uint8_t* data = pdu + BEEBUS_TUNNEL_HDR_BYTES;
    const uint16_t dataLength = (uint16_t)(length - BEEBUS_TUNNEL_HDR_BYTES);

    // Our answer to whatever arrives is from the other end of it.
    const uint8_t ourSide = senderOpened ? 0 : BEEBUS_TUN_F_OPENER;

    // An OPEN or OPEN_OK says which instance of the node sent it. A new one
    // is a restart, and what the old one held (its tunnels, its subscriptions)
    // goes now, before this tunnel is set up with the new one. Learnt here
    // rather than waited for from the node's own announcement: a gateway opens
    // a tunnel to a node the moment it is back, and that announcement, coming
    // after, would end the new tunnel along with the old ones.
    if (kind == BEEBUS_TUN_OPEN || kind == BEEBUS_TUN_OPEN_OK) {
        const uint16_t sessionAt = kind == BEEBUS_TUN_OPEN ? 1 : 0;
        if (dataLength >= sessionAt + 2) {
            _protocol.notePeerSession(srcNodeID, bb_unpackBE16(&data[sessionAt]));
        }
    }

    if (kind == BEEBUS_TUN_OPEN) {
        if (!senderOpened) return;   // Only an opener opens
        if (_count == 0) {
            queueReply(srcNodeID, chan, BEEBUS_TUN_REFUSE, (uint16_t)(seq + 1),
                       BEEBUS_TUN_REFUSED_NO_CHANNEL);
            return;
        }
        handleOpen(srcNodeID, chan, seq, data, dataLength);
        return;
    }

    Channel* c = find(srcNodeID, chan, !senderOpened);
    if (c == nullptr) {
        // Nothing here by that name. A RESET tells the other end so, which
        // ends its retrying at once; a RESET or REFUSE is never answered, or
        // two nodes that have both forgotten a tunnel would argue for ever.
        if (kind != BEEBUS_TUN_RESET && kind != BEEBUS_TUN_REFUSE) {
            queueReply(srcNodeID, chan, (uint8_t)(BEEBUS_TUN_RESET | ourSide), seq, 0);
        }
        return;
    }

    switch (kind) {
        case BEEBUS_TUN_OPEN_OK: {
            if (!c->opener) return;
            if (!c->synAcked) {
                if (!isLive(*c) || ack != (uint16_t)(c->isn + 1)) return;   // Not our OPEN
                c->rcvNext = (uint16_t)(seq + 1);
                c->rcvSynced = true;
                acceptAck(*c, ack, win);
                if (c->state == BeeBusTunnelState::Opening) c->state = BeeBusTunnelState::Open;
            }
            // Acknowledged now, or again when our acknowledgement was lost.
            c->ackDue = true;
            return;
        }

        case BEEBUS_TUN_REFUSE: {
            if (!c->opener || c->synAcked || !isLive(*c)) return;
            if (ack != (uint16_t)(c->isn + 1)) return;
            c->refuseReason = dataLength != 0 ? data[0] : BEEBUS_TUN_REFUSED_BY_PEER;
            end(*c, BeeBusTunnelState::Refused);
            return;
        }

        case BEEBUS_TUN_RESET: {
            if (!isLive(*c)) {
                c->detached = true;
                return;
            }
            // Everything written had been delivered and only our CLOSE was
            // outstanding: the other end has let go after taking it all.
            const bool delivered = c->synAcked && c->txLen == 0 && c->finWanted;
            end(*c, delivered ? BeeBusTunnelState::Closed : BeeBusTunnelState::Failed);
            c->detached = true;
            return;
        }

        case BEEBUS_TUN_DATA:
        case BEEBUS_TUN_CLOSE: {
            if (!c->rcvSynced) return;   // An opener not yet answered has nothing to match
            acceptAck(*c, ack, win);

            if (kind == BEEBUS_TUN_DATA) {
                if (dataLength != 0) {
                    takeData(*c, seq, data, dataLength);
                } else if (kindByte & BEEBUS_TUN_F_ACKREQ) {
                    c->ackDue = true;
                }
                return;
            }

            // CLOSE: the other end has sent everything and wants nothing more.
            c->ackDue = true;
            if (c->peerFin || seq != c->rcvNext) return;   // Again, or ahead of a gap
            c->rcvNext = (uint16_t)(c->rcvNext + 1);
            c->peerFin = true;
            if (isLive(*c)) {
                // A full close: what this end had not yet delivered is not
                // wanted any more, and what it received stays to be read.
                end(*c, BeeBusTunnelState::Closed);
            }
            return;
        }

        default:
            return;   // A kind this build does not know
    }
}

// --- The protocol's side ---

void BeeBusTunnels::peerLost(uint8_t node) {
    for (uint8_t i = 0; i < _count; i++) {
        Channel& c = _channels[i];
        if (c.state == BeeBusTunnelState::Free || c.peer != node) continue;
        if (isLive(c)) end(c, BeeBusTunnelState::Failed);
        c.detached = true;
        c.ackDue = false;
    }
    for (uint8_t i = 0; i < _replyCount;) {
        if (_replies[i].peer == node) {
            for (uint8_t j = (uint8_t)(i + 1); j < _replyCount; j++) _replies[j - 1] = _replies[j];
            _replyCount--;
        } else {
            i++;
        }
    }
}

void BeeBusTunnels::peerRestarted(uint8_t node) {
    // As if lost, except for our own OPENs not yet answered: those were sent
    // to whoever has the address now, and the new instance answers them.
    for (uint8_t i = 0; i < _count; i++) {
        Channel& c = _channels[i];
        if (c.state == BeeBusTunnelState::Free || c.peer != node) continue;
        if (c.opener && !c.synAcked && c.state == BeeBusTunnelState::Opening) continue;
        if (isLive(c)) end(c, BeeBusTunnelState::Failed);
        c.detached = true;
        c.ackDue = false;
    }
    for (uint8_t i = 0; i < _replyCount;) {
        if (_replies[i].peer == node) {
            for (uint8_t j = (uint8_t)(i + 1); j < _replyCount; j++) _replies[j - 1] = _replies[j];
            _replyCount--;
        } else {
            i++;
        }
    }
}

void BeeBusTunnels::failAll() {
    for (uint8_t i = 0; i < _count; i++) {
        Channel& c = _channels[i];
        if (c.state == BeeBusTunnelState::Free) continue;
        if (isLive(c)) end(c, BeeBusTunnelState::Failed);
        c.detached = true;
        c.ackDue = false;
    }
    _replyCount = 0;
}
