#pragma once
#include "BeeBusPlatform.h"
#include "BeeBusTypes.h"
#include "BeeBusConfig.h"

#include <functional>

// --- Tunnels: a reliable, ordered byte stream between two members ---
//
// A tunnel carries bytes that mean nothing to the ring: a gateway relaying an
// engineering tool's session to a controller, a file, a firmware image. It is
// the one thing on BeeBus that is a stream rather than a value, so it has the
// machinery a stream needs and a value does not: sequence numbers, cumulative
// acknowledgements, retransmission and flow control. Everything else about it
// is the ring's: it rides in sections of the frame the sender transmits on its
// turn, every section of it is addressed like any other, and its timeouts are
// counted in the sender's own turns, which is to say in rotations.
//
// One tunnel section on the wire, after the section header and DEST:
//
//     CHAN u8 | KIND u8 | SEQ u16 | ACK u16 | WIN u16 | DATA...
//
//   CHAN   the channel, chosen by the node that opened the tunnel
//   KIND   low three bits: what the section is (below). 0x80 OPENER: the
//          sender is the end that opened the tunnel, so the two ends number
//          their channels independently and never collide. 0x40 ACKREQ: answer
//          with an acknowledgement even though this section carries no data.
//   SEQ    the sequence number of the first byte of DATA, or of the OPEN,
//          OPEN_OK or CLOSE the section is. Counts bytes, wrapping at 2^16.
//   ACK    the next sequence number the sender expects from the other end:
//          everything before it has arrived. Not meaningful on OPEN.
//   WIN    bytes the sender can still take beyond ACK, from the free space in
//          its receive buffer. The other end never sends past ACK + WIN.
//
// OPEN, OPEN_OK and CLOSE each take one sequence number, as SYN and FIN do in
// TCP, so they are acknowledged and retransmitted by the same rules as data.
#define BEEBUS_PDU_TUNNEL            2

#define BEEBUS_TUNNEL_HDR_BYTES      8

#define BEEBUS_TUN_KIND_MASK         0x07
#define BEEBUS_TUN_DATA              0   // Bytes, or none: an acknowledgement alone
#define BEEBUS_TUN_OPEN              1   // DATA: the purpose, then the sender's session (u16)
#define BEEBUS_TUN_OPEN_OK           2   // Accepted; DATA: the sender's session (u16)
#define BEEBUS_TUN_REFUSE            3   // DATA is one byte: why (BEEBUS_TUN_REFUSED_*)
#define BEEBUS_TUN_CLOSE             4   // Everything before SEQ was the last of it
#define BEEBUS_TUN_RESET             5   // No such tunnel here, or it was abandoned
#define BEEBUS_TUN_F_ACKREQ          0x40
#define BEEBUS_TUN_F_OPENER          0x80

// Why an OPEN was refused, the one byte a REFUSE carries.
#define BEEBUS_TUN_REFUSED_BY_PEER   0   // The application's handler said no
#define BEEBUS_TUN_REFUSED_NO_HANDLER 1  // Nothing on that node accepts tunnels
#define BEEBUS_TUN_REFUSED_NO_CHANNEL 2  // Every channel there is in use

// The most DATA one section can hold: the section's nine-bit length, less DEST
// and the tunnel header. A frame of the default size carries two.
#define BEEBUS_TUNNEL_SEGMENT_MAX    (BEEBUS_SECTION_MAX_LEN - 1 - BEEBUS_TUNNEL_HDR_BYTES)

// Bounds on the configuration. A sequence number is 16 bits and a stream's
// window must stay inside half of that, so a buffer is held to 16 KB.
#define BEEBUS_TUNNEL_CHANNELS_MAX   32
#define BEEBUS_TUNNEL_BUFFER_MIN     64
#define BEEBUS_TUNNEL_BUFFER_MAX     16384
#define BEEBUS_TUNNEL_WINDOW_MAX     16

// Defaults: a host has room for several sessions with generous buffers; a
// board for one or two, each holding a couple of frames' worth either way.
#if defined(BEEBUS_PLATFORM_ARDUINO)
#define BEEBUS_TUNNEL_CHANNELS       2
#define BEEBUS_TUNNEL_BUFFER         2048
#else
#define BEEBUS_TUNNEL_CHANNELS       4
#define BEEBUS_TUNNEL_BUFFER         4096
#endif
#define BEEBUS_TUNNEL_WINDOW         4

// BeeBusConfig::tunnelChannels set to this has no tunnels at all, and takes
// no memory for them.
#define BEEBUS_TUNNEL_NONE           255

// Own turns without an acknowledgement before what is outstanding is sent
// again. A segment sent on one turn is acknowledged on the receiver's turn,
// which comes round before ours does, so one turn is the round trip and two
// allow the acknowledgement itself a loss. Then how many such resends in a
// row, with nothing acknowledged between them, before the tunnel is Failed.
#define BEEBUS_ROTATIONS_TUNNEL_RESEND  2
#define BEEBUS_TUNNEL_RETRIES           8

// Values tunnelOpen() returns instead of a handle.
#define BEEBUS_TUNNEL_ERR_NO_CHANNEL    -1   // Every channel is in use
#define BEEBUS_TUNNEL_ERR_NOT_CONNECTED -2   // Not in a ring, or the peer is not in it
#define BEEBUS_TUNNEL_ERR_BAD_NODE      -3   // 0, 255, or this node itself
#define BEEBUS_TUNNEL_ERR_DISABLED      -4   // Not begun, or configured without tunnels

// Where a tunnel stands.
enum class BeeBusTunnelState : uint8_t {
    Free = 0,   // Not a tunnel: never opened, or released
    Opening,    // OPEN sent, waiting for the other end to accept
    Open,       // Both ways
    Closing,    // tunnelClose(): what was written is being delivered, then CLOSE
    Closed,     // Ended in order, by either end: everything written was delivered
    Refused,    // The other end said no (tunnelRefuseReason says why)
    Failed,     // The other end left the ring, reset it, or stopped acknowledging
};

inline const char* bb_tunnelStateName(BeeBusTunnelState state) {
    switch (state) {
        case BeeBusTunnelState::Free:    return "Free";
        case BeeBusTunnelState::Opening: return "Opening";
        case BeeBusTunnelState::Open:    return "Open";
        case BeeBusTunnelState::Closing: return "Closing";
        case BeeBusTunnelState::Closed:  return "Closed";
        case BeeBusTunnelState::Refused: return "Refused";
        case BeeBusTunnelState::Failed:  return "Failed";
    }
    return "Unknown";
}

// Whether a tunnel has ended. Its handle is still the application's: what is
// left to read can be read, and tunnelClose() or tunnelRelease() frees it.
inline bool bb_tunnelEnded(BeeBusTunnelState state) {
    return state == BeeBusTunnelState::Closed || state == BeeBusTunnelState::Refused ||
           state == BeeBusTunnelState::Failed;
}

// A peer asks to open a tunnel to this node. `handle` is already this node's
// end of it, usable from inside the handler; return true to accept, false to
// refuse (the opener sees Refused and the handle is freed). Without a handler
// every OPEN is refused.
typedef std::function<bool(int handle, uint8_t fromNode, uint8_t purpose)>
    BeeBusTunnelOpenHandler;

class BeeBusProtocol;

/**
 * BeeBusTunnels - every tunnel of one node: their buffers, taken once at
 * begin(), and the stream machinery. The protocol owns it; BeeBusIO puts its
 * sections in frames and hands it the ones that arrive.
 */
class BeeBusTunnels {
public:
    explicit BeeBusTunnels(BeeBusProtocol& protocol) : _protocol(protocol) {}
    ~BeeBusTunnels() { release(); }
    BeeBusTunnels(const BeeBusTunnels&) = delete;
    BeeBusTunnels& operator=(const BeeBusTunnels&) = delete;

    // Takes the channels and their buffers, once. The same sizes again keep
    // what is held. False when the memory is not there.
    bool configure(const BeeBusConfig& config);

    // Every tunnel gone, as a node starting afresh has none. Memory is kept.
    void reset();

    // --- The application's side (BeeBusAPI) ---
    int open(uint8_t node, uint8_t purpose);
    size_t write(int handle, const uint8_t* data, size_t length);
    size_t writable(int handle) const;
    size_t read(int handle, uint8_t* buffer, size_t max);
    size_t readable(int handle) const;
    BeeBusTunnelState state(int handle) const;
    uint8_t peer(int handle) const;
    uint8_t purpose(int handle) const;
    uint8_t refuseReason(int handle) const;
    void close(int handle);
    void releaseHandle(int handle);
    void onOpen(BeeBusTunnelOpenHandler handler) { _openHandler = handler; }
    BeeBusTunnelOpenHandler& openHandler() { return _openHandler; }

    // Counters, for a test or a status page.
    uint32_t retransmissions() const { return _retransmissions; }

    // --- The protocol's side ---

    // A peer left the ring or restarted: its tunnels fail now, not after the
    // retries run out.
    void peerLost(uint8_t node);

    // The node restarted (a new session): its tunnels with the old instance
    // fail, and OPENs of ours it had not answered wait for the new one.
    void peerRestarted(uint8_t node);

    // This node left the ring: every tunnel fails.
    void failAll();

    // Once per turn this node takes afresh. Counts the turns an
    // acknowledgement has been outstanding, and sends again once it is
    // overdue. A quiet node (bulk mode, someone else's transfer) counts
    // nothing: it is holding its data back, not losing it.
    void tick(bool quiet);

    // Whether the next frame has something of ours to carry. A quiet node
    // offers only what it owes: acknowledgements and answers.
    bool hasWork(bool quiet) const;

    // Appends tunnel sections at `pos`, up to `limit` (the CRC's two bytes are
    // already outside it) and to `wireRoom` bytes on the wire, escapes counted,
    // which it lessens by what it uses; returns how many went in. What is
    // appended is taken as sent: a frame that then fails to go out is a lost
    // frame, and is recovered as one.
    uint16_t appendSections(uint8_t* buffer, uint16_t& pos, uint16_t limit, uint16_t& wireRoom,
                            bool quiet);

    // One tunnel section addressed to this node, from DEST onward excluded.
    void receive(uint8_t srcNodeID, const uint8_t* pdu, uint16_t length);

    size_t heapBytes() const;

private:
    struct Channel {
        BeeBusTunnelState state = BeeBusTunnelState::Free;
        uint8_t peer = 0;
        uint8_t chan = 0;          // On the wire: the opener's number for it
        uint8_t purpose = 0;
        uint8_t refuseReason = 0;
        uint8_t gen = 1;           // Handle generation, so a stale handle misses
        bool opener = false;

        // Ended and no longer matched by anything arriving: a new tunnel on the
        // same channel number is a different tunnel.
        bool detached = false;

        // --- Sending ---
        uint8_t* tx = nullptr;     // Ring buffer of what is written and not acknowledged
        uint16_t txHead = 0;
        uint16_t txLen = 0;        // Bytes held, acknowledged or not yet sent
        uint16_t txSent = 0;       // Of those, how many have been sent
        uint16_t isn = 0;          // Our OPEN / OPEN_OK; data starts one after
        uint16_t txBase = 0;       // Sequence number of tx[txHead]
        uint16_t sndMax = 0;       // One past the highest sequence number sent
        uint16_t peerLimit = 0;    // The other end takes nothing at or past this
        bool limitKnown = false;
        bool synSent = false;
        bool synDue = true;        // OPEN or OPEN_OK to (re)send
        bool synAcked = false;
        bool finWanted = false;    // tunnelClose() asked for one
        bool finSent = false;
        bool finAcked = false;
        uint8_t inflight = 0;      // Segments sent and not acknowledged
        uint8_t segHead = 0;       // Where they end, oldest at segHead
        uint16_t segEnd[BEEBUS_TUNNEL_WINDOW_MAX] = {};
        uint8_t turnsWaiting = 0;  // Own turns an acknowledgement has been outstanding
        uint8_t retries = 0;       // Resends in a row with nothing acknowledged
        uint8_t probeTurns = 0;
        bool probeDue = false;     // Ask a peer whose window is shut whether it has opened

        // --- Receiving ---
        uint8_t* rx = nullptr;
        uint16_t rxHead = 0;
        uint16_t rxLen = 0;
        uint16_t rcvNext = 0;      // Next sequence number expected
        bool rcvSynced = false;    // rcvNext means something: the peer's OPEN or OPEN_OK arrived
        bool peerFin = false;
        uint16_t lastAdvertised = 0;
        bool ackDue = false;
    };

    // An answer that belongs to no tunnel of ours: a REFUSE, or a RESET for a
    // tunnel this node does not know. Held for the next frame; dropped when
    // full, since whoever provoked it sends again.
    struct Reply {
        uint8_t peer;
        uint8_t chan;
        uint8_t kind;      // With OPENER set or not, as it goes on the wire
        uint16_t ack;
        uint8_t reason;
    };
    static const uint8_t MAX_REPLIES = 8;

    BeeBusProtocol& _protocol;
    Channel* _channels = nullptr;
    uint8_t* _memory = nullptr;
    uint8_t _count = 0;
    uint16_t _bufferBytes = 0;
    uint8_t _window = BEEBUS_TUNNEL_WINDOW;
    uint8_t _resendTurns = BEEBUS_ROTATIONS_TUNNEL_RESEND;
    uint8_t _retryLimit = BEEBUS_TUNNEL_RETRIES;
    uint8_t _next = 0;             // Where the next frame starts, so channels share it
    uint16_t _isnCounter = 0;
    uint32_t _retransmissions = 0;
    Reply _replies[MAX_REPLIES];
    uint8_t _replyCount = 0;
    BeeBusTunnelOpenHandler _openHandler;

    void release();

    Channel* channel(int handle);
    const Channel* channel(int handle) const;
    int handleOf(uint8_t slot) const;
    Channel* find(uint8_t peer, uint8_t chan, bool opener);
    int allocate();
    void clearChannel(Channel& c);
    uint16_t newIsn();

    bool isLive(const Channel& c) const {
        return c.state == BeeBusTunnelState::Opening || c.state == BeeBusTunnelState::Open ||
               c.state == BeeBusTunnelState::Closing;
    }
    uint16_t una(const Channel& c) const;
    uint16_t advertised(const Channel& c) const;
    uint16_t usableWindow(const Channel& c) const;
    bool somethingInFlight(const Channel& c) const;
    bool canSendData(const Channel& c, bool quiet) const;
    bool canSendFin(const Channel& c, bool quiet) const;
    bool canSendSyn(const Channel& c, bool quiet) const;
    bool hasChannelWork(const Channel& c, bool quiet) const;

    void goBack(Channel& c);
    void noteSegment(Channel& c, uint16_t end);
    void end(Channel& c, BeeBusTunnelState state);
    void queueReply(uint8_t peer, uint8_t chan, uint8_t kind, uint16_t ack, uint8_t reason);
    void acceptAck(Channel& c, uint16_t ack, uint16_t win);
    void takeData(Channel& c, uint16_t seq, const uint8_t* data, uint16_t length);
    void handleOpen(uint8_t src, uint8_t chan, uint16_t seq, const uint8_t* data,
                    uint16_t length);
    void maybeAdvertise(Channel& c);

    // Writes one section. False, with pos unchanged, when it does not fit.
    bool emit(uint8_t* buffer, uint16_t& pos, uint16_t limit, uint16_t& wireRoom, Channel& c,
              uint8_t kind, uint16_t seq, uint16_t dataOffset, uint16_t dataLength,
              const uint8_t* extra, uint16_t extraLength);
    // How many of the `n` bytes at `offset` in c's send buffer fit in `room`
    // bytes on the wire, escapes counted.
    uint16_t fitWire(const Channel& c, uint16_t offset, uint16_t n, uint16_t room) const;
};
