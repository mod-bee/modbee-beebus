#pragma once
#include "BeeBusGlobal.h"

// Forward declarations
class BeeBusProtocol;

// --- Statistics structure ---
struct BeeBusIOStats {
    uint32_t framesReceived = 0;
    uint32_t framesSent = 0;
    uint32_t crcErrors = 0;
    uint32_t framingErrors = 0;
    uint32_t bufferOverflows = 0;

    // Bytes dropped while hunting for a frame start. Sustained growth means
    // line noise, a floating bus, or a baud rate mismatch.
    uint32_t noiseBytesDiscarded = 0;

    // Times an oversized partial frame was abandoned to resynchronise.
    uint32_t resyncs = 0;
};

/**
 * BeeBusIO - moves frames between the protocol and the transport: assembles
 * and checks arriving frames, dispatches their sections, and builds and sends
 * outgoing ones.
 */
class BeeBusIO {
public:
    // --- Constructor and destructor ---
    BeeBusIO(BeeBusProtocol& protocol);
    ~BeeBusIO();

    // --- Initialization ---
    bool begin(BeeBusTransport* transport);

    // --- Main processing ---
    void processIncoming();

    // --- Frame transmission ---
    // Hands the token to successorID, carrying whatever else the header says.
    bool sendTokenFrame(const BeeBusHeader& header);

    // The same, with any queued operations and responses packed in behind it.
    // Falls back to a header-only frame when nothing fits.
    bool sendDataFrame(const BeeBusHeader& header);

    // Writes one section at pos: the PDU of `req` (an operation's request when
    // `op` is given, else a response), the acknowledgement ID when asked for,
    // and the backfilled length. False, with pos unchanged, when it does not
    // fit, which ends the frame.
    bool appendSection(uint8_t* buffer, uint16_t& pos, uint8_t pduType, uint8_t destNodeID,
                       const BeeBusModbusRequest& req, const BeeBusPendingModbusOp* op,
                       bool wantsAck, uint16_t opId);

    bool sendJoinRequestFrame(uint8_t srcNodeID);
    bool sendDepartureFrame(uint8_t srcNodeID);

    // Asks to join, with this node's ID, into the gap a frame has just left
    // behind. Refuses unless the first byte can still land inside that gap,
    // since a gap is only mutual exclusion for as long as everybody is still
    // in it.
    bool requestJoin(uint8_t srcNodeID);

    // --- Measured bus timing ---

    // What one byte costs on this bus, in microseconds, or zero before that is
    // known from either source. The stated line rate where the transport knows
    // it, and the measurement otherwise, which is the same order lineByteTimeUs
    // applies: two accessors answering the same question differently is how a
    // joining node ends up sizing its answer slot against one figure while the
    // ring sizes the window it answers in against another.
    uint16_t byteTimeUs() const {
        const bb_time_t line = lineByteTimeUs();
        return line > BEEBUS_BYTE_TIME_MAX_US ? (uint16_t)BEEBUS_BYTE_TIME_MAX_US
                                              : (uint16_t)line;
    }

    // The measurement alone, ignoring anything the transport states. For
    // reporting what the bus was observed to do, not for deriving timing from.
    uint16_t measuredByteTimeUs() const { return _byteTimeUs; }

    // Silence this node leaves before transmitting. The configured gap is a
    // minimum the bus may raise, never lower: one byte must fit inside it, or
    // a node transmits over a frame whose first byte has not arrived yet.
    bb_time_t effectiveGapUs() const;
    bb_time_t lineByteTimeUs() const;

    // The configured silence after every frame that comes before the gap
    // (BeeBusConfig::answerGap), and whether the bus is still inside it.
    bb_time_t answerGapUs() const;
    bool inAnswerGap() const { return silenceUs() < answerGapUs(); }

    // Microseconds since the last byte arrived.
    bb_time_t silenceUs() const;

    // How long the last frame this node sent occupies the line, in
    // milliseconds rounded up; zero where the line rate is unknown. A write
    // returns once the bytes are queued, not once they are out, so a timer
    // started at the write has this much of the line still to wait out before
    // anyone can answer. A full frame at 115200 baud is most of 100 ms.
    bb_time_t lastTxAirMs() const { return _lastTxAirMs; }

    // The longest any frame can occupy the line, in milliseconds rounded up.
    bb_time_t maxFrameAirMs() const;

    // The longest a frame of the size this segment is configured for
    // (frameCeiling) costs the link, in milliseconds rounded up.
    bb_time_t ceilingFrameMs() const;

    // --- What the link really carries ---
    //
    // What one byte costs the link before anyone can answer it, in
    // microseconds: the line's byte time, or more where the link carries bytes
    // slower than its serial side, as a transparent radio modem whose air is
    // slower does. Measured by the protocol from the hops it hears (see
    // BeeBusRateFit) and handed in here; never below the line's.
    bb_time_t carriedByteTimeUs() const;
    void setCarriedByteTimeUs(uint32_t measuredUs);   // Once it has been measured

    // The extra cost per byte measured, in nanoseconds; zero on a wire.
    uint32_t carriedExcessNs() const { return _excessNs; }

    // Bytes on the wire of the last frame this node sent.
    uint16_t lastTxWireLen() const { return _lastTxWireLen; }

    // The largest frame the next build may make, in bytes on the wire (escapes,
    // CRC and both flags counted), and the slow start behind it: a pass
    // answered first time after a frame of `wireLen` bytes lets the cap grow;
    // one that needed a retry makes it shrink. It grows only once what a byte
    // costs has been measured, since every allowance for a larger frame is
    // priced with that cost and until then would be priced at the line's.
    // frameCeiling() is the configured maxFrameBytes, which no frame passes:
    // a radio modem with a packet limit loses what is longer, and nothing on
    // the bus can measure that.
    uint16_t frameLimit() const;
    uint16_t frameCap() const { return _frameCap; }
    uint16_t frameCeiling() const;

    // The longest frame to allow for from anyone, in bytes on the wire: this
    // node's own cap, or the longest heard on this segment where that is more.
    // Each member's cap is its own, so one that only passes the token stays at
    // the start while its neighbour sends frames many times that.
    uint16_t longestFrame() const;
    void notePassAfterFrame(uint16_t wireLen, bool firstTime);

    // A frame is arriving right now: an opening flag has been seen, bytes have
    // followed it and they are still coming. What it is is not known until its
    // closing flag, so a timer that something on the wire may satisfy waits
    // for that rather than expiring in the middle of the answer.
    bool receivingFrame() const;

    // --- Statistics ---
    void resetStatistics();
    BeeBusIOStats getStatistics();
    void incrementFrameReceived();
    void incrementFrameSent();
    void incrementCrcError();
    void incrementFramingError();
    void incrementBufferOverflow();

    // Whether anything arrived during the last processIncoming(), which is how
    // a node about to start a ring of its own tells that somebody else is
    // already talking.
    bool _rxAvailable;

private:
    BeeBusProtocol& _protocol;
    BeeBusTransport* _transport;

    // Last bus activity in microseconds. Scaling the
    // millisecond stamp instead would overflow 32 bits after ~72 minutes.
    bb_time_t _lastBusActivityUs;

    // CRC and length of the last frame this node transmitted, so a transport
    // that loops its own output back is not mistaken for another node using
    // our address. Half-duplex RS485 usually does not echo; a socket, a
    // hardware loopback or a repeater does.
    uint16_t _lastTxCrc;
    uint16_t _lastTxLen;
    bb_time_t _lastTxAt;
    bb_time_t _lastTxAirMs = 0;
    uint16_t _lastTxWireLen = 0;

    // The frame arriving: when its first byte came, its latest, the longest
    // silence inside it, and its bytes on the wire.
    bb_time_t _frameFirstUs = 0;
    bb_time_t _lastByteUs = 0;
    bb_time_t _frameLongestGapUs = 0;
    uint16_t _frameWireBytes = 0;
    void noteFrameByte(bb_time_t arrivedUs);
    void noteFrameEnd(bb_time_t& spanUs, uint16_t& wireBytes);

    // The longest silence inside each of the last few frames. A link that hands
    // frames out a packet at a time leaves the air time of a packet between two
    // bursts of one frame; a frame is still arriving for as long as that.
    bb_time_t _inFrameGapsUs[BEEBUS_BYTE_TIME_WINDOW] = {};
    uint8_t _inFrameGapNext = 0;

    // What a byte costs the link beyond the line, from the protocol's fit of
    // the hops it hears (setCarriedByteTimeUs).
    uint32_t _excessNs = 0;
    bool _byteCostMeasured = false;
    bb_time_t _processingSpanUs = 0;
    uint16_t _processingWireBytes = 0;
    bb_time_t frameAirMs() const;
    uint16_t _frameCap = BEEBUS_FRAME_START_BYTES;
    uint16_t _longestHeard = 0;   // Bytes on the wire, spoiled frames included

    // What the frame being built may reach. Set at the start of a build; a
    // first section too large for it is let through alone, up to the
    // ceiling. _buildLimit bounds the bytes before escaping (never more than
    // on the wire), _wireLimit the bytes on the wire, of which _wireUsed are
    // spoken for: the opening flag and everything appended so far.
    uint16_t _buildLimit = BEEBUS_MAX_TX_BUFFER;
    uint16_t _wireLimit = BEEBUS_MAX_TX_BUFFER;
    uint16_t _wireUsed = 0;
    // Charges buffer[from, to) to the frame on the wire, plus `extra` for bytes
    // not yet final; false, charging nothing, when the frame would pass
    // _wireLimit with its CRC and closing flag still to come.
    bool takeWire(const uint8_t* buffer, uint16_t from, uint16_t to, uint16_t extra);
    uint16_t wireRoom() const;

    // Set when a frame has been received and acted on, cleared by whoever acts
    // on the gap it left behind.
    bool _frameCompleted;

    // Byte timing, measured from the spacing of arrivals rather than from any
    // frame. A line clocks its bytes out evenly whatever they turn out to
    // mean, so a run of even arrivals is the rate however it is framed: a
    // collision wreck is timed as readily as a good frame, which is the only
    // evidence available to a node hearing nothing but wrecks.
    //
    // Frame boundaries are deliberately not used. Bytes are read a bounded
    // number at a time, so a frame drained out of a backlog spans this node's
    // own read pacing and not the bus at all.
    bb_time_t _runLastUs;
    bb_time_t _runSpanUs;
    bb_time_t _runMinDeltaUs;
    bb_time_t _runMaxDeltaUs;
    uint16_t _runBytes;

    // The lowest mean across the last BEEBUS_BYTE_TIME_WINDOW closed runs, and
    // the runs it is taken from. Recomputed when a run closes, so a line that
    // slows down carries the figure up with it once the fast runs have aged
    // out of the window.
    uint16_t _byteTimeUs;
    uint16_t _byteTimeRuns[BEEBUS_BYTE_TIME_WINDOW];
    uint8_t _byteTimeNext;
    uint8_t _byteTimeCount;

    // Folds one closed run's mean in and takes the window's minimum.
    void noteByteTime(uint16_t meanUs);

    // Adds one arrival to the run in progress, and closes a run off when the
    // bus falls silent or the run stops looking like one transmission.
    void noteArrival(bb_time_t arrivedUs);
    void closeRun();

    // Whether an incoming frame is our own transmission coming back.
    bool isOwnEcho(const uint8_t* buffer, uint16_t length) const;

    // --- Receive buffers ---

    // Primary receive buffer (continuously filled)
    uint8_t _primaryRxBuffer[BEEBUS_MAX_RX_BUFFER];
    uint16_t _primaryRxPos;

    // Frame assembly state. Bytes only accumulate between two FLAGs, and an
    // ESC applies to the byte that follows it.
    bool _inFrame;
    bool _escapePending;

    // Escaped frame staged for transmission. Worst case every body byte needs
    // escaping, plus the two flags.
    uint8_t _txWireBuffer[BEEBUS_MAX_WIRE_FRAME];

    // The frame being assembled, before escaping. A member rather than a heap
    // allocation per frame: a node passes the token thousands of times an hour
    // for years, and an allocate/free of half a kilobyte on that path is how a
    // long-running embedded node fragments its heap. Same bytes either way.
    uint8_t _txFrameBuffer[BEEBUS_MAX_TX_BUFFER];

    // The frame being processed: the queue slot it was assembled into, read in
    // place. Nothing assembles a frame while one is being processed, so the
    // slot cannot change underneath it, and a copy would cost a whole frame's
    // worth of RAM for nothing.
    const uint8_t* _processingBuffer;
    uint16_t _processingBufferLen;

    // Frame extraction queue
    struct CompleteFrame {
        uint8_t data[BEEBUS_MAX_RX_BUFFER];
        uint16_t length;
        bb_time_t spanUs;     // First byte to last, as it arrived
        uint16_t wireBytes;   // As it arrived, escapes and all
    };

    // The topic PDU being handled, decoded here rather than on the stack.
    BeeBusTopicPdu _topicPdu;

    // A ring of frames waiting to be processed, oldest at _frameHead.
    static constexpr uint8_t MAX_FRAME_QUEUE = 5;
    CompleteFrame _frames[MAX_FRAME_QUEUE];
    uint8_t _frameHead = 0;
    uint8_t _frameCount = 0;

    // --- Statistics ---
    BeeBusIOStats _stats;

    // --- Double buffer methods ---
    void queueAssembledFrame();
    void processQueuedFrames();

    // --- Frame processing ---
    void processCompleteFrame();
    void handleControlFrame(const BeeBusHeader& header);
    void processModbusData(const BeeBusHeader& header);
    void processModbusSection(const uint8_t* buffer, const BeeBusSection& section, uint8_t srcNodeID);
    void processTopicSection(const uint8_t* buffer, const BeeBusSection& section, uint8_t srcNodeID);
    void handleModbusRequest(const BeeBusModbusRequest& request, uint8_t srcNodeID,
                             bool ackRequested, uint16_t ackOpId);
    void queueAcknowledgement(uint8_t destNodeID, uint16_t opId, uint8_t status);
    void handleAcknowledgement(const uint8_t* pdu, uint16_t length, uint8_t srcNodeID);
    void handleModbusResponse(const BeeBusModbusRequest& response, uint8_t srcNodeID);

    // --- Transmission utilities ---
    bool sendFrame(const uint8_t* buffer, uint16_t length);

public:
    // Whether the bus has been quiet long enough to transmit into. Public so a
    // caller can ask before it commits state to a frame that may not go out.
    bool isTransmissionReady();

    // Whether a frame completed during the last processIncoming(), clearing
    // the flag. Transmitting is not done from inside the receive path: on a
    // blocking transport a write holds the caller for the whole airtime, and
    // anything that had already read the clock would be working from a reading
    // the write itself invalidated.
    bool takeFrameCompleted() {
        const bool completed = _frameCompleted;
        _frameCompleted = false;
        return completed;
    }
};
