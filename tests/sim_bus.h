#pragma once

// A shared bus in memory, on a clock the test owns.
//
// Every node in the process is a BeeBusAPI on a SimTransport, and every
// transport hangs off one SimMedium: what one node writes, every other node
// reads, a byte at a time at the line rate, exactly as on an RS485 pair. The
// clock is the library's own replaceable source (bb_setClockSource), so a
// transfer that takes twenty seconds of line time takes as long as the host
// needs to run the nodes, and timing behaviour does not depend on how fast the
// host is or how busy it is.
//
// Loss is injected per receiver and per frame: a frame that is "lost" at one
// node arrives there with a byte damaged, so its CRC fails, the way line noise
// loses a frame. The other nodes still hear it whole.
//
// With setRadio the medium is a channel of transparent serial radio modems
// instead of a pair: a node's bytes reach its modem at the serial rate, go on
// the air in packets (with a preamble, at the air rate, one modem at a time,
// each waiting for a free channel and a random back-off), reach every other
// modem after the link's delay and jitter (in order from each sender), and
// come out of it at the serial rate again. Loss spoils a packet at one
// receiver. Packets of two senders can follow each other at a receiver in the
// middle of a frame, as they do on a real radio.
//
// Transmissions are serialised. A node that starts while the line is still
// carrying somebody else's frame is queued behind it and counted as an overlap,
// which on a real bus would have been a collision; the protocol's carrier
// sense is meant to keep that count at zero.

#include <BeeBusGlobal.h>

#include <deque>
#include <map>
#include <functional>
#include <memory>
#include <vector>

namespace sim {

// --- Clock ---

// Simulated time in nanoseconds since the test began. One per process, like
// the library's clock source.
uint64_t& nowNs();
// What is subtracted from it for the node being run (see SimNetwork::start).
uint64_t& clockShiftNs();
void installClock(uint64_t seed);
void advanceUs(uint64_t us);

// Deterministic, so a failing run can be replayed.
class Rng {
public:
    explicit Rng(uint64_t seed = 0x9E3779B97F4A7C15ull) : _s(seed ? seed : 1) {}
    uint64_t next() {
        _s ^= _s << 13;
        _s ^= _s >> 7;
        _s ^= _s << 17;
        return _s;
    }
    // In [0, 1).
    double unit() { return (double)(next() >> 11) * (1.0 / 9007199254740992.0); }
    uint32_t below(uint32_t n) { return n ? (uint32_t)(next() % n) : 0; }

private:
    uint64_t _s;
};

class SimTransport;

// A radio channel (SimMedium::setRadio). airBitsPerSecond 0: a wire.
struct SimRadio {
    uint32_t airBitsPerSecond = 0;
    uint32_t delayUs = 0;        // modem to modem, after the packet's air time
    uint32_t jitterUs = 0;       // spread of the delay, +- half of it
    uint16_t packetBytes = 255;  // a modem's packet
    uint32_t overheadUs = 10000; // preamble, sync, header: air time a packet costs beyond its bytes
    uint32_t backoffUs = 20000;  // random wait for a free channel
    // The most one write to the modem may hold (0: any). A modem with a packet
    // buffer loses a longer write whole: it arrives nowhere, and nothing on the
    // bus can tell why.
    uint16_t writeMaxBytes = 0;
    // A mesh that floods: every other modem sends each packet once more, at a
    // random moment up to this long after it ended (0: no repeat). Carrier
    // sense does not hold a modem back for these repeats, so a packet that
    // overlaps one on the air is lost at every receiver. Receivers drop the
    // repeats as duplicates.
    uint32_t repeatWithinUs = 0;
};

class SimMedium {
public:
    // bitsPerSecond 0 delivers every byte the moment it is written.
    explicit SimMedium(uint32_t bitsPerSecond = 115200) : _bps(bitsPerSecond) {}

    void setLoss(double probability) { _loss = probability; }
    void setRadio(const SimRadio& radio) { _radio = radio; }
    const SimRadio& radio() const { return _radio; }
    void seed(uint64_t s) { _rng = Rng(s); }

    uint32_t bitsPerSecond() const { return _bps; }

    // Called by a transport.
    void attach(SimTransport* t);
    void detach(SimTransport* t);
    size_t transmit(SimTransport* from, const uint8_t* data, size_t length);

    // Sees every transmission whole, as written (escaped and flagged), before
    // any receiver's copy is damaged. For a test that inspects frames.
    std::function<void(const SimTransport* from, const uint8_t* data, size_t length)> onTransmit;

    // What the line has carried.
    uint64_t bytesCarried = 0;
    uint64_t framesCarried = 0;
    uint64_t framesDamaged = 0;     // Receptions spoiled by injected loss
    uint64_t collisions = 0;        // Two senders on the line at once
    uint64_t busyNs = 0;            // Time the line spent carrying bytes
    uint64_t radioQueueMaxNs = 0;   // Radio: the longest a packet waited for the channel
    uint64_t writesTooLarge = 0;    // Radio: writes over the modem's writeMaxBytes, lost whole
    uint64_t packetsRepeatedOver = 0;   // Radio: packets lost under another modem's repeat
    size_t largestWrite = 0;        // The longest single write any node made
    uint64_t airFreeNs() const { return _airFreeNs; }   // Radio: when the channel is next free

private:
    size_t transmitRadio(SimTransport* from, const uint8_t* data, size_t length, uint64_t start);
    uint32_t _bps;
    SimRadio _radio;
    uint64_t _airFreeNs = 0;
    double _loss = 0.0;
    Rng _rng;
    // The transmission that ends last, and whose it is. A sender's own frames
    // queue behind each other as a UART's do; another sender's collide.
    const SimTransport* _lastFrom = nullptr;
    uint64_t _lastEndNs = 0;
    std::vector<SimTransport*> _taps;
    // Radio: the air time other modems' repeats take up, [start, end) in ns.
    std::deque<std::pair<uint64_t, uint64_t>> _repeats;
};

class SimTransport : public BeeBusTransport {
public:
    explicit SimTransport(SimMedium& medium) : _medium(medium) {}
    ~SimTransport() override { end(); }

    bool begin() override {
        if (!_attached) _medium.attach(this);
        _attached = true;
        return true;
    }
    void end() override {
        if (_attached) _medium.detach(this);
        _attached = false;
        _rx.clear();
    }
    int available() override;
    int read() override;
    size_t write(const uint8_t* buffer, size_t length) override {
        if (!_attached || _muted) return length;   // A dead node's transmitter
        return _medium.transmit(this, buffer, length);
    }
    bool isConnected() const override { return _attached; }
    uint32_t bitsPerSecond() const override { return _medium.bitsPerSecond(); }
    // At 0 bits per second every write arrives whole the moment it is made: UDP.
    bool deliversWholeFrames() const override { return _medium.bitsPerSecond() == 0; }

    // Cuts the node off the bus in both directions without telling it: a
    // cable pulled, a board powered down.
    void setMuted(bool muted) {
        _muted = muted;
        if (muted) _rx.clear();
    }
    bool muted() const { return _muted; }

    // A receiver that hears nothing while its transmitter keeps working: a
    // radio modem whose receive side has stalled. Set from the medium's
    // onTransmit, it applies to that transmission alone on a wire.
    void setDeaf(bool deaf) { _deaf = deaf; }

    // In time order, since two colliding transmissions interleave.
    void deliver(uint64_t atNs, uint8_t byte) {
        if (_muted || _deaf) return;
        if (_rx.empty() || _rx.back().atNs <= atNs) {
            _rx.push_back(Arrival{atNs, byte});
            return;
        }
        auto at = _rx.end();
        while (at != _rx.begin() && (at - 1)->atNs > atNs) --at;
        _rx.insert(at, Arrival{atNs, byte});
    }

    // Spoils whatever arrives inside [fromNs, toNs): the receiver's view of
    // two transmitters driving the line at once.
    void garble(uint64_t fromNs, uint64_t toNs, Rng& rng) {
        for (Arrival& a : _rx) {
            if (a.atNs >= fromNs && a.atNs < toNs) a.byte = (uint8_t)rng.next();
        }
    }

    // When this transmitter's own queued bytes have all gone out.
    uint64_t txBusyUntilNs = 0;
    // Radio: when this node's modem has put out all it received, and when the
    // last packet from each sender arrived (they keep their order).
    uint64_t rxSerialBusyNs = 0;
    std::map<const SimTransport*, uint64_t> lastFromNs;

private:
    struct Arrival {
        uint64_t atNs;
        uint8_t byte;
    };
    SimMedium& _medium;
    std::deque<Arrival> _rx;
    bool _attached = false;
    bool _muted = false;
    bool _deaf = false;
};

// A set of nodes on one medium, and the loop that runs them.
class SimNetwork {
public:
    explicit SimNetwork(uint32_t bitsPerSecond = 115200, uint64_t seed = 1);
    ~SimNetwork();

    SimMedium medium;

    // Adds a node and starts it (begin + connect). Returns its index.
    BeeBusAPI& add(uint8_t nodeID, const BeeBusConfig& config = BeeBusConfig());
    BeeBusAPI& node(size_t index) { return *_nodes[index]->api; }
    BeeBusAPI* byId(uint8_t nodeID);

    // kill: the node at `index` dies without a word, as a process killed or a
    // board losing power does (its transmitter is cut first, so nothing it
    // does while being torn down reaches the line). start: a fresh node takes
    // its place on the same transport with the same id, as the process run
    // again, its clock starting from zero; returns it. References to the old
    // node are not valid after kill.
    void kill(size_t index);
    BeeBusAPI& start(size_t index, const BeeBusConfig& config = BeeBusConfig());

    // Runs `fn` on the clock of the node at `index`: what the test does to a
    // restarted node, it does at that node's time.
    void as(size_t index, const std::function<void()>& fn);
    SimTransport& transport(size_t index) { return *_nodes[index]->transport; }
    size_t size() const { return _nodes.size(); }

    // Each node's loop() once, then the clock moves on by stepUs.
    void step();
    uint64_t stepUs = 50;

    // Called once per step, after the nodes have run: the application.
    std::function<void()> onStep;

    // Runs for `ms` of simulated time.
    void runMs(uint64_t ms);

    // Runs until `done` holds or `limitMs` passes. True when it held.
    bool runUntil(const std::function<bool()>& done, uint64_t limitMs);

    // Until every node counts every other as a member.
    bool formRing(uint64_t limitMs = 60000);

    uint64_t nowMs() const { return nowNs() / 1000000ull; }

private:
    struct Node {
        std::unique_ptr<SimTransport> transport;
        std::unique_ptr<BeeBusAPI> api;
        uint8_t killedId = 0;
        uint64_t clockShiftNs = 0;   // Its clock reads zero at this medium time
    };
    std::vector<std::unique_ptr<Node>> _nodes;
};

} // namespace sim

namespace sim {

// A frame as it travels: the body (whose first byte is the frame marker)
// escaped and wrapped in flags, as BeeBusIO sends it.
std::vector<uint8_t> escapeFrame(const uint8_t* body, size_t length);

// The reverse, for a frame seen on the wire. Empty when it is not one.
std::vector<uint8_t> unescapeFrame(const uint8_t* wire, size_t length);

} // namespace sim
