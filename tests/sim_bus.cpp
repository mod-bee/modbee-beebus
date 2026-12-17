#include "sim_bus.h"

#include <algorithm>

namespace sim {

// --- Clock ---

uint64_t& nowNs() {
    // Starts a little way in, so no stamp the library takes is zero, which
    // several of its fields use to mean "never".
    static uint64_t now = 1000000000ull;
    return now;
}

uint64_t& clockShiftNs() {
    static uint64_t shift = 0;
    return shift;
}

namespace {

// What the node being run reads: the medium's time, less when its process
// started if it has a clock of its own (see SimNetwork::start).
uint64_t localNs() { return nowNs() - clockShiftNs(); }
bb_time_t simMillis() { return (bb_time_t)(localNs() / 1000000ull); }
bb_time_t simMicros() { return (bb_time_t)(localNs() / 1000ull); }

uint32_t& entropyState() {
    static uint32_t state = 0x2545F491u;
    return state;
}

uint32_t simEntropy() {
    uint32_t& state = entropyState();
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return state;
}

} // namespace

void installClock(uint64_t seed) {
    // Every network starts the library's randomness from its own seed, so a
    // test sees the same run whether it runs alone or after others.
    uint32_t state = (uint32_t)(seed ^ (seed >> 32)) * 2654435761u;
    entropyState() = state ? state : 0x2545F491u;
    bb_setClockSource(&simMillis, &simMicros);
    bb_setEntropySource(&simEntropy);
}

void advanceUs(uint64_t us) { nowNs() += us * 1000ull; }

// --- Medium ---

void SimMedium::attach(SimTransport* t) {
    if (std::find(_taps.begin(), _taps.end(), t) == _taps.end()) _taps.push_back(t);
}

void SimMedium::detach(SimTransport* t) {
    _taps.erase(std::remove(_taps.begin(), _taps.end(), t), _taps.end());
}

size_t SimMedium::transmit(SimTransport* from, const uint8_t* data, size_t length) {
    if (length == 0) return 0;
    const uint64_t now = nowNs();

    // Ten bits a byte: start, eight data, stop.
    const uint64_t byteNs = _bps ? (10ull * 1000000000ull) / _bps : 0;

    // Behind this sender's own bytes still going out, as a UART queues them.
    uint64_t start = now;
    if (from->txBusyUntilNs > start) start = from->txBusyUntilNs;
    const uint64_t end = start + byteNs * length;
    from->txBusyUntilNs = end;
    if (_radio.airBitsPerSecond) return transmitRadio(from, data, length, start);

    // Another sender still on the line: on a shared pair neither frame
    // survives where the two overlap. Nodes listen before they talk, so this
    // is two that started together, or one that did not hear the other.
    uint64_t garbleFrom = 0;
    uint64_t garbleTo = 0;
    if (_lastFrom != nullptr && _lastFrom != from && _lastEndNs > start) {
        collisions++;
        garbleFrom = start;
        garbleTo = _lastEndNs < end ? _lastEndNs : end;
    }
    if (end >= _lastEndNs) {
        _lastEndNs = end;
        _lastFrom = from;
    }

    busyNs += byteNs * length;
    bytesCarried += length;
    framesCarried++;
    if (onTransmit) onTransmit(from, data, length);

    for (SimTransport* tap : _taps) {
        if (tap == from) continue;

        // Damage one body byte for this receiver alone. A frame (more than a
        // lone announcement byte) is what loss is meant for.
        size_t damageAt = (size_t)-1;
        uint8_t damage = 0;
        if (_loss > 0.0 && length > 4 && _rng.unit() < _loss) {
            damageAt = 1 + _rng.below((uint32_t)(length - 2));
            damage = (uint8_t)(1 + _rng.below(255));
            framesDamaged++;
        }
        for (size_t i = 0; i < length; i++) {
            const uint8_t byte = i == damageAt ? (uint8_t)(data[i] ^ damage) : data[i];
            tap->deliver(start + byteNs * (i + 1), byte);
        }
        if (garbleTo > garbleFrom) tap->garble(garbleFrom, garbleTo + byteNs, _rng);
    }
    return length;
}

size_t SimMedium::transmitRadio(SimTransport* from, const uint8_t* data, size_t length, uint64_t start) {
    const uint64_t byteNs = _bps ? (10ull * 1000000000ull) / _bps : 0;
    const uint64_t airByteNs = (10ull * 1000000000ull) / _radio.airBitsPerSecond;
    const size_t packet = _radio.packetBytes ? _radio.packetBytes : 255;
    bytesCarried += length;
    framesCarried++;
    if (length > largestWrite) largestWrite = length;
    if (onTransmit) onTransmit(from, data, length);
    if (_radio.writeMaxBytes && length > _radio.writeMaxBytes) {
        writesTooLarge++;
        return length;
    }
    for (size_t off = 0; off < length; off += packet) {
        const size_t n = length - off < packet ? length - off : packet;
        // In the modem once its last byte has come over the serial line; on
        // the air once the channel is free and the back-off has passed.
        const uint64_t ready = start + byteNs * (off + n);
        uint64_t air = ready > _airFreeNs ? ready : _airFreeNs;
        if (air - ready > radioQueueMaxNs) radioQueueMaxNs = air - ready;
        air += (uint64_t)_rng.below(_radio.backoffUs + 1) * 1000ull;
        const uint64_t airEnd = air + (uint64_t)_radio.overheadUs * 1000ull + airByteNs * n;
        _airFreeNs = airEnd;
        busyNs += airEnd - air;
        bool repeatedOver = false;
        if (_radio.repeatWithinUs) {
            while (!_repeats.empty() && _repeats.front().second <= air) _repeats.pop_front();
            for (const auto& r : _repeats) {
                if (r.first < airEnd && air < r.second) { repeatedOver = true; break; }
            }
            if (repeatedOver) packetsRepeatedOver++;
            for (SimTransport* tap : _taps) {
                if (tap == from) continue;
                const uint64_t r = airEnd + (uint64_t)_rng.below(_radio.repeatWithinUs + 1) * 1000ull;
                _repeats.emplace_back(r, r + (airEnd - air));
            }
            std::sort(_repeats.begin(), _repeats.end(),
                      [](const std::pair<uint64_t, uint64_t>& a, const std::pair<uint64_t, uint64_t>& b) { return a.second < b.second; });
        }
        for (SimTransport* tap : _taps) {
            if (tap == from) continue;
            if (repeatedOver) continue;
            if (_loss > 0.0 && _rng.unit() < _loss) {   // the packet is lost at this receiver
                framesDamaged++;
                continue;
            }
            uint64_t at = airEnd + (uint64_t)_radio.delayUs * 1000ull;
            if (_radio.jitterUs) at = at - (uint64_t)_radio.jitterUs * 500ull + (uint64_t)_rng.below(_radio.jitterUs + 1) * 1000ull;
            uint64_t& last = tap->lastFromNs[from];
            if (at < last) at = last;
            last = at;
            uint64_t t = at > tap->rxSerialBusyNs ? at : tap->rxSerialBusyNs;
            for (size_t i = 0; i < n; i++) tap->deliver(t + byteNs * (i + 1), data[off + i]);
            tap->rxSerialBusyNs = t + byteNs * n;
        }
    }
    return length;
}

// --- Transport ---

int SimTransport::available() {
    const uint64_t now = nowNs();
    int count = 0;
    for (const Arrival& a : _rx) {
        if (a.atNs > now) break;
        count++;
    }
    return count;
}

int SimTransport::read() {
    if (_rx.empty() || _rx.front().atNs > nowNs()) return -1;
    const uint8_t byte = _rx.front().byte;
    _rx.pop_front();
    return byte;
}

// --- Network ---

SimNetwork::SimNetwork(uint32_t bitsPerSecond, uint64_t seed) : medium(bitsPerSecond) {
    installClock(seed);
    medium.seed(seed);
}

SimNetwork::~SimNetwork() {
    // The nodes go before their transports, which they hold pointers to.
    for (auto& n : _nodes) n->api.reset();
    _nodes.clear();
}

BeeBusAPI& SimNetwork::add(uint8_t nodeID, const BeeBusConfig& config) {
    std::unique_ptr<Node> n(new Node());
    n->transport.reset(new SimTransport(medium));
    n->api.reset(new BeeBusAPI());
    n->api->begin(n->transport.get(), nodeID, config);
    n->api->connect();
    _nodes.push_back(std::move(n));
    return *_nodes.back()->api;
}

void SimNetwork::kill(size_t index) {
    Node& n = *_nodes[index];
    n.transport->setMuted(true);
    n.killedId = n.api->getNodeID();
    n.api.reset(new BeeBusAPI());   // Not begun: loop() does nothing
}

BeeBusAPI& SimNetwork::start(size_t index, const BeeBusConfig& config) {
    Node& n = *_nodes[index];
    n.transport->setMuted(false);
    // A process started afresh: its clock begins at zero, as a host's steady
    // clock or a board's millis() does, rather than where the others are. Zero
    // itself included, which the library must not read as "never".
    n.clockShiftNs = nowNs();
    n.api.reset(new BeeBusAPI());
    as(index, [&]() {
        n.api->begin(n.transport.get(), n.killedId, config);
        n.api->connect();
    });
    return *n.api;
}

void SimNetwork::as(size_t index, const std::function<void()>& fn) {
    const uint64_t saved = clockShiftNs();
    clockShiftNs() = _nodes[index]->clockShiftNs;
    fn();
    clockShiftNs() = saved;
}

BeeBusAPI* SimNetwork::byId(uint8_t nodeID) {
    for (auto& n : _nodes) {
        if (n->api->getNodeID() == nodeID) return n->api.get();
    }
    return nullptr;
}

void SimNetwork::step() {
    for (auto& n : _nodes) {
        clockShiftNs() = n->clockShiftNs;
        n->api->loop();
        clockShiftNs() = 0;
    }
    if (onStep) onStep();
    advanceUs(stepUs);
}

void SimNetwork::runMs(uint64_t ms) {
    const uint64_t until = nowNs() + ms * 1000000ull;
    while (nowNs() < until) step();
}

bool SimNetwork::runUntil(const std::function<bool()>& done, uint64_t limitMs) {
    const uint64_t until = nowNs() + limitMs * 1000000ull;
    while (nowNs() < until) {
        if (done()) return true;
        step();
    }
    return done();
}

bool SimNetwork::formRing(uint64_t limitMs) {
    return runUntil([this]() {
        for (auto& n : _nodes) {
            if (n->transport->muted()) continue;
            if (!n->api->isConnected()) return false;
            if (n->api->getMemberCount() != _nodes.size()) return false;
        }
        return true;
    }, limitMs);
}

} // namespace sim

namespace sim {

std::vector<uint8_t> escapeFrame(const uint8_t* body, size_t length) {
    std::vector<uint8_t> out;
    out.push_back(BEEBUS_FLAG);
    for (size_t i = 1; i < length; i++) {
        if (body[i] == BEEBUS_FLAG || body[i] == BEEBUS_ESC) {
            out.push_back(BEEBUS_ESC);
            out.push_back((uint8_t)(body[i] ^ BEEBUS_ESC_XOR));
        } else {
            out.push_back(body[i]);
        }
    }
    out.push_back(BEEBUS_FLAG);
    return out;
}

std::vector<uint8_t> unescapeFrame(const uint8_t* wire, size_t length) {
    std::vector<uint8_t> out;
    if (length < 2 || wire[0] != BEEBUS_FLAG || wire[length - 1] != BEEBUS_FLAG) return out;
    out.push_back(BEEBUS_FLAG);
    for (size_t i = 1; i + 1 < length; i++) {
        if (wire[i] == BEEBUS_ESC && i + 2 < length) {
            out.push_back((uint8_t)(wire[++i] ^ BEEBUS_ESC_XOR));
        } else {
            out.push_back(wire[i]);
        }
    }
    return out;
}

} // namespace sim
