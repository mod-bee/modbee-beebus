// Bulk mode: one node's transfer has the ring, the others stand back, and it
// lets go on its own when the holder stops saying so. And what a tunnel
// carries at 115200 baud, with and without it.

#include "check.h"
#include "sim_bus.h"
#include "stream_pump.h"

using sim::SimNetwork;

namespace {

struct Acceptor {
    int handle = -1;
    void install(BeeBusAPI& node) {
        node.onTunnelOpen([this](int h, uint8_t, uint8_t) {
            handle = h;
            return true;
        });
    }
};

// Frames each node sends, and those that invited new members, from the bus.
struct FrameCounts {
    uint64_t sent[8] = {};
    uint64_t solicits[8] = {};
    uint64_t withBulk[8] = {};
    uint64_t bulkTurns[8] = {};   // Turns, by the alternating turn bit, whose frames said bulk
    int lastTurn[8] = {-1, -1, -1, -1, -1, -1, -1, -1};
    void reset() { *this = FrameCounts(); }
};

void countFrames(SimNetwork& net, FrameCounts& counts) {
    net.medium.onTransmit = [&net, &counts](const sim::SimTransport*, const uint8_t* data,
                                            size_t length) {
        const std::vector<uint8_t> body = sim::unescapeFrame(data, length);
        if (body.size() < BEEBUS_MIN_FRAME_LEN) return;
        const uint8_t src = body[BEEBUS_HDR_SRC];
        if (src >= 8) return;
        counts.sent[src]++;
        if (body[BEEBUS_HDR_FLAGS] & BEEBUS_HDR_SOLICIT) counts.solicits[src]++;
        if (body[BEEBUS_HDR_FLAGS] & BEEBUS_HDR_BULK) {
            counts.withBulk[src]++;
            const int turn = (body[BEEBUS_HDR_FLAGS] & BEEBUS_HDR_TURN) ? 1 : 0;
            if (turn != counts.lastTurn[src]) counts.bulkTurns[src]++;
            counts.lastTurn[src] = turn;
        }
        (void)net;
    };
}

} // namespace

// A gateway (1) holding the ring for a transfer to a controller (2): a sensor
// (3) goes on publishing its urgent topic and holds its ordinary one back, a
// panel (4) starts no writes, nobody but the pair solicits, and everything
// held back goes out when the transfer ends, none of it having timed out.
BB_TEST(bulk_others_stand_back) {
    SimNetwork net(115200, 3);
    BeeBusAPI& gw = net.add(1);
    BeeBusAPI& plc = net.add(2);
    BeeBusAPI& sensor = net.add(3);
    BeeBusAPI& panel = net.add(4);
    REQUIRE(net.formRing());

    uint16_t alarm = 0, level = 0;
    uint16_t seenAlarm = 0, seenLevel = 0;
    REQUIRE(sensor.addTopic((uint16_t)10, &alarm));
    REQUIRE(sensor.addTopic((uint16_t)11, &level));
    CHECK(sensor.setTopicUrgent(10, true));
    CHECK(!sensor.setTopicUrgent(99, true));
    REQUIRE(panel.registerTopic(3, (uint16_t)10, &seenAlarm));
    REQUIRE(panel.registerTopic(3, (uint16_t)11, &seenLevel));
    CHECK(bb_accepted(panel.subscribe(3, 10)));
    CHECK(bb_accepted(panel.subscribe(3, 11)));
    int16_t setpoint = 0;
    REQUIRE(sensor.addHreg(20, &setpoint));

    // The transfer itself, running throughout.
    Acceptor accept;
    accept.install(plc);
    const int h = gw.tunnelOpen(2, 1);
    REQUIRE(h >= 0);
    REQUIRE(net.runUntil([&]() { return gw.tunnelState(h) == BeeBusTunnelState::Open; }, 3000));
    StreamPump flow(gw, h, plc, accept.handle, 1u << 30, 4);

    uint64_t lastTick = net.nowMs();
    bool holding = false;   // As a gateway does: the hold renewed while the transfer runs
    net.onStep = [&]() {
        flow.pump();
        if (holding) gw.setBulk(2);
        if (net.nowMs() - lastTick >= 50) {
            lastTick = net.nowMs();
            alarm++;
            level++;
        }
    };
    CHECK(net.runUntil([&]() { return seenLevel > 3 && seenAlarm > 3; }, 3000));
    CHECK(!gw.bulkActive());
    CHECK(!sensor.bulkActive());

    // Bulk on. Every frame of the gateway's carries it, and the others know
    // whose it is within a rotation.
    FrameCounts counts;
    countFrames(net, counts);
    REQUIRE(gw.setBulk(2));
    holding = true;
    CHECK(gw.bulkActive());
    CHECK_EQ(gw.bulkHolder(), 1);
    CHECK_EQ(gw.bulkPeer(), 2);
    CHECK(net.runUntil([&]() { return sensor.bulkActive() && panel.bulkActive() &&
                                      plc.bulkActive(); }, 1000));
    CHECK_EQ(sensor.bulkHolder(), 1);
    CHECK_EQ(panel.bulkPeer(), 2);
    net.runMs(300);   // What was already on its way lands

    // The panel's write is held, the level stops, the alarm goes on.
    CHECK(bb_accepted(panel.writeHreg(3, 20, (int16_t)77)));
    const uint16_t levelAtStart = seenLevel;
    const uint16_t alarmAtStart = seenAlarm;
    const size_t bytesAtStart = flow.received();
    counts.reset();
    net.runMs(3000);
    CHECK_EQ(seenLevel, levelAtStart);
    CHECK(seenAlarm > alarmAtStart + 10);
    CHECK_EQ(setpoint, 0);
    CHECK_EQ(counts.solicits[3] + counts.solicits[4], (uint64_t)0);
    CHECK(counts.sent[1] > 0 && counts.withBulk[1] == counts.sent[1]);
    CHECK_EQ(counts.withBulk[3] + counts.withBulk[4], (uint64_t)0);
    NOTE("during bulk: %u alarm updates, %u level updates, %u tunnel bytes in 3 s",
         (unsigned)(seenAlarm - alarmAtStart), (unsigned)(seenLevel - levelAtStart),
         (unsigned)(flow.received() - bytesAtStart));

    // Ended by the holder: at once here, within a rotation everywhere, and
    // what was held goes out.
    holding = false;
    gw.clearBulk();
    CHECK(!gw.bulkActive());
    CHECK(net.runUntil([&]() { return !sensor.bulkActive() && !panel.bulkActive(); }, 1000));
    CHECK(net.runUntil([&]() { return setpoint == 77 && seenLevel > levelAtStart; }, 3000));
    CHECK(gw.tunnelState(h) == BeeBusTunnelState::Open);
    CHECK(flow.intact());
    net.onStep = nullptr;
    net.medium.onTransmit = nullptr;

    // A peer that cannot be one.
    CHECK(!gw.setBulk(0));
    CHECK(!gw.setBulk(1));
    CHECK(!gw.setBulk(255));
    CHECK(!gw.bulkActive());
}

// A holder that stops saying so: its turns run out without renewal, or the
// holder disappears. Either way the others let go about two rotations after
// they last heard it. And the hold is capped, in turns.
BB_TEST(bulk_lapses_and_is_capped) {
    SimNetwork net(115200, 5);
    BeeBusAPI& gw = net.add(1);
    net.add(2);
    BeeBusAPI& other = net.add(3);
    REQUIRE(net.formRing());
    net.runMs(500);

    // Not renewed: four of its own turns.
    REQUIRE(gw.setBulk(2, 4));
    CHECK(net.runUntil([&]() { return other.bulkActive(); }, 1000));
    CHECK(net.runUntil([&]() { return !gw.bulkActive(); }, 1000));
    const uint64_t endedAt = net.nowMs();
    CHECK(net.runUntil([&]() { return !other.bulkActive(); }, 2000));
    NOTE("not renewed: the others let go %u ms after the holder's ran out (rotation %u ms)",
         (unsigned)(net.nowMs() - endedAt), (unsigned)other.getRotationTime());
    // Two rotations of the derived timeout (mean plus four deviations): well
    // under a second on a ring this size.
    CHECK(net.nowMs() - endedAt < 1000);

    // The holder dies: silence, not a clearBulk.
    REQUIRE(gw.setBulk(2, BEEBUS_ROTATIONS_BULK_HOLD_MAX));
    CHECK(net.runUntil([&]() { return other.bulkActive(); }, 1000));
    net.runMs(200);
    const bb_time_t rotation = other.getRotationTime();
    net.transport(0).setMuted(true);
    const uint64_t mutedAt = net.nowMs();
    CHECK(net.runUntil([&]() { return !other.bulkActive(); }, 5000));
    const uint64_t lapse = net.nowMs() - mutedAt;
    NOTE("holder gone: the others let go after %u ms (rotation %u ms)", (unsigned)lapse,
         (unsigned)rotation);
    CHECK(lapse < 1000);
    net.transport(0).setMuted(false);
    gw.clearBulk();
    CHECK(net.runUntil([&]() { return gw.isConnected() && gw.getMemberCount() == 3; }, 10000));

    // Capped at BEEBUS_ROTATIONS_BULK_HOLD_MAX of its turns however many were
    // asked for: counted in the frames that say so, one a turn.
    FrameCounts counts;
    countFrames(net, counts);
    net.runMs(500);
    REQUIRE(gw.setBulk(2, 255));
    counts.reset();
    CHECK(net.runUntil([&]() { return !gw.bulkActive(); }, 60000));
    NOTE("asked for 255 turns: held for %u turns (%u frames)", (unsigned)counts.bulkTurns[1],
         (unsigned)counts.withBulk[1]);
    CHECK(counts.bulkTurns[1] >= BEEBUS_ROTATIONS_BULK_HOLD_MAX - 1 &&
          counts.bulkTurns[1] <= BEEBUS_ROTATIONS_BULK_HOLD_MAX + 1);
    CHECK(net.runUntil([&]() { return !other.bulkActive(); }, 2000));
    net.medium.onTransmit = nullptr;
}

// What one tunnel carries one way at 115200 baud: on a ring of two, and of
// ten with the other eight idle, with bulk mode set and not. Measured, not
// asserted beyond a floor, since the figure is the point.
BB_TEST(tunnel_throughput) {
    const size_t total = 64 * 1024;
    const int sizes[] = {2, 10};
    for (int nodes : sizes) {
        for (int bulk = 0; bulk < 2; bulk++) {
            SimNetwork net(115200, 11);
            BeeBusAPI& gw = net.add(1);
            BeeBusAPI& plc = net.add(2);
            for (int i = 3; i <= nodes; i++) net.add((uint8_t)i);
            REQUIRE(net.formRing(10000));
            net.runMs(500);
            Acceptor accept;
            accept.install(plc);
            const int h = gw.tunnelOpen(2, 1);
            REQUIRE(h >= 0);
            REQUIRE(net.runUntil([&]() { return gw.tunnelState(h) == BeeBusTunnelState::Open; },
                                 3000));
            if (bulk) REQUIRE(gw.setBulk(2, BEEBUS_ROTATIONS_BULK_HOLD_MAX));

            StreamPump flow(gw, h, plc, accept.handle, total, 7);
            const uint64_t framesBefore = net.medium.framesCarried;
            const uint64_t busyBefore = net.medium.busyNs;
            net.onStep = [&]() {
                flow.pump();
                if (bulk) gw.setBulk(2);   // Renewed while the transfer runs
            };
            const uint64_t start = net.nowMs();
            CHECK(net.runUntil([&]() { return flow.done(); }, 120000));
            const uint64_t elapsed = net.nowMs() - start;
            net.onStep = nullptr;
            CHECK(flow.intact());

            const double rate = total * 1000.0 / (double)(elapsed ? elapsed : 1);
            const double frames = (double)(net.medium.framesCarried - framesBefore);
            const double busy = (double)(net.medium.busyNs - busyBefore) / 1e6 /
                                (double)(elapsed ? elapsed : 1);
            NOTE("%2d nodes, bulk %s: 64 KB one way in %.1f s = %.0f B/s (line %.0f%% busy, "
                 "%.0f frames, rotation %u ms)",
                 nodes, bulk ? "on " : "off", elapsed / 1000.0, rate, busy * 100.0, frames,
                 (unsigned)gw.getRotationTime());
            // 115200 baud is 11520 bytes a second on the line, escaping and
            // headers included; a fifth of it is a floor nothing healthy misses.
            CHECK(rate > 2300.0);
        }
    }
}
