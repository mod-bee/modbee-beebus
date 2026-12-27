// Tunnels: opening, refusing, closing, moving data both ways across loss,
// losing the peer, and flow control.

#include "check.h"
#include "sim_bus.h"
#include "stream_pump.h"

#include <cstring>
#include <cstdio>
#include <cstdlib>

using sim::SimNetwork;

namespace {

// Accepts purpose 1 and nothing else, remembering the handle it was given.
struct Acceptor {
    int handle = -1;
    uint8_t from = 0;
    int offers = 0;
    void install(BeeBusAPI& node) {
        node.onTunnelOpen([this](int h, uint8_t fromNode, uint8_t purpose) {
            offers++;
            if (purpose != 1) return false;
            handle = h;
            from = fromNode;
            return true;
        });
    }
};

bool stateIs(BeeBusAPI& node, int handle, BeeBusTunnelState state) {
    return node.tunnelState(handle) == state;
}

} // namespace

BB_TEST(tunnel_open_refuse_close) {
    SimNetwork net(115200);
    BeeBusAPI& a = net.add(1);
    BeeBusAPI& b = net.add(2);
    BeeBusAPI& c = net.add(3);
    REQUIRE(net.formRing());

    Acceptor accept;
    accept.install(b);

    // Arguments that cannot name a tunnel.
    CHECK_EQ(a.tunnelOpen(0, 1), BEEBUS_TUNNEL_ERR_BAD_NODE);
    CHECK_EQ(a.tunnelOpen(1, 1), BEEBUS_TUNNEL_ERR_BAD_NODE);
    CHECK_EQ(a.tunnelOpen(255, 1), BEEBUS_TUNNEL_ERR_BAD_NODE);
    CHECK_EQ(a.tunnelOpen(77, 1), BEEBUS_TUNNEL_ERR_NOT_CONNECTED);
    CHECK(a.tunnelState(12345) == BeeBusTunnelState::Free);
    CHECK(a.tunnelState(-1) == BeeBusTunnelState::Free);

    // Accepted.
    const int h = a.tunnelOpen(2, 1);
    REQUIRE(h >= 0);
    CHECK(a.tunnelState(h) == BeeBusTunnelState::Opening);
    CHECK_EQ(a.tunnelPeer(h), 2);
    CHECK_EQ(a.tunnelPurpose(h), 1);
    // Written while opening, delivered once open.
    CHECK_EQ(a.tunnelWrite(h, (const uint8_t*)"hello", 5), (size_t)5);
    REQUIRE(net.runUntil([&]() { return stateIs(a, h, BeeBusTunnelState::Open); }, 2000));
    REQUIRE(accept.handle >= 0);
    CHECK_EQ(accept.from, 1);
    CHECK(b.tunnelState(accept.handle) == BeeBusTunnelState::Open);
    CHECK_EQ(b.tunnelPeer(accept.handle), 1);
    CHECK_EQ(b.tunnelPurpose(accept.handle), 1);

    CHECK(net.runUntil([&]() { return b.tunnelReadable(accept.handle) == 5; }, 2000));
    uint8_t got[16] = {};
    CHECK_EQ(b.tunnelRead(accept.handle, got, sizeof(got)), (size_t)5);
    CHECK(memcmp(got, "hello", 5) == 0);

    CHECK_EQ(b.tunnelWrite(accept.handle, (const uint8_t*)"world!", 6), (size_t)6);
    CHECK(net.runUntil([&]() { return a.tunnelReadable(h) == 6; }, 2000));
    CHECK_EQ(a.tunnelRead(h, got, sizeof(got)), (size_t)6);
    CHECK(memcmp(got, "world!", 6) == 0);

    // Refused by the handler, and by a node with no handler at all.
    const int refused = a.tunnelOpen(2, 7);
    const int unhandled = a.tunnelOpen(3, 1);
    REQUIRE(refused >= 0);
    REQUIRE(unhandled >= 0);
    CHECK(net.runUntil([&]() {
        return stateIs(a, refused, BeeBusTunnelState::Refused) &&
               stateIs(a, unhandled, BeeBusTunnelState::Refused);
    }, 2000));
    CHECK_EQ(a.tunnelRefuseReason(refused), BEEBUS_TUN_REFUSED_BY_PEER);
    CHECK_EQ(a.tunnelRefuseReason(unhandled), BEEBUS_TUN_REFUSED_NO_HANDLER);
    CHECK_EQ(accept.offers, 2);
    (void)c;

    // A graceful close delivers what was written first.
    CHECK_EQ(a.tunnelWrite(h, (const uint8_t*)"bye", 3), (size_t)3);
    a.tunnelClose(h);
    CHECK(a.tunnelState(h) == BeeBusTunnelState::Closing);
    CHECK_EQ(a.tunnelWrite(h, (const uint8_t*)"x", 1), (size_t)0);
    CHECK(net.runUntil([&]() {
        return stateIs(a, h, BeeBusTunnelState::Closed) &&
               stateIs(b, accept.handle, BeeBusTunnelState::Closed);
    }, 3000));
    // The far end still has what arrived before the close.
    CHECK_EQ(b.tunnelRead(accept.handle, got, sizeof(got)), (size_t)3);
    CHECK(memcmp(got, "bye", 3) == 0);

    // Ended handles are freed by closing them again, and the slots reused.
    a.tunnelClose(h);
    a.tunnelClose(refused);
    a.tunnelRelease(unhandled);
    b.tunnelClose(accept.handle);
    CHECK(a.tunnelState(h) == BeeBusTunnelState::Free);
    CHECK(b.tunnelState(accept.handle) == BeeBusTunnelState::Free);

    const int again = a.tunnelOpen(2, 1);
    REQUIRE(again >= 0);
    CHECK((again & 0xFF) == (h & 0xFF));   // The same slot,
    CHECK(again != h);                     // but not the same handle
    CHECK(net.runUntil([&]() { return stateIs(a, again, BeeBusTunnelState::Open); }, 2000));
    CHECK(a.tunnelState(h) == BeeBusTunnelState::Free);

    // Releasing a running tunnel resets the other end.
    const int otherEnd = accept.handle;
    a.tunnelRelease(again);
    CHECK(net.runUntil([&]() { return stateIs(b, otherEnd, BeeBusTunnelState::Failed); }, 2000));
}

BB_TEST(tunnel_channels_run_out) {
    SimNetwork net(115200);
    BeeBusConfig small;
    small.tunnelChannels = 2;
    small.tunnelBufferBytes = 256;
    BeeBusAPI& a = net.add(1, small);
    BeeBusAPI& b = net.add(2, small);
    REQUIRE(net.formRing());
    b.onTunnelOpen([](int, uint8_t, uint8_t) { return true; });

    const int h1 = a.tunnelOpen(2, 1);
    const int h2 = a.tunnelOpen(2, 1);
    CHECK(h1 >= 0);
    CHECK(h2 >= 0);
    CHECK_EQ(a.tunnelOpen(2, 1), BEEBUS_TUNNEL_ERR_NO_CHANNEL);
    CHECK(net.runUntil([&]() {
        return stateIs(a, h1, BeeBusTunnelState::Open) && stateIs(a, h2, BeeBusTunnelState::Open);
    }, 2000));

    // Both of b's channels are taken by a's two tunnels, so b refuses a third
    // from anybody: here, a tunnel a opens after freeing one of its own.
    a.tunnelRelease(h1);
    const int h3 = a.tunnelOpen(2, 1);
    REQUIRE(h3 >= 0);
    // b still holds h1's far end (now Failed, not yet released), so it has no
    // channel to give.
    CHECK(net.runUntil([&]() { return stateIs(a, h3, BeeBusTunnelState::Refused); }, 2000));
    CHECK_EQ(a.tunnelRefuseReason(h3), BEEBUS_TUN_REFUSED_NO_CHANNEL);

    // Tunnels off altogether: opens fail at once, and peers are refused.
    SimNetwork net2(115200);
    BeeBusConfig none;
    none.tunnelChannels = BEEBUS_TUNNEL_NONE;
    BeeBusAPI& x = net2.add(1, none);
    BeeBusAPI& y = net2.add(2);
    REQUIRE(net2.formRing());
    CHECK_EQ(x.tunnelOpen(2, 1), BEEBUS_TUNNEL_ERR_DISABLED);
    const int toX = y.tunnelOpen(1, 1);
    REQUIRE(toX >= 0);
    CHECK(net2.runUntil([&]() { return stateIs(y, toX, BeeBusTunnelState::Refused); }, 2000));
    CHECK_EQ(y.tunnelRefuseReason(toX), BEEBUS_TUN_REFUSED_NO_CHANNEL);
}

// 100 KB each way at once, on a ring of four with topic traffic of its own,
// losing 5% of frames at every receiver.
BB_TEST(tunnel_100k_both_ways_under_loss) {
    SimNetwork net(115200, 7);
    net.stepUs = 100;
    BeeBusAPI& gw = net.add(1);
    BeeBusAPI& plc = net.add(2);
    BeeBusAPI& sensor = net.add(3);
    BeeBusAPI& panel = net.add(4);
    REQUIRE(net.formRing());
    net.medium.setLoss(0.05);

    // Topic traffic between the other two, all the way through.
    uint16_t counter = 0;
    uint16_t seenCounter = 0;
    CHECK(sensor.addTopic((uint16_t)1, &counter));
    CHECK(panel.registerTopic(3, (uint16_t)1, &seenCounter));
    CHECK(bb_accepted(panel.subscribe(3, 1)));
    int16_t setpoint = 0;
    CHECK(sensor.addHreg(10, &setpoint));

    Acceptor accept;
    accept.install(plc);
    const int h = gw.tunnelOpen(2, 1);
    REQUIRE(h >= 0);
    REQUIRE(net.runUntil([&]() { return stateIs(gw, h, BeeBusTunnelState::Open); }, 5000));

    const size_t total = 100 * 1024;
    StreamPump up(gw, h, plc, accept.handle, total, 11);
    StreamPump down(plc, accept.handle, gw, h, total, 23);

    uint64_t lastTick = net.nowMs();
    int16_t nextSetpoint = 1;
    uint16_t topicUpdatesSeen = 0;
    uint16_t lastSeen = 0;
    net.onStep = [&]() {
        up.pump();
        down.pump();
        if (net.nowMs() - lastTick >= 100) {
            lastTick = net.nowMs();
            counter++;
            panel.writeHreg(3, 10, nextSetpoint++);
        }
        if (seenCounter != lastSeen) {
            lastSeen = seenCounter;
            topicUpdatesSeen++;
        }
    };

    const uint64_t start = net.nowMs();
    const bool done = net.runUntil([&]() { return up.done() && down.done(); }, 240000);
    const uint64_t elapsed = net.nowMs() - start;
    net.onStep = nullptr;

    CHECK(done);
    CHECK(up.intact());
    CHECK(down.intact());
    CHECK_EQ(up.received(), total);
    CHECK_EQ(down.received(), total);
    CHECK(gw.tunnelState(h) == BeeBusTunnelState::Open);
    CHECK(topicUpdatesSeen > 10);
    CHECK(setpoint > 10);
    NOTE("100 KB each way in %.1f s at 115200 with 5%% loss on 4 nodes: %.0f B/s each way, "
         "%u frames damaged, %u tunnel resends at the gateway, %u at the controller",
         elapsed / 1000.0, total * 1000.0 / (double)(elapsed ? elapsed : 1),
         (unsigned)net.medium.framesDamaged, (unsigned)gw.tunnelRetransmissions(),
         (unsigned)plc.tunnelRetransmissions());
    NOTE("topic updates seen meanwhile: %u, setpoint writes landed: %d", topicUpdatesSeen,
         (int)setpoint);
}

// A peer that disappears mid-transfer fails the tunnel, by departure at once
// and by silence within the membership window; the handle is reusable after.
BB_TEST(tunnel_peer_lost) {
    SimNetwork net(115200);
    BeeBusAPI& a = net.add(1);
    BeeBusAPI& b = net.add(2);
    BeeBusAPI& c = net.add(3);
    REQUIRE(net.formRing());
    Acceptor acceptB, acceptC;
    acceptB.install(b);
    acceptC.install(c);

    // Silence: node 2 pulled off the bus mid-transfer.
    const int h = a.tunnelOpen(2, 1);
    REQUIRE(h >= 0);
    REQUIRE(net.runUntil([&]() { return stateIs(a, h, BeeBusTunnelState::Open); }, 2000));
    StreamPump flow(a, h, b, acceptB.handle, 64 * 1024, 5);
    net.onStep = [&]() { flow.pump(); };
    net.runMs(1500);
    CHECK(flow.received() > 0);
    const bb_time_t rotation = a.getRotationTime();

    net.transport(1).setMuted(true);
    const uint64_t mutedAt = net.nowMs();
    CHECK(net.runUntil([&]() { return stateIs(a, h, BeeBusTunnelState::Failed); }, 20000));
    const uint64_t failedAfter = net.nowMs() - mutedAt;
    net.onStep = nullptr;
    NOTE("silent peer: Failed after %u ms (rotation %u ms before the loss)",
         (unsigned)failedAfter, (unsigned)rotation);
    // The documented bound: the retries ((tunnelRetries + 1) x
    // rotationsTunnelResend own turns) or the membership window, whichever is
    // first. Generous against the measured rotation, which grows meanwhile.
    CHECK(failedAfter < 4000);

    // The handle is still ours until released, and then the slot is reused.
    CHECK(a.tunnelReadable(h) == 0 || a.tunnelReadable(h) > 0);
    a.tunnelClose(h);
    CHECK(a.tunnelState(h) == BeeBusTunnelState::Free);
    const int h2 = a.tunnelOpen(3, 1);
    REQUIRE(h2 >= 0);
    CHECK((h2 & 0xFF) == (h & 0xFF));
    REQUIRE(net.runUntil([&]() { return stateIs(a, h2, BeeBusTunnelState::Open); }, 3000));

    // Departure: node 3 leaves the ring properly mid-transfer, which fails the
    // tunnel as soon as the departure is heard.
    StreamPump flow2(a, h2, c, acceptC.handle, 64 * 1024, 9);
    net.onStep = [&]() { flow2.pump(); };
    net.runMs(1000);
    CHECK(flow2.received() > 0);
    c.disconnect();
    const uint64_t leftAt = net.nowMs();
    CHECK(net.runUntil([&]() { return stateIs(a, h2, BeeBusTunnelState::Failed); }, 5000));
    CHECK(c.tunnelState(acceptC.handle) == BeeBusTunnelState::Failed);
    NOTE("departed peer: Failed after %u ms", (unsigned)(net.nowMs() - leftAt));
    CHECK(net.nowMs() - leftAt < 500);
    net.onStep = nullptr;
}

// A node that restarts: its tunnels with the old instance end, and one
// opened to it the moment it is back (as a gateway does) opens with the new
// instance, and is not ended when the restart is noticed some turns later.
BB_TEST(tunnel_to_restarted_node) {
    SimNetwork net(115200, 5);
    BeeBusAPI& gw = net.add(1);
    net.add(2);
    net.add(3);
    REQUIRE(net.formRing());
    net.node(2).onTunnelOpen([](int, uint8_t, uint8_t) { return true; });

    const int before = gw.tunnelOpen(3, 1);
    REQUIRE(before >= 0);
    REQUIRE(net.runUntil([&]() { return stateIs(gw, before, BeeBusTunnelState::Open); }, 2000));

    // Gone without a word and back before the ring has noticed: the restart
    // is the only news, and it ends the tunnel with the old instance.
    net.kill(2);
    net.runMs(20);
    BeeBusAPI& back = net.start(2);
    int accepted = -1;
    net.as(2, [&]() {
        back.onTunnelOpen([&](int h, uint8_t, uint8_t) {
            accepted = h;
            return true;
        });
    });
    CHECK(net.runUntil([&]() { return stateIs(gw, before, BeeBusTunnelState::Failed); }, 5000));
    gw.tunnelRelease(before);

    // Removed and back: opened to the moment it is in the ring again, which
    // is before its first turns have said who it is now.
    CHECK(net.runUntil([&]() { return back.isConnected() && gw.getMemberCount() == 3; }, 10000));
    net.runMs(500);
    net.kill(2);
    CHECK(net.runUntil([&]() { return gw.getMemberCount() == 2; }, 5000));
    BeeBusAPI& again = net.start(2);
    accepted = -1;
    net.as(2, [&]() {
        again.onTunnelOpen([&](int h, uint8_t, uint8_t) {
            accepted = h;
            return true;
        });
    });
    REQUIRE(net.runUntil([&]() { return again.isConnected(); }, 10000));
    const int after = gw.tunnelOpen(3, 1);
    REQUIRE(after >= 0);
    CHECK(net.runUntil([&]() { return stateIs(gw, after, BeeBusTunnelState::Open); }, 3000));
    net.runMs(500);   // Past the new instance's announcements of itself
    CHECK(stateIs(gw, after, BeeBusTunnelState::Open));
    REQUIRE(accepted >= 0);

    const uint8_t hello[5] = {'h', 'e', 'l', 'l', 'o'};
    CHECK_EQ(gw.tunnelWrite(after, hello, sizeof(hello)), sizeof(hello));
    uint8_t got[8] = {};
    size_t n = 0;
    CHECK(net.runUntil([&]() {
        net.as(2, [&]() { n += again.tunnelRead(accepted, got + n, sizeof(got) - n); });
        return n == sizeof(hello);
    }, 2000));
    CHECK(std::memcmp(got, hello, sizeof(hello)) == 0);
}

// A reader that does not read stalls the writer, and nothing is lost: once it
// reads again every byte arrives, in order.
BB_TEST(tunnel_flow_control) {
    SimNetwork net(115200);
    BeeBusConfig config;
    config.tunnelBufferBytes = 2048;
    BeeBusAPI& a = net.add(1, config);
    BeeBusAPI& b = net.add(2, config);
    REQUIRE(net.formRing());
    Acceptor accept;
    accept.install(b);
    const int h = a.tunnelOpen(2, 1);
    REQUIRE(h >= 0);
    REQUIRE(net.runUntil([&]() { return stateIs(a, h, BeeBusTunnelState::Open); }, 2000));

    const size_t total = 20000;
    StreamPump flow(a, h, b, accept.handle, total, 3);
    flow.reading = false;
    net.onStep = [&]() { flow.pump(); };
    net.runMs(5000);

    // Stalled: the reader's buffer is full and so is the writer's.
    CHECK_EQ(b.tunnelReadable(accept.handle), (size_t)2048);
    CHECK_EQ(a.tunnelWritable(h), (size_t)0);
    CHECK(a.tunnelState(h) == BeeBusTunnelState::Open);
    const uint32_t resendsWhileStalled = a.tunnelRetransmissions();
    net.runMs(5000);
    CHECK(a.tunnelState(h) == BeeBusTunnelState::Open);
    CHECK_EQ(a.tunnelRetransmissions(), resendsWhileStalled);   // Waiting, not retrying

    flow.reading = true;
    CHECK(net.runUntil([&]() { return flow.done(); }, 30000));
    CHECK(flow.intact());
    CHECK_EQ(flow.received(), total);
    net.onStep = nullptr;
}

namespace {

// Over a radio: transparent modems, a serial side and an air side, a delay
// between modems with jitter on it, loss at each receiver. A gateway's session
// runs request and answer, as an IDE does through it; then a stream each way;
// then the peer falls silent and the tunnel says so. Nothing is configured for
// the link: every window and the frame size are what the nodes measure.
//
// BB_SEED picks the run, BB_MAXFRAME sets maxFrameBytes, BB_FRAMES lists every
// frame as it goes on the air, BB_TRACE prints every node's debug output.
struct RadioLink {
    const char* name;
    uint32_t serialBps;
    uint32_t airBps;
    uint32_t delayUs;
    uint32_t jitterUs;
    double loss;
    uint8_t nodes;
    uint16_t writeMax = 0;       // the modem's largest write (SimRadio::writeMaxBytes)
    uint32_t overheadUs = 10000; // a packet's air time beyond its bytes
    uint32_t backoffUs = 20000;
};

void runOverRadio(const RadioLink& link) {
    SimNetwork net(link.serialBps, getenv("BB_SEED") ? (uint64_t)atoi(getenv("BB_SEED")) : 5);
    net.stepUs = 500;
    sim::SimRadio radio;
    radio.airBitsPerSecond = link.airBps;
    radio.delayUs = link.delayUs;
    radio.jitterUs = link.jitterUs;
    radio.writeMaxBytes = link.writeMax;
    radio.overheadUs = link.overheadUs;
    radio.backoffUs = link.backoffUs;
    net.medium.setRadio(radio);
    if (getenv("BB_FRAMES")) net.medium.onTransmit = [&net](const sim::SimTransport*, const uint8_t* data, size_t len) {
        const std::vector<uint8_t> body = sim::unescapeFrame(data, len);
        if (body.size() > BEEBUS_HDR_FLAGS)
            fprintf(stderr, "F %8.3f %u->%u %4zu B flags %02x\n", net.nowMs() / 1000.0, (unsigned)body[BEEBUS_HDR_SRC],
                    (unsigned)body[BEEBUS_HDR_SRC + 1], body.size(), (unsigned)body[BEEBUS_HDR_FLAGS]);
    };
    BeeBusConfig config;
    if (link.writeMax) config.maxFrameBytes = link.writeMax;   // what the IDE sets for the modem
    if (getenv("BB_MAXFRAME")) config.maxFrameBytes = (uint16_t)atoi(getenv("BB_MAXFRAME"));
    BeeBusAPI& gw = net.add(1, config);
    BeeBusAPI& plc = net.add(2, config);
    for (uint8_t id = 3; id <= link.nodes; id++) net.add(id, config);
    static SimNetwork* traced = nullptr;
    traced = &net;
    if (getenv("BB_TRACE")) {
        for (size_t i = 0; i < net.size(); i++) {
            net.node(i).onDebug([](const char* category, const char* message) {
                if (strncmp(message, "TX", 2) == 0 || strncmp(message, "RX", 2) == 0) return;
                fprintf(stderr, "[%8.3f] %s %s\n", traced->nowMs() / 1000.0, category, message);
            });
        }
    }
    REQUIRE(net.formRing(600000));
    net.medium.setLoss(link.loss);
    NOTE("%s: ring of %u formed, rotation %u ms", link.name, (unsigned)link.nodes, (unsigned)gw.getRotationTime());

    Acceptor accept;
    accept.install(plc);
    const int h = gw.tunnelOpen(2, 1);
    REQUIRE(h >= 0);
    REQUIRE(net.runUntil([&]() { return stateIs(gw, h, BeeBusTunnelState::Open); }, 300000));

    // Request and answer, 800 bytes each, ten times.
    const size_t size = 800;
    uint8_t buf[1024];
    uint64_t longest = 0, total = 0;
    int answered = 0;
    for (int round = 0; round < 10; round++) {
        for (size_t i = 0; i < size; i++) buf[i] = (uint8_t)(round * 31 + i);
        size_t sent = 0, got = 0, back = 0, heard = 0;
        bool ok = true;
        const uint64_t t0 = net.nowMs();
        const bool done = net.runUntil([&]() {
            if (sent < size) sent += gw.tunnelWrite(h, buf + sent, size - sent);
            uint8_t in[1024];
            for (size_t k; (k = plc.tunnelRead(accept.handle, in, sizeof in)) > 0;) {
                for (size_t i = 0; i < k; i++) ok = ok && in[i] == (uint8_t)(round * 31 + got + i);
                got += k;
            }
            if (got == size && back < size) back += plc.tunnelWrite(accept.handle, buf + back, size - back);
            for (size_t k; (k = gw.tunnelRead(h, in, sizeof in)) > 0;) heard += k;
            return heard == size;
        }, 600000);
        const uint64_t ms = net.nowMs() - t0;
        if (!done || !ok) break;
        answered++;
        total += ms;
        if (ms > longest) longest = ms;
    }
    CHECK_EQ(answered, 10);
    CHECK(gw.tunnelState(h) == BeeBusTunnelState::Open);
    NOTE("%s: request and answer of 800 B, %d of 10, %.1f s on average, %.1f s the longest; "
         "%u resends at the gateway, %u at the node, the channel's longest queue %.1f s",
         link.name, answered, answered ? total / 1000.0 / answered : 0.0, longest / 1000.0,
         (unsigned)gw.tunnelRetransmissions(), (unsigned)plc.tunnelRetransmissions(),
         net.medium.radioQueueMaxNs / 1e9);

    // 8 KB each way at once.
    StreamPump up(gw, h, plc, accept.handle, 8 * 1024, 31);
    StreamPump down(plc, accept.handle, gw, h, 8 * 1024, 37);
    net.onStep = [&]() { up.pump(); down.pump(); };
    const uint64_t s0 = net.nowMs();
    const uint64_t busy0 = net.medium.busyNs, bytes0 = net.medium.bytesCarried, frames0 = net.medium.framesCarried;
    CHECK(net.runUntil([&]() { return up.done() && down.done(); }, 1800000));
    const uint64_t streamMs = net.nowMs() - s0;
    CHECK(up.intact());
    CHECK(down.intact());
    NOTE("%s: 8 KB each way in %.1f s, %.0f B/s each way; the air busy %.0f%%, %llu bytes in %llu frames, "
         "frames up to %u B",
         link.name, streamMs / 1000.0, 8 * 1024 * 1000.0 / (double)(streamMs ? streamMs : 1),
         (net.medium.busyNs - busy0) / 1e6 / (double)(streamMs ? streamMs : 1) * 100.0,
         (unsigned long long)(net.medium.bytesCarried - bytes0), (unsigned long long)(net.medium.framesCarried - frames0),
         (unsigned)gw.getFrameLimit());

    // The node falls silent mid-transfer: the tunnel fails.
    StreamPump more(gw, h, plc, accept.handle, 64 * 1024, 41);
    net.onStep = [&]() { more.pump(); };
    net.runMs(20000);
    net.transport(1).setMuted(true);
    const uint64_t mutedAt = net.nowMs();
    CHECK(net.runUntil([&]() { return stateIs(gw, h, BeeBusTunnelState::Failed); }, 1800000));
    net.onStep = nullptr;
    NOTE("%s: silent peer, Failed after %.1f s", link.name, (net.nowMs() - mutedAt) / 1000.0);
    // A frame the modem cannot take is lost whole: there must be none.
    NOTE("%s: the longest write %zu B, %llu over the modem's limit", link.name, net.medium.largestWrite,
         (unsigned long long)net.medium.writesTooLarge);
    if (link.writeMax) {
        CHECK_EQ(net.medium.writesTooLarge, 0ull);
        CHECK(net.medium.largestWrite <= link.writeMax);
    }
}

} // namespace

// A slow link: 9600 to the modem, 1200 on the air, 300 ms between modems
// with 200 ms of jitter, 5% lost, a ring of three.
BB_TEST(tunnel_over_radio) {
    runOverRadio({"radio", 9600, 1200, 300000, 200000, 0.05, 3});
}

// The serial side as slow as the air: the modem never queues more than the
// packet overhead adds.
BB_TEST(tunnel_over_radio_1200) {
    runOverRadio({"radio 1200/1200", 1200, 1200, 300000, 200000, 0.05, 3});
}

// A mesh: every frame relayed over several hops, so a second between modems
// with most of a second of jitter, and five nodes sharing the air.
BB_TEST(tunnel_over_mesh) {
    runOverRadio({"mesh", 9600, 1200, 1000000, 800000, 0.05, 5});
}

// A link with a write limit: 115200 to the link, 62.5 kbit/s between its ends,
// about 150 ms from a write to the far end's output, and a 200-byte limit past
// which a write is lost whole. maxFrameBytes is set to the limit.
BB_TEST(tunnel_over_packet_limit) {
    RadioLink limited{"packet limit", 115200, 62500, 100000, 100000, 0.02, 3};
    limited.writeMax = 200;
    limited.overheadUs = 30000;
    limited.backoffUs = 20000;
    runOverRadio(limited);
}

// The same radio with nothing lost: what queueing alone costs.
BB_TEST(tunnel_over_radio_clean) {
    runOverRadio({"radio, no loss", 9600, 1200, 300000, 200000, 0.0, 3});
}

// The same link at its slowest rate between its ends, 7 kbit/s, as one set for
// range would run: a full frame is most of a quarter of a second in transit.
BB_TEST(tunnel_over_packet_limit_slow) {
    RadioLink limited{"packet limit, slow", 115200, 7000, 100000, 100000, 0.02, 3};
    limited.writeMax = 200;
    limited.overheadUs = 60000;
    limited.backoffUs = 20000;
    runOverRadio(limited);
}

// A member that sends only short frames passes the token to one that answers
// with long ones, over a radio that carries a long frame as several packets.
// The answer's length is the sender's to choose: a pass given up after as long
// as this node's own frames take is repeated between the packets of the answer
// it waits for, and spoils it at every receiver. Every rotation the same, the
// tunnel over that frame fails.
BB_TEST(bystander_waits_for_long_answers_over_radio) {
    unsigned given = 0, longFrames = 0;
    for (uint64_t seed = 1; seed <= 6; seed++) {
        SimNetwork net(1200, seed);
        net.stepUs = 500;
        sim::SimRadio radio;
        radio.airBitsPerSecond = 1200;
        BeeBusAPI& gw = net.add(1);
        net.add(2);
        BeeBusAPI& plc = net.add(3);
        REQUIRE(net.formRing(600000));
        // Formed as a wire and moved apart little by little, so that one token
        // goes round and what is counted is this fault alone.
        for (radio.delayUs = 10000; radio.delayUs < 300000; radio.delayUs += radio.delayUs / 4) {
            net.medium.setRadio(radio);
            net.runMs(10000);
        }
        radio.jitterUs = 100000;
        net.medium.setRadio(radio);
        net.runMs(60000);

        Acceptor accept;
        accept.install(plc);
        const int h = gw.tunnelOpen(3, 1);
        REQUIRE(h >= 0);
        REQUIRE(net.runUntil([&]() { return stateIs(gw, h, BeeBusTunnelState::Open); }, 300000));

        // Passes the bystander gave up on and sent again, once long frames are
        // about; nothing is lost here, so each was given up too soon.
        unsigned longHere = 0, givenHere = 0;
        net.medium.onTransmit = [&](const sim::SimTransport* from, const uint8_t* data, size_t len) {
            const std::vector<uint8_t> body = sim::unescapeFrame(data, len);
            if (body.size() <= BEEBUS_HDR_FLAGS) return;
            if (from == &net.transport(2) && len > radio.packetBytes) longHere++;
            if (from == &net.transport(1) && longHere > 2 && (body[BEEBUS_HDR_FLAGS] & BEEBUS_HDR_REPEAT)) givenHere++;
        };
        StreamPump down(plc, accept.handle, gw, h, 24 * 1024, 43);
        net.onStep = [&]() { down.pump(); };
        const uint64_t t0 = net.nowMs();
        CHECK(net.runUntil([&]() { return down.done(); }, 1800000));
        net.onStep = nullptr;
        net.medium.onTransmit = nullptr;
        CHECK(down.intact());
        NOTE("seed %u: 24 KB in %.1f s, %u frames of more than a packet, %u passes given up by the bystander, %u resends",
             (unsigned)seed, (net.nowMs() - t0) / 1000.0, longHere, givenHere, (unsigned)plc.tunnelRetransmissions());
        given += givenHere;
        longFrames += longHere;
    }
    NOTE("%u passes given up around %u long frames", given, longFrames);
    CHECK(longFrames > 60);
    CHECK(given * 20 <= longFrames);
}
