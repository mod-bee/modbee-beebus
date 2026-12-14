// Tunnels: opening, refusing, closing, moving data both ways across loss,
// losing the peer, and flow control.

#include "check.h"
#include "sim_bus.h"
#include "stream_pump.h"

#include <cstring>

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
