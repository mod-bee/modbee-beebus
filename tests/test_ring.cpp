// The ring itself: a token lost with every survivor still there is made again,
// and soon enough that nobody has been given up on meanwhile.

#include "check.h"
#include "sim_bus.h"

using sim::SimNetwork;

// Node 2 hands the token to 3, 3 misses the frame, and 2 dies before it can
// try again: the token is gone and nobody alive is waiting on a pass. Node 1,
// the lowest member, regenerates it once the ring has been quiet for longer
// than any pass may legitimately take, which is well inside the window after
// which a silent member is dropped. So the token is back while node 2 still
// counts as a member everywhere.
namespace {

void loseToken(uint32_t bitsPerSecond, const sim::SimRadio* radio, uint64_t settleMs) {
    SimNetwork net(bitsPerSecond, 7);
    if (radio != nullptr) {
        net.stepUs = 500;
        net.medium.setRadio(*radio);
    }
    BeeBusAPI& a = net.add(1);
    net.add(2);
    BeeBusAPI& c = net.add(3);
    REQUIRE(net.formRing(600000));
    net.runMs(settleMs);   // Estimates settled
    const uint32_t rotation = a.getRotationTime();
    REQUIRE(rotation > 0);
    uint64_t reclaimMs = 0;

    bool armed = true, killNow = false;
    uint64_t lostAt = 0, backAt = 0, unmuteAt = 0;
    net.medium.onTransmit = [&](const sim::SimTransport*, const uint8_t* data, size_t length) {
        const std::vector<uint8_t> body = sim::unescapeFrame(data, length);
        if (body.size() < BEEBUS_MIN_FRAME_LEN) return;
        const uint8_t src = body[BEEBUS_HDR_SRC], next = body[BEEBUS_HDR_SRC + 1];
        const bool repeat = (body[BEEBUS_HDR_FLAGS] & BEEBUS_HDR_REPEAT) != 0;
        if (armed && src == 2 && next == 3 && !repeat) {
            armed = false;
            net.transport(2).setMuted(true);   // 3 does not hear it
            killNow = true;
            lostAt = net.nowMs();
            reclaimMs = a.getTokenReclaimTimeout();
            unmuteAt = lostAt + 50;
        } else if (lostAt != 0 && backAt == 0 && (src == 1 || src == 3) && next != 0 && next != src) {
            backAt = net.nowMs();
        }
    };
    net.onStep = [&]() {
        if (killNow) {
            killNow = false;
            net.kill(1);
        }
        if (unmuteAt != 0 && net.nowMs() >= unmuteAt) {
            unmuteAt = 0;
            net.transport(2).setMuted(false);
        }
    };

    REQUIRE(net.runUntil([&]() { return lostAt != 0; }, 600000));
    CHECK(net.runUntil([&]() { return backAt != 0; }, 1800000));
    CHECK(a.isMember(2));
    CHECK(c.isMember(2));

    // Node 1 counts the quiet from the dead node's last frame, a moment after
    // it went out, and tests it as it polls: one rotation more is plenty.
    CHECK(backAt - lostAt <= reclaimMs + rotation);
    NOTE("token lost with its holder, made again after %.1f s (window %.1f s), %.1f rotations of %u ms",
         (backAt - lostAt) / 1000.0, reclaimMs / 1000.0, (double)(backAt - lostAt) / rotation, (unsigned)rotation);

    // And the ring goes on without the dead node.
    CHECK(net.runUntil([&]() { return !a.isMember(2) && !c.isMember(2); }, 1800000));
    net.medium.onTransmit = nullptr;
    net.onStep = nullptr;
}

} // namespace

BB_TEST(lost_token_regenerated) {
    loseToken(115200, nullptr, 5000);
}

// The same over a radio (9600 to the modem, 1200 on the air, 300 ms with 200 ms
// of jitter), where a rotation's allowance runs to tens of seconds and a
// reclaim window counted in whole retry budgets came after the membership one.
BB_TEST(lost_token_regenerated_over_radio) {
    sim::SimRadio radio;
    radio.airBitsPerSecond = 1200;
    radio.delayUs = 300000;
    radio.jitterUs = 200000;
    loseToken(9600, &radio, 120000);
}

// A window of several rotations counts the spread once for the whole span:
// sixteen rotations of 1000 ms that vary by 100 ms are 16 s plus 4 × 100 ms
// × 4, not sixteen times 1400 ms. Floor and ceiling hold per rotation.
BB_TEST(window_counts_spread_once) {
    BeeBusEstimator rotation;
    rotation.addSample(1000);   // srtt 1000, rttvar 500
    for (int i = 0; i < 40; i++) rotation.addSample(i % 2 ? 1100 : 900);
    const bb_time_t mean = rotation.smoothed(), spread = rotation.variation();
    CHECK(mean >= 950 && mean <= 1050);
    CHECK(spread > 0 && spread <= 200);

    CHECK_EQ(rotation.timeoutOver(1, 0), rotation.timeout(0));
    CHECK_EQ(rotation.timeoutOver(16, 0), mean * 16 + 4 * spread * 4);
    CHECK(rotation.timeoutOver(16, 0) < 16 * rotation.timeout(0));
    CHECK_EQ(rotation.timeoutOver(0, 0), (bb_time_t)0);
    CHECK_EQ(rotation.timeoutOver(16, 5000), (bb_time_t)(16 * 5000));
    CHECK_EQ(rotation.timeoutOver(4, BEEBUS_TIMING_CEILING_MS * 2), (bb_time_t)(4 * BEEBUS_TIMING_CEILING_MS));

    CHECK_EQ(bb_isqrt64(0), (uint64_t)0);
    CHECK_EQ(bb_isqrt64(15), (uint64_t)3);
    CHECK_EQ(bb_isqrt64(16), (uint64_t)4);
    CHECK_EQ(bb_isqrt64(UINT64_MAX), (uint64_t)0xFFFFFFFFu);
}

// A member the ring has gone round and then removed, while it still hears the
// rest of the ring: a radio modem whose transmitter stalled for a while. Every
// frame it hears is the ring's own token traffic, so it never reclaims, and it
// believes itself a member, so it answers no solicitation. It has to notice
// that the token goes round without it and rejoin, in a few laps rather than
// the thirty rotations of the rejoin timeout.
namespace {

void passedOver(uint32_t bitsPerSecond, const sim::SimRadio* radio, uint64_t settleMs) {
    SimNetwork net(bitsPerSecond, 11);
    if (radio != nullptr) {
        net.stepUs = 500;
        net.medium.setRadio(*radio);
    }
    BeeBusAPI& a = net.add(1);
    BeeBusAPI& b = net.add(2);
    BeeBusAPI& c = net.add(3);
    REQUIRE(net.formRing(600000));
    net.runMs(settleMs);
    const uint32_t rotation = c.getRotationTime();
    REQUIRE(rotation > 0);

    // What node 1 sends reaches nobody until both others have removed it;
    // it goes on hearing them throughout.
    bool filtering = true;
    net.medium.onTransmit = [&](const sim::SimTransport* from, const uint8_t*, size_t) {
        const bool cut = filtering && from == &net.transport(0);
        net.transport(1).setDeaf(cut);
        net.transport(2).setDeaf(cut);
    };
    REQUIRE(net.runUntil([&]() { return !b.isMember(1) && !c.isMember(1); }, 1800000));
    filtering = false;
    net.transport(1).setDeaf(false);
    net.transport(2).setDeaf(false);
    const uint64_t droppedAt = net.nowMs();
    CHECK(a.isMember(3));   // Node 1 still thinks itself in

    REQUIRE(net.runUntil([&]() { return b.isMember(1) && c.isMember(1) && a.isMember(2) && a.isMember(3); }, 1800000));
    const uint64_t backMs = net.nowMs() - droppedAt;
    NOTE("passed over: back in the ring %.1f s after it was removed, %.1f rotations of %u ms",
         backMs / 1000.0, (double)backMs / rotation, (unsigned)rotation);
    // Counted in passes heard (BEEBUS_PASSES_WITHOUT_TURN for each member),
    // well inside the rejoin timeout that would otherwise bring it back.
    CHECK(backMs < (uint64_t)rotation * BEEBUS_ROTATIONS_REJOIN / 2u);
    net.medium.onTransmit = nullptr;
}

} // namespace

BB_TEST(passed_over_member_rejoins) {
    passedOver(115200, nullptr, 5000);
}

// The same behind Ebyte's E52 LoRa mesh modem as measured on the bench
// (test_tunnel.cpp, tunnel_over_e52): 115200 to the modem, 62.5 kbps on the
// air, 100 ms a hop with 100 ms of jitter, packets of 200 bytes.
BB_TEST(passed_over_member_rejoins_over_radio) {
    sim::SimRadio radio;
    radio.airBitsPerSecond = 62500;
    radio.delayUs = 100000;
    radio.jitterUs = 100000;
    radio.packetBytes = 200;
    radio.writeMaxBytes = 200;
    radio.overheadUs = 30000;
    radio.backoffUs = 20000;
    passedOver(115200, &radio, 60000);
}
