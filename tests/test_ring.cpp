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
    // Node 1 may still think itself in, or may already have seen enough passes
    // go round it to ask back in: on a fast wire the others take longer to
    // remove it than it takes to notice. Either way it must be back soon.

    REQUIRE(net.runUntil([&]() { return b.isMember(1) && c.isMember(1) && a.isMember(2) && a.isMember(3); }, 1800000));
    const uint64_t backMs = net.nowMs() - droppedAt;
    NOTE("passed over: back in the ring %.1f s after it was removed, %.1f rotations of %u ms",
         backMs / 1000.0, (double)backMs / rotation, (unsigned)rotation);
    // Counted in passes heard (BEEBUS_PASSES_WITHOUT_TURN for each member),
    // well inside the rejoin timeout that would otherwise bring it back. That
    // timeout, like every liveness window, allows one full-length frame on top
    // of its rotations; at least its time on the line.
    const uint64_t frameMs = (uint64_t)BEEBUS_MAX_TX_BUFFER * 10000u / bitsPerSecond + 1;
    CHECK(backMs < ((uint64_t)rotation * BEEBUS_ROTATIONS_REJOIN + frameMs) / 2u);
    net.medium.onTransmit = nullptr;
}

} // namespace

BB_TEST(passed_over_member_rejoins) {
    passedOver(115200, nullptr, 5000);
}

// The same over the slow link of test_tunnel.cpp's tunnel_over_packet_limit:
// 115200 to the link, 62.5 kbit/s between its ends, 100 ms a hop with 100 ms
// of jitter, a 200-byte write limit.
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

// A ring with nobody waiting to join holds no window open for one: every pass
// is the token and nothing else, so the ring turns as fast as its members
// answer. A node that arrives later asks to join over the pass that crosses
// its address and is handed the token on the next one, a few rotations after
// it first hears the ring rather than after a sweep comes round to it.
namespace {

void lateJoiner(uint32_t bitsPerSecond, const sim::SimRadio* radio, uint64_t settleMs,
                const char* name) {
    SimNetwork net(bitsPerSecond, 17);
    if (radio != nullptr) {
        net.stepUs = 500;
        net.medium.setRadio(*radio);
    }
    BeeBusAPI& a = net.add(1);
    BeeBusAPI& c = net.add(3);
    REQUIRE(net.formRing(600000));
    net.runMs(settleMs);
    const uint32_t rotation = a.getRotationTime();
    REQUIRE(rotation > 0);

    unsigned frames = 0, solicits = 0;
    net.medium.onTransmit = [&](const sim::SimTransport*, const uint8_t* data, size_t len) {
        const std::vector<uint8_t> body = sim::unescapeFrame(data, len);
        if (body.size() <= BEEBUS_HDR_FLAGS) return;
        frames++;
        if (body[BEEBUS_HDR_FLAGS] & BEEBUS_HDR_SOLICIT) solicits++;
    };
    net.runMs((uint64_t)rotation * 50);
    CHECK(frames >= 50);
    CHECK_EQ(solicits, 0u);
    NOTE("%s: a ring of two, %u frames in 50 rotations of %u ms, %u of them solicitations", name,
         frames, (unsigned)rotation, solicits);

    // Node 2 sits between the two: in the gap of node 1's passes to 3.
    BeeBusAPI& b = net.add(2);
    const uint64_t t0 = net.nowMs();
    REQUIRE(net.runUntil([&]() {
        return a.isMember(2) && c.isMember(2) && b.isMember(1) && b.isMember(3) && b.isConnected();
    }, 600000));
    const uint64_t joinMs = net.nowMs() - t0;
    NOTE("%s: node 2 in %.2f s after it started, %.1f rotations; %u solicitations meanwhile", name,
         joinMs / 1000.0, (double)joinMs / rotation, solicits);
    CHECK_EQ(solicits, 0u);

    // In for good: the ring of three goes on without anyone dropped.
    const uint8_t before = a.getMemberCount();
    net.runMs((uint64_t)rotation * 60);
    CHECK_EQ(before, 3);
    CHECK(a.getMemberCount() == 3 && b.getMemberCount() == 3 && c.getMemberCount() == 3);
    net.medium.onTransmit = nullptr;
}

} // namespace

BB_TEST(late_node_joins_without_solicitation) {
    lateJoiner(115200, nullptr, 2000, "wire");
}

// The slow link of passed_over_member_rejoins_over_radio.
BB_TEST(late_node_joins_without_solicitation_over_radio) {
    sim::SimRadio radio;
    radio.airBitsPerSecond = 62500;
    radio.delayUs = 100000;
    radio.jitterUs = 100000;
    radio.packetBytes = 200;
    radio.writeMaxBytes = 200;
    radio.overheadUs = 30000;
    radio.backoffUs = 20000;
    lateJoiner(115200, &radio, 60000, "radio");
}

// A radio mesh that floods sends every frame again from every other modem a
// moment after it ends. A node that answers the token at once is drowned by
// those repeats and the pass is lost though both ends saw it go: the ring
// limps on retries. answerGap keeps every node quiet until the repeats are
// over, joining included. The radio is as measured on a bench of such modems
// set to 20 ms of random wait: about 85 ms from one node's write to another's
// serial port, 95% within 10 ms of that. What is left with the gap is the odd
// answer that comes later than the pass timeout allows, whose retry is then
// repeated over the next pass.
namespace {

struct RepeatRun {
    uint64_t repeatedOver = 0;   // packets lost under a repeat, in the measured stretch
    unsigned repeats = 0;        // frames sent again (REPEAT), in the measured stretch
    unsigned frames = 0;
    uint32_t rotation = 0;
    bool joined = false;
    uint8_t members[3] = {0, 0, 0};
};

RepeatRun repeatingRadio(bb_time_t answerGap) {
    sim::SimRadio radio;
    radio.airBitsPerSecond = 62500;
    radio.delayUs = 40000;
    radio.jitterUs = 20000;
    radio.packetBytes = 200;
    radio.writeMaxBytes = 200;
    radio.overheadUs = 30000;
    radio.backoffUs = 20000;
    radio.repeatWithinUs = 20000;

    // BB_SEED picks the run.
    SimNetwork net(115200, getenv("BB_SEED") ? (uint64_t)atoi(getenv("BB_SEED")) : 23);
    net.stepUs = 500;
    net.medium.setRadio(radio);
    BeeBusConfig config;
    config.answerGap = answerGap;
    BeeBusAPI& a = net.add(1, config);
    BeeBusAPI& c = net.add(3, config);
    RepeatRun run;
    if (!net.formRing(600000)) return run;
    net.runMs(30000);

    // Node 2 joins between them: its request has to wait out the repeats too.
    BeeBusAPI& b = net.add(2, config);
    run.joined = net.runUntil([&]() {
        return a.isMember(2) && c.isMember(2) && b.isMember(1) && b.isMember(3) && b.isConnected();
    }, 600000);
    if (!run.joined) return run;
    net.runMs(30000);

    run.rotation = a.getRotationTime();
    const uint64_t before = net.medium.packetsRepeatedOver;
    net.medium.onTransmit = [&](const sim::SimTransport*, const uint8_t* data, size_t len) {
        const std::vector<uint8_t> body = sim::unescapeFrame(data, len);
        if (body.size() <= BEEBUS_HDR_FLAGS) return;
        run.frames++;
        if (body[BEEBUS_HDR_FLAGS] & BEEBUS_HDR_REPEAT) run.repeats++;
    };
    net.runMs(300000);
    net.medium.onTransmit = nullptr;
    run.repeatedOver = net.medium.packetsRepeatedOver - before;
    run.members[0] = a.getMemberCount();
    run.members[1] = b.getMemberCount();
    run.members[2] = c.getMemberCount();
    return run;
}

} // namespace

BB_TEST(answer_gap_over_repeating_radio) {
    // Without the gap the model has to show the loss, or the test proves nothing.
    // Without it nothing gets better, or the node does not even get in.
    const RepeatRun bare = repeatingRadio(0);
    NOTE("no gap: joined %d, %u frames in 300 s, rotation %u ms, %llu lost under a repeat, %u sent again",
         bare.joined, bare.frames, (unsigned)bare.rotation, (unsigned long long)bare.repeatedOver, bare.repeats);
    CHECK(!bare.joined || bare.repeatedOver > 20);

    const RepeatRun gap = repeatingRadio(50);
    NOTE("50 ms gap: %u frames in 300 s, rotation %u ms, %llu lost under a repeat, %u sent again",
         gap.frames, (unsigned)gap.rotation, (unsigned long long)gap.repeatedOver, gap.repeats);
    REQUIRE(gap.joined);
    CHECK(gap.frames > 500);
    CHECK(gap.repeatedOver * 200 <= gap.frames);    // at most one frame in 200
    CHECK(!bare.joined || gap.repeatedOver * 10 <= bare.repeatedOver);
    CHECK(gap.members[0] == 3 && gap.members[1] == 3 && gap.members[2] == 3);
}

// BeeBus over UDP: every frame arrives whole, at once, so the line has no byte
// time to measure. A node that starts after the ring is running (or one that
// restarts) still asks to join and is let in.
BB_TEST(late_node_joins_over_datagrams) {
    lateJoiner(0, nullptr, 2000, "datagrams");
}

// A second token. While a ring forms over a link with delay, and when a pass is
// repeated because its answer came a moment late, two tokens can go round. A
// node that hears another pass while it holds one drops its own, but over a
// radio it holds one for a moment and the other is always in the air: both went
// round for good. Now the lowest member sees it from the order of the turns.
BB_TEST(second_token_let_go_over_radio) {
    unsigned after = 0, rings = 0;
    for (uint64_t seed = 1; seed <= 16; seed++) {
        SimNetwork net(9600, seed);
        net.stepUs = 500;
        sim::SimRadio radio;
        radio.airBitsPerSecond = 9600;
        radio.delayUs = 50000;
        radio.jitterUs = 20000;
        net.medium.setRadio(radio);
        for (uint8_t id = 1; id <= 4; id++) net.add(id);
        REQUIRE(net.formRing(600000));
        net.runMs(540000);
        // A minute of turns: with one token each is taken by the member the
        // one before it named.
        unsigned turns = 0, out = 0;
        uint8_t named = 0;
        net.medium.onTransmit = [&](const sim::SimTransport*, const uint8_t* data, size_t len) {
            const std::vector<uint8_t> body = sim::unescapeFrame(data, len);
            if (body.size() <= BEEBUS_HDR_FLAGS || (body[BEEBUS_HDR_FLAGS] & BEEBUS_HDR_REPEAT)) return;
            turns++;
            if (named != 0 && body[BEEBUS_HDR_SRC] != named) out++;
            named = body[BEEBUS_HDR_SRC + 1];
        };
        net.runMs(60000);
        net.medium.onTransmit = nullptr;
        CHECK(turns > 300);
        for (size_t i = 0; i < net.size(); i++) CHECK_EQ((unsigned)net.node(i).getMemberCount(), 4u);
        rings++;
        if (out * 10 > turns) after++;
    }
    NOTE("%u of %u rings with more than one token after ten minutes", after, rings);
    CHECK(after <= 2);
}
