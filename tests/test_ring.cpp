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
