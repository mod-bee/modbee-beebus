// Topics taken down and put back on a running node: what an application does
// when a new configuration replaces the old one without leaving the ring. And
// a subscriber that dies without a word and starts again.

#include "check.h"
#include "sim_bus.h"

#include <cstdio>

using sim::SimNetwork;

namespace {

struct Zone {
    bool enable = false;
    int16_t startTime = 0;
    bool running = false;
};

// Node 1's lists: three zones served from 1000, writable and queued with an
// answer time, the way a PLC serves an ARRAY OF STRUCT, and node 2's counter
// subscribed at 3000.
struct Lists {
    Zone zones[3];
    int32_t fromB = 0;

    bool serveAll(BeeBusAPI& node) {
        bool ok = true;
        node.reserveTopics(9, 1);
        for (int i = 0; i < 3; i++) {
            BeeBusServe terms;
            terms.writable = true;
            terms.settleMs = 50;
            const uint16_t base = (uint16_t)(1000 + i * 3);
            char name[32];
            std::snprintf(name, sizeof(name), "Z[%d].ENABLE", i + 1);
            ok = ok && node.serveRaw(base, BEEBUS_T_BOOL, &zones[i].enable, terms, name, 0);
            std::snprintf(name, sizeof(name), "Z[%d].STARTTIME", i + 1);
            ok = ok && node.serveRaw((uint16_t)(base + 1), BEEBUS_T_I16, &zones[i].startTime,
                                     terms, name, 0);
            std::snprintf(name, sizeof(name), "Z[%d].RUNNING", i + 1);
            ok = ok && node.serveRaw((uint16_t)(base + 2), BEEBUS_T_BOOL, &zones[i].running,
                                     terms, name, 0);
            for (uint16_t id = base; id < base + 3; id++) ok = ok && node.setTopicQueued(id, true);
        }
        ok = ok && node.registerTopicRaw(2, 3000, BEEBUS_T_I32, &fromB, "FromB", 0);
        ok = ok && bb_accepted(node.subscribe(2, 3000));
        return ok;
    }

    void removeAll(BeeBusAPI& node) {
        for (uint16_t id = 1000; id < 1009; id++) CHECK(node.removeTopic(id));
        node.unsubscribe(2, 3000);
        CHECK(node.unregisterTopic(2, 3000));
    }
};

} // namespace

// A served topic removed with removeTopic can be served again under the same
// id: the serve record goes with the topic.
BB_TEST(topic_served_removed_and_served_again) {
    BeeBusAPI node;
    sim::SimMedium medium;
    sim::SimTransport transport(medium);
    REQUIRE(node.begin(&transport, 1));

    int16_t first = 0;
    int16_t second = 0;
    BeeBusServe terms;
    terms.writable = true;
    REQUIRE(node.serve((uint16_t)1000, &first, terms));
    CHECK(!node.serve((uint16_t)1000, &second, terms));   // Twice is still refused
    CHECK(node.removeTopic(1000));
    CHECK(node.serve((uint16_t)1000, &second, terms));
    CHECK(node.unserve(1000));
    CHECK(!node.removeTopic(1000));
}

// The whole replacement on a ring: node 1 serves its zones and subscribes to
// node 2's counter, takes everything down, and puts it back on fresh
// variables. Node 2's binds and node 1's subscription carry on, on the new
// variables.
BB_TEST(topic_lists_replaced_on_running_node) {
    SimNetwork net(115200);
    BeeBusAPI& a = net.add(1);
    BeeBusAPI& b = net.add(2);
    REQUIRE(net.formRing());

    int32_t counter = 0;
    REQUIRE(b.addTopic((uint16_t)3000, &counter));
    Zone bound[3];
    for (int i = 0; i < 3; i++) {
        BeeBusBindTerms terms;
        terms.qos = BeeBusQoS::Confirmed;
        const uint16_t base = (uint16_t)(1000 + i * 3);
        CHECK(b.bind(1, base, &bound[i].enable, terms));
        CHECK(b.bind(1, (uint16_t)(base + 1), &bound[i].startTime, terms));
        CHECK(b.bind(1, (uint16_t)(base + 2), &bound[i].running, terms));
    }

    Lists* lists = new Lists();
    REQUIRE(lists->serveAll(a));
    counter = 41;
    CHECK(net.runUntil([&]() { return lists->fromB == 41; }, 3000));
    lists->zones[1].running = true;
    CHECK(net.runUntil([&]() { return bound[1].running; }, 3000));

    // The new configuration: same ids, new variables. The old ones are gone
    // for good, as a freed configuration's would be.
    lists->removeAll(a);
    Lists* replacement = new Lists();
    replacement->zones[0].startTime = 7;   // What the new configuration starts with
    delete lists;
    REQUIRE(replacement->serveAll(a));
    // Its subscribers are sent the new variable's value without a change.
    CHECK(net.runUntil([&]() { return bound[0].startTime == 7; }, 3000));

    counter = 42;
    CHECK(net.runUntil([&]() { return replacement->fromB == 42; }, 3000));
    replacement->zones[2].running = true;
    const uint64_t changedAt = net.nowMs();
    CHECK(net.runUntil([&]() { return bound[2].running; }, 20000));
    NOTE("a change on a re-served topic reached its bind after %u ms",
         (unsigned)(net.nowMs() - changedAt));
    CHECK_EQ(b.bindState(1, 1007), BeeBusBindState::InSync);
    delete replacement;
}

// An operator panel subscribes to everything it shows, some hundreds of
// topics. A program download to the running controller takes all of them down
// and puts them back, and every one has to reach the panel again.
BB_TEST(topic_lists_of_hundreds_replaced_on_running_node) {
    SimNetwork net(115200);
    BeeBusAPI& a = net.add(1);
    BeeBusAPI& b = net.add(2);
    REQUIRE(net.formRing());

    const int count = 300;
    static int32_t served[2][count], shown[count];
    for (int i = 0; i < count; i++) {
        served[0][i] = i + 1;
        shown[i] = 0;
        REQUIRE(a.addTopic((uint16_t)(1000 + i), &served[0][i]));
        BeeBusBindTerms terms;
        CHECK(b.bind(1, (uint16_t)(1000 + i), &shown[i], terms));
    }
    const auto all = [&](int plus) {
        for (int i = 0; i < count; i++) {
            if (shown[i] != i + plus) return false;
        }
        return true;
    };
    REQUIRE(net.runUntil([&]() { return all(1); }, 60000));

    for (int i = 0; i < count; i++) REQUIRE(a.removeTopic((uint16_t)(1000 + i)));
    for (int i = 0; i < count; i++) {
        served[1][i] = i + 2;
        REQUIRE(a.addTopic((uint16_t)(1000 + i), &served[1][i]));
    }
    CHECK(net.runUntil([&]() { return all(2); }, 60000));
    for (int i = 0; i < count; i++) served[1][i] = i + 3;
    CHECK(net.runUntil([&]() { return all(3); }, 60000));
}

namespace {

struct Restart {
    bool removed = false;         // Back after the ring dropped it, not before it noticed
    bool bulk = false;            // A transfer to it under way when it died
    bool subscribeLate = false;   // Subscribed once back in the ring, not at start
    BeeBusQoS qos = BeeBusQoS::Live;
    uint64_t seed = 1;
};

// Node 2 serves a counter that changes every cycle; node 3 subscribes to it,
// dies without a word (no LEFT) and starts again as a new process: the same
// id and the same lists, its clock from zero. Node 1 is a gateway with a
// transfer to node 3 in bulk mode when it died, ended once the tunnel fails.
void subscriberRestarts(const Restart& how) {
    SimNetwork net(115200, how.seed);
    BeeBusAPI& gw = net.add(1);
    BeeBusAPI& server = net.add(2);
    net.add(3);
    REQUIRE(net.formRing());

    int32_t counter = 0;
    int32_t seen = -1;
    REQUIRE(server.addTopic((uint16_t)4000, &counter));
    auto subscribe = [&](BeeBusAPI& node) {
        REQUIRE(node.registerTopicRaw(2, 4000, BEEBUS_T_I32, &seen, "Tick", 0));
        REQUIRE(bb_accepted(node.subscribe(2, 4000, 0.0f, 0, how.qos)));
    };
    subscribe(net.node(2));

    int handle = -1;
    uint8_t chunk[256] = {};
    uint64_t tick = net.nowMs();
    bool holding = false;   // As a gateway does: the hold renewed while the transfer runs
    net.onStep = [&]() {
        if (holding) gw.setBulk(3);
        if (net.nowMs() - tick >= 10) {   // A PLC cycle
            tick = net.nowMs();
            counter++;
        }
        if (handle >= 0 && gw.tunnelState(handle) == BeeBusTunnelState::Open) {
            gw.tunnelWrite(handle, chunk, sizeof(chunk));
        }
    };
    REQUIRE(net.runUntil([&]() { return seen > 0; }, 3000));
    net.runMs(1000);

    if (how.bulk) {
        net.node(2).onTunnelOpen([](int, uint8_t, uint8_t) { return true; });
        handle = gw.tunnelOpen(3, 1);
        REQUIRE(handle >= 0);
        REQUIRE(net.runUntil([&]() { return gw.tunnelState(handle) == BeeBusTunnelState::Open; },
                             3000));
        REQUIRE(gw.setBulk(3));
        holding = true;
        net.runMs(500);
    }

    net.kill(2);
    if (how.bulk) {
        // As a gateway does: the transfer is over when its tunnel is.
        CHECK(net.runUntil([&]() { return gw.tunnelState(handle) == BeeBusTunnelState::Failed; },
                           5000));
        holding = false;
        gw.clearBulk();
        gw.tunnelRelease(handle);
        handle = -1;
    }
    if (how.removed) {
        CHECK(net.runUntil([&]() { return server.getMemberCount() == 2; }, 5000));
        net.runMs(200);
    } else {
        net.runMs(30);
    }

    BeeBusAPI& back = net.start(2);
    seen = -1;
    net.as(2, [&]() {
        if (how.subscribeLate) {
            REQUIRE(back.registerTopicRaw(2, 4000, BEEBUS_T_I32, &seen, "Tick", 0));
        } else {
            subscribe(back);
        }
    });
    CHECK(net.runUntil([&]() { return back.isConnected() && back.getMemberCount() == 3; },
                       10000));
    if (how.subscribeLate) {
        net.as(2, [&]() { REQUIRE(bb_accepted(back.subscribe(2, 4000, 0.0f, 0, how.qos))); });
    }

    // The tick arrives, and keeps up: within a few cycles of the counter,
    // and soon. Values the publisher was still sending to the old instance
    // reach the new one before its subscription does; counted as the start
    // of its stream, they had every value of the real one discarded as a
    // stale copy until the count came round (128 values: seconds).
    CHECK(net.runUntil([&]() { return seen > 0; }, 3000));
    int32_t worst = 0;
    for (int i = 0; i < 40; i++) {   // Two seconds, every 50 ms
        net.runMs(50);
        if (counter - seen > worst) worst = counter - seen;
    }
    CHECK(worst <= 5);
    if (worst > 5) {
        NOTE("%s%s%s %s: fell %d values behind", how.removed ? "removed" : "blink",
             how.bulk ? ", bulk" : "", how.subscribeLate ? ", late" : "",
             how.qos == BeeBusQoS::Live ? "live" : "confirmed", (int)worst);
    }
    net.onStep = nullptr;
}

} // namespace

BB_TEST(topic_subscriber_restarts) {
    uint64_t seed = 31;
    for (int removed = 0; removed < 2; removed++) {
        for (int bulk = 0; bulk < 2; bulk++) {
            for (int late = 0; late < 2; late++) {
                for (int reliable = 0; reliable < 2; reliable++) {
                    Restart how;
                    how.removed = removed != 0;
                    how.bulk = bulk != 0;
                    how.subscribeLate = late != 0;
                    how.qos = reliable ? BeeBusQoS::Confirmed : BeeBusQoS::Live;
                    how.seed = seed++;
                    subscriberRestarts(how);
                }
            }
        }
    }
}

// A transfer in bulk mode holds a third node's subscription back; once it is
// over the values flow again, whichever end of it the subscriber or the
// publisher was.
BB_TEST(topic_flows_after_bulk) {
    uint64_t seed = 51;
    for (uint8_t bulkPeer = 2; bulkPeer <= 3; bulkPeer++) {
        for (int reliable = 0; reliable < 2; reliable++) {
            SimNetwork net(115200, seed++);
            BeeBusAPI& gw = net.add(1);
            BeeBusAPI& server = net.add(2);
            BeeBusAPI& client = net.add(3);
            REQUIRE(net.formRing());

            int32_t counter = 0;
            int32_t seen = -1;
            REQUIRE(server.addTopic((uint16_t)4000, &counter));
            REQUIRE(client.registerTopicRaw(2, 4000, BEEBUS_T_I32, &seen, "Tick", 0));
            REQUIRE(bb_accepted(client.subscribe(
                2, 4000, 0.0f, 0, reliable ? BeeBusQoS::Confirmed : BeeBusQoS::Live)));

            int handle = -1;
            uint8_t chunk[256] = {};
            uint64_t tick = net.nowMs();
            net.onStep = [&]() {
                if (net.nowMs() - tick >= 10) {
                    tick = net.nowMs();
                    counter++;
                }
                if (handle >= 0 && gw.tunnelState(handle) == BeeBusTunnelState::Open) {
                    gw.tunnelWrite(handle, chunk, sizeof(chunk));
                }
            };
            REQUIRE(net.runUntil([&]() { return seen > 0; }, 3000));

            net.byId(bulkPeer)->onTunnelOpen([](int, uint8_t, uint8_t) { return true; });
            handle = gw.tunnelOpen(bulkPeer, 1);
            REQUIRE(handle >= 0);
            REQUIRE(net.runUntil(
                [&]() { return gw.tunnelState(handle) == BeeBusTunnelState::Open; }, 3000));
            REQUIRE(gw.setBulk(bulkPeer));
            for (const uint64_t until = net.nowMs() + 2000; net.nowMs() < until;) {
                net.step();
                gw.setBulk(bulkPeer);   // Renewed while the transfer runs
            }
            gw.clearBulk();
            gw.tunnelClose(handle);
            handle = -1;

            const int32_t at = seen;
            CHECK(net.runUntil([&]() { return seen > at + 20; }, 3000));
            net.onStep = nullptr;
        }
    }
}

// A list longer than a page is walked once: every entry reported once, and
// the caller told once, when the last page is in.
BB_TEST(topic_list_fetched_once) {
    SimNetwork net(115200);
    BeeBusAPI& a = net.add(1);
    BeeBusAPI& b = net.add(2);
    REQUIRE(net.formRing());

    static float values[50];
    static char names[50][32];
    for (int i = 0; i < 50; i++) {
        std::snprintf(names[i], sizeof(names[i]), "Station/Pump %02d/Pressure", i);
        REQUIRE(b.addTopic(names[i], (uint16_t)(100 + i), &values[i]));
    }

    int reported[50] = {};
    int others = 0;
    int done = 0;
    BeeBusResult last = BeeBusResult::Queued;
    a.onTopicList([&](uint8_t, const BeeBusTopicEntry& entry) {
        if (entry.topicID >= 100 && entry.topicID < 150) {
            reported[entry.topicID - 100]++;
        } else {
            others++;
        }
    });
    a.onTopicComplete([&](uint8_t, uint16_t, uint8_t opcode, BeeBusResult result) {
        if (opcode != BEEBUS_TOP_LIST_REQUEST) return;
        done++;
        last = result;
    });
    REQUIRE(bb_accepted(a.fetchTopics(2)));
    CHECK(net.runUntil([&]() { return done > 0; }, 5000));
    net.runMs(5000);   // Long enough for any request left behind to time out and go again

    int once = 0;
    int twice = 0;
    for (int i = 0; i < 50; i++) {
        if (reported[i] == 1) once++;
        if (reported[i] > 1) twice++;
    }
    CHECK_EQ(once, 50);
    CHECK_EQ(twice, 0);
    CHECK_EQ(others, 0);
    CHECK_EQ(done, 1);
    CHECK(last == BeeBusResult::Immediate);
    CHECK_EQ(a.discoveredCount(2), 50);
    if (twice != 0 || done != 1) NOTE("%d entries reported more than once, %d completions", twice, done);
}

// A subscription the publisher refused because the topic was not there yet is
// asked for again when the publisher announces the topic with
// registerTopicWith: the subscriber gets its values without leaving the ring.
BB_TEST(topic_refused_then_announced_is_subscribed) {
    SimNetwork net(115200);
    BeeBusAPI& a = net.add(1);
    BeeBusAPI& b = net.add(2);
    REQUIRE(net.formRing());

    int32_t heard = 0;
    REQUIRE(a.registerTopic(2, "late", 3000, &heard));
    CHECK(bb_accepted(a.subscribe(2, 3000)));
    net.runMs(500);   // Node 2 has no topic 3000: refused

    int32_t counter = 7;
    REQUIRE(b.addTopic("late", 3000, &counter));
    CHECK(bb_accepted(b.registerTopicWith(1, 3000)));
    CHECK(net.runUntil([&]() { return heard == 7; }, 3000));
    counter = 8;
    CHECK(net.runUntil([&]() { return heard == 8; }, 3000));
}
