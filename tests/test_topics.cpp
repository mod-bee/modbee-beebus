// Topics taken down and put back on a running node: what an application does
// when a new configuration replaces the old one without leaving the ring.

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
