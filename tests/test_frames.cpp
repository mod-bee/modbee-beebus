// Frames up to BEEBUS_MAX_TX_BUFFER, and the ring's existing behaviour carried
// on them.

#include "check.h"
#include "sim_bus.h"

#include <cstring>
#include <string>

using sim::SimNetwork;

namespace {

// Sections in a frame, walked the way a receiver walks them.
size_t countSections(const std::vector<uint8_t>& body) {
    BeeBusHeader header;
    if (!BeeBusFrame::parseHeader(body.data(), (uint16_t)body.size(), header)) return 0;
    size_t count = 0;
    uint16_t pos = 0;
    BeeBusSection section;
    while (BeeBusFrame::nextSection(body.data(), (uint16_t)body.size(), header, pos, section)) {
        count++;
    }
    return count;
}

} // namespace

// The codec itself: a frame of exactly BEEBUS_MAX_TX_BUFFER bytes holding two
// sections of five hundred bytes each builds, verifies and walks.
BB_TEST(frame_codec_two_large_sections) {
    static_assert(BEEBUS_MAX_TX_BUFFER >= 1024, "the default frame is 1024 bytes");

    uint8_t frame[BEEBUS_MAX_TX_BUFFER];
    BeeBusHeader header;
    header.srcNodeID = 3;
    header.successorID = 4;
    header.flags = BEEBUS_HDR_HAS_SECTIONS;
    uint16_t pos = BeeBusFrame::buildHeader(frame, sizeof(frame), header);
    REQUIRE(pos == BEEBUS_HDR_FIXED_LEN);

    // Two sections that between them fill the frame to the last byte.
    const uint16_t room = (uint16_t)(sizeof(frame) - pos - 2);
    const uint16_t first = 505;
    const uint16_t second = (uint16_t)(room - 2 - first - 2);
    REQUIRE(second <= BEEBUS_SECTION_MAX_LEN);
    for (uint16_t len : {first, second}) {
        bb_packBE16(&frame[pos], (uint16_t)((7u << BEEBUS_SECTION_PDU_SHIFT) | len));
        pos += 2;
        frame[pos] = 9;   // DEST
        for (uint16_t i = 1; i < len; i++) frame[pos + i] = (uint8_t)(i * 31);
        pos = (uint16_t)(pos + len);
    }
    const uint16_t length = BeeBusFrame::finish(frame, sizeof(frame), pos);
    CHECK_EQ(length, (uint16_t)BEEBUS_MAX_TX_BUFFER);
    CHECK(BeeBusFrame::verifyCRC(frame, length));

    std::vector<uint8_t> body(frame, frame + length);
    CHECK_EQ(countSections(body), (size_t)2);

    // And a section longer than the length field can say is refused at the
    // header: nine bits are all a section has.
    CHECK(BEEBUS_SECTION_MAX_LEN == 511);
}

// A live node takes a 1024-byte frame off the wire, sections of a PDU type it
// does not know and all, without counting it as anything but a good frame.
BB_TEST(frame_full_size_received) {
    SimNetwork net(115200);
    BeeBusAPI& node = net.add(1);
    sim::SimTransport injector(net.medium);
    injector.begin();
    net.runMs(50);

    uint8_t frame[BEEBUS_MAX_TX_BUFFER];
    BeeBusHeader header;
    header.srcNodeID = 9;
    header.flags = BEEBUS_HDR_HAS_SECTIONS;
    uint16_t pos = BeeBusFrame::buildHeader(frame, sizeof(frame), header);
    const uint16_t room = (uint16_t)(sizeof(frame) - pos - 2);
    const uint16_t first = 505;
    const uint16_t second = (uint16_t)(room - 4 - first);
    for (uint16_t len : {first, second}) {
        bb_packBE16(&frame[pos], (uint16_t)((7u << BEEBUS_SECTION_PDU_SHIFT) | len));
        pos += 2;
        frame[pos] = 1;
        // FLAG and ESC bytes too, so the escaped frame is longer still.
        for (uint16_t i = 1; i < len; i++) frame[pos + i] = (uint8_t)(0x7C + (i % 4));
        pos = (uint16_t)(pos + len);
    }
    const uint16_t length = BeeBusFrame::finish(frame, sizeof(frame), pos);
    REQUIRE(length == BEEBUS_MAX_TX_BUFFER);

    const BeeBusIOStats before = node.getLinkStatistics();
    const std::vector<uint8_t> wire = sim::escapeFrame(frame, length);
    CHECK(wire.size() > 1200);
    injector.write(wire.data(), wire.size());
    net.runMs(300);

    const BeeBusIOStats after = node.getLinkStatistics();
    CHECK_EQ(after.framesReceived, before.framesReceived + 1);
    CHECK_EQ(after.crcErrors, before.crcErrors);
    CHECK_EQ(after.resyncs, before.resyncs);
    CHECK_EQ(after.framingErrors, before.framingErrors);
    injector.end();
}

// Three string writes queued together leave in one frame of more than 512
// bytes, the old limit, once the link has shown it carries them, and all three
// arrive.
BB_TEST(frame_over_old_limit_round_trips) {
    SimNetwork net(115200);
    BeeBusAPI& a = net.add(1);
    BeeBusAPI& b = net.add(2);
    REQUIRE(net.formRing());

    char texts[3][256] = {};
    for (int i = 0; i < 3; i++) CHECK(b.addString((uint16_t)(100 + i * 200), texts[i], 256));

    size_t largest = 0;
    size_t largestSections = 0;
    net.medium.onTransmit = [&](const sim::SimTransport* from, const uint8_t* data, size_t len) {
        if (from != &net.transport(0)) return;
        const std::vector<uint8_t> body = sim::unescapeFrame(data, len);
        if (body.size() > largest) {
            largest = body.size();
            largestSections = countSections(body);
        }
    };

    // Rounds until the limit has grown past what three of them take: frames
    // start small (BEEBUS_FRAME_START_BYTES) and grow once what a byte costs
    // has been measured and the link has carried the size before. Then one
    // more, which has the full size to fill.
    auto round = [&](int n) {
        largest = 0;
        largestSections = 0;
        std::string sent[3];
        for (int i = 0; i < 3; i++) {
            sent[i] = std::string(240, (char)('a' + (i + n * 3) % 26));
            sent[i][0] = (char)('0' + i);
            CHECK(bb_accepted(a.writeString(2, (uint16_t)(100 + i * 200), sent[i].c_str(),
                                            BeeBusDelivery::Confirmed)));
        }
        const bool arrived = net.runUntil([&]() {
            for (int i = 0; i < 3; i++) {
                if (sent[i] != texts[i]) return false;
            }
            return true;
        }, 5000);
        CHECK(arrived);
        net.runMs(200);
    };
    int rounds = 0;
    while (a.getFrameLimit() < 1024 && rounds < 8) round(rounds++);
    NOTE("%d rounds to grow the limit to %u", rounds, (unsigned)a.getFrameLimit());
    CHECK(a.getFrameLimit() >= 1024);
    round(rounds);
    CHECK(largest > 512);
    CHECK(largestSections >= 3);
    NOTE("largest frame from the writer: %zu bytes, %zu sections", largest, largestSections);
}

// The debug decoder names the bulk byte and its peer, and only when the
// frame claims one.
BB_TEST(frame_debug_shows_bulk) {
#ifdef DISABLE_BEEBUS_DEBUG
    NOTE("debug compiled out");
#else
    uint8_t frame[64];
    BeeBusHeader header;
    header.srcNodeID = 1;
    header.successorID = 2;
    header.bulk(3);
    uint16_t pos = BeeBusFrame::buildHeader(frame, sizeof(frame), header);
    REQUIRE(pos == BEEBUS_HDR_FIXED_LEN + 1);
    uint16_t length = BeeBusFrame::finish(frame, sizeof(frame), pos);
    REQUIRE(length != 0);
    char text[512];
    g_beebusDebug.analyzeFrame(frame, length, text, sizeof(text));
    CHECK(std::strstr(text, "Bulk:3") != nullptr);

    header = BeeBusHeader();
    header.srcNodeID = 1;
    header.successorID = 2;
    pos = BeeBusFrame::buildHeader(frame, sizeof(frame), header);
    length = BeeBusFrame::finish(frame, sizeof(frame), pos);
    g_beebusDebug.analyzeFrame(frame, length, text, sizeof(text));
    CHECK(std::strstr(text, "Bulk") == nullptr);
#endif
}

// What the ring did before this release still works on the larger frames:
// three nodes form a ring, registers are read and written, topics published.
BB_TEST(ring_registers_and_topics) {
    SimNetwork net(115200);
    BeeBusAPI& a = net.add(1);
    BeeBusAPI& b = net.add(5);
    BeeBusAPI& c = net.add(9);
    REQUIRE(net.formRing());
    CHECK_EQ(a.getMemberCount(), 3);
    const uint64_t collisionsFormed = net.medium.collisions;

    int16_t holding = 0;
    CHECK(b.addHreg(40, &holding));
    int16_t input = 1234;
    CHECK(c.addIreg(7, &input));

    CHECK(bb_accepted(a.writeHreg(5, 40, (int16_t)321, BeeBusDelivery::Confirmed)));
    int16_t readBack = 0;
    CHECK(bb_accepted(a.readIreg(9, 7, readBack)));

    float published = 1.5f;
    CHECK(c.addTopic((uint16_t)3, &published));
    float seen = 0.0f;
    CHECK(a.registerTopic(9, (uint16_t)3, &seen));
    CHECK(bb_accepted(a.subscribe(9, 3)));

    CHECK(net.runUntil([&]() { return holding == 321 && readBack == 1234 && seen == 1.5f; },
                       5000));
    published = 2.5f;
    CHECK(net.runUntil([&]() { return seen == 2.5f; }, 5000));
    // Once formed, one frame at a time: nobody talks over anybody.
    CHECK_EQ(net.medium.collisions, collisionsFormed);
    NOTE("rotation %u ms with three nodes at 115200", (unsigned)a.getRotationTime());
}

// An operation larger than the largest frame the link carries can never go:
// it is given up with TooLarge, said through onError, and nothing too long goes
// on the line (a modem with a packet limit would lose it whole, and every
// retry after it).
static int g_tooLargeErrors = 0;
BB_TEST(operation_larger_than_link_given_up) {
    SimNetwork net(115200);
    BeeBusConfig small;
    small.maxFrameBytes = 64;
    BeeBusAPI& a = net.add(1, small);
    BeeBusAPI& b = net.add(5, small);
    REQUIRE(net.formRing());
    size_t longest = 0;
    net.medium.onTransmit = [&](const sim::SimTransport*, const uint8_t*, size_t len) {
        if (len > longest) longest = len;
    };
    g_tooLargeErrors = 0;
    a.onError([](BeeBusError error, const char*) {
        if (error == BeeBusError::BufferOverflow) g_tooLargeErrors++;
    });

    int16_t regs[40] = {};
    for (uint16_t i = 0; i < 40; i++) CHECK(b.addHreg(i, &regs[i]));
    int16_t values[40];
    for (int i = 0; i < 40; i++) values[i] = (int16_t)(100 + i);
    CHECK(bb_accepted(a.writeHreg(5, 0, values)));       // 80 bytes of values: over 64
    int16_t one = 7;
    CHECK(bb_accepted(a.writeHreg(5, 0, one)));           // small: goes
    CHECK(net.runUntil([&]() { return regs[0] == 7 && a.getPendingOpCount() == 0; }, 5000));
    CHECK_EQ(g_tooLargeErrors, 1);
    CHECK_EQ(regs[1], 0);                                  // the large write never arrived
    CHECK(longest <= 64);
    NOTE("the longest frame on the line %zu B", longest);
}

// A member that dies just after the ring formed, before the ring has timed
// it or measured many rotations, is let go within the membership window, and
// the others carry on. The first turn after joining used to be timed from
// when the node began listening, which made the liveness windows a minute
// long, and an untimed successor was retried for ever: the ring stopped.
BB_TEST(ring_member_lost_soon_after_forming) {
    SimNetwork net(115200, 7);
    BeeBusAPI& a = net.add(1);
    BeeBusAPI& b = net.add(2);
    net.add(3);
    REQUIRE(net.formRing());

    net.kill(2);
    const uint64_t killedAt = net.nowMs();
    CHECK(net.runUntil([&]() { return a.getMemberCount() == 2 && b.getMemberCount() == 2; },
                       20000));
    const uint64_t after = net.nowMs() - killedAt;
    NOTE("a member lost as the ring formed was let go after %u ms", (unsigned)after);
    CHECK(after < 8000);

    // And the two left go on working together.
    int16_t value = 0;
    REQUIRE(b.addHreg(10, &value));
    CHECK(bb_accepted(a.writeHreg(2, 10, (int16_t)42)));
    CHECK(net.runUntil([&]() { return value == 42; }, 2000));
}
