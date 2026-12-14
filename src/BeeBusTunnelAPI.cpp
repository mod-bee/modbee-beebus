#include "BeeBusGlobal.h"
#include "BeeBusNoExcept.h"

// The public face of tunnels and bulk mode. Each call takes the node's lock,
// as every other call does, and hands over to BeeBusTunnels or the protocol.

bool BeeBusAPI::setTopicUrgent(uint16_t topicID, bool urgent) {
    BEEBUS_GUARD();
    if (!_protocol) return false;

    BeeBusTopicMap& map = _protocol->getTopicMap();
    const uint16_t index = map.localIndex(topicID);
    if (index == BEEBUS_TOPIC_NONE) return false;
    BeeBusLocalTopic& t = map.localAt(index);
    t.localFlags = (uint8_t)(urgent ? (t.localFlags | BEEBUS_TOPIC_L_URGENT)
                                    : (t.localFlags & ~BEEBUS_TOPIC_L_URGENT));
    return true;
}

// --- Tunnels ---

int BeeBusAPI::tunnelOpen(uint8_t node, uint8_t purpose) {
    BEEBUS_GUARD();
    if (!_protocol) return BEEBUS_TUNNEL_ERR_DISABLED;
    if (_protocol->hasDuplicateNodeID() || !_protocol->isConnected()) {
        return BEEBUS_TUNNEL_ERR_NOT_CONNECTED;
    }
    return _protocol->tunnels().open(node, purpose);
}

void BeeBusAPI::onTunnelOpen(BeeBusTunnelOpenHandler handler) {
    BEEBUS_GUARD();
    if (_protocol) _protocol->tunnels().onOpen(handler);
}

size_t BeeBusAPI::tunnelWrite(int handle, const uint8_t* data, size_t length) {
    BEEBUS_GUARD();
    return _protocol ? _protocol->tunnels().write(handle, data, length) : 0;
}

size_t BeeBusAPI::tunnelWritable(int handle) const {
    BEEBUS_GUARD();
    return _protocol ? _protocol->tunnels().writable(handle) : 0;
}

size_t BeeBusAPI::tunnelRead(int handle, uint8_t* buffer, size_t max) {
    BEEBUS_GUARD();
    return _protocol ? _protocol->tunnels().read(handle, buffer, max) : 0;
}

size_t BeeBusAPI::tunnelReadable(int handle) const {
    BEEBUS_GUARD();
    return _protocol ? _protocol->tunnels().readable(handle) : 0;
}

BeeBusTunnelState BeeBusAPI::tunnelState(int handle) const {
    BEEBUS_GUARD();
    return _protocol ? _protocol->tunnels().state(handle) : BeeBusTunnelState::Free;
}

uint8_t BeeBusAPI::tunnelPeer(int handle) const {
    BEEBUS_GUARD();
    return _protocol ? _protocol->tunnels().peer(handle) : 0;
}

uint8_t BeeBusAPI::tunnelPurpose(int handle) const {
    BEEBUS_GUARD();
    return _protocol ? _protocol->tunnels().purpose(handle) : 0;
}

uint8_t BeeBusAPI::tunnelRefuseReason(int handle) const {
    BEEBUS_GUARD();
    return _protocol ? _protocol->tunnels().refuseReason(handle) : 0;
}

void BeeBusAPI::tunnelClose(int handle) {
    BEEBUS_GUARD();
    if (_protocol) _protocol->tunnels().close(handle);
}

void BeeBusAPI::tunnelRelease(int handle) {
    BEEBUS_GUARD();
    if (_protocol) _protocol->tunnels().releaseHandle(handle);
}

uint32_t BeeBusAPI::tunnelRetransmissions() const {
    BEEBUS_GUARD();
    return _protocol ? _protocol->tunnels().retransmissions() : 0;
}

// --- Bulk mode ---

bool BeeBusAPI::setBulk(uint8_t peerNode, uint32_t durationMs) {
    BEEBUS_GUARD();
    return _protocol != nullptr && _protocol->setBulk(peerNode, durationMs);
}

void BeeBusAPI::clearBulk() {
    BEEBUS_GUARD();
    if (_protocol) _protocol->clearBulk();
}

bool BeeBusAPI::bulkActive() const {
    BEEBUS_GUARD();
    return _protocol != nullptr && _protocol->bulkActive();
}

uint8_t BeeBusAPI::bulkHolder() const {
    BEEBUS_GUARD();
    return _protocol ? _protocol->bulkHolder() : 0;
}

uint8_t BeeBusAPI::bulkPeer() const {
    BEEBUS_GUARD();
    return _protocol ? _protocol->bulkPeer() : 0;
}
