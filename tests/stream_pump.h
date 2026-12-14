#pragma once

// Drives one direction of a tunnel: writes a known pattern at one end as fast
// as the tunnel takes it, reads at the other, and checks every byte arrives
// once and in order.

#include <BeeBusGlobal.h>

class StreamPump {
public:
    StreamPump(BeeBusAPI& writer, int writeHandle, BeeBusAPI& reader, int readHandle,
               size_t total, uint32_t seed)
        : _writer(writer), _wh(writeHandle), _reader(reader), _rh(readHandle), _total(total),
          _seed(seed) {}

    // The byte at a position in the stream: varied enough that a byte dropped,
    // doubled or moved shows, and FLAG and ESC included so escaping is tested.
    uint8_t expected(size_t index) const {
        uint32_t x = (uint32_t)index * 2654435761u + _seed * 40503u;
        x ^= x >> 15;
        return (uint8_t)x;
    }

    bool reading = true;

    void pump() {
        uint8_t chunk[600];
        while (_written < _total) {
            size_t n = _total - _written;
            if (n > sizeof(chunk)) n = sizeof(chunk);
            for (size_t i = 0; i < n; i++) chunk[i] = expected(_written + i);
            const size_t taken = _writer.tunnelWrite(_wh, chunk, n);
            _written += taken;
            if (taken < n) break;
        }
        if (!reading) return;
        uint8_t in[1024];
        for (;;) {
            const size_t got = _reader.tunnelRead(_rh, in, sizeof(in));
            if (got == 0) break;
            for (size_t i = 0; i < got; i++) {
                if (in[i] != expected(_received + i)) _corrupt = true;
            }
            _received += got;
        }
    }

    bool done() const { return _received >= _total; }
    bool intact() const { return !_corrupt && _received <= _total; }
    size_t received() const { return _received; }
    size_t written() const { return _written; }

private:
    BeeBusAPI& _writer;
    int _wh;
    BeeBusAPI& _reader;
    int _rh;
    size_t _total;
    uint32_t _seed;
    size_t _written = 0;
    size_t _received = 0;
    bool _corrupt = false;
};
