#pragma once

#include <math.h>
#include <pb_decode.h>
#include <pb_encode.h>
#include <stddef.h>
#include <stdint.h>

namespace link_codec {

template <typename Message>
bool decode(const uint8_t *payload, size_t length, Message &out) {
    out = Message{};
    pb_istream_t stream = pb_istream_from_buffer(payload, length);
    return pb_decode(&stream, nanopb::MessageDescriptor<Message>::fields(), &out);
}

template <typename Message, size_t Size>
size_t encode(const Message &message, uint8_t (&out)[Size]) {
    static_assert(Size >= nanopb::MessageDescriptor<Message>::size, "buffer below the worst case");
    pb_ostream_t stream = pb_ostream_from_buffer(out, Size);
    if (!pb_encode(&stream, nanopb::MessageDescriptor<Message>::fields(), &message)) return 0;
    return stream.bytes_written;
}

inline void set_if_finite(float value, bool &has, float &field) {
    has = isfinite(value);
    field = has ? value : 0.0f;
}

}  // namespace link_codec
