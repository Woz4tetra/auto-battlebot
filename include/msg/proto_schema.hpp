#pragma once

#include <google/protobuf/descriptor.h>

#include <string>

#include "viz/schema.hpp"

namespace auto_battlebot {

std::string file_descriptor_set(const google::protobuf::FileDescriptor& file);

template <typename Message>
VizSchema proto_schema() {
    const google::protobuf::Descriptor* descriptor = Message::descriptor();
    return VizSchema::protobuf(std::string(descriptor->full_name()),
                               file_descriptor_set(*descriptor->file()));
}

}  // namespace auto_battlebot
