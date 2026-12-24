#include "msg/proto_schema.hpp"

#include <google/protobuf/descriptor.pb.h>

#include <set>
#include <string>

namespace auto_battlebot {
namespace {

void add_with_dependencies(const google::protobuf::FileDescriptor& file,
                           std::set<std::string>& added, google::protobuf::FileDescriptorSet& set) {
    if (!added.insert(std::string(file.name())).second) return;
    for (int i = 0; i < file.dependency_count(); ++i) {
        add_with_dependencies(*file.dependency(i), added, set);
    }
    file.CopyTo(set.add_file());
}

}  // namespace

std::string file_descriptor_set(const google::protobuf::FileDescriptor& file) {
    google::protobuf::FileDescriptorSet set;
    std::set<std::string> added;
    add_with_dependencies(file, added, set);
    return set.SerializeAsString();
}

}  // namespace auto_battlebot
