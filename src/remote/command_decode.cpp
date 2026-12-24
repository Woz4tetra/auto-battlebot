#include "remote/command_decode.hpp"

#include <google/protobuf/json/json.h>
#include <spdlog/spdlog.h>

#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

namespace auto_battlebot::remote {
namespace {

using google::protobuf::Descriptor;
using google::protobuf::FieldDescriptor;
using google::protobuf::Message;

bool sender_must_set(const FieldDescriptor& field) {
    return !field.is_repeated() && field.containing_oneof() == nullptr;
}

void require_every_json_field(const nlohmann::json& object, const Descriptor& type) {
    if (!object.is_object()) throw std::invalid_argument("expected a JSON object");
    for (int i = 0; i < type.field_count(); ++i) {
        const FieldDescriptor& field = *type.field(i);
        auto it = object.find(std::string(field.name()));
        if (it == object.end()) it = object.find(std::string(field.json_name()));
        if (it == object.end()) {
            if (!sender_must_set(field)) continue;
            throw std::invalid_argument("missing field '" + std::string(field.name()) + "'");
        }
        if (field.message_type() != nullptr && it->is_object()) {
            require_every_json_field(*it, *field.message_type());
        }
    }
}

void refuse_unset_values(const Message& message) {
    const auto& reflection = *message.GetReflection();
    const Descriptor& type = *message.GetDescriptor();
    for (int i = 0; i < type.field_count(); ++i) {
        const FieldDescriptor& field = *type.field(i);
        if (field.is_repeated()) continue;
        if (field.message_type() != nullptr) {
            if (reflection.HasField(message, &field)) {
                refuse_unset_values(reflection.GetMessage(message, &field));
            } else if (sender_must_set(field)) {
                throw std::invalid_argument("missing field '" + std::string(field.name()) + "'");
            }
        } else if (field.enum_type() != nullptr) {
            const int value = reflection.GetEnumValue(message, &field);
            if (value == 0 || field.enum_type()->FindValueByNumber(value) == nullptr) {
                throw std::invalid_argument("field '" + std::string(field.name()) +
                                            "' has no valid value (" + std::to_string(value) + ")");
            }
        }
    }
}

void parse_json(std::string_view text, Message& out) {
    if (text.empty()) text = "{}";
    require_every_json_field(nlohmann::json::parse(text), *out.GetDescriptor());
    google::protobuf::json::ParseOptions options;
    options.ignore_unknown_fields = true;
    const auto status = google::protobuf::json::JsonStringToMessage(text, &out, options);
    if (!status.ok()) throw std::invalid_argument(std::string(status.message()));
}

void parse(std::string_view encoding, std::string_view payload, Message& out) {
    if (encoding == "json") {
        parse_json(payload, out);
    } else if (encoding == "protobuf") {
        if (!out.ParseFromArray(payload.data(), static_cast<int>(payload.size()))) {
            throw std::invalid_argument("malformed protobuf");
        }
    } else {
        throw std::invalid_argument("unsupported encoding '" + std::string(encoding) + "'");
    }
    refuse_unset_values(out);
}

}  // namespace

std::optional<RemoteCommand> decode_command(std::string_view topic, std::string_view encoding,
                                            const std::byte* data, size_t len) {
    const std::string_view payload(reinterpret_cast<const char*>(data), len);
    std::optional<RemoteCommand> result;
    bool matched = false;
    std::string valid;
    for_each_command_message([&]<typename Command>(std::type_identity<Command>) {
        const std::string_view name = command_topic<Command>();
        if (!valid.empty()) valid += ", ";
        valid += name;
        if (matched || name != topic) return;
        matched = true;
        try {
            Command command;
            parse(encoding, payload, command);
            result = std::move(command);
        } catch (const std::exception& e) {
            spdlog::warn("Refused {} ({}): {}", topic, encoding, e.what());
        }
    });
    if (!matched) spdlog::warn("Unknown command topic {} (valid: {})", topic, valid);
    return result;
}

}  // namespace auto_battlebot::remote
