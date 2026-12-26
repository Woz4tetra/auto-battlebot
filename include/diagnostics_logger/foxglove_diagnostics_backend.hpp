#pragma once

#include <google/protobuf/arena.h>

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "auto_battlebot/msg/diagnostics.pb.h"
#include "diagnostics_logger/diagnostics_backend_interface.hpp"
#include "mcap_recorder/mcap_recorder.hpp"
#include "publisher/output_channel.hpp"
#include "viz/viz_sink.hpp"

namespace auto_battlebot {
class FoxgloveDiagnosticsBackend : public DiagnosticsBackend {
   public:
    FoxgloveDiagnosticsBackend(std::shared_ptr<VizSink> sink,
                               std::shared_ptr<McapRecorder> mcap_recorder);
    void receive(const std::vector<DiagnosticStatusSnapshot> &snapshots) override;

   private:
    OutputChannel &channel_for(const std::string &module);

    std::shared_ptr<VizSink> sink_;
    std::shared_ptr<McapRecorder> mcap_recorder_;
    std::map<std::string, std::unique_ptr<OutputChannel>> channels_;
    std::vector<char> arena_block_;
    google::protobuf::Arena arena_;
};

void to_diagnostics_msg(const std::string &module,
                        const std::vector<const DiagnosticStatusSnapshot *> &snapshots,
                        msg::Diagnostics &message);
}  // namespace auto_battlebot
