#include "runner.hpp"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <future>
#include <magic_enum.hpp>
#include <opencv2/core.hpp>
#include <stdexcept>

#include "msg/camera_conversions.hpp"
#include "msg/enum_conversions.hpp"
#include "remote/field_projection.hpp"
#include "time/loop_pacer.hpp"
#include "time_utils.hpp"

namespace auto_battlebot {
namespace {

std::string lowercase(std::string_view text) {
    std::string out(text);
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return out;
}

void set_point(const remote::ImagePoint &point, msg::ImagePoint *out) {
    out->set_u(point.u);
    out->set_v(point.v);
}

}  // namespace

Runner::Runner(
    const RunnerConfiguration &runner_config, std::shared_ptr<RgbdCameraInterface> camera,
    std::shared_ptr<HealthLogger> health_logger, std::shared_ptr<MaskModelInterface> field_model,
    std::shared_ptr<FieldFilterInterface> field_filter,
    std::shared_ptr<KeypointModelInterface> keypoint_model,
    std::shared_ptr<KeypointHeightGate> height_gate,
    std::shared_ptr<ControlLoopInterface> control_loop,
    std::shared_ptr<PublisherInterface> publisher, SystemActionCallback system_action_callback,
    ProfileSelectCallback profile_select_callback, std::shared_ptr<McapRecorder> mcap_recorder,
    std::shared_ptr<ClockInterface> clock, RunnerRemote remote)
    : runner_config_(runner_config),
      camera_(camera),
      field_model_(field_model),
      field_filter_(field_filter),
      keypoint_model_(keypoint_model),
      height_gate_(std::move(height_gate)),
      control_loop_(std::move(control_loop)),
      publisher_(publisher),
      mcap_recorder_(std::move(mcap_recorder)),
      clock_(std::move(clock)),
      system_action_callback_(std::move(system_action_callback)),
      profile_select_callback_(std::move(profile_select_callback)),
      remote_(std::move(remote)),
      command_log_(mcap_recorder_),
      runtime_opponent_count_(runner_config_.default_opponent_count),
      initialized_(false),
      autonomy_enabled_(runner_config_.autonomy_enabled_by_default),
      behavior_mode_(runner_config_.default_behavior_mode),
      auto_tracking_(runner_config_.auto_tracking_by_default),
      initial_field_description_(),
      diagnostics_logger_(DiagnosticsLogger::get_logger("runner")),
      health_logger_(std::move(health_logger)),
      prev_tick_start_(std::chrono::steady_clock::now()),
      constructed_at_(prev_tick_start_),
      field_init_worker_(std::make_unique<FieldInitWorker>(field_model_, field_filter_)) {
    if (!remote_.commands) throw std::invalid_argument("RunnerRemote.commands must not be null");
    remote_.commands->set_on_system_action([camera = std::weak_ptr<RgbdCameraInterface>(camera_)] {
        if (auto locked = camera.lock()) locked->cancel_initialize();
    });
}

Runner::~Runner() {
    recording_worker_->stop();
    remote_.commands->set_on_system_action(nullptr);
}

static_assert(std::atomic<bool>::is_always_lock_free,
              "quit_from_signal_handler() runs in a signal handler and needs a lock-free store");

void Runner::quit_from_signal_handler() {
    quit_requested_.store(true);
    // A camera re-open can take 30 s. cancel_initialize() only stores an atomic, so this is
    // still safe from the signal handler.
    camera_->cancel_initialize();
}

void Runner::publish_system_status(bool camera_ok, double loop_rate_hz) {
    msg::status::System message = status_without_camera(camera_ok, loop_rate_hz);
    message.set_camera_recording(camera_->is_recording_enabled());
    send_system_status(message);
    publish_camera_settings(false);
}

void Runner::publish_status_while_camera_opens() {
    send_system_status(status_without_camera(false, 0.0));
}

msg::status::System Runner::status_without_camera(bool camera_ok, double loop_rate_hz) {
    const TransmitterStatus transmitter = control_loop_->transmitter_status();
    msg::status::System message;
    message.set_camera_ok(camera_ok);
    message.set_transmitter_connected(transmitter.connected);
    message.set_transmitter_receiving(transmitter.receiving_channels);
    message.set_loop_rate_hz(loop_rate_hz);
    message.set_initialized(initialized_);
    message.set_selected_opponent_count(runtime_opponent_count_);
    message.set_autonomy_enabled(autonomy_enabled_);
    message.set_mcap_recording(mcap_recorder_ ? mcap_recorder_->is_enabled() : true);
    if (health_logger_) {
        if (const auto temperature = health_logger_->soc_temperature_c()) {
            message.set_jetson_temperature_c(*temperature);
        }
        message.set_compute_mode(health_logger_->get_last_compute_mode());
    }
    message.set_uptime_s(uptime_s());
    if (transmitter.has_trainer_autonomy_switch) {
        message.set_autonomy_switch_on(transmitter.autonomy_switch_on);
    }
    if (const auto on_s = autonomy_on_s()) message.set_autonomy_on_s(*on_s);
    if (mcap_recorder_) {
        if (const auto file_s = mcap_recorder_->file_age_s()) message.set_mcap_file_s(*file_s);
    }
    message.set_behavior_mode(to_msg(behavior_mode_));
    message.set_auto_tracking(auto_tracking_);
    return message;
}

void Runner::send_system_status(const msg::status::System &message) {
    last_status_ = message;
    if (!remote_.status) return;
    remote_.status->publish(message);
    remote_.status->publish(remote_.app_info);
    remote_.status->publish(remote_.resolved_config);
}

double Runner::uptime_s() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - constructed_at_)
        .count();
}

std::optional<double> Runner::autonomy_on_s() const {
    if (!autonomy_switch_on_since_) return std::nullopt;
    return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                         *autonomy_switch_on_since_)
        .count();
}

void Runner::update_timers() {
    const TransmitterStatus transmitter = control_loop_->transmitter_status();
    const bool on = transmitter.has_trainer_autonomy_switch && transmitter.autonomy_switch_on;
    if (on && !autonomy_switch_on_since_) {
        autonomy_switch_on_since_ = std::chrono::steady_clock::now();
    } else if (!on) {
        autonomy_switch_on_since_.reset();
    }
    diagnostics_logger_->debug(
        {{"uptime_s", uptime_s()}, {"autonomy_on_s", autonomy_on_s().value_or(0.0)}});
}

void Runner::publish_tracks(const RobotDescriptionsStamped &robots, const FieldDescription &field,
                            const CameraInfo &camera_info, const TargetSelection &target,
                            bool manual_target) const {
    if (!remote_.status) return;
    msg::status::Tracks message;
    message.set_field_x(field.size.size.x);
    message.set_field_y(field.size.size.y);
    for (const auto &line : remote::project_field_outline(field, camera_info)) {
        msg::status::ImagePolyline *out = message.add_field_outline();
        for (const remote::ImagePoint &point : line) set_point(point, out->add_points());
    }
    for (const remote::ImagePoint &corner : remote::project_camera_marker(field, camera_info)) {
        set_point(corner, message.add_camera_marker());
    }
    for (const auto &robot : robots.descriptions) {
        if (robot.group == Group::OURS) message.set_our_robot_seen(true);
        if (robot.group == Group::THEIRS) message.set_opponents_seen(message.opponents_seen() + 1);
        const Rotation &q = robot.pose.rotation;
        msg::status::TrackedRobot *tracked = message.add_robots();
        tracked->set_id(lowercase(magic_enum::enum_name(robot.frame_id)));
        tracked->set_label(lowercase(magic_enum::enum_name(robot.label)));
        tracked->set_ours(robot.group == Group::OURS);
        tracked->set_x(robot.pose.position.x);
        tracked->set_y(robot.pose.position.y);
        tracked->set_yaw(
            std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)));
        if (const auto image =
                remote::project_field_point(field, camera_info, tracked->x(), tracked->y())) {
            set_point(*image, tracked->mutable_image());
        }
    }
    const NavigationVisualization visualization = control_loop_->last_visualization();
    if (const auto &path = visualization.path) {
        msg::status::Target *out = message.mutable_target();
        out->set_from_x(path->our_x);
        out->set_from_y(path->our_y);
        if (const auto image =
                remote::project_field_point(field, camera_info, path->our_x, path->our_y)) {
            set_point(*image, out->mutable_from_image());
        }
        out->set_x(path->target_x);
        out->set_y(path->target_y);
        if (target.label != Label::EMPTY) {
            out->set_label(lowercase(magic_enum::enum_name(target.label)));
        }
        out->set_mode(to_msg(target.mode));
        if (const auto image =
                remote::project_field_point(field, camera_info, path->target_x, path->target_y)) {
            set_point(*image, out->mutable_image());
        }
        out->set_manual(manual_target);
    }
    remote_.status->publish(message);
}

void Runner::stop_recordings_for_shutdown() const {
    recording_worker_->stop();
    std::lock_guard<std::mutex> lock(recording_mutex_);
    if (!camera_->set_recording_enabled(false)) {
        spdlog::warn("Failed to disable SVO recording during shutdown.");
    }
    if (mcap_recorder_) {
        publisher_->flush();
        spdlog::default_logger()->flush();
        mcap_recorder_->set_enabled(false);
        mcap_recorder_->close();
    }
}

void Runner::roll_over_recording_if_full() {
    constexpr auto kRecordingSizeCheckInterval = std::chrono::seconds(1);
    const auto now = std::chrono::steady_clock::now();
    if (now - last_size_check_ < kRecordingSizeCheckInterval) return;
    last_size_check_ = now;
    if (rollover_pending_.load()) return;
    if (mcap_recorder_ && mcap_recorder_->past_size_limit()) {
        spdlog::info("[Runner] {} reached the size cap; rolling over",
                     mcap_recorder_->file_path().string());
    } else if (camera_->recording_encoder_stalled()) {
        spdlog::error("[Runner] The camera's video encoder stopped; restarting the recording");
    } else {
        return;
    }
    rollover_pending_.store(true);
    recording_worker_->post([this] {
        apply_recording(false);
        apply_recording(true);
        rollover_pending_.store(false);
    });
}

void Runner::set_opponent_count(int count) {
    runtime_opponent_count_ = count;
    if (initialized_) control_loop_->request_filter_reinit(runtime_opponent_count_);
}

void Runner::set_autonomy(bool enabled) {
    if (autonomy_enabled_ == enabled) return;
    autonomy_enabled_ = enabled;
    control_loop_->set_autonomy_enabled(enabled);
}

void Runner::set_behavior_mode(BehaviorMode mode) {
    behavior_mode_ = mode;
    control_loop_->set_behavior_mode(mode);
}

void Runner::set_auto_tracking(bool enabled) {
    if (auto_tracking_ == enabled) return;
    auto_tracking_ = enabled;
    control_loop_->set_target_override(enabled ? std::nullopt : std::optional<Pose2D>(Pose2D{}));
}

std::string Runner::set_manual_target(const msg::command::SetManualTarget &command,
                                      bool &accepted) {
    accepted = false;
    if (auto_tracking_) return "Turn auto tracking off to place the target";
    if (command.point_case() == msg::command::SetManualTarget::POINT_NOT_SET) {
        return "Set exactly one of field or image";
    }
    remote::FieldPoint point;
    if (command.has_field()) {
        point = {.x = command.field().x(), .y = command.field().y()};
    } else {
        if (!projection_field_) return "The field is not initialized";
        const auto hit =
            remote::unproject_image_point(*projection_field_, projection_camera_info_,
                                          {.u = command.image().u(), .v = command.image().v()});
        if (!hit) return "That point is above the floor";
        point = *hit;
    }
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) return "Target is not finite";
    if (projection_field_) {
        const double hx = projection_field_->size.size.x / 2.0;
        const double hy = projection_field_->size.size.y / 2.0;
        if (hx > 0.0 && hy > 0.0) {
            point.x = std::clamp(point.x, -hx, hx);
            point.y = std::clamp(point.y, -hy, hy);
        }
    }
    accepted = true;
    control_loop_->set_target_override(Pose2D{.x = point.x, .y = point.y, .yaw = 0.0});
    return "";
}

void Runner::set_recording(bool enabled) const {
    recording_worker_->post([this, enabled] { apply_recording(enabled); });
}

void Runner::apply_recording(bool enabled) const {
    std::lock_guard<std::mutex> lock(recording_mutex_);
    const auto set_mcap = [this, enabled] {
        if (!enabled && mcap_recorder_) publisher_->flush();
        if (mcap_recorder_ && !mcap_recorder_->set_enabled(enabled)) {
            spdlog::warn("Failed to set MCAP recording to {}", enabled ? "enabled" : "disabled");
        }
    };
    if (enabled) set_mcap();
    if (!camera_->set_recording_enabled(enabled)) {
        spdlog::warn("Failed to set SVO recording to {}", enabled ? "enabled" : "disabled");
    }
    if (!enabled) set_mcap();
}

std::string Runner::select_profile(const std::string &name) {
    spdlog::info("Runner received profile switch request: {}", name);
    if (profile_select_callback_) profile_select_callback_(name);
    std::string notice = "Selected " + name + ". Restart the app or reboot to apply.";
    return notice;
}

void Runner::run_system_action(SystemAction action) {
    spdlog::warn("Runner received system action request: {}", magic_enum::enum_name(action));
    stop_recordings_for_shutdown();
    if (system_action_callback_) system_action_callback_(action);
}

std::string Runner::set_camera_settings(const msg::CameraSettings &message, bool &accepted) {
    if (!camera_->supports_camera_settings()) {
        accepted = false;
        return "This camera has no live controls";
    }
    const std::optional<CameraSettings> settings = from_msg(message);
    if (!settings) {
        accepted = false;
        return "Anti-banding has no valid value";
    }
    camera_->request_camera_settings(settings);
    requested_camera_settings_ = settings;
    camera_settings_modified_ = true;
    publish_camera_settings(true);
    return "";
}

std::string Runner::run_camera_profile(CameraProfileAction action, const std::string &name,
                                       bool &accepted) {
    if (!camera_->supports_camera_settings()) {
        accepted = false;
        return "This camera has no live controls";
    }
    const bool is_default = name == CameraProfileStore::kDefaultName;
    std::string message;
    try {
        switch (action) {
            case CameraProfileAction::APPLY: {
                std::optional<CameraSettings> settings;
                if (!is_default) {
                    settings = remote_.camera_profiles ? remote_.camera_profiles->settings(name)
                                                       : std::nullopt;
                    if (!settings) throw std::runtime_error("No camera profile named " + name);
                }
                camera_->request_camera_settings(settings);
                requested_camera_settings_ = settings;
                active_camera_profile_ = name;
                camera_settings_modified_ = false;
                spdlog::info("Camera profile {} applied", name);
                break;
            }
            case CameraProfileAction::SAVE: {
                if (!remote_.camera_profiles) throw std::runtime_error("No profile store");
                CameraSettings settings;
                if (requested_camera_settings_) {
                    settings = *requested_camera_settings_;
                } else if (auto state = camera_->camera_settings()) {
                    settings = state->settings;
                } else {
                    throw std::runtime_error("Camera has not opened yet");
                }
                remote_.camera_profiles->save(name, settings);
                requested_camera_settings_ = settings;
                active_camera_profile_ = name;
                camera_settings_modified_ = false;
                message = "Saved " + name;
                spdlog::info("Camera profile {} saved to {}", name,
                             remote_.camera_profiles->path().string());
                break;
            }
            case CameraProfileAction::DELETE: {
                if (!remote_.camera_profiles) throw std::runtime_error("No profile store");
                remote_.camera_profiles->remove(name);
                message = "Deleted " + name;
                if (active_camera_profile_ == name) {
                    active_camera_profile_ = CameraProfileStore::kDefaultName;
                    camera_settings_modified_ = requested_camera_settings_.has_value();
                }
                break;
            }
        }
    } catch (const std::runtime_error &e) {
        accepted = false;
        message = e.what();
    }
    publish_camera_settings(true);
    return message;
}

void Runner::publish_camera_settings(bool now) {
    if (!remote_.status) return;
    const auto clock_now = std::chrono::steady_clock::now();
    if (!now && clock_now - last_camera_settings_publish_ < std::chrono::milliseconds(500)) return;
    last_camera_settings_publish_ = clock_now;
    remote_.status->publish(camera_settings_status());
}

msg::status::CameraSettings Runner::camera_settings_status() const {
    msg::status::CameraSettings message;
    const std::vector<std::string> profiles =
        remote_.camera_profiles ? remote_.camera_profiles->names()
                                : std::vector<std::string>{CameraProfileStore::kDefaultName};
    message.mutable_profiles()->Assign(profiles.begin(), profiles.end());
    message.set_active_profile(active_camera_profile_);
    message.set_modified(camera_settings_modified_);
    const std::optional<CameraSettingsState> live = camera_->camera_settings();
    message.set_supported(live.has_value() && camera_->supports_camera_settings());
    const CameraSettingsState state = live.value_or(CameraSettingsState{});
    *message.mutable_settings() = to_msg(state.settings);
    *message.mutable_limits() = to_msg(state.limits);
    return message;
}

void Runner::ack(std::string_view topic, bool accepted, std::string message) {
    if (!remote_.status) return;
    msg::status::CommandAck out;
    out.set_seq(++ack_seq_);
    out.set_topic(topic);
    out.set_accepted(accepted);
    out.set_message(std::move(message));
    remote_.status->publish(out);
}

bool Runner::handle_commands(bool &should_reinit_field) {
    bool keep_running = true;
    for (auto &command : remote_.commands->drain()) {
        const std::string_view topic = remote::command_topic_of(command);
        if (std::holds_alternative<msg::command::SetManualTarget>(command)) {
            spdlog::debug("Command: {}", topic);
        } else {
            spdlog::info("Command: {}", topic);
        }
        command_log_.record(command);
        bool accepted = true;
        std::string message;
        const auto refuse = [&](std::string reason) {
            accepted = false;
            message = std::move(reason);
        };
        std::visit(
            remote::overloaded{
                [&](const msg::command::ReinitField &) { should_reinit_field = true; },
                [&](const msg::command::SetOpponentCount &c) {
                    if (c.count() < 1 || c.count() > 3) {
                        return refuse("Opponent count must be 1 to 3");
                    }
                    set_opponent_count(c.count());
                },
                [&](const msg::command::SetAutonomy &c) { set_autonomy(c.enabled()); },
                [&](const msg::command::SetBehaviorMode &c) {
                    const auto mode = from_msg<BehaviorMode>(c.mode());
                    if (!mode) return refuse("Unknown behavior mode");
                    set_behavior_mode(*mode);
                },
                [&](const msg::command::SetAutoTracking &c) { set_auto_tracking(c.enabled()); },
                [&](const msg::command::SetManualTarget &c) {
                    message = set_manual_target(c, accepted);
                },
                [&](const msg::command::SetRecording &c) { set_recording(c.enabled()); },
                [&](const msg::command::SelectProfile &c) { message = select_profile(c.name()); },
                [&](const msg::command::SystemAction &c) {
                    const auto action = from_msg<SystemAction>(c.action());
                    if (!action) return refuse("Unknown system action");
                    run_system_action(*action);
                    keep_running = false;
                },
                [&](const msg::command::SetWifiAccess &c) {
                    if (!remote_.host) {
                        return refuse("No host services in this process");
                    }
                    remote_.host->set_wifi_access(c.enabled());
                },
                [&](const msg::command::SetCameraSettings &c) {
                    message = set_camera_settings(c.settings(), accepted);
                },
                [&](const msg::command::CameraProfile &c) {
                    const auto action = from_msg<CameraProfileAction>(c.action());
                    if (!action) return refuse("Unknown camera profile action");
                    message = run_camera_profile(*action, c.name(), accepted);
                },
            },
            command);
        ack(topic, accepted, std::move(message));
        if (!keep_running) break;
    }
    return keep_running;
}

bool Runner::recover_camera_after_failure() {
    if (camera_->should_close()) {
        spdlog::error("Camera signalled to close the application");
        return false;
    }

    spdlog::error("Failed to get camera data. Reinitializing.");
    auto is_running = [this]() {
        if (quit_requested_.load()) return false;
        return true;
    };
    while (is_running()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (open_camera_publishing_status()) break;

        bool unused_reinit = false;
        handle_commands(unused_reinit);
        spdlog::warn("Camera reinitialize attempt failed. Exiting.");
        return false;
    }

    if (!is_running()) {
        return false;
    }
    return true;
}

bool Runner::open_camera_publishing_status() {
    std::future<bool> pending = std::async(std::launch::async, [this] {
        std::lock_guard<std::mutex> lock(recording_mutex_);
        return camera_->initialize();
    });
    while (pending.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
        publish_status_while_camera_opens();
    }
    return pending.get();
}

bool Runner::handle_uninitialized_tick(const CameraData &camera_data, double loop_rate_hz) {
    publisher_->publish_camera_data(camera_data);
    publish_system_status(true, loop_rate_hz);
    return true;
}

void Runner::initialize() {
    if (!open_camera_publishing_status()) {
        spdlog::error("Failed to initialize camera");
    }
    if (!field_model_->initialize()) {
        throw std::runtime_error("Failed to initialize field model");
    }
    if (!keypoint_model_->initialize()) {
        throw std::runtime_error("Failed to initialize keypoint model");
    }
    control_loop_->set_autonomy_enabled(autonomy_enabled_);
    control_loop_->set_behavior_mode(behavior_mode_);
    if (!auto_tracking_) control_loop_->set_target_override(Pose2D{});
    if (!control_loop_->start()) {
        spdlog::error("Failed to initialize control loop");
    }
    diagnostics_logger_->debug({}, "Initialization complete");
    DiagnosticsLogger::publish();
}

void Runner::step_field_init(const CameraData &camera_data, bool should_reinit_field) {
    if (should_reinit_field) {
        field_init_attempts_remaining_ = kFieldInitAttempts;
        ++field_init_generation_;
    }
    if (auto result = field_init_worker_->take_result()) finish_field_init(*result);
    if (field_init_attempts_remaining_ <= 0 || field_init_worker_->busy()) return;
    if (!camera_data.pose_tracking_ready) {
        spdlog::warn("Skipping field initialization because camera tracking is not ready.");
        return;
    }

    spdlog::info("Initializing field");
    --field_init_attempts_remaining_;
    if (runner_config_.max_loop_rate_hz > 0.0) {
        field_init_worker_->start(camera_data, field_init_generation_);
    } else {
        finish_field_init(
            attempt_field_init(*field_model_, *field_filter_, camera_data, field_init_generation_));
    }
}

void Runner::finish_field_init(const FieldInitResult &result) {
    if (result.generation != field_init_generation_) return;
    if (!result.field_mask.mask.mask.empty()) {
        publisher_->publish_field_mask(result.field_mask, result.camera_data.rgb,
                                       result.camera_data.camera_info);
    }
    if (!result.locked()) {
        spdlog::error("Field initialization attempt found no usable field.");
        if (field_init_attempts_remaining_ == 0 && !initialized_) {
            spdlog::error("Field initialization gave up after {} attempts.", kFieldInitAttempts);
        }
        return;
    }

    field_filter_->reset(result.camera_data.tf_visodom_from_camera);
    initial_field_description_ = result.description;
    publisher_->publish_initial_field_description(*initial_field_description_);
    control_loop_->request_filter_reinit(runtime_opponent_count_);
    initialized_ = true;
    field_init_attempts_remaining_ = 0;
    spdlog::info("Field initialized");
}

int Runner::run() {
    const bool paced = runner_config_.max_loop_rate_hz > 0.0;
    const auto loop_duration = paced ? std::chrono::microseconds(static_cast<int64_t>(
                                           1000000.0 / runner_config_.max_loop_rate_hz))
                                     : std::chrono::microseconds(0);
    LoopPacer pacer(loop_duration, std::chrono::steady_clock::now());

    while (true) {
        if (paced) {
            const LoopPacer::Slot slot = pacer.next(std::chrono::steady_clock::now());
            diagnostics_logger_->debug("", {{"loop_duration_exceeded_ms", to_ms(slot.overrun)}});
            std::this_thread::sleep_until(slot.start_at);
        }

        const auto tick_start = std::chrono::steady_clock::now();
        if (!tick()) {
            spdlog::warn("Runner::tick requested shutdown; runner loop exiting.");
            control_loop_->stop();
            stop_recordings_for_shutdown();
            return 0;
        }
        if (!control_loop_->is_healthy()) {
            if (!loop_thread_control_loop_stalled_) {
                spdlog::error("Control loop missed its watchdog deadline; disabling autonomy.");
                loop_thread_control_loop_stalled_ = true;
                loop_thread_control_loop_stalled_since_ = tick_start;
            }
            autonomy_enabled_ = false;
            control_loop_->set_autonomy_enabled(false);
        } else if (loop_thread_control_loop_stalled_) {
            spdlog::warn("Control loop is cycling again after {:.0f} ms; autonomy stays off.",
                         ms_since(loop_thread_control_loop_stalled_since_));
            loop_thread_control_loop_stalled_ = false;
        }
        health_logger_->record_tick(ms_since(tick_start));
        health_logger_->maybe_log();

        DiagnosticsLogger::publish();
    }
}

bool Runner::tick() {
    FunctionTimer timer(diagnostics_logger_, "tick");
    diagnostics_logger_->debug({}, "Tick");

    double period_ms = elapsed_ms();
    double loop_rate_hz = (period_ms > 0.0) ? (1000.0 / period_ms) : 0.0;

    DiagnosticsData rate_data;
    rate_data["rate"] = loop_rate_hz;
    diagnostics_logger_->debug(rate_data);

    if (quit_requested_.load()) {
        spdlog::warn("Quit requested via signal; shutting down runner.");
        stop_recordings_for_shutdown();
        return false;
    }

    bool should_reinit_field = false;
    if (!handle_commands(should_reinit_field)) return false;
    roll_over_recording_if_full();

    control_loop_->pump_input();
    update_timers();
    should_reinit_field = should_reinit_field || control_loop_->take_init_button_press();

    CameraData camera_data;
    bool is_camera_ok;
    {
        FunctionTimer timer(diagnostics_logger_, "camera.get");
        const uint64_t recording_generation = mcap_recorder_ ? mcap_recorder_->generation() : 0;
        is_camera_ok = camera_->get(camera_data);
        camera_data.frame_identity.recording_generation = recording_generation;
    }

    if (!is_camera_ok) {
        publish_system_status(false, loop_rate_hz);
        return recover_camera_after_failure();
    }

    if (clock_) {
        clock_->set(camera_data.rgb.header.stamp);
    }
    control_loop_->note_camera_frame();

    step_field_init(camera_data, should_reinit_field);

    if (!initialized_) return handle_uninitialized_tick(camera_data, loop_rate_hz);

    FieldDescription field_description;
    {
        FunctionTimer timer(diagnostics_logger_, "field_filter.track_field");
        field_description = field_filter_->track_field(camera_data.tf_visodom_from_camera,
                                                       initial_field_description_);
    }

    ModelResultStamped keypoints;
    {
        FunctionTimer timer(diagnostics_logger_, "keypoint_model.update");
        keypoints = keypoint_model_->update(camera_data.rgb, camera_data.camera_info);
    }

    {
        FunctionTimer timer(diagnostics_logger_, "keypoint_filter");
        keypoints = height_gate_->filter(keypoints, camera_data.depth, camera_data.camera_info,
                                         field_description);
    }

    control_loop_->submit_measurement(ControlMeasurement{
        .keypoints = keypoints,
        .field_description = field_description,
        .camera_info = camera_data.camera_info,
    });
    {
        FunctionTimer timer(diagnostics_logger_, "control_loop.advance");
        control_loop_->advance_to(camera_data.rgb.header.stamp);
    }

    const ControlOutput control_output = control_loop_->latest_output();
    const RobotDescriptionsStamped &robots = control_output.robots;

    FieldDescription hazard_view = field_description;
    hazard_view.hazards = control_output.hazards;

    {
        const double pipeline_latency_ms =
            ((clock_ ? clock_->now() : auto_battlebot::now()) - camera_data.rgb.header.stamp) *
            1000.0;
        diagnostics_logger_->debug("pipeline", {{"latency_ms", pipeline_latency_ms}});
    }

    {
        FunctionTimer timer(diagnostics_logger_, "publishers");
        publisher_->publish_camera_data(camera_data);
        publisher_->publish_field_description(field_description, *initial_field_description_);
        publisher_->publish_hazards(hazard_view);
        publisher_->publish_robots(robots);
        publisher_->publish_keypoint_detections(keypoint_model_->last_detections());
        publisher_->publish_navigation(control_loop_->last_visualization());
    }

    publish_system_status(true, loop_rate_hz);
    projection_field_ = field_description;
    projection_camera_info_ = camera_data.camera_info;
    publish_tracks(robots, field_description, camera_data.camera_info, control_output.target,
                   control_output.manual_target);
    if (remote_.status) {
        const auto &sticks = control_output.command_feedback.stick_commands;
        if (auto it = sticks.find(FrameId::OUR_ROBOT_1); it != sticks.end()) {
            msg::status::Sticks message;
            message.set_linear(it->second.forward);
            message.set_angular(it->second.yaw);
            remote_.status->publish(message);
        }
    }

    return true;
}

double Runner::elapsed_ms() {
    auto now = std::chrono::steady_clock::now();
    double elapsed = to_ms(now - prev_tick_start_);
    prev_tick_start_ = now;
    return elapsed;
}

}  // namespace auto_battlebot
