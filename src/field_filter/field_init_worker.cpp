#include "field_filter/field_init_worker.hpp"

#include <spdlog/spdlog.h>

#include <utility>

namespace auto_battlebot {

FieldInitResult attempt_field_init(MaskModelInterface &field_model,
                                   FieldFilterInterface &field_filter,
                                   const CameraData &camera_data, uint64_t generation) {
    FieldInitResult result;
    result.generation = generation;
    result.camera_data = camera_data;
    result.field_mask = field_model.update(camera_data.rgb);
    if (result.field_mask.mask.mask.empty()) {
        spdlog::error("Field model returned an empty mask; skipping field initialization.");
        return result;
    }
    result.description = field_filter.compute_field(camera_data, result.field_mask);
    return result;
}

FieldInitWorker::FieldInitWorker(std::shared_ptr<MaskModelInterface> field_model,
                                 std::shared_ptr<FieldFilterInterface> field_filter)
    : field_model_(std::move(field_model)), field_filter_(std::move(field_filter)) {}

bool FieldInitWorker::busy() const {
    MutexLock lock(mutex_);
    return busy_;
}

bool FieldInitWorker::start(const CameraData &camera_data, uint64_t generation) {
    {
        MutexLock lock(mutex_);
        if (busy_ || result_) return false;
        busy_ = true;
    }
    CameraData snapshot = camera_data;
    snapshot.rgb.image = camera_data.rgb.image.clone();
    snapshot.depth.image = camera_data.depth.image.clone();
    worker_.post([this, snapshot = std::move(snapshot), generation] {
        FieldInitResult result =
            attempt_field_init(*field_model_, *field_filter_, snapshot, generation);
        MutexLock lock(mutex_);
        result_ = std::move(result);
        busy_ = false;
    });
    return true;
}

std::optional<FieldInitResult> FieldInitWorker::take_result() {
    MutexLock lock(mutex_);
    std::optional<FieldInitResult> result = std::move(result_);
    result_.reset();
    return result;
}

}  // namespace auto_battlebot
