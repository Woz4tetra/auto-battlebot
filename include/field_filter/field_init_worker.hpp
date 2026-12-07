#pragma once

#include <cstdint>
#include <memory>
#include <optional>

#include "data_structures.hpp"
#include "field_filter/field_filter_interface.hpp"
#include "mask_model/mask_model_interface.hpp"
#include "serial_worker.hpp"
#include "thread_safety/mutex.hpp"

namespace auto_battlebot {

struct FieldInitResult {
    uint64_t generation = 0;
    CameraData camera_data;
    MaskStamped field_mask;
    std::shared_ptr<FieldDescriptionWithInlierPoints> description;

    bool locked() const { return description && description->header.frame_id != FrameId::EMPTY; }
};

FieldInitResult attempt_field_init(MaskModelInterface &field_model,
                                   FieldFilterInterface &field_filter,
                                   const CameraData &camera_data, uint64_t generation);

class FieldInitWorker {
   public:
    FieldInitWorker(std::shared_ptr<MaskModelInterface> field_model,
                    std::shared_ptr<FieldFilterInterface> field_filter);

    FieldInitWorker(const FieldInitWorker &) = delete;
    FieldInitWorker &operator=(const FieldInitWorker &) = delete;

    bool busy() const EXCLUDES(mutex_);
    bool start(const CameraData &camera_data, uint64_t generation) EXCLUDES(mutex_);
    std::optional<FieldInitResult> take_result() EXCLUDES(mutex_);

   private:
    std::shared_ptr<MaskModelInterface> field_model_;
    std::shared_ptr<FieldFilterInterface> field_filter_;
    mutable Mutex mutex_;
    bool busy_ GUARDED_BY(mutex_) = false;
    std::optional<FieldInitResult> result_ GUARDED_BY(mutex_);
    SerialWorker worker_;
};

}  // namespace auto_battlebot
