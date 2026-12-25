#ifdef __SANITIZE_ADDRESS__

#include <dlfcn.h>
#include <link.h>

#include <string_view>

namespace {

bool is_nvrtc(void *handle) {
    link_map *map = nullptr;
    if (handle == nullptr || dlinfo(handle, RTLD_DI_LINKMAP, &map) != 0 || map == nullptr) {
        return false;
    }
    return std::string_view(map->l_name).find("/libnvrtc.so") != std::string_view::npos;
}

}  // namespace

extern "C" int dlclose(void *handle) noexcept {
    if (is_nvrtc(handle)) return 0;
    static const auto next = reinterpret_cast<int (*)(void *)>(dlsym(RTLD_NEXT, "dlclose"));
    return next(handle);
}

#endif
