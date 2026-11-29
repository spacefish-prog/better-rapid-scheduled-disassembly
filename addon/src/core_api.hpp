// missile_fx add-on: the ABI between the fixed loader (mfx_loader.addon64, installed once, needs a DCS restart)
// and the hot-reloadable core (mfx_core.dll, swapped live by the loader when the file changes).
// Bump CORE_ABI whenever this struct changes; the loader refuses a core with a different ABI and keeps the old one.
#pragma once
#include <windows.h>   // first: MinGW's __uuidof (__mingw_uuidof) must be declared before reshade_api_device.hpp
#include <reshade.hpp>

namespace mfx {

constexpr uint32_t CORE_ABI = 1;

struct Host {
	uint32_t abi;
	const wchar_t* base_dir;                 // ...\bin\missile_fx\ (trailing backslash)
	reshade::api::device* device;            // may be null (core loaded before the device exists)
	reshade::api::swapchain* swapchain;      // may be null
	reshade::api::command_queue* queue;      // may be null
	void (*log)(const char* msg);            // loader log (mfx_loader.log)
};

struct CoreApi {
	uint32_t abi;
	const char* build;
	bool (*init)(const Host* host);
	void (*shutdown)();
	void (*init_device)(reshade::api::device* device);
	void (*destroy_device)(reshade::api::device* device);
	void (*init_swapchain)(reshade::api::swapchain* swapchain, bool resize);
	void (*destroy_swapchain)(reshade::api::swapchain* swapchain, bool resize);
	void (*map_buffer)(reshade::api::device* device, reshade::api::resource res, uint64_t offset, uint64_t size,
	                   reshade::api::map_access access, void** data);
	void (*unmap_buffer)(reshade::api::device* device, reshade::api::resource res);
	void (*update_buffer)(const void* data, reshade::api::resource dest, uint64_t offset, uint64_t size);
	void (*bind_rt_ds)(reshade::api::command_list* cmd, reshade::api::resource_view dsv);
	void (*draw)(reshade::api::command_list* cmd);
	void (*clear_ds)(reshade::api::command_list* cmd, reshade::api::resource_view dsv);
	void (*present)(reshade::api::command_queue* queue, reshade::api::swapchain* swapchain);
};

using GetCoreFn = const CoreApi* (*)(uint32_t abi);

} // namespace mfx
