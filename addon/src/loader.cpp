// missile_fx loader add-on (mfx_loader.addon64). Installed ONCE into G:\DCS World OpenBeta\bin\ (needs a DCS
// restart); everything else lives in the hot-reloadable core, so later changes need no restart:
//   - registers the ReShade events once and forwards them to the current core
//   - every 60 presents checks bin\missile_fx\mfx_core.dll; when its timestamp changes it loads a private copy
//     (bin\missile_fx\live\), checks the ABI, and swaps it in (old core shut down first). A bad core is refused
//     and the old one keeps running.
//   - bin\missile_fx\disabled (any content) unloads the core and stops forwarding until the file is removed.
// Upload a new core as mfx_core.dll.new and rename it over mfx_core.dll (atomic) so a half-copied file is never
// loaded.
#include "core_api.hpp"

#include <windows.h>
#include <cstdio>
#include <cstdarg>
#include <string>

namespace {

SRWLOCK g_lock = SRWLOCK_INIT;
const mfx::CoreApi* g_core = nullptr;
HMODULE g_core_mod = nullptr;
FILETIME g_core_time = {};
FILETIME g_tried_time = {};
uint32_t g_reload_n = 0;
uint64_t g_presents = 0;
bool g_disabled = false;
std::wstring g_base;
FILE* g_log = nullptr;
HMODULE g_self = nullptr;

reshade::api::device* g_device = nullptr;
reshade::api::swapchain* g_swapchain = nullptr;
reshade::api::command_queue* g_queue = nullptr;

void logf(const char* fmt, ...)
{
	if (!g_log) return;
	SYSTEMTIME st;
	GetLocalTime(&st);
	std::fprintf(g_log, "%02d:%02d:%02d.%03d ", st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);
	va_list ap;
	va_start(ap, fmt);
	std::vfprintf(g_log, fmt, ap);
	va_end(ap);
	std::fputc('\n', g_log);
	std::fflush(g_log);
}

void host_log(const char* msg) { logf("core: %s", msg); }

bool file_exists(const std::wstring& p) { return GetFileAttributesW(p.c_str()) != INVALID_FILE_ATTRIBUTES; }

bool file_time(const std::wstring& p, FILETIME& t)
{
	WIN32_FILE_ATTRIBUTE_DATA d;
	if (!GetFileAttributesExW(p.c_str(), GetFileExInfoStandard, &d)) return false;
	t = d.ftLastWriteTime;
	return true;
}

bool same(const FILETIME& a, const FILETIME& b) { return a.dwLowDateTime == b.dwLowDateTime && a.dwHighDateTime == b.dwHighDateTime; }

// caller holds no lock
void unload_core(const char* why)
{
	AcquireSRWLockExclusive(&g_lock);
	if (g_core) {
		g_core->shutdown();
		logf("core unloaded (%s)", why);
	}
	g_core = nullptr;
	if (g_core_mod) FreeLibrary(g_core_mod);
	g_core_mod = nullptr;
	ReleaseSRWLockExclusive(&g_lock);
}

void try_load_core()
{
	const std::wstring src = g_base + L"mfx_core.dll";
	FILETIME t;
	if (!file_time(src, t)) return;
	if (same(t, g_core_time) || same(t, g_tried_time)) return;
	g_tried_time = t;

	CreateDirectoryW((g_base + L"live").c_str(), nullptr);
	wchar_t name[64];
	swprintf(name, 64, L"live\\mfx_core_%u_%u.dll", GetCurrentProcessId(), ++g_reload_n);
	const std::wstring copy = g_base + name;
	if (!CopyFileW(src.c_str(), copy.c_str(), FALSE)) {
		logf("core copy failed (error %lu) - keeping the current core", GetLastError());
		return;
	}
	HMODULE mod = LoadLibraryW(copy.c_str());
	if (!mod) {
		logf("core LoadLibrary failed (error %lu) - keeping the current core", GetLastError());
		DeleteFileW(copy.c_str());
		return;
	}
	auto get = reinterpret_cast<mfx::GetCoreFn>(reinterpret_cast<void*>(GetProcAddress(mod, "mfx_core_get")));
	const mfx::CoreApi* api = get ? get(mfx::CORE_ABI) : nullptr;
	if (!api || api->abi != mfx::CORE_ABI) {
		logf("core refused: %s (loader ABI %u) - keeping the current core",
		     !get ? "no mfx_core_get export" : "ABI mismatch", mfx::CORE_ABI);
		FreeLibrary(mod);
		DeleteFileW(copy.c_str());
		return;
	}

	AcquireSRWLockExclusive(&g_lock);
	if (g_core) g_core->shutdown();
	if (g_core_mod) FreeLibrary(g_core_mod);
	g_core = nullptr;
	g_core_mod = nullptr;
	mfx::Host host{mfx::CORE_ABI, g_base.c_str(), g_device, g_swapchain, g_queue, host_log};
	if (api->init(&host)) {
		g_core = api;
		g_core_mod = mod;
		g_core_time = t;
		logf("core loaded: %s (%ls)", api->build, name);
	} else {
		api->shutdown();
		FreeLibrary(mod);
		logf("core init failed - running without a core until mfx_core.dll changes");
	}
	ReleaseSRWLockExclusive(&g_lock);

	// remove stale private copies (the loaded one is locked and survives)
	WIN32_FIND_DATAW fd;
	HANDLE h = FindFirstFileW((g_base + L"live\\mfx_core_*.dll").c_str(), &fd);
	if (h != INVALID_HANDLE_VALUE) {
		do {
			const std::wstring p = g_base + L"live\\" + fd.cFileName;
			if (p != copy) DeleteFileW(p.c_str());
		} while (FindNextFileW(h, &fd));
		FindClose(h);
	}
}

#define FORWARD(call)                              \
	do {                                           \
		AcquireSRWLockShared(&g_lock);             \
		if (g_core) g_core->call;                  \
		ReleaseSRWLockShared(&g_lock);             \
	} while (0)

using namespace reshade::api;

void on_init_device(device* d) { g_device = d; FORWARD(init_device(d)); }
void on_destroy_device(device* d) { FORWARD(destroy_device(d)); if (d == g_device) g_device = nullptr; }
void on_init_queue(command_queue* q)
{
	if (!g_queue && (q->get_type() & command_queue_type::graphics) != 0) g_queue = q;
}
void on_destroy_queue(command_queue* q) { if (q == g_queue) g_queue = nullptr; }
void on_init_swapchain(swapchain* s, bool resize) { g_swapchain = s; FORWARD(init_swapchain(s, resize)); }
void on_destroy_swapchain(swapchain* s, bool resize) { FORWARD(destroy_swapchain(s, resize)); if (s == g_swapchain && !resize) g_swapchain = nullptr; }
void on_map(device* d, resource r, uint64_t off, uint64_t size, map_access a, void** data) { FORWARD(map_buffer(d, r, off, size, a, data)); }
void on_unmap(device* d, resource r) { FORWARD(unmap_buffer(d, r)); }
bool on_update(device*, const void* data, resource r, uint64_t off, uint64_t size) { FORWARD(update_buffer(data, r, off, size)); return false; }
bool on_update_cmd(command_list*, const void* data, resource r, uint64_t off, uint64_t size) { FORWARD(update_buffer(data, r, off, size)); return false; }
void on_bind(command_list* c, uint32_t, const resource_view*, resource_view dsv) { FORWARD(bind_rt_ds(c, dsv)); }
bool on_draw(command_list* c, uint32_t, uint32_t, uint32_t, uint32_t) { FORWARD(draw(c)); return false; }
bool on_draw_indexed(command_list* c, uint32_t, uint32_t, uint32_t, int32_t, uint32_t) { FORWARD(draw(c)); return false; }
bool on_draw_indirect(command_list* c, indirect_command type, resource, uint64_t, uint32_t, uint32_t)
{
	if (type != indirect_command::dispatch) FORWARD(draw(c));
	return false;
}
bool on_clear_ds(command_list* c, resource_view dsv, const float*, const uint8_t*, uint32_t, const rect*) { FORWARD(clear_ds(c, dsv)); return false; }

void on_present(command_queue* q, swapchain* s, const rect*, const rect*, uint32_t, const rect*)
{
	g_swapchain = s;
	if (!g_queue) g_queue = q;
	if (g_presents++ % 60 == 0) {
		const bool off = file_exists(g_base + L"disabled");
		if (off && !g_disabled) { unload_core("disabled file present"); g_core_time = {}; g_tried_time = {}; }
		if (!off && g_disabled) logf("disabled file removed - loading the core");
		g_disabled = off;
		if (!off) try_load_core();
	}
	FORWARD(present(q, s));
}

} // namespace

extern "C" __declspec(dllexport) bool AddonInit(HMODULE addon_module, HMODULE reshade_module)
{
	if (!reshade::register_addon(addon_module, reshade_module)) return false;
	g_self = addon_module;
	wchar_t path[MAX_PATH];
	const DWORD n = GetModuleFileNameW(addon_module, path, MAX_PATH);
	std::wstring dir(path, n);
	dir = dir.substr(0, dir.find_last_of(L"\\/") + 1);
	g_base = dir + L"missile_fx\\";
	CreateDirectoryW(g_base.c_str(), nullptr);
	g_log = _wfopen((g_base + L"mfx_loader.log").c_str(), L"a");
	logf("missile_fx loader started (ABI %u, ReShade API %d), base %ls", mfx::CORE_ABI, RESHADE_API_VERSION, g_base.c_str());

	using ev = reshade::addon_event;
	reshade::register_event<ev::init_device>(on_init_device);
	reshade::register_event<ev::destroy_device>(on_destroy_device);
	reshade::register_event<ev::init_command_queue>(on_init_queue);
	reshade::register_event<ev::destroy_command_queue>(on_destroy_queue);
	reshade::register_event<ev::init_swapchain>(on_init_swapchain);
	reshade::register_event<ev::destroy_swapchain>(on_destroy_swapchain);
	reshade::register_event<ev::map_buffer_region>(on_map);
	reshade::register_event<ev::unmap_buffer_region>(on_unmap);
	reshade::register_event<ev::update_buffer_region>(on_update);
	reshade::register_event<ev::update_buffer_region_command>(on_update_cmd);
	reshade::register_event<ev::bind_render_targets_and_depth_stencil>(on_bind);
	reshade::register_event<ev::draw>(on_draw);
	reshade::register_event<ev::draw_indexed>(on_draw_indexed);
	reshade::register_event<ev::draw_or_dispatch_indirect>(on_draw_indirect);
	reshade::register_event<ev::clear_depth_stencil_view>(on_clear_ds);
	reshade::register_event<ev::present>(on_present);

	g_disabled = file_exists(g_base + L"disabled");
	if (g_disabled) logf("disabled file present - core not loaded");
	else try_load_core();
	return true;
}

extern "C" __declspec(dllexport) void AddonUninit(HMODULE addon_module, HMODULE reshade_module)
{
	unload_core("ReShade unloading the add-on");
	reshade::unregister_addon(addon_module, reshade_module);
	logf("missile_fx loader stopped");
	if (g_log) std::fclose(g_log);
	g_log = nullptr;
}
