// missile_fx core (mfx_core.dll): our own missile-impact renderer, hot-loaded by mfx_loader.addon64 (ReShade).
// The camera and model time come from our hook over UDP, real detonations through mfx_events.txt. What it does
// every frame:
//   1. Learn DCS's camera constant buffer(s): view rotation + reversed-infinite projection (docs/CAMERA.md),
//      matched against the hook's camera.
//   2. Answer the two open questions: does the projection carry TAA/DLSS jitter (m8/m9 varying frame to frame)?
//      where (if anywhere) does DCS keep the camera world position in that buffer?
//   3. Choose the scene depth buffer by draw count.
//   4. Capture frames for the offline test bench: back buffer, scene depth (sample 0, copied at Present AND at
//      DCS's next clear, to learn which is right), the camera buffer snapshots of that frame, the Lua camera.
//      Triggers: file bin\missile_fx\capture_now (content = number of consecutive frames, default 2),
//      Ctrl+Alt+Shift+F12, and one automatic capture once in flight.
// Outputs in bin\missile_fx\: mfx.log, status.txt (rewritten every ~2 s), captures\<stamp>\.
#include <winsock2.h>
#include <ws2tcpip.h>
#include "core_api.hpp"
#include <future>
#include <condition_variable>
#include <thread>
#include <chrono>
#include "mfx_math.hpp"
#include "impacts_render.hpp"
#include "damage_trail.hpp"
#include "wreck.hpp"
#include "missile_smoke.hpp"
#include "launch_cloud.hpp"
#include "trail_occlusion.hpp"
#include <memory>

#include <windows.h>
#include <shlobj.h>
#include <shellapi.h>
#include <psapi.h>
#include <d3d11.h>
#include <d3dcompiler.h>

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <map>
#include <set>
#include <mutex>
#include <atomic>
#include <functional>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

using namespace reshade::api;

namespace {

const char* const BUILD = "mfx_core impacts 88 (" __DATE__ " " __TIME__ ")";

constexpr int LEARN_FRAMES = 300;          // frames with a live Lua camera spent scanning every constant buffer
constexpr int RELEARN_AFTER = 300;         // frames without a write to the learned buffer before relearning
constexpr int STATS_FRAMES = 240;
constexpr size_t MAX_CB = 4096;
constexpr int MAX_CAPTURES = 60;
constexpr int AUTO_AFTER_FRAMES = 600;     // in-flight frames before the one automatic capture

mfx::Host g_host{};
std::wstring g_base;
FILE* g_log = nullptr;
std::mutex g_mx;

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

// ---------------------------------------------------------------- Lua camera over UDP
// mfx_logic.lua sends one "MFXC1 ..." packet per simulation frame to 127.0.0.1:CAM_PORT (LuaSocket ships with DCS).
// Drained without blocking; the newest packet wins. The only camera source.
SOCKET g_udp = INVALID_SOCKET;
// the hook's camera over the last packets (sim time, position): which sim time DCS actually drew (render lag)
uint64_t g_perframe_res = 0;   // DCS's per-frame constants (cPerFrame, slot 6): its frame's sim time (see watched / on_buffer_bytes)
uint64_t g_perframe_set[4] = {0, 0, 0, 0}; int g_perframe_next = 0;   // (DCS turns between more than one of them, a frame each)
uint64_t g_perframe_seen_frame = ~0ull;
bool is_perframe(uint64_t r) { if (!r) return false; for (auto x : g_perframe_set) if (x == r) return true; return false; }
double g_dcs_time = 0; uint64_t g_dcs_time_frame = ~0ull;
uint64_t g_perframe_writes = 0, g_perframe_found = 0, g_perframe_changes = 0; uint64_t g_perframe_last_off = 0, g_perframe_last_n = 0;
struct CamHist { double t; double p[3]; double wall = 0; };   // wall: when it arrived (s, performance counter)
std::vector<CamHist> g_cam_hist;
void cam_hist_add(const mfx::Cam& c)
{
	if (!g_cam_hist.empty() && c.t <= g_cam_hist.back().t) { if (c.t < g_cam_hist.back().t - 1.0) g_cam_hist.clear(); else return; }
	LARGE_INTEGER q, f; QueryPerformanceCounter(&q); QueryPerformanceFrequency(&f);
	g_cam_hist.push_back({c.t, {c.pos[0], c.pos[1], c.pos[2]}, f.QuadPart ? double(q.QuadPart) / double(f.QuadPart) : 0.0});
	if (g_cam_hist.size() > 64) g_cam_hist.erase(g_cam_hist.begin());
}
bool g_wsa = false;
mfx::Cam g_udp_cam{};
uint32_t g_udp_updates = 0;
unsigned long long g_udp_seq = 0;
uint64_t g_udp_last_frame = 0, g_udp_retry_frame = 0;
bool g_udp_bind_logged = false;
uint64_t g_frame_for_udp();
// the mission's sun, from the hook's MFXG1 packets (place, date, time of day)
struct LiveSun { bool ok = false; double el = 0, az = 0; mfx::Geo g; uint64_t tick = 0; } g_sun;
// DCS's own sky brightness and colour (median HDR value of the exposure grid's points above the horizon): the smoke's
// sky light follows DCS's atmosphere at dusk and dawn (lead 2026-11-28: "twilight values ... look overly black now as we
// don't model the atmosphere the same as DCS does")
struct LiveSky { bool ok = false; double r = 0, g = 0, b = 0; int n = 0; uint64_t tick = 0; } g_sky;
// the terrain ahead of the camera, from the hook (MFXT1, ~every 0.5 s): where test bursts strike the ground
mfx::ShotIn::Ground g_test_ground;
uint64_t g_test_ground_tick = 0;
void air_packet(const mfx::AirIn& a);   // aircraft: wakes and damage smoke (below)
void fx_want(double t, int event, const char* what, uint64_t id = 0);   // (the game's own effects we stand in for, below)
void fx_extend(uint64_t id, double until);
void fx_load_classes();
enum { FX_KILL = 0, FX_LAUNCH = 1 };
void kill_packet(const mfx::KillIn& k);   // a killed aircraft: its fireball and falling wreck (below)
void missile_packet(const mfx::MissileIn& m);   // a flying missile: its motor smoke (below)
mfx::WindProfile g_wprof;   // the wind by height round the camera (MFXP1): each bit of smoke takes the wind at its height
void launch_view_packet(const mfx::MissileIn& m, mfx::LiveTrail* T, bool smoking = false);   // (the launch view, below)
void wreck_packet(const mfx::WreckTrack& w);   // where DCS's own wreck is (below)
void udp_drain()
{
	const uint64_t f = g_frame_for_udp();
	if (g_udp == INVALID_SOCKET && f >= g_udp_retry_frame) {
		g_udp_retry_frame = f + 120;   // a reloading core may still hold the port for a moment: retry every ~1 s
		WSADATA w;
		if (!g_wsa && WSAStartup(MAKEWORD(2, 2), &w) == 0) g_wsa = true;
		if (g_wsa) {
			// not inheritable (2026-12-12): a program another hook starts while DCS runs (a force-feedback bridge on the
			// box) got a copy of this socket, outlived DCS and kept the port, so the next DCS never received a camera
			// and every burst was refused until that program was closed
			SOCKET s = WSASocketW(AF_INET, SOCK_DGRAM, IPPROTO_UDP, nullptr, 0, WSA_FLAG_NO_HANDLE_INHERIT);
			if (s != INVALID_SOCKET) SetHandleInformation(reinterpret_cast<HANDLE>(s), HANDLE_FLAG_INHERIT, 0);
			sockaddr_in a{};
			a.sin_family = AF_INET; a.sin_port = htons(uint16_t(mfx::CAM_PORT)); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
			int err = 0;
			if (s != INVALID_SOCKET && bind(s, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0) {
				u_long nb = 1;
				ioctlsocket(s, FIONBIO, &nb);
				g_udp = s;
				logf("camera: listening for the hook on 127.0.0.1:%d (UDP)", mfx::CAM_PORT);
			} else {
				err = WSAGetLastError();   // before closesocket, which resets it (the old log always said "error 0")
				if (s != INVALID_SOCKET) closesocket(s);
				if (!g_udp_bind_logged) { g_udp_bind_logged = true; logf("camera: cannot bind 127.0.0.1:%d yet (error %d) - retrying", mfx::CAM_PORT, err); }
			}
		}
	}
	if (g_udp == INVALID_SOCKET) return;
	char buf[2048];   // the terrain packet: a 9 x 9 grid, ~600 bytes
	for (int i = 0; i < 512; i++) {
		int n = recvfrom(g_udp, buf, int(sizeof buf) - 1, 0, nullptr, nullptr);
		if (n <= 0) break;
		buf[n] = 0;
		if (std::strncmp(buf, "MFXT1 ", 6) == 0) {
			mfx::ShotIn::Ground g;
			if (mfx::parse_terrain_packet(buf, g)) {
				if (!g_test_ground.known()) logf("test bursts: terrain from the hook (%d x %d, %.0f m apart)", g.n, g.n, g.step);
				g_test_ground = std::move(g);
				g_test_ground_tick = GetTickCount64();
			}
			continue;
		}
		if (std::strncmp(buf, "MFXW1 ", 6) == 0) {   // DCS's own falling wreck
			mfx::WreckTrack w;
			unsigned long long wseq = 0;
			if (mfx::parse_wreck_packet(buf, w, wseq)) wreck_packet(w);
			continue;
		}
		if (std::strncmp(buf, "MFXK1 ", 6) == 0) {
			mfx::KillIn k;
			unsigned long long kseq = 0;
			if (mfx::parse_kill_packet(buf, k, kseq)) kill_packet(k);
			continue;
		}
		if (std::strncmp(buf, "MFXP1 ", 6) == 0) {   // the wind by height round the camera (P: profile; W is the wreck)
			mfx::WindProfile wp;
			if (mfx::parse_wind_packet(buf, wp)) {
				static double logged = -1e9;
				if (std::fabs(wp.t - logged) > 60.0) {
					logged = wp.t;
					const mfx::V3 s0 = wp.at(wp.gy + 10.0), s1 = wp.at(wp.gy + 1000.0), s2 = wp.at(wp.gy + 5000.0);
					logf("wind by height: %zu levels; 10 m above the ground %.1f m/s, 1 km %.1f, 5 km %.1f", wp.y.size(), mfx::len(s0), mfx::len(s1), mfx::len(s2));
				}
				g_wprof = std::move(wp);
			}
			continue;
		}
		if (std::strncmp(buf, "MFXM1 ", 6) == 0) {   // a flying missile, with its motor
			mfx::MissileIn m;
			unsigned long long mseq = 0;
			if (mfx::parse_missile_packet(buf, m, mseq)) missile_packet(m);
			continue;
		}
		if (std::strncmp(buf, "MFXA1 ", 6) == 0) {
			mfx::AirIn a;
			unsigned long long aseq = 0;
			if (mfx::parse_air_packet(buf, a, aseq)) air_packet(a);
			continue;
		}
		if (std::strncmp(buf, "MFXG1 ", 6) == 0) {
			mfx::Geo g;
			if (mfx::parse_geo_packet(buf, g)) {
				const bool first = !g_sun.ok;
				g_sun.g = g;
				mfx::sun_position(g, g_sun.el, g_sun.az);
				g_sun.ok = true;
				static uint64_t logged = 0;
				if (first || GetTickCount64() - logged > 60000) {
					logged = GetTickCount64();
					logf("sun: elevation %.1f, azimuth %.1f (%.3f, %.3f on %04d-%02d-%02d at %02d:%02d mission time, UTC%+.1f)", g_sun.el, g_sun.az, g.lat, g.lon,
					     g.year, g.month, g.day, int(std::fmod(g.secs, 86400.0) / 3600), int(std::fmod(g.secs, 3600.0) / 60), g.utc);
				}
			}
			g_sun.tick = GetTickCount64();
			continue;
		}
		mfx::Cam c{};
		unsigned long long seq = 0;
		if (!mfx::parse_cam_packet(buf, c, seq)) continue;
		// newest wins; an older or repeated packet is ignored - unless the sequence restarted (a reloaded hook)
		if (g_udp_updates && seq <= g_udp_seq && g_udp_seq - seq < 1000) continue;
		g_udp_seq = seq;
		c.updates = ++g_udp_updates; g_udp_cam = c; g_udp_last_frame = f;
		cam_hist_add(c);
	}
}
void udp_close()
{
	if (g_udp != INVALID_SOCKET) { closesocket(g_udp); g_udp = INVALID_SOCKET; }
	if (g_wsa) { WSACleanup(); g_wsa = false; }
}
const char* g_cam_source = "none";

bool read_cam(mfx::Cam& c)
{
	udp_drain();
	// the last camera stays valid while the hook is quiet (pause, menus): explosions already in the sky keep being drawn,
	// Callers that need a LIVE hook use g_cam_ok (stale after 30 frames without news)
	if (g_udp_updates) { c = g_udp_cam; g_cam_source = g_frame_for_udp() - g_udp_last_frame < 60 ? "hook UDP" : "hook UDP (quiet: last camera kept)"; return true; }
	g_cam_source = g_udp == INVALID_SOCKET ? "none (not listening)" : "none (no packets from the hook yet)";
	return false;
}

// ---------------------------------------------------------------- frame state
mfx::Cam g_cam{};
bool g_cam_ok = false;
uint32_t g_cam_last_updates = 0;
int g_cam_stale = 0;
uint64_t g_frame = 0;
uint64_t g_frame_for_udp() { return g_frame; }
LARGE_INTEGER g_qpf{}, g_qpc_last{};
float g_aspect = 16.0f / 9.0f;
uint32_t g_bb_w = 0, g_bb_h = 0;

// learning
struct CandKey { uint64_t res; uint32_t off; int kind; bool operator<(const CandKey& o) const { return std::tie(res, off, kind) < std::tie(o.res, o.off, o.kind); } };
struct Cand { uint32_t hits = 0; int lay = -1; int perm = -1; float vfov = 0, near_m = 0; uint64_t size = 0; };
std::map<CandKey, Cand> g_cands;
int g_learn_left = LEARN_FRAMES;
int g_learn_round = 0;
// learning back-off (a player's 4K multiplayer flight, 2026-12-02: the camera was never found, and a failed round
// restarted at once, so every constant-buffer write DCS made was scanned for the whole flight): after LEARN_FAILS_MAX
// failed rounds in a row the next round waits LEARN_BACKOFF_S; the hook's camera coming back after a gap (a mission
// load) clears it
constexpr int LEARN_FAILS_MAX = 3;
constexpr double LEARN_BACKOFF_S = 60.0;
int g_learn_fails = 0;
uint64_t g_learn_wait_until = 0;   // GetTickCount64() before which no new round starts (0 = none)
// diagnostics (config "diag_every_s" > 0): time in our constant-buffer hooks (lock wait included) and frame times
std::atomic<int64_t> g_diag_buf_ticks{0}, g_diag_buf_calls{0};
struct DiagTimer {
	LARGE_INTEGER t0;
	DiagTimer() { QueryPerformanceCounter(&t0); }
	~DiagTimer() { LARGE_INTEGER t1; QueryPerformanceCounter(&t1); g_diag_buf_ticks += t1.QuadPart - t0.QuadPart; g_diag_buf_calls++; }
};

// Watched matrix locations. DCS keeps the main projection and the main view rotation in DIFFERENT buffers, and the
// projection's buffer is rewritten many times per frame by cockpit-display / mirror passes (seen live 2026-11-24).
struct CamBuf { uint64_t res; uint32_t off; int kind; int lay, perm; uint32_t hits; uint64_t last_frame; uint32_t writes; };  // kind 0 proj, 1 view
std::vector<CamBuf> g_cambufs;
struct MainSnap { bool ok = false; uint64_t res = 0; uint32_t off = 0; std::vector<unsigned char> bytes; };
MainSnap g_main_proj, g_main_view;   // first main-view projection / Lua-matching view written this frame
MainSnap g_prev_main_proj, g_prev_main_view;
MainSnap g_proj_latest;   // the latest write to a watched projection buffer, whatever pass it is for (a targeting pod's camera)
uint64_t g_rejected_proj = 0;  // 16:9 projections whose rotation is not the world camera's (mirrors, wide passes)  // the frame just presented (what a capture in reshade_present belongs to)

struct Mapped { unsigned char* p; uint64_t off, size; };
std::unordered_map<uint64_t, Mapped> g_mapped;

struct Snap { uint64_t res; uint32_t order; std::vector<unsigned char> bytes; };
std::vector<Snap> g_snaps, g_prev_snaps;   // camera-buffer writes this frame / last frame
uint32_t g_snap_order = 0;

// statistics over STATS_FRAMES
struct Stats {
	int frames = 0, main_found = 0;
	float off_min[4] = {1e9f, 1e9f, 1e9f, 1e9f}, off_max[4] = {-1e9f, -1e9f, -1e9f, -1e9f};
	int off_changes[4] = {0, 0, 0, 0};
	float off_last[4] = {0, 0, 0, 0};
	bool have_last = false;
	float vfov = 0, near_m = 0, aspect = 0;
	struct Pos { uint64_t res = 0; std::vector<uint32_t> f3, d3; std::vector<double> f3e, d3e; } pos[2];  // in proj / view buffer
	int lua_matches_view = 0, view_found = 0;
} g_st;
std::string g_stats_line = "(no stats yet)";

// depth choice
struct TexInfo { uint32_t w, h, fmt, samples; };  // fmt = DXGI_FORMAT
bool native_tex2d(uint64_t res, TexInfo& out)
{
	auto* r = reinterpret_cast<ID3D11Resource*>(res);
	if (!r) return false;
	D3D11_RESOURCE_DIMENSION dim = D3D11_RESOURCE_DIMENSION_UNKNOWN;
	r->GetType(&dim);
	if (dim != D3D11_RESOURCE_DIMENSION_TEXTURE2D) return false;
	D3D11_TEXTURE2D_DESC d{};
	static_cast<ID3D11Texture2D*>(r)->GetDesc(&d);
	out = {d.Width, d.Height, uint32_t(d.Format), d.SampleDesc.Count};
	return true;
}
std::unordered_map<uint64_t, uint64_t> g_cmd_ds;            // command list -> bound depth RESOURCE (resolved at bind time)
std::unordered_map<uint64_t, TexInfo> g_tex_info;           // depth resource -> description (read while it was alive)
std::unordered_map<uint64_t, uint32_t> g_draws, g_draws_prev;  // depth resource -> draws this / last frame
// depth resource -> draws into DCS's HDR scene (16-bit float, multisampled target) this / last frame. The scene depth is
// the busiest of these (lead 2026-11-27: in some views - towards the sun, mostly sky - another depth buffer had the
// most draws over the whole frame, so the HDR scene's draws were not recognised and the impacts fell back to drawing
// over everything at Present: flat, hard-edged, ignoring depth)
std::unordered_map<uint64_t, uint32_t> g_hdr_draws, g_hdr_draws_prev;
uint64_t g_depth_res = 0;
std::vector<std::pair<uint64_t, uint32_t>> g_depth_top;    // up to 3 screen-sized depth resources by draws (last frame)
uint32_t g_depth_draws = 0, g_depth_w = 0, g_depth_h = 0, g_depth_fmt = 0, g_depth_samples = 0;
int g_inflight_frames = 0;

// ---------------------------------------------------------------- native D3D11 access
// ReShade is built with MSVC, this DLL with GCC (MinGW), and the two return a struct from a C++ method differently
// (MSVC: hidden result pointer in RDX; GCC: in RAX). Calling ANY ReShade API method that RETURNS a struct
// (resource, resource_desc, resource_view, ...) passes garbage: sc->get_current_back_buffer() made ReShade write to
// address 0 and crashed DCS on 2026-11-24. Only call methods returning scalars or pointers (get_native, get_api,
// get_device, get_hwnd, get_immediate_command_list) and do everything else on the native D3D11 objects: in D3D11,
// ReShade's resource/view handles ARE the native ID3D11* pointers. build.sh refuses the forbidden calls.

// Back buffer 0 of the presenting swap chain (D3D11: always the current one). AddRef'd: caller releases.
ID3D11Texture2D* native_back_buffer(swapchain* sc)
{
	auto* s = reinterpret_cast<IDXGISwapChain*>(sc->get_native());
	ID3D11Texture2D* t = nullptr;
	if (!s || FAILED(s->GetBuffer(0, __uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t)))) return nullptr;
	return t;
}

// Resource behind a depth-stencil view (no reference kept: used as an identity and only while DCS holds it).
uint64_t native_dsv_resource(uint64_t dsv)
{
	if (!dsv) return 0;
	ID3D11Resource* r = nullptr;
	reinterpret_cast<ID3D11DepthStencilView*>(dsv)->GetResource(&r);
	if (r) r->Release();
	return reinterpret_cast<uint64_t>(r);
}

bool native_cbuffer(uint64_t res, uint64_t* size)
{
	auto* r = reinterpret_cast<ID3D11Resource*>(res);
	if (!r) return false;
	D3D11_RESOURCE_DIMENSION dim = D3D11_RESOURCE_DIMENSION_UNKNOWN;
	r->GetType(&dim);
	if (dim != D3D11_RESOURCE_DIMENSION_BUFFER) return false;
	D3D11_BUFFER_DESC d{};
	static_cast<ID3D11Buffer*>(r)->GetDesc(&d);
	*size = d.ByteWidth;
	return (d.BindFlags & D3D11_BIND_CONSTANT_BUFFER) != 0;
}

// ---------------------------------------------------------------- D3D11 capture machinery
ID3D11Device* g_dev = nullptr;
ID3D11ComputeShader* g_cs_ms = nullptr;   // Texture2DMS<float> sample 0 -> RWTexture2D<float>
ID3D11ComputeShader* g_cs4_ms = nullptr;  // float4 variants (HDR colour readback for exposure calibration)
ID3D11ComputeShader* g_cs4_ss = nullptr;
ID3D11ComputeShader* g_cs_ss = nullptr;   // Texture2D<float> -> RWTexture2D<float>
bool g_cs_tried = false;

const char* const CS_SRC = R"(
#ifndef T
#define T float
#endif
#ifdef MS
Texture2DMS<T> src : register(t0);
#else
Texture2D<T> src : register(t0);
#endif
RWTexture2D<T> dst : register(u0);
cbuffer C : register(b0) { uint2 size; uint2 pad; };
[numthreads(8, 8, 1)]
void main(uint3 id : SV_DispatchThreadID)
{
	if (any(id.xy >= size)) return;
#ifdef MS
	dst[id.xy] = src.Load(int2(id.xy), 0);
#else
	dst[id.xy] = src.Load(int3(id.xy, 0));
#endif
}
)";

template <class T> void rel(T*& p) { if (p) { p->Release(); p = nullptr; } }

bool build_shaders()
{
	if (g_cs_tried) return g_cs_ms && g_cs_ss;
	g_cs_tried = true;
	if (!g_dev) return false;
	HMODULE dc = LoadLibraryW(L"d3dcompiler_47.dll");
	auto compile = dc ? reinterpret_cast<pD3DCompile>(reinterpret_cast<void*>(GetProcAddress(dc, "D3DCompile"))) : nullptr;
	if (!compile) { logf("capture: d3dcompiler_47.dll / D3DCompile not available"); return false; }
	for (int v = 0; v < 4; v++) {
		const bool ms = v & 1, f4 = v >= 2;
		const D3D_SHADER_MACRO defs[4][3] = {{{nullptr, nullptr}}, {{"MS", "1"}, {nullptr, nullptr}},
		                                      {{"T", "float4"}, {nullptr, nullptr}}, {{"MS", "1"}, {"T", "float4"}, {nullptr, nullptr}}};
		ID3DBlob *code = nullptr, *err = nullptr;
		HRESULT hr = compile(CS_SRC, std::strlen(CS_SRC), "mfx_readback_cs", defs[v], nullptr, "main", "cs_5_0", 0, 0, &code, &err);
		if (FAILED(hr)) {
			logf("capture: depth shader compile failed: %s", err ? static_cast<const char*>(err->GetBufferPointer()) : "?");
			rel(err); rel(code);
			return false;
		}
		ID3D11ComputeShader** slot = f4 ? (ms ? &g_cs4_ms : &g_cs4_ss) : (ms ? &g_cs_ms : &g_cs_ss);
		g_dev->CreateComputeShader(code->GetBufferPointer(), code->GetBufferSize(), nullptr, slot);
		rel(code); rel(err);
	}
	return g_cs_ms && g_cs_ss && g_cs4_ms && g_cs4_ss;
}

// Read a colour texture (sample 0 when multisampled) as float4 rows. Saves and restores CS slot 0 state.
bool read_color4(ID3D11DeviceContext* ctx, ID3D11Texture2D* src, std::vector<float>& out, uint32_t& w, uint32_t& h, DXGI_FORMAT& fmt)
{
	if (!src || !build_shaders()) return false;
	D3D11_TEXTURE2D_DESC sd0;
	src->GetDesc(&sd0);
	w = sd0.Width; h = sd0.Height; fmt = sd0.Format;
	const bool ms = sd0.SampleDesc.Count > 1;
	ID3D11ShaderResourceView* srv = nullptr;
	ID3D11Texture2D *outt = nullptr, *stage = nullptr;
	ID3D11UnorderedAccessView* uav = nullptr;
	ID3D11Buffer* cb = nullptr;
	bool ok = false;
	do {
		D3D11_SHADER_RESOURCE_VIEW_DESC sd{};
		sd.Format = sd0.Format;
		if (sd0.Format == DXGI_FORMAT_R16G16B16A16_TYPELESS) sd.Format = DXGI_FORMAT_R16G16B16A16_FLOAT;
		sd.ViewDimension = ms ? D3D11_SRV_DIMENSION_TEXTURE2DMS : D3D11_SRV_DIMENSION_TEXTURE2D;
		if (!ms) sd.Texture2D.MipLevels = 1;
		ID3D11Texture2D* readable = nullptr;
		if (FAILED(g_dev->CreateShaderResourceView(src, &sd, &srv))) {
			// not shader-readable (swap chain buffers often are not): copy into a texture that is
			if (ms) break;
			D3D11_TEXTURE2D_DESC cd = sd0;
			cd.BindFlags = D3D11_BIND_SHADER_RESOURCE; cd.Usage = D3D11_USAGE_DEFAULT; cd.CPUAccessFlags = 0; cd.MiscFlags = 0; cd.MipLevels = 1; cd.ArraySize = 1;
			if (FAILED(g_dev->CreateTexture2D(&cd, nullptr, &readable))) break;
			ctx->CopySubresourceRegion(readable, 0, 0, 0, 0, src, 0, nullptr);
			HRESULT hr2 = g_dev->CreateShaderResourceView(readable, &sd, &srv);
			readable->Release();
			if (FAILED(hr2)) break;
		}
		D3D11_TEXTURE2D_DESC td{};
		td.Width = w; td.Height = h; td.MipLevels = 1; td.ArraySize = 1; td.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
		td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
		if (FAILED(g_dev->CreateTexture2D(&td, nullptr, &outt))) break;
		td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
		if (FAILED(g_dev->CreateTexture2D(&td, nullptr, &stage))) break;
		if (FAILED(g_dev->CreateUnorderedAccessView(outt, nullptr, &uav))) break;
		const uint32_t cbd[4] = {w, h, 0, 0};
		D3D11_BUFFER_DESC bd{16, D3D11_USAGE_IMMUTABLE, D3D11_BIND_CONSTANT_BUFFER, 0, 0, 0};
		D3D11_SUBRESOURCE_DATA init{cbd, 0, 0};
		if (FAILED(g_dev->CreateBuffer(&bd, &init, &cb))) break;
		ID3D11ComputeShader* old_cs = nullptr;
		ID3D11ClassInstance* old_ci[256];
		UINT old_nci = 256;
		ID3D11ShaderResourceView* old_srv = nullptr;
		ID3D11UnorderedAccessView* old_uav = nullptr;
		ID3D11Buffer* old_cb = nullptr;
		ctx->CSGetShader(&old_cs, old_ci, &old_nci);
		ctx->CSGetShaderResources(0, 1, &old_srv);
		ctx->CSGetUnorderedAccessViews(0, 1, &old_uav);
		ctx->CSGetConstantBuffers(0, 1, &old_cb);
		ctx->CSSetShader(ms ? g_cs4_ms : g_cs4_ss, nullptr, 0);
		ctx->CSSetShaderResources(0, 1, &srv);
		ctx->CSSetUnorderedAccessViews(0, 1, &uav, nullptr);
		ctx->CSSetConstantBuffers(0, 1, &cb);
		ctx->Dispatch((w + 7) / 8, (h + 7) / 8, 1);
		ctx->CSSetShader(old_cs, old_ci, old_nci);
		ctx->CSSetShaderResources(0, 1, &old_srv);
		const UINT keep = UINT(-1);
		ctx->CSSetUnorderedAccessViews(0, 1, &old_uav, &keep);
		ctx->CSSetConstantBuffers(0, 1, &old_cb);
		rel(old_cs); rel(old_srv); rel(old_uav); rel(old_cb);
		for (UINT i = 0; i < old_nci && i < 256; i++) rel(old_ci[i]);
		ctx->CopyResource(stage, outt);
		D3D11_MAPPED_SUBRESOURCE m;
		if (FAILED(ctx->Map(stage, 0, D3D11_MAP_READ, 0, &m))) break;
		out.resize(size_t(w) * h * 4);
		for (uint32_t y = 0; y < h; y++)
			std::memcpy(&out[size_t(y) * w * 4], static_cast<const unsigned char*>(m.pData) + size_t(y) * m.RowPitch, size_t(w) * 16);
		ctx->Unmap(stage, 0);
		ok = true;
	} while (false);
	rel(srv); rel(outt); rel(stage); rel(uav); rel(cb);
	return ok;
}

DXGI_FORMAT depth_srv_format(DXGI_FORMAT f)
{
	switch (f) {
	case DXGI_FORMAT_R32G8X24_TYPELESS: case DXGI_FORMAT_D32_FLOAT_S8X24_UINT: return DXGI_FORMAT_R32_FLOAT_X8X24_TYPELESS;
	case DXGI_FORMAT_R24G8_TYPELESS: case DXGI_FORMAT_D24_UNORM_S8_UINT: return DXGI_FORMAT_R24_UNORM_X8_TYPELESS;
	case DXGI_FORMAT_R32_TYPELESS: case DXGI_FORMAT_D32_FLOAT: return DXGI_FORMAT_R32_FLOAT;
	case DXGI_FORMAT_R16_TYPELESS: case DXGI_FORMAT_D16_UNORM: return DXGI_FORMAT_R16_UNORM;
	default: return DXGI_FORMAT_UNKNOWN;
	}
}

DXGI_FORMAT typeless_of(DXGI_FORMAT f)
{
	switch (f) {
	case DXGI_FORMAT_D32_FLOAT_S8X24_UINT: return DXGI_FORMAT_R32G8X24_TYPELESS;
	case DXGI_FORMAT_D24_UNORM_S8_UINT: return DXGI_FORMAT_R24G8_TYPELESS;
	case DXGI_FORMAT_D32_FLOAT: return DXGI_FORMAT_R32_TYPELESS;
	case DXGI_FORMAT_D16_UNORM: return DXGI_FORMAT_R16_TYPELESS;
	default: return f;
	}
}

// Copy of a depth texture we can read (same size/format/samples, shader-resource bind only).
struct DepthCopy {
	ID3D11Texture2D* tex = nullptr;
	D3D11_TEXTURE2D_DESC desc{};
	bool filled = false;
	bool ensure(ID3D11Texture2D* src)
	{
		D3D11_TEXTURE2D_DESC d;
		src->GetDesc(&d);
		d.Format = typeless_of(d.Format);
		d.BindFlags = D3D11_BIND_SHADER_RESOURCE;
		d.Usage = D3D11_USAGE_DEFAULT;
		d.CPUAccessFlags = 0;
		d.MiscFlags = 0;
		d.MipLevels = 1;
		if (tex && std::memcmp(&d, &desc, sizeof d) == 0) return true;
		rel(tex);
		desc = d;
		return SUCCEEDED(g_dev->CreateTexture2D(&desc, nullptr, &tex));
	}
	void release() { rel(tex); filled = false; }
};
DepthCopy g_depth_at_present, g_depth_at_clear;
DepthCopy g_depth_copies[3];

struct Capture {
	std::wstring dir;
	int frames_left = 0;
	int seq = 0;            // frame index within this capture
	bool want_clear_copy = false;  // copy the scene depth at DCS's next clear of it
	int clear_for = -1;            // captured frame whose clear-time depth is pending
	uint64_t clear_armed_frame = 0;
	bool active = false;
	std::string reason;
} g_cap;
int g_captures_done = 0;
bool g_auto_done = false;
bool g_hotkey_down = false;

bool write_file(const std::wstring& p, const void* data, size_t n)
{
	FILE* f = _wfopen(p.c_str(), L"wb");
	if (!f) return false;
	const bool ok = std::fwrite(data, 1, n, f) == n;
	std::fclose(f);
	return ok;
}

// Read a depth copy (sample 0) as float32 rows via the compute shader. Saves and restores CS slot 0 state.
bool read_depth(ID3D11DeviceContext* ctx, DepthCopy& dc, std::vector<float>& out, uint32_t& w, uint32_t& h)
{
	if (!dc.tex || !dc.filled || !build_shaders()) return false;
	w = dc.desc.Width; h = dc.desc.Height;
	const bool ms = dc.desc.SampleDesc.Count > 1;
	const DXGI_FORMAT vf = depth_srv_format(dc.desc.Format);
	if (vf == DXGI_FORMAT_UNKNOWN) { logf("capture: unsupported depth format %d", int(dc.desc.Format)); return false; }
	D3D11_SHADER_RESOURCE_VIEW_DESC sd{};
	sd.Format = vf;
	sd.ViewDimension = ms ? D3D11_SRV_DIMENSION_TEXTURE2DMS : D3D11_SRV_DIMENSION_TEXTURE2D;
	if (!ms) sd.Texture2D.MipLevels = 1;
	ID3D11ShaderResourceView* srv = nullptr;
	ID3D11Texture2D *outt = nullptr, *stage = nullptr;
	ID3D11UnorderedAccessView* uav = nullptr;
	ID3D11Buffer* cb = nullptr;
	bool ok = false;
	do {
		if (FAILED(g_dev->CreateShaderResourceView(dc.tex, &sd, &srv))) break;
		D3D11_TEXTURE2D_DESC td{};
		td.Width = w; td.Height = h; td.MipLevels = 1; td.ArraySize = 1; td.Format = DXGI_FORMAT_R32_FLOAT;
		td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
		if (FAILED(g_dev->CreateTexture2D(&td, nullptr, &outt))) break;
		td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
		if (FAILED(g_dev->CreateTexture2D(&td, nullptr, &stage))) break;
		if (FAILED(g_dev->CreateUnorderedAccessView(outt, nullptr, &uav))) break;
		const uint32_t cbd[4] = {w, h, 0, 0};
		D3D11_BUFFER_DESC bd{16, D3D11_USAGE_IMMUTABLE, D3D11_BIND_CONSTANT_BUFFER, 0, 0, 0};
		D3D11_SUBRESOURCE_DATA init{cbd, 0, 0};
		if (FAILED(g_dev->CreateBuffer(&bd, &init, &cb))) break;

		ID3D11ComputeShader* old_cs = nullptr;
		ID3D11ClassInstance* old_ci[256];
		UINT old_nci = 256;
		ID3D11ShaderResourceView* old_srv = nullptr;
		ID3D11UnorderedAccessView* old_uav = nullptr;
		ID3D11Buffer* old_cb = nullptr;
		ctx->CSGetShader(&old_cs, old_ci, &old_nci);
		ctx->CSGetShaderResources(0, 1, &old_srv);
		ctx->CSGetUnorderedAccessViews(0, 1, &old_uav);
		ctx->CSGetConstantBuffers(0, 1, &old_cb);

		ctx->CSSetShader(ms ? g_cs_ms : g_cs_ss, nullptr, 0);
		ctx->CSSetShaderResources(0, 1, &srv);
		ctx->CSSetUnorderedAccessViews(0, 1, &uav, nullptr);
		ctx->CSSetConstantBuffers(0, 1, &cb);
		ctx->Dispatch((w + 7) / 8, (h + 7) / 8, 1);

		ctx->CSSetShader(old_cs, old_ci, old_nci);
		ctx->CSSetShaderResources(0, 1, &old_srv);
		const UINT keep = UINT(-1);
		ctx->CSSetUnorderedAccessViews(0, 1, &old_uav, &keep);
		ctx->CSSetConstantBuffers(0, 1, &old_cb);
		rel(old_cs); rel(old_srv); rel(old_uav); rel(old_cb);
		for (UINT i = 0; i < old_nci && i < 256; i++) rel(old_ci[i]);

		ctx->CopyResource(stage, outt);
		D3D11_MAPPED_SUBRESOURCE m;
		if (FAILED(ctx->Map(stage, 0, D3D11_MAP_READ, 0, &m))) break;
		out.resize(size_t(w) * h);
		for (uint32_t y = 0; y < h; y++)
			std::memcpy(&out[size_t(y) * w], static_cast<const unsigned char*>(m.pData) + size_t(y) * m.RowPitch, size_t(w) * 4);
		ctx->Unmap(stage, 0);
		ok = true;
	} while (false);
	rel(srv); rel(outt); rel(stage); rel(uav); rel(cb);
	return ok;
}

bool read_color(ID3D11DeviceContext* ctx, ID3D11Texture2D* bb, std::vector<unsigned char>& out, D3D11_TEXTURE2D_DESC& d)
{
	bb->GetDesc(&d);
	ID3D11Texture2D *resolved = nullptr, *stage = nullptr;
	ID3D11Texture2D* src = bb;
	bool ok = false;
	do {
		D3D11_TEXTURE2D_DESC t = d;
		t.MipLevels = 1; t.ArraySize = 1; t.MiscFlags = 0;
		if (d.SampleDesc.Count > 1) {
			t.SampleDesc.Count = 1; t.SampleDesc.Quality = 0; t.Usage = D3D11_USAGE_DEFAULT; t.BindFlags = 0; t.CPUAccessFlags = 0;
			if (FAILED(g_dev->CreateTexture2D(&t, nullptr, &resolved))) break;
			ctx->ResolveSubresource(resolved, 0, bb, 0, d.Format);
			src = resolved;
		}
		t.SampleDesc.Count = 1; t.SampleDesc.Quality = 0;
		t.Usage = D3D11_USAGE_STAGING; t.BindFlags = 0; t.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
		if (FAILED(g_dev->CreateTexture2D(&t, nullptr, &stage))) break;
		ctx->CopySubresourceRegion(stage, 0, 0, 0, 0, src, 0, nullptr);
		D3D11_MAPPED_SUBRESOURCE m;
		if (FAILED(ctx->Map(stage, 0, D3D11_MAP_READ, 0, &m))) break;
		const size_t row = size_t(d.Width) * 4;  // all expected back buffer formats are 32-bit
		out.resize(row * d.Height);
		for (uint32_t y = 0; y < d.Height; y++)
			std::memcpy(&out[y * row], static_cast<const unsigned char*>(m.pData) + size_t(y) * m.RowPitch, row);
		ctx->Unmap(stage, 0);
		ok = true;
	} while (false);
	rel(resolved); rel(stage);
	return ok;
}

std::string json_cam(const mfx::Cam& c)
{
	char b[512];
	std::snprintf(b, sizeof b,
	              "{\"pos\": [%.4f, %.4f, %.4f], \"fwd\": [%.7f, %.7f, %.7f], \"up\": [%.7f, %.7f, %.7f], "
	              "\"right\": [%.7f, %.7f, %.7f], \"t\": %.5f, \"updates\": %u}",
	              c.pos[0], c.pos[1], c.pos[2], c.fwd[0], c.fwd[1], c.fwd[2], c.up[0], c.up[1], c.up[2],
	              c.right[0], c.right[1], c.right[2], c.t, c.updates);
	return b;
}

void capture_depth_copy(ID3D11DeviceContext* ctx, DepthCopy& dc, uint64_t res = 0)
{
	dc.filled = false;
	if (!res) res = g_depth_res;
	if (!res) return;
	auto* src = reinterpret_cast<ID3D11Resource*>(res);
	ID3D11Texture2D* t = nullptr;
	if (FAILED(src->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t)))) return;
	if (dc.ensure(t)) { ctx->CopyResource(dc.tex, t); dc.filled = true; }
	t->Release();
}

void write_depth(ID3D11DeviceContext* ctx, DepthCopy& dc, const wchar_t* name)
{
	std::vector<float> d;
	uint32_t w = 0, h = 0;
	if (read_depth(ctx, dc, d, w, h)) write_file(g_cap.dir + name, d.data(), d.size() * 4);
	else logf("capture: %ls not written", name);
}

// Called at Present for each captured frame.
void capture_frame(command_queue* queue, swapchain* sc, bool late = false)
{
	// in reshade_present this frame's per-frame data has already been rotated into the prev_ slots by c_present
	const std::vector<Snap>& snapv = late ? g_prev_snaps : g_snaps;
	const MainSnap& mproj = late ? g_prev_main_proj : g_main_proj;
	const MainSnap& mview = late ? g_prev_main_view : g_main_view;
	auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(queue->get_immediate_command_list()->get_native());
	wchar_t fn[64];

	const int k = g_cap.seq;
	ID3D11Texture2D* bb = native_back_buffer(sc);
	std::vector<unsigned char> color;
	D3D11_TEXTURE2D_DESC cd{};
	const bool color_ok = bb && read_color(ctx, bb, color, cd);
	rel(bb);
	if (color_ok) { swprintf(fn, 64, L"f%d_color.raw", k); write_file(g_cap.dir + fn, color.data(), color.size()); }

	// the three most-drawn screen-sized depth buffers (cockpit and world are separate in DCS)
	std::string depths;
	for (size_t i = 0; i < g_depth_top.size() && i < 3; i++) {
		capture_depth_copy(ctx, g_depth_copies[i], g_depth_top[i].first);
		swprintf(fn, 64, L"f%d_depth%u.f32", k, unsigned(i));
		write_depth(ctx, g_depth_copies[i], fn);
		const auto& dd = g_depth_copies[i].desc;
		char b[256];
		std::snprintf(b, sizeof b, "%s{\"file\": \"f%d_depth%u.f32\", \"res\": \"%llx\", \"draws\": %u, \"width\": %u, \"height\": %u, \"dxgi_format\": %d, \"samples\": %u}",
		              i ? ", " : "", k, unsigned(i), (unsigned long long)g_depth_top[i].first, g_depth_top[i].second, dd.Width, dd.Height, int(dd.Format), dd.SampleDesc.Count);
		depths += b;
	}
	std::string mains;
	const MainSnap* ms[2] = {&mproj, &mview};
	for (int i = 0; i < 2; i++) {
		if (!ms[i]->ok) continue;
		swprintf(fn, 64, L"f%d_main_%ls.bin", k, i ? L"view" : L"proj");
		write_file(g_cap.dir + fn, ms[i]->bytes.data(), ms[i]->bytes.size());
		char b[200];
		std::snprintf(b, sizeof b, "%s\"main_%s\": {\"file\": \"f%d_main_%s.bin\", \"res\": \"%llx\", \"off\": %u}",
		              mains.empty() ? "" : ", ", i ? "view" : "proj", k, i ? "view" : "proj", (unsigned long long)ms[i]->res, ms[i]->off);
		mains += b;
	}

	std::string snaps;
	for (size_t i = 0; i < snapv.size(); i++) {
		swprintf(fn, 64, L"f%d_cbuf%u.bin", k, unsigned(i));
		write_file(g_cap.dir + fn, snapv[i].bytes.data(), snapv[i].bytes.size());
		char b[160];
		std::snprintf(b, sizeof b, "%s{\"file\": \"f%d_cbuf%u.bin\", \"res\": \"%llx\", \"order\": %u, \"size\": %u}",
		              i ? ", " : "", k, unsigned(i), (unsigned long long)snapv[i].res, snapv[i].order, unsigned(snapv[i].bytes.size()));
		snaps += b;
	}
	std::string cams;
	for (size_t i = 0; i < g_cambufs.size(); i++) {
		char b[200];
		std::snprintf(b, sizeof b, "%s{\"res\": \"%llx\", \"off\": %u, \"kind\": \"%s\", \"lay\": %d, \"perm\": %d}",
		              i ? ", " : "", (unsigned long long)g_cambufs[i].res, g_cambufs[i].off, g_cambufs[i].kind ? "view" : "proj",
		              g_cambufs[i].lay, g_cambufs[i].perm);
		cams += b;
	}
	char head[1024];
	std::snprintf(head, sizeof head,
	              "{\n \"build\": \"%s\", \"reason\": \"%s\", \"frame\": %llu, \"seq\": %d,\n"
	              " \"color\": {\"file\": \"f%d_color.raw\", \"ok\": %s, \"width\": %u, \"height\": %u, \"dxgi_format\": %d},\n"
	              " \"lua_cam_ok\": %s,\n",
	              BUILD, g_cap.reason.c_str(), (unsigned long long)g_frame, k, k, color_ok ? "true" : "false", cd.Width, cd.Height,
	              int(cd.Format), g_cam_ok ? "true" : "false");
	const std::string meta = std::string(head) + " \"lua_cam\": " + json_cam(g_cam) + ",\n \"depths\": [" + depths + "],\n " +
	                         (mains.empty() ? std::string() : mains + ",\n ") + "\"camera_buffers\": [" + cams +
	                         "],\n \"cbuf_snapshots\": [" + snaps + "]\n}\n";
	swprintf(fn, 64, L"f%d_meta.json", k);
	write_file(g_cap.dir + fn, meta.data(), meta.size());
	logf("capture %ls frame %d (%s): color %s, %u camera-buffer snapshots, main proj %s, main view %s", g_cap.dir.c_str(), k,
	     late ? "after all add-ons" : "at present", color_ok ? "ok" : "FAILED", unsigned(snapv.size()), mproj.ok ? "yes" : "no", mview.ok ? "yes" : "no");

	g_cap.seq++;
	g_cap.frames_left--;
	g_cap.clear_armed_frame = g_frame;
}

// ---------------------------------------------------------------- capture after every add-on has drawn
// Add-ons' present callbacks run in load order, so a capture taken in c_present can miss what a later add-on draws
// (seen 2026-11-24: 3 captures with a burst 60-140 m in view, no cloud).
// reshade_present fires after all present callbacks. The core registers it itself (under the loader's module, so
// no loader change) and unregisters it in shutdown, before the loader frees this DLL.
using RegFn = void (*)(void* module, reshade::addon_event ev, void* callback);
RegFn g_reg = nullptr, g_unreg = nullptr;
void* g_loader_mod = nullptr;
bool g_rp_registered = false;
bool g_rp_seen = false;
command_queue* g_last_queue = nullptr;
swapchain* g_last_sc = nullptr;
void capture_frame(command_queue* queue, swapchain* sc, bool late);

// ---------------------------------------------------------------- missile impacts
// slot_col: each puff's lit colour by its stable slot (lead 2026-11-27 "hitching": relighting whole shots every 4th
// frame - and in full whenever an ageing cloud dropped puffs - put 15-50 ms spikes on single frames)
// trail: a damaged aircraft's smoke (damage_trail.hpp) instead of a burst; its sim only carries life_max and the shading
struct ActiveShot { mfx::Shot sim; double t0; std::vector<mfx::V3> cols; uint64_t lit_frame = 0; bool classic = false;
                    std::vector<mfx::V3> slot_col; std::vector<uint8_t> slot_ok; uint64_t id = 0;
                    std::shared_ptr<mfx::LiveTrail> trail;
                    std::shared_ptr<mfx::LiveTrail> runaway;   // a burst whose runaway motor lays our missile smoke: that trail (also its own shot's)
                    bool runaway_done = false;
                    std::shared_ptr<mfx::Wreck> wreck; uint32_t body = 0;
                    std::shared_ptr<mfx::LaunchCloud> launch; bool launch_said = false;
                    double detail = -1, detail_t = 0; };   // its level of detail (sim.view_lod), eased; when last set (game time)   // a missile's ground launch cloud (launch_cloud.hpp)   // a killed aircraft's piece (wreck.hpp); body 0 draws its fireball
uint64_t g_shot_ids = 0;
std::unordered_map<uint64_t, mfx::MotorLight> g_motor_lights;   // missile id -> its burning motor (missile_smoke.hpp MotorLight)
// relighting runs on a worker thread (lead 2026-11-28: lighting was 3.5-4.5 ms of our ~5 ms frame with six bursts
// live). The job owns copies of the puffs, the shadow envelopes and the light; its colours land in each shot's slot
// cache a frame or two later (lighting changes slowly). A new burst is still lit at once on the frame thread.
struct LightResult { uint64_t id; std::vector<std::pair<uint32_t, mfx::V3>> cols; };
struct LightItem { uint64_t id; std::vector<mfx::Blob> blobs, occ; mfx::Light light; };
// one long-lived worker (a thread per job stalled the frame thread: 4-18 ms, impacts 43 first try)
struct LightWorker {
	std::thread th;
	std::mutex mx;
	std::condition_variable cv;
	std::vector<LightItem> in;            // the job waiting to run (moved in by the frame thread)
	std::vector<LightResult> out;         // the finished job's colours
	bool has_in = false, busy = false, has_out = false, quit = false;
	void start()
	{
		if (th.joinable()) return;
		quit = false;
		th = std::thread([this] {
			for (;;) {
				std::vector<LightItem> job;
				{
					std::unique_lock<std::mutex> lk(mx);
					cv.wait(lk, [this] { return has_in || quit; });
					if (quit) return;
					job.swap(in); has_in = false;
				}
				std::vector<LightResult> res;
				res.reserve(job.size());
				for (auto& it : job) {
					mfx::light_blobs(it.blobs, it.light, 1, 0, &it.occ);
					LightResult r{it.id, {}};
					r.cols.reserve(it.blobs.size());
					for (auto& b : it.blobs) r.cols.push_back({b.slot, b.col});
					res.push_back(std::move(r));
				}
				std::lock_guard<std::mutex> lk(mx);
				out.swap(res); has_out = true; busy = false;
			}
		});
	}
	void stop()
	{
		if (!th.joinable()) return;
		{ std::lock_guard<std::mutex> lk(mx); quit = true; }
		cv.notify_one();
		th.join();
		in.clear(); out.clear(); has_in = has_out = busy = false;
	}
	// DCS crashed on exit (2026-11-28, dcs.log-20261128-115736: abort in this DLL's static destructors): at process exit
	// Windows kills every thread, then unloads the DLLs WITHOUT our shutdown having run, so the std::thread here was
	// still joinable and its destructor called std::terminate. Hot reloads go through stop() and never get here; at
	// exit the thread is already gone and joining under the loader lock could hang, so let go of it
	~LightWorker() { if (th.joinable()) th.detach(); }
	// frame thread: never waits for the lighting itself (the lock only guards a few swaps)
	bool take(std::vector<LightResult>& r) { std::lock_guard<std::mutex> lk(mx); if (!has_out) return false; r.swap(out); has_out = false; return true; }
	bool idle() { std::lock_guard<std::mutex> lk(mx); return !busy && !has_out; }
	void submit(std::vector<LightItem>&& j) { { std::lock_guard<std::mutex> lk(mx); in = std::move(j); has_in = true; busy = true; } cv.notify_one(); }
};
LightWorker g_lw;
// a few long-lived threads for the per-frame shape building and tile sorting (the project lead 2026-12-18: "do 1 and 2":
// with smoke over most of the screen the frame's CPU was ~5 ms on one thread, shapes 3 + tiles 1.7). parallel_for
// runs f(i, worker) for every i in 0..n, the frame thread working too, and returns when all are done. A worker joins a
// batch only while it is open (a late wake-up never runs a finished batch's job). Same life as the lighting worker:
// stop() joins on a core reload, the destructor lets go at process exit (see ~LightWorker)
struct WorkPool {
	std::vector<std::thread> th;
	std::mutex mx;
	std::condition_variable cv, done_cv;
	const std::function<void(size_t, int)>* fn = nullptr;
	size_t n = 0;
	std::atomic<size_t> next{0};
	int active = 0;
	uint64_t gen = 0;
	bool open = false, quit = false;
	int size() const { return int(th.size()); }
	void run(const std::function<void(size_t, int)>* f, size_t cnt, int wid)
	{
		for (;;) { const size_t i = next.fetch_add(1); if (i >= cnt) break; (*f)(i, wid); }
	}
	void start(int k)
	{
		k = std::clamp(k, 0, 15);
		if (int(th.size()) == k) return;
		stop();
		quit = false;
		for (int w = 0; w < k; w++)
			th.emplace_back([this, w] {
				uint64_t seen = 0;
				std::unique_lock<std::mutex> lk(mx);
				for (;;) {
					cv.wait(lk, [&] { return quit || (open && gen != seen); });
					if (quit) return;
					seen = gen; ++active;
					const auto* f = fn; const size_t cnt = n;
					lk.unlock();
					run(f, cnt, w + 1);
					lk.lock();
					if (--active == 0) done_cv.notify_all();
				}
			});
	}
	void stop()
	{
		if (th.empty()) return;
		{ std::lock_guard<std::mutex> lk(mx); quit = true; }
		cv.notify_all();
		for (auto& t : th) if (t.joinable()) t.join();
		th.clear();
		quit = false; open = false; active = 0;
	}
	void parallel_for(size_t cnt, const std::function<void(size_t, int)>& f)
	{
		if (th.empty() || cnt < 2) { for (size_t i = 0; i < cnt; i++) f(i, 0); return; }
		{ std::lock_guard<std::mutex> lk(mx); fn = &f; n = cnt; next = 0; gen++; open = true; }
		cv.notify_all();
		run(&f, cnt, 0);
		std::unique_lock<std::mutex> lk(mx);
		open = false;
		done_cv.wait(lk, [&] { return active == 0; });
	}
	~WorkPool() { for (auto& t : th) if (t.joinable()) t.detach(); }
};
WorkPool g_pool;
size_t g_light_async_puffs = 0;   // puffs in the job last submitted (for the heavy-frame log)
double g_light_take_ms = 0, g_light_submit_ms = 0;
size_t g_light_rr = 0;   // round-robin start for the per-frame relighting budget
mfx::ImpactsRenderer g_ir;
// the targeting pod's picture (see pod_bind / pod_draw)
struct PodPass { uint64_t frame = ~0ull, rt = 0, ds = 0; uint32_t w = 0, h = 0, fmt = 0, smp = 0, scene_draws = 0; bool cam_ok = false, drawn = false; mfx::CamView cv; };
PodPass g_pod;
mfx::CamView g_pod_cv_last; uint64_t g_pod_cv_frame = 0; bool g_pod_cv_ok = false;   // the last pod camera (shots it sees get shapes)
mfx::Prims g_pod_all; bool g_pod_all_ok = false;   // the last main frame's shapes, for the pod
mfx::ImpactsRenderer g_ir_pod;
float g_last_gain = 1, g_last_ecur = 0, g_last_eref = 0, g_last_ggain = 1;   // the main draw's colour settings, for the pod
std::string g_pod_note = "none seen";
uint64_t g_pod_draws_total = 0;
bool pod_recent() { return g_pod_cv_ok && g_frame - g_pod_cv_frame < 120; }
mfx::Json g_icfg, g_icfg_classic;       // impacts.json (current look) and impacts_classic.json (for comparison)
mfx::Json g_mcfg;   // a missile motor's smoke trail: impacts.json with damage_smoke overlaid by missile_smoke.trail
bool g_icfg_ok = false, g_icfg_classic_ok = false;
FILETIME g_icfg_time{}, g_icfg_classic_time{};

std::vector<ActiveShot> g_shots;
// a burst's physics (every piece's whole flight, 1-6 ms) runs on a worker thread, so the frame a burst starts on does
// not stall (lead 2026-11-27: "it lags on explosions"); it joins g_shots a frame or two later, aged from its real start
struct PendingShot { std::future<mfx::Shot> f; double t0; bool classic; };
std::vector<PendingShot> g_pending;
int g_spawned_this_frame = 0;
void spawn_shot(const mfx::ShotIn& in, const mfx::Json& cfg, double t0, bool classic)
{
	g_spawned_this_frame++;
	mfx::Json c = cfg;   // the worker owns its copy: a live config reload cannot change it under it
	g_pending.push_back({std::async(std::launch::async, [in, c]() { return mfx::simulate(in, c); }), t0, classic});
}
// ---------------------------------------------------------------- aircraft: wakes and damage smoke
// (the project lead 2026-12-17) the hook's "MFXA1 ..." packets: every aircraft near the camera, every simulation frame.
// Their wakes move all our smoke (wake.hpp); damaged ones trail smoke (damage_trail.hpp), drawn as shots.
mfx::WakeField g_wake;
// the vortex pair's tracer map (~0.3 s to build): built once on its own thread. A core reload joins it (no thread may
// outlive this DLL's code); at process exit Windows has already ended it, so it is let go (as the lighting worker)
struct PairMapBuilder {
	std::thread th;
	std::atomic<bool> done{false};
	mfx::PairMap map;
	void start() { if (th.joinable() || done) return; th = std::thread([this] { map.build(); done = true; }); }
	const mfx::PairMap* get() { if (!done) return nullptr; if (th.joinable()) th.join(); return &map; }
	void stop() { if (th.joinable()) th.join(); }
	~PairMapBuilder() { if (th.joinable()) th.detach(); }
};
PairMapBuilder g_pairmap;
uint64_t g_air_packets = 0, g_trails_started = 0;
// when each aircraft was first reported damaged (model time): a kill long after that is not drawn (wreck.lethal_within_s)
std::unordered_map<uint64_t, double> g_first_hurt;
double g_wake_ms = 0;   // this frame's wake displacement (for the perf line)
void air_packet(const mfx::AirIn& a_in)
{
	if (!g_icfg_ok) return;
	g_air_packets++;
	mfx::AirIn a = a_in;
	if (g_wprof.ok(a.t)) a.wind = g_wprof.at(a.p.y);   // (the wind at its own height)
	const mfx::WakeCfg wc(g_icfg);
	if (wc.on) { g_pairmap.start(); g_wake.update(a, wc); }
	// prune here too: with no smoke alive the frame's drawing (which also prunes) never runs, and wakes would pile up
	static double last_prune = -1e9;
	if (std::fabs(a.t - last_prune) >= 1.0) { last_prune = a.t; g_wake.prune(a.t, wc); }
	if (a.damage > 0.01) {   // (damage -1: not known)
		auto it = g_first_hurt.find(a.id);
		if (it == g_first_hurt.end() || a.t < it->second - 1.0) g_first_hurt[a.id] = a.t;   // (or the mission restarted)
	}
	if (g_first_hurt.size() > 4096) g_first_hurt.clear();
	const mfx::CfgRef<mfx::DamageCfg> dc_ref(g_icfg); const mfx::DamageCfg& dc = *dc_ref;
	ActiveShot* tr = nullptr;
	for (auto& sh : g_shots) if (sh.trail && !sh.wreck && !sh.trail->missile && sh.trail->air_id == a.id && !sh.trail->ended) { tr = &sh; break; }
	if (tr && a.t < tr->trail->last_pkt_t - 1.0) { tr->trail->ended = true; tr = nullptr; }   // the mission restarted
	if (!dc.on || !dc.flying || dc.severity(a.damage) < 0) { if (tr) mfx::trail_feed(*tr->trail, a, dc); return; }   // (a damaged jet: nothing)
	if (!tr) {
		ActiveShot sh{};
		sh.t0 = a.t;
		sh.trail = std::make_shared<mfx::LiveTrail>();
		sh.trail->seed = a.id * 2654435761ull + uint64_t(a.t * 1000.0);
		sh.id = ++g_shot_ids;
		g_shots.push_back(std::move(sh));
		tr = &g_shots.back();
		g_trails_started++;
		logf("damage smoke: %s (id %llu) at damage %.2f%s", a.type.c_str(), (unsigned long long)a.id, a.damage, dc.burning(a.damage) ? ", burning" : "");
	}
	mfx::trail_feed(*tr->trail, a, dc);
	tr->sim.life_max = tr->trail->done_t(dc) - tr->t0;
}

// a flying missile (MFXM1): its motor's smoke, laid only while the motor burns, as strong and in the colour the game
// gives that motor (missile_smoke.hpp); after burnout what it laid drifts and fades
uint64_t g_missile_packets = 0;
void missile_packet(const mfx::MissileIn& m_in)
{
	if (!g_icfg_ok) return;
	mfx::MissileIn m = m_in;
	if (g_wprof.ok(m.t)) m.wind = g_wprof.at(m.p.y);   // (the wind at its own height, not the hook's once-a-second sample)
	g_missile_packets++;
	{   // a launch from the ground: its cloud (once per missile, from its first packet with the terrain round its launcher)
		static std::unordered_map<uint64_t, double> launched;   // missile id -> its launch time
		const mfx::CfgRef<mfx::LaunchCfg> lc_ref(g_icfg); const mfx::LaunchCfg& lc = *lc_ref;
		const double t_launch = m.t - m.flight;
		auto it = launched.find(m.id);
		const bool fresh = it == launched.end() || std::fabs(it->second - t_launch) > 1.0;   // (ids come back after a restart)
		// (only once it moves: a packet from before the missile has any speed has no direction - such launches were drawn
		// straight up, 90 deg, a ring round the launcher instead of a cloud thrown back along a low launch; the next packet
		// comes a frame or two later)
		// (from its motor's ignition, the project lead 2026-12-18: "make it so that our smoke effect only starts when the
		// motor ignites. the s-300 family kicks the missile out of the tube pneumatically so it's fully out of the tube when
		// the motor ignites": the game's data gives the first burn's start - an ejected missile's cloud starts there, from
		// where its nozzle was then, a fifth of a second after it so its acceleration can be measured)
		const double ign = !m.mo.known ? 0.0 : (m.mo.b1 > m.mo.b0 ? m.mo.b0 : (m.mo.s1 > m.mo.s0 ? m.mo.s0 : 0.0));
		static std::unordered_map<uint64_t, double> pre_sp;   // missile id -> its speed before ignition (the ejection)
		if (ign > 0 && m.flight >= 0 && m.flight < ign) { pre_sp[m.id] = mfx::len(m.v); if (pre_sp.size() > 4096) pre_sp.clear(); }
		const double f_need = ign > 0 ? ign + 0.2 : 0.0;
		if (lc.on && fresh && m.flight >= f_need && m.flight < ign + 2.0 && m.ground.known() && mfx::len(m.v) >= 5.0) {
			launched[m.id] = t_launch;
			if (launched.size() > 4096) launched.clear();
			const double sp = mfx::len(m.v);
			auto ps = pre_sp.find(m.id);
			const double v_i = ign > 0 && ps != pre_sp.end() ? std::min(ps->second, sp) : 0.0;   // its speed at ignition
			const double dt = m.flight - ign;   // since ignition (since launch with no delay)
			const mfx::V3 u = mfx::len(m.fwd) > 0.5 ? m.fwd : (sp > 1.0 ? m.v / sp : mfx::V3(0, 1, 0));   // (its body's axis when sent: the launcher's)
			mfx::LaunchCloud C;
			C.id = m.id; C.seed = m.id * 0x9E3779B97F4A7C15ull ^ uint64_t(std::llround(t_launch * 1000.0));
			C.t0 = t_launch + ign;
			C.acc = std::clamp((sp - v_i) / std::max(dt, 0.05), 20.0, 400.0);
			// the nozzle at ignition: back down the line from where it is now
			const double xb = m.mo.known ? m.mo.xback : 1.5;
			C.p0 = m.p - u * (v_i * dt + 0.5 * C.acc * dt * dt + xb);
			C.u = u; C.wind = m.wind; C.ground = m.ground;
			if (g_wprof.ok(m.t)) C.wind = g_wprof.at(C.gy(C.p0.x, C.p0.z) + 10.0);   // (the surface wind at the site)
			C.k = lc.size_k(m.mo.known ? m.mo.dia : 0.0);
			const double agl = C.p0.y - C.gy(C.p0.x, C.p0.z);
			if (agl < lc.near_m) {
				ActiveShot sh{};
				sh.t0 = C.t0;
				sh.launch = std::make_shared<mfx::LaunchCloud>(C);
				sh.id = ++g_shot_ids;
				sh.sim.life_max = C.end_t(lc.scaled(C.k)) - C.t0;
				g_shots.push_back(std::move(sh));
				logf("launch cloud: %s (id %llu) from %.1f m above the ground, launched %.0f deg up, %.0f m/s^2, size x%.2f (%.3f m across); motor lit %.2f s after launch at %.0f m/s",
				     m.name.c_str(), (unsigned long long)m.id, agl, std::asin(std::clamp(u.y, -1.0, 1.0)) * 57.2958, C.acc, C.k, m.mo.known ? m.mo.dia : 0.0, ign, v_i);
			}
		}
	}
	const mfx::CfgRef<mfx::MotorSmokeCfg> mc_ref(g_icfg); const mfx::MotorSmokeCfg& mc = *mc_ref;
	if (!mc.on) { launch_view_packet(m, nullptr); return; }
	const mfx::CfgRef<mfx::DamageCfg> dc_ref(g_mcfg); const mfx::DamageCfg& dc = *dc_ref;
	ActiveShot* tr = nullptr;
	// (a trail whose motor went dark is finished: smoke again - a later pulse, a contrail height crossed - starts a new
	// one, never a tube drawn across the dark stretch)
	for (auto& sh : g_shots) if (sh.trail && sh.trail->missile && sh.trail->air_id == m.id && !sh.wreck && !sh.trail->ended) { tr = &sh; break; }
	if (tr && m.t < tr->trail->last_pkt_t - 1.0) { tr->trail->ended = true; tr = nullptr; }   // the mission restarted
	const mfx::MotorSmoke ms = mfx::motor_smoke(m, mc);
	// its motor as a light while it burns, smoke or none (a smokeless missile never gets a trail of its own)
	if (ms.burning) g_motor_lights[m.id] = mfx::MotorLight{m.t, mfx::nozzle_of(m), m.v, m.id};

	if (!tr) {
		if (ms.op <= 0) { launch_view_packet(m, nullptr); return; }
		ActiveShot sh{};
		sh.t0 = m.t;
		sh.trail = std::make_shared<mfx::LiveTrail>();
		sh.trail->missile = true;
		sh.trail->seed = m.id * 2654435761ull + uint64_t(m.t * 1000.0);
		sh.id = ++g_shot_ids;
		g_shots.push_back(std::move(sh));
		tr = &g_shots.back();
		logf("motor smoke: %s (id %llu) %.1f s after launch: %s, opacity %.2f%s; %s", m.name.c_str(), (unsigned long long)m.id, m.flight, ms.why, ms.op,
		     m.mo.known ? "" : " (not in the game's data)", mfx::len(m.fwd) > 0.5 ? "along its body" : "along its flight path (no body axis sent)");
		fx_want(m.t - m.flight, FX_LAUNCH, m.name.c_str(), m.id);   // the game's own smoke for it is left out
	}
	if (ms.op > 0) fx_extend(m.id, m.t + 0.3);   // (and every piece of it the game starts while we lay ours)
	mfx::LiveTrail& T = *tr->trail;
	if (ms.op <= 0) logf("motor smoke: %s (id %llu) stops at %.1f s after launch (%s)", m.name.c_str(), (unsigned long long)m.id, m.flight, ms.why);
	launch_view_packet(m, &T, ms.op > 0);
	mfx::missile_feed(T, m, mc, dc);
	tr->sim.life_max = T.done_t(dc) - tr->t0;
}

// one launch site's clouds (launch_cloud.site; launch_cloud.hpp LaunchCfg): each cloud's share of its puffs this frame,
// from the newer clouds launched near it - worked out from their launch times alone (the same at any frame rate)
void launch_site_keep()
{
	const mfx::CfgRef<mfx::LaunchCfg> lc_ref(g_icfg); const mfx::LaunchCfg& lc = *lc_ref;
	std::vector<mfx::LaunchCloud*> L;
	for (auto& s : g_shots) if (s.launch) L.push_back(s.launch.get());
	std::vector<double> newer;
	for (auto* A : L) {
		A->keep = 1.0;
		if (!lc.site_on || L.size() <= size_t(lc.site_full)) continue;
		newer.clear();
		for (auto* B : L) if (B != A && B->t0 > A->t0 && mfx::len(mfx::V3(B->p0.x - A->p0.x, 0, B->p0.z - A->p0.z)) <= lc.site_m) newer.push_back(B->t0);
		if (newer.size() < size_t(lc.site_full)) continue;
		std::sort(newer.begin(), newer.end());
		double f = 1.0;
		for (size_t j = size_t(lc.site_full) - 1; j < newer.size(); j++)
			f *= 1.0 - (1.0 - lc.site_keep) * mfx::smooth01(newer[j], newer[j] + lc.site_fade_s, g_cam.t);
		A->keep = f;
	}
}

uint64_t g_kills = 0;
void kill_packet(const mfx::KillIn& k)
{
	if (!g_icfg_ok) return;
	const mfx::CfgRef<mfx::WreckCfg> kc_ref(g_icfg); const mfx::WreckCfg& kc = *kc_ref;
	if (!kc.on) return;
	int wrecks = 0;
	for (auto& sh : g_shots) {
		if (!sh.wreck) continue;
		if (sh.wreck->id == k.a.id && std::fabs(sh.wreck->t_kill - k.a.t) < 30.0) return;   // the hook sends each kill a few times
		if (sh.body == 0 && sh.wreck->falling() && sh.wreck->burns) wrecks++;   // (a wreck with no fuel draws nothing: no slot)
	}
	{   // damaged long before it died (lost control, fell out of the sky later): none of our wreck effects
		auto it = g_first_hurt.find(k.a.id);
		if (it != g_first_hurt.end() && mfx::late_kill(it->second, k.a.t, kc)) {
			static uint64_t said = 0;
			if (said != k.a.id) { said = k.a.id; logf("kill: %s (id %llu) not drawn: first damaged %.1f s before it died", k.a.type.c_str(), (unsigned long long)k.a.id, k.a.t - it->second); }
			return;
		}
	}
	if (wrecks >= kc.max_wrecks) {
		static uint64_t said = 0;
		if (said != k.a.id) { said = k.a.id; logf("kill: %s (id %llu) not drawn: %d wrecks already burning", k.a.type.c_str(), (unsigned long long)k.a.id, wrecks); }
		return;
	}
	const mfx::CfgRef<mfx::DamageCfg> dc_ref(g_icfg); const mfx::DamageCfg& dc = *dc_ref;
	// already trailing smoke: that trail carries on from the wreck
	ActiveShot* own = nullptr;
	for (auto& sh : g_shots) if (sh.trail && !sh.wreck && sh.trail->air_id == k.a.id && !sh.trail->ended) { own = &sh; break; }
	auto W = std::make_shared<mfx::Wreck>(mfx::make_wreck(k, kc, dc, own ? own->trail : nullptr));
	mfx::start_trails(*W, kc, dc);
	// its smoke's cached colours belong to the old puffs: the fireball takes slots 0..62, the trail moves to 64 on
	if (own) { own->wreck = W; own->body = 0; own->slot_col.clear(); own->slot_ok.clear(); own->lit_frame = 0; }
	for (uint32_t i = own ? 1 : 0; i < W->bodies.size(); i++) {
		ActiveShot sh{};
		sh.t0 = k.a.t;
		sh.trail = W->bodies[i].trail;
		sh.wreck = W; sh.body = i;
		sh.id = ++g_shot_ids;
		sh.sim.life_max = 1e9;   // set each frame from the wreck
		g_shots.push_back(std::move(sh));
	}
	g_kills++;
	if (W->burns) fx_want(k.a.t, FX_KILL, k.a.type.c_str());   // the game's own burning-wreck effects for it are left out
	char fu[96];
	if (k.fuel_kg < 0) std::snprintf(fu, sizeof fu, "fuel not known, burns as full");
	else std::snprintf(fu, sizeof fu, "fuel %.0f of %.0f kg (%.0f%%)%s", k.fuel_kg, k.fuel_max, W->fuel * 100.0, W->burns ? "" : " - too little to burn: no fireball, no fire");
	logf("kill: %s (id %llu) at %.0f m, %.0f m/s: %s, a wreck in %u piece(s)%s; ground along its track %s",
	     k.a.type.c_str(), (unsigned long long)k.a.id, k.a.p.y, mfx::len(k.a.v), fu, unsigned(W->bodies.size()), own ? ", its smoke trail carried on" : "",
	     k.ground.empty() ? "unknown (flat under it)" : "known");
}

void wreck_packet(const mfx::WreckTrack& w)
{
	for (auto& sh : g_shots)
		if (sh.wreck && sh.body == 0 && sh.wreck->id == w.id && w.t >= sh.wreck->t_kill - 1.0 && w.t - sh.wreck->t_kill < 600.0) {
			if (sh.wreck->bodies[0].meas_t < 0) logf("kill: following DCS's wreck of %s (id %llu)%s", sh.wreck->type.c_str(), (unsigned long long)w.id,
			                                          w.lies ? ", and how it lies" : " (DCS gives no orientation: the fire sits on our own tumbling airframe)");
			if (!w.air && sh.wreck->bodies[0].meas_air) logf("kill: DCS's wreck of %s is down, %.1f s after the kill", sh.wreck->type.c_str(), w.t - sh.wreck->t_kill);
			{   // how far our wreck is from the game's when a report comes in (the first, then every 0.5 s for 3 s): a gap
				// here is pulled shut, and everything riding the wreck moves with it
				const mfx::WreckBody& b0 = sh.wreck->bodies[0];
				const double since = w.t - sh.wreck->t_kill;
				static uint64_t said_id = 0; static double said_t = -1;
				if (b0.meas_t < 0 || (since < 3.0 && (said_id != w.id || w.t - said_t >= 0.5))) {
					said_id = w.id; said_t = w.t;
					const mfx::V3 ours = b0.p + b0.v * (w.t - sh.wreck->t_sim);
					logf("kill: %s's wreck %.1f s after the kill: ours %.0f m from the game's (%s report)", sh.wreck->type.c_str(), since, mfx::len(ours - w.p), b0.meas_t < 0 ? "first" : "later");
				}
			}
			mfx::track(*sh.wreck, w);
			return;
		}
}

// the runaway motor laid by our missile smoke (the project lead 2026-12-18: "i want the sa-2 runaway motor to match our
// custom smoke"; runaway_smoke "missile", live; "classic" = the burst's own trail of tubes as before): a burst whose
// physics has a runaway motor gets a live missile trail of its own (a shot of its own, so it lives on after the burst),
// fed every frame from the motor's path as if it were a missile the game reports - the same smoke, bulges, growth,
// wind, clouds and motor light as every missile's. Its smoke: the missile's own trail's, where one was seen near the
// burst; else missile_smoke's for a motor not in the game's data
const mfx::Piece* runaway_piece(const mfx::Shot& S) { for (auto& pc : S.pieces) if (pc.kind == mfx::Piece::Motor) return &pc; return nullptr; }
void runaway_start(ActiveShot& sh)
{
	const mfx::Piece* pc = runaway_piece(sh.sim);
	const mfx::Json& rs = g_icfg["runaway_smoke"];
	if (!pc || pc->t.size() < 2 || sh.classic || (rs.type == mfx::Json::Str && rs.str == "classic")) return;
	auto T = std::make_shared<mfx::LiveTrail>();
	T->missile = true;
	T->seed = sh.id * 2654435761ull ^ 0x5A2ull;
	// its smoke: the missile's own trail (its head within 300 m of the burst in the last second), else the unknown motor's
	for (auto& o : g_shots)
		if (o.trail && o.trail->missile && o.trail->op_now > 0 && std::fabs(o.trail->head_t - sh.t0) < 1.0 && mfx::len(o.trail->head_p - sh.sim.p0) < 300.0) {
			T->op_now = o.trail->op_now; T->alb_now = o.trail->alb_now; T->size = o.trail->size; T->sized = true;
			break;
		}
	sh.runaway = T;
	sh.sim.runaway_live = true;
	logf("runaway motor: %s laid by our missile smoke for %.1f s%s", sh.sim.in.weapon.c_str(), pc->burn, T->sized ? " (the missile's own smoke)" : "");
	ActiveShot r{};
	r.t0 = sh.t0;
	r.trail = T;
	r.id = ++g_shot_ids;
	g_shots.push_back(std::move(r));   // (sh may move with this: nothing of it is used after)
}
// every frame: each runaway motor's path into its trail, while it burns
void runaway_feed()
{
	const mfx::CfgRef<mfx::MotorSmokeCfg> mc_ref(g_icfg); const mfx::MotorSmokeCfg& mc = *mc_ref;
	const mfx::CfgRef<mfx::DamageCfg> dc_ref(g_mcfg); const mfx::DamageCfg& dc = *dc_ref;
	for (auto& sh : g_shots) {
		if (!sh.runaway || sh.runaway_done) continue;
		const mfx::Piece* pc = runaway_piece(sh.sim);
		if (!pc) { sh.runaway_done = true; continue; }
		mfx::LiveTrail& T = *sh.runaway;
		const double age = g_cam.t - sh.t0;
		if (age < 0) continue;
		const bool burning = age < pc->burn;
		mfx::MissileIn m;
		m.id = sh.id ^ 0xF00D000000000000ull; m.t = g_cam.t; m.name = sh.sim.in.weapon;
		const double ta = std::min(age, pc->burn);
		m.p = pc->at(ta);
		m.v = (pc->at(ta) - pc->at(std::max(ta - 0.05, 0.0))) * (1.0 / 0.05);
		{   // its body's axis: against the flame (the motor's own nozzle direction at that point of its path)
			size_t ia = size_t(std::upper_bound(pc->t.begin(), pc->t.end(), float(ta)) - pc->t.begin());
			if (!pc->ax.empty()) m.fwd = mfx::norm(pc->ax[std::min(ia > 0 ? ia - 1 : 0, pc->ax.size() - 1)] * -1.0);
		}
		m.wind = g_wprof.ok(m.t) ? g_wprof.at(m.p.y) : sh.sim.in.wind;
		m.flight = age;
		m.mo.known = true;
		m.mo.b0 = m.mo.b1 = 0; m.mo.ob = 0;
		m.mo.s0 = 0; m.mo.s1 = pc->burn;
		m.mo.os = T.op_now > 0 ? T.op_now / std::max(mc.density_x, 1e-3) : mc.unknown_op;
		m.mo.col = T.alb_now.x >= 0 && T.op_now > 0 ? T.alb_now * (1.0 / std::max(mc.albedo_x, 1e-3)) : pc->alb;
		m.mo.cold = false;
		m.mo.xback = 0.5; m.mo.dia = T.sized ? 0.0 : 0.5;
		mfx::missile_feed(T, m, mc, dc);
		if (!burning) sh.runaway_done = true;   // (the last packet: burnt out - the trail ends 2 s on and fades)
		for (auto& o : g_shots) if (o.trail == sh.runaway && !o.runaway) { o.sim.life_max = T.done_t(dc) - o.t0; break; }
	}
}

void harvest_shots()   // finished workers -> live shots (called every frame, under the lock)
{
	for (size_t i = 0; i < g_pending.size();) {
		if (g_pending[i].f.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
			g_shots.push_back({g_pending[i].f.get(), g_pending[i].t0, {}, 0, g_pending[i].classic});
			g_shots.back().id = ++g_shot_ids;
			runaway_start(g_shots.back());
			g_pending.erase(g_pending.begin() + std::ptrdiff_t(i));
		} else {
			i++;
		}
	}
}
std::string shot_label(const mfx::Json& cfg, const std::string& weapon)
{
	std::string key;
	const mfx::Json* m = nullptr;
	if (!mfx::missile_entry(cfg, weapon, key, m)) return "unknown missile";
	return key + ", " + ((*m)["type"].type == mfx::Json::Str ? (*m)["type"].str : std::string("blast_frag"));
}
uint64_t g_shot_seed = 0;
bool g_imp_off = false, g_imp_debug = false;
double g_imp_ms = 0;
double g_diag_imp_sum = 0;   // our drawing time summed over the diagnostics window (frames that drew)
double g_imp_stage[5] = {};   // of g_imp_ms: shapes, lighting, tiles, shader check, upload + draw
double g_win_frame_ms = 0, g_win_cpu_ms = 0;   // worst frame interval / our worst CPU time since the last perf line
// DCS's memory (private bytes, GB): logged so a leak - ours or anyone's - shows as a climb over a session
// (lead 2026-11-27: growing lag spikes, then DCS died)
double process_private_gb()
{
	PROCESS_MEMORY_COUNTERS_EX pm{};
	pm.cb = sizeof pm;
	if (!K32GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&pm), sizeof pm)) return -1;
	return double(pm.PrivateUsage) / (1024.0 * 1024.0 * 1024.0);
}
size_t g_imp_tubes = 0, g_imp_blobs = 0, g_imp_entries = 0, g_imp_max_tile = 0, g_imp_busy = 0, g_imp_culled = 0;
double g_imp_vfov = 0;
size_t g_imp_offscreen = 0;
std::string g_imp_last = "none";
const int IMPACT_TILE = 32;

void impacts_load_one(const wchar_t* name, mfx::Json& dst, bool& ok, FILETIME& ft)
{
	const std::wstring p = g_base + name;
	WIN32_FILE_ATTRIBUTE_DATA fa;
	if (!GetFileAttributesExW(p.c_str(), GetFileExInfoStandard, &fa)) return;
	if (std::memcmp(&fa.ftLastWriteTime, &ft, sizeof ft) == 0) return;
	ft = fa.ftLastWriteTime;
	std::string txt;
	if (FILE* f = _wfopen(p.c_str(), L"rb")) {
		char buf[4096];
		size_t n;
		while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) txt.append(buf, n);
		std::fclose(f);
	}
	mfx::Json j;
	if (mfx::JsonParser::parse(txt, j) && j["warhead_types"].type == mfx::Json::Obj) {
		dst = std::move(j);
		ok = true;
		logf("impacts: %ls loaded (%u missiles, %u warhead types)", name, unsigned(dst["missiles"].obj.size()), unsigned(dst["warhead_types"].obj.size()));
	} else {
		logf("impacts: %ls did not parse - keeping the previous config", name);
	}
}

// the live sun goes into the settings every reload check (~2/s): everything that lights smoke builds its Light from
// them (the frame thread, the lighting worker's copies, a new burst's copy). Without a live sun (no packets for 10 s, a
// multiplayer client without the data): the configured fixed sun
double g_exposure_slow = 0;   // DCS's exposure settled over a few seconds (expo_read_ready)
void apply_live_sun(mfx::Json& cfg)
{
	cfg.changed();
	if (cfg.type != mfx::Json::Obj) return;
	mfx::Json& L = cfg.obj["light"];
	if (L.type != mfx::Json::Obj) return;
	if (!g_sun.ok || GetTickCount64() - g_sun.tick > 10000 || (L.obj.count("use_live_sun") && !L.obj["use_live_sun"].b)) { L.obj.erase("live_sun"); return; }
	mfx::Json ls;
	ls.type = mfx::Json::Obj;
	auto num = [](double x) { mfx::Json n; n.type = mfx::Json::Num; n.num = x; return n; };
	ls.obj["elevation"] = num(g_sun.el);
	ls.obj["azimuth"] = num(g_sun.az);
	if (g_exposure_slow > 0) ls.obj["exposure"] = num(g_exposure_slow);   // (Light::shade: smoke in a cloud's shadow as the game exposes it)
	if (g_sky.ok && GetTickCount64() - g_sky.tick < 5000) {
		// into our units: a white surface under our sky term gives sky x 0.9 x hdr_gain in DCS's HDR scene; make that
		// sky_from_dcs_gain x DCS's measured sky
		const double k = L["sky_from_dcs_gain"].d(1.0) / (0.9 * std::max(cfg["hdr_gain"].d(1.0), 1e-3));
		mfx::Json a; a.type = mfx::Json::Arr;
		a.arr = {num(g_sky.r * k), num(g_sky.g * k), num(g_sky.b * k)};
		ls.obj["sky"] = a;
	}
	L.obj["live_sun"] = ls;
}
// the settings read out once for every frame till the next time through here (mini_json.hpp CfgRef)
void compile_configs()
{
	for (mfx::Json* j : {&g_icfg, &g_icfg_classic, &g_mcfg})
		if (j->type == mfx::Json::Obj) mfx::compile_cfg<mfx::Light, mfx::FrameCfg, mfx::DamageCfg, mfx::TrailLook, mfx::WreckCfg, mfx::LaunchCfg, mfx::MotorSmokeCfg>(*j);
}
void impacts_load_config_now();
void impacts_load_config() { impacts_load_config_now(); compile_configs(); }
void impacts_load_config_now()
{
	impacts_load_one(L"impacts.json", g_icfg, g_icfg_ok, g_icfg_time);
	impacts_load_one(L"impacts_classic.json", g_icfg_classic, g_icfg_classic_ok, g_icfg_classic_time);
	apply_live_sun(g_icfg);
	apply_live_sun(g_icfg_classic);
	// (rebuilt only when impacts.json changed; the live sun goes in every time, as into g_icfg)
	static FILETIME built{};
	if (built.dwLowDateTime == g_icfg_time.dwLowDateTime && built.dwHighDateTime == g_icfg_time.dwHighDateTime && g_mcfg.type == mfx::Json::Obj) { apply_live_sun(g_mcfg); return; }
	built = g_icfg_time;
	fx_load_classes();
	g_mcfg = g_icfg;
	const mfx::Json& tr = g_icfg["missile_smoke"]["trail"];
	if (tr.type == mfx::Json::Obj) {
		mfx::Json& ds = g_mcfg.obj["damage_smoke"];
		ds.type = mfx::Json::Obj;
		for (auto& [k, v] : tr.obj) ds.obj[k] = v;
	}
	// its own light: missile_smoke.light over the shared light (white motor smoke lit whiter than the bursts' grey smoke)
	const mfx::Json& ml = g_icfg["missile_smoke"]["light"];
	if (ml.type == mfx::Json::Obj) {
		mfx::Json& l = g_mcfg.obj["light"];
		if (l.type != mfx::Json::Obj) l.type = mfx::Json::Obj;
		for (auto& [k, v] : ml.obj) l.obj[k] = v;
	}
	apply_live_sun(g_mcfg);
}

// this frame's camera: DCS's own rotation (128 bytes before the main projection, rows right/up/forward) and projection,
// the Lua camera's world position (in step with the frame: docs/CAMERA.md section 0)
bool frame_camera(mfx::CamView& cv, const MainSnap& mp)
{
	if (!mp.ok || !g_cam_ok || mp.off < 128 || mp.bytes.size() < mp.off + 64) return false;
	const float* P = reinterpret_cast<const float*>(mp.bytes.data() + mp.off);
	const float* R = reinterpret_cast<const float*>(mp.bytes.data() + mp.off - 128);
	cv.right = mfx::V3(R[0], R[1], R[2]);
	cv.up = mfx::V3(R[4], R[5], R[6]);
	cv.fwd = mfx::V3(R[8], R[9], R[10]);
	if (std::fabs(mfx::len(cv.fwd) - 1) > 0.02 || std::fabs(mfx::len(cv.up) - 1) > 0.02 || std::fabs(mfx::len(cv.right) - 1) > 0.02) return false;
	cv.tan_v = 1.0 / P[5];
	cv.tan_h = 1.0 / P[0];
	cv.near_m = std::fabs(std::fabs(P[14]) - 1) < 1e-3 ? std::fabs(P[11]) : std::fabs(P[14]);
	cv.jx = cv.jy = 0;
	if (std::fabs(std::fabs(P[14]) - 1) < 1e-3 && (g_icfg["upscaler_jitter"].type == mfx::Json::Null || g_icfg["upscaler_jitter"].b)) {
		cv.jx = P[2] / P[14];   // an upscaler's sub-pixel shift of the picture this frame (0 without one)
		cv.jy = P[6] / P[14];
	}
	cv.pos = mfx::V3(g_cam.pos[0], g_cam.pos[1], g_cam.pos[2]);
	cv.W = int(g_bb_w);
	cv.H = int(g_bb_h);
	return cv.W > 0 && cv.H > 0;
}

// test detonation in front of the camera: "WEAPON KG SPEED RANGE" (defaults: an AIM-54, 723 m/s, 450 m ahead)
// spec: "[classic] WEAPON KG SPEED RANGE" (classic = impacts_classic.json, the look before 2026-11-24 'less sooty')
void impacts_trigger(const char* spec, bool classic = false)
{
	if (spec && std::strncmp(spec, "classic", 7) == 0) { classic = true; spec += 7; while (*spec == ' ') spec++; }
	const bool cfg_ok = classic ? g_icfg_classic_ok : g_icfg_ok;
	const mfx::Json& cfg = classic ? g_icfg_classic : g_icfg;
	if (!cfg_ok || !g_cam_ok) { logf("impacts: test detonation ignored (config %d, Lua camera %d)", int(cfg_ok), int(g_cam_ok)); return; }
	char weapon[64] = "AIM_54A_Mk47";
	double kg = 60.8, speed = 723.0, range = 450.0;
	if (spec && *spec) std::sscanf(spec, "%63s %lf %lf %lf", weapon, &kg, &speed, &range);
	mfx::V3 pos(g_cam.pos[0], g_cam.pos[1], g_cam.pos[2]), fwd(g_cam.fwd[0], g_cam.fwd[1], g_cam.fwd[2]), right(g_cam.right[0], 0, g_cam.right[2]);
	right = mfx::norm(right);
	const double el = -10.0 * 0.017453292519943295;
	mfx::ShotIn in;
	in.pos = pos + fwd * range;
	in.vel = right * (speed * std::cos(el)) + mfx::V3(0, speed * std::sin(el), 0);
	in.kg = kg;
	in.weapon = weapon;
	// the ground: the hook's terrain height under the camera, taken as flat round the burst (a test burst near the
	// ground shows pieces striking it); "noground" = none. Better: the hook's terrain grid ahead of the camera, when a
	// fresh one has come (lead 2026-12-02: on hills a flat plane under the camera did not work). Water, with only the
	// height under the camera: at sea level, as the hook decides it when the terrain cannot say
	if (!(spec && std::strstr(spec, "noground"))) {
		if (g_test_ground.known() && GetTickCount64() - g_test_ground_tick < 3000) {
			in.ground = g_test_ground;
		} else if (g_cam.has_ground) {
			in.ground.n = 1; in.ground.h = {g_cam.ground}; in.ground.cx = in.pos.x; in.ground.cz = in.pos.z;
			in.ground.water = g_cam.ground <= 0.5;
		}
	}
	// optional words after the numbers: "flight=S" seconds since launch (a test burst otherwise has none: no runaway
	// motor), "runaway" = the runaway motor always when it can happen, "norunaway" = never
	if (spec) {
		if (const char* f = std::strstr(spec, "flight=")) in.flight_s = std::atof(f + 7);
		if (std::strstr(spec, "norunaway")) in.runaway = 0;
		else if (std::strstr(spec, "runaway")) in.runaway = 1;
	}
	LARGE_INTEGER q;
	QueryPerformanceCounter(&q);
	in.seed = uint64_t(q.QuadPart) ^ (++g_shot_seed * 0x9E3779B97F4A7C15ull);
	spawn_shot(in, cfg, g_cam.t, classic);
	char b[260];
	std::snprintf(b, sizeof b, "%s%s %.1f kg, %.0f m/s, %.0f m ahead, %.1f s since launch%s (%s)", classic ? "CLASSIC " : "", weapon, kg, speed, range,
	              in.flight_s, in.runaway == 1 ? ", runaway motor forced" : "", shot_label(cfg, weapon).c_str());
	g_imp_last = b;
	logf("impacts: test detonation %s", b);
}

// ---------------------------------------------------------------- real detonations from the Lua hook (no DCS restart)
// mfx_logic.lua (reloaded live by the hook) appends one line per missile air burst to mfx_events.txt beside itself:
//   "seq model_t x y z vx vy vz kg a2a weapon"   (DCS world metres, y up; model_t = DCS.getModelTime())
// The core reads new complete lines every frame and starts a shot aged from model_t, so a late read only skips the
// first frame or two, never shifts the shot. Lua routes a burst here only while mfx_core_alive.txt is fresh (rewritten
// every ~1 s of wall-clock time while the renderer can draw; deleted at unload); a disabled/unloaded/broken core goes
// stale and the hook sends nothing (DCS's own explosions). The hook's MFX.enabled = false switches it off by hand (live).
std::wstring g_lua_dir;           // Saved Games\DCS.openbeta\Scripts\MissileFX\ (where mfx_logic.lua lives)
uint64_t g_ev_off = 0;
bool g_ev_init = false, g_ir_ready = false;
size_t g_ev_count = 0;
// DCS's Saved Games folder is wherever Windows keeps the user's Saved Games (a player may have moved it to another
// drive in the folder's Properties > Location; %USERPROFILE%\Saved Games is then empty), with DCS's own sub-folder name:
// the -w <name> start-up switch if given, else DCS / DCS.openbeta.
std::vector<std::wstring> saved_games_roots()
{
	std::vector<std::wstring> roots;
	PWSTR kf = nullptr;
	if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_SavedGames, 0, nullptr, &kf)) && kf && *kf) roots.push_back(kf);
	CoTaskMemFree(kf);
	wchar_t up[MAX_PATH];
	const DWORD n = GetEnvironmentVariableW(L"USERPROFILE", up, MAX_PATH);
	if (n && n < MAX_PATH) {
		std::wstring d = std::wstring(up) + L"\\Saved Games";
		if (roots.empty() || _wcsicmp(roots[0].c_str(), d.c_str())) roots.push_back(d);
	}
	return roots;
}
std::vector<std::wstring> dcs_writedir_names()
{
	std::vector<std::wstring> names;
	int argc = 0;
	if (LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc)) {   // we run inside DCS.exe: its own command line
		for (int i = 1; i + 1 < argc; i++)
			if (!_wcsicmp(argv[i], L"-w") || !_wcsicmp(argv[i], L"--w")) names.push_back(argv[i + 1]);
		LocalFree(argv);
	}
	names.push_back(L"DCS.openbeta");
	names.push_back(L"DCS");
	return names;
}
bool lua_dir_find()
{
	if (!g_lua_dir.empty()) return true;
	static int tries = 0;
	if (tries++ % 50) return false;   // ~every 50 calls while not found
	std::wstring looked;
	for (const std::wstring& root : saved_games_roots())
		for (const std::wstring& v : dcs_writedir_names()) {
			std::wstring d = root + L"\\" + v + L"\\Scripts\\MissileFX\\";
			if (GetFileAttributesW((d + L"mfx_logic.lua").c_str()) != INVALID_FILE_ATTRIBUTES) {
				g_lua_dir = d;
				logf("impacts: Lua hook folder %ls (events in, heartbeat out)", d.c_str());
				return true;
			}
			looked += (looked.empty() ? L"" : L", ") + d;
		}
	if (tries == 1) logf("impacts: no mfx_logic.lua yet in %ls - no real detonations until the hook is installed", looked.c_str());
	return false;
}

// ---------------------------------------------------------------- the game's own burst, for bursts we draw
// When we draw a missile's air burst, the game's own fireball and smoke puff for that same burst are left out, so the
// two do not stack; the missile's smoke trail and every other explosion are drawn as usual. A game burst effect that
// starts within hide_game_burst_window_s of a burst the hook sent us is taken to be that burst, and is left out until
// it ends. No burst from the hook (renderer off, hook off, a multiplayer server without object export) = nothing is
// left out.
// Config: hide_game_burst (true/false, live), hide_game_burst_window_s.
struct GameFx { uint64_t last_frame = 0; double born_t = 0; bool claimed = false; bool matched = false; };
std::mutex g_gfx_mx;
std::unordered_map<uint64_t, GameFx> g_gfx;     // particle data -> its effect's state
std::unordered_map<uint64_t, bool> g_gfx_vs;    // vertex shader -> draws game burst effects? (checked once each)
// our bursts not yet matched to an effect: model time; cand = a POSSIBLE burst (a missile the hook saw leave slow and
// high, or very low: it may have blown itself up), drawn only when a game burst effect starts with it
struct GfxWant { double t; bool cand = false; mfx::ShotIn in; };
std::vector<GfxWant> g_gfx_wanted;
std::vector<std::pair<mfx::ShotIn, double>> g_gfx_spawn;   // possible bursts confirmed by an effect: drawn at the next event poll
uint32_t g_gfx_hidden = 0, g_gfx_unmatched = 0;
bool gfx_on() { return g_icfg_ok && (g_icfg["hide_game_burst"].type == mfx::Json::Null || g_icfg["hide_game_burst"].b); }
double gfx_window() { const double w = g_icfg["hide_game_burst_window_s"].d(0.35); return w > 0 ? w : 0.35; }
// pair our bursts with effects that started near the same model time (closest first); g_gfx_mx held
void gfx_match()
{
	const double win = gfx_window();
	for (size_t i = 0; i < g_gfx_wanted.size();) {
		const GfxWant& w = g_gfx_wanted[i];
		GameFx* best = nullptr;
		for (auto& [k, e] : g_gfx)
			if (!e.matched && e.last_frame + 2 >= g_frame && std::fabs(e.born_t - w.t) <= win && (!best || std::fabs(e.born_t - w.t) < std::fabs(best->born_t - w.t))) best = &e;
		if (best) {
			best->matched = best->claimed = true;
			g_gfx_hidden++;
			logf("game burst: left out the game's effect for our burst at %.2f s (effect started %+.0f ms from it)%s", w.t, (best->born_t - w.t) * 1000.0,
			     w.cand ? " - a missile that blew itself up, drawn at its own speed" : "");
			if (w.cand) g_gfx_spawn.push_back({w.in, w.t});
			g_gfx_wanted.erase(g_gfx_wanted.begin() + i);
		} else if (g_cam.t - w.t > win) {
			if (w.cand) logf("game burst: %s left at %.2f s with no game burst there - nothing drawn", w.in.weapon.c_str(), w.t);
			else { g_gfx_unmatched++; logf("game burst: no game effect started near our burst at %.2f s - nothing left out", w.t); }
			g_gfx_wanted.erase(g_gfx_wanted.begin() + i);
		} else i++;
	}
}
void gfx_want(double t, bool cand, const mfx::ShotIn& in)
{
	if (!gfx_on()) return;
	std::lock_guard<std::mutex> lk(g_gfx_mx);
	GfxWant w; w.t = t; w.cand = cand; if (cand) w.in = in;
	g_gfx_wanted.push_back(w);
	gfx_match();
}
// possible bursts confirmed since the last poll: drawn now (outside the draw hook)
void gfx_drain()
{
	std::vector<std::pair<mfx::ShotIn, double>> q;
	{ std::lock_guard<std::mutex> lk(g_gfx_mx); q.swap(g_gfx_spawn); }
	for (auto& [in, t] : q) {
		spawn_shot(in, g_icfg, t, false);
		g_ev_count++;
		logf("impacts: DCS %s %.1f kg, %.0f m/s (%s), it blew itself up", in.weapon.c_str(), in.kg, mfx::len(in.vel), shot_label(g_icfg, in.weapon).c_str());
	}
}
bool gfx_is_burst_shader(ID3D11DeviceContext* ctx)
{
	ID3D11GeometryShader* gs = nullptr; ctx->GSGetShader(&gs, nullptr, nullptr);
	if (!gs) return false;
	gs->Release();
	bool ok = false;
	ID3D11ShaderResourceView* sv = nullptr; ctx->VSGetShaderResources(0, 1, &sv);
	if (sv) {
		ID3D11Resource* r = nullptr; sv->GetResource(&r);
		D3D11_RESOURCE_DIMENSION dm = D3D11_RESOURCE_DIMENSION_UNKNOWN;
		if (r) r->GetType(&dm);
		if (dm == D3D11_RESOURCE_DIMENSION_BUFFER) {
			D3D11_BUFFER_DESC d; static_cast<ID3D11Buffer*>(r)->GetDesc(&d);
			ok = (d.MiscFlags & D3D11_RESOURCE_MISC_BUFFER_STRUCTURED) && d.StructureByteStride == 84 && (d.BindFlags & D3D11_BIND_UNORDERED_ACCESS);
		}
		if (r) r->Release();
		sv->Release();
	}
	if (ok) {
		ID3D11BlendState* bs = nullptr; float bf[4]; UINT sm;
		ctx->OMGetBlendState(&bs, bf, &sm);
		ok = false;
		if (bs) { D3D11_BLEND_DESC d; bs->GetDesc(&d); bs->Release();
			ok = d.RenderTarget[0].BlendEnable && d.RenderTarget[0].SrcBlend == D3D11_BLEND_ONE && d.RenderTarget[0].DestBlend == D3D11_BLEND_SRC_ALPHA; }
	}
	return ok;
}
// before a non-indexed draw: true = leave it out (a game burst effect matched to one of our bursts)
bool gfx_skip(command_list* cmd)
{
	if (!cmd || !g_last_queue || cmd != g_last_queue->get_immediate_command_list() || !gfx_on()) return false;
	auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native());
	D3D11_PRIMITIVE_TOPOLOGY tp; ctx->IAGetPrimitiveTopology(&tp);
	if (tp != D3D11_PRIMITIVE_TOPOLOGY_POINTLIST) return false;
	ID3D11VertexShader* vs = nullptr; ctx->VSGetShader(&vs, nullptr, nullptr);
	if (!vs) return false;
	const uint64_t vk = reinterpret_cast<uint64_t>(vs);
	vs->Release();
	std::lock_guard<std::mutex> lk(g_gfx_mx);
	auto it = g_gfx_vs.find(vk);
	if (it == g_gfx_vs.end()) {
		const bool b = gfx_is_burst_shader(ctx);
		it = g_gfx_vs.emplace(vk, b).first;
		if (b) logf("game burst: recognised the game's burst effect");
	}
	if (!it->second) return false;
	ID3D11ShaderResourceView* sv = nullptr; ctx->VSGetShaderResources(0, 1, &sv);
	if (!sv) return false;
	ID3D11Resource* r = nullptr; sv->GetResource(&r); sv->Release();
	const uint64_t key = reinterpret_cast<uint64_t>(r);
	if (r) r->Release();
	GameFx& e = g_gfx[key];
	if (e.last_frame == 0 || e.last_frame + 10 < g_frame) { e = GameFx{}; e.born_t = g_cam.t; }   // a new effect (or the data reused for one)
	e.last_frame = g_frame;
	if (!g_gfx_wanted.empty()) gfx_match();
	if (g_gfx.size() > 256) for (auto i = g_gfx.begin(); i != g_gfx.end();) i = i->second.last_frame + 600 < g_frame ? g_gfx.erase(i) : std::next(i);
	return e.claimed;
}

// ---------------------------------------------------------------- the game's own effects we stand in for
// The same way as the burst above, for the game's other effects: when we draw a burning wreck, or a missile's motor
// smoke, the game's own effect for that same wreck or missile is left out. Each effect is told by how it is drawn (a
// point list a geometry shader expands, its first texture's size / format / mip count, its blending, the stride of the
// particle buffer it reads - never by a shader's address, which changes every run); each instance by the particle buffer
// it reads. An instance that starts within its class's window_s of one of our kills (wrecks that burn) or launches
// (missiles whose smoke we draw) is left out until it ends. Effects the game streams through a shared buffer cannot be
// told apart one by one and are never left out. No kill or launch from us = nothing left out.
// Config: hide_game_fx {enabled, classes: [{name, event kill|launch, tex [w, h, format, mips], blend [src, dst],
// stride, window_s}]}, live.
struct FxClass { std::string name; int event = FX_KILL; int topo = 1; uint32_t count = 0; uint32_t tw = 0, th = 0, tf = 0, tm = 0; int bs = 0, bd = 0; uint32_t stride = 0; double win = 0.5; bool all = false; };
std::vector<FxClass> g_fxc;          // (under g_gfx_mx)
bool g_fxc_on = false;
struct FxInst { uint64_t last_frame = 0; double born_t = 0, last_t = 0; int cls = -1; bool claimed = false; };
std::unordered_map<uint64_t, FxInst> g_fxi;   // particle buffer -> its instance
// t: the kill or launch; until: a missile's smoke, laid by us up to then - the game builds a trail from pieces (a new
// ribbon every few seconds), each started while the missile flies, and those are its too
struct FxWant { double t; int event; std::string what; uint64_t id = 0; double until = -1; uint32_t n = 0; };
std::vector<FxWant> g_fxw;
uint32_t g_fx_hidden = 0;
void fx_load_classes()
{
	std::lock_guard<std::mutex> lk(g_gfx_mx);
	g_fxc.clear(); g_fxi.clear(); g_fxw.clear();   // (class indices change with the config)
	const mfx::Json& H = g_icfg["hide_game_fx"];
	g_fxc_on = H.type == mfx::Json::Obj && (H["enabled"].type == mfx::Json::Null || H["enabled"].b);
	if (H["classes"].type != mfx::Json::Arr) return;
	for (const auto& c : H["classes"].arr) {
		if (c.type != mfx::Json::Obj || (c["enabled"].type == mfx::Json::Bool && !c["enabled"].b)) continue;
		FxClass f;
		f.name = c["name"].type == mfx::Json::Str ? c["name"].str : "?";
		f.event = c["event"].type == mfx::Json::Str && c["event"].str == "launch" ? FX_LAUNCH : FX_KILL;
		f.tw = uint32_t(c["tex"][0].d()); f.th = uint32_t(c["tex"][1].d()); f.tf = uint32_t(c["tex"][2].d()); f.tm = uint32_t(c["tex"][3].d());
		f.bs = int(c["blend"][0].d()); f.bd = int(c["blend"][1].d());
		f.stride = uint32_t(c["stride"].d());
		f.topo = int(c["topology"].d(1));      // 1 = point list (particles: keyed by their particle buffer), else e.g. 34 = ribbon patches (keyed by the vertex buffer)
		f.count = uint32_t(c["count"].d(0));   // the draw's vertex / index count (0 = any)
		f.win = std::max(0.05, c["window_s"].d(0.5));
		// every instance, not only ours: for effects the game recycles buffers for (its missile trails' pieces), where an
		// instance's start cannot be told; only while our own effect of that kind is on (missile_smoke.enabled)
		f.all = c["match"].type == mfx::Json::Str && c["match"].str == "all" &&
		        (f.event != FX_LAUNCH || g_icfg["missile_smoke"]["enabled"].type == mfx::Json::Null || g_icfg["missile_smoke"]["enabled"].b);
		if (f.stride) g_fxc.push_back(f);
	}
	logf("game effects: %s, %zu kind(s) we stand in for", g_fxc_on ? "on" : "off", g_fxc.size());
}
// (g_gfx_mx held) instance i and want w belong together: claim it
bool fx_pair(FxInst& e, FxWant& w)
{
	if (e.claimed || e.cls < 0 || size_t(e.cls) >= g_fxc.size()) return false;
	const FxClass& c = g_fxc[size_t(e.cls)];
	if (c.event != w.event) return false;
	const bool start = std::fabs(e.born_t - w.t) <= c.win;
	const bool piece = w.until > 0 && e.born_t > w.t && e.born_t <= w.until + c.win;
	if (!start && !piece) return false;
	e.claimed = true;
	g_fx_hidden++;
	if (w.n++ > 0) { logf("game effects: and a later piece of it, %.1f s after it", e.born_t - w.t); return true; }
	logf("game effects: left out the game's %s for our %s of %s at %.2f s (it started %+.0f ms from it)", c.name.c_str(), w.event == FX_KILL ? "wreck" : "smoke",
	     w.what.c_str(), w.t, (e.born_t - w.t) * 1000.0);
	return true;
}
void fx_extend(uint64_t id, double until)
{
	std::lock_guard<std::mutex> lk(g_gfx_mx);
	for (auto& w : g_fxw) if (w.id == id && w.event == FX_LAUNCH) { w.until = std::max(w.until, until); return; }
}
void fx_want(double t, int event, const char* what, uint64_t id)
{
	std::lock_guard<std::mutex> lk(g_gfx_mx);
	if (!g_fxc_on || g_fxc.empty()) return;
	FxWant w{t, event, what ? what : "?", id};
	for (auto& [k, e] : g_fxi) if (e.last_frame + 10 >= g_frame) fx_pair(e, w);
	g_fxw.push_back(std::move(w));
}
// an "all" class (the game's missile trails) is drawn, not left out, with its colour writes into the picture switched
// off, so anything else those draws do for the game stays as it was. For that one draw the game's own blend state is
// swapped for a copy that writes no colour into its first target, and put back at the next draw - unless the game set
// another one itself by then.
struct MaskEntry { D3D11_BLEND_DESC src{}; ID3D11BlendState* m = nullptr; };
std::unordered_map<uint64_t, MaskEntry> g_mask_bs;   // the game's blend state -> its no-colour copy (and the game's description: an
                                                      // address the game frees and reuses for another state is caught)
ID3D11BlendState* g_mask_saved = nullptr;   // the game's, to put back (a reference held)
ID3D11BlendState* g_mask_set = nullptr;     // ours, set in its place
float g_mask_bf[4] = {0, 0, 0, 0}; UINT g_mask_sm = 0xffffffffu;
void mask_restore(command_list* cmd)
{
	if (!g_mask_set || !cmd || !g_last_queue || cmd != g_last_queue->get_immediate_command_list()) return;   // (only where it was set)
	auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native());
	ID3D11BlendState* cur = nullptr; float bf[4]; UINT sm = 0;
	ctx->OMGetBlendState(&cur, bf, &sm);
	if (cur == g_mask_set) ctx->OMSetBlendState(g_mask_saved, g_mask_bf, g_mask_sm);   // the game has not changed it since
	if (cur) cur->Release();
	if (g_mask_saved) g_mask_saved->Release();
	g_mask_saved = nullptr; g_mask_set = nullptr;
}
bool mask_colour(ID3D11DeviceContext* ctx)
{
	ID3D11BlendState* bs = nullptr; float bf[4]; UINT sm = 0;
	ctx->OMGetBlendState(&bs, bf, &sm);
	const uint64_t key = reinterpret_cast<uint64_t>(bs);
	ID3D11BlendState* m = nullptr;
	D3D11_BLEND_DESC src{};
	if (bs) bs->GetDesc(&src);
	auto it = g_mask_bs.find(key);
	if (it != g_mask_bs.end() && std::memcmp(&it->second.src, &src, sizeof src) == 0) m = it->second.m;
	else {
		if (it != g_mask_bs.end()) { if (it->second.m) it->second.m->Release(); g_mask_bs.erase(it); }
		D3D11_BLEND_DESC d = src;
		if (!bs) { d.RenderTarget[0].SrcBlend = d.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE; d.RenderTarget[0].DestBlend = d.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ZERO;
		       d.RenderTarget[0].BlendOp = d.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD; d.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL; }
		if (!d.IndependentBlendEnable) { for (int k = 1; k < 8; k++) d.RenderTarget[k] = d.RenderTarget[0]; d.IndependentBlendEnable = TRUE; }
		d.RenderTarget[0].RenderTargetWriteMask = 0;   // nothing into the picture; every other target as the game had it
		ID3D11Device* dev = nullptr; ctx->GetDevice(&dev);
		if (dev) { dev->CreateBlendState(&d, &m); dev->Release(); }
		if (g_mask_bs.size() > 256) { for (auto& [k2, v] : g_mask_bs) if (v.m) v.m->Release(); g_mask_bs.clear(); }
		if (m) g_mask_bs[key] = MaskEntry{src, m};   // (a failed copy is not kept: tried again next time)
	}
	if (!m) { if (bs) bs->Release(); return false; }
	g_mask_saved = bs; g_mask_set = m;   // (the reference from OMGetBlendState is kept until put back)
	std::memcpy(g_mask_bf, bf, sizeof bf); g_mask_sm = sm;
	ctx->OMSetBlendState(m, bf, sm);
	return true;
}

// the game's state back (if ours is still bound) and every copy released: on unload and when the device goes
void mask_release_all()
{
	if (g_mask_set && g_last_queue) mask_restore(g_last_queue->get_immediate_command_list());
	if (g_mask_saved) { g_mask_saved->Release(); g_mask_saved = nullptr; g_mask_set = nullptr; }
	for (auto& [k, v] : g_mask_bs) if (v.m) v.m->Release();
	g_mask_bs.clear();
}


// ---------------------------------------------------------------- the launch view
// (the project lead 2026-12-18: launching from the cockpit, looking down our volumetric trail "isn't ideal ... we need
// a solution for this so launching air-to-air missiles feels as good as it did in stock DCS. We want the best of both
// worlds.") A missile launched beside the camera (its launch point within near_m: the player's own shot, or a close
// external view of a launch) keeps the game's own trail for its first pieces - the game lays a trail in pieces, a new
// one every few seconds - those that start within stock_s of the launch. Our volumetric trail for it is laid as ever
// but drawn only from where the game's first hidden piece starts, faded in over blend_s; beyond that it is ours alone.
// Each of the game's trail pieces is told by what it holds: its newest point carries the missile's velocity then,
// matched against the missiles the hook reports. No piece of it matched within confirm_s = our trail drawn in full,
// nothing changed. Config missile_smoke.launch_view {enabled, near_m, stock_s, blend_s, confirm_s}, live.
uint32_t g_cur_fi = 0; int32_t g_cur_vo = 0;
struct LaunchViewCfg { bool on = false; double near_m = 60, stock_s = 2.5, blend_s = 0.6, confirm_s = 1.0; };
LaunchViewCfg lv_cfg()
{
	LaunchViewCfg c;
	if (!g_icfg_ok) return c;
	const mfx::Json& j = g_icfg["missile_smoke"]["launch_view"];
	if (j.type != mfx::Json::Obj) return c;
	c.on = j["enabled"].type == mfx::Json::Null ? true : j["enabled"].b;
	c.near_m = std::max(0.0, j["near_m"].d(c.near_m));
	c.stock_s = std::max(0.0, j["stock_s"].d(c.stock_s));
	c.blend_s = std::max(0.0, j["blend_s"].d(c.blend_s));
	c.confirm_s = std::max(0.1, j["confirm_s"].d(c.confirm_s));
	return c;
}
struct Handoff { double launch_t = 0, last_t = 0, stock_end_t = 1e30; bool confirmed = false, cancelled = false; std::string name; };
std::unordered_map<uint64_t, Handoff> g_handoff;   // missile id -> its launch view (under g_gfx_mx)
struct MslVel { mfx::V3 v; double t = 0; };
std::unordered_map<uint64_t, MslVel> g_msl_vel;     // every reported missile's latest velocity (under g_gfx_mx)
struct RibbonOwn { uint64_t owner = 0; double born_t = 0, plen = -1; uint64_t sampled = 0; bool show = false; };
std::unordered_map<uint64_t, RibbonOwn> g_rown;     // a trail piece (vertex buffer ^ offset) -> its missile (under g_gfx_mx)
struct RibbonRb { ID3D11Buffer* st = nullptr; bool pending = false; uint64_t frame = 0, key = 0; double t = 0; };
RibbonRb g_rrb[16];
bool handoff_active() { for (const auto& [id, h] : g_handoff) if (!h.cancelled && g_cam.t - h.last_t < 2.0) return true; return false; }
// (g_gfx_mx held) at a trail-piece draw: its newest point copied for reading a few frames later, while a launch view is on
void ribbon_sample(ID3D11DeviceContext* ctx, ID3D11Buffer* vb, UINT stride, UINT of, uint64_t key)
{
	if (stride < 44 || !handoff_active()) return;
	RibbonOwn& o = g_rown[key];
	const uint64_t every = (o.owner && o.plen > 50.0) ? 8 : 3;   // a known, grown piece: only to see it recycled
	if (o.sampled && g_frame < o.sampled + every) return;
	for (const auto& rb : g_rrb) if (rb.pending && rb.key == key) return;
	RibbonRb* rb = nullptr;
	for (auto& r : g_rrb) if (!r.pending) { rb = &r; break; }
	if (!rb) return;
	if (!rb->st) {
		ID3D11Device* dev = nullptr; ctx->GetDevice(&dev);
		if (!dev) return;
		D3D11_BUFFER_DESC d{}; d.ByteWidth = 64; d.Usage = D3D11_USAGE_STAGING; d.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
		dev->CreateBuffer(&d, nullptr, &rb->st);
		dev->Release();
		if (!rb->st) return;
	}
	D3D11_BUFFER_DESC vd; vb->GetDesc(&vd);
	const uint64_t start = uint64_t(of) + uint64_t(std::max<int32_t>(g_cur_vo, 0)) * stride;
	if (start + 44 > vd.ByteWidth) return;
	const UINT nb = UINT(std::min<uint64_t>(std::min<UINT>(stride, 64), vd.ByteWidth - start));
	D3D11_BOX bx{UINT(start), 0, 0, UINT(start + nb), 1, 1};
	ctx->CopySubresourceRegion(rb->st, 0, 0, 0, 0, vb, 0, &bx);
	rb->pending = true; rb->frame = g_frame; rb->key = key; rb->t = g_cam.t;
	o.sampled = g_frame;
}
// once a frame: the pieces read back - each matched to the missile whose velocity its newest point carries
void ribbon_tick()
{
	if (!g_last_queue) return;
	auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(g_last_queue->get_immediate_command_list()->get_native());
	const LaunchViewCfg lc = lv_cfg();
	std::lock_guard<std::mutex> lk(g_gfx_mx);
	for (auto& rb : g_rrb) {
		if (!rb.pending || g_frame < rb.frame + 3) continue;
		D3D11_MAPPED_SUBRESOURCE m;
		if (ctx->Map(rb.st, 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &m) != S_OK) { if (g_frame > rb.frame + 30) rb.pending = false; continue; }
		float f[11];
		std::memcpy(f, m.pData, sizeof f);
		ctx->Unmap(rb.st, 0);
		rb.pending = false;
		auto it = g_rown.find(rb.key);
		if (it == g_rown.end()) continue;
		RibbonOwn& o = it->second;
		bool ok = true;
		for (float x : f) ok = ok && std::isfinite(x);
		const mfx::V3 p(f[0], f[1], f[2]), v(f[8], f[9], f[10]);
		const double plen = mfx::len(p), sp = mfx::len(v);
		if (!ok || (plen == 0 && f[3] == -1.0f) || sp < 1.0 || sp > 3000.0) continue;   // (an empty piece, or not what a piece holds)
		const bool recycled = o.owner && plen < 0.5 * o.plen - 2.0;   // a new piece in a used buffer: starts again near its origin
		if (o.owner && !recycled) { o.plen = std::max(o.plen, plen); continue; }
		// the missile flying with this velocity (allowing for its acceleration over the read-back delay)
		uint64_t best = 0; double bd = 1e30, second = 1e30;
		for (const auto& [id, q] : g_msl_vel) {
			if (std::fabs(q.t - rb.t) > 0.5) continue;
			const double d = mfx::len(q.v - v);
			if (d < bd) { second = bd; bd = d; best = id; } else if (d < second) second = d;
		}
		const double tol = std::max(20.0, 0.08 * sp);
		o.plen = plen;
		if (!best || bd > tol || second < bd + 0.5 * tol) { o.owner = 0; o.show = false; continue; }   // none, or two alike: kept hidden
		o.owner = best;
		o.born_t = rb.t - plen / sp;
		auto h = g_handoff.find(best);
		o.show = false;
		if (h == g_handoff.end() || h->second.cancelled) continue;
		Handoff& H = h->second;
		if (o.born_t - H.launch_t < lc.stock_s) {
			o.show = true;
			if (!H.confirmed) logf("launch view: the game's trail kept for %s (piece %.1f s after its launch)", H.name.c_str(), o.born_t - H.launch_t);
			H.confirmed = true;
		} else if (o.born_t < H.stock_end_t) {
			H.stock_end_t = o.born_t;
			logf("launch view: %s - ours from %.1f s after its launch, where the game's next piece starts", H.name.c_str(), o.born_t - H.launch_t);
		}
	}
	if (g_rown.size() > 512) for (auto i = g_rown.begin(); i != g_rown.end();) i = (i->second.sampled + 3600 < g_frame) ? g_rown.erase(i) : std::next(i);
}
void ribbon_release() { std::lock_guard<std::mutex> lk(g_gfx_mx); for (auto& rb : g_rrb) { if (rb.st) rb.st->Release(); rb = RibbonRb{}; } g_rown.clear(); }
// (g_gfx_mx held) a trail piece to draw as the game draws it: one of a launch view's first pieces
bool ribbon_shown(uint64_t key)
{
	auto it = g_rown.find(key);
	if (it == g_rown.end() || !it->second.show) return false;
	auto h = g_handoff.find(it->second.owner);
	return h != g_handoff.end() && !h->second.cancelled;
}
// a missile packet: its velocity for the matching, and its launch view - started, confirmed or given up - handed to its trail
void launch_view_packet(const mfx::MissileIn& m, mfx::LiveTrail* T, bool smoking)
{
	const LaunchViewCfg lc = lv_cfg();
	std::lock_guard<std::mutex> lk(g_gfx_mx);
	g_msl_vel[m.id] = MslVel{m.v, m.t};
	if (g_msl_vel.size() > 256) for (auto i = g_msl_vel.begin(); i != g_msl_vel.end();) i = m.t - i->second.t > 5.0 || i->second.t > m.t + 5.0 ? g_msl_vel.erase(i) : std::next(i);
	auto h = g_handoff.find(m.id);
	const double t_launch = m.t - m.flight;
	if (h != g_handoff.end() && std::fabs(h->second.launch_t - t_launch) > 1.0) { g_handoff.erase(h); h = g_handoff.end(); }   // (an id again after a restart)
	if (h == g_handoff.end() && lc.on && m.flight >= 0 && m.flight < 1.0 && g_cam_ok) {
		// its launch point: back along its path (a rough start from its speed now - it has flown under a second)
		const mfx::V3 p0 = m.p - m.v * (0.5 * m.flight);
		const mfx::V3 cam(g_cam.pos[0], g_cam.pos[1], g_cam.pos[2]);
		const double d = mfx::len(p0 - cam);
		// (air launches only: a ground launch has its own cloud, and its trail from beside the launcher stays ours)
		const bool ground = m.ground.known() && p0.y - m.ground.at(p0.x, p0.z) < 40.0;
		if (d <= lc.near_m && !ground) {
			Handoff H; H.launch_t = t_launch; H.name = m.name;
			h = g_handoff.emplace(m.id, H).first;
			logf("launch view: %s (id %llu) launched %.0f m from the camera", m.name.c_str(), (unsigned long long)m.id, d);
		}
	}
	if (g_handoff.size() > 64) for (auto i = g_handoff.begin(); i != g_handoff.end();) i = (m.t - i->second.last_t > 300.0 && i != h) ? g_handoff.erase(i) : std::next(i);
	if (h == g_handoff.end()) { if (T) T->handoff = false; return; }
	Handoff& H = h->second;
	H.last_t = m.t;
	if (!lc.on && !H.cancelled) { H.cancelled = true; logf("launch view: off - %s drawn as ours", H.name.c_str()); }
	if (!H.confirmed && !H.cancelled && m.t - H.launch_t > lc.confirm_s) {
		H.cancelled = true;
		logf("launch view: no game trail found for %s - ours drawn in full", H.name.c_str());
	}
	// still laying smoke well past the kept pieces, and the game's next piece never told apart: ours from a little after
	// them, not a gap
	if (H.confirmed && !H.cancelled && smoking && H.stock_end_t > 1e29 && m.t - H.launch_t > lc.stock_s + 4.0) {
		H.stock_end_t = H.launch_t + lc.stock_s + 1.5;
		logf("launch view: %s - the game's next piece not found, ours from %.1f s after its launch", H.name.c_str(), H.stock_end_t - H.launch_t);
	}
	if (T) { T->handoff = !H.cancelled; T->stock_end_t = H.stock_end_t; T->stock_blend_s = lc.blend_s; }
}

// before a draw: true = leave it out (an instance of the game's effect we stand in for). Particles (point lists a geometry
// shader expands) are told apart by their particle buffer; ribbons (patch lists: a missile's smoke trail) by their own
// vertex buffer, one per trail.
bool fx_skip(command_list* cmd, uint32_t count)
{
	if (!cmd || !g_last_queue || cmd != g_last_queue->get_immediate_command_list()) return false;
	auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native());
	D3D11_PRIMITIVE_TOPOLOGY tp; ctx->IAGetPrimitiveTopology(&tp);
	const bool pts = tp == D3D11_PRIMITIVE_TOPOLOGY_POINTLIST;
	if (!pts && tp < D3D11_PRIMITIVE_TOPOLOGY_1_CONTROL_POINT_PATCHLIST) return false;
	std::lock_guard<std::mutex> lk(g_gfx_mx);
	if (!g_fxc_on || g_fxc.empty()) return false;
	{ bool any = false; for (const auto& c : g_fxc) if (c.topo == int(tp) && (!c.count || c.count == count)) { any = true; break; } if (!any) return false; }
	uint32_t stride = 0; uint64_t key = 0;
	if (!pts) {   // a ribbon: its own vertex buffer
		ID3D11Buffer* vb = nullptr; UINT st = 0, of = 0; ctx->IAGetVertexBuffers(0, 1, &vb, &st, &of);
		if (!vb) return false;
		key = reinterpret_cast<uint64_t>(vb) ^ (uint64_t(of) << 48); stride = st;
		vb->Release();
	} else {
	ID3D11GeometryShader* gs = nullptr; ctx->GSGetShader(&gs, nullptr, nullptr);
	if (!gs) return false;
	gs->Release();
	// its particle buffer (a structured buffer: one per instance)
	{
		ID3D11ShaderResourceView* sv = nullptr; ctx->VSGetShaderResources(0, 1, &sv);
		if (!sv) return false;
		ID3D11Resource* r = nullptr; sv->GetResource(&r); sv->Release();
		if (!r) return false;
		D3D11_RESOURCE_DIMENSION dm = D3D11_RESOURCE_DIMENSION_UNKNOWN; r->GetType(&dm);
		if (dm == D3D11_RESOURCE_DIMENSION_BUFFER) { D3D11_BUFFER_DESC d; static_cast<ID3D11Buffer*>(r)->GetDesc(&d); if (d.MiscFlags & D3D11_RESOURCE_MISC_BUFFER_STRUCTURED) stride = d.StructureByteStride; }
		key = reinterpret_cast<uint64_t>(r);
		r->Release();
	}
	}
	if (!stride) return false;
	// which kind it is, checked at every draw (a buffer may be read by other passes, or handed to another effect)
	uint32_t tw = 0, th = 0, tf = 0, tm = 0;
	{
		ID3D11ShaderResourceView* sv = nullptr; ctx->PSGetShaderResources(0, 1, &sv);
		if (sv) {
			ID3D11Resource* r = nullptr; sv->GetResource(&r); sv->Release();
			if (r) {
				D3D11_RESOURCE_DIMENSION dm = D3D11_RESOURCE_DIMENSION_UNKNOWN; r->GetType(&dm);
				if (dm == D3D11_RESOURCE_DIMENSION_TEXTURE2D) { D3D11_TEXTURE2D_DESC d; static_cast<ID3D11Texture2D*>(r)->GetDesc(&d); tw = d.Width; th = d.Height; tf = d.Format; tm = d.MipLevels; }
				r->Release();
			}
		}
	}
	int bs = 0, bd = 0;
	{ ID3D11BlendState* b = nullptr; float bf[4]; UINT sm; ctx->OMGetBlendState(&b, bf, &sm);
	  if (b) { D3D11_BLEND_DESC d; b->GetDesc(&d); b->Release(); if (d.RenderTarget[0].BlendEnable) { bs = d.RenderTarget[0].SrcBlend; bd = d.RenderTarget[0].DestBlend; } } }
	int cls = -1;
	for (size_t i = 0; i < g_fxc.size(); i++) {
		const FxClass& c = g_fxc[i];
		if (c.all && c.topo == int(tp) && c.count && c.count == count) { cls = int(i); break; }   // (every pass of it: the smoke and its depth / mask passes)
		if (c.topo == int(tp) && (!c.count || c.count == count) && c.stride == stride && c.tw == tw && c.th == th && c.tf == tf && c.tm == tm && c.bs == bs && c.bd == bd) { cls = int(i); break; }
	}
	auto it = g_fxi.find(key);
	// the same instance: drawn within 10 frames; or one we left out, out of view a while (looked away, the map) and back as
	// the same kind - kept for up to 60 s of model time
	const bool same = it != g_fxi.end() &&
	                  (it->second.last_frame + 10 >= g_frame || (it->second.claimed && cls == it->second.cls && g_cam.t - it->second.last_t < 60.0 && g_cam.t >= it->second.last_t));
	if (!same) {
		FxInst e; e.born_t = g_cam.t;
		g_fxi[key] = e;
		it = g_fxi.find(key);
		if (g_fxi.size() > 512) for (auto i = g_fxi.begin(); i != g_fxi.end();) i = (i->second.last_frame + 600 < g_frame && i != it) ? g_fxi.erase(i) : std::next(i);
	}
	FxInst& e = it->second;
	e.last_frame = g_frame; e.last_t = g_cam.t;
	if (e.cls < 0 && cls >= 0) {   // (classified at its first draw of its own kind)
		e.cls = cls;
		for (auto& w : g_fxw) if (fx_pair(e, w)) break;
	}
	// wants older than every window: done
	if (!g_fxw.empty()) {
		double wmax = 0; for (const auto& c : g_fxc) wmax = std::max(wmax, c.win);
		for (size_t i = 0; i < g_fxw.size();) if (g_cam.t - std::max(g_fxw[i].t, g_fxw[i].until) > wmax + 1.0 || g_fxw[i].t - g_cam.t > 5.0) g_fxw.erase(g_fxw.begin() + i); else i++;
	}
	if (cls >= 0 && g_fxc[size_t(cls)].all) {
		if (!pts) {   // a missile's trail piece: one of a launch view's first is drawn as the game draws it (see the launch view)
			ID3D11Buffer* vb = nullptr; UINT st = 0, of = 0; ctx->IAGetVertexBuffers(0, 1, &vb, &st, &of);
			if (vb) { ribbon_sample(ctx, vb, st, of, key); vb->Release(); }
			if (ribbon_shown(key)) return false;
		}
		mask_colour(ctx);
		return false;   // drawn, writing no colour into the picture
	}
	return e.claimed && cls == e.cls;   // only its own kind's draws are left out
}

void impacts_spawn_event(const char* line)
{
	unsigned long long seq = 0;
	double t = 0;
	mfx::ShotIn in;
	const bool cand = line[0] == 'C' && line[1] == ' ';   // a possible burst (see gfx_match)
	if (cand) line += 2;
	if (!mfx::parse_event_line(line, in, t, seq)) { logf("impacts: unreadable event line '%.80s'", line); return; }
	in.real = true;   // a burst from the game: may throw a streamer
	const char* weapon = in.weapon.c_str();
	const double kg = in.kg;
	if (!g_icfg_ok || !g_cam_ok) { logf("impacts: DCS detonation %s dropped (config %d, Lua camera %d)", weapon, int(g_icfg_ok), int(g_cam_ok)); return; }
	const double late = g_cam.t - t;
	if (late > 3.0 || late < -1.0) { logf("impacts: DCS detonation %s skipped: %.2f s from now (stale or another mission)", weapon, late); return; }
	in.seed = (seq + 1) * 0x9E3779B97F4A7C15ull ^ uint64_t(std::llround(t * 1000.0)) ^ (++g_shot_seed << 32);
	if (cand) { gfx_want(t, true, in); return; }   // drawn only if the game's burst effect starts with it (gfx_drain)
	spawn_shot(in, g_icfg, t, false);
	// the missile that burst: its trail ends here, at once (the project lead 2026-12-18: "a white smoke trail actually poke
	// through the explosion cloud before disappearing to just before the cloud" - its head was carried on past the burst
	// until its packets were missed for long enough). The burst names no missile: the live missile trails whose head is
	// within the distance it flies in 0.3 s (at least 50 m) of it
	// ... and its smoke runs on into the middle of the explosion (the project lead 2026-12-18: "the rocket exhaust still
	// doesn't meet the explosion fully ... the smoke should technically continue into the explosion"): a last sample at the
	// burst, at its time, and no tailing off at that end
	for (auto& sh : g_shots)
		if (sh.trail && sh.trail->missile && !sh.trail->ended && sh.trail->head_t > -1e8 &&
		    mfx::len(sh.trail->head_p - in.pos) < std::max(50.0, 0.3 * mfx::len(sh.trail->head_v))) {
			mfx::LiveTrail& T = *sh.trail;
			if (!T.s.empty() && t > T.s.back().t) {
				mfx::TrailSample q = T.s.back();
				q.t = t; q.p = in.pos; q.n = T.next_n++;
				T.s.push_back(q);
			}
			T.burst_end = true;
			T.ended = true;
		}
	gfx_want(t, false, in);   // the game's own burst effect for this burst is left out (see above)
	g_ev_count++;
	char b[220];
	std::snprintf(b, sizeof b, "DCS %s %.1f kg, %.0f m/s (%s)", weapon, kg, mfx::len(in.vel), shot_label(g_icfg, in.weapon).c_str());
	g_imp_last = b;
	logf("impacts: %s, read %.0f ms after the burst, %u shots live", b, late * 1000.0, unsigned(g_shots.size() + g_pending.size()));
}

void impacts_poll_events()
{
	if (!lua_dir_find()) return;
	const std::wstring p = g_lua_dir + L"mfx_events.txt";
	WIN32_FILE_ATTRIBUTE_DATA fa;
	if (!GetFileAttributesExW(p.c_str(), GetFileExInfoStandard, &fa)) { g_ev_init = true; g_ev_off = 0; return; }
	const uint64_t size = (uint64_t(fa.nFileSizeHigh) << 32) | fa.nFileSizeLow;
	if (!g_ev_init) { g_ev_init = true; g_ev_off = size; return; }   // lines from before this core loaded are history
	if (size < g_ev_off) g_ev_off = 0;                                // the file was recreated
	if (size == g_ev_off) return;
	FILE* f = _wfopen(p.c_str(), L"rb");
	if (!f) return;
	std::string buf;
	if (_fseeki64(f, int64_t(g_ev_off), SEEK_SET) == 0) {
		buf.resize(size_t(std::min<uint64_t>(size - g_ev_off, 1 << 20)));
		buf.resize(std::fread(buf.data(), 1, buf.size(), f));
	}
	std::fclose(f);
	size_t start = 0, nl;
	while ((nl = buf.find('\n', start)) != std::string::npos) {   // complete lines only: Lua may be mid-write
		std::string line = buf.substr(start, nl - start);
		if (!line.empty() && line.back() == '\r') line.pop_back();
		if (!line.empty()) impacts_spawn_event(line.c_str());
		start = nl + 1;
	}
	g_ev_off += start;
	if (g_ev_off > 65536 && g_ev_off == size) {   // keep it small; Lua recreates it. Re-check: Lua may have just appended
		WIN32_FILE_ATTRIBUTE_DATA fb;
		if (GetFileAttributesExW(p.c_str(), GetFileExInfoStandard, &fb) && ((uint64_t(fb.nFileSizeHigh) << 32) | fb.nFileSizeLow) == size &&
		    DeleteFileW(p.c_str()))
			g_ev_off = 0;
	}
}

// called every frame; acts about once a second of wall-clock time (a slow frame rate must not let it go stale)
void impacts_heartbeat()
{
	static uint64_t last = 0;
	const uint64_t now = GetTickCount64();
	if (now - last < 1000) return;
	last = now;
	if (!lua_dir_find()) return;
	const std::wstring p = g_lua_dir + L"mfx_core_alive.txt";
	if (!(g_icfg_ok && g_ir_ready && !g_imp_off)) { DeleteFileW(p.c_str()); return; }   // we cannot draw: DCS's own explosions
	// can draw right now: the Lua camera is live and DCS's main view was found this or last frame. A short gap
	// (loading, a view change) only skips a beat; Lua's 10 s window rides it out
	if (!(g_cam_ok && (g_main_proj.ok || g_prev_main_proj.ok))) return;
	if (FILE* f = _wfopen(p.c_str(), L"w")) { std::fprintf(f, "%s\n", BUILD); std::fclose(f); }
}
void impacts_heartbeat_stop() { if (!g_lua_dir.empty()) DeleteFileW((g_lua_dir + L"mfx_core_alive.txt").c_str()); }

// stage: 1 = just before DCS's 2D overlay (under the HUD / UI), 2 = at Present (fallback). Returns true if it drew.
uint64_t g_ov_rt = 0, g_ov_ds = 0, g_bb_res = 0;
uint32_t g_ov_fmt = 0, g_ov_samples = 0;
uint64_t g_hdr_res = 0;        // DCS's 16-bit float, multisampled HDR scene target (bound with the scene depth)
int g_calib_pending = 0;       // calibration captures still to take (raw HDR scene + finished picture, same frame)
int g_calib_done = 0;
// ---------------------------------------------------------------- live exposure measurement
// DCS's final picture = sRGB(ACESfit(exposure * HDR scene)) (measured 2026-11-24). Every 8 frames, at the overlay point,
// a 16x16 grid of HDR-scene and final-picture pixels is sampled on the GPU; the readback (3 frames later, no stall)
// gives one exposure estimate per usable channel sample; the median, smoothed in log space, is DCS's current exposure.
const char* const EXPO_CS = R"(
#ifdef HDR_MS
Texture2DMS<float4> hdr : register(t0);
#define LOAD_HDR(p) hdr.Load(p, 0)
#else
Texture2D<float4> hdr : register(t0);
#define LOAD_HDR(p) hdr.Load(int3(p, 0))
#endif
Texture2D<float4> ldr : register(t1);
RWTexture2D<float4> dst : register(u0);
cbuffer C : register(b0) { uint2 size; uint2 grid; uint2 hsize; uint2 pad; };
cbuffer P : register(b1) { uint4 pts[128]; };   // 256 points of the HDR scene behind the bursts (haze radiance)
[numthreads(16, 16, 1)]
void main(uint3 id : SV_DispatchThreadID)
{
	uint2 p = (id.xy * size + size / 2) / grid;
	uint i = id.y * grid.x + id.x;
	dst[uint2(i, 0)] = LOAD_HDR(int2((id.xy * hsize + hsize / 2) / grid));   // the same spot in the scene (smaller with an upscaler)
	dst[uint2(i, 1)] = ldr.Load(int3(p, 0));
	uint4 q = pts[i / 2];
	uint2 hp = (i & 1) ? q.zw : q.xy;
	dst[uint2(i, 2)] = (hp.x < hsize.x && hp.y < hsize.y && hp.x + hp.y > 0) ? LOAD_HDR(int2(hp)) : float4(-1, -1, -1, -1);
}
)";
ID3D11ComputeShader* g_cs_expo = nullptr;
ID3D11Texture2D *g_expo_bb = nullptr, *g_expo_out = nullptr, *g_expo_stage[3] = {};
ID3D11UnorderedAccessView* g_expo_uav = nullptr;
ID3D11ShaderResourceView *g_expo_bb_srv = nullptr, *g_expo_hdr_srv = nullptr;
ID3D11Buffer* g_expo_cb = nullptr;
ID3D11Buffer* g_expo_pts_cb = nullptr;
// haze colour round each burst (the project lead 2026-12-02: a distant burst showed as a blue smudge in white haze):
// each frame's bursts as screen rings (scene pixels), sampled in the final picture with the exposure measurement
struct HazeRing { uint64_t id; double x, y, r; bool horizon; };   // horizon: a short row just above the horizon at x; else a ring of radius r
std::vector<HazeRing> g_haze_rings;          // this frame's, from impacts_frame
int g_haze_ring_w = 0, g_haze_ring_h = 0;    // the scene size they are in
std::vector<std::pair<uint64_t, int>> g_expo_haze_ids[3];   // per pending measurement: burst id, first point (16 each)
std::string g_haze_dbg, g_haze_dbg_last;
std::unordered_map<uint64_t, mfx::V3> g_shot_haze;           // burst id -> the game's haze radiance behind it (HDR scene)
const int HAZE_PTS = 16;
uint64_t g_expo_hdr_for = 0;
int g_expo_cs_ms = -1;   // the exposure shader was compiled for a multisampled HDR scene (1) or not (0)
bool g_expo_pending[3] = {};
mfx::CamView g_expo_cv[3];        // the camera each pending measurement was taken with (which grid points are sky)
bool g_expo_cv_ok[3] = {};
int g_expo_next = 0;
double g_exposure = 0;       // 0 = not measured yet
int g_expo_samples = 0;
bool g_expo_failed = false;

void expo_release()
{
	rel(g_cs_expo); rel(g_expo_bb); rel(g_expo_out); for (auto& t : g_expo_stage) rel(t);
	rel(g_expo_uav); rel(g_expo_bb_srv); rel(g_expo_hdr_srv); rel(g_expo_cb); rel(g_expo_pts_cb);
	g_expo_hdr_for = 0;
	for (auto& p : g_expo_pending) p = false;
}

double srgb_inv1(double c) { c = std::clamp(c, 0.0, 1.0); return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4); }
double aces_inv1(double y)
{
	y = std::min(y, 0.99);
	double a = 2.51 - 2.43 * y, b = 0.03 - 0.59 * y, c = -0.14 * y;
	return (-b + std::sqrt(b * b - 4 * a * c)) / (2 * a);
}

void expo_read_ready(ID3D11DeviceContext* ctx)
{
	for (int i = 0; i < 3; i++) {
		if (!g_expo_pending[i]) continue;
		D3D11_MAPPED_SUBRESOURCE m;
		if (ctx->Map(g_expo_stage[i], 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &m) != S_OK) continue;
		const float* h = static_cast<const float*>(m.pData);
		const float* l = reinterpret_cast<const float*>(static_cast<const unsigned char*>(m.pData) + m.RowPitch);
		std::vector<double> ks;
		for (int k = 0; k < 256; k++)
			for (int c = 0; c < 3; c++) {
				double hv = h[k * 4 + c], lv = l[k * 4 + c];
				if (hv > 1e-6 && lv > 0.06 && lv < 0.9) ks.push_back(aces_inv1(srgb_inv1(lv)) / hv);
			}
		if (g_expo_cv_ok[i] && g_expo_cv[i].W > 0 && g_expo_cv[i].H > 0) {   // DCS's sky: the grid points looking above the horizon
			const mfx::CamView& cv = g_expo_cv[i];
			std::vector<double> sr, sg, sb;
			for (int k = 0; k < 256; k++) {
				const int px = ((k % 16) * cv.W + cv.W / 2) / 16, py = ((k / 16) * cv.H + cv.H / 2) / 16;
				const double nx = 2.0 * (px + 0.5) / cv.W - 1.0, ny = 1.0 - 2.0 * (py + 0.5) / cv.H;
				const mfx::V3 ray = mfx::norm(cv.fwd + cv.right * (nx * cv.tan_h) + cv.up * (ny * cv.tan_v));
				const double r = h[k * 4], g = h[k * 4 + 1], b = h[k * 4 + 2];
				if (ray.y > 0.05 && std::isfinite(r + g + b) && r >= 0 && g >= 0 && b >= 0) { sr.push_back(r); sg.push_back(g); sb.push_back(b); }
			}
			if (sr.size() >= 12) {
				auto med = [](std::vector<double>& v) { std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; };
				const double r = med(sr), g = med(sg), b = med(sb);
				const double w = g_sky.ok ? 0.06 : 1.0;   // every 8 frames: ~2 s to settle, so a turn of the head does not flicker the smoke
				g_sky.r += (r - g_sky.r) * w; g_sky.g += (g - g_sky.g) * w; g_sky.b += (b - g_sky.b) * w;
				g_sky.n = int(sr.size()); g_sky.ok = true; g_sky.tick = GetTickCount64();
			}
		}
		{   // the haze colour round each burst: the median of its ring (our smoke and trails crossing the ring are the minority)
			const float* q = reinterpret_cast<const float*>(static_cast<const unsigned char*>(m.pData) + 2 * m.RowPitch);
			for (auto& [id, first] : g_expo_haze_ids[i]) {
				std::vector<double> r, g, b;
				for (int k = first; k < first + HAZE_PTS && k < 256; k++)
					if (q[k * 4] >= 0 && std::isfinite(q[k * 4] + q[k * 4 + 1] + q[k * 4 + 2])) { r.push_back(q[k * 4]); g.push_back(q[k * 4 + 1]); b.push_back(q[k * 4 + 2]); }
				if (r.size() < 6) continue;
				auto med = [](std::vector<double>& v) { std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; };
				const mfx::V3 c(med(r), med(g), med(b));
				auto it = g_shot_haze.find(id);
				if (it == g_shot_haze.end()) g_shot_haze[id] = c;
				else it->second = it->second + (c - it->second) * 0.25;   // every 8 frames: settles in about half a second
				(void)0;
			}
			g_expo_haze_ids[i].clear();
		}
		ctx->Unmap(g_expo_stage[i], 0);
		g_expo_pending[i] = false;
		g_expo_samples = int(ks.size());
		if (ks.size() >= 30) {
			std::nth_element(ks.begin(), ks.begin() + ks.size() / 2, ks.end());
			double med = ks[ks.size() / 2];
			g_exposure = g_exposure <= 0 ? med : std::exp(std::log(g_exposure) * 0.75 + std::log(med) * 0.25);
			g_exposure_slow = g_exposure_slow <= 0 ? med : std::exp(std::log(g_exposure_slow) * 0.97 + std::log(med) * 0.03);   // (~3 s at 100 fps)
		}
	}
}

void expo_measure(ID3D11DeviceContext* ctx)
{
	if (g_expo_failed || !g_dev || !g_hdr_res) return;
	expo_read_ready(ctx);
	if (g_frame % 8 != 0) return;
	int slot = g_expo_next;
	if (g_expo_pending[slot]) return;   // GPU not done with that slot yet
	ID3D11Texture2D* bb = native_back_buffer(g_last_sc);
	ID3D11Texture2D* hdr = nullptr;
	reinterpret_cast<ID3D11Resource*>(g_hdr_res)->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&hdr));
	bool ok = bb && hdr;
	D3D11_TEXTURE2D_DESC bd{}, hd{};
	if (ok) { bb->GetDesc(&bd); hdr->GetDesc(&hd); }
	const int hdr_ms = hd.SampleDesc.Count > 1 ? 1 : 0;
	if (ok && g_cs_expo && g_expo_cs_ms != hdr_ms) { rel(g_cs_expo); g_expo_hdr_for = 0; }   // MSAA switched: recompile, new view
	if (ok && !g_cs_expo) {
		HMODULE dc = LoadLibraryW(L"d3dcompiler_47.dll");
		auto compile = dc ? reinterpret_cast<pD3DCompile>(reinterpret_cast<void*>(GetProcAddress(dc, "D3DCompile"))) : nullptr;
		ID3DBlob *code = nullptr, *err = nullptr;
		const D3D_SHADER_MACRO ms_defs[] = {{"HDR_MS", "1"}, {nullptr, nullptr}};
		if (compile && SUCCEEDED(compile(EXPO_CS, std::strlen(EXPO_CS), "mfx_expo_cs", hdr_ms ? ms_defs : nullptr, nullptr, "main", "cs_5_0", 0, 0, &code, &err))) {
			g_dev->CreateComputeShader(code->GetBufferPointer(), code->GetBufferSize(), nullptr, &g_cs_expo);
			g_expo_cs_ms = hdr_ms;
		}
		else { logf("exposure: compute shader failed: %s", err ? static_cast<const char*>(err->GetBufferPointer()) : "no compiler"); g_expo_failed = true; }
		rel(code); rel(err);
	}
	if (ok && !g_expo_out) {   // the measurement's buffers: once (the shader above is rebuilt when MSAA switches)
		D3D11_TEXTURE2D_DESC td{};
		td.Width = 256; td.Height = 3; td.MipLevels = 1; td.ArraySize = 1; td.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
		td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
		g_dev->CreateTexture2D(&td, nullptr, &g_expo_out);
		if (g_expo_out) g_dev->CreateUnorderedAccessView(g_expo_out, nullptr, &g_expo_uav);
		td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
		for (auto& st : g_expo_stage) g_dev->CreateTexture2D(&td, nullptr, &st);
		D3D11_BUFFER_DESC cbd{32, D3D11_USAGE_DEFAULT, D3D11_BIND_CONSTANT_BUFFER, 0, 0, 0};
		g_dev->CreateBuffer(&cbd, nullptr, &g_expo_cb);
		D3D11_BUFFER_DESC pbd{2048, D3D11_USAGE_DEFAULT, D3D11_BIND_CONSTANT_BUFFER, 0, 0, 0};
		g_dev->CreateBuffer(&pbd, nullptr, &g_expo_pts_cb);
	}
	if (ok && g_cs_expo) {
		D3D11_TEXTURE2D_DESC cur{};
		if (g_expo_bb) g_expo_bb->GetDesc(&cur);
		if (!g_expo_bb || cur.Width != bd.Width || cur.Height != bd.Height || cur.Format != bd.Format) {
			rel(g_expo_bb_srv); rel(g_expo_bb);
			D3D11_TEXTURE2D_DESC cd = bd;
			cd.BindFlags = D3D11_BIND_SHADER_RESOURCE; cd.Usage = D3D11_USAGE_DEFAULT; cd.CPUAccessFlags = 0; cd.MiscFlags = 0; cd.MipLevels = 1; cd.ArraySize = 1;
			if (SUCCEEDED(g_dev->CreateTexture2D(&cd, nullptr, &g_expo_bb))) g_dev->CreateShaderResourceView(g_expo_bb, nullptr, &g_expo_bb_srv);
		}
		if (g_expo_hdr_for != g_hdr_res) {
			rel(g_expo_hdr_srv);
			D3D11_SHADER_RESOURCE_VIEW_DESC sd{};
			sd.Format = DXGI_FORMAT_R16G16B16A16_FLOAT; sd.ViewDimension = hdr_ms ? D3D11_SRV_DIMENSION_TEXTURE2DMS : D3D11_SRV_DIMENSION_TEXTURE2D;
			if (!hdr_ms) sd.Texture2D.MipLevels = 1;
			g_dev->CreateShaderResourceView(hdr, &sd, &g_expo_hdr_srv);
			g_expo_hdr_for = g_hdr_res;
		}
		if (g_expo_bb_srv && g_expo_hdr_srv && g_expo_uav && g_expo_stage[slot] && g_expo_cb && g_expo_pts_cb) {
			ctx->CopyResource(g_expo_bb, bb);
			const uint32_t cbv[8] = {bd.Width, bd.Height, 16, 16, hd.Width, hd.Height, 0, 0};
			ctx->UpdateSubresource(g_expo_cb, 0, nullptr, cbv, 0, 0);
			{   // the rings round this frame's bursts, in the final picture's pixels
				uint32_t pts[512] = {};
				g_expo_haze_ids[slot].clear();
				const double sx = g_haze_ring_w > 0 ? double(hd.Width) / g_haze_ring_w : 1.0, sy = g_haze_ring_h > 0 ? double(hd.Height) / g_haze_ring_h : 1.0;
				int n = 0;
				// (256 / HAZE_PTS rings fit a measurement: with more effects than that in view, in turn - the rest never got a
				// haze colour at all and were drawn black in the distance)
				static size_t first_ring = 0;
				const size_t nr = g_haze_rings.size(), fit = size_t(256 / HAZE_PTS);
				if (nr <= fit) first_ring = 0; else first_ring = (first_ring + fit) % nr;
				for (size_t ri = 0; ri < std::min(nr, fit); ri++) {
					const HazeRing& rg = g_haze_rings[(first_ring + ri) % nr];
					g_expo_haze_ids[slot].push_back({rg.id, n});
					for (int k = 0; k < HAZE_PTS; k++, n++) {
						double x, y;
						if (rg.horizon) { x = (rg.x + (k - 7.5) * 6.0) * sx; y = (rg.y - (k % 3) * 3.0) * sy; }
						else {
							const double a = 6.283185307 * (k + 0.5) / HAZE_PTS, rr = rg.r * (k % 2 ? 1.25 : 1.0);
							x = (rg.x + std::cos(a) * rr) * sx; y = (rg.y + std::sin(a) * rr) * sy;
						}
						const bool in = x >= 1 && y >= 1 && x < hd.Width - 1 && y < hd.Height - 1;
						pts[2 * n] = in ? uint32_t(x) : 0; pts[2 * n + 1] = in ? uint32_t(y) : 0;
					}
				}
				ctx->UpdateSubresource(g_expo_pts_cb, 0, nullptr, pts, 0, 0);
			}
			ID3D11ComputeShader* old_cs = nullptr;
			ID3D11ClassInstance* old_ci[256];
			UINT old_nci = 256;
			ID3D11ShaderResourceView* old_srv[2] = {};
			ID3D11UnorderedAccessView* old_uav = nullptr;
			ID3D11Buffer* old_cb[2] = {};
			ctx->CSGetShader(&old_cs, old_ci, &old_nci);
			ctx->CSGetShaderResources(0, 2, old_srv);
			ctx->CSGetUnorderedAccessViews(0, 1, &old_uav);
			ctx->CSGetConstantBuffers(0, 2, old_cb);
			ID3D11ShaderResourceView* srvs[2] = {g_expo_hdr_srv, g_expo_bb_srv};
			ctx->CSSetShader(g_cs_expo, nullptr, 0);
			ctx->CSSetShaderResources(0, 2, srvs);
			ctx->CSSetUnorderedAccessViews(0, 1, &g_expo_uav, nullptr);
			ID3D11Buffer* cbs[2] = {g_expo_cb, g_expo_pts_cb};
			ctx->CSSetConstantBuffers(0, 2, cbs);
			ctx->Dispatch(1, 1, 1);
			ctx->CSSetShader(old_cs, old_ci, old_nci);
			ctx->CSSetShaderResources(0, 2, old_srv);
			const UINT keep = UINT(-1);
			ctx->CSSetUnorderedAccessViews(0, 1, &old_uav, &keep);
			ctx->CSSetConstantBuffers(0, 2, old_cb);
			rel(old_cs); rel(old_srv[0]); rel(old_srv[1]); rel(old_uav); rel(old_cb[0]); rel(old_cb[1]);
			for (UINT i = 0; i < old_nci && i < 256; i++) rel(old_ci[i]);
			ctx->CopyResource(g_expo_stage[slot], g_expo_out);
			g_expo_pending[slot] = true;
			g_expo_cv_ok[slot] = frame_camera(g_expo_cv[slot], g_main_proj);
			g_expo_cv[slot].W = int(hd.Width); g_expo_cv[slot].H = int(hd.Height);
			g_expo_next = (slot + 1) % 3;
		}
	}
	rel(bb); rel(hdr);
}

bool g_drawn_this_frame = false;
int g_hdr_nodepth_draws = 0;   // this frame: full-screen draws into the HDR scene with no depth bound
int g_hdr_sd_binds = 0;        // this frame: binds of the HDR scene WITH the scene depth (trace: #1 = 5 draws, #2 = transparents)
int g_hdr_sd_draws = 0;        // this frame: draws into the HDR scene with the scene depth bound
// this frame's HDR-scene draws, as "v<vertices>" / "i<indices>" (x<instances>), "*" where we drew (logged once a second
// while bursts are live)
std::string g_sd_list, g_sd_list_prev;
// the point where DCS adds its volumetric clouds to the picture, this frame and last frame
bool g_hdr_scene_seen = false, g_comp_seen_prev = false;
int g_comp_draws = 0, g_comp_draws_prev = 0;
std::vector<std::string> g_sd_tok, g_sd_tok_prev;   // the same draws as tokens, for the hdr_n draw point
int g_sd_target = -1;                               // this frame: draw before scene-depth draw #g_sd_target
uint32_t g_cur_count = 0, g_cur_inst = 0;
bool g_cur_indexed = false;
int g_draw_stage_used = 0;
uint64_t g_hdr_ok_frame = 0;   // last frame drawn into DCS's HDR scene
// cloud occlusion probes (defined with the dispatch hook, below)
// a probe's reading is kept per (burst id, seg): seg 0 = a burst's own probe, else a point along a trail (trail_occlusion.hpp)
using ProbeKey = std::pair<uint64_t, uint64_t>;
struct ProbeKeyHash { size_t operator()(const ProbeKey& k) const { return size_t(k.first * 0x9E3779B97F4A7C15ull ^ (k.second + 0x632BE59BD9B4E019ull) * 0xBF58476D1CE4E5B9ull); } };
struct ProbeRec { ProbeKey key; int x, y; float raw; };
extern std::vector<ProbeRec> g_probe_next;
extern std::unordered_map<ProbeKey, float, ProbeKeyHash> g_shot_T;
extern std::unordered_map<ProbeKey, double, ProbeKeyHash> g_shot_T_at;
std::unordered_map<ProbeKey, float, ProbeKeyHash> g_probe_dist, g_probe_alt;   // each probe's distance from the camera and altitude when last placed (m; status)
double g_probe_cam_alt = 0;
std::string g_trail_occl_dbg;   // per trail this frame: its points, the readings applied, the lowest (status)
extern const int PROBE_MAX;
bool cloud_occlusion_wanted();
extern uint64_t g_cloud_near, g_cloud_near_frame;
size_t g_motors_lit = 0;      // motors burning last frame, each lighting the smoke round it
size_t g_glow_n = 0;          // night cloud glow: patches drawn last frame
size_t g_cast_n = 0;          // of them, bursts under the cloud base casting onto it
double g_cast_base = -1;      // the cloud base they light (m above sea level; < 0: unknown / cast off)
double g_glow_night_k = 0;    // and how far into the night it was (0 = day)

// cloud shadow on the smoke (the project lead 2026-12-02: "the smoke isn't shadowed by clouds ... 3 bursts in different
// light, all illuminated the same"): how much sun the clouds let through at each burst, from the cloud shadow the
// game lights its own scene with, sampled at each burst's centre every few frames and read a few frames later,
// without waiting.
struct ShadeFrac { float x, y, z; };
struct ShadeRead { ID3D11Buffer* cb6 = nullptr; UINT cb6_size = 0; ID3D11Buffer* cb = nullptr; UINT cb_size = 0; ID3D11Texture3D* tx = nullptr; DXGI_FORMAT fmt = DXGI_FORMAT_UNKNOWN;
                   uint64_t frame = 0; bool pending = false, has_tex = false; std::vector<ProbeKey> ids; std::vector<ShadeFrac> frac; };
ShadeRead g_sh[4];
int g_sh_i = 0;
// the game's atmosphere for this frame: haze coefficients, fog layer, whether its cloud shadow is on
struct AtmNow { bool ok = false; double bR[3] = {}, HR = 0, bMs[3] = {}, HM = 0, bMe[3] = {}, g = 0, fog_dens = 0, fog_sig = 0, fog_vis_km = 0, fog_layer = 0, vol_shadow = 0; uint64_t frame = 0; } g_atm;
const UINT ATM_SLOT = 6, ATM_SIZE_MIN = 304;
struct ShadeVol { bool ok = false; double origin[3] = {}, scale[3] = {}, off[3] = {}; uint64_t frame = 0; } g_shvol;
// (burst id, seg) -> share of the sun that reaches it (1 = no cloud in the way); seg as the cloud occlusion probes'
// (0 = a burst's centre, else a point along a trail: the same points)
std::unordered_map<ProbeKey, float, ProbeKeyHash> g_shot_sun;
std::unordered_map<ProbeKey, double, ProbeKeyHash> g_shot_sun_at;  // when its last reading came in (s)
// and the clouds' ambient occlusion there (the volume's other channel): the game dims the sky's light on its own ground
// and dust by it (Bazar/shaders/deferred/shadows.hlsl SampleShadowClouds: shadow + AO) - the sky light under a cloud
std::unordered_map<ProbeKey, float, ProbeKeyHash> g_shot_ao;
uint64_t g_shade_reads = 0;
const int SHADE_MAX = 64;
const UINT SHADE_VIEW_SLOT = 7, SHADE_TEX_SLOT = 91, SHADE_OFF_ORIGIN = 1552, SHADE_OFF_CAM = 1568, SHADE_OFF_SCALE = 1712, SHADE_OFF_OFFSET = 1728;
// the clouds' shadow volume, kept from the game's own scene draws this frame: our draw point after its transparent
// effects (hdr_after_effects) comes after the draws that have it bound, so reading it there found nothing and every
// burst and trail was lit as in full sun (the project lead 2026-12-18, a capture: trails bright white under a cloud)
ID3D11ShaderResourceView* g_shade_srv = nullptr;
uint64_t g_shade_srv_frame = ~0ull;
void shade_srv_keep(ID3D11DeviceContext* ctx)
{
	if (g_shade_srv_frame == g_frame) return;
	ID3D11ShaderResourceView* v = nullptr;
	ctx->PSGetShaderResources(SHADE_TEX_SLOT, 1, &v);
	if (!v) return;
	ID3D11Resource* r = nullptr;
	v->GetResource(&r);
	D3D11_RESOURCE_DIMENSION dm = D3D11_RESOURCE_DIMENSION_UNKNOWN;
	if (r) { r->GetType(&dm); r->Release(); }
	if (dm != D3D11_RESOURCE_DIMENSION_TEXTURE3D) { v->Release(); return; }
	if (g_shade_srv) g_shade_srv->Release();
	g_shade_srv = v;   // (our reference, held until the next one)
	g_shade_srv_frame = g_frame;
}
void shade_set(const ProbeKey& id, double v, double now_s, double tau)
{
	auto it = g_shot_sun.find(id);
	auto at = g_shot_sun_at.find(id);
	if (it == g_shot_sun.end() || at == g_shot_sun_at.end()) g_shot_sun[id] = float(v);   // first reading: at once
	else it->second = float(std::clamp(mfx::ease_over_time(it->second, v, now_s - at->second, tau), 0.0, 1.0));
	g_shot_sun_at[id] = now_s;
}
void cloud_shade_tick(ID3D11DeviceContext* ctx, const std::vector<std::pair<ProbeKey, mfx::V3>>& centres)
{
	LARGE_INTEGER qn; QueryPerformanceCounter(&qn);
	const double now_s = g_qpf.QuadPart ? double(qn.QuadPart) / double(g_qpf.QuadPart) : 0.0;
	const double tau = g_icfg["cloud_shadow_smooth_s"].d(0.5);
	for (auto& rb : g_sh) {   // readings that are ready
		if (!rb.pending || g_frame < rb.frame + 3) continue;
		D3D11_MAPPED_SUBRESOURCE m;
		if (rb.has_tex) {
			if (ctx->Map(rb.tx, 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &m) != S_OK) continue;
			for (size_t i = 0; i < rb.ids.size(); i++) {
				auto g = [&](int x, int y, int z) { return double(static_cast<const unsigned char*>(m.pData)[size_t(z) * m.DepthPitch + size_t(y) * m.RowPitch + (i * 2 + size_t(x)) * 4 + 1]) / 255.0; };
				const ShadeFrac f = rb.frac[i];
				auto lx = [&](int y, int z) { return g(0, y, z) * (1 - f.x) + g(1, y, z) * f.x; };
				auto ly = [&](int z) { return lx(0, z) * (1 - f.y) + lx(1, z) * f.y; };
				const double v = ly(0) * (1 - f.z) + ly(1) * f.z;
				{   // the AO channel (byte 0), as the game reads it (not squared); eased like the shadow (set after it)
					auto g0 = [&](int x, int y, int z) { return double(static_cast<const unsigned char*>(m.pData)[size_t(z) * m.DepthPitch + size_t(y) * m.RowPitch + (i * 2 + size_t(x)) * 4]) / 255.0; };
					auto ax = [&](int y, int z) { return g0(0, y, z) * (1 - f.x) + g0(1, y, z) * f.x; };
					auto ay = [&](int z) { return ax(0, z) * (1 - f.y) + ax(1, z) * f.y; };
					const double ao = ay(0) * (1 - f.z) + ay(1) * f.z;
					auto it = g_shot_ao.find(rb.ids[i]);
					auto at = g_shot_sun_at.find(rb.ids[i]);
					if (it == g_shot_ao.end() || at == g_shot_sun_at.end()) g_shot_ao[rb.ids[i]] = float(ao);
					else it->second = float(std::clamp(mfx::ease_over_time(it->second, ao, now_s - at->second, tau), 0.0, 1.0));
				}
				shade_set(rb.ids[i], v * v, now_s, tau);
				g_shade_reads++;
			}
			ctx->Unmap(rb.tx, 0);
		}
		if (rb.cb6 && ctx->Map(rb.cb6, 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &m) == S_OK) {
			float f[76];
			std::memcpy(f, m.pData, sizeof f);
			ctx->Unmap(rb.cb6, 0);
			AtmNow a;
			a.vol_shadow = f[31];
			for (int k = 0; k < 3; k++) { a.bR[k] = f[32 + k]; a.bMs[k] = f[36 + k]; a.bMe[k] = f[40 + k]; }
			a.HR = f[35]; a.HM = f[39]; a.g = f[43];
			a.fog_dens = f[66]; a.fog_sig = f[67]; a.fog_vis_km = f[69]; a.fog_layer = f[70];
			bool ok = true;
			for (int k = 0; k < 3; k++) ok = ok && std::isfinite(a.bR[k]) && a.bR[k] > 0 && a.bR[k] < 1 && std::isfinite(a.bMe[k]) && a.bMe[k] >= 0 && a.bMe[k] < 10 && std::isfinite(a.bMs[k]) && a.bMs[k] >= 0;
			ok = ok && std::isfinite(a.HR) && a.HR > 0.5 && a.HR < 20000 && std::isfinite(a.HM) && a.HM > 0.05 && a.HM < 20000 && std::isfinite(a.g) && std::fabs(a.g) < 1;
			if (ok) { a.ok = true; a.frame = g_frame; g_atm = a; }
		}
		if (rb.cb && ctx->Map(rb.cb, 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &m) == S_OK) {
			float o[3], c[3], sc[3], of[3];
			const unsigned char* p = static_cast<const unsigned char*>(m.pData);
			std::memcpy(o, p + SHADE_OFF_ORIGIN, 12); std::memcpy(c, p + SHADE_OFF_CAM, 12); std::memcpy(sc, p + SHADE_OFF_SCALE, 12); std::memcpy(of, p + SHADE_OFF_OFFSET, 12);
			ctx->Unmap(rb.cb, 0);
			bool ok = true;
			for (int k = 0; k < 3; k++) {
				ok = ok && std::isfinite(o[k]) && std::isfinite(c[k]) && std::isfinite(sc[k]) && std::isfinite(of[k]) && sc[k] > 1e-9f && sc[k] < 1e-2f;
				ok = ok && std::fabs(double(o[k]) + double(c[k]) - g_cam.pos[k]) < 500.0;   // these constants are the main view's
			}
			if (ok) { g_shvol.ok = true; g_shvol.frame = g_frame; for (int k = 0; k < 3; k++) { g_shvol.origin[k] = o[k]; g_shvol.scale[k] = sc[k]; g_shvol.off[k] = of[k]; } }
		}
		rb.pending = false;
	}
	if (g_shvol.ok && g_frame > g_shvol.frame + 600) g_shvol.ok = false;   // nothing valid for a while: stop trusting it
	const int every = std::max(1, int(g_icfg["cloud_shadow_every"].d(6)));
	ShadeRead& rb = g_sh[g_sh_i];
	if (g_frame % uint64_t(every) != 0 || rb.pending || !g_dev) return;
	{   // the per-frame constants: haze, fog, cloud shadow switch
		ID3D11Buffer* b6 = nullptr;
		ctx->PSGetConstantBuffers(ATM_SLOT, 1, &b6);
		if (b6) {
			D3D11_BUFFER_DESC bd6; b6->GetDesc(&bd6);
			if (bd6.ByteWidth >= ATM_SIZE_MIN && bd6.ByteWidth <= 16384) {
				if (!rb.cb6 || rb.cb6_size != bd6.ByteWidth) {
					if (rb.cb6) { rb.cb6->Release(); rb.cb6 = nullptr; }
					D3D11_BUFFER_DESC sd{bd6.ByteWidth, D3D11_USAGE_STAGING, 0, D3D11_CPU_ACCESS_READ, 0, 0};
					if (FAILED(g_dev->CreateBuffer(&sd, nullptr, &rb.cb6))) rb.cb6 = nullptr;
					rb.cb6_size = bd6.ByteWidth;
				}
				if (rb.cb6) ctx->CopyResource(rb.cb6, b6);
			}
			b6->Release();
		}
	}
	if (g_atm.ok && g_frame > g_atm.frame + 600) g_atm.ok = false;
	ID3D11Buffer* b7 = nullptr;
	ctx->PSGetConstantBuffers(SHADE_VIEW_SLOT, 1, &b7);
	if (!b7) return;
	D3D11_BUFFER_DESC bd; b7->GetDesc(&bd);
	if (bd.ByteWidth < SHADE_OFF_OFFSET + 12 || bd.ByteWidth > 16384) { b7->Release(); return; }
	if (!rb.cb || rb.cb_size != bd.ByteWidth) {
		if (rb.cb) { rb.cb->Release(); rb.cb = nullptr; }
		D3D11_BUFFER_DESC sd{bd.ByteWidth, D3D11_USAGE_STAGING, 0, D3D11_CPU_ACCESS_READ, 0, 0};
		if (FAILED(g_dev->CreateBuffer(&sd, nullptr, &rb.cb))) { rb.cb = nullptr; b7->Release(); return; }
		rb.cb_size = bd.ByteWidth;
	}
	ctx->CopyResource(rb.cb, b7);
	b7->Release();
	rb.ids.clear(); rb.frac.clear(); rb.has_tex = false;
	ID3D11ShaderResourceView* v = nullptr;
	if (g_shvol.ok && !centres.empty() && g_atm.ok && g_atm.vol_shadow > 0.5) {
		ctx->PSGetShaderResources(SHADE_TEX_SLOT, 1, &v);
		if (!v && g_shade_srv && g_shade_srv_frame == g_frame) { v = g_shade_srv; v->AddRef(); }   // (not bound here: the scene's)
	}
	if (v) {
		ID3D11Resource* r = nullptr;
		v->GetResource(&r);
		D3D11_RESOURCE_DIMENSION dm = D3D11_RESOURCE_DIMENSION_UNKNOWN;
		if (r) r->GetType(&dm);
		if (r && dm == D3D11_RESOURCE_DIMENSION_TEXTURE3D) {
			D3D11_TEXTURE3D_DESC td; static_cast<ID3D11Texture3D*>(r)->GetDesc(&td);
			const bool rgba8 = td.Format == DXGI_FORMAT_R8G8B8A8_UNORM || td.Format == DXGI_FORMAT_R8G8B8A8_TYPELESS || td.Format == DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
			if (rgba8 && td.Width >= 2 && td.Height >= 2 && td.Depth >= 2) {
				if (!rb.tx || rb.fmt != td.Format) {
					if (rb.tx) { rb.tx->Release(); rb.tx = nullptr; }
					D3D11_TEXTURE3D_DESC sd{UINT(SHADE_MAX * 2), 2, 2, 1, td.Format, D3D11_USAGE_STAGING, 0, D3D11_CPU_ACCESS_READ, 0};
					if (FAILED(g_dev->CreateTexture3D(&sd, nullptr, &rb.tx))) rb.tx = nullptr;
					rb.fmt = td.Format;
				}
				for (auto& [id, c] : centres) {
					if (!rb.tx || int(rb.ids.size()) >= SHADE_MAX) break;
					const double u = (c.x - g_shvol.origin[0]) * g_shvol.scale[0] + g_shvol.off[0];
					const double h = (c.y - g_shvol.origin[1]) * g_shvol.scale[1] + g_shvol.off[1];
					const double w = (c.z - g_shvol.origin[2]) * g_shvol.scale[2] + g_shvol.off[2];
					if (h > 1.0) { g_shot_ao[id] = 1.0f; shade_set(id, 1.0, now_s, tau); continue; }   // above the clouds
					auto place = [](double t, UINT n, UINT& i0, float& f) {
						const double x = std::clamp(t, 0.0, 1.0) * n - 0.5;
						const double i = std::clamp(std::floor(x), 0.0, double(n - 2));
						i0 = UINT(i); f = float(std::clamp(x - i, 0.0, 1.0));
					};
					UINT ix, iy, iz; ShadeFrac f;
					place(u, td.Width, ix, f.x); place(w, td.Height, iy, f.y); place(h, td.Depth, iz, f.z);
					D3D11_BOX box{ix, iy, iz, ix + 2, iy + 2, iz + 2};
					ctx->CopySubresourceRegion(rb.tx, 0, UINT(rb.ids.size() * 2), 0, 0, r, 0, &box);
					rb.ids.push_back(id); rb.frac.push_back(f);
				}
				rb.has_tex = !rb.ids.empty();
			}
		}
		if (r) r->Release();
		v->Release();
	}
	rb.frame = g_frame; rb.pending = true;
	g_sh_i = (g_sh_i + 1) % 4;
}
// the shape budget for pile-ups (the project lead 2026-12-18: "do 1 and 2"; several B-1B wrecks at once: 3-4k tubes and
// 8k puffs, 2.8 million tile entries, every tile at the 4096 cap - 8-14 fps, and shapes silently dropped). When last
// frame's puff entries (each puff times the tiles it covers) are over shape_budget.max_puff_entries, a share of the
// smoke puffs is left out: each by a fixed draw from its own stable key (the same puffs every frame), faded over a band
// so none pops, and the ones kept carry the left-outs' density (average thickness kept). The share eases down fast
// and back up slowly, as the launch site's clouds do. Glowing puffs (fire) are never thinned; tubes (trails) not yet.
size_t g_whole_tubes = 0, g_whole_blobs = 0;   // shapes over the whole screen last frame (status)
bool g_half = false;            // our smoke drawn at half size (half_res, impacts_frame)
double g_order_lo = 0, g_order_hi = 0, g_order_t = -1.0;   // smoke in depth order: the bins' log-distance scale (eased)
bool g_order_on = false;
size_t g_imp_tiles_total = 0;   // tiles in last frame's grid
double g_keep = 1.0, g_keep_target = 1.0;          // the share of smoke puffs kept (eased) and what last frame wanted
size_t g_budget_blob_entries = 0, g_budget_tube_entries = 0, g_budget_thinned_last = 0;
std::atomic<size_t> g_budget_thinned{0};   // (counted on the workers)
double g_budget_t = -1.0;
struct ShapeBudgetCfg {
	bool on = true; double max_puff_entries = 600000, min_keep = 0.35, band = 0.15, down_s = 0.3, up_s = 2.0;
	explicit ShapeBudgetCfg(const mfx::Json& j)
	{
		const mfx::Json& b = j["shape_budget"];
		if (b.type != mfx::Json::Obj) return;
		on = b["enabled"].type == mfx::Json::Null || b["enabled"].b;
		max_puff_entries = std::max(1000.0, b["max_puff_entries"].d(max_puff_entries));
		min_keep = std::clamp(b["min_keep"].d(min_keep), 0.05, 1.0);
		band = std::clamp(b["band"].d(band), 0.01, 0.5);
		down_s = std::max(b["down_s"].d(down_s), 0.01); up_s = std::max(b["up_s"].d(up_s), 0.01);
	}
};
// after binning: what the next frame should keep (the entries were counted with this frame's share)
void shape_budget_measured(size_t blob_entries, size_t tube_entries, const mfx::CamView&)
{
	const ShapeBudgetCfg c(g_icfg);
	g_budget_blob_entries = blob_entries; g_budget_tube_entries = tube_entries;
	g_budget_thinned_last = g_budget_thinned.exchange(0);
	if (!c.on) { g_keep = g_keep_target = 1.0; return; }
	const double full = double(blob_entries) / std::max(g_keep, 1e-3);   // what all the puffs would have cost
	g_keep_target = full > c.max_puff_entries ? std::clamp(c.max_puff_entries / full, c.min_keep, 1.0) : 1.0;
	const double t = g_cam.t, dt = g_budget_t < 0 ? 0.0 : std::clamp(t - g_budget_t, 0.0, 0.5);
	g_budget_t = t;
	const double tau = g_keep_target < g_keep ? c.down_s : c.up_s;
	g_keep += (g_keep_target - g_keep) * (1.0 - std::exp(-dt / tau));
	if (g_keep > 0.999) g_keep = 1.0;
}
// a shot's smoke puffs thinned to this frame's share (before they join the frame)
void shape_budget_thin(mfx::Prims& P, uint64_t shot_id)
{
	if (g_keep >= 1.0 || P.blobs.empty()) return;
	const ShapeBudgetCfg c(g_icfg);
	if (!c.on) return;
	const double k = g_keep, h = 0.5 * c.band;
	size_t w = 0;
	for (size_t i = 0; i < P.blobs.size(); i++) {
		mfx::Blob& b = P.blobs[i];
		const bool glows = std::max({b.em.x, b.em.y, b.em.z}) > 1e-4;
		if (!glows) {
			uint64_t x = (shot_id * 0x9E3779B97F4A7C15ull) ^ (uint64_t(b.key) * 0xBF58476D1CE4E5B9ull) ^ uint64_t(b.slot);   // (splitmix64)
			x ^= x >> 30; x *= 0xBF58476D1CE4E5B9ull; x ^= x >> 27; x *= 0x94D049BB133111EBull; x ^= x >> 31;
			const double u = double(x >> 11) * (1.0 / 9007199254740992.0);
			// kept below k - h, gone above k + h, faded between (the kept share of the band averages one half)
			const double f = u <= k - h ? 1.0 : (u >= k + h ? 0.0 : 1.0 - mfx::smooth01(k - h, k + h, u));
			if (f <= 0.0) { g_budget_thinned++; continue; }
			b.rho *= f / k;   // (the kept carry the density of the left-out)
		}
		if (w != i) P.blobs[w] = b;
		w++;
	}
	P.blobs.resize(w);
}
void lag_tick(ID3D11DeviceContext* ctx, double t_used);   // (render lag, below)
bool main_exact_camera();
extern ID3D11Buffer* g_main_cam_cb;
extern double g_cam_err_max;
double g_cam_margin_used = 0;
extern double g_render_lag_s; extern size_t g_lag_n;
double g_cam_t_raw = 0, g_lag_applied_s = 0;   // the hook's camera time as sent; the shift applied to it this frame (s)
// draw at the sim time DCS draws (the project lead 2026-12-18: a missile followed at speed "engulfed by its own smoke";
// "slowing sim time moves the smoke to where it was supposed to be"): measured, the hook's camera is ~25 ms behind the frame
// DCS draws - at 800 m/s a chase camera has moved 20 m on, so every bit of smoke was placed 20 m forward. The camera and
// our time are carried on by the measured lag (render_lag), the camera along its own recent path
// a steady clock for our effects (the project lead 2026-12-18: the smoke "flashing in front of the missile and then behind it
// very rapidly", not the head taper - with it off too): the newest packet's time is a sim step later on some frames than
// others - packets do not arrive in step with frames - so a missile's trail head, carried to that time, jumped ~15 m ahead
// and back at 800 m/s. Our time now runs on with the frames' real time at the rate sim time is running (slow motion,
// pause: from the last half second of packets), pulled gently to the packets' times
double g_smooth_t = -1e30, g_smooth_wall = 0, g_smooth_err = 0;
double smooth_clock(double t_pkt)
{
	LARGE_INTEGER q, f; QueryPerformanceCounter(&q); QueryPerformanceFrequency(&f);
	const double wall = f.QuadPart ? double(q.QuadPart) / double(f.QuadPart) : 0.0;
	double rate = 1.0;
	if (g_cam_hist.size() >= 2) {   // sim seconds per real second over the last ~0.5 s of packets
		const CamHist& b = g_cam_hist.back();
		size_t i = g_cam_hist.size() - 1;
		while (i > 0 && b.wall - g_cam_hist[i - 1].wall < 0.5) i--;
		const CamHist& a = g_cam_hist[i];
		if (b.wall - a.wall > 0.05) rate = std::clamp((b.t - a.t) / (b.wall - a.wall), 0.0, 64.0);
	}
	const double pred = g_smooth_t + (wall - g_smooth_wall) * rate;
	g_smooth_err = t_pkt - pred;
	if (g_smooth_t < -1e29 || std::fabs(g_smooth_err) > 0.5) g_smooth_t = t_pkt;   // (start, pause, a jump: the packet's own)
	else g_smooth_t = pred + 0.1 * g_smooth_err;
	g_smooth_wall = wall;
	return g_smooth_t;
}
double g_dcs_time_off = 0; bool g_dcs_time_used = false;
uint64_t g_fb_frames = 0, g_fb_no_time = 0, g_fb_no_cam = 0;   // our frames since the status; of them, without DCS's frame time / its camera
// each flying missile's trail head, frame to frame, against where its own velocity says it should be (the project lead
// 2026-12-18: the smoke still "flashes" in front of and behind the missile with DCS's own frame time): the head's stray
std::unordered_map<uint64_t, std::pair<double, mfx::V3>> g_head_prev;   // trail air id -> (time, head) last frame
std::vector<double> g_head_jit;
void head_jitter_tick()
{
	const mfx::CfgRef<mfx::DamageCfg> mdc_ref(g_mcfg); const mfx::DamageCfg& mdc = *mdc_ref;
	for (const auto& sh : g_shots) {
		if (!sh.trail || !sh.trail->missile || sh.trail->ended || sh.trail->head_t < -1e8 || g_cam.t - sh.trail->head_t > 0.5) continue;
		const mfx::V3 h = mfx::head_pos(*sh.trail, g_cam.t, mdc);
		auto it = g_head_prev.find(sh.trail->air_id);
		if (it != g_head_prev.end()) {
			const double dt = g_cam.t - it->second.first;
			if (dt > 1e-4 && dt < 0.1) {
				const double e = mfx::len((h - it->second.second) - sh.trail->head_v * dt);
				g_head_jit.push_back(e);
				if (g_head_jit.size() > 240) g_head_jit.erase(g_head_jit.begin());
			}
		}
		g_head_prev[sh.trail->air_id] = {g_cam.t, h};
	}
	if (g_head_prev.size() > 64) g_head_prev.clear();
}
void apply_render_lag(mfx::Cam& c)
{
	g_cam_t_raw = c.t; g_lag_applied_s = 0; g_dcs_time_used = false;
	{   // DCS's own sim time of this frame (its per-frame constants): our effects' time, and the camera along the hook's path
		const mfx::Json& jd = g_icfg["render_lag"];
		const bool want = !(jd.type == mfx::Json::Obj && jd["dcs_time"].type != mfx::Json::Null && !jd["dcs_time"].b);
		g_dcs_time_off = g_dcs_time_frame == g_frame ? g_dcs_time - c.t : 0.0;
		if (want && g_dcs_time_frame == g_frame && std::fabs(g_dcs_time - c.t) < 1.0) {
			const double t = c.t + (g_dcs_time - c.t);
			if (g_cam_hist.size() >= 2) {   // the camera at that time: between the packets round it, or on from the last two
				size_t i = g_cam_hist.size() - 2;
				while (i > 0 && g_cam_hist[i].t > t) i--;
				const CamHist &a = g_cam_hist[i], &b = g_cam_hist[i + 1];
				if (b.t - a.t > 1e-6) { const double u = (t - a.t) / (b.t - a.t); for (int k = 0; k < 3; k++) c.pos[k] = a.p[k] + (b.p[k] - a.p[k]) * u; }
			}
			c.t = t;
			g_lag_applied_s = g_dcs_time_off;
			g_dcs_time_used = true;
			return;
		}
	}
	{
		const mfx::Json& jj = g_icfg["render_lag"];
		if (!(jj.type == mfx::Json::Obj && jj["smooth_clock"].type != mfx::Json::Null && !jj["smooth_clock"].b)) c.t = smooth_clock(c.t);
	}
	const mfx::Json& j = g_icfg["render_lag"];
	if (j.type == mfx::Json::Obj && j["enabled"].type != mfx::Json::Null && !j["enabled"].b) return;
	if (g_lag_n < 30 || g_cam_hist.size() < 2) return;
	const double dt = std::clamp(-g_render_lag_s, -j["max_s"].d(0.1), j["max_s"].d(0.1));
	const CamHist &a = g_cam_hist[g_cam_hist.size() - 2], &b = g_cam_hist.back();
	if (b.t - a.t <= 1e-4) return;
	for (int k = 0; k < 3; k++) c.pos[k] += (b.p[k] - a.p[k]) / (b.t - a.t) * dt;
	// the camera's position only, not our time (the project lead 2026-12-18, after the time moved too: "it's still drawn
	// inside its smoke"): what is late is the camera the hook reads - the missiles' own packets are current (0 ms old
	// mostly), and moving our time on carried every missile's trail head that much further ahead of it
	// (time_x: the share of the lag our own time follows - the missiles' packets are later than the camera's but not as late:
	// all of it put the smoke ahead of its missile, none of it behind; set by eye. shift_time true = 1, as before)
	const double tx = j["time_x"].type == mfx::Json::Num ? std::clamp(j["time_x"].d(0.0), 0.0, 1.0) : (j["shift_time"].type != mfx::Json::Null && j["shift_time"].b ? 1.0 : 0.0);
	c.t += dt * tx;
	g_lag_applied_s = dt;
}
bool impacts_frame(int stage)
{
	if (g_shots.empty() || g_imp_off || !g_icfg_ok || !g_dev || !g_last_queue || !g_last_sc) return false;
	mfx::CamView cv;
	// overlay stage: this frame's own main view (already written) and a fresh Lua camera; Present: the frame just done
	if (stage != 2 && !read_cam(g_cam)) return false;
	if (stage != 2) apply_render_lag(g_cam);
	if (stage != 2) head_jitter_tick();   // (how far each flying missile's trail head strays from a steady track, frame to frame)
	if (stage == 3 || stage == 4) { g_fb_frames++; if (!g_dcs_time_used) g_fb_no_time++; }
	if (!frame_camera(cv, stage != 2 ? g_main_proj : g_prev_main_proj)) return false;
	if ((stage == 3 || stage == 4) && g_depth_w && g_depth_h) { cv.W = int(g_depth_w); cv.H = int(g_depth_h); }   // the 3-D scene's size (smaller with an upscaler)
	LARGE_INTEGER t0, t1;
	QueryPerformanceCounter(&t0);
	// done, or from before a mission restart (model time went back: the shot would replay at its old place later)
	{   // damage trails: an aircraft that stopped reporting (gone, out of range) ends its trail; its smoke stays and fades.
		// A wreck's pieces fly on (on screen or not) and feed their own trails until they are down
		const mfx::CfgRef<mfx::DamageCfg> dc_ref(g_icfg); const mfx::DamageCfg& dc = *dc_ref;
		const mfx::CfgRef<mfx::WreckCfg> kc_ref(g_icfg); const mfx::WreckCfg& kc = *kc_ref;
		for (auto& s : g_shots)
			if (s.trail) {
				// (its smoke and fire take the wind at the height it has fallen to, as the missiles' trails do)
				if (s.wreck && g_wprof.ok(g_cam.t) && !s.wreck->bodies.empty()) s.wreck->wind = g_wprof.at(s.wreck->bodies[0].p.y);
				if (s.wreck) mfx::advance(*s.wreck, g_cam.t, kc, dc);
				if (!s.wreck && !s.trail->ended && g_cam.t - s.trail->last_pkt_t > 2.0) s.trail->ended = true;
				s.sim.life_max = s.trail->done_t(s.trail->missile ? (*mfx::CfgRef<mfx::DamageCfg>(g_mcfg)) : dc) - s.t0;
				if (s.wreck && s.body == 0) s.sim.life_max = std::max({s.sim.life_max, s.wreck->fb_end - s.t0 + 0.5, s.wreck->crash_end(kc) - s.t0});
			}
	}
	g_shots.erase(std::remove_if(g_shots.begin(), g_shots.end(), [](const ActiveShot& s) { return g_cam.t - s.t0 > s.sim.life_max || g_cam.t - s.t0 < -1.0; }), g_shots.end());
	if (g_shots.empty()) return false;
	mfx::Prims all;
	const mfx::Light light_new(g_icfg), light_classic(g_icfg_classic_ok ? g_icfg_classic : g_icfg), light_missile(g_mcfg.type == mfx::Json::Obj ? g_mcfg : g_icfg);
	size_t offscreen = 0;
	// lighting changes slowly: whole shots are relit on the worker (fresh smoke every 4th frame, older smoke every 8th /
	// 16th, at most light_budget_blobs puffs per job, one job at a time), each puff's colour reused by its stable slot in
	// between. Only a new burst, and any puff without a colour yet, is lit here on the frame thread.
	const size_t budget = size_t(g_icfg["light_budget_blobs"].d(800));
	size_t spent = 0;
	const size_t nshots = g_shots.size();
	if (!g_haze_dbg.empty()) g_haze_dbg_last = g_haze_dbg;
	g_haze_dbg.clear();
	std::vector<mfx::Prims> per(nshots);
	std::vector<char> vis(nshots, 0);
	const bool shade_on = g_icfg["cloud_shadow"].type == mfx::Json::Null ? true : g_icfg["cloud_shadow"].b;
	const bool haze_on = g_icfg["haze"].type == mfx::Json::Null ? true : g_icfg["haze"].b;
	// the game's haze for this frame (lit by the un-shadowed sun and sky, as the game lights its own haze)
	auto make_haze = [&](const mfx::Light&) {
		mfx::Haze h;
		if (!haze_on || !g_atm.ok) return h;
		const double kR = g_atm.HR < 100 ? 1e-3 : 1.0, kM = g_atm.HM < 100 ? 1e-3 : 1.0;   // km or m in the constants
		const double per_m = 1e-3;   // coefficients are per km
		h.on = true;
		h.bR = mfx::V3(g_atm.bR[0], g_atm.bR[1], g_atm.bR[2]) * per_m;
		h.bMe = mfx::V3(g_atm.bMe[0], g_atm.bMe[1], g_atm.bMe[2]) * per_m;
		h.HR = g_atm.HR / kR; h.HM = g_atm.HM / kM;
		if (g_atm.fog_dens > 0 && g_atm.fog_vis_km > 0 && g_atm.fog_layer > 0) { h.fog_k = 3.912 / (g_atm.fog_vis_km * 1000.0); h.fog_top = g_atm.fog_layer; }
		h.cam = mfx::V3(g_cam.pos[0], g_cam.pos[1], g_cam.pos[2]);
		h.exposure = g_exposure;
		h.gain = g_icfg["haze_gain"].d(1.0);
		h.prepare();
		return h;
	};
	const mfx::Haze haze_new = make_haze(light_new), haze_classic = make_haze(light_classic);
	const double shade_k = std::clamp(g_icfg["cloud_shadow_strength"].d(1.0), 0.0, 1.0), shade_sky = std::clamp(g_icfg["cloud_shadow_sky"].d(0.3), 0.0, 1.0);
	const mfx::WakeCfg wc(g_icfg);
	const bool wake_on = wc.on;
	if (wake_on) g_wake.prune(g_cam.t, wc);
	const mfx::PairMap* pm = wake_on ? g_pairmap.get() : nullptr;
	const double wake_grow = wc.max_disp_m;   // the furthest any smoke is moved
	g_wake_ms = 0;
	launch_site_keep();
	// each trail's points along it (trail_occlusion.hpp), once per frame: its cloud occlusion probes and where the clouds'
	// shadow on it is read; sun_at: the shadow readings at them that are in (a trail's pieces lit by their own stretch's)
	std::vector<std::vector<mfx::TrailAnchor>> anch(nshots);
	std::vector<std::vector<mfx::AnchorT>> sun_at(nshots), ao_at(nshots);   // (ao_at: the clouds' AO at the same points)
	// a missile's trail shaded as the game shades its ground and dust (the project lead 2026-12-18, "give the missile
	// trails the same shadow"): its sun by the full shadow, its sky light by the clouds' AO (cloud_shadow_ao)
	const double msl_sun_k = std::clamp(g_icfg["cloud_shadow_ao"]["missile_sun"].d(1.0), 0.0, 1.0);
	const double msl_ao_k = std::clamp(g_icfg["cloud_shadow_ao"]["missile"].d(1.0), 0.0, 1.0);
	// and every other smoke - bursts, wrecks, damage trails - the same (the project lead 2026-12-18: "give the bursts and
	// wreck smoke the same shadow")
	const double smoke_sun_k = std::clamp(g_icfg["cloud_shadow_ao"]["smoke_sun"].d(1.0), 0.0, 1.0);
	const double smoke_ao_k = std::clamp(g_icfg["cloud_shadow_ao"]["smoke"].d(1.0), 0.0, 1.0);
	// but an explosion's cloud as it was before (the project lead 2026-12-18: "revert the shadowed explosive cloud to its
	// earlier value"): 0.85 of the shadow on its sun, no AO, the flat fill light under a cloud
	const double burst_sun_k = std::clamp(g_icfg["cloud_shadow_ao"]["burst_sun"].d(0.85), 0.0, 1.0);
	const double burst_ao_k = std::clamp(g_icfg["cloud_shadow_ao"]["burst"].d(0.0), 0.0, 1.0);
	const double burst_overcast = std::clamp(g_icfg["cloud_shadow_ao"]["burst_overcast"].d(0.35), 0.0, 2.0);
	// a launch cloud's fill light under a cloud (light.overcast_light: the lost sun given back flat; the game's ground gets
	// none, and with it shadowed dust stayed at ~60% of its sunlit light - the project lead 2026-12-18: a site "in deep
	// shadow that is still being rendered as bright as the others")
	const double launch_overcast = std::clamp(g_icfg["cloud_shadow_ao"]["launch_overcast"].d(0.0), 0.0, 2.0);
	const double launch_grey = std::clamp(g_icfg["cloud_shadow_ao"]["launch_overcast_grey"].d(0.0), 0.0, 1.0);
	const bool occl_want = cloud_occlusion_wanted();
	const bool trail_shadow = g_icfg["cloud_shadow_trail"].type == mfx::Json::Null || g_icfg["cloud_shadow_trail"].b;
	const double trail_spacing = g_icfg["cloud_probe_trail_px"].d(40);
	const int trail_max = std::clamp(int(g_icfg["cloud_probe_trail_max"].d(10)), 1, 32);
	LARGE_INTEGER qa; QueryPerformanceCounter(&qa);
	const double anch_now_s = g_qpf.QuadPart ? double(qa.QuadPart) / double(g_qpf.QuadPart) : 0.0;
	// each shot's shapes on the workers (shots are independent: what they read is not written during this, and each
	// writes only its own per / vis / anch / sun_at entry, its own trail's probe stride and its own cloud shade)
	g_pool.start(std::clamp(int(g_icfg["shape_threads"].d(3)), 0, 15));
	static std::vector<std::vector<const mfx::WakeEl*>> wake_scr;
	std::vector<double> wake_ms_w(size_t(g_pool.size()) + 1, 0.0);
	wake_scr.resize(size_t(g_pool.size()) + 1);
	std::atomic<size_t> offscreen_n{0};
	const bool pod_vis = pod_recent();
	const mfx::CamView pod_cv = g_pod_cv_last;
	// every motor burning now: each lights the smoke round it, other shots' too (missile_smoke.hpp motor_light) -
	// launch clouds, other trails, bursts, wrecks' smoke it flies through (night only, as its own light)
	const mfx::CfgRef<mfx::MotorSmokeCfg> motor_mc_ref(g_icfg); const mfx::MotorSmokeCfg& motor_mc = *motor_mc_ref;
	const mfx::CfgRef<mfx::DamageCfg> motor_dc_ref(g_mcfg); const mfx::DamageCfg& motor_dc = *motor_dc_ref;
	const mfx::Json& mlj = g_icfg["missile_smoke"]["motor_light"];
	const double others_reach = mlj["others_reach_x"].d(2.0);
	std::vector<mfx::MotorLight> motors;
	for (auto it = g_motor_lights.begin(); it != g_motor_lights.end();) {
		if (!(g_cam.t - it->second.t <= 2.0 && g_cam.t >= it->second.t - 1.0)) { it = g_motor_lights.erase(it); continue; }   // (out, gone, or a restarted mission)
		if (motor_mc.light_glow > 0 && mfx::motor_burning(it->second, g_cam.t, motor_mc)) motors.push_back(it->second);
		++it;
	}
	g_motors_lit = motors.size();
	const std::function<void(size_t, int)> shot_shapes = [&](size_t si, int wid) {
		auto& s = g_shots[si];
		auto& wake_scratch = wake_scr[size_t(wid)];
		const mfx::Json& cfg = s.classic ? g_icfg_classic : g_icfg;
		// off-screen shots cost nothing: no primitives, lighting or binning (their colours are kept). A wake can carry
		// smoke out of its box: where one reaches it, the box grows by that much first
		double shot_px_angle = 2.0 * cv.tan_v / std::max(cv.H, 1);   // one pixel's angle where it is seen best (zoomed pod: finer)
		{
			mfx::V3 lo, hi;
			if (s.trail) {
				mfx::trail_bounds(*s.trail, g_cam.t, s.trail->missile ? g_mcfg : cfg, lo, hi);
				if (s.wreck) { const mfx::CfgRef<mfx::WreckCfg> kcb_ref(g_icfg); const mfx::WreckCfg& kcb = *kcb_ref; mfx::fireball_bounds(*s.wreck, g_cam.t, kcb, lo, hi); mfx::debris_bounds(*s.wreck, s.body, g_cam.t, kcb, lo, hi); }
			} else if (s.launch) mfx::launch_bounds(*s.launch, g_cam.t, (*mfx::CfgRef<mfx::LaunchCfg>(g_icfg)).scaled(s.launch->k), lo, hi);
			else mfx::shot_bounds(s.sim, g_cam.t - s.t0, lo, hi);
			if (wake_on && !g_wake.air.empty() && (s.wreck || !wc.wrecks_only)) {
				g_wake.candidates(lo, hi, g_cam.t, wake_scratch);
				if (!wake_scratch.empty()) { const mfx::V3 m(wake_grow, wake_grow, wake_grow); lo = lo - m; hi = hi + m; }
			}
			double r[4];
			const bool in_main = mfx::screen_rect(cv, (lo + hi) * 0.5 - cv.pos, (hi - lo) * 0.5, r);
			const bool in_pod = pod_vis && mfx::screen_rect(pod_cv, (lo + hi) * 0.5 - pod_cv.pos, (hi - lo) * 0.5, r);
			if (!in_main && !in_pod) { offscreen_n++; return; }   // (nor in the pod's view)
			if (in_pod) shot_px_angle = in_main ? std::min(shot_px_angle, 2.0 * pod_cv.tan_v / std::max(pod_cv.H, 1)) : 2.0 * pod_cv.tan_v / std::max(pod_cv.H, 1);
			// its level of detail by its size on the screen - the bigger of the main view's and the pod's (a burst 80 km off
			// is a dot in one and fills the other) - eased so a zoom or a turn splits and merges puffs over lod_ease_s
			// instead of popping (the project lead 2026-12-18: "LODs that switch dynamically and without popin")
			{
				const mfx::V3 c = (lo + hi) * 0.5;
				const double rad = 0.5 * mfx::len(hi - lo);
				double px = 0;
				if (in_main) px = std::max(px, rad / std::max(mfx::len(c - cv.pos), 1.0) * (cv.H * 0.5 / cv.tan_v));
				if (in_pod) px = std::max(px, rad / std::max(mfx::len(c - pod_cv.pos), 1.0) * (pod_cv.H * 0.5 / pod_cv.tan_v));
				const mfx::Json& lj = g_icfg["view_lod"];
				const bool on = lj.type != mfx::Json::Obj || lj["enabled"].type == mfx::Json::Null || lj["enabled"].b;
				const double full = std::max(lj["full_px"].d(120.0), 1.0), lo_k = std::clamp(lj["min"].d(0.02), 0.0, 1.0);
				const double want = on ? std::clamp(px / full, lo_k, 1.0) : 1.0;
				const double dt = std::clamp(g_cam.t - s.detail_t, 0.0, 1.0);
				s.detail = s.detail < 0 ? want : s.detail + (want - s.detail) * (1.0 - std::exp(-dt / std::max(lj["ease_s"].d(0.4), 0.01)));
				s.detail_t = g_cam.t;
				s.sim.view_lod = s.detail;
				// (the nearest of its box to whoever sees it, as they see it)
				{ const mfx::V3 e = (hi - lo) * 0.5, off = c - cv.pos; const double near_d = std::max(mfx::len(mfx::V3(std::max(std::fabs(off.x) - e.x, 0.0), std::max(std::fabs(off.y) - e.y, 0.0), std::max(std::fabs(off.z) - e.z, 0.0))), 1.0); s.sim.pixel_m = near_d * shot_px_angle; }
			}
		}
		if (s.trail && !s.trail->s.empty() && (occl_want || shade_on))
		{
			const mfx::CfgRef<mfx::DamageCfg> tdc_ref(s.trail->missile ? g_mcfg : g_icfg); const mfx::DamageCfg& tdc = *tdc_ref;
			anch[si] = mfx::trail_probe_anchors(*s.trail, g_cam.t, tdc, cv, trail_spacing, trail_max);
			if (occl_want) {   // finer where the cloud's edge is
				const uint64_t sid = s.id;
				mfx::trail_refine(*s.trail, g_cam.t, tdc, anch[si], [&](uint64_t seg) { auto it = g_shot_T.find({sid, seg}); return it == g_shot_T.end() ? -1.0 : double(it->second); },
				                  g_icfg["cloud_probe_edge_jump"].d(0.25), 4, int(g_icfg["cloud_probe_edge_max"].d(12)));
			}
		}
		{   // the clouds' shadow on this burst (a trail: on each stretch of it, at its points; a wreck's fire and pieces
			// ride the wreck, so a wreck stays lit as one)
			double sh = 1.0;
			const bool vol = shade_on && g_atm.ok && g_atm.vol_shadow > 0.5;
			if (vol && trail_shadow && s.trail && !s.wreck)
				for (auto& a : anch[si]) {
					auto it = g_shot_sun.find({s.id, a.seg});
					auto at = g_shot_sun_at.find({s.id, a.seg});
					if (it != g_shot_sun.end() && at != g_shot_sun_at.end()) {
						sun_at[si].push_back({a.p, double(it->second)});   // (any age, as the probes')
						auto ia = g_shot_ao.find({s.id, a.seg});
						ao_at[si].push_back({a.p, ia != g_shot_ao.end() ? double(ia->second) : 1.0});
					}
				}
			if (vol && sun_at[si].empty()) { auto it = g_shot_sun.find({s.id, 0}); if (it != g_shot_sun.end()) sh = it->second; }
			s.sim.sun_shade = 1.0 - shade_k * (1.0 - sh); s.sim.sky_shade = 1.0 - shade_sky * (1.0 - sh);   // (1 when each piece has its own)
			const bool burst = !s.trail && !s.wreck && !s.launch;   // an explosion's cloud
			if (burst) {
				s.sim.sun_shade = 1.0 - burst_sun_k * (1.0 - sh);
				s.sim.overcast = burst_overcast;
				if (vol) { auto ia = g_shot_ao.find({s.id, 0}); if (ia != g_shot_ao.end()) s.sim.sky_shade = std::min(s.sim.sky_shade, 1.0 - burst_ao_k * (1.0 - double(ia->second))); }
			}
			else if (vol && !s.launch && sun_at[si].empty()) {   // a wreck, or a trail lit as one: as the game shades its ground
				const bool msl = s.trail && s.trail->missile && !s.wreck;
				s.sim.sun_shade = std::min(s.sim.sun_shade, 1.0 - (msl ? msl_sun_k : smoke_sun_k) * (1.0 - sh));
				auto ia = g_shot_ao.find({s.id, 0});
				if (ia != g_shot_ao.end()) s.sim.sky_shade = std::min(s.sim.sky_shade, 1.0 - (msl ? msl_ao_k : smoke_ao_k) * (1.0 - double(ia->second)));
			}
			if (s.launch && vol) {   // a launch site's dust and smoke, on the ground: its sky light dimmed by the clouds' AO
				// there, as the game dims its own ground and dust (the project lead 2026-12-18: "the dust around the launch
				// sites looks like it's glowing. it needs to respect the shadow for where it is")
				// and its sun by the full shadow, as the game shades the ground it lies on (cloud_shadow_strength leaves
				// 15% of the sun on smoke in full shadow: on ground-level dust that read as a glow - measured 2026-12-18,
				// sites in shadow at sun 0.00-0.20 drawn at x0.15-0.32 of the sun)
				const double sun_k = std::clamp(g_icfg["cloud_shadow_ao"]["launch_sun"].d(1.0), 0.0, 1.0);
				s.sim.sun_shade = std::min(s.sim.sun_shade, 1.0 - sun_k * (1.0 - sh));
				auto ia = g_shot_ao.find({s.id, 0});
				const double ao_k = std::clamp(g_icfg["cloud_shadow_ao"]["launch"].d(1.0), 0.0, 1.0);
				if (ia != g_shot_ao.end()) s.sim.sky_shade = std::min(s.sim.sky_shade, 1.0 - ao_k * (1.0 - double(ia->second)));
				if (!s.launch_said && g_cam.t - s.t0 > 3.0 && g_shot_sun.count({s.id, 0})) {
					s.launch_said = true;
					static std::mutex said_mx;   // (shot_shapes runs on the pool)
					std::lock_guard<std::mutex> lk(said_mx);
					const mfx::V3& q = s.launch->p0;   // (where in the clouds' shadow volume: 0..1 inside it on each axis)
					logf("launch cloud #%llu at %.0f %.0f (%.0f m): sun %.2f, cloud AO %.2f -> sun x%.2f, sky x%.2f; volume u %.3f w %.3f h %.3f (h at 2 km %.3f)", (unsigned long long)s.id, q.x, q.z, q.y,
					     sh, ia != g_shot_ao.end() ? double(ia->second) : -1.0, s.sim.sun_shade, s.sim.sky_shade,
					     (q.x - g_shvol.origin[0]) * g_shvol.scale[0] + g_shvol.off[0], (q.z - g_shvol.origin[2]) * g_shvol.scale[2] + g_shvol.off[2],
					     (q.y - g_shvol.origin[1]) * g_shvol.scale[1] + g_shvol.off[1], (2000.0 - g_shvol.origin[1]) * g_shvol.scale[1] + g_shvol.off[1]);
				}
			}
		}
		if (s.launch) {   // a ground launch's cloud
			per[si] = mfx::Prims{};
			mfx::Light fl(*mfx::CfgRef<mfx::Light>(g_icfg));
			fl.overcast = launch_overcast; fl.overcast_grey = launch_grey;   // (no cloud fill light, the sky's colour kept: shaded as the ground under it)
			fl.shade(s.sim.sun_shade, s.sim.sky_shade);
			const bool nz = mfx::frame_settings(per[si], g_icfg, fl);
			mfx::launch_primitives(*s.launch, g_cam.t, (*mfx::CfgRef<mfx::LaunchCfg>(g_icfg)).scaled(s.launch->k), fl, per[si], nz);
			mfx::launch_debris(*s.launch, g_cam.t, (*mfx::CfgRef<mfx::LaunchCfg>(g_icfg)).scaled(s.launch->k), fl, per[si], cv.pos, 2.0 * cv.tan_v / std::max(cv.H, 1));
			// lit by its own missile's motor while it burns, by distance from the nozzle - as the trail is (the project lead
			// 2026-12-18: "make its illumination come from the missile itself, not a hardcoded value")
			// (and every other burning motor near it: others_reach_x; 0 = its own only)
			for (const auto& M : motors)
				if (M.id == s.launch->id || others_reach > 0) mfx::motor_light(M, g_cam.t, motor_mc, motor_dc, per[si], M.id == s.launch->id ? 2.5 : others_reach);
		} else
		if (s.trail) {
			mfx::TrailShade ts = s.trail->missile ? mfx::TrailShade{sun_at[si].empty() ? nullptr : &sun_at[si], std::max(shade_k, msl_sun_k), shade_sky, &ao_at[si], msl_ao_k}
			                                      : mfx::TrailShade{sun_at[si].empty() ? nullptr : &sun_at[si], std::max(shade_k, smoke_sun_k), shade_sky, &ao_at[si], smoke_ao_k};
			ts.cam = cv.pos; ts.px = shot_px_angle;   // (its puffs by their size on the screen: the main view's, or the pod's when it sees it)
			per[si] = mfx::trail_primitives(*s.trail, g_cam.t, s.trail->missile ? g_mcfg : g_icfg, s.sim.sun_shade, s.sim.sky_shade, ts);
		} else per[si] = mfx::primitives(s.sim, g_cam.t - s.t0, cfg, 0);
		if (s.trail && s.trail->missile) mfx::motor_light(*s.trail, g_cam.t, motor_mc, motor_dc, per[si]);   // the burning motor lighting its smoke
		if (!s.launch && others_reach > 0)   // other burning motors lighting this smoke as they pass through or near it
			for (const auto& M : motors)
				if (!(s.trail && s.trail->missile && s.trail->air_id == M.id)) mfx::motor_light(M, g_cam.t, motor_mc, motor_dc, per[si], others_reach);

		// aircraft wakes move a wreck's trail of smoke and fire (wing-tip vortices, rotor downwash) - other aircraft's,
		// never its own; the fireball and the flames on the airframe ride the wreck and are added after
		if (wake_on && pm && (s.wreck || !wc.wrecks_only)) {
			LARGE_INTEGER w0, w1;
			QueryPerformanceCounter(&w0);
			g_wake.displace(per[si], g_cam.t, wc, *pm, wake_scratch, s.wreck ? uint64_t(s.wreck->id) : 0);
			QueryPerformanceCounter(&w1);
			wake_ms_w[size_t(wid)] += 1000.0 * double(w1.QuadPart - w0.QuadPart) / double(g_qpf.QuadPart);
		}
		if (s.wreck && s.body == 0) {   // the fuel fireball riding the wreck
			mfx::Light fl(*mfx::CfgRef<mfx::Light>(g_icfg));
			fl.shade(s.sim.sun_shade, s.sim.sky_shade);
			const bool nz = per[si].nz.on > 0.5 || mfx::frame_settings(per[si], g_icfg, fl);   // (an empty trail set none)
			mfx::fireball_primitives(*s.wreck, g_cam.t, (*mfx::CfgRef<mfx::WreckCfg>(g_icfg)), fl, per[si], nz);
			mfx::crash_primitives(*s.wreck, g_cam.t, (*mfx::CfgRef<mfx::WreckCfg>(g_icfg)), fl, per[si], nz);   // down: the crash-site fire
			mfx::crash_smoke_primitives(*s.wreck, g_cam.t, (*mfx::CfgRef<mfx::WreckCfg>(g_icfg)), (*mfx::CfgRef<mfx::DamageCfg>(g_icfg)), fl, per[si], nz);   // and its smoke
		}
		if (s.wreck) {   // each piece burning as it falls
			mfx::Light fl(*mfx::CfgRef<mfx::Light>(g_icfg));
			fl.shade(s.sim.sun_shade, s.sim.sky_shade);
			const bool nz = per[si].nz.on > 0.5 || mfx::frame_settings(per[si], g_icfg, fl);
			mfx::burning_primitives(*s.wreck, s.body, g_cam.t, (*mfx::CfgRef<mfx::WreckCfg>(g_icfg)), fl, per[si], nz);
			const mfx::CfgRef<mfx::WreckCfg> kcf_ref(g_icfg); const mfx::WreckCfg& kcf = *kcf_ref;
			mfx::debris_primitives(*s.wreck, s.body, g_cam.t, kcf, &fl, per[si]);   // streamers, sparks
			mfx::fire_light(per[si], kcf.fire_light_k);   // the fire lighting the smoke round it
		}
		vis[si] = 1;
	};
	g_pool.parallel_for(nshots, shot_shapes);
	offscreen += offscreen_n.load();
	for (double w : wake_ms_w) g_wake_ms += w;
	if ((shade_on || haze_on) && (stage == 3 || stage == 4) && g_last_queue) {
		std::vector<std::pair<uint64_t, mfx::V3>> centres;
		for (size_t si = 0; si < nshots; si++) {
			if (!vis[si]) continue;
			mfx::V3 c(0, 0, 0);
			double w = 0;
			for (auto& b : per[si].blobs) { c = c + b.c * b.rho; w += b.rho; }
			// (a trail far away is its tube alone, its puffs handed over: with no centre it got no haze and no cloud shadow,
			// and stood out dark against the hazed scene - the project lead 2026-12-20: "giant black blobs at a distance")
			if (w <= 0 && g_shots[si].trail) for (auto& t : per[si].tubes) { const double k = t.rho * t.s * mfx::len(t.b - t.a); c = c + (t.a + t.b) * (0.5 * k); w += k; }
			if (w > 0) centres.push_back({g_shots[si].id, c * (1.0 / w)});
		}
		// the haze-colour rings: just outside each burst's cloud on screen
		g_haze_rings.clear(); g_haze_ring_w = cv.W; g_haze_ring_h = cv.H;
		for (auto& [id, c] : centres) {
			for (size_t si = 0; si < nshots; si++) {
				if (!vis[si] || g_shots[si].id != id) continue;
				double rm = 0;
				for (auto& b : per[si].blobs) rm = std::max(rm, mfx::len(b.c - c) + 1.0 / std::sqrt(std::max(mfx::sym3_min_eig(b.M), 1e-9)));
				if (per[si].blobs.empty()) for (auto& t : per[si].tubes) rm = std::max(rm, std::max(mfx::len(t.a - c), mfx::len(t.b - c)) + t.s);
				const mfx::V3 d = c - cv.pos;
				const double z = mfx::dot(d, cv.fwd);
				if (z < 1.0) break;
				const double fx = cv.W * 0.5 / cv.tan_h;
				const double x = cv.W * 0.5 + mfx::dot(d, cv.right) / z * fx, y = cv.H * 0.5 - mfx::dot(d, cv.up) / z * (cv.H * 0.5 / cv.tan_v);
				const double r = std::clamp(1.4 * rm / z * fx + 4.0, 6.0, 0.3 * cv.H);
				// the horizon in this burst's column: where the view ray rises 0.6 degrees (two refinements)
				const double nx = 2.0 * x / cv.W - 1.0;
				double ny = 0;
				bool hz_ok = cv.up.y > 0.2;
				for (int it = 0; it < 3 && hz_ok; it++) {
					const mfx::V3 ray = cv.fwd + cv.right * (nx * cv.tan_h) + cv.up * (ny * cv.tan_v);
					const double want = 0.0105 * mfx::len(ray);
					ny += (want - ray.y) / (cv.up.y * cv.tan_v);
				}
				const double hy = cv.H * 0.5 * (1.0 - ny);
				if (g_icfg["haze_light"].str == "horizon" && hz_ok && hy > 12 && hy < cv.H - 4 && x > 50 && x < cv.W - 50) g_haze_rings.push_back({id, x, hy, r, true});
				else g_haze_rings.push_back({id, x, y, r, false});
				break;
			}
		}
		std::vector<std::pair<ProbeKey, mfx::V3>> shade_pts, shade_trail;
		for (auto& [id, c] : centres) {
			bool along = false;
			for (size_t si = 0; si < nshots; si++)
				if (g_shots[si].id == id) { along = trail_shadow && g_shots[si].trail && !g_shots[si].wreck && !anch[si].empty(); if (along) for (auto& a : anch[si]) shade_trail.push_back({{id, a.seg}, a.p}); break; }
			if (!along) shade_pts.push_back({{id, 0}, c});
		}
		if (!shade_trail.empty() && shade_pts.size() < size_t(SHADE_MAX)) {   // (thinned evenly when they do not all fit)
			const size_t room = size_t(SHADE_MAX) - shade_pts.size(), step = (shade_trail.size() + room - 1) / room;
			const size_t off = size_t(g_frame / uint64_t(std::max(1, int(g_icfg["cloud_shadow_every"].d(6))))) % step;   // (in turn, as the probes)
			for (size_t i = off; i < shade_trail.size() && shade_pts.size() < size_t(SHADE_MAX); i += step) shade_pts.push_back(shade_trail[i]);
		}
		cloud_shade_tick(reinterpret_cast<ID3D11DeviceContext*>(g_last_queue->get_immediate_command_list()->get_native()), shade_pts);
	}
	if (g_shot_haze.size() > 64) {   // drop bursts that are gone
		for (auto it = g_shot_haze.begin(); it != g_shot_haze.end();) {
			bool live = false;
			for (auto& sh : g_shots) live |= sh.id == it->first;
			it = live ? std::next(it) : g_shot_haze.erase(it);
		}
	}
	if (!shade_on) { g_shot_sun.clear(); g_shot_sun_at.clear(); g_shot_ao.clear(); }
	else if (g_shot_sun.size() > 96) {   // drop the readings of bursts that are gone, and of trail points not read for a while
		for (auto it = g_shot_sun.begin(); it != g_shot_sun.end();) {
			bool live = false;
			for (auto& sh : g_shots) live |= sh.id == it->first.first;
			auto at = g_shot_sun_at.find(it->first);
			if (live && it->first.second != 0 && (at == g_shot_sun_at.end() || anch_now_s - at->second > 10.0)) live = false;
			if (!live && at != g_shot_sun_at.end()) g_shot_sun_at.erase(at);
			if (!live) g_shot_ao.erase(it->first);
			it = live ? std::next(it) : g_shot_sun.erase(it);
		}
	}
	LARGE_INTEGER tp; QueryPerformanceCounter(&tp);
	auto store = [](ActiveShot& s, uint32_t slot, const mfx::V3& c) {
		if (slot == 0xffffffffu) return;
		if (slot >= s.slot_col.size()) { s.slot_col.resize(slot + 1); s.slot_ok.resize(slot + 1, 0); }
		s.slot_col[slot] = c; s.slot_ok[slot] = 1;
	};
	// colours from the worker's last job
	LARGE_INTEGER q0, q1; QueryPerformanceCounter(&q0);
	g_lw.start();
	{
		std::vector<LightResult> res;
		if (g_lw.take(res))
			for (auto& r : res)
				for (auto& s : g_shots)
					if (s.id == r.id) { for (auto& [slot, c] : r.cols) store(s, slot, c); break; }
	}
	const bool worker_free = g_lw.idle();
	QueryPerformanceCounter(&q1);
	g_light_take_ms = 1000.0 * double(q1.QuadPart - q0.QuadPart) / double(g_qpf.QuadPart);
	std::vector<LightItem> job;
	size_t queued = 0;
	// in turn: which shots go to the lighting worker (the round-robin and its budget); then each shot's own lighting here
	// - a new burst all of it, else its puffs without a colour yet - and its colours, on the shape workers
	std::vector<mfx::Light> light_of(nshots, light_new);
	std::vector<char> light_new_shot(nshots, 0);
	for (size_t k = 0; k < nshots; k++) {
		const size_t si = (g_light_rr + k) % nshots;
		if (!vis[si]) continue;
		auto& s = g_shots[si];
		auto& P = per[si];
		mfx::Light light = s.classic ? light_classic : (s.trail && s.trail->missile ? light_missile : light_new);   // (a missile's motor smoke: its own)
		if (s.launch) { light.overcast = launch_overcast; light.overcast_grey = launch_grey; }
		else if (s.sim.overcast >= 0) light.overcast = s.sim.overcast;   // (an explosion's cloud: its own fill)
		light.shade(s.sim.sun_shade, s.sim.sky_shade);   // under a cloud
		light_of[si] = light;
		if (s.lit_frame == 0) {   // a new burst: lit now (below), so it never shows unlit
			light_new_shot[si] = 1;
			s.lit_frame = g_frame;
		} else {
			const double age = g_cam.t - s.t0;
			const uint64_t every = age < 2.0 ? 4 : (age < 10.0 ? 8 : 16);
			if (worker_free && g_frame - s.lit_frame >= every && (queued == 0 || queued + P.blobs.size() <= budget)) {
				job.push_back({s.id, P.blobs, P.occ, light});
				queued += P.blobs.size();
				s.lit_frame = g_frame;
			}
		}
	}
	std::atomic<size_t> spent_n{0};
	const std::function<void(size_t, int)> shot_light = [&](size_t si, int) {
		if (!vis[si]) return;
		auto& s = g_shots[si];
		auto& P = per[si];
		if (light_new_shot[si]) {
			mfx::light_blobs(P.blobs, light_of[si], 1, 0, &P.occ);
			for (auto& b : P.blobs) store(s, b.slot, b.col);
			spent_n += P.blobs.size();
		} else {
			// puffs without a colour yet (normally none: slots are stable). Not those with no slot at all: their colour
			// here could never be kept (store and the copy below go by slot), so they keep the one they were made with -
			// yet ~250 of them were lit every frame for nothing, each shadowing the others (1.4 ms, measured 2026-12-18)
			std::vector<mfx::Blob> fresh;
			for (auto& b : P.blobs) if (b.slot != 0xffffffffu && (b.slot >= s.slot_ok.size() || !s.slot_ok[b.slot])) fresh.push_back(b);
			if (!fresh.empty()) {
				mfx::light_blobs(fresh, light_of[si], 1, 0, &P.occ);
				for (auto& b : fresh) store(s, b.slot, b.col);
				spent_n += fresh.size();
			}
		}
		for (auto& b : P.blobs) if (b.slot < s.slot_ok.size() && s.slot_ok[b.slot]) b.col = s.slot_col[b.slot];
	};
	g_pool.parallel_for(nshots, shot_light);
	spent += spent_n.load();
	if (!job.empty()) {
		g_light_async_puffs = queued;
		QueryPerformanceCounter(&q0);
		g_lw.submit(std::move(job));
		QueryPerformanceCounter(&q1);
		g_light_submit_ms = 1000.0 * double(q1.QuadPart - q0.QuadPart) / double(g_qpf.QuadPart);
	} else {
		g_light_submit_ms = 0;
	}
	if (nshots) g_light_rr = (g_light_rr + 1) % nshots;
	LARGE_INTEGER tl; QueryPerformanceCounter(&tl);
	// cloud occlusion: each burst's probe for the next frame (at its smoke's density-weighted centre), and its smoke dimmed
	// by the cloud in front of it (opacity scaled by about T: density by -ln(1 - T (1 - e^-k)) / k, glow by T). A trail
	// gets probes at points along it instead, and each piece of it is dimmed by its own stretch's (trail_occlusion.hpp)
	const bool occl_on = cloud_occlusion_wanted();
	std::vector<ProbeRec> probes_next, probes_trail;
	LARGE_INTEGER qo; QueryPerformanceCounter(&qo);
	const double occl_now_s = g_qpf.QuadPart ? double(qo.QuadPart) / double(g_qpf.QuadPart) : 0.0;
	const int probe_sz = int(g_icfg["cloud_probe_px"].d(8));
	auto probe_at = [&](const mfx::V3& p, const ProbeKey& key, std::vector<ProbeRec>& to) {
		double sx, sy, z;
		if (!mfx::screen_of(cv, p, sx, sy, z)) return;
		const int al = 4;   // on a 4 px grid
		const int px = int(std::floor((sx - probe_sz * 0.5) / al)) * al, py = int(std::floor((sy - probe_sz * 0.5) / al)) * al;
		if (px >= 0 && py >= 0 && px + probe_sz <= cv.W && py + probe_sz <= cv.H) { to.push_back({key, px, py, float(cv.near_m / z)}); g_probe_dist[key] = float(mfx::len(p - cv.pos)); g_probe_alt[key] = float(p.y); g_probe_cam_alt = cv.pos.y; }
	};
	const bool trail_occl = g_icfg["cloud_probe_trail"].type == mfx::Json::Null || g_icfg["cloud_probe_trail"].b;
	std::string trail_dbg;
	for (size_t si = 0; si < nshots; si++)
		if (g_shots[si].trail && !vis[si]) { char t[64]; std::snprintf(t, sizeof t, " #%llu:offscreen", (unsigned long long)g_shots[si].id); trail_dbg += t; }
	// in three passes: here, in turn, what touches the shared lists (probes, readings, the status text); then each shot's
	// own shapes dimmed by the cloud, hazed and thinned, on the workers; then all joined in order
	std::vector<std::vector<mfx::AnchorT>> occl_A(nshots);
	std::vector<char> occl_trail(nshots, 0);
	std::vector<double> occl_T(nshots, -1.0);
	std::vector<mfx::Haze> haze_of(nshots);
	// night cloud glow (trail_occlusion.hpp cloud_glow_spot): a burst behind cloud lights the cloud round it, at night only
	// (in daylight the sunlit cloud is far brighter than the scattered flash). Blended through twilight as scene_light.
	std::vector<mfx::GlowSpot> glow_spots;
	std::vector<mfx::GlowSource> cast_src;   // under the cloud base: bursts casting their light up onto it
	mfx::GlowCfg glow_cfg;
	double glow_night_k = 0;
	// the cloud base the casts light (m above sea level): night_cloud_glow.cast.base_m, else the mission's (the hook's)
	double cast_base = -1, cast_k = 0;
	{
		const mfx::Json& gj = g_icfg["night_cloud_glow"];
		if (gj.type == mfx::Json::Obj && (gj["enabled"].type == mfx::Json::Null || gj["enabled"].b) && (stage == 3 || stage == 4)) {
			glow_night_k = 1.0 - mfx::smooth01(-0.1, 0.1, mfx::CfgRef<mfx::Light>(g_icfg)->sun_dir.y);
			glow_cfg.strength = gj["strength"].d(glow_cfg.strength);
			glow_cfg.mfp_m = gj["mean_free_path_m"].d(glow_cfg.mfp_m);
			glow_cfg.min_spread_m = gj["min_spread_m"].d(glow_cfg.min_spread_m);
			glow_cfg.max_spread_m = gj["max_spread_m"].d(glow_cfg.max_spread_m);
			const mfx::Json& cj = gj["cast"];
			if (cj.type == mfx::Json::Obj && (cj["enabled"].type == mfx::Json::Null || cj["enabled"].b)) {
				cast_base = cj["base_m"].d(-1) >= 0 ? cj["base_m"].d(-1) : (g_sun.ok ? g_sun.g.cloud_base_m : -1);
				cast_k = cj["albedo"].d(0.9) / 3.14159265358979 * cj["strength"].d(1.0);
			}
		}
	}
	const bool glow_want = occl_on && glow_night_k > 0.01;
	const bool cast_want = glow_want && cast_base >= 0 && cast_k > 0 && cv.pos.y < cast_base;   // (seen from under the base)
	g_cast_base = cast_base;
	mfx::V3 haze_mean;
	for (auto& [hid, hc] : g_shot_haze) haze_mean = haze_mean + hc * (1.0 / double(g_shot_haze.size()));
	const bool haze_any = !g_shot_haze.empty();
	for (size_t si = 0; si < nshots; si++) {
		if (!vis[si]) continue;
		if (occl_on) {
			const uint64_t id = g_shots[si].id;
			if (trail_occl && g_shots[si].trail && !g_shots[si].trail->s.empty()) {
				const auto& anchors = anch[si];
				std::vector<mfx::AnchorT> A;
				for (auto& a : anchors) {
					probe_at(a.p, {id, a.seg}, probes_trail);
					auto it = g_shot_T.find({id, a.seg});
					auto at = g_shot_T_at.find({id, a.seg});
					// (any reading, however old: a point not read for a while keeps its last; dropping old ones left a trail
					// with none, drawn as if no cloud were there - the project lead 2026-12-18: "disappear into the cloud,
					// then POP back into existence momentarily later")
					if (it != g_shot_T.end() && at != g_shot_T_at.end()) A.push_back({a.p, double(it->second)});
				}
				occl_trail[si] = 1;
				{
					double lo = 1.0; for (auto& a : A) lo = std::min(lo, a.T);
					char t[96]; std::snprintf(t, sizeof t, " #%llu:%zu pts,%zu read,min %.2f,%s,%zu tubes", (unsigned long long)id, anchors.size(), A.size(), lo,
					                          g_shots[si].trail->ended ? "ended" : "live", per[si].tubes.size());
					trail_dbg += t;
				}
				occl_A[si] = std::move(A);
			} else {
				mfx::V3 c(0, 0, 0);
				double w = 0;
				for (auto& b : per[si].blobs) { c = c + b.c * b.rho; w += b.rho; }
				if (w > 0) probe_at(c * (1.0 / w), {id, 0}, probes_next);
				auto it = g_shot_T.find({id, 0});
				if (it != g_shot_T.end() && it->second < 0.999f) occl_T[si] = std::clamp(double(it->second), 0.0, 1.0);
				// (its shapes before the cloud dims them: the light it takes from the direct view goes into the patch)
				mfx::GlowSpot gs;
				mfx::GlowSource src;
				if ((glow_want && occl_T[si] >= 0) || cast_want ? mfx::glow_source(per[si], src) : false) {
					if (glow_want && occl_T[si] >= 0 && mfx::cloud_glow_spot(src, occl_T[si], glow_cfg, gs)) glow_spots.push_back(gs);
					if (cast_want && src.c.y < cast_base) cast_src.push_back(src);
				}
			}
		}
		{   // haze between the camera and each piece of smoke
			mfx::Haze hz = g_shots[si].classic ? haze_classic : haze_new;
			if (hz.on) {
				auto hit = g_shot_haze.find(g_shots[si].id);
				if (hit != g_shot_haze.end()) { hz.measured = true; hz.I_hdr = hit->second; }
				else if (haze_any) { hz.measured = true; hz.I_hdr = haze_mean; }   // (not measured yet: as the others round it)
				if (!per[si].blobs.empty()) {
					const mfx::V3 Tc = hz.trans(per[si].blobs[0].c), d = per[si].blobs[0].c - hz.cam;
					char t[160]; std::snprintf(t, sizeof t, " #%llu: %.0f m away, alt %.0f (cam %.0f), T %.2f/%.2f/%.2f, exposure %.2f;", (unsigned long long)g_shots[si].id, mfx::len(d), per[si].blobs[0].c.y, hz.cam.y, Tc.x, Tc.y, Tc.z, hz.exposure);
					g_haze_dbg += t;
				}
			}
			haze_of[si] = hz;
		}
	}
	const std::function<void(size_t, int)> shot_dim = [&](size_t si, int) {
		if (!vis[si]) return;
		if (occl_trail[si]) mfx::trail_dim(per[si], occl_A[si]);
		else if (occl_T[si] >= 0) {
			const double T = occl_T[si], rs = mfx::cloud_rho_scale(T);
			for (auto& t : per[si].tubes) { t.rho *= rs; t.em = t.em * T; }
			for (auto& b : per[si].blobs) { b.rho *= rs; b.em = b.em * T; }
		}
		const mfx::Haze& hz = haze_of[si];   // haze between the camera and each piece of smoke
		if (hz.on) {
			for (auto& t : per[si].tubes) hz.apply((t.a + t.b) * 0.5, t.col, t.em);
			for (auto& b : per[si].blobs) hz.apply(b.c, b.col, b.em);
		}
		shape_budget_thin(per[si], g_shots[si].id);   // (after the probes and haze: they read the whole cloud)
	};
	g_pool.parallel_for(nshots, shot_dim);
	for (size_t si = 0; si < nshots; si++) if (vis[si]) mfx::merge(all, per[si]);   // the shapes and the frame's billow noise / layering settings
	// the probe budget: bursts first, then the trails' points (when they do not all fit, every other one is left out, as
	// evenly along each trail as a plain thinning gets)
	if (int(probes_next.size()) < PROBE_MAX && !probes_trail.empty()) {
		// the points read longest ago first (none yet: first of all), so every point is read in turn - points went 20 .. 55 s
		// without a new reading when they shared the budget by a fixed pattern
		auto age = [&](const ProbeRec& r) { auto at = g_shot_T_at.find(r.key); return at == g_shot_T_at.end() ? 1e30 : occl_now_s - at->second; };
		std::stable_sort(probes_trail.begin(), probes_trail.end(), [&](const ProbeRec& a, const ProbeRec& b) { return age(a) > age(b); });
		for (size_t i = 0; i < probes_trail.size() && probes_next.size() < size_t(PROBE_MAX); i++) probes_next.push_back(probes_trail[i]);
	}
	if (int(probes_next.size()) > PROBE_MAX) probes_next.resize(PROBE_MAX);
	g_probe_next.swap(probes_next);
	if (occl_on) g_trail_occl_dbg = trail_dbg; else g_trail_occl_dbg = " (occlusion off this frame)";
	// (never all cleared when occlusion is off for a moment - a frame where the game's clouds were not seen: the readings
	// were all gone, a trail's many points came back only slowly, and the trail showed through the cloud meanwhile - the
	// project lead 2026-12-18: "initially the cloud occludes our missile trail at the correct altitude, but then the
	// trails pop back into the frame")
	if (g_shot_T.size() > 96) {   // drop the readings of bursts that are gone, and of trail points not read for a while
		for (auto it = g_shot_T.begin(); it != g_shot_T.end();) {
			bool live = false;
			for (auto& sh : g_shots) live |= sh.id == it->first.first;
			auto at = g_shot_T_at.find(it->first);
			if (live && it->first.second != 0 && (at == g_shot_T_at.end() || occl_now_s - at->second > 60.0)) live = false;   // (a trail out of view a while keeps its readings)
			if (!live && at != g_shot_T_at.end()) g_shot_T_at.erase(at);
			it = live ? std::next(it) : g_shot_T.erase(it);
		}
	}
	if (pod_recent()) { g_pod_all = all; g_pod_all_ok = true; } else { g_pod_all_ok = false; g_pod_all = mfx::Prims{}; }   // (for the pod's picture, next frame)
	LARGE_INTEGER tf; QueryPerformanceCounter(&tf);
	mfx::footprint(all, cv.pos, 2.0 * cv.tan_v / cv.H, g_icfg["min_pixel_footprint"].d(0.8), g_icfg["tube_filter_px"].d(0.0));
	LARGE_INTEGER tbn; QueryPerformanceCounter(&tbn);
	static mfx::Binned B;
	// half size when our smoke covers most of the screen (the project lead 2026-12-18: flying through our smoke slowed
	// the game - 8-15 ms of GPU with ~150-200 shapes at every pixel): binned and drawn on a half-size view, put into the
	// scene by ps_up (impacts.hlsl). half_res.mode auto / on / off (live); auto goes to half size when last frame's
	// tile entries (at full size) pass enter_entries with at least enter_busy of the tiles busy, and back below
	// leave_entries. Only into DCS's HDR scene (stages 3 / 4: the scene's own size and depth).
	const bool half_ok = (stage == 3 || stage == 4) && g_ir.half_ready() && cv.W >= 64 && cv.H >= 64;
	{
		const mfx::Json& hj = g_icfg["half_res"];
		const std::string mode = hj["mode"].type == mfx::Json::Str ? hj["mode"].str : "auto";
		if (!half_ok || mode == "off") g_half = false;
		else if (mode == "on") g_half = true;
		else {
			const double enter = hj["enter_entries"].d(150000), leave = hj["leave_entries"].d(60000), busy_min = hj["enter_busy"].d(0.7);
			const double eq = double(g_imp_entries) * (g_half ? 4.0 : 1.0);   // last frame's entries as at full size
			const double busy = g_imp_tiles_total ? double(g_imp_busy) / double(g_imp_tiles_total) : 0.0;
			if (!g_half && eq > enter && busy >= busy_min) g_half = true;
			else if (g_half && eq < leave) g_half = false;
		}
	}
	mfx::CamView cvh = cv;
	if (g_half) { cvh.W = (cv.W + 1) / 2; cvh.H = (cv.H + 1) / 2; }
	const mfx::ParFor bin_par = [](size_t n, const std::function<void(size_t)>& f) { g_pool.parallel_for(n, [&f](size_t i, int) { f(i); }); };
	// (the shader moves the shapes by DCS's own camera of the frame: listed as far out again as our camera was off lately)
	const double cam_margin = main_exact_camera() ? std::min(1.5 * g_cam_err_max + 0.5, g_icfg["render_lag"]["margin_max_m"].d(50.0)) : 0.0;
	g_cam_margin_used = cam_margin;
	mfx::bin(all, cvh, IMPACT_TILE, B, 4096, g_icfg["tight_tiles"].d(1.0) > 0.5, bin_par, g_icfg["tight_blobs"].type == mfx::Json::Null || g_icfg["tight_blobs"].b, cam_margin);   // tight_tiles false: every tube in all of its box's tiles (for measuring)
	shape_budget_measured(size_t(double(B.blob_entries) * (g_half ? 4.0 : 1.0)), size_t(double(B.tube_entries) * (g_half ? 4.0 : 1.0)), cv);   // (as at full size)
	g_imp_tiles_total = size_t(B.tiles_x) * size_t(B.tiles_y);
	g_whole_tubes = B.whole_tubes; g_whole_blobs = B.whole_blobs;
	{   // smoke in depth order (impacts_sim.hpp DepthBins; the project lead 2026-12-18: our smoke showed through our smoke
		// as ghosts): the bins' log-distance scale spans where this frame's smoke is - its weighted mean log distance +-2
		// spreads, at least a 6x range - eased over order_ease_s so the bins never jump. smoke_order "layers" = KBuf
		const mfx::Json& oj = g_icfg["smoke_order"];
		const bool on = !(oj["mode"].type == mfx::Json::Str && oj["mode"].str == "layers");
		if (on && B.dist_w > 0) {
			const double half = std::max(2.0 * B.dist_sd, 0.5 * std::log(std::max(oj["min_span"].d(6.0), 1.5)));
			const double lo_t = B.dist_mean - half, hi_t = B.dist_mean + half;
			const double t = g_cam.t, dt = g_order_t < 0 ? 1e9 : std::clamp(t - g_order_t, 0.0, 1.0);
			const double k = 1.0 - std::exp(-dt / std::max(oj["ease_s"].d(0.5), 0.01));
			if (g_order_t < 0 || !g_order_on) { g_order_lo = lo_t; g_order_hi = hi_t; }
			else { g_order_lo += (lo_t - g_order_lo) * k; g_order_hi += (hi_t - g_order_hi) * k; }
			g_order_t = t;
		}
		g_order_on = on && g_order_t >= 0;
		B.order_lo = g_order_on ? g_order_lo : 0.0;
		B.order_k = g_order_on ? double(mfx::DEPTH_BINS - 1) / std::max(g_order_hi - g_order_lo, 1e-3) : 0.0;
	}
	auto log = [](const char* m) { logf("%s", m); };
	LARGE_INTEGER tb; QueryPerformanceCounter(&tb);
	const bool shader_ok = g_ir.ensure(g_dev, g_base + L"impacts.hlsl", log);
	LARGE_INTEGER te; QueryPerformanceCounter(&te);
	// the night cloud glow's patches on the scene (its own size, following the upscaler's jitter as our bursts do): the
	// brightest few, each its spread in pixels at its distance
	std::vector<mfx::ImpactsRenderer::GlowGpu> glow_gpu;
	const int glow_max_n = std::clamp(int(g_icfg["night_cloud_glow"]["max_bursts"].d(8)), 1, 8);
	if (!glow_spots.empty()) {
		std::sort(glow_spots.begin(), glow_spots.end(), [](const mfx::GlowSpot& a, const mfx::GlowSpot& b) {
			return std::max({a.I.x, a.I.y, a.I.z}) * a.S * a.S > std::max({b.I.x, b.I.y, b.I.z}) * b.S * b.S; });
		for (const auto& g : glow_spots) {
			if (int(glow_gpu.size()) >= glow_max_n) break;
			double sx, sy, z;
			if (!mfx::screen_of(cv, g.c, sx, sy, z)) continue;
			sx += cv.jx * cv.W * 0.5; sy -= cv.jy * cv.H * 0.5;
			const double spx = g.S / z * (cv.H * 0.5 / cv.tan_v);
			if (spx < 0.5 || sx < -3.5 * spx || sy < -3.5 * spx || sx > cv.W + 3.5 * spx || sy > cv.H + 3.5 * spx) continue;
			const mfx::V3 I = g.I * glow_night_k;
			glow_gpu.push_back({float(sx), float(sy), float(1.0 / (spx * spx)), 0.0f, float(I.x), float(I.y), float(I.z), 0.0f});
		}
	}
	// then the bursts under the cloud base (the in-cloud glow first: the project lead, "the effect should be strongest
	// for targets IN CLOUD"), brightest first
	size_t n_cast = 0;
	if (!cast_src.empty()) {
		std::sort(cast_src.begin(), cast_src.end(), [](const mfx::GlowSource& a, const mfx::GlowSource& b) {
			return std::max({a.L.x, a.L.y, a.L.z}) > std::max({b.L.x, b.L.y, b.L.z}); });
		for (const auto& g : cast_src) {
			if (int(glow_gpu.size()) >= glow_max_n) break;
			const mfx::V3 r = g.c - cv.pos, I = g.L * (cast_k * glow_night_k);
			glow_gpu.push_back({float(r.x), float(r.y), float(r.z), 1.0f, float(I.x), float(I.y), float(I.z), 0.0f});
			n_cast++;
		}
	}
	g_cast_n = n_cast;
	g_glow_n = glow_gpu.size();
	g_glow_night_k = glow_night_k;
	if (glow_gpu.empty()) g_ir.glow_note.clear();
	if (shader_ok && (!B.list.empty() || !glow_gpu.empty())) {
		auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(g_last_queue->get_immediate_command_list()->get_native());
		ID3D11Texture2D* target = nullptr;
		if (stage == 3 || stage == 4) {
			ID3D11Resource* r = reinterpret_cast<ID3D11Resource*>(stage == 3 ? g_ov_rt : g_hdr_res);
			r->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&target));
		} else {
			target = native_back_buffer(g_last_sc);
		}
		if (target) {
			const bool hdr = stage == 3 || stage == 4;
			const float gain = hdr ? float(g_icfg["hdr_gain"].d(1.0)) : 1.0f;
			// exposure-matched HDR output (stage 3 only): measured exposure, or the configured default until measured
			float ecur = 0, eref = 0, ggain = 1.0f;
			if (hdr && g_icfg["exposure_match"].b) {
				ecur = float(g_exposure > 0 ? g_exposure : g_icfg["exposure_default"].d(4.5));
				// fire is self-lit: at least its designed brightness in a bright scene (DCS exposing low), and brighter in
				// a dark one (lead 2026-11-27: fire "not very bright" in broad daylight - DCS exposed at ~1.6 there while
				// we pinned glows to 4.5, a third of their designed brightness)
				eref = std::min(ecur, float(g_icfg["exposure_reference"].d(4.5)));
				ggain = float(g_icfg["glow_hdr_gain"].d(1.0));
			}
			// write_depth (lead 2026-11-27: we covered damaged aircraft's smoke and fire): only into DCS's HDR scene
			const float dwa = hdr && g_icfg["write_depth"].b ? float(g_icfg["write_depth_opacity"].d(0.5)) : 0.0f;
			if (hdr) { g_last_gain = gain; g_last_ecur = ecur; g_last_eref = eref; g_last_ggain = ggain; }   // (the pod's picture draws with these)
			// the game's own light on our smoke (scene_light: strength, blur mip), in its HDR scene only
			// (night only, blended through twilight like the sunset colours: in daylight the blurred picture round the smoke is
			// bright sky, and added at night's strength it turned our smoke flat white - the project lead 2026-12-18)
			const double sun_y = mfx::CfgRef<mfx::Light>(g_icfg)->sun_dir.y;
			const double night_k = 1.0 - mfx::smooth01(-0.1, 0.1, sun_y);   // the sun 6 deg under the horizon .. 6 deg up
			const float sl = hdr && g_icfg["scene_light"]["enabled"].b ? float(g_icfg["scene_light"]["strength"].d(0.4) * night_k) : 0.0f;
			const float slm = float(g_icfg["scene_light"]["mip"].d(5.0));
			lag_tick(ctx, g_cam_t_raw);   // (against the time as sent: measuring the shifted one would read no lag and undo it)   // (render lag: DCS's camera this frame against the sim time we draw at)
			// the night cloud glow first: our nearer smoke then covers it (this frame's cloud march only)
			if (!glow_gpu.empty() && hdr && g_cloud_near && g_cloud_near_frame == g_frame)
			{
				// the cloud's own shape on the light (impacts.hlsl ps_cloud_glow): fine mip over coarse mip, power, cap
				const mfx::Json& sj = g_icfg["night_cloud_glow"]["shape"];
				const bool shape_on = sj.type == mfx::Json::Obj && (sj["enabled"].type == mfx::Json::Null || sj["enabled"].b);
				const float shape[4] = {float(sj["fine_mip"].d(1)), float(sj["coarse_mip"].d(6)), float(sj["max"].d(3.0)), shape_on ? float(sj["power"].d(1.0)) : 0.0f};
				// the camera as ps_main's rays (the upscaler's shift in), and the base's height over it
				const mfx::V3 fj = cv.fwd - cv.right * (cv.jx * cv.tan_h) - cv.up * (cv.jy * cv.tan_v);
				const float cam[12] = {float(fj.x), float(fj.y), float(fj.z), float(cv.tan_h), float(cv.right.x), float(cv.right.y), float(cv.right.z), float(cv.tan_v),
				                       float(cv.up.x), float(cv.up.y), float(cv.up.z), cast_want ? float(cast_base - cv.pos.y) : 0.0f};
				g_ir.cloud_glow(ctx, target, reinterpret_cast<ID3D11Resource*>(g_cloud_near), cv.W, cv.H, glow_gpu, eref, ggain, gain,
				                float(g_icfg["night_cloud_glow"]["mask_pow"].d(1.0)), shape, cam, log);
			}
			else if (!glow_gpu.empty()) g_ir.glow_note = "no cloud march this frame";
			g_ir.draw(ctx, target, reinterpret_cast<ID3D11Resource*>(g_depth_res), cvh, B, IMPACT_TILE, (g_imp_debug ? 1u : 0u) | (uint32_t(std::clamp(int(g_icfg["debug_tint"].d(0)), 0, 15)) << 1), log, gain, ecur, eref, ggain, dwa, sl, slm,
			          g_half ? &cv : nullptr, main_exact_camera() ? g_main_cam_cb : nullptr);
			if (hdr && !main_exact_camera()) g_fb_no_cam++;
			{ static std::string last; static uint64_t t_last = 0;
			  if (g_ir.light_note != last || GetTickCount64() - t_last > 30000) { last = g_ir.light_note; t_last = GetTickCount64();
			      logf("scene light: strength %.2f, stage %d, %s", sl, stage, g_ir.light_note.empty() ? "not tried (off or not the HDR scene)" : g_ir.light_note.c_str()); } }
			target->Release();
		}
	}
	QueryPerformanceCounter(&t1);
	g_imp_ms = 1000.0 * double(t1.QuadPart - t0.QuadPart) / double(g_qpf.QuadPart);
	g_win_cpu_ms = std::max(g_win_cpu_ms, g_imp_ms);
	g_diag_imp_sum += g_imp_ms;
	{
		auto st = [&](const LARGE_INTEGER& a, const LARGE_INTEGER& b) { return 1000.0 * double(b.QuadPart - a.QuadPart) / double(g_qpf.QuadPart); };
		g_imp_stage[0] = st(t0, tp); g_imp_stage[1] = st(tp, tl); g_imp_stage[2] = st(tl, tb); g_imp_stage[3] = st(tb, te); g_imp_stage[4] = st(te, t1);
	}
	static uint64_t heavy_logged_ms = 0;
	if (g_imp_ms > 4.0 && GetTickCount64() - heavy_logged_ms >= 1000) {   // a heavy frame of ours (at most one line a second)
		heavy_logged_ms = GetTickCount64();
		auto ms = [](const LARGE_INTEGER& a, const LARGE_INTEGER& b) { return 1000.0 * double(b.QuadPart - a.QuadPart) / double(g_qpf.QuadPart); };
		double youngest = 1e9;
		for (auto& sh : g_shots) youngest = std::min(youngest, g_cam.t - sh.t0);
		logf("heavy frame: %.2f ms = shapes %.2f + lighting %.2f (%u puffs lit here, %u on the worker; take %.2f, submit %.2f) + tiles %.2f (occlusion/haze/joining %.2f, footprint %.2f, binning %.2f) + shader check %.2f + draw %.2f; %u shots, youngest %.2f s, stage %d",
		     g_imp_ms, ms(t0, tp), ms(tp, tl), unsigned(spent), unsigned(g_light_async_puffs), g_light_take_ms, g_light_submit_ms, ms(tl, tb), ms(tl, tf), ms(tf, tbn), ms(tbn, tb), ms(tb, te), ms(te, t1), unsigned(nshots), youngest, stage);
	}
	g_imp_tubes = B.tubes.size(); g_imp_blobs = B.blobs.size(); g_imp_entries = B.list.size();
	g_imp_max_tile = B.max_per_tile; g_imp_busy = B.busy_tiles; g_imp_culled = B.culled; { static uint64_t t_neg = 0; if ((B.neg_tubes || B.neg_blobs) && GetTickCount64() - t_neg > 1000) { t_neg = GetTickCount64(); logf("impacts: negative density or colour going up: %zu tubes, %zu blobs", B.neg_tubes, B.neg_blobs); } } g_imp_offscreen = offscreen;
	g_imp_vfov = 2.0 * std::atan(cv.tan_v) * 57.29578;
	g_draw_stage_used = stage;
	if (stage == 3 || stage == 4) g_hdr_ok_frame = g_frame;
	return true;
}

// ---------------------------------------------------------------- drawing under DCS's HUD / 2D overlay
// Frame order (docs/CAMERA.md section 3): 3D scene -> HDR forward passes -> bloom -> tonemap -> copy to the
// back buffer -> ~65 draws onto the back buffer with DCS's UI depth (text, info bar, HUD symbology). We draw just before
// the first of those overlay draws. Hooks registered under the loader's module (no loader change, no restart).
// optional local developer tools, built in only when their header is on the include path (not part of this project)
#if __has_include("mfx_dev_tools.hpp")
#include "mfx_dev_tools.hpp"
#define MFX_DEV_TOOLS 1
#endif

// ---------------------------------------------------------------- the targeting pod's picture (and other scene views)
// (the project lead 2026-12-18: "our effects are not being drawn through the TGP") DCS draws a targeting pod's picture as
// a second, small scene of its own each frame (F-16, measured: a 480x480 float target, 4x MSAA, its own depth; then its
// own fog / cloud passes into it, its own exposure and tone curve, its sensor filter), before the main scene. Ours go into
// it as into the main one: at the first draw elsewhere after its scene draws (its picture is finished: next its exposure
// reads it), with its own camera - the projection DCS last wrote into the watched camera buffer during its scene draws
// (its rotation 128 bytes before, as the main view's), placed at the main camera (the pod is a few metres from the
// cockpit and looks kilometres away) - into its target and depth, the previous frame's shapes (the pod comes first in
// the frame). Smoke shading, cloud dimming and lighting are the main view's.
bool pod_enabled()
{
	const mfx::Json& j = g_icfg["targeting_pod"];
	return g_icfg_ok && !(j.type == mfx::Json::Obj && j["enabled"].type != mfx::Json::Null && !j["enabled"].b);   // default on
}
// a projection for a pass of this aspect - as mfx::test_proj, but a pod's field of view can be a degree or less
bool pod_proj_ok(const float* m, double aspect)
{
	if (!(m[0] > 0.05f && m[5] > 0.05f && m[5] < 5000.0f)) return false;
	if (std::fabs(m[5] / m[0] - aspect) > 0.03 * aspect) return false;
	const int zero[] = {1, 3, 4, 7, 12, 13, 15};
	for (int i : zero) if (!(std::fabs(m[i]) < 1e-4f)) return false;
	if (!(std::fabs(m[10]) < 0.02f)) return false;
	return std::fabs(std::fabs(m[14]) - 1.0f) < 0.001f || std::fabs(std::fabs(m[11]) - 1.0f) < 0.001f;
}
// ---------------------------------------------------------------- render lag (the project lead 2026-12-18: a fast missile
// "engulfed by its own smoke" - "slowing sim time moves the smoke to where it was supposed to be"): DCS draws a sim time
// behind the hook's newest camera packet, which our smoke is placed at. Measured: DCS's own camera of the main pass
// (its context constants: gOrigin + gCameraPos, as for the pod) read back a few frames late, found along the hook's
// camera path; the sim time there against the one we drew with is the lag
ID3D11Buffer* g_main_ctx = nullptr; uint64_t g_main_ctx_frame = ~0ull;
struct LagRb { ID3D11Buffer* st = nullptr; bool pending = false; double t_used = 0; double pos_used[3] = {0, 0, 0}; double t_eff = 0; };
std::vector<double> g_eff_err;   // our effects' time minus the sim time of the frame DCS drew, the last frames (s)
std::vector<double> g_cam_errs;   // how far the camera we placed shapes from was from DCS's own, the last frames (m)
double g_cam_err_max = 0;
LagRb g_lag_rb[6]; int g_lag_rb_i = 0;
std::vector<double> g_lags;   // the last measurements (s)
double g_render_lag_s = 0, g_lag_cam_speed = 0, g_lag_miss_m = -1; size_t g_lag_n = 0;
// and its camera kept for our draw, on the GPU, every frame (the project lead 2026-12-18: the smoke still "jumps forward
// and eats the missile before going back again ... timed to the microstutters"): the hook's camera is late by a frame
// more on some frames than others, which one steady correction cannot follow. Copied from the main pass's own constants
// at its first draw into a buffer of ours (impacts.hlsl DcsContext), which the shader moves every shape by - exact, frame
// by frame, whatever the packets did
ID3D11Buffer* g_main_cam_cb = nullptr; uint64_t g_main_cam_frame = ~0ull;
void main_ctx_keep(ID3D11DeviceContext* ctx)
{
	if (g_main_ctx_frame == g_frame) return;
	ID3D11Buffer* b = nullptr;
	ctx->PSGetConstantBuffers(7, 1, &b);
	if (!b) return;
	D3D11_BUFFER_DESC d; b->GetDesc(&d);
	if (d.ByteWidth < 1584) { b->Release(); return; }
	if (g_main_ctx) g_main_ctx->Release();
	g_main_ctx = b; g_main_ctx_frame = g_frame;
	if (!g_main_cam_cb) {
		D3D11_BUFFER_DESC cd{1584, D3D11_USAGE_DEFAULT, D3D11_BIND_CONSTANT_BUFFER, 0, 0, 0};
		if (FAILED(g_dev->CreateBuffer(&cd, nullptr, &g_main_cam_cb))) g_main_cam_cb = nullptr;
	}
	if (g_main_cam_cb) {
		D3D11_BOX box{1552, 0, 0, 1584, 1, 1};
		ctx->CopySubresourceRegion(g_main_cam_cb, 0, 1552, 0, 0, g_main_ctx, 0, &box);
		g_main_cam_frame = g_frame;
	}
}
bool main_exact_camera()
{
	const mfx::Json& j = g_icfg["render_lag"];
	return g_main_cam_cb && g_main_cam_frame == g_frame && !(j.type == mfx::Json::Obj && j["exact_camera"].type != mfx::Json::Null && !j["exact_camera"].b);
}
// at our draw: this frame's DCS camera copied for reading back, with the sim time we drew at; and the readbacks that are in
void lag_tick(ID3D11DeviceContext* ctx, double t_used)
{
	for (auto& r : g_lag_rb) {
		if (!r.pending || !r.st) continue;
		D3D11_MAPPED_SUBRESOURCE m;
		if (ctx->Map(r.st, 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &m) != S_OK) continue;
		float v[8]; std::memcpy(v, m.pData, sizeof v);
		ctx->Unmap(r.st, 0);
		r.pending = false;
		const double P[3] = {double(v[0]) + v[4], double(v[1]) + v[5], double(v[2]) + v[6]};
		{   // (how far off the camera we placed that frame's shapes from was: the tile margin)
			double e2 = 0; for (int k = 0; k < 3; k++) { const double e = P[k] - r.pos_used[k]; e2 += e * e; }
			const double e = std::sqrt(e2);
			if (std::isfinite(e) && e < 500.0) {
				g_cam_errs.push_back(e);
				if (g_cam_errs.size() > 60) g_cam_errs.erase(g_cam_errs.begin());
				g_cam_err_max = *std::max_element(g_cam_errs.begin(), g_cam_errs.end());
			}
		}
		// the nearest point of the hook's camera path to it
		double best = 1e30, t_at = 0, sp = 0;
		for (size_t i = 0; i + 1 < g_cam_hist.size(); i++) {
			const CamHist &a = g_cam_hist[i], &b = g_cam_hist[i + 1];
			double ab[3], ap[3], l2 = 0, dt = b.t - a.t;
			for (int k = 0; k < 3; k++) { ab[k] = b.p[k] - a.p[k]; ap[k] = P[k] - a.p[k]; l2 += ab[k] * ab[k]; }
			if (dt <= 1e-6) continue;
			double u = l2 > 1e-9 ? (ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / l2 : 0.0;
			u = std::clamp(u, 0.0, 1.0);
			double d2 = 0; for (int k = 0; k < 3; k++) { const double e = a.p[k] + ab[k] * u - P[k]; d2 += e * e; }
			if (d2 < best) { best = d2; t_at = a.t + u * dt; sp = std::sqrt(l2) / dt; }
		}
		if (best > 1e29) continue;
		g_lag_miss_m = std::sqrt(best); g_lag_cam_speed = sp;
		if (sp < 30.0 || g_lag_miss_m > 0.25 * sp * 0.05 + 2.0) continue;   // (not moving enough to tell, or off the path)
		g_lags.push_back(r.t_used - t_at);
		g_eff_err.push_back(r.t_eff - t_at);
		if (g_eff_err.size() > 120) g_eff_err.erase(g_eff_err.begin());
		if (g_lags.size() > 60) g_lags.erase(g_lags.begin());
		std::vector<double> sorted = g_lags; std::sort(sorted.begin(), sorted.end());
		g_render_lag_s = sorted[sorted.size() / 2]; g_lag_n++;
	}
	LagRb& r = g_lag_rb[g_lag_rb_i];
	if (r.pending || !g_main_ctx || g_main_ctx_frame != g_frame) return;
	if (!r.st) {
		D3D11_BUFFER_DESC d{32, D3D11_USAGE_STAGING, 0, D3D11_CPU_ACCESS_READ, 0, 0};
		if (FAILED(g_dev->CreateBuffer(&d, nullptr, &r.st))) { r.st = nullptr; return; }
	}
	D3D11_BOX box{1552, 0, 0, 1584, 1, 1};
	ctx->CopySubresourceRegion(r.st, 0, 0, 0, 0, g_main_ctx, 0, &box);
	r.pending = true; r.t_used = t_used;
	for (int k = 0; k < 3; k++) r.pos_used[k] = g_cam.pos[k];
	r.t_eff = g_cam.t;   // (the time our effects were drawn at this frame)
	g_lag_rb_i = (g_lag_rb_i + 1) % 6;
}

bool frame_camera(mfx::CamView& cv, const MainSnap& mp);
void pod_bind(uint64_t rt, uint32_t fmt, uint32_t smp, uint32_t w, uint32_t h, uint64_t ds)
{
	if (!rt || !ds || rt == g_hdr_res || ds == g_depth_res || !pod_enabled()) return;
	if (!(fmt == DXGI_FORMAT_R11G11B10_FLOAT || fmt == DXGI_FORMAT_R16G16B16A16_FLOAT)) return;
	if (w < 128 || h < 128 || !g_depth_w || uint64_t(w) * h * 2 > uint64_t(g_depth_w) * g_depth_h) return;   // (small: not the main scene)
	if (g_pod.frame == g_frame) {
		if (g_pod.rt == rt) return;
		if (g_pod.drawn || g_pod.scene_draws > 0) return;   // (one per frame: the first that is drawn into)
	}
	g_pod = PodPass{};
	g_pod.frame = g_frame; g_pod.rt = rt; g_pod.ds = ds; g_pod.w = w; g_pod.h = h; g_pod.fmt = fmt; g_pod.smp = smp;
}
// its camera: the projection last written, if it is this pass's shape (a mirror - turned inside out - is not a pod)
void pod_try_camera()
{
	if (!g_proj_latest.ok || g_proj_latest.off < 128 || g_proj_latest.bytes.size() < g_proj_latest.off + 64 || !g_cam_ok) return;
	const float* P = reinterpret_cast<const float*>(g_proj_latest.bytes.data() + g_proj_latest.off);
	if (!pod_proj_ok(P, double(g_pod.w) / double(g_pod.h))) return;
	mfx::CamView cv;
	if (!frame_camera(cv, g_proj_latest)) return;
	const mfx::V3 mr(g_cam.right[0], g_cam.right[1], g_cam.right[2]), mu(g_cam.up[0], g_cam.up[1], g_cam.up[2]), mf(g_cam.fwd[0], g_cam.fwd[1], g_cam.fwd[2]);
	auto hand = [](const mfx::V3& r, const mfx::V3& u, const mfx::V3& f) { return r.y * u.z * f.x - r.z * u.y * f.x + r.z * u.x * f.y - r.x * u.z * f.y + r.x * u.y * f.z - r.y * u.x * f.z; };
	if (hand(cv.right, cv.up, cv.fwd) * hand(mr, mu, mf) <= 0) return;
	cv.W = int(g_pod.w); cv.H = int(g_pod.h); cv.jx = cv.jy = 0;
	g_pod.cv = cv; g_pod.cam_ok = true;
}
uint64_t g_pod_cam_fresh = 0, g_pod_cam_total = 0;   // pod frames drawn with this frame's camera packet / all
// the pod's exact camera (the project lead 2026-12-18: "the smoke and effects jitter in place", zoomed to 0.4 deg): DCS's
// own context constants of its pass (pixel-shader slot 7: gOrigin + gCameraPos, impacts.hlsl DcsContext). The shader
// moves every shape by it exactly; the CPU, which sorts the shapes into screen tiles first, needs a position within a
// fraction of a tile, so the same two values are also read back (a few frames late) and carried on by the pod's speed.
ID3D11Buffer* g_pod_ctx = nullptr; uint64_t g_pod_ctx_frame = ~0ull;
const UINT POD_CTX_OFF = 1552, POD_CTX_BYTES = 1584;   // (gOrigin at 1552, gCameraPos at 1568: as SHADE_OFF_ORIGIN / SHADE_OFF_CAM)
struct PodRb { ID3D11Buffer* st = nullptr; bool pending = false; double t = 0; mfx::V3 pred; bool pred_ok = false; };   // t: the frame it is of
PodRb g_pod_rb[4]; int g_pod_rb_i = 0;
struct PodSample { double t = -1; mfx::V3 p; };
PodSample g_pod_s0, g_pod_s1;   // the last two read back (the frame each is of, world m): DCS moves its camera once a frame
double g_pod_off_m = -1, g_pod_pred_err_m = -1;   // its distance from the cockpit camera; the prediction's last miss
std::vector<double> g_pod_errs;   // the prediction's misses since the status was last written
double pod_now_s() { LARGE_INTEGER q; QueryPerformanceCounter(&q); return g_qpf.QuadPart ? double(q.QuadPart) / double(g_qpf.QuadPart) : 0.0; }
void pod_ctx_keep(ID3D11DeviceContext* ctx)
{
	if (g_pod_ctx_frame == g_frame) return;
	ID3D11Buffer* b = nullptr;
	ctx->PSGetConstantBuffers(7, 1, &b);
	if (!b) return;
	D3D11_BUFFER_DESC d; b->GetDesc(&d);
	if (d.ByteWidth < POD_CTX_BYTES) { b->Release(); return; }
	if (g_pod_ctx) g_pod_ctx->Release();
	g_pod_ctx = b; g_pod_ctx_frame = g_frame;
}
// the readbacks that are in; then the pod's position now (false: none recent - the cockpit camera's is used)
bool pod_ctx_position(ID3D11DeviceContext* ctx, mfx::V3& pos)
{
	const double now = double(g_frame);
	for (auto& r : g_pod_rb) {
		if (!r.pending || !r.st) continue;
		D3D11_MAPPED_SUBRESOURCE m;
		if (ctx->Map(r.st, 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &m) != S_OK) continue;
		float v[8]; std::memcpy(v, m.pData, sizeof v);
		ctx->Unmap(r.st, 0);
		r.pending = false;
		const mfx::V3 p(double(v[0]) + v[4], double(v[1]) + v[5], double(v[2]) + v[6]);
		const mfx::V3 lua(g_cam.pos[0], g_cam.pos[1], g_cam.pos[2]);
		if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) || mfx::len(p - lua) > 300.0) continue;
		if (r.t > g_pod_s1.t) { g_pod_s0 = g_pod_s1; g_pod_s1 = {r.t, p}; }
		g_pod_off_m = mfx::len(p - lua);
		if (r.pred_ok) { g_pod_pred_err_m = mfx::len(p - r.pred); if (g_pod_errs.size() < 4096) g_pod_errs.push_back(g_pod_pred_err_m); }
	}
	if (g_pod_s1.t < 0 || now - g_pod_s1.t > 30) return false;   // (frames)
	const double dt = g_pod_s1.t - g_pod_s0.t;
	const mfx::V3 v = g_pod_s0.t >= 0 && dt >= 1 && dt <= 30 ? (g_pod_s1.p - g_pod_s0.p) * (1.0 / dt) : mfx::V3(0, 0, 0);
	pos = g_pod_s1.p + v * (now - g_pod_s1.t);
	return true;
}
// this frame's values, copied for reading back (with what was predicted for them)
void pod_ctx_copy(ID3D11DeviceContext* ctx, const mfx::V3& pred, bool pred_ok)
{
	PodRb& r = g_pod_rb[g_pod_rb_i];
	if (r.pending || !g_pod_ctx || g_pod_ctx_frame != g_frame) return;
	if (!r.st) {
		D3D11_BUFFER_DESC d{32, D3D11_USAGE_STAGING, 0, D3D11_CPU_ACCESS_READ, 0, 0};
		if (FAILED(g_dev->CreateBuffer(&d, nullptr, &r.st))) { r.st = nullptr; return; }
	}
	D3D11_BOX box{POD_CTX_OFF, 0, 0, POD_CTX_OFF + 32, 1, 1};
	ctx->CopySubresourceRegion(r.st, 0, 0, 0, 0, g_pod_ctx, 0, &box);
	r.pending = true; r.t = double(g_frame); r.pred = pred; r.pred_ok = pred_ok;
	g_pod_rb_i = (g_pod_rb_i + 1) % 4;
}
void pod_draw(ID3D11DeviceContext* ctx)
{
	char b[200];
	// the camera as it is NOW (the project lead 2026-12-18: "the smoke and effects jitter in place" in the pod): the pod is
	// drawn early in the frame, and the camera last read could be this frame's packet or the one before - a sim step apart
	// (~3 m at 200 m/s, several pixels in a zoomed pod), changing from frame to frame. Read the newest, as the main draw does
	if (read_cam(g_cam) && g_pod.cam_ok) g_pod.cv.pos = mfx::V3(g_cam.pos[0], g_cam.pos[1], g_cam.pos[2]);
	g_pod_cam_total++;
	if (g_udp_last_frame == g_frame_for_udp()) g_pod_cam_fresh++;
	// and better: the pod's own position, from DCS's constants (exact on the GPU, read back and carried on for the tiles)
	const mfx::Json& pj = g_icfg["targeting_pod"];
	const bool exact = (pj["exact_camera"].type == mfx::Json::Null || pj["exact_camera"].b) && g_pod_ctx && g_pod_ctx_frame == g_frame;
	mfx::V3 pp;
	const bool pp_ok = exact && pod_ctx_position(ctx, pp);
	if (g_pod.cam_ok && pp_ok) g_pod.cv.pos = pp;
	if (exact) pod_ctx_copy(ctx, pp, pp_ok);
	if (!g_pod.cam_ok) { std::snprintf(b, sizeof b, "%ux%u, %u scene draws: no camera found for it", g_pod.w, g_pod.h, g_pod.scene_draws); g_pod_note = b; return; }
	g_pod_cv_last = g_pod.cv; g_pod_cv_frame = g_frame; g_pod_cv_ok = true;
	const mfx::CamView& cv = g_pod.cv;
	const double vfov = 2.0 * std::atan(cv.tan_v) * 57.29578;
	if (!g_pod_all_ok || (g_pod_all.tubes.empty() && g_pod_all.blobs.empty())) {
		std::snprintf(b, sizeof b, "%ux%u, %u scene draws, vfov %.2f deg: nothing of ours this frame", g_pod.w, g_pod.h, g_pod.scene_draws, vfov); g_pod_note = b; return;
	}
	mfx::Prims& P = g_pod_all;   // (used up here: the next main frame makes it again)
	g_pod_all_ok = false;
	mfx::footprint(P, cv.pos, 2.0 * cv.tan_v / cv.H, g_icfg["min_pixel_footprint"].d(0.8), g_icfg["tube_filter_px"].d(0.0));
	static mfx::Binned B;
	mfx::bin(P, cv, IMPACT_TILE, B, 4096, g_icfg["tight_tiles"].d(1.0) > 0.5, {}, g_icfg["tight_blobs"].type == mfx::Json::Null || g_icfg["tight_blobs"].b);
	B.order_lo = 0; B.order_k = 0;
	if (B.list.empty()) { std::snprintf(b, sizeof b, "%ux%u, %u scene draws, vfov %.2f deg: none of ours in its view", g_pod.w, g_pod.h, g_pod.scene_draws, vfov); g_pod_note = b; return; }
	auto log = [](const char* m) { logf("targeting pod: %s", m); };
	if (!g_ir_pod.ensure(g_dev, g_base + L"impacts.hlsl", log)) { g_pod_note = "shader not ready"; return; }
	ID3D11Texture2D* tex = nullptr;
	if (FAILED(reinterpret_cast<ID3D11Resource*>(g_pod.rt)->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&tex)))) { g_pod_note = "its target is not a 2-D texture"; return; }
	const bool ok = g_ir_pod.draw(ctx, tex, reinterpret_cast<ID3D11Resource*>(g_pod.ds), cv, B, IMPACT_TILE, 0, log, g_last_gain, g_last_ecur, g_last_eref, g_last_ggain, 0.0f, 0.0f, 5.0f, nullptr,
	                              exact ? g_pod_ctx : nullptr);
	tex->Release();
	if (ok) g_pod_draws_total++;
	std::snprintf(b, sizeof b, "%ux%u fmt %u x%u, %u scene draws, vfov %.2f deg: %s %zu shapes (depth %s)", g_pod.w, g_pod.h, g_pod.fmt, g_pod.smp, g_pod.scene_draws, vfov,
	              ok ? "drew" : "draw FAILED,", B.tubes.size() + B.blobs.size(), g_ir_pod.depth_path.c_str());
	g_pod_note = b;
}
// at every draw: its scene draws counted, its camera taken; ours drawn at the first draw elsewhere after them
void pod_before_draw(ID3D11DeviceContext* ctx)
{
	if (g_pod.frame != g_frame || g_pod.drawn) return;
	if (g_ov_rt == g_pod.rt) {
		if (g_ov_ds == g_pod.ds) { g_pod.scene_draws++; if (!g_pod.cam_ok) pod_try_camera(); pod_ctx_keep(ctx); }
		return;
	}
	if (!g_ov_rt || g_pod.scene_draws < uint32_t(std::max(1.0, g_icfg["targeting_pod"]["min_scene_draws"].d(20)))) return;
	g_pod.drawn = true;
	pod_draw(ctx);
}

bool g_ov_registered = false;
void ov_bind(command_list* cmd, uint32_t count, const resource_view* rtvs, resource_view dsv)
{
	if (!g_last_queue || cmd != g_last_queue->get_immediate_command_list()) return;
	uint64_t rt = 0;
	uint32_t fmt = 0, smp = 0, rw = 0, rh = 0;
	if (count > 0 && rtvs && rtvs[0].handle) {
		ID3D11Resource* r = nullptr;
		reinterpret_cast<ID3D11View*>(rtvs[0].handle)->GetResource(&r);
		if (r) {
			rt = reinterpret_cast<uint64_t>(r);
			ID3D11Texture2D* t = nullptr;
			if (SUCCEEDED(r->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t)))) {
				D3D11_TEXTURE2D_DESC d; t->GetDesc(&d); fmt = d.Format; smp = d.SampleDesc.Count; rw = d.Width; rh = d.Height; t->Release();
			}
			r->Release();
		}
	}
	std::lock_guard<std::mutex> lk(g_mx);
	g_ov_rt = rt; g_ov_fmt = fmt; g_ov_samples = smp;
	if (fmt == DXGI_FORMAT_R16G16B16A16_FLOAT && dsv.handle && native_dsv_resource(dsv.handle) == g_depth_res) { g_hdr_res = rt; g_hdr_sd_binds++; }   // MSAA or not
	g_ov_ds = native_dsv_resource(dsv.handle);
	pod_bind(rt, fmt, smp, rw, rh, g_ov_ds);
}
void calib_capture(ID3D11DeviceContext* ctx);
bool g_calib_this_frame = false;
bool g_expo_measured_this_frame = false;
// cloud occlusion: which of DCS's resources belong to its clouds (the last three frames)
uint64_t g_cloud_in[3][8] = {};   // [0] this frame, [1] last frame, [2] the one before
int g_n_cloud_in[3] = {};
bool is_cloud_in(uint64_t r)
{
	if (!r) return false;
	for (int f = 0; f < 3; f++) for (int i = 0; i < g_n_cloud_in[f]; i++) if (g_cloud_in[f][i] == r) return true;
	return false;
}
// cloud occlusion (lead 2026-11-28): DCS's scene depth is backed up while our probes are in it, and restored
ID3D11Texture2D* g_depth_backup = nullptr;
D3D11_TEXTURE2D_DESC g_depth_backup_desc{};
bool g_restore_pending = false;
uint64_t g_early_frame = ~0ull;      // frame whose probes have been handled (written or not)
uint64_t g_cloud_near = 0, g_cloud_near_frame = ~0ull;   // where DCS's cloud amount for the probes is read, and when
int g_occl_fail_logged = 0;
bool backup_depth(ID3D11DeviceContext* ctx)
{
	ID3D11Texture2D* t = nullptr;
	if (!g_depth_res || FAILED(reinterpret_cast<ID3D11Resource*>(g_depth_res)->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t)))) return false;
	D3D11_TEXTURE2D_DESC d;
	t->GetDesc(&d);
	if (!g_depth_backup || std::memcmp(&d, &g_depth_backup_desc, sizeof d) != 0) {
		if (g_depth_backup) { g_depth_backup->Release(); g_depth_backup = nullptr; }
		D3D11_TEXTURE2D_DESC b = d;
		b.BindFlags = 0; b.CPUAccessFlags = 0; b.MiscFlags = 0; b.Usage = D3D11_USAGE_DEFAULT;
		if (FAILED(g_dev->CreateTexture2D(&b, nullptr, &g_depth_backup))) {
			b.BindFlags = d.BindFlags & (D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE);   // some drivers want a depth bind for MSAA depth copies
			if (FAILED(g_dev->CreateTexture2D(&b, nullptr, &g_depth_backup))) { g_depth_backup = nullptr; t->Release(); return false; }
		}
		g_depth_backup_desc = d;
	}
	ctx->CopyResource(g_depth_backup, t);
	t->Release();
	return true;
}
void restore_depth(ID3D11DeviceContext* ctx)
{
	if (!g_restore_pending) return;
	g_restore_pending = false;
	if (g_depth_backup && g_depth_res) ctx->CopyResource(reinterpret_cast<ID3D11Resource*>(g_depth_res), g_depth_backup);
}
// per-burst probes (lead 2026-11-28): a small patch of each burst's depth tells DCS's clouds where the burst is; how much
// cloud DCS finds in front of it is read back a few frames later and the whole burst is dimmed by it.
std::vector<ProbeRec> g_probe_next, g_probe_drawn;   // computed by impacts_frame (for the next frame) / written this frame
uint64_t g_probe_frame = ~0ull;
uint64_t g_probe_copied_frame = ~0ull;   // (probe_copy: once a frame - right after the march, or at the composite)
std::unordered_map<ProbeKey, float, ProbeKeyHash> g_shot_T;          // probe -> transmittance of the cloud in front (1 = clear)
std::unordered_map<ProbeKey, double, ProbeKeyHash> g_shot_T_at;      // probe -> when its last reading came in (s, performance counter)
struct ProbeReadback { ID3D11Texture2D* tex = nullptr; D3D11_TEXTURE2D_DESC desc{}; uint64_t frame = 0; std::vector<ProbeKey> ids; bool pending = false; };
ProbeReadback g_rb[4];
int g_rb_i = 0;
extern const int PROBE_MAX = 48;   // (bursts' probes and the trails' points, see impacts_frame)
float half_to_float(uint16_t h)
{
	const uint32_t s = (h >> 15) & 1, e = (h >> 10) & 31, m = h & 1023;
	float v;
	if (e == 0) v = std::ldexp(float(m), -24);
	else if (e == 31) v = m ? NAN : INFINITY;
	else v = std::ldexp(float(m | 1024), int(e) - 25);
	return s ? -v : v;
}
// copy DCS's cloud amount at each probe, for reading a few frames later
void probe_copy(ID3D11DeviceContext* ctx)
{
	if (g_probe_frame != g_frame || g_cloud_near_frame != g_frame || !g_cloud_near || g_probe_drawn.empty() || g_probe_copied_frame == g_frame) return;
	ID3D11Texture2D* src = nullptr;
	if (FAILED(reinterpret_cast<ID3D11Resource*>(g_cloud_near)->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&src)))) return;
	D3D11_TEXTURE2D_DESC sd;
	src->GetDesc(&sd);
	ProbeReadback& rb = g_rb[g_rb_i];
	if (rb.pending || sd.SampleDesc.Count != 1 || sd.ArraySize < 1 || sd.Width == 0) { src->Release(); return; }   // still waiting for that slot
	D3D11_TEXTURE2D_DESC d{UINT(PROBE_MAX * 2), UINT(2 * std::min<UINT>(sd.ArraySize, 4)), 1, 1, sd.Format, {1, 0}, D3D11_USAGE_STAGING, 0, D3D11_CPU_ACCESS_READ, 0};
	if (!rb.tex || std::memcmp(&d, &rb.desc, sizeof d) != 0) {
		if (rb.tex) { rb.tex->Release(); rb.tex = nullptr; }
		if (FAILED(g_dev->CreateTexture2D(&d, nullptr, &rb.tex))) { rb.tex = nullptr; src->Release(); return; }
		rb.desc = d;
	}
	const UINT fx = std::max<UINT>(1, g_depth_w / sd.Width), fy = std::max<UINT>(1, g_depth_h / sd.Height);   // 4 at 1920x1080 -> 480x270
	rb.ids.clear();
	for (size_t i = 0; i < g_probe_drawn.size() && int(i) < PROBE_MAX; i++) {
		const ProbeRec& p = g_probe_drawn[i];
		const UINT qx = std::min<UINT>(UINT(p.x) / fx, sd.Width - 2), qy = std::min<UINT>(UINT(p.y) / fy, sd.Height - 2);
		for (UINT sl = 0; sl < std::min<UINT>(sd.ArraySize, 4); sl++) {
			D3D11_BOX box{qx, qy, 0, qx + 2, qy + 2, 1};
			ctx->CopySubresourceRegion(rb.tex, 0, UINT(i * 2), sl * 2, 0, src, D3D11CalcSubresource(0, sl, sd.MipLevels), &box);
		}
		rb.ids.push_back(p.key);
	}
	src->Release();
	rb.frame = g_frame; rb.pending = true;
	g_probe_copied_frame = g_frame;
	g_rb_i = (g_rb_i + 1) % 4;
}
// cloud occlusion without a hole (the project lead 2026-12-18: probe squares still seen over clouds, fire and debris
// after every refill fix): the probe's depth reaches the picture only through DCS's quarter-res cloud textures - the
// depth reduction (near/far) and the march (its outputs). Their texels at each probe are saved just before each of
// those passes writes them (they still hold the frame before's), the probe's reading is taken right after the march,
// and the saved texels are written back before anything else reads them. The upsample, the temporal blend and the
// composite then never see a probe: no hole in the picture or in DCS's history, and no refill. cloud_probe_restore
// (live, default on); off = the refill as before. The refill also runs on any probe frame where this did not happen.
struct MarchSave { ID3D11Texture2D* res = nullptr; ID3D11Texture2D* bak = nullptr; D3D11_TEXTURE2D_DESC bd{}; UINT bw = 0, slices = 0, mips = 1; std::vector<D3D11_BOX> boxes; };
std::vector<MarchSave> g_msave;          // this probe frame's saved texels (each resource once)
ID3D11Texture2D* g_msave_pool[8] = {};   // backup textures, reused frame to frame
D3D11_TEXTURE2D_DESC g_msave_pool_d[8] = {};
bool g_march_pending = false;            // saved, the march has run or is running: restore at the next other pass
uint64_t g_march_seen_frame = ~0ull, g_march_fixed_frame = ~0ull;
int g_msave_fail_logged = 0;
double g_msave_ms = 0, g_mrest_ms = 0, g_heal_ms = 0;   // last probe frame's save (both passes) / restore, last refill (CPU, ms)
unsigned g_msave_copies = 0, g_heal_wins = 0;
double qpc_ms(const LARGE_INTEGER& a) { LARGE_INTEGER b; QueryPerformanceCounter(&b); return g_qpf.QuadPart ? 1000.0 * double(b.QuadPart - a.QuadPart) / double(g_qpf.QuadPart) : 0.0; }
bool cloud_restore_wanted() { return g_icfg["cloud_probe_restore"].type == mfx::Json::Null || g_icfg["cloud_probe_restore"].b; }
// save the probe boxes of every texture bound as a compute UAV now (before the dispatch writes them)
void march_save_uavs_(ID3D11DeviceContext* ctx);
void march_save_uavs(ID3D11DeviceContext* ctx)
{
	LARGE_INTEGER q; QueryPerformanceCounter(&q);
	if (!g_march_pending) { g_msave_ms = 0; g_msave_copies = 0; }   // (the frame's first save)
	march_save_uavs_(ctx);
	g_msave_ms += qpc_ms(q);
}
void march_save_uavs_(ID3D11DeviceContext* ctx)
{
	ID3D11UnorderedAccessView* u[4] = {};
	ctx->CSGetUnorderedAccessViews(0, 4, u);
	const int psz = int(g_icfg["cloud_probe_px"].d(8)), mg = std::clamp(int(g_icfg["cloud_probe_restore_margin"].d(0)), 0, 4);
	for (int k = 0; k < 4; k++) {
		if (!u[k]) continue;
		ID3D11Resource* r = nullptr;
		u[k]->GetResource(&r);
		u[k]->Release();
		ID3D11Texture2D* t = nullptr;
		if (r) { r->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t)); r->Release(); }
		if (!t) continue;
		bool have = false;
		for (auto& ms : g_msave) have |= ms.res == t;
		D3D11_TEXTURE2D_DESC d;
		t->GetDesc(&d);
		const UINT slices = std::min<UINT>(d.ArraySize, 8);
		if (have || g_msave.size() >= 8 || d.SampleDesc.Count != 1 || d.Width == 0 || d.Height == 0 || (d.BindFlags & D3D11_BIND_DEPTH_STENCIL)) { t->Release(); continue; }
		const UINT fx = std::max<UINT>(1, g_depth_w / d.Width), fy = std::max<UINT>(1, g_depth_h / d.Height);
		const UINT bw = UINT((psz + int(fx) - 1) / int(fx)) + 1 + 2 * UINT(mg), bh = UINT((psz + int(fy) - 1) / int(fy)) + 1 + 2 * UINT(mg);
		MarchSave ms;
		ms.res = t; ms.bw = bw; ms.slices = slices; ms.mips = d.MipLevels;
		for (size_t i = 0; i < g_probe_drawn.size() && int(i) < PROBE_MAX; i++) {
			const ProbeRec& p = g_probe_drawn[i];
			const int x0 = std::max(0, p.x / int(fx) - mg), y0 = std::max(0, p.y / int(fy) - mg);
			const int x1 = std::min(int(d.Width), (p.x + psz + int(fx) - 1) / int(fx) + mg), y1 = std::min(int(d.Height), (p.y + psz + int(fy) - 1) / int(fy) + mg);
			if (x1 <= x0 || y1 <= y0) continue;
			ms.boxes.push_back({UINT(x0), UINT(y0), 0, UINT(std::min(x1, x0 + int(bw))), UINT(std::min(y1, y0 + int(bh))), 1});
		}
		D3D11_TEXTURE2D_DESC b{UINT(PROBE_MAX) * bw, bh, 1, slices, d.Format, {1, 0}, D3D11_USAGE_DEFAULT, 0, 0, 0};
		const size_t pi = g_msave.size();
		if (!g_msave_pool[pi] || std::memcmp(&b, &g_msave_pool_d[pi], sizeof b) != 0) {
			if (g_msave_pool[pi]) { g_msave_pool[pi]->Release(); g_msave_pool[pi] = nullptr; }
			if (FAILED(g_dev->CreateTexture2D(&b, nullptr, &g_msave_pool[pi]))) {
				g_msave_pool[pi] = nullptr;
				if (g_msave_fail_logged++ < 3) logf("cloud occlusion: could not make a %ux%ux%u backup (fmt %u) - refill instead", b.Width, b.Height, b.ArraySize, unsigned(d.Format));
				t->Release(); continue;
			}
			g_msave_pool_d[pi] = b;
		}
		ms.bak = g_msave_pool[pi]; ms.bd = b;
		for (size_t i = 0; i < ms.boxes.size(); i++)
			for (UINT sl = 0; sl < slices; sl++)
				ctx->CopySubresourceRegion(ms.bak, D3D11CalcSubresource(0, sl, 1), UINT(i) * bw, 0, 0, t, D3D11CalcSubresource(0, sl, d.MipLevels), &ms.boxes[i]); 
		g_msave_copies += unsigned(ms.boxes.size() * slices);
		g_msave.push_back(std::move(ms));
	}
}
void probe_copy(ID3D11DeviceContext* ctx);
void march_drop() { for (auto& ms : g_msave) if (ms.res) ms.res->Release(); g_msave.clear(); g_march_pending = false; }
// after the march: the reading first, then every saved texel back
void march_restore(ID3D11DeviceContext* ctx)
{
	if (!g_march_pending) return;
	probe_copy(ctx);
	LARGE_INTEGER q; QueryPerformanceCounter(&q);
	for (auto& ms : g_msave)
		for (size_t i = 0; i < ms.boxes.size(); i++) {
			const D3D11_BOX& bx = ms.boxes[i];
			const D3D11_BOX src{UINT(i) * ms.bw, 0, 0, UINT(i) * ms.bw + (bx.right - bx.left), bx.bottom - bx.top, 1};
			for (UINT sl = 0; sl < ms.slices; sl++)
				ctx->CopySubresourceRegion(ms.res, D3D11CalcSubresource(0, sl, ms.mips), bx.left, bx.top, 0, ms.bak, D3D11CalcSubresource(0, sl, 1), &src);
		}
	if (!g_msave.empty()) g_march_fixed_frame = g_frame;
	march_drop();
	g_mrest_ms = qpc_ms(q);
}
// a few frames later, without waiting: each burst's cloud transmittance, eased in over time (lead 2026-12-02: eased
// per reading it was nearly raw at high frame rates, and the reading's frame-to-frame noise flickered the whole burst)
void probe_read(ID3D11DeviceContext* ctx)
{
	LARGE_INTEGER qn; QueryPerformanceCounter(&qn);
	const double now_s = g_qpf.QuadPart ? double(qn.QuadPart) / double(g_qpf.QuadPart) : 0.0;
	for (auto& rb : g_rb) {
		if (!rb.pending || !rb.tex || g_frame < rb.frame + 3) continue;
		D3D11_MAPPED_SUBRESOURCE m;
		if (ctx->Map(rb.tex, 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &m) != S_OK) continue;
		const bool f16 = rb.desc.Format == DXGI_FORMAT_R16G16B16A16_FLOAT || rb.desc.Format == DXGI_FORMAT_R16G16B16A16_TYPELESS;
		const UINT rows = rb.desc.Height;
		const double tau = g_icfg["cloud_probe_smooth_s"].d(0.25);
		for (size_t i = 0; i < rb.ids.size(); i++) {
			// the LOWEST of the samples, not their mean (the project lead 2026-12-02: a burst in front of clouds faded
			// with the camera's position): DCS refreshes only some of its cloud samples each frame, so with a probe
			// every Nth frame most of the samples copied never saw the probe and hold all the cloud on the line of
			// sight, behind the burst too (measured: mean 0.25 clear with a probe every 4th frame, 1.00 every frame, same
			// burst). A stale sample can only hold more cloud than a fresh one, so the lowest is the one that saw it.
			double op = 1.0; int n = 0;
			for (UINT y = 0; y < rows; y++)
				for (UINT x = 0; x < 2; x++) {
					const unsigned char* px = static_cast<const unsigned char*>(m.pData) + size_t(y) * m.RowPitch + (i * 2 + x) * (f16 ? 8 : 16);
					float a;
					if (f16) { uint16_t h; std::memcpy(&h, px + 6, 2); a = half_to_float(h); } else std::memcpy(&a, px + 12, 4);
					if (std::isfinite(a)) { op = std::min(op, double(std::clamp(a, 0.0f, 1.0f))); n++; }
				}
			if (!n) continue;
			const float T = float(1.0 - op);
			auto it = g_shot_T.find(rb.ids[i]);
			auto at = g_shot_T_at.find(rb.ids[i]);
			if (it == g_shot_T.end() || at == g_shot_T_at.end()) g_shot_T[rb.ids[i]] = T;   // first reading: at once
			else it->second = float(std::clamp(mfx::ease_over_time(it->second, T, now_s - at->second, tau), 0.0, 1.0));
			g_shot_T_at[rb.ids[i]] = now_s;
		}
		ctx->Unmap(rb.tex, 0);
		rb.pending = false;
	}
}
bool cloud_occlusion_wanted();
bool impacts_frame(int stage);
// refill the probe patches, which DCS's clouds leave without the cloud behind them (before our smoke goes over)
uint64_t g_heal_frame = ~0ull;   // frame whose probe patches have been refilled (once a frame, at the earliest call)
void heal_probe_patches(ID3D11DeviceContext* ctx)
{
	if (g_heal_frame == g_frame) return;
	g_heal_frame = g_frame;
	if (g_probe_frame != ~0ull && g_march_fixed_frame == g_probe_frame) return;   // no hole was left (march_restore)
	// (and on the frames after it: DCS carries its clouds over from frame to frame, so a probe's hole stays in them for a
	// few frames - refilled on the probe frame only, it showed on the frames between as squares flashing where a missile's
	// smoke went into a cloud, the project lead 2026-12-18. cloud_probe_heal_hold: frames after a probe frame still
	// refilled at the probe frame's places; default up to the next probe frame; 0 = the probe frame only. Live)
	const uint64_t hold = uint64_t(std::clamp(g_icfg["cloud_probe_heal_hold"].d(std::max(1.0, g_icfg["cloud_probe_every"].d(4)) - 1.0), 0.0, 16.0));
	if (g_probe_frame != ~0ull && g_frame >= g_probe_frame && g_frame - g_probe_frame <= hold && !g_probe_drawn.empty() &&
	    (g_icfg["cloud_probe_heal"].type == mfx::Json::Null || g_icfg["cloud_probe_heal"].b)) {
		const int psz = int(g_icfg["cloud_probe_px"].d(8)), m = std::clamp(int(g_icfg["cloud_probe_heal_margin"].d(2)), 0, 16), S = psz + 2 * m + 2;
		std::vector<mfx::ImpactsRenderer::HealWin> Wn;
		// (not where the cloud in front of the probe is solid - its last reading below cloud_probe_heal_min_T: the hole is
		// behind that cloud and cannot be seen, but the refill smeared a flat square over the cloud's texture, with our
		// smoke hidden in the cloud and nothing over it - squares over smoke inside a cloud deck, moving as the probes
		// took turns, the project lead 2026-12-18. 0 = refill every patch. Live)
		const float heal_min_T = float(std::max(0.0, g_icfg["cloud_probe_heal_min_T"].d(0.02)));
		for (auto& p : g_probe_drawn) {
			if (heal_min_T > 0) { auto it = g_shot_T.find(p.key); if (it != g_shot_T.end() && it->second < heal_min_T) continue; }
			const int x = p.x - m - 1, y = p.y - m - 1;
			if (x >= 0 && y >= 0 && x + S <= int(g_depth_w) && y + S <= int(g_depth_h) && int(Wn.size()) < PROBE_MAX) Wn.push_back({x, y});
		}
		ID3D11Texture2D* hdr = nullptr;
		reinterpret_cast<ID3D11Resource*>(g_hdr_res)->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&hdr));
		if (hdr) {
			LARGE_INTEGER q; QueryPerformanceCounter(&q);
			g_ir.heal_probes(ctx, hdr, S, Wn, [](const char* m2) { logf("%s", m2); });
			g_heal_ms = qpc_ms(q); g_heal_wins = unsigned(Wn.size());
			hdr->Release();
		}
	}
}
bool cloud_occlusion_wanted()
{
	if (g_shots.empty() || !g_icfg_ok || !g_comp_seen_prev || !g_hdr_res || !g_depth_res || g_imp_off) return false;
	if (g_icfg["cloud_occlusion"].type == mfx::Json::Null ? false : !g_icfg["cloud_occlusion"].b) return false;   // default on
	return g_icfg["draw_stage"].type == mfx::Json::Str && (g_icfg["draw_stage"].str == "hdr_after_clouds" || g_icfg["draw_stage"].str == "hdr_after_effects");
}
// cloud occlusion: the probes go in, and the scene depth is restored, at the right moments of DCS's frame
bool ov_dispatch(command_list* cmd, uint32_t, uint32_t, uint32_t)
{
	const bool occl = cloud_occlusion_wanted() || g_restore_pending || g_march_pending;
	if (!occl || !g_last_queue || cmd != g_last_queue->get_immediate_command_list()) return false;
	std::lock_guard<std::mutex> lk(g_mx);
	auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native());
	bool march_now = false;   // this dispatch reads the depth reduction's output (DCS's cloud march)
	if (g_march_pending) {
		ID3D11ShaderResourceView* v[8] = {};
		ctx->CSGetShaderResources(0, 8, v);
		for (int i = 0; i < 8; i++) {
			if (!v[i]) continue;
			ID3D11Resource* r = nullptr;
			v[i]->GetResource(&r);
			if (r && is_cloud_in(reinterpret_cast<uint64_t>(r))) march_now = true;
			if (r) r->Release();
			v[i]->Release();
		}
		if (!march_now && g_march_seen_frame == g_frame) march_restore(ctx);   // the march is done: the next pass is something else
	}
	if (occl) {
		if (g_restore_pending) restore_depth(ctx);   // the probes have done their work: DCS's depth back as it was
		else if (g_early_frame != g_frame && cloud_occlusion_wanted()) {
			// the moment for the probes
			ID3D11ShaderResourceView* v[2] = {};
			ctx->CSGetShaderResources(0, 2, v);
			bool reads_depth = false;
			for (int i = 0; i < 2; i++) {
				if (!v[i]) continue;
				ID3D11Resource* r = nullptr;
				v[i]->GetResource(&r);
				if (r && reinterpret_cast<uint64_t>(r) == g_depth_res) reads_depth = true;
				if (r) r->Release();
				v[i]->Release();
			}
			bool writes_in = false;
			if (reads_depth) {
				ID3D11UnorderedAccessView* u[4] = {};
				ctx->CSGetUnorderedAccessViews(0, 4, u);
				for (int i = 0; i < 4; i++) {
					if (!u[i]) continue;
					ID3D11Resource* r = nullptr;
					u[i]->GetResource(&r);
					if (r && is_cloud_in(reinterpret_cast<uint64_t>(r))) writes_in = true;
					if (r) r->Release();
					u[i]->Release();
				}
			}
			if (writes_in) {
				g_early_frame = g_frame;   // once per frame, drawn or not
				std::vector<mfx::ImpactsRenderer::Probe> P;
				const int sz = int(g_icfg["cloud_probe_px"].d(8));
				for (auto& p : g_probe_next)
					if (int(P.size()) < PROBE_MAX) P.push_back({p.x, p.y, sz, p.raw});
				// lead 2026-12-02: a probe leaves a small hole in the clouds, and DCS carries the clouds over from frame
				// to frame, so holes from earlier frames (the probe moves with the burst and the view) showed round the
				// burst as flicker. Probe only every cloud_probe_every-th frame; the reading is held in between.
				const int every = std::max(1, int(g_icfg["cloud_probe_every"].d(4)));
				if (!P.empty() && g_frame % uint64_t(every) == 0) {
					if (backup_depth(ctx)) {
						g_restore_pending = true;
						if (g_march_pending) march_drop();   // (a frame whose march was never seen)
						const std::vector<ProbeRec> prev_drawn = g_probe_drawn;
						g_probe_drawn = g_probe_next;   // (the boxes to save are this frame's)
						if (cloud_restore_wanted()) { march_save_uavs(ctx); g_march_pending = !g_msave.empty(); }   // near/far, before this pass writes it
						if (g_ir.probes(ctx, reinterpret_cast<ID3D11Resource*>(g_depth_res), int(g_depth_w), int(g_depth_h), P)) {
							g_probe_frame = g_frame;
						} else { g_probe_drawn = prev_drawn; march_drop(); restore_depth(ctx); }   // nothing written: nothing to undo
					} else if (g_occl_fail_logged++ < 3) logf("cloud occlusion: could not back up DCS's scene depth - no probes");
				}
			}
		}
		// where DCS's cloud amount for the probes can be read
		{
			ID3D11ShaderResourceView* v[8] = {};
			ctx->CSGetShaderResources(0, 8, v);
			bool reads_in = false;
			for (int i = 0; i < 8; i++) {
				if (!v[i]) continue;
				ID3D11Resource* r = nullptr;
				v[i]->GetResource(&r);
				if (r && is_cloud_in(reinterpret_cast<uint64_t>(r))) reads_in = true;
				if (r) r->Release();
				v[i]->Release();
			}
			if (reads_in) {
				ID3D11UnorderedAccessView* out = nullptr;
				ctx->CSGetUnorderedAccessViews(0, 1, &out);
				if (out) {
					ID3D11Resource* r = nullptr;
					out->GetResource(&r);
					if (r && !is_cloud_in(reinterpret_cast<uint64_t>(r))) { g_cloud_near = reinterpret_cast<uint64_t>(r); g_cloud_near_frame = g_frame; }
					if (r) r->Release();
					out->Release();
				}
				// the march's outputs, before it writes them (each once: a march in several dispatches is saved at its first)
				if (g_march_pending && g_probe_frame == g_frame) { march_save_uavs(ctx); g_march_seen_frame = g_frame; }
			}
		}
	}
	return false;
}

bool g_comp_now = false;   // the current draw puts DCS's clouds into the picture
// whether the bound pixel shader reads the scene depth as a texture (only asked for depth-less draws into the HDR scene)
bool ps_reads_scene_depth(ID3D11DeviceContext* ctx)
{
	if (!ctx || !g_depth_res) return false;
	ID3D11ShaderResourceView* v[16] = {};
	ctx->PSGetShaderResources(0, 16, v);
	bool hit = false;
	for (auto* sv : v) {
		if (!sv) continue;
		ID3D11Resource* r = nullptr;
		sv->GetResource(&r);
		if (r && reinterpret_cast<uint64_t>(r) == g_depth_res) hit = true;
		if (r) r->Release();
		sv->Release();
	}
	return hit;
}
void ov_before_draw(command_list* cmd)
{
	if (!g_last_queue || cmd != g_last_queue->get_immediate_command_list()) return;
	std::lock_guard<std::mutex> lk(g_mx);
	if (g_march_pending && g_march_seen_frame == g_frame) march_restore(reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native()));   // (the march done, a draw next)
	pod_before_draw(reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native()));   // the targeting pod's picture
	if (g_ov_fmt == DXGI_FORMAT_R16G16B16A16_FLOAT && g_ov_ds) {   // (MSAA or not)
		g_hdr_draws[g_ov_ds]++;
		if (g_ov_ds == g_depth_res) g_hdr_ok_frame = g_frame;   // the proper draw point exists this frame (shots or not)
	}
	// a scene draw: the clouds' shadow volume it lights with, for our smoke later in the frame
	if (!g_shots.empty() && g_hdr_res && g_ov_rt == g_hdr_res && g_ov_ds && g_ov_ds == g_depth_res && g_shade_srv_frame != g_frame)
		shade_srv_keep(reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native()));
	if (g_hdr_res && g_ov_rt == g_hdr_res && g_ov_ds && g_ov_ds == g_depth_res) {
		main_ctx_keep(reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native()));   // (render lag)
		if (g_perframe_seen_frame != g_frame) {   // DCS's per-frame constants (its frame's sim time): every one it uses
			g_perframe_seen_frame = g_frame;
			ID3D11Buffer* b = nullptr;
			reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native())->PSGetConstantBuffers(6, 1, &b);
			if (b) {
				const uint64_t r = reinterpret_cast<uint64_t>(static_cast<ID3D11Resource*>(b));
				if (!is_perframe(r)) { g_perframe_set[g_perframe_next] = r; g_perframe_next = (g_perframe_next + 1) % 4; g_perframe_changes++; }
				g_perframe_res = r; g_perframe_found++; b->Release();
			}
		}
	}

	// the draw that puts DCS's clouds into the picture (recognised with MSAA on and off)
	const bool comp_now = g_hdr_res && g_ov_rt == g_hdr_res && g_hdr_scene_seen && g_ov_ds != g_depth_res &&
	                      (g_ov_ds || ps_reads_scene_depth(reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native())));
	g_comp_now = comp_now;
	if (g_hdr_res && g_ov_rt == g_hdr_res && (g_ov_ds || comp_now)) {   // (every frame, shots or not: next frame's draw point needs it)
		if (g_ov_ds == g_depth_res) {
			g_hdr_scene_seen = true;
		} else if (comp_now) {
			if (g_comp_draws == 0) {
				restore_depth(reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native()));   // (before DCS's clouds go into the picture)
				probe_copy(reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native()));      // DCS's cloud amount at our probes
			}
			if (g_comp_draws == 0) {   // DCS's cloud resources this frame
				auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native());
				ID3D11ShaderResourceView* v[32] = {};
				ctx->PSGetShaderResources(0, 32, v);
				g_n_cloud_in[0] = 0;
				for (int i = 0; i < 32; i++) {
					if (!v[i]) continue;
					ID3D11Resource* r = nullptr;
					v[i]->GetResource(&r);
					if (r && reinterpret_cast<uint64_t>(r) != g_depth_res && g_n_cloud_in[0] < 8) g_cloud_in[0][g_n_cloud_in[0]++] = reinterpret_cast<uint64_t>(r);
					if (r) r->Release();
					v[i]->Release();
				}
			}
			g_comp_draws++;
			if (!g_shots.empty() && g_sd_list.size() < 1500) g_sd_list += " C";   // the clouds going into the picture, in the logged list
		}
	}
#ifdef MFX_DEV_TOOLS
	dev_tools_before_draw(reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native()));
#endif
	// at the overlay point (tonemapped scene in the back buffer, before DCS's 2D overlay): exposure + calibration
	if (!g_calib_this_frame && g_ov_rt && g_ov_rt == g_bb_res && g_ov_ds && g_ov_ds != g_depth_res && g_hdr_res &&
	    g_icfg["exposure_match"].b && !g_expo_measured_this_frame) {
		g_expo_measured_this_frame = true;
		expo_measure(reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native()));
	}
	if (g_calib_pending > 0 && !g_calib_this_frame && g_ov_rt && g_ov_rt == g_bb_res && g_ov_ds && g_ov_ds != g_depth_res && g_hdr_res) {
		g_calib_this_frame = true;
		calib_capture(reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native()));
	}
	if (!g_shots.empty() && g_hdr_res && g_ov_rt == g_hdr_res && g_ov_ds == g_depth_res && g_ov_ds != 0 && g_sd_list.size() < 1500) {
		char b[40];
		std::snprintf(b, sizeof b, "%s%c%u%s", g_sd_list.empty() ? "" : " ", g_cur_indexed ? 'i' : 'v', g_cur_count,
		              g_cur_inst > 1 ? ("x" + std::to_string(g_cur_inst)).c_str() : "");
		g_sd_list += b;
		g_sd_tok.push_back(std::string(1, g_cur_indexed ? 'i' : 'v') + std::to_string(g_cur_count));
	}
	if (g_drawn_this_frame || g_shots.empty() || g_ov_rt == 0) return;
	const std::string stage = g_icfg["draw_stage"].type == mfx::Json::Str ? g_icfg["draw_stage"].str : "overlay";
	if (stage == "hdr_after_clouds" && g_comp_seen_prev) {
		// lead 2026-11-28: drawn before DCS's clouds, our smoke had hard edges against them and switched between in front
		// of and behind the same cloud as the camera turned. Draw right after the clouds are in the picture, at the first
		// draw of any kind (often nothing else is drawn into the scene after them) and before contrails and missile smoke.
		const bool comp_draw = g_comp_now;
		if (g_hdr_res && g_comp_draws > 0 && g_comp_draws >= g_comp_draws_prev && !comp_draw) {
			auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native());
			restore_depth(ctx);   // (normally done already)
			heal_probe_patches(ctx);
			if (!g_drawn_this_frame) {   // into the HDR scene, here (stage 3 needs it bound with the scene depth; else stage 4 binds it)
				const bool scene_bound = g_ov_rt == g_hdr_res && g_ov_ds == g_depth_res && g_ov_ds != 0;
				g_drawn_this_frame = impacts_frame(scene_bound ? 3 : 4);
				if (g_drawn_this_frame && g_sd_list.size() < 1500) g_sd_list += " *";   // our smoke, in the logged list
			}
			return;
		}
		if (g_ov_rt == g_bb_res && g_ov_ds != 0 && g_ov_ds != g_depth_res) g_drawn_this_frame = impacts_frame(1);   // never reached it
		return;
	}
	if (stage == "hdr_after_effects" && g_comp_seen_prev) {
		// (the project lead 2026-12-18: the game's own smoke showed through ours with hard edges where our depth cut it
		// off) after the clouds AND after the game's own transparent effects - its smoke, fire, contrails, all drawn into
		// the scene with its depth after the clouds - so our smoke blends over them with its own soft opacity. Here: the
		// first draw after the clouds that is not into the scene with its depth (the game has moved on); the scene is
		// bound by us (stage 4).
		const bool in_scene = g_hdr_res && g_ov_rt == g_hdr_res && g_ov_ds == g_depth_res && g_ov_ds != 0;
		// the probe patches are refilled straight after the clouds, at the first draw after them (where hdr_after_clouds
		// does it), BEFORE the game's own smoke, fire and contrails: refilled at our draw point, each patch's square was
		// painted over whatever the game had drawn there since, and every 4th frame (the probe frames) up to 48 squares
		// flashed wherever the effects were busy (the project lead 2026-12-18; gone with cloud_occlusion off). The
		// scene depth is already restored here (at the first cloud draw), so nothing after this sees the probes.
		if (g_hdr_res && g_comp_draws > 0 && g_comp_draws >= g_comp_draws_prev && !g_comp_now)
			heal_probe_patches(reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native()));
		if (g_hdr_res && g_comp_draws > 0 && g_comp_draws >= g_comp_draws_prev && !g_comp_now && !in_scene) {
			auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native());
			restore_depth(ctx);
			heal_probe_patches(ctx);   // (done already, straight after the clouds; here only if that moment was missed)
			g_drawn_this_frame = impacts_frame(4);
			if (g_drawn_this_frame && g_sd_list.size() < 1500) g_sd_list += " *";
			return;
		}
		if (g_ov_rt == g_bb_res && g_ov_ds != 0 && g_ov_ds != g_depth_res) g_drawn_this_frame = impacts_frame(1);   // never reached it
		return;
	}
	// (hdr_after_clouds and hdr_after_effects without volumetric clouds: as hdr_n - with no clouds the game draws no cloud
	// composite, so neither draw point ever comes; the project lead 2026-12-18 saw nothing at all with the "nothing" cloud
	// preset after hdr_after_effects became the default, which had no such fallback)
	if (stage == "hdr_n" || stage == "hdr_after_clouds" || stage == "hdr_after_effects") {
		// draw before the hdr_draw_index-th draw into the HDR scene with the scene depth
		if (g_hdr_res && g_ov_rt == g_hdr_res && g_ov_ds == g_depth_res && g_ov_ds != 0) {
			if (g_sd_target < 0) {
				// or right after the draw named by hdr_after_draw, found in the previous frame
				g_sd_target = int(g_icfg["hdr_draw_index"].d(0));
				const std::string sig = g_icfg["hdr_after_draw"].type == mfx::Json::Str ? g_icfg["hdr_after_draw"].str : "";
				bool found = false;
				for (size_t k = 0; !sig.empty() && k < g_sd_tok_prev.size(); k++)
					if (g_sd_tok_prev[k] == sig) { g_sd_target = int(k) + 1; found = true; break; }
				static uint64_t warned = 0;
				if (!sig.empty() && !found && !g_sd_tok_prev.empty() && GetTickCount64() - warned > 10000) {
					warned = GetTickCount64();
					logf("impacts: hdr_after_draw '%s' not seen last frame - drawing before #%d", sig.c_str(), g_sd_target);
				}
			}
			if (g_hdr_sd_draws >= g_sd_target) {
				g_drawn_this_frame = impacts_frame(3);
				if (g_drawn_this_frame) { const size_t k = g_sd_list.rfind(' '); g_sd_list.insert(k == std::string::npos ? 0 : k + 1, "*"); }
			}
			g_hdr_sd_draws++;
			return;
		}
		// the scene was finished before our turn: draw into it now - once as many scene draws as last frame have happened,
		// so a stray draw cannot pull us in early
		if (g_hdr_res && g_hdr_sd_draws > 0 && g_sd_target >= g_hdr_sd_draws && g_hdr_sd_draws >= int(g_sd_tok_prev.size())) {
			g_drawn_this_frame = impacts_frame(4);
			if (g_drawn_this_frame) g_sd_list += " *end";
			return;
		}
		if (g_ov_rt == g_bb_res && g_ov_ds != 0 && g_ov_ds != g_depth_res) g_drawn_this_frame = impacts_frame(1);
		return;
	}
	if (stage == "hdr_mid") {
		// before the first draw of the hdr_mid_bind-th binding of the HDR scene with the scene depth (older draw point)
		if (g_hdr_res && g_ov_rt == g_hdr_res && g_ov_ds == g_depth_res && g_hdr_sd_binds >= int(g_icfg["hdr_mid_bind"].d(2))) {
			g_drawn_this_frame = impacts_frame(3);
			return;
		}
		if (g_ov_rt == g_bb_res && g_ov_ds != 0 && g_ov_ds != g_depth_res) g_drawn_this_frame = impacts_frame(1);
		return;
	}
	if (stage == "hdr_late") {
		// after hdr_late_after full-screen draws into the HDR scene (older draw point); if the frame never gets there, the
		// overlay point below draws us instead
		const int after = int(g_icfg["hdr_late_after"].d(2));
		if (g_hdr_res && g_ov_rt == g_hdr_res && g_ov_ds == 0) {   // one of those full-screen draws: after `after` of them, before the next
			if (g_hdr_nodepth_draws >= after) g_drawn_this_frame = impacts_frame(4);
			g_hdr_nodepth_draws++;
			return;
		}
		if (g_hdr_res && g_ov_rt != g_hdr_res && g_hdr_nodepth_draws >= after) {
			g_drawn_this_frame = impacts_frame(4);
			return;
		}
		if (g_ov_rt == g_bb_res && g_ov_ds != 0 && g_ov_ds != g_depth_res) g_drawn_this_frame = impacts_frame(1);
		return;
	}
	if (stage == "hdr") {
		// first draw into a 16-bit float HDR target against the scene depth (trace event 99: forward passes, before the
		// cockpit glass / HUD). Colours are LDR display values scaled by hdr_gain until calibrated against DCS's tonemap.
		if (g_ov_fmt == DXGI_FORMAT_R16G16B16A16_FLOAT && g_ov_ds == g_depth_res && g_ov_ds != 0)
			g_drawn_this_frame = impacts_frame(3);
		return;
	}
	if (stage != "overlay" || g_ov_rt != g_bb_res || g_ov_ds == 0 || g_ov_ds == g_depth_res) return;
	g_drawn_this_frame = impacts_frame(1);
}
// an indirect draw after a masked trail: the game's blend state back first (it may not bind its own again)

bool ov_indirect(command_list* c, reshade::api::indirect_command type, reshade::api::resource, uint64_t, uint32_t, uint32_t)
{
	if (type != reshade::api::indirect_command::dispatch) mask_restore(c);
	return false;
}
bool ov_draw(command_list* c, uint32_t n, uint32_t inst, uint32_t, uint32_t) { mask_restore(c); g_cur_count = n; g_cur_inst = inst; g_cur_indexed = false; ov_before_draw(c); return gfx_skip(c) || fx_skip(c, n); }
bool ov_draw_indexed(command_list* c, uint32_t n, uint32_t inst, uint32_t fi, int32_t vo, uint32_t fin) { mask_restore(c); g_cur_count = n; g_cur_inst = inst; g_cur_indexed = true; g_cur_fi = fi; g_cur_vo = vo; ov_before_draw(c); return fx_skip(c, n); }

void calib_capture(ID3D11DeviceContext* ctx)
{
	if (!g_dev) return;
	CreateDirectoryW((g_base + L"calib").c_str(), nullptr);
	SYSTEMTIME st;
	GetLocalTime(&st);
	wchar_t stem[96];
	swprintf(stem, 96, L"calib\\%02d%02d%02d_%03d_", st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);
	ID3D11Texture2D *hdr = nullptr, *bb = native_back_buffer(g_last_sc);
	reinterpret_cast<ID3D11Resource*>(g_hdr_res)->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&hdr));
	std::vector<float> fh, fl;
	uint32_t hw = 0, hh = 0, lw = 0, lh = 0;
	DXGI_FORMAT hf = DXGI_FORMAT_UNKNOWN, lf = DXGI_FORMAT_UNKNOWN;
	bool ok_h = hdr && read_color4(ctx, hdr, fh, hw, hh, hf);
	bool ok_l = bb && read_color4(ctx, bb, fl, lw, lh, lf);
	if (ok_h) write_file(g_base + stem + L"hdr.f32x4", fh.data(), fh.size() * 4);
	if (ok_l) write_file(g_base + stem + L"ldr.f32x4", fl.data(), fl.size() * 4);
	char meta[600];
	std::snprintf(meta, sizeof meta, "{\"hdr\": {\"ok\": %s, \"w\": %u, \"h\": %u, \"dxgi_format\": %d}, \"ldr\": {\"ok\": %s, \"w\": %u, \"h\": %u, \"dxgi_format\": %d}, "
	              "\"lua_t\": %.4f, \"frame\": %llu, \"impacts_active\": %u, \"draw_stage\": %d}\n",
	              ok_h ? "true" : "false", hw, hh, int(hf), ok_l ? "true" : "false", lw, lh, int(lf), g_cam.t, (unsigned long long)g_frame,
	              unsigned(g_shots.size()), g_draw_stage_used);
	write_file(g_base + stem + L"meta.json", meta, std::strlen(meta));
	rel(hdr); rel(bb);
	g_calib_pending--;
	g_calib_done++;
	logf("calib: capture %ls (hdr %s %ux%u fmt %d, ldr %s fmt %d)", stem, ok_h ? "ok" : "FAILED", hw, hh, int(hf), ok_l ? "ok" : "FAILED", int(lf));
}

// the fires on a crashed wreck's impact path give off smoke from the ground: their trails are fed here every frame
// (wreck.hpp crash_smoke_feed) and drawn as damage smoke; a trail is named by its wreck and its place on the path
std::map<uint64_t, std::vector<std::shared_ptr<mfx::LiveTrail>>> g_crash_trails;   // wreck seed -> its fires' trails
void crash_frame()
{
	if (!g_icfg_ok) return;
	const mfx::CfgRef<mfx::WreckCfg> kc_ref(g_icfg); const mfx::WreckCfg& kc = *kc_ref;
	if (!kc.crash_on) { g_crash_trails.clear(); return; }
	const mfx::CfgRef<mfx::DamageCfg> dc_ref(g_icfg); const mfx::DamageCfg& dc = *dc_ref;
	std::set<uint64_t> live;
	const size_t n0 = g_shots.size();
	for (size_t i = 0; i < n0; i++) {
		if (!g_shots[i].wreck || g_shots[i].body != 0 || !g_shots[i].wreck->crashed()) continue;
		const std::shared_ptr<mfx::Wreck> W = g_shots[i].wreck;   // (a copy: g_shots grows below)
		live.insert(W->seed);
		const bool first = !g_crash_trails.count(W->seed);
		auto& tv = g_crash_trails[W->seed];
		if (first) {   // the impact: the fuel thrown off the ground igniting, as a burst (wreck.crash.splash.burst)
			mfx::ShotIn in;
			if (mfx::crash_burst(*W, kc, in.pos, in.vel, in.kg)) {
				in.weapon = "MFX_CRASH_FUEL";
				in.wind = W->wind;
				in.real = false;
				in.ground.n = 1; in.ground.h = {W->bodies[0].p.y}; in.ground.cx = in.pos.x; in.ground.cz = in.pos.z;
				in.seed = W->seed * 0x9E3779B97F4A7C15ull ^ 0xC2A5ull;
				spawn_shot(in, g_icfg, g_cam.t, false);
				logf("crash: %s's wreck down, burst of %.0f kg thrown %.0f m/s along its way, %.0f m/s up", W->type.c_str(), in.kg,
				     std::sqrt(in.vel.x * in.vel.x + in.vel.z * in.vel.z), in.vel.y);
			}
		}
		std::vector<size_t> born;
		mfx::crash_smoke_feed(*W, kc, dc, g_cam.t, tv, &born);
		for (size_t k : born) {
			ActiveShot ns{};
			ns.t0 = g_cam.t;
			ns.trail = tv[k];
			ns.id = ++g_shot_ids;
			g_shots.push_back(std::move(ns));
		}
	}
	for (auto& sh : g_shots)   // (their life: until the last of their smoke has gone)
		if (sh.trail && !sh.wreck && (sh.trail->air_id >> 60) == 1) sh.sim.life_max = sh.trail->done_t(dc) - sh.t0;
	for (auto it = g_crash_trails.begin(); it != g_crash_trails.end();) it = live.count(it->first) ? std::next(it) : g_crash_trails.erase(it);
}

void on_reshade_present(effect_runtime*)
{
	std::lock_guard<std::mutex> lk(g_mx);
	g_rp_seen = true;
	crash_frame();
	// fallback only when the proper draw point has not worked for ~2 s (a renderer without that pass): a single missed
	// frame skips drawing instead of flashing the impacts over everything
	if (!g_drawn_this_frame && g_frame - g_hdr_ok_frame > 240 && impacts_frame(2)) {   // before a capture, so captures show our impacts
		static uint64_t last_log = 0;
		const uint64_t now = GetTickCount64();
		if (now - last_log > 5000) {   // it draws over everything (no depth, no tone curve): it should never be needed
			last_log = now;
			logf("impacts: FALLBACK - drew at Present over everything (the HDR scene was not recognised this frame: scene depth %llx)",
			     (unsigned long long)g_depth_res);
		}
	}
#ifdef MFX_DEV_TOOLS
	if (g_last_sc) dev_tools_present(g_last_sc);
#endif
	if (g_cap.active && g_cap.frames_left > 0 && g_dev && g_last_queue && g_last_sc) capture_frame(g_last_queue, g_last_sc, true);
	if (g_restore_pending && g_last_queue) restore_depth(reinterpret_cast<ID3D11DeviceContext*>(g_last_queue->get_immediate_command_list()->get_native()));
	if (g_march_pending) march_drop();   // (saved, but no march seen this frame: nothing to put back)
	if (g_last_queue) probe_read(reinterpret_cast<ID3D11DeviceContext*>(g_last_queue->get_immediate_command_list()->get_native()));
	g_drawn_this_frame = false;   // next frame starts fresh
	g_hdr_nodepth_draws = 0;
	g_hdr_sd_binds = 0;
	g_hdr_sd_draws = 0;
	g_sd_list_prev.swap(g_sd_list);
	g_sd_list.clear();
	g_comp_seen_prev = g_comp_draws > 0;
	g_comp_draws_prev = g_comp_draws;
	g_comp_draws = 0;
	if (g_n_cloud_in[0]) {   // keep the last three frames'
		std::memcpy(g_cloud_in[2], g_cloud_in[1], sizeof g_cloud_in[0]); g_n_cloud_in[2] = g_n_cloud_in[1];
		std::memcpy(g_cloud_in[1], g_cloud_in[0], sizeof g_cloud_in[0]); g_n_cloud_in[1] = g_n_cloud_in[0]; g_n_cloud_in[0] = 0;
	}
	g_hdr_scene_seen = false;
	g_sd_tok_prev.swap(g_sd_tok);
	g_sd_tok.clear();
	g_sd_target = -1;
	{
		static uint64_t last = 0;
		if (!g_shots.empty() && GetTickCount64() - last >= 30000) {
			last = GetTickCount64();
			std::string dl;   // the depths DCS's HDR scene drew with last frame (night uses other buffers than day)
			for (auto& [res, n] : g_hdr_draws_prev) {
				char b[120];
				auto it = g_tex_info.find(res);
				if (it != g_tex_info.end())
					std::snprintf(b, sizeof b, " %llx=%u(%ux%u fmt %u x%u)", (unsigned long long)res, n, it->second.w, it->second.h, it->second.fmt, it->second.samples);
				else
					std::snprintf(b, sizeof b, " %llx=%u(unknown)", (unsigned long long)res, n);
				dl += b;
			}
			logf("hdr scene draws: %s | hdr depths:%s | chosen %llx", g_sd_list_prev.c_str(), dl.c_str(), (unsigned long long)g_depth_res);
		}
	}
	g_calib_this_frame = false;
	g_expo_measured_this_frame = false;
}

// ---------------------------------------------------------------- frame trace (where does DCS draw its HUD?)
// For one frame: every render-target / depth binding (with each colour target's size and format), how many draws
// ran under it, and clears. Registered under the loader's module only while tracing (the loader's own bind thunk
// forwards just the depth view, and changing that needs a DCS restart). Trigger: file bin\missile_fx\trace_frame.
struct TraceEv { char kind; uint64_t rt0, ds; uint32_t w, h, fmt, samples, n_rt, draws; uint64_t srv[6] = {}; };
std::vector<TraceEv> g_trace;
int g_trace_state = 0;   // 0 idle, 1 armed (start at next present), 2 recording
bool g_trace_registered = false;
void trace_write();

void t_bind(command_list*, uint32_t count, const resource_view* rtvs, resource_view dsv)
{
	std::lock_guard<std::mutex> lk(g_mx);
	if (g_trace_state != 2 || g_trace.size() > 20000) return;
	TraceEv e{'B', 0, native_dsv_resource(dsv.handle), 0, 0, 0, 0, count, 0};
	if (count > 0 && rtvs && rtvs[0].handle) {
		ID3D11Resource* r = nullptr;
		reinterpret_cast<ID3D11View*>(rtvs[0].handle)->GetResource(&r);
		if (r) {
			e.rt0 = reinterpret_cast<uint64_t>(r);
			ID3D11Texture2D* t = nullptr;
			if (SUCCEEDED(r->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t)))) {
				D3D11_TEXTURE2D_DESC d; t->GetDesc(&d); e.w = d.Width; e.h = d.Height; e.fmt = d.Format; e.samples = d.SampleDesc.Count; t->Release();
			}
			r->Release();
		}
	}
	g_trace.push_back(e);
}
void t_draw_count(command_list* cmd)
{
	if (g_trace_state != 2 || g_trace.empty()) return;
	TraceEv& e = g_trace.back();
	if (e.draws++ == 0 && cmd) {   // the first draw under this binding: which textures its pixel shader reads
		ID3D11ShaderResourceView* v[16] = {};
		reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native())->PSGetShaderResources(0, 16, v);
		int k = 0;
		for (int i = 0; i < 16; i++) {
			if (!v[i]) continue;
			ID3D11Resource* r = nullptr;
			v[i]->GetResource(&r);
			if (r && k < 6) e.srv[k++] = reinterpret_cast<uint64_t>(r);
			if (r) r->Release();
			v[i]->Release();
		}
	}
}
bool t_draw(command_list* c, uint32_t, uint32_t, uint32_t, uint32_t) { std::lock_guard<std::mutex> lk(g_mx); t_draw_count(c); return false; }
bool t_draw_indexed(command_list* c, uint32_t, uint32_t, uint32_t, int32_t, uint32_t) { std::lock_guard<std::mutex> lk(g_mx); t_draw_count(c); return false; }
bool t_clear_rt(command_list*, resource_view rtv, const float*, uint32_t, const rect*)
{
	std::lock_guard<std::mutex> lk(g_mx);
	if (g_trace_state != 2) return false;
	ID3D11Resource* r = nullptr;
	if (rtv.handle) reinterpret_cast<ID3D11View*>(rtv.handle)->GetResource(&r);
	g_trace.push_back({'C', reinterpret_cast<uint64_t>(r), 0, 0, 0, 0, 0, 0, 0});
	if (r) r->Release();
	return false;
}

void trace_register(bool on);

void register_late_present()
{
	HMODULE rs = reshade::internal::get_reshade_module_handle();
	g_loader_mod = GetModuleHandleW(L"mfx_loader.addon64");
	if (!rs || !g_loader_mod) { logf("late present: ReShade or loader module not found - capturing at present"); return; }
	g_reg = reinterpret_cast<RegFn>(reinterpret_cast<void*>(GetProcAddress(rs, "ReShadeRegisterEventForAddon")));
	g_unreg = reinterpret_cast<RegFn>(reinterpret_cast<void*>(GetProcAddress(rs, "ReShadeUnregisterEventForAddon")));
	if (!g_reg || !g_unreg) { logf("late present: register exports missing - capturing at present"); return; }
	g_reg(g_loader_mod, reshade::addon_event::reshade_present, reinterpret_cast<void*>(&on_reshade_present));
	g_rp_registered = true;
	g_reg(g_loader_mod, reshade::addon_event::bind_render_targets_and_depth_stencil, reinterpret_cast<void*>(&ov_bind));
	g_reg(g_loader_mod, reshade::addon_event::draw, reinterpret_cast<void*>(&ov_draw));
	g_reg(g_loader_mod, reshade::addon_event::draw_indexed, reinterpret_cast<void*>(&ov_draw_indexed));
	g_reg(g_loader_mod, reshade::addon_event::dispatch, reinterpret_cast<void*>(&ov_dispatch));
	g_reg(g_loader_mod, reshade::addon_event::draw_or_dispatch_indirect, reinterpret_cast<void*>(&ov_indirect));
	g_ov_registered = true;
	logf("late present: registered reshade_present (captures after every add-on has drawn)");
}

void trace_register(bool on)
{
	if (!g_reg || !g_unreg || !g_loader_mod || on == g_trace_registered) return;
	auto f = on ? g_reg : g_unreg;
	f(g_loader_mod, reshade::addon_event::bind_render_targets_and_depth_stencil, reinterpret_cast<void*>(&t_bind));
	f(g_loader_mod, reshade::addon_event::draw, reinterpret_cast<void*>(&t_draw));
	f(g_loader_mod, reshade::addon_event::draw_indexed, reinterpret_cast<void*>(&t_draw_indexed));
	f(g_loader_mod, reshade::addon_event::clear_render_target_view, reinterpret_cast<void*>(&t_clear_rt));
	g_trace_registered = on;
}

void trace_write()
{
	SYSTEMTIME st;
	GetLocalTime(&st);
	wchar_t name[64];
	swprintf(name, 64, L"trace_%02d%02d%02d.txt", st.wHour, st.wMinute, st.wSecond);
	std::string out = "# one frame: B = render targets bound (rt0 resource, size, DXGI format, samples, #RTs, depth resource) "
	                  "and the draws under it; C = clear of a render target. Back buffer and scene depth for reference.\n";
	char b[256];
	std::snprintf(b, sizeof b, "back buffer %ux%u, scene depth %llx, main view vfov from DCS\n", g_bb_w, g_bb_h, (unsigned long long)g_depth_res);
	out += b;
	for (size_t i = 0; i < g_trace.size(); i++) {
		auto& e = g_trace[i];
		if (e.kind != 'B') {
			std::snprintf(b, sizeof b, "%5u C rt %llx\n", unsigned(i), (unsigned long long)e.rt0);
			out += b;
			continue;
		}
		std::snprintf(b, sizeof b, "%5u B rt0 %llx %4ux%-4u fmt %2u x%u nRT %u  ds %llx%s  draws %u", unsigned(i), (unsigned long long)e.rt0, e.w, e.h,
		              e.fmt, e.samples, e.n_rt, (unsigned long long)e.ds, e.ds == g_depth_res ? " (SCENE DEPTH)" : "", e.draws);
		out += b;
		if (e.srv[0]) out += "  reads";   // the pixel shader's textures at the first draw: #n = drawn into under binding n, D = scene depth
		for (uint64_t r : e.srv) {
			if (!r) break;
			int from = -1;
			for (size_t j = i; j-- > 0;)
				if (g_trace[j].kind == 'B' && g_trace[j].rt0 == r && g_trace[j].draws) { from = int(j); break; }
			if (r == g_depth_res) std::snprintf(b, sizeof b, " D");
			else if (from >= 0) std::snprintf(b, sizeof b, " #%d", from);
			else std::snprintf(b, sizeof b, " %llx", (unsigned long long)r);
			out += b;
		}
		out += "\n";
	}
	write_file(g_base + name, out.data(), out.size());
	logf("trace: %u events written to %ls", unsigned(g_trace.size()), name);
}

void unregister_late_present()
{
	trace_register(false);
	if (g_ov_registered && g_unreg) {
		g_unreg(g_loader_mod, reshade::addon_event::bind_render_targets_and_depth_stencil, reinterpret_cast<void*>(&ov_bind));
		g_unreg(g_loader_mod, reshade::addon_event::draw, reinterpret_cast<void*>(&ov_draw));
		g_unreg(g_loader_mod, reshade::addon_event::draw_indexed, reinterpret_cast<void*>(&ov_draw_indexed));
		g_unreg(g_loader_mod, reshade::addon_event::dispatch, reinterpret_cast<void*>(&ov_dispatch));
		g_unreg(g_loader_mod, reshade::addon_event::draw_or_dispatch_indirect, reinterpret_cast<void*>(&ov_indirect));
		g_ov_registered = false;
	}
	if (g_rp_registered && g_unreg) g_unreg(g_loader_mod, reshade::addon_event::reshade_present, reinterpret_cast<void*>(&on_reshade_present));
	g_rp_registered = false;
}

void start_capture(int frames, const char* reason)
{
	if (g_cap.active || g_captures_done >= MAX_CAPTURES || !g_dev) return;
	SYSTEMTIME st;
	GetLocalTime(&st);
	wchar_t name[64];
	swprintf(name, 64, L"captures\\%04d%02d%02d_%02d%02d%02d_%d\\", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond, g_captures_done);
	CreateDirectoryW((g_base + L"captures").c_str(), nullptr);
	g_cap.dir = g_base + name;
	CreateDirectoryW(g_cap.dir.c_str(), nullptr);
	g_cap.frames_left = std::clamp(frames, 1, 8);
	g_cap.seq = 0;
	g_cap.want_clear_copy = false;
	g_cap.clear_for = -1;
	g_cap.clear_armed_frame = g_frame;   // reused as "capture armed at" for the late-present fallback
	g_cap.active = true;
	g_cap.reason = reason;
	g_captures_done++;
	logf("capture started (%s): %d frame(s) -> %ls", reason, g_cap.frames_left, g_cap.dir.c_str());
}

// ---------------------------------------------------------------- learning / watching camera buffers
void scan_learn(uint64_t res, const unsigned char* data, uint64_t base_off, uint64_t n)
{
	if (n < 64 || !g_cam_ok) return;
	for (uint64_t o = 0; o + 64 <= n; o += 16) {
		const float* m = reinterpret_cast<const float*>(data + o);
		mfx::ProjInfo pi;
		if (mfx::test_proj(m, g_aspect, pi)) {
			Cand& c = g_cands[{res, uint32_t(base_off + o), 0}];
			c.hits++; c.lay = pi.lay; c.vfov = 2 * std::atan(pi.tan_half_v) * 57.29578f; c.near_m = pi.near_m;
		}
		mfx::ViewInfo vi;
		if (mfx::test_view(m, g_cam, vi)) {
			Cand& c = g_cands[{res, uint32_t(base_off + o), 1}];
			c.hits++; c.lay = vi.lay; c.perm = vi.perm;
		}
	}
}

// DCS's per-frame constants (its pixel-shader slot 6, cPerFrame): gModelTime at offset 0 is the sim time of the frame it
// draws (the project lead 2026-12-18: a missile's smoke "flashing in front of the missile and then behind it" - our time,
// from the hook's packets, was off DCS's own frame by +-6..12 ms from frame to frame). Read from its own write, each frame,
// before we draw
bool watched(uint64_t res)
{
	if (is_perframe(res)) return true;
	for (auto& c : g_cambufs) if (c.res == res) return true;
	return false;
}

void on_buffer_bytes(uint64_t res, const unsigned char* src, uint64_t off, uint64_t n)
{
	if (!src || n == 0) return;
	const bool learning = g_learn_left > 0 && g_cam_ok;
	if (!learning && !watched(res)) return;
	n = std::min<uint64_t>(n, MAX_CB);
	// one sequential read of (possibly write-combined) memory, into a buffer kept between calls (no allocation per
	// write: DCS writes thousands of constant buffers a frame)
	static std::vector<unsigned char> local;
	local.assign(src, src + n);
	if (is_perframe(res)) { g_perframe_writes++; g_perframe_last_off = off; g_perframe_last_n = n; }
	if (is_perframe(res) && off == 0 && n >= 4) { float t; std::memcpy(&t, local.data(), 4); if (std::isfinite(t)) { g_dcs_time = t; g_dcs_time_frame = g_frame; } }
	if (learning) scan_learn(res, local.data(), off, n);
	bool any = false;
	for (auto& cb : g_cambufs) {
		if (cb.res != res) continue;
		any = true;
		cb.last_frame = g_frame;
		cb.writes++;
		if (cb.off < off || cb.off + 64 > off + n) continue;  // this write does not cover the matrix
		const uint32_t rel_off = uint32_t(cb.off - off);
		const float* m = reinterpret_cast<const float*>(local.data() + rel_off);
		if (cb.kind == 0) { g_proj_latest.ok = true; g_proj_latest.res = res; g_proj_latest.off = rel_off; g_proj_latest.bytes.assign(local.begin(), local.end()); }
		MainSnap& ms = cb.kind ? g_main_view : g_main_proj;
		if (ms.ok) continue;
		mfx::ProjInfo pi;
		mfx::ViewInfo vi;
		bool match = cb.kind ? (g_cam_ok && mfx::test_view(m, g_cam, vi, 0.99f)) : mfx::test_proj(m, g_aspect, pi);
		// DCS writes several 16:9 projections per frame: the main view, and (seen banked in the cockpit, 2026-11-24) a
		// ~127 deg pass with its own rotation that was sometimes written FIRST. The main view's rotation (128 bytes
		// before its projection, rows right/up/forward) equals the Lua world camera exactly: require that.
		if (match && cb.kind == 0) {
			if (rel_off < 128 || !g_cam_ok) match = false;
			else {
				const float* R = reinterpret_cast<const float*>(local.data() + rel_off - 128);
				const double* ref[3] = {g_cam.right, g_cam.up, g_cam.fwd};
				for (int r = 0; r < 3 && match; r++)
					match = R[4 * r] * ref[r][0] + R[4 * r + 1] * ref[r][1] + R[4 * r + 2] * ref[r][2] > 0.995;
				if (!match) g_rejected_proj++;
			}
		}
		if (match) { ms.ok = true; ms.res = res; ms.off = rel_off; ms.bytes = local; }
	}
	if (any && g_snaps.size() < 16) g_snaps.push_back({res, g_snap_order++, local});
}

void finish_learning()
{
	// projections (screen aspect) and Lua-matching views (identity permutation) are chosen independently
	std::vector<CamBuf> projs, views;
	for (auto& [k, c] : g_cands) {
		if (k.kind == 1 && c.perm != 0) continue;
		(k.kind ? views : projs).push_back({k.res, k.off, k.kind, c.lay, c.perm, c.hits, g_frame, 0});
	}
	auto by_hits = [](const CamBuf& a, const CamBuf& b) { return a.hits > b.hits; };
	std::sort(projs.begin(), projs.end(), by_hits);
	std::sort(views.begin(), views.end(), by_hits);

	logf("learning round %d: %u candidates (%u projections, %u Lua-matching views)", g_learn_round, unsigned(g_cands.size()),
	     unsigned(projs.size()), unsigned(views.size()));
	std::vector<std::pair<uint32_t, std::string>> lines;
	for (auto& [k, c] : g_cands) {
		char b[200];
		if (k.kind == 0) std::snprintf(b, sizeof b, "  proj %llx+%u lay %d: %u hits, vfov %.2f near %.4f", (unsigned long long)k.res, k.off, c.lay, c.hits, c.vfov, c.near_m);
		else std::snprintf(b, sizeof b, "  view %llx+%u lay %d perm %d: %u hits", (unsigned long long)k.res, k.off, c.lay, c.perm, c.hits);
		lines.push_back({c.hits, b});
	}
	std::sort(lines.begin(), lines.end(), [](auto& a, auto& b) { return a.first > b.first; });
	for (size_t i = 0; i < lines.size() && i < 24; i++) logf("%s", lines[i].second.c_str());

	g_cambufs.clear();
	// the main view's projection is enough: DCS keeps the view rotation 128 bytes before it in the same buffer
	// (rows right, up, forward - docs/CAMERA.md section 0). Requiring a Lua-matching view as well made learning fail
	// in external views (2026-11-24 AIM-54 captures had no camera buffer).
	if (!projs.empty()) {
		for (auto* list : {&projs, &views}) {
			const uint32_t best = (*list)[0].hits;
			for (size_t i = 0; i < list->size() && i < 6; i++)
				if ((*list)[i].hits * 4 >= best) g_cambufs.push_back((*list)[i]);
		}
		for (auto& c : g_cambufs)
			logf("watching %s %llx+%u (lay %d perm %d, %u hits)", c.kind ? "view" : "proj", (unsigned long long)c.res, c.off, c.lay, c.perm, c.hits);
		g_learn_fails = 0;
	} else {
		g_learn_fails++;
		if (g_learn_fails >= LEARN_FAILS_MAX) {
			g_learn_wait_until = GetTickCount64() + uint64_t(LEARN_BACKOFF_S * 1000.0);
			if (g_learn_fails == LEARN_FAILS_MAX || g_learn_round % 60 == 0)
				logf("no camera buffer found in %d rounds - next try in %.0f s (no effects until then)", g_learn_fails, LEARN_BACKOFF_S);
		}
		else if (g_learn_round % 60 == 0) logf("no camera buffer found this round - relearning (logged every 60th round)");
	}
	g_cands.clear();
	g_st = Stats{};
}

// per-frame analysis of the camera-buffer snapshots: jitter terms, position candidates
void analyse_frame()
{
	g_st.frames++;
	mfx::ViewInfo vi;
	if (g_main_view.ok) {
		g_st.view_found++;
		if (g_cam_ok && mfx::test_view(reinterpret_cast<const float*>(g_main_view.bytes.data() + g_main_view.off), g_cam, vi, 0.9999f))
			g_st.lua_matches_view++;
	}
	mfx::ProjInfo pi;
	if (!g_main_proj.ok || !mfx::test_proj(reinterpret_cast<const float*>(g_main_proj.bytes.data() + g_main_proj.off), g_aspect, pi)) return;
	g_st.main_found++;
	g_st.vfov = 2 * std::atan(pi.tan_half_v) * 57.29578f;
	g_st.near_m = pi.near_m;
	g_st.aspect = pi.aspect;
	for (int i = 0; i < 4; i++) {
		g_st.off_min[i] = std::min(g_st.off_min[i], pi.off[i]);
		g_st.off_max[i] = std::max(g_st.off_max[i], pi.off[i]);
		if (g_st.have_last && pi.off[i] != g_st.off_last[i]) g_st.off_changes[i]++;
		g_st.off_last[i] = pi.off[i];
	}
	g_st.have_last = true;

	if (!g_cam_ok) return;
	const MainSnap* src[2] = {&g_main_proj, &g_main_view};
	for (int b = 0; b < 2; b++) {
		if (!src[b]->ok) continue;
		auto& P = g_st.pos[b];
		const std::vector<unsigned char>& by = src[b]->bytes;
		const size_t n = by.size();
		if (P.res != src[b]->res || P.f3.size() != n / 4) {
			P.res = src[b]->res;
			P.f3.assign(n / 4, 0); P.f3e.assign(n / 4, 0);
			P.d3.assign(n / 8, 0); P.d3e.assign(n / 8, 0);
		}
		for (size_t o = 0; o + 12 <= n; o += 4) {
			const double e = mfx::match_pos_f3(by.data() + o, g_cam, 10.0);
			if (e >= 0) { P.f3[o / 4]++; P.f3e[o / 4] += e; }
		}
		for (size_t o = 0; o + 24 <= n; o += 8) {
			const double e = mfx::match_pos_d3(by.data() + o, g_cam, 10.0);
			if (e >= 0) { P.d3[o / 8]++; P.d3e[o / 8] += e; }
		}
	}
}

void report_stats()
{
	char b[1024];
	int nb = std::snprintf(b, sizeof b,
	                       "stats %d frames: main projection found %d, vfov %.2f near %.4f aspect %.4f; main view found %d, ==Lua(0.9999) %d; "
	                       "off-centre terms m2/m6/m8/m9 min..max (changes): ",
	                       g_st.frames, g_st.main_found, g_st.vfov, g_st.near_m, g_st.aspect, g_st.view_found, g_st.lua_matches_view);
	for (int i = 0; i < 4 && nb < int(sizeof b); i++)
		nb += std::snprintf(b + nb, sizeof b - nb, "%.3g..%.3g (%d) ", g_st.off_min[i], g_st.off_max[i], g_st.off_changes[i]);
	std::string pos;
	const uint32_t need = uint32_t(std::max(g_st.main_found, g_st.view_found)) / 2;
	for (int b = 0; b < 2; b++) {
		const auto& P = g_st.pos[b];
		const char* where = b ? "view buf" : "proj buf";
		for (size_t i = 0; i < P.f3.size(); i++)
			if (P.f3[i] > need && P.f3[i] > 0) {
				char p[128];
				std::snprintf(p, sizeof p, "%s f3@+%u (%u hits, mean err %.2f m) ", where, unsigned(i * 4), P.f3[i], P.f3e[i] / P.f3[i]);
				pos += p;
			}
		for (size_t i = 0; i < P.d3.size(); i++)
			if (P.d3[i] > need && P.d3[i] > 0) {
				char p[128];
				std::snprintf(p, sizeof p, "%s d3@+%u (%u hits, mean err %.2f m) ", where, unsigned(i * 8), P.d3[i], P.d3e[i] / P.d3[i]);
				pos += p;
			}
	}
	g_stats_line = std::string(b) + "; camera position in buffer: " + (pos.empty() ? "none within 10 m" : pos);
	static uint64_t said = 0;
	if (GetTickCount64() - said >= 30000) { said = GetTickCount64(); logf("%s", g_stats_line.c_str()); }   // (status.txt has every one)
	g_st = Stats{};
}

uint64_t g_frames_at_last = 0;
double g_fps = 0;

void write_status()
{
	LARGE_INTEGER now;
	QueryPerformanceCounter(&now);
	if (g_qpc_last.QuadPart) g_fps = double(g_frame - g_frames_at_last) * g_qpf.QuadPart / double(now.QuadPart - g_qpc_last.QuadPart);
	g_qpc_last = now;
	g_frames_at_last = g_frame;
	std::string s;
	char b[1024];
	std::snprintf(b, sizeof b, "build: %s\nframe: %llu  fps: %.1f\nback buffer: %ux%u\nlua camera: %s (updates %u, t %.2f)\nlearning: %s (round %d)\n",
	              BUILD, (unsigned long long)g_frame, g_fps, g_bb_w, g_bb_h, g_cam_ok ? "live" : "NOT AVAILABLE", g_cam.updates, g_cam.t,
	              g_learn_left > 0 ? "in progress" : "done", g_learn_round);
	s += b;
	for (auto& c : g_cambufs) {
		std::snprintf(b, sizeof b, "watching %s %llx+%u: writes %u, last write frame %llu\n", c.kind ? "view" : "proj",
		              (unsigned long long)c.res, c.off, c.writes, (unsigned long long)c.last_frame);
		s += b;
	}
	std::snprintf(b, sizeof b, "scene depth: %llx %ux%u fmt %u samples %u, %u draws last frame, in-flight frames %d\ncaptures: %d (auto %s)\n",
	              (unsigned long long)g_depth_res, g_depth_w, g_depth_h, g_depth_fmt, g_depth_samples, g_depth_draws, g_inflight_frames,
	              g_captures_done, g_auto_done ? "done" : "pending");
	s += b;
	s += g_stats_line + "\n";
	std::snprintf(b, sizeof b, "impacts: config %s, %u active shot(s), CPU %.2f ms, GPU %.2f ms, vfov %.1f, %u tubes %u blobs (%u culled), %u tile entries, %u busy tiles, max %u per tile, depth %s%s%s\nlast test detonation: %s\n",
	              g_icfg_ok ? "loaded" : "MISSING", unsigned(g_shots.size()), g_imp_ms, g_ir.gpu_ms, g_imp_vfov, unsigned(g_imp_tubes), unsigned(g_imp_blobs),
	              unsigned(g_imp_culled), unsigned(g_imp_entries), unsigned(g_imp_busy), unsigned(g_imp_max_tile),
	              g_ir.depth_path.empty() ? "-" : g_ir.depth_path.c_str(), g_imp_off ? ", OFF (impacts_off)" : "",
	              g_imp_debug ? ", DEBUG tiles" : "", g_imp_last.c_str());
	s += b;
	std::snprintf(b, sizeof b, "shape budget: smoke puffs kept %.2f (wanted %.2f), %zu left out last frame; tile entries: puffs %zu, tubes %zu; shape threads %d; over the whole screen: %zu tubes, %zu puffs\n",
	              g_keep, g_keep_target, g_budget_thinned_last, g_budget_blob_entries, g_budget_tube_entries, g_pool.size(), g_whole_tubes, g_whole_blobs);
	s += b;
	std::snprintf(b, sizeof b, "smoke in depth order: %s, bins %.0f .. %.0f m\n", g_order_on ? "on" : "off (layers)", std::exp(g_order_lo), std::exp(g_order_hi));
	s += b;
	std::snprintf(b, sizeof b, "half size: %s (mode %s)\n", g_half ? "ON - our smoke drawn at half size" : "off",
	              g_icfg["half_res"]["mode"].type == mfx::Json::Str ? g_icfg["half_res"]["mode"].str.c_str() : "auto");
	s += b;
	std::snprintf(b, sizeof b, "DCS exposure (measured): %.3f from %d samples%s\n", g_exposure, g_expo_samples, g_expo_failed ? " (FAILED)" : "");
	s += b;
	if (g_sun.ok) std::snprintf(b, sizeof b, "sun (from the mission): elevation %.1f, azimuth %.1f%s\n", g_sun.el, g_sun.az, GetTickCount64() - g_sun.tick > 10000 ? " (stale: fixed sun in use)" : "");
	else std::snprintf(b, sizeof b, "sun: no mission data from the hook - the configured fixed sun\n");
	s += b;
	std::snprintf(b, sizeof b, "sky (measured in DCS's picture): %.4f %.4f %.4f from %d points%s\n", g_sky.r, g_sky.g, g_sky.b, g_sky.n,
	              g_sky.ok && GetTickCount64() - g_sky.tick < 5000 ? "" : " (none recently)");
	s += b;
	std::snprintf(b, sizeof b, "camera: %s (%u UDP packets); our depth written last draw: %s\n", g_cam_source, unsigned(g_udp_updates), g_ir.depth_written ? "yes" : "no");
	s += b;
	std::snprintf(b, sizeof b, "impacts draw stage last frame: %s\n", g_draw_stage_used == 1 ? "before DCS's 2D overlay" : (g_draw_stage_used == 2 ? "at Present (over everything)" : (g_draw_stage_used == 3 ? "into DCS's HDR scene (before cockpit glass / HUD)" : (g_draw_stage_used == 4 ? "into DCS's HDR scene after its clouds" : "-"))));
	s += b;
	std::snprintf(b, sizeof b, "16:9 projections rejected (rotation is not the world camera's): %llu\n", (unsigned long long)g_rejected_proj);
	s += b;
	{   // cloud occlusion: active?, probes written in the last frame that had any, each burst's cloud in front
		std::string tl;
		for (auto& [k, T] : g_shot_T) {
			char t[96];
			auto dz = g_probe_dist.find(k);
			auto az = g_probe_alt.find(k);
			auto ag = g_shot_T_at.find(k);
			LARGE_INTEGER qs; QueryPerformanceCounter(&qs);
			const double now_s = g_qpf.QuadPart ? double(qs.QuadPart) / double(g_qpf.QuadPart) : 0.0;
			const double km = dz == g_probe_dist.end() ? -1.0 : dz->second / 1000.0, alt = az == g_probe_alt.end() ? -1.0 : az->second;
			const double age = ag == g_shot_T_at.end() ? -1.0 : now_s - ag->second;
			char sg[24];
			if (k.second == 0) sg[0] = 0;
			else if (k.second == mfx::TRAIL_HEAD_SEG) std::snprintf(sg, sizeof sg, "/head");
			else std::snprintf(sg, sizeof sg, "/%llu", (unsigned long long)(k.second - 1));
			std::snprintf(t, sizeof t, " #%llu%s=%.2f@%.1fkm,%.0fm,%.1fs", (unsigned long long)k.first, sg, T, km, alt, age);
			tl += t;
		}
		if (g_probe_dist.size() > 512) { g_probe_dist.clear(); g_probe_alt.clear(); }
		{ char cb[48]; std::snprintf(cb, sizeof cb, " [camera %.0fm]", g_probe_cam_alt); tl = cb + tl; }
		std::snprintf(b, sizeof b, "cloud occlusion: %s, %u probes in frame %llu; transmittance of the cloud in front of each burst / trail point (1 = clear):",
		              cloud_occlusion_wanted() ? "active" : "inactive (off, no bursts, or no DCS volumetric clouds)", unsigned(g_probe_drawn.size()),
		              (unsigned long long)(g_probe_frame == ~0ull ? 0 : g_probe_frame));
		s += b; s += tl.empty() ? " -" : tl; s += "\n";
		{   // the night cloud glow
			const mfx::Json& gj = g_icfg["night_cloud_glow"];
			const bool on = gj.type == mfx::Json::Obj && (gj["enabled"].type == mfx::Json::Null || gj["enabled"].b);
			char gb[320];
			std::snprintf(gb, sizeof gb, "night cloud glow: %s, night %.2f, %u patch(es) last frame (%u cast onto the cloud base at %.0f m)%s%s\n", on ? "on" : "off (night_cloud_glow.enabled)",
			              g_glow_night_k, unsigned(g_glow_n), unsigned(g_cast_n), g_cast_base, g_ir.glow_note.empty() ? "" : ": ", g_ir.glow_note.c_str());
			s += gb;
			{
				char pb[320];
				std::snprintf(pb, sizeof pb, "targeting pod: %s, %s (%llu frames drawn; camera packet of the same frame %.0f%%)\n", pod_enabled() ? "on" : "off (targeting_pod.enabled)",
				              g_pod.frame != ~0ull && g_frame - g_pod.frame < 30 ? g_pod_note.c_str() : "none this second", (unsigned long long)g_pod_draws_total,
				              g_pod_cam_total ? 100.0 * double(g_pod_cam_fresh) / double(g_pod_cam_total) : 0.0);
				g_pod_cam_fresh = g_pod_cam_total = 0;
				double med = -1, worst = -1;
				if (!g_pod_errs.empty()) { std::sort(g_pod_errs.begin(), g_pod_errs.end()); med = g_pod_errs[g_pod_errs.size() / 2]; worst = g_pod_errs.back(); }
				std::snprintf(pb, sizeof pb, "targeting pod camera: DCS's own position %s; %.2f m from the cockpit camera, prediction off by %.2f m typically, %.2f m at worst (%zu reads)\n",
				              g_pod_s1.t >= 0 && double(g_frame) - g_pod_s1.t < 60 ? "read" : "not read (cockpit camera used)", g_pod_off_m, med, worst, g_pod_errs.size());
				g_pod_errs.clear();
				s += pb;
				s += pb;
			}
			{   // how far each flying missile's smoke is pushed ahead of its last packet (the project lead 2026-12-18: the missile
				// engulfed in its own smoke in flight): its packet's age and the metres that adds
				const mfx::CfgRef<mfx::DamageCfg> mdc_ref(g_mcfg); const mfx::DamageCfg& mdc = *mdc_ref;
				std::vector<double> ages, ms;
				for (const auto& sh : g_shots)
					if (sh.trail && sh.trail->missile && !sh.trail->ended && sh.trail->head_t > -1e8) {
						const double a = g_cam.t - sh.trail->head_t;
						ages.push_back(a * 1000.0);
						ms.push_back(mfx::len(sh.trail->head_v) * std::clamp(a, 0.0, mdc.head_lead_s));
					}
				{ char lb[400]; std::snprintf(lb, sizeof lb, "render lag: DCS draws %.1f ms behind the hook's camera (median of %zu, %zu measured; camera %.0f m/s, last match off %.2f m); applied %+.1f ms\n",
				                              g_render_lag_s * 1000.0, g_lags.size(), g_lag_n, g_lag_cam_speed, g_lag_miss_m, g_lag_applied_s * 1000.0);
				  s += lb;
				  if (!g_eff_err.empty()) {
					  std::vector<double> e = g_eff_err; std::sort(e.begin(), e.end());
					  auto q = [&](double f) { return 1000.0 * e[std::min(e.size() - 1, size_t(f * double(e.size())))]; };
					  std::snprintf(lb, sizeof lb, "effects' time vs DCS's frame (ms, + = ours later): p10 %.1f, median %.1f, p90 %.1f, worst %.1f .. %.1f (%zu frames)\n",
					                q(0.1), q(0.5), q(0.9), 1000.0 * e.front(), 1000.0 * e.back(), e.size());
					  s += lb;
				  }
				  if (!g_head_jit.empty()) {
					  std::vector<double> e = g_head_jit; std::sort(e.begin(), e.end());
					  std::snprintf(lb, sizeof lb, "missile trail heads stray per frame from their own track: median %.2f m, p90 %.2f m, worst %.2f m (%zu frames)\n",
					                e[e.size() / 2], e[std::min(e.size() - 1, size_t(0.9 * e.size()))], e.back(), e.size());
					  s += lb;
				  }
				  std::snprintf(lb, sizeof lb, "fallbacks since the last status: %llu of %llu frames without DCS's frame time, %llu without its camera\n",
				                (unsigned long long)g_fb_no_time, (unsigned long long)g_fb_frames, (unsigned long long)g_fb_no_cam);
				  s += lb; g_fb_frames = g_fb_no_time = g_fb_no_cam = 0;
				  std::snprintf(lb, sizeof lb, "DCS's frame time: %s, %.1f ms off the newest packet; buffer %llx (found %llu x, changed %llu x), writes seen %llu (last at +%llu, %llu bytes), last value %.3f (frame %lld ago), hook %.3f\n",
				                g_dcs_time_used ? "used" : (g_perframe_res ? "found, not used" : "not found"), g_dcs_time_off * 1000.0, (unsigned long long)g_perframe_res, (unsigned long long)g_perframe_found,
				                (unsigned long long)g_perframe_changes, (unsigned long long)g_perframe_writes, (unsigned long long)g_perframe_last_off, (unsigned long long)g_perframe_last_n,
				                g_dcs_time, g_dcs_time_frame == ~0ull ? -1LL : (long long)(g_frame - g_dcs_time_frame), g_cam.t);
				  s += lb;
				  std::snprintf(lb, sizeof lb, "camera off from DCS's own: %.2f m at worst lately; tiles listed %.2f m further out; steady clock %.1f ms off the newest packet\n", g_cam_err_max, g_cam_margin_used, g_smooth_err * 1000.0); s += lb; }
				char hb[240] = "missile heads: none flying\n";
				if (!ages.empty()) {
					std::sort(ages.begin(), ages.end()); std::sort(ms.begin(), ms.end());
					std::snprintf(hb, sizeof hb, "missile heads: %zu flying; packet age %.0f ms typically (%.0f .. %.0f), pushed ahead %.1f m typically, %.1f m at most (head_lead_s %.2f)\n",
					              ages.size(), ages[ages.size() / 2], ages.front(), ages.back(), ms[ms.size() / 2], ms.back(), mdc.head_lead_s);
				}
				s += hb;
			}
			std::snprintf(gb, sizeof gb, "motor light: %u motor(s) burning, each lighting the smoke round it (its own, launch clouds, other plumes)\n", unsigned(g_motors_lit));
			s += gb;
		}
		{   // (cloud_probe_restore: whether the last probe frame's texels went back, or the refill ran instead)
			char rb2[400];
			std::snprintf(rb2, sizeof rb2, "cloud probe texels: %s, last restored in frame %llu (last probe frame %llu)%s; CPU per probe frame: save %.3f ms + restore %.3f ms (%u box copies each way); last refill %.3f ms (%u windows)\n",
			              cloud_restore_wanted() ? "restored after the march" : "off (refill)", (unsigned long long)(g_march_fixed_frame == ~0ull ? 0 : g_march_fixed_frame),
			              (unsigned long long)(g_probe_frame == ~0ull ? 0 : g_probe_frame), g_march_fixed_frame == g_probe_frame ? "" : " - REFILL used for it",
			              g_msave_ms, g_mrest_ms, g_msave_copies, g_heal_ms, g_heal_wins);
			s += rb2;
		}
		s += "cloud occlusion per trail (points, readings applied, lowest, tubes):"; s += g_trail_occl_dbg.empty() ? " -" : g_trail_occl_dbg; s += "\n";
	}
	{   // cloud shadow: found, and each burst's share of the sun
		std::string tl;
		for (auto& [k, T] : g_shot_sun) {
			char t[48];
			if (k.second == 0) std::snprintf(t, sizeof t, " #%llu=%.2f", (unsigned long long)k.first, T);
			else if (k.second == mfx::TRAIL_HEAD_SEG) std::snprintf(t, sizeof t, " #%llu/head=%.2f", (unsigned long long)k.first, T);
			else std::snprintf(t, sizeof t, " #%llu/%llu=%.2f", (unsigned long long)k.first, (unsigned long long)(k.second - 1), T);
			tl += t;
		}
		std::snprintf(b, sizeof b, "atmosphere: %s; Rayleigh %.5f %.5f %.5f H %.3f; Mie sca %.5f ext %.5f H %.3f g %.2f; fog density %.3f sigma %.3f vis %.2f km layer %.0f; cloud shadow in the game %s\n",
		              g_atm.ok ? "read" : "not read (yet)", g_atm.bR[0], g_atm.bR[1], g_atm.bR[2], g_atm.HR, g_atm.bMs[0], g_atm.bMe[0], g_atm.HM, g_atm.g,
		              g_atm.fog_dens, g_atm.fog_sig, g_atm.fog_vis_km, g_atm.fog_layer, g_atm.vol_shadow > 0.5 ? "on" : "off");
		s += b;
		{
			std::string hl;
			for (auto& [id, c] : g_shot_haze) { char t[64]; std::snprintf(t, sizeof t, " #%llu=%.2f/%.2f/%.2f", (unsigned long long)id, c.x, c.y, c.z); hl += t; }
			s += "haze radiance behind each burst (HDR scene):"; s += hl.empty() ? " -" : hl; s += "\n";
			s += "haze along the view:" + g_haze_dbg_last + "\n";
		}
		std::snprintf(b, sizeof b, "cloud shadow: volume %s, %llu readings; share of the sun reaching each burst (1 = no cloud in the way):",
		              g_shvol.ok ? "found" : "not found (yet)", (unsigned long long)g_shade_reads);
		s += b; s += tl.empty() ? " -" : tl; s += "\n";
	}
	write_file(g_base + L"status.txt", s.data(), s.size());
}

// uses only data cached at bind time: never calls into a view/resource DCS may have released since
void choose_depth()
{
	uint64_t best = 0;
	uint32_t best_n = 0;
	for (auto& [res, n] : g_draws_prev) {
		if (n <= best_n) continue;
		auto it = g_tex_info.find(res);
		if (it == g_tex_info.end() || !mfx::scene_size_ok(it->second.w, it->second.h, g_bb_w, g_bb_h)) continue;
		best = res; best_n = n;
	}
	{   // the HDR scene's own depth wins whenever there is one; of several, the one most used over the whole frame
		// (some cloud presets: mfx_math.hpp pick_hdr_depth)
		uint32_t fn = 0;
		const uint64_t hb = mfx::pick_hdr_depth(g_hdr_draws_prev, g_draws_prev, [](uint64_t res) {
			auto it = g_tex_info.find(res);
			return it != g_tex_info.end() && mfx::scene_size_ok(it->second.w, it->second.h, g_bb_w, g_bb_h);
		}, 3, &fn);
		if (hb) {
			best = hb;
			best_n = std::max<uint32_t>(fn, 20);   // its whole-frame draws (passes the check below)
		}
	}
	g_depth_top.clear();
	for (auto& [res, n] : g_draws_prev) {
		auto it = g_tex_info.find(res);
		if (n >= 5 && it != g_tex_info.end() && mfx::scene_size_ok(it->second.w, it->second.h, g_bb_w, g_bb_h)) g_depth_top.push_back({res, n});
	}
	std::sort(g_depth_top.begin(), g_depth_top.end(), [](auto& a, auto& b) { return a.second > b.second; });
	if (g_depth_top.size() > 3) g_depth_top.resize(3);
	if (best_n < 20) { g_depth_draws = best_n; return; }
	const TexInfo& d = g_tex_info[best];
	if (best != g_depth_res)
		logf("scene depth: %llx (%ux%u fmt %u samples %u, %u draws)", (unsigned long long)best, d.w, d.h, d.fmt, d.samples, best_n);
	g_depth_res = best; g_depth_draws = best_n;
	g_depth_w = d.w; g_depth_h = d.h; g_depth_fmt = d.fmt; g_depth_samples = d.samples;
}

// ---------------------------------------------------------------- core API
bool c_init(const mfx::Host* h)
{
	g_host = *h;
	g_base = h->base_dir;
	{   // (a long log starts a new file, the old one kept as mfx_old.log: it grew for ever - 660 MB, 2026-12-20)
		WIN32_FILE_ATTRIBUTE_DATA fa;
		if (GetFileAttributesExW((g_base + L"mfx.log").c_str(), GetFileExInfoStandard, &fa) && (fa.nFileSizeHigh || fa.nFileSizeLow > (16u << 20)))
			MoveFileExW((g_base + L"mfx.log").c_str(), (g_base + L"mfx_old.log").c_str(), MOVEFILE_REPLACE_EXISTING);
	}
	g_log = _wfopen((g_base + L"mfx.log").c_str(), L"a");
	QueryPerformanceFrequency(&g_qpf);
	logf("---- %s loaded; device %p swapchain %p", BUILD, static_cast<void*>(h->device), static_cast<void*>(h->swapchain));
	g_dev = nullptr;          // adopted from the presenting swapchain at the first Present
	g_host.device = nullptr;
	register_late_present();
	return true;
}

void c_shutdown()
{
	g_pending.clear();   // waits for any burst still being simulated: no worker may outlive this DLL
	g_lw.stop();   // joins the lighting worker
	g_pool.stop();   // and the shape / tile workers
	g_pairmap.stop();   // and the wake tracer map's builder
	mfx::shader_store().stop();   // and the shader compiler
#ifdef MFX_DEV_TOOLS
	dev_tools_shutdown();
#endif
	unregister_late_present();  // before taking the lock: the callback takes it too
	mask_release_all();         // (the game's blend state back if ours is bound, our copies released)
	std::lock_guard<std::mutex> lk(g_mx);
	g_depth_at_present.release();
	g_depth_at_clear.release();
	for (auto& d : g_depth_copies) d.release();
	rel(g_cs_ms); rel(g_cs_ss); rel(g_cs4_ms); rel(g_cs4_ss);
	g_cs_tried = false;
	g_ir.release(); g_ir_pod.release();
	if (g_pod_ctx) { g_pod_ctx->Release(); g_pod_ctx = nullptr; }
	if (g_main_ctx) { g_main_ctx->Release(); g_main_ctx = nullptr; }
	if (g_main_cam_cb) { g_main_cam_cb->Release(); g_main_cam_cb = nullptr; }
	for (auto& r : g_lag_rb) { if (r.st) r.st->Release(); r.st = nullptr; r.pending = false; }
	for (auto& r : g_pod_rb) { if (r.st) r.st->Release(); r.st = nullptr; r.pending = false; }
	g_ir_ready = false;
	if (g_shade_srv) { g_shade_srv->Release(); g_shade_srv = nullptr; }
	impacts_heartbeat_stop();
	udp_close();
	expo_release();
	logf("---- core shutting down");
	if (g_log) std::fclose(g_log);
	g_log = nullptr;
	g_dev = nullptr;
}

// DCS creates more than one device at start (a 1024x720 startup window, then the game). An add-on that binds
// the FIRST can lose the game for the whole session. We never pick a device here: the device
// is always the one behind the swapchain that is presenting (c_present).
void c_init_device(device* d)
{
	std::lock_guard<std::mutex> lk(g_mx);
	logf("device created (api %d) %p", int(d->get_api()), reinterpret_cast<void*>(d->get_native()));
}

void drop_device_resources()
{
	ribbon_release();
	mask_release_all();
	g_depth_at_present.release();
	g_depth_at_clear.release();
	for (auto& d : g_depth_copies) d.release();
	rel(g_cs_ms); rel(g_cs_ss); rel(g_cs4_ms); rel(g_cs4_ss);
	g_cs_tried = false;
	g_cap = Capture{};
	g_ir.release(); g_ir_pod.release();
	if (g_pod_ctx) { g_pod_ctx->Release(); g_pod_ctx = nullptr; }
	if (g_main_ctx) { g_main_ctx->Release(); g_main_ctx = nullptr; }
	if (g_main_cam_cb) { g_main_cam_cb->Release(); g_main_cam_cb = nullptr; }
	for (auto& r : g_lag_rb) { if (r.st) r.st->Release(); r.st = nullptr; r.pending = false; }
	for (auto& r : g_pod_rb) { if (r.st) r.st->Release(); r.st = nullptr; r.pending = false; }
	g_ir_ready = false;
	expo_release();
	g_shots.clear();
	g_depth_top.clear();
	g_depth_res = 0;
}

void c_destroy_device(device* d)
{
	std::lock_guard<std::mutex> lk(g_mx);
	if (g_dev && reinterpret_cast<ID3D11Device*>(d->get_native()) == g_dev) {
		drop_device_resources();
		g_dev = nullptr;
		g_host.device = nullptr;
		logf("presenting device destroyed");
	}
}

void c_init_swapchain(swapchain*, bool) {}
void c_destroy_swapchain(swapchain*, bool) {}


void c_map(device*, resource r, uint64_t off, uint64_t size, map_access, void** data)
{
	if (!data || !*data) return;
	DiagTimer dt;
	std::lock_guard<std::mutex> lk(g_mx);
	if (!(g_learn_left > 0 && g_cam_ok) && !watched(r.handle)) return;
	uint64_t total = 0;
	if (!native_cbuffer(r.handle, &total)) return;
	if (g_mapped.size() > 1024) g_mapped.clear();
	if (off >= total) return;
	const uint64_t n = std::min<uint64_t>((size == UINT64_MAX || size == 0) ? total - off : size, total - off);
	g_mapped[r.handle] = {static_cast<unsigned char*>(*data), off, n};
}

void c_unmap(device*, resource r)
{
	DiagTimer dt;
	std::lock_guard<std::mutex> lk(g_mx);
	auto it = g_mapped.find(r.handle);
	if (it == g_mapped.end()) return;
	const Mapped m = it->second;
	g_mapped.erase(it);
	on_buffer_bytes(r.handle, m.p, m.off, m.size);
}

void c_update(const void* data, resource r, uint64_t off, uint64_t size)
{
	DiagTimer dt;
	std::lock_guard<std::mutex> lk(g_mx);
	if (!(g_learn_left > 0 && g_cam_ok) && !watched(r.handle)) return;
	uint64_t total = 0;
	if (!native_cbuffer(r.handle, &total)) return;
	if (off >= total || !data) return;
	size = std::min<uint64_t>((size == UINT64_MAX || size == 0) ? total - off : size, total - off);
	on_buffer_bytes(r.handle, static_cast<const unsigned char*>(data), off, size);
}

void c_bind(command_list* cmd, resource_view dsv)
{
	uint64_t res = 0;
	if (dsv.handle) {
		res = native_dsv_resource(dsv.handle);  // the view is alive: DCS is binding it right now
		std::lock_guard<std::mutex> lk(g_mx);
		// re-read at every bind, while the view is alive: a texture DCS frees (mission change, day -> night) can come back
		// at the same address with another size / format, and a stale record filtered out the real scene depth
		// (lead 2026-11-28, at night: we drew over the finished picture)
		if (res) {
			if (g_tex_info.size() > 4096) g_tex_info.clear();
			TexInfo ti{};
			if (native_tex2d(res, ti)) g_tex_info[res] = ti;
		}
		g_cmd_ds[reinterpret_cast<uint64_t>(cmd)] = res;
		return;
	}
	std::lock_guard<std::mutex> lk(g_mx);
	g_cmd_ds[reinterpret_cast<uint64_t>(cmd)] = 0;
}

void c_draw(command_list* cmd)
{
	std::lock_guard<std::mutex> lk(g_mx);
	auto it = g_cmd_ds.find(reinterpret_cast<uint64_t>(cmd));
	if (it != g_cmd_ds.end() && it->second) g_draws[it->second]++;
}

void c_clear_ds(command_list* cmd, resource_view dsv)
{
	std::lock_guard<std::mutex> lk(g_mx);
	if (!g_cap.want_clear_copy || !g_dev || !g_depth_res) return;
	if (native_dsv_resource(dsv.handle) != g_depth_res) return;
	auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(cmd->get_native());
	capture_depth_copy(ctx, g_depth_at_clear);
	g_cap.want_clear_copy = false;
}

void c_present(command_queue* queue, swapchain* sc)
{
	std::lock_guard<std::mutex> lk(g_mx);
	{   // the time since the previous Present: the worst one per perf line shows real hitches
		static LARGE_INTEGER prev{};
		LARGE_INTEGER q;
		QueryPerformanceCounter(&q);
		if (prev.QuadPart && g_qpf.QuadPart) {
			const double ms = 1000.0 * double(q.QuadPart - prev.QuadPart) / double(g_qpf.QuadPart);
			g_win_frame_ms = std::max(g_win_frame_ms, ms);
			if (ms > 100.0 && g_cam_ok)   // a hitch: what did we do in that frame?
				logf("slow frame: %.0f ms (our CPU %.2f ms; bursts started %d, capture %s, %u live, %u being simulated; DCS memory %.1f GB)", ms, g_imp_ms,
				     g_spawned_this_frame, g_cap.active ? "yes" : "no", unsigned(g_shots.size()), unsigned(g_pending.size()), process_private_gb());
		}
		prev = q;
		g_spawned_this_frame = 0;
		{   // diagnostics: once every diag_every_s (config; 0 = off), even with nothing drawn
			static LARGE_INTEGER win0{};
			static int64_t buf_t0 = 0, buf_c0 = 0, frames = 0, frame_buf_prev = 0;
			static double worst_ms = 0, worst_buf_ms = 0;
			const double every = g_icfg_ok ? g_icfg["diag_every_s"].d(0) : 0;
			const int64_t bt = g_diag_buf_ticks.load(), bc = g_diag_buf_calls.load();
			if (every > 0 && g_qpf.QuadPart) {
				if (!win0.QuadPart) { win0 = q; buf_t0 = bt; buf_c0 = bc; frame_buf_prev = bt; }
				else {
					frames++;
					const double fb = 1000.0 * double(bt - frame_buf_prev) / double(g_qpf.QuadPart);
					worst_buf_ms = std::max(worst_buf_ms, fb);
					frame_buf_prev = bt;
					const double win_s = double(q.QuadPart - win0.QuadPart) / double(g_qpf.QuadPart);
					static LARGE_INTEGER pf{};
					if (pf.QuadPart) worst_ms = std::max(worst_ms, 1000.0 * double(q.QuadPart - pf.QuadPart) / double(g_qpf.QuadPart));
					pf = q;
					if (win_s >= every && frames > 0) {
						const double buf_ms = 1000.0 * double(bt - buf_t0) / double(g_qpf.QuadPart);
						const char* lstate = g_learn_left > 0 ? (g_cam_ok ? "learning" : "waiting for the hook's camera")
						                   : (g_learn_wait_until ? "paused after failed rounds" : (g_cambufs.empty() ? "no camera" : "camera found"));
						logf("diag %.1f s: %lld frames, avg %.1f ms, worst %.1f ms; our buffer hooks %.2f ms/frame avg (%lld calls/frame), worst frame %.2f ms; our drawing %.2f ms/frame avg; camera %s (round %d, %d failed in a row); bursts %u; DCS memory %.1f GB",
						     win_s, (long long)frames, 1000.0 * win_s / double(frames), worst_ms, buf_ms / double(frames), (long long)((bc - buf_c0) / frames), worst_buf_ms,
						     g_diag_imp_sum / double(frames), lstate, g_learn_round, g_learn_fails, unsigned(g_shots.size()), process_private_gb());
						win0 = q; buf_t0 = bt; buf_c0 = bc; frames = 0; worst_ms = 0; worst_buf_ms = 0; g_diag_imp_sum = 0;
					}
				}
			}
		}
	}
	harvest_shots();
	runaway_feed();   // (the runaway motors' trails, as the bursts' physics age)
	ribbon_tick();
	g_frame++;
	device* dev = sc->get_device();
	if (dev->get_api() != device_api::d3d11) return;
	auto* native = reinterpret_cast<ID3D11Device*>(dev->get_native());
	if (native != g_dev) {
		if (g_dev) logf("presenting device changed %p -> %p: dropping our resources", static_cast<void*>(g_dev), static_cast<void*>(native));
		drop_device_resources();
		g_dev = native;
	}
	g_host.device = dev;
	ID3D11Texture2D* bb = native_back_buffer(sc);
	if (!bb) return;
	D3D11_TEXTURE2D_DESC bd{};
	bb->GetDesc(&bd);
	bb->Release();
	if (bd.Width < 320 || bd.Height < 200) return;  // not the game's swap chain
	g_bb_w = bd.Width; g_bb_h = bd.Height;
	if (g_bb_h) g_aspect = float(g_bb_w) / float(g_bb_h);

	g_last_queue = queue;
	g_last_sc = sc;
	if (ID3D11Texture2D* bbt = native_back_buffer(sc)) { g_bb_res = reinterpret_cast<uint64_t>(static_cast<ID3D11Resource*>(bbt)); bbt->Release(); }
	g_cam_ok = read_cam(g_cam);
	if (g_cam_ok) {
		const bool was_stale = g_cam_stale > 30;
		g_cam_stale = g_cam.updates == g_cam_last_updates ? g_cam_stale + 1 : 0;
		if (was_stale && g_cam_stale == 0 && (g_learn_fails || g_learn_wait_until)) {   // the camera is back (a mission load): try at once
			g_learn_fails = 0; g_learn_wait_until = 0;
			logf("camera back from the hook - learning again");
		}
		g_cam_last_updates = g_cam.updates;
		if (g_cam_stale > 30) g_cam_ok = false;  // hook not updating (menus, pause)
	}

	// learning bookkeeping
	if (g_learn_left > 0) {
		if (g_cam_ok && --g_learn_left == 0) finish_learning();
	} else {
		bool alive = false;
		for (auto& c : g_cambufs) alive |= g_frame - c.last_frame < RELEARN_AFTER;
		if (!alive && g_learn_wait_until && GetTickCount64() < g_learn_wait_until) {
			// backing off after failed rounds: nothing scanned
		} else if (!alive) {
			g_learn_wait_until = 0;
			if (g_learn_round % 60 == 0 && !g_learn_fails) logf("camera buffer(s) not written for %d frames - relearning (logged every 60th round)", RELEARN_AFTER);
			g_cambufs.clear();
			g_learn_left = LEARN_FRAMES;
			g_learn_round++;
		} else {
			analyse_frame();
			if (g_st.frames >= STATS_FRAMES) report_stats();
		}
	}

	// depth choice from last frame's draws
	g_draws_prev.swap(g_draws);
	g_draws.clear();
	g_hdr_draws_prev.swap(g_hdr_draws);
	g_hdr_draws.clear();
	choose_depth();
	const bool inflight = g_cam_ok && !g_cambufs.empty() && g_depth_draws >= 200;
	g_inflight_frames = inflight ? g_inflight_frames + 1 : 0;

	// capture triggers
	if (g_frame % 30 == 0) {
		const std::wstring flag = g_base + L"capture_now";
		if (GetFileAttributesW(flag.c_str()) != INVALID_FILE_ATTRIBUTES) {
			int n = 2;
			if (FILE* f = _wfopen(flag.c_str(), L"r")) { if (std::fscanf(f, "%d", &n) != 1) n = 2; std::fclose(f); }
			DeleteFileW(flag.c_str());
			start_capture(n, "capture_now file");
		}
	}
	if (g_trace_state == 2) {           // one full frame recorded
		g_trace_state = 0;
		trace_register(false);
		trace_write();
	} else if (g_trace_state == 1) {
		g_trace.clear();
		g_trace_state = 2;
	}
	if (g_frame % 30 == 0) {
		if (GetFileAttributesW((g_base + L"trace_frame").c_str()) != INVALID_FILE_ATTRIBUTES && g_trace_state == 0) {
			DeleteFileW((g_base + L"trace_frame").c_str());
			trace_register(true);
			g_trace_state = 1;
			logf("trace: armed for the next frame");
		}
		if (GetFileAttributesW((g_base + L"calib_now").c_str()) != INVALID_FILE_ATTRIBUTES) {
			int n = 1;
			if (FILE* f = _wfopen((g_base + L"calib_now").c_str(), L"r")) { if (std::fscanf(f, "%d", &n) != 1) n = 1; std::fclose(f); }
			DeleteFileW((g_base + L"calib_now").c_str());
			g_calib_pending = std::clamp(n, 1, 4);
			logf("calib: %d capture(s) armed", g_calib_pending);
		}
		impacts_load_config();
		if (g_dev && g_icfg_ok) g_ir_ready = g_ir.ensure(g_dev, g_base + L"impacts.hlsl", [](const char* m) { logf("%s", m); });  // compile early: errors show before a trigger
		g_imp_off = GetFileAttributesW((g_base + L"impacts_off").c_str()) != INVALID_FILE_ATTRIBUTES;
		g_imp_debug = GetFileAttributesW((g_base + L"impacts_debug").c_str()) != INVALID_FILE_ATTRIBUTES;
#ifdef MFX_DEV_TOOLS
		dev_tools_poll();
#endif
		const std::wstring det = g_base + L"detonate_now";
		if (GetFileAttributesW(det.c_str()) != INVALID_FILE_ATTRIBUTES) {
			char spec[256] = {0};
			if (FILE* f = _wfopen(det.c_str(), L"r")) { if (!std::fgets(spec, sizeof spec, f)) spec[0] = 0; std::fclose(f); }
			DeleteFileW(det.c_str());
			impacts_trigger(spec);
		}
	}
	impacts_poll_events();                     // real detonations: every frame, so the flash is not missed
	gfx_drain();
	impacts_heartbeat();
	// Ctrl+Alt+Shift + F1..F9: a size ladder of test detonations, smallest to biggest (lead 2026-11-24 "give me
	// different size explosions on different control alt shift fn hotkeys"); F10 SA-2 WITHOUT its runaway motor (lead
	// 2026-12-02; was the classic look), F11 SA-2 with its runaway motor (lead 2026-11-28; was a second AIM-54, the
	// same as F6), F12 capture.
	// "WEAPON KG SPEED RANGE": real warhead mass, typical burst speed, farther out for bigger bursts
	static const char* const LADDER[11] = {
		"AIM_9X 9.4 750 250",         // F1  AIM-9X, small continuous-rod
		"P_73 7.4 650 250",           // F2  R-73, small continuous-rod
		"AIM_120C 22 900 300",        // F3  AIM-120C, blast-frag
		"P_27 39 800 350",            // F4  R-27, continuous-rod
		"AIM_7M 39 750 350",          // F5  AIM-7M, blast-frag
		"AIM_54A_Mk47 60.8 723 450",  // F6  AIM-54, big continuous-rod
		"SA3M9M 59 700 450",          // F7  SA-6, HE-frag
		"SA9M38 70 850 500",          // F8  SA-11, HE-frag
		"SA5B55 133 1200 650",        // F9  SA-10, HE-frag
		"SA2V755 196 700 600 flight=12 norunaway",   // F10 SA-2, its motor still burning, but no runaway motor
		"SA2V755 196 700 600 flight=12 runaway",   // F11 SA-2, its motor still burning: the runaway motor, always
	};
	static bool fdown[11] = {};
	const bool mods = (GetAsyncKeyState(VK_CONTROL) & 0x8000) && (GetAsyncKeyState(VK_MENU) & 0x8000) &&
	                  (GetAsyncKeyState(VK_SHIFT) & 0x8000) && GetForegroundWindow() == static_cast<HWND>(sc->get_hwnd());
	for (int k = 0; k < 11; k++) {
		const bool dn = mods && (GetAsyncKeyState(VK_F1 + k) & 0x8000);
		if (dn && !fdown[k]) impacts_trigger(LADDER[k]);
		fdown[k] = dn;
	}
	const bool hk = (GetAsyncKeyState(VK_CONTROL) & 0x8000) && (GetAsyncKeyState(VK_MENU) & 0x8000) &&
	                (GetAsyncKeyState(VK_SHIFT) & 0x8000) && (GetAsyncKeyState(VK_F12) & 0x8000) &&
	                GetForegroundWindow() == static_cast<HWND>(sc->get_hwnd());
	if (hk && !g_hotkey_down) start_capture(2, "hotkey");
	g_hotkey_down = hk;
	// (no automatic capture any more: it wrote ~30 MB in one frame - a half-second hitch on everyone's first flight)

	if (g_cap.active && g_dev) {
		auto* ctx = reinterpret_cast<ID3D11DeviceContext*>(queue->get_immediate_command_list()->get_native());
		// depth of the previous captured frame as it stood when DCS cleared it (copied in c_clear_ds)
		if (g_cap.clear_for >= 0 && g_depth_at_clear.filled) {
			wchar_t fn[64];
			swprintf(fn, 64, L"f%d_depth_at_clear.f32", g_cap.clear_for);
			write_depth(ctx, g_depth_at_clear, fn);
			g_depth_at_clear.filled = false;
			g_cap.clear_for = -1;
		} else if (g_cap.clear_for >= 0 && g_frame > g_cap.clear_armed_frame + 2) {
			logf("capture: DCS did not clear the scene depth within 2 frames - no at_clear depth for frame %d", g_cap.clear_for);
			g_cap.clear_for = -1;
			g_cap.want_clear_copy = false;
		}
		g_last_queue = queue;
		g_last_sc = sc;
		// with reshade_present available the capture happens there (after every add-on drew); fall back here if
		// it has not fired for this capture within 3 frames
		const bool late = g_rp_registered && g_rp_seen;
		if (g_cap.frames_left > 0 && (!late || g_frame > g_cap.clear_armed_frame + 3)) {
			if (late) logf("capture: reshade_present did not capture within 3 frames - capturing at present");
			capture_frame(queue, sc);
		}
		// finished only when every requested frame was taken (the late path takes them in on_reshade_present)
		else if (g_cap.frames_left == 0 && g_cap.clear_for < 0) { g_cap.active = false; logf("capture complete: %ls", g_cap.dir.c_str()); }
	}

	g_prev_snaps.swap(g_snaps);
	g_snaps.clear();
	std::swap(g_prev_main_proj, g_main_proj);
	std::swap(g_prev_main_view, g_main_view);
	g_main_proj.ok = false;
	g_main_view.ok = false;
	g_snap_order = 0;
	if (g_frame % 120 == 0 || (!g_shots.empty() && g_frame % 60 == 0)) write_status();
	{   // DCS's memory once a minute of wall clock, whatever we are doing
		static uint64_t last = 0;
		const uint64_t now = GetTickCount64();
		if (now - last > 60000) { last = now; logf("memory: DCS %.2f GB private", process_private_gb()); }
	}
	if (g_shots.empty() && g_frame % 60 == 0) { g_win_frame_ms = 0; g_win_cpu_ms = 0; }   // the worst-frame window covers only time with shots live
	static uint64_t perf_said = 0;
	if (!g_shots.empty() && GetTickCount64() - perf_said >= 1000)   // (by the clock, not by frames: five lines a second at 300 fps)
	{
		perf_said = GetTickCount64();
		logf("impacts perf: %u shots (%u off screen), CPU %.2f ms, GPU %.2f ms, vfov %.1f, %u tubes %u blobs, %u entries, %u busy tiles, max %u/tile, fps %.0f, "
		     "worst frame %.1f ms, worst CPU %.2f ms; CPU: shapes %.2f (wakes %.2f), lighting %.2f, tiles %.2f, shader check %.2f, upload + draw %.2f; "
		     "aircraft %u, wake elements %u, damage trails %u, wreck pieces %u (kills %llu)",
		     unsigned(g_shots.size()), unsigned(g_imp_offscreen), g_imp_ms, g_ir.gpu_ms, g_imp_vfov, unsigned(g_imp_tubes), unsigned(g_imp_blobs), unsigned(g_imp_entries),
		     unsigned(g_imp_busy), unsigned(g_imp_max_tile), g_fps, g_win_frame_ms, g_win_cpu_ms,
		     g_imp_stage[0], g_wake_ms, g_imp_stage[1], g_imp_stage[2], g_imp_stage[3], g_imp_stage[4],
		     unsigned(g_wake.air.size()), unsigned(g_wake.n_elements()), unsigned(std::count_if(g_shots.begin(), g_shots.end(), [](const ActiveShot& s) { return bool(s.trail); })),
		     unsigned(std::count_if(g_shots.begin(), g_shots.end(), [](const ActiveShot& s) { return bool(s.wreck); })), (unsigned long long)g_kills);
		g_win_frame_ms = 0; g_win_cpu_ms = 0;
	}
}

const mfx::CoreApi g_api = {
	mfx::CORE_ABI, BUILD, c_init, c_shutdown, c_init_device, c_destroy_device, c_init_swapchain, c_destroy_swapchain,
	c_map, c_unmap, c_update, c_bind, c_draw, c_clear_ds, c_present,
};

} // namespace

extern "C" __declspec(dllexport) const mfx::CoreApi* mfx_core_get(uint32_t abi)
{
	return abi == mfx::CORE_ABI ? &g_api : nullptr;
}
