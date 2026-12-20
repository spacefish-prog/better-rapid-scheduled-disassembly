// impacts.hlsl compiled once for both renderers (the scene's, the targeting pod's), away from the game's frame: on its own
// thread, and kept on disk. Windows' compiler takes 5 .. 15 s over ps_main; on the frame thread that was DCS frozen for as long
// at every start, and once more in flight when the pod was first switched on (each renderer compiled its own), measured
// 2026-12-20. Until the first one is ready nothing of ours is drawn; while a changed one compiles the one before it goes on.
// Kept beside the shader in shader_cache.bin, good for exactly the source it was made from.
#pragma once
#include <windows.h>
#include <d3dcommon.h>
#include <d3dcompiler.h>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace mfx {

enum ShaderId { SH_VS, SH_MAIN_MS, SH_MAIN, SH_DEPTH_MS, SH_DEPTH, SH_HEAL_GATHER_MS, SH_HEAL_GATHER, SH_HEAL_PUT, SH_UP_MS, SH_UP, SH_GLOW, SH_PROBE, SH_N };
struct ShaderSet { std::vector<char> code[SH_N]; };

struct ShaderStore {
	using Log = std::function<void(const char*)>;
	std::shared_ptr<const ShaderSet> ready;   // the newest that compiled
	uint64_t version = 0;                     // counts them (0: none yet)

	// frame thread: takes what is finished, starts on the file when it has changed
	void poll(const std::wstring& path, const Log& log)
	{
		if (th_.joinable()) {
			if (!done_) return;
			th_.join();
			for (auto& m : notes_) log(m.c_str());
			notes_.clear();
			if (retry_) time_ = {};
			if (out_) { ready = out_; version++; out_.reset(); }
		}
		WIN32_FILE_ATTRIBUTE_DATA fa;
		if (!GetFileAttributesExW(path.c_str(), GetFileExInfoStandard, &fa) || std::memcmp(&fa.ftLastWriteTime, &time_, sizeof time_) == 0) return;
		time_ = fa.ftLastWriteTime;
		path_ = path; done_ = false; retry_ = false;
		th_ = std::thread([this] { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL); work(); done_ = true; });
	}
	// what was kept on disk does not run on this device: made again, once
	void bad(const Log& log)
	{
		if (!from_disk_) return;
		log("impacts: the kept shader does not run here - compiling it again");
		DeleteFileW(cache_path().c_str());
		time_ = {};
	}
	// on a core reload (no thread may outlive this DLL's code); at process exit Windows has already ended it: let go of it
	void stop() { quit_ = true; if (th_.joinable()) th_.join(); quit_ = false; time_ = {}; ready.reset(); version = 0; }
	~ShaderStore() { if (th_.joinable()) th_.detach(); }

private:
	struct Entry { const char* name; const char* target; bool ms; };
	static const Entry& entry(int k)
	{
		static const Entry E[SH_N] = {{"vs_main", "vs_5_0", false}, {"ps_main", "ps_5_0", true}, {"ps_main", "ps_5_0", false}, {"ps_depth", "ps_5_0", true}, {"ps_depth", "ps_5_0", false},
		                              {"ps_heal_gather", "ps_5_0", true}, {"ps_heal_gather", "ps_5_0", false}, {"ps_heal_put", "ps_5_0", false}, {"ps_up", "ps_5_0", true}, {"ps_up", "ps_5_0", false},
		                              {"ps_cloud_glow", "ps_5_0", false}, {"ps_probe", "ps_5_0", false}};
		return E[k];
	}
	static constexpr uint32_t MAGIC = 0x3153464Du;   // "MFS1": raise with a change of flags or entries
	static uint64_t hash(const void* p, size_t n, uint64_t h = 14695981039346656037ull) { for (auto* b = static_cast<const unsigned char*>(p); n--; b++) h = (h ^ *b) * 1099511628211ull; return h; }
	std::wstring cache_path() const { const size_t k = path_.find_last_of(L"\\/"); return (k == std::wstring::npos ? L"" : path_.substr(0, k + 1)) + L"shader_cache.bin"; }
	static bool slurp(const std::wstring& p, std::string& out)
	{
		FILE* f = _wfopen(p.c_str(), L"rb");
		if (!f) return false;
		char buf[65536]; size_t n;
		while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) out.append(buf, n);
		std::fclose(f);
		return true;
	}
	// the file: magic, the source's hash, then each shader's length and code, then the hash of all before it
	bool load(uint64_t src, ShaderSet& S) const
	{
		std::string d;
		if (!slurp(cache_path(), d) || d.size() < 20 + 4 * SH_N) return false;
		uint32_t m; uint64_t h, end;
		std::memcpy(&m, d.data(), 4); std::memcpy(&h, d.data() + 4, 8); std::memcpy(&end, d.data() + d.size() - 8, 8);
		if (m != MAGIC || h != src || end != hash(d.data(), d.size() - 8)) return false;
		size_t at = 12; const size_t stop_at = d.size() - 8;
		for (auto& c : S.code) {
			uint32_t n;
			if (stop_at - at < 4) return false;
			std::memcpy(&n, d.data() + at, 4); at += 4;
			if (stop_at - at < n) return false;
			c.assign(d.data() + at, d.data() + at + n); at += n;
		}
		return at == stop_at;
	}
	void save(uint64_t src, const ShaderSet& S) const
	{
		std::string d;
		auto add = [&](const void* p, size_t n) { d.append(static_cast<const char*>(p), n); };
		const uint32_t m = MAGIC; add(&m, 4); add(&src, 8);
		for (auto& c : S.code) { const uint32_t n = uint32_t(c.size()); add(&n, 4); add(c.data(), c.size()); }
		const uint64_t h = hash(d.data(), d.size()); add(&h, 8);
		const std::wstring p = cache_path(), t = p + L".new";
		FILE* f = _wfopen(t.c_str(), L"wb");
		if (!f) return;
		const bool ok = std::fwrite(d.data(), 1, d.size(), f) == d.size();
		if (std::fclose(f) == 0 && ok) MoveFileExW(t.c_str(), p.c_str(), MOVEFILE_REPLACE_EXISTING);
		else DeleteFileW(t.c_str());
	}
	void work()
	{
		const ULONGLONG t0 = GetTickCount64();
		auto note = [&](const std::string& m) { notes_.push_back(m); };
		std::string src;
		if (!slurp(path_, src) || src.empty()) { retry_ = true; note("impacts: shader file not readable - trying again"); return; }   // (being copied in)
		const uint64_t h = hash(src.data(), src.size());
		auto S = std::make_shared<ShaderSet>();
		from_disk_ = load(h, *S);
		if (from_disk_) { out_ = S; note("impacts: shader ready (kept from before), " + std::to_string(GetTickCount64() - t0) + " ms"); return; }
		*S = ShaderSet{};
		HMODULE dc = LoadLibraryW(L"d3dcompiler_47.dll");
		auto fn = dc ? reinterpret_cast<pD3DCompile>(reinterpret_cast<void*>(GetProcAddress(dc, "D3DCompile"))) : nullptr;
		if (!fn) { note("impacts: D3DCompile unavailable"); return; }
		bool ok[SH_N] = {};
		std::string err[SH_N];
		std::atomic<int> next{0};
		static const int ORDER[SH_N] = {SH_MAIN_MS, SH_MAIN, SH_VS, SH_DEPTH_MS, SH_DEPTH, SH_HEAL_GATHER_MS, SH_HEAL_GATHER, SH_HEAL_PUT, SH_UP_MS, SH_UP, SH_GLOW, SH_PROBE};   // (the two long ones first, side by side)
		auto run = [&] {
			for (int i; (i = next.fetch_add(1)) < SH_N && !quit_;) {
				const int k = ORDER[i];
				const D3D_SHADER_MACRO defs[] = {{"DEPTH_MS", "1"}, {nullptr, nullptr}};
				ID3DBlob *out = nullptr, *e = nullptr;
				const HRESULT hr = fn(src.data(), src.size(), "impacts.hlsl", entry(k).ms ? defs : nullptr, nullptr, entry(k).name, entry(k).target, D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &out, &e);
				if (SUCCEEDED(hr) && out) { auto* p = static_cast<const char*>(out->GetBufferPointer()); S->code[k].assign(p, p + out->GetBufferSize()); ok[k] = true; }
				else if (e) err[k].assign(static_cast<const char*>(e->GetBufferPointer()), std::min<size_t>(e->GetBufferSize(), 600));
				if (out) out->Release();
				if (e) e->Release();
			}
		};
		{ std::thread other([&] { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL); run(); }); run(); other.join(); }
		if (quit_) return;
		bool all = true;
		for (int k = 0; k < SH_N; k++) if (!ok[k]) { all = false; note(std::string("impacts: shader compile FAILED (keeping the previous shader): ") + entry(k).name + ": " + err[k]); }
		if (!ok[SH_VS] || !ok[SH_MAIN] || !ok[SH_MAIN_MS]) return;
		if (all) save(h, *S);
		out_ = S;
		note("impacts: shader compiled in " + std::to_string((GetTickCount64() - t0) / 100 / 10.0).substr(0, 5) + " s (beside the game)");
	}
	std::thread th_;
	std::atomic<bool> done_{false}, quit_{false};
	bool retry_ = false, from_disk_ = false;
	FILETIME time_{};
	std::wstring path_;
	std::vector<std::string> notes_;
	std::shared_ptr<const ShaderSet> out_;
};
inline ShaderStore& shader_store() { static ShaderStore s; return s; }

}  // namespace mfx
