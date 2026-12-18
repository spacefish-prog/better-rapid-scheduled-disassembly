// Native (Linux) test of addon/src/mfx_math.hpp: build + run with addon/build.sh test
#include "../src/mfx_math.hpp"
#include <cstdio>
#include <unordered_map>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

// DCS-like reversed infinite projection in the layout seen live ("lay 1": m14 = 1, m11 = near)
static void make_proj(float* m, float vfov_deg, float aspect, float near_m, float jx = 0, float jy = 0)
{
	for (int i = 0; i < 16; i++) m[i] = 0;
	const float t = std::tan(vfov_deg * 3.14159265f / 360.0f);
	m[5] = 1.0f / t; m[0] = m[5] / aspect;
	m[11] = near_m; m[14] = 1.0f;
	m[8] = jx; m[9] = jy;
}

static void norm(double* v) { double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); for (int k = 0; k < 3; k++) v[k] /= l; }
static void cross(const double* a, const double* b, double* o) { o[0] = a[1] * b[2] - a[2] * b[1]; o[1] = a[2] * b[0] - a[0] * b[2]; o[2] = a[0] * b[1] - a[1] * b[0]; }

int main()
{
	// projection
	float m[16];
	mfx::ProjInfo pi;
	make_proj(m, 58.7f, 16.0f / 9.0f, 0.02f);
	CHECK(mfx::test_proj(m, 16.0f / 9.0f, pi));
	CHECK(pi.lay == 1 && std::fabs(pi.near_m - 0.02f) < 1e-6f);
	CHECK(std::fabs(2 * std::atan(pi.tan_half_v) * 180 / 3.14159265f - 58.7f) < 0.01f);
	CHECK(!mfx::test_proj(m, 4.0f / 3.0f, pi));              // wrong aspect (a mirror pass) rejected
	make_proj(m, 58.7f, 16.0f / 9.0f, 0.02f, 3e-4f, -2e-4f);  // sub-pixel jitter is accepted and reported
	CHECK(mfx::test_proj(m, 16.0f / 9.0f, pi) && pi.off[2] == 3e-4f && pi.off[3] == -2e-4f);
	make_proj(m, 58.7f, 16.0f / 9.0f, 0.02f); m[10] = 1.0f;  // conventional (non-reversed) depth rejected
	CHECK(!mfx::test_proj(m, 16.0f / 9.0f, pi));
	make_proj(m, 58.7f, 16.0f / 9.0f, 0.02f); std::swap(m[11], m[14]);  // transposed storage = lay 0
	CHECK(mfx::test_proj(m, 16.0f / 9.0f, pi) && pi.lay == 0);
	float id[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
	CHECK(!mfx::test_proj(id, 0, pi));                        // an identity/world matrix is not a projection

	// view: rows forward, up, right (perm 0, as DCS's camera buffer +128)
	mfx::Cam cam{};
	double f[3] = {0.6, -0.2, 0.77}, u0[3] = {0, 1, 0}, r[3], u[3];
	norm(f); cross(f, u0, r); norm(r); cross(r, f, u); norm(u);
	for (int k = 0; k < 3; k++) { cam.fwd[k] = f[k]; cam.up[k] = u[k]; cam.right[k] = r[k]; }
	float v[16] = {0};
	for (int k = 0; k < 3; k++) { v[k] = float(f[k]); v[4 + k] = float(u[k]); v[8 + k] = float(r[k]); }
	v[15] = 1;
	mfx::ViewInfo vi;
	CHECK(mfx::test_view(v, cam, vi) && vi.lay == 1 && vi.perm == 0);
	float vt[16];
	for (int a = 0; a < 4; a++) for (int b = 0; b < 4; b++) vt[4 * a + b] = v[4 * b + a];
	CHECK(mfx::test_view(vt, cam, vi) && vi.lay == 0 && vi.perm == 0);
	// a permutation re-maps coordinate axes for all rows alike, so a mirrored basis or a turned camera never matches
	float vn[16]; std::memcpy(vn, v, sizeof v); for (int k = 0; k < 3; k++) vn[8 + k] = -vn[8 + k];  // right negated
	CHECK(!mfx::test_view(vn, cam, vi));
	mfx::Cam other = cam; for (int k = 0; k < 3; k++) { other.fwd[k] = -cam.fwd[k]; other.right[k] = -cam.right[k]; }
	CHECK(!mfx::test_view(v, other, vi));
	// storage in (x, z, y) axes: found as base permutation 1, no flips -> perm 8
	float vs[16]; std::memcpy(vs, v, sizeof v);
	for (int r = 0; r < 3; r++) std::swap(vs[4 * r + 1], vs[4 * r + 2]);
	CHECK(mfx::test_view(vs, cam, vi) && vi.perm == 8);
	float vm[16]; std::memcpy(vm, v, sizeof v); vm[12] = 5.0f;  // world translation present: not camera-relative
	CHECK(!mfx::test_view(vm, cam, vi));

	// position search
	cam.pos[0] = -281234.5; cam.pos[1] = 2512.25; cam.pos[2] = 612345.75;
	float pf[3] = {float(cam.pos[0]), float(cam.pos[1]), float(cam.pos[2])};
	CHECK(mfx::match_pos_f3(reinterpret_cast<unsigned char*>(pf), cam, 1.0) >= 0);
	pf[1] += 50;
	CHECK(mfx::match_pos_f3(reinterpret_cast<unsigned char*>(pf), cam, 1.0) < 0);

	// HDR scene depth choice. Counts as logged live 2026-11-28 (cloud preset on / off).
	{
		using M = std::unordered_map<uint64_t, uint32_t>;
		const uint64_t SCENE = 0x23fe313d1f8, CLOUD = 0x23fe313cf78, SMALL = 0x1234;
		auto all_ok = [](uint64_t) { return true; };
		uint32_t fn = 0;
		// clouds: the scene depth has FEWER HDR draws (5) than another depth (6), but far more over the frame
		M hdr{{SCENE, 5}, {CLOUD, 6}}, frame{{SCENE, 535}, {CLOUD, 20}};
		CHECK(mfx::pick_hdr_depth(hdr, frame, all_ok, 3, &fn) == SCENE && fn == 535);
		// non-vacuity: the old rule (most HDR draws) picked the other depth on exactly these counts
		uint64_t old_pick = 0; uint32_t old_n = 0;
		for (auto& kv : hdr) if (kv.second > old_n) { old_pick = kv.first; old_n = kv.second; }
		CHECK(old_pick == CLOUD);
		// the counts tipping by one as the camera moves: still the scene depth, every time
		for (uint32_t a = 3; a <= 8; a++) for (uint32_t b = 3; b <= 8; b++) {
			M h{{SCENE, a}, {CLOUD, b}};
			CHECK(mfx::pick_hdr_depth(h, frame, all_ok, 3, nullptr) == SCENE);
		}
		// no clouds: the scene depth dominates both counts
		M hdr2{{SCENE, 38}, {CLOUD, 4}}, frame2{{SCENE, 2400}, {CLOUD, 20}};
		CHECK(mfx::pick_hdr_depth(hdr2, frame2, all_ok, 3, nullptr) == SCENE);
		// fewer than min_hdr HDR draws: not a candidate; none left = 0 (the caller keeps the whole-frame pick)
		M hdr3{{SCENE, 2}, {CLOUD, 2}};
		CHECK(mfx::pick_hdr_depth(hdr3, frame, all_ok, 3, &fn) == 0 && fn == 0);
		M hdr4{{SCENE, 2}, {CLOUD, 6}};
		CHECK(mfx::pick_hdr_depth(hdr4, frame, all_ok, 3, nullptr) == CLOUD);
		// wrong size (not the back buffer's): never, however busy
		M hdr5{{SCENE, 5}, {SMALL, 50}}, frame5{{SCENE, 535}, {SMALL, 9000}};
		CHECK(mfx::pick_hdr_depth(hdr5, frame5, [&](uint64_t r) { return r != SMALL; }, 3, nullptr) == SCENE);
		// missing from the whole-frame counts: falls back to its HDR draws; ties resolve the same way in any map order
		M hdr6{{SCENE, 7}, {CLOUD, 7}}, frame6{};
		const uint64_t t1 = mfx::pick_hdr_depth(hdr6, frame6, all_ok, 3, &fn);
		M hdr7; hdr7[CLOUD] = 7; hdr7[SCENE] = 7;
		CHECK(t1 == mfx::pick_hdr_depth(hdr7, frame6, all_ok, 3, nullptr) && fn == 7);
		CHECK(mfx::pick_hdr_depth(M{}, frame, all_ok, 3, nullptr) == 0);
	}

	{   // scene size: native, upscaled (DLSS quality 2/3, performance 1/2, ultra performance 1/3, odd roundings), not other shapes
		CHECK(mfx::scene_size_ok(1920, 1080, 1920, 1080));
		CHECK(mfx::scene_size_ok(1280, 720, 1920, 1080));
		CHECK(mfx::scene_size_ok(1707, 960, 2560, 1440));
		CHECK(mfx::scene_size_ok(960, 540, 1920, 1080));
		CHECK(mfx::scene_size_ok(640, 360, 1920, 1080));
		CHECK(mfx::scene_size_ok(1279, 719, 1920, 1080));
		CHECK(!mfx::scene_size_ok(480, 270, 1920, 1080));     // quarter size: cloud and bloom buffers
		CHECK(!mfx::scene_size_ok(1024, 1024, 1920, 1080));   // shadow maps
		CHECK(!mfx::scene_size_ok(2560, 1440, 1920, 1080));   // bigger than the picture
		CHECK(!mfx::scene_size_ok(1920, 1200, 1920, 1080));
		CHECK(!mfx::scene_size_ok(0, 0, 1920, 1080));
	}

	// cloud occlusion: time-based easing of the transmittance (independent of frame rate)
	{
		double a = 1.0, b = 1.0;
		for (int f = 0; f < 100; f++) a = mfx::ease_over_time(a, 0.0, 0.01, 0.25);   // 100 fps for 1 s
		for (int f = 0; f < 30; f++) b = mfx::ease_over_time(b, 0.0, 1.0 / 30, 0.25);  // 30 fps for 1 s
		CHECK(std::fabs(a - std::exp(-4.0)) < 1e-9 && std::fabs(b - std::exp(-4.0)) < 1e-9);
		CHECK(mfx::ease_over_time(0.2, 0.8, 0.01, 0.0) == 0.8);                         // tau 0: at once
		CHECK(mfx::ease_over_time(0.2, 0.8, 0.0, 0.25) == 0.2);                         // no time passed: unchanged
		double n = 0.5, lo = 1.0, hi = 0.0;
		for (int f = 0; f < 200; f++) { n = mfx::ease_over_time(n, (f & 1) ? 0.4 : 0.6, 0.01, 0.25); if (f > 100) { lo = std::min(lo, n); hi = std::max(hi, n); } }
		CHECK(hi - lo < 0.01);                                                          // reading noise +-0.1 -> under 1%
	}

	{   // the hook's place / time packet, with and without the mission's cloud layer
		mfx::Geo g;
		CHECK(mfx::parse_geo_packet("MFXG1 42.17800 42.48000 2026 12 18 64800.0 4.00", g) && g.cloud_base_m < 0);   // (an older hook)
		CHECK(mfx::parse_geo_packet("MFXG1 42.17800 42.48000 2026 12 18 64800.0 4.00 2286 1500", g) && g.cloud_base_m == 2286 && g.cloud_thick_m == 1500);
		CHECK(mfx::parse_geo_packet("MFXG1 42.17800 42.48000 2026 12 18 64800.0 4.00 2286 0", g) && g.cloud_base_m < 0);   // (no layer)
		CHECK(!mfx::parse_geo_packet("MFXG1 42.17800 42.48000 2026 12 18 64800.0 4.00 2286", g));
	}
	std::printf(fails ? "%d FAILED\n" : "math OK\n", fails);
	return fails ? 1 : 0;
}
