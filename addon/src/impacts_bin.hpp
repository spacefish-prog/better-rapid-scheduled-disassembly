// missile_fx impacts: GPU data layout and screen-tile binning (portable C++, natively tested in tests/test_impacts.cpp)
#pragma once
#include "impacts_sim.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <vector>

namespace mfx {

struct GTube { float a[3]; float s; float b[3]; float rho; float col[3]; float p0; float em[3]; float p1; float n[4]; };   // p0, p1: joint widths at a, b; n: a smoke trail's bulges (Tube::no, nk; nk 0 = smooth)
struct GBlob { float c[3]; float rho; float m0[4]; float m1[4]; float col[3]; float p0; float em[3]; float p1; };   // p0: seed; rolling billows: (m1[2], m1[3], p1) = their turn; else p1: churn
struct FrameCB { float camF[4], camR[4], camU[4], screen[4]; uint32_t tiles[4]; float depthInfo[4]; float expo[4]; float noise[4]; float noise2[4]; float sun[4]; float noise3[4]; float noise4[4]; float noise5[4]; float lift[4]; float noise6[4]; float order[4]; float camPos[4]; float surf[4]; float surf2[4]; float surf3[4]; float surf4[4]; };   // order: DepthBins' scale (lo, k), x on; camPos: see impacts.hlsl
static_assert(sizeof(GTube) == 80 && sizeof(GBlob) == 80 && sizeof(FrameCB) == 336, "GPU struct layout");

struct CamView {          // this frame's camera: DCS's own rotation + projection, Lua world position
	V3 pos, fwd, right, up;
	double tan_h, tan_v, near_m;
	int W, H;
	double jx = 0, jy = 0;   // an upscaler's sub-pixel camera shift this frame (normalised screen units; 0 without one)
};

// smallest eigenvalue of a symmetric 3x3 (closed form) -> the ellipsoid's largest radius 1/sqrt(lambda_min)
inline double sym3_min_eig(const double M[3][3])
{
	double p1 = M[0][1] * M[0][1] + M[0][2] * M[0][2] + M[1][2] * M[1][2];
	double q = (M[0][0] + M[1][1] + M[2][2]) / 3.0;
	if (p1 < 1e-30) return std::min({M[0][0], M[1][1], M[2][2]});
	double p2 = (M[0][0] - q) * (M[0][0] - q) + (M[1][1] - q) * (M[1][1] - q) + (M[2][2] - q) * (M[2][2] - q) + 2 * p1;
	double p = std::sqrt(p2 / 6.0);
	double B[3][3];
	for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) B[i][j] = (M[i][j] - (i == j ? q : 0)) / p;
	double r = (B[0][0] * (B[1][1] * B[2][2] - B[1][2] * B[2][1]) - B[0][1] * (B[1][0] * B[2][2] - B[1][2] * B[2][0]) +
	            B[0][2] * (B[1][0] * B[2][1] - B[1][1] * B[2][0])) / 2.0;
	double phi = r <= -1 ? 3.141592653589793 / 3 : (r >= 1 ? 0 : std::acos(r) / 3);
	return q + 2 * p * std::cos(phi + 2 * 3.141592653589793 / 3);
}

// Bins primitives into tiles. Output: per tile (first, count) and the flat index list (bit 31 = blob).
struct Binned {
	std::vector<GTube> tubes;
	std::vector<GBlob> blobs;
	std::vector<uint32_t> range;   // 2 per tile
	std::vector<uint32_t> list;
	int tiles_x = 0, tiles_y = 0;
	size_t max_per_tile = 0, busy_tiles = 0, culled = 0, neg_tubes = 0, neg_blobs = 0;
	Noise nz;   // from Prims: billow erosion (FrameCB.noise)
	int layers = 0;   // from Prims: smoke layering (FrameCB.noise3.w carries layer_sharp when on)
	double layer_sharp = 1.0;
	// bin()'s working lists, kept here so they grow once and are reused frame to frame. NOT thread_local: a
	// thread_local with a destructor in this DLL hung DCS on exit (2026-12-12) - unloading the core ran the threads
	// runtime's key cleanup, which deadlocked on its own lock, and that only happened once a burst had been drawn
	std::vector<uint64_t> scratch_pairs;
	std::vector<uint32_t> scratch_cnt, scratch_cur;
	// (parallel binning: each chunk of shapes its own pairs and shapes, kept between frames as the lists above)
	struct Chunk { std::vector<uint64_t> pairs; std::vector<GTube> tubes; std::vector<GBlob> blobs; size_t culled = 0, whole = 0; double sw = 0, swx = 0, swxx = 0; };
	std::vector<Chunk> chunks;
	size_t blob_entries = 0, tube_entries = 0;   // (tile, shape) pairs before the per-tile cap: puffs / tubes
	size_t whole_tubes = 0, whole_blobs = 0;     // shapes over the whole screen (the camera inside their box)
	// where this frame's smoke is (for DepthBins' scale): its shapes' log(distance), weighted by how much each can add
	double dist_w = 0, dist_mean = 0, dist_sd = 0;
	double order_lo = 0, order_k = 0;            // the scale the shader draws with (set by the renderer; 0 = KBuf)
};
// runs f(i) for i in 0..n, in any order and on any threads, and returns when all are done (empty: in turn, here)
using ParFor = std::function<void(size_t, const std::function<void(size_t)>&)>;

// world-axis half extents of the 3-sigma ellipsoid exp(-x'Mx): 3 * sqrt(diag(M^-1))
inline V3 ellipsoid_half_extents(const double M[3][3])
{
	double a = M[0][0], b = M[0][1], c = M[0][2], d = M[1][1], e = M[1][2], f = M[2][2];
	double c00 = d * f - e * e, c11 = a * f - c * c, c22 = a * d - b * b;
	double det = a * c00 - b * (b * f - e * c) + c * (b * e - d * c);
	if (det <= 1e-30) return V3(1e6, 1e6, 1e6);
	return V3(3 * std::sqrt(std::max(c00 / det, 0.0)), 3 * std::sqrt(std::max(c11 / det, 0.0)), 3 * std::sqrt(std::max(c22 / det, 0.0)));
}

// Screen rectangle (pixels, clamped to the screen) of a world-axis box with camera-relative centre c and half extents
// h. The box is clipped at a plane just in front of the camera and only the part in front is projected; the whole
// screen when the camera is INSIDE the box; false when nothing of it is on screen. (Before 'impacts 4' any corner
// near/behind the camera meant whole screen: flying past smoke made every nearby shape full-screen, 2040 tiles,
// 16.8 ms GPU, lead 2026-11-24 'only in the cockpit'.)
inline bool screen_rect(const CamView& cv, const V3& c, const V3& h, double r[4])
{
	const double fy = cv.H * 0.5 / cv.tan_v, fx = cv.W * 0.5 / cv.tan_h;
	if (std::fabs(c.x) <= h.x && std::fabs(c.y) <= h.y && std::fabs(c.z) <= h.z) {
		r[0] = 0; r[1] = 0; r[2] = cv.W - 1; r[3] = cv.H - 1;
		return true;
	}
	const double zc = 0.25;  // clip plane (m) in front of the camera
	V3 pts[8];
	double zs[8];
	for (int k = 0; k < 8; k++) {
		pts[k] = c + V3((k & 1) ? h.x : -h.x, (k & 2) ? h.y : -h.y, (k & 4) ? h.z : -h.z);
		zs[k] = dot(pts[k], cv.fwd);
	}
	double mnx = 1e30, mny = 1e30, mxx = -1e30, mxy = -1e30;
	int n_front = 0;
	auto add = [&](const V3& p, double z) {
		double sx = cv.W * 0.5 + dot(p, cv.right) / z * fx, sy = cv.H * 0.5 - dot(p, cv.up) / z * fy;
		mnx = std::min(mnx, sx); mxx = std::max(mxx, sx); mny = std::min(mny, sy); mxy = std::max(mxy, sy);
		n_front++;
	};
	for (int k = 0; k < 8; k++) if (zs[k] >= zc) add(pts[k], zs[k]);
	static const int E[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
	for (auto& e : E) {
		double za = zs[e[0]], zb = zs[e[1]];
		if ((za < zc) != (zb < zc)) {
			double t = (zc - za) / (zb - za);
			add(pts[e[0]] + (pts[e[1]] - pts[e[0]]) * t, zc);
		}
	}
	if (n_front == 0) return false;   // entirely behind the camera
	mnx -= 2; mny -= 2; mxx += 2; mxy += 2;
	if (mxx < 0 || mxy < 0 || mnx >= cv.W || mny >= cv.H) return false;
	r[0] = std::max(mnx, 0.0); r[1] = std::max(mny, 0.0); r[2] = std::min(mxx, cv.W - 1.0); r[3] = std::min(mxy, cv.H - 1.0);
	return true;
}

// is any part of a shot (at this age) on screen? (conservative: false only when it certainly is not)
inline bool shot_on_screen(const Shot& S, double age, const CamView& cv)
{
	V3 lo, hi;
	shot_bounds(S, age, lo, hi);
	double r[4];
	return screen_rect(cv, (lo + hi) * 0.5 - cv.pos, (hi - lo) * 0.5, r);
}

// cam_margin_m: how far the camera the shapes are drawn from may be from cv's (the shader moves them by DCS's own camera
// of the frame, impacts.hlsl DcsContext): every shape is listed that much further out, so a moved one is never cut off at
// a tile's edge (the project lead 2026-12-18: "weird square occlusions ... in the exhaust behind the rocket", a frame or
// two on stutters)
inline void bin(const Prims& P, const CamView& cv, int tile, Binned& out, size_t max_per_tile = 4096, bool tight_tubes = true, const ParFor& par = {},
                bool tight_blobs = false, double cam_margin_m = 0.0)
{
	out.tubes.clear(); out.blobs.clear(); out.list.clear();
	out.culled = 0;
	out.nz = P.nz;
	out.layers = P.layers;
	out.layer_sharp = P.layer_sharp;
	out.tiles_x = (cv.W + tile - 1) / tile;
	out.tiles_y = (cv.H + tile - 1) / tile;
	const int nt = out.tiles_x * out.tiles_y;
	// every (tile, shape) pair goes into ONE list as it is found, and is sorted into the tiles' lists at the end by
	// counting (no list per tile: 2000 of them, each grown and walked separately, were most of this function's time).
	// Kept from frame to frame, so nothing is allocated once it has grown
	// The shapes go in chunks (on the workers when par is given); each chunk lists its own (tile, shape) pairs with its
	// own shape numbers, and the chunks are put together in order - tubes, then puffs - so every tile's list is the
	// same as one pass in turn would give
	std::vector<uint32_t>& cnt = out.scratch_cnt;
	std::vector<uint32_t>& cur = out.scratch_cur;
	constexpr size_t CH = 256;
	const size_t n_tc = (P.tubes.size() + CH - 1) / CH, n_bc = (P.blobs.size() + CH - 1) / CH;
	if (out.chunks.size() < n_tc + n_bc) out.chunks.resize(n_tc + n_bc);
	for (size_t c = 0; c < n_tc + n_bc; c++) { auto& k = out.chunks[c]; k.pairs.clear(); k.tubes.clear(); k.blobs.clear(); k.culled = 0; k.whole = 0; k.sw = k.swx = k.swxx = 0; }
	auto rel = [&](const V3& p) { return p - cv.pos; };
	auto box = [&](const V3& c, const V3& h, int& x0, int& y0, int& x1, int& y1) {
		double r[4];
		if (!screen_rect(cv, c, h, r)) { x0 = 0; y0 = 0; x1 = -1; y1 = -1; return; }
		x0 = std::max(0, int(r[0]) / tile); x1 = std::min(out.tiles_x - 1, int(r[2]) / tile);
		y0 = std::max(0, int(r[1]) / tile); y1 = std::min(out.tiles_y - 1, int(r[3]) / tile);
	};
	auto put = [&](std::vector<uint64_t>& pairs, uint32_t id, int x0, int y0, int x1, int y1) {
		for (int y = y0; y <= y1; y++)
			for (int x = x0; x <= x1; x++) {
				pairs.push_back((uint64_t(y * out.tiles_x + x) << 32) | id);
			}
	};
	const double fy = cv.H * 0.5 / cv.tan_v, fx = cv.W * 0.5 / cv.tan_h;
	auto finite3 = [](const V3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); };
	auto tube_chunk = [&](size_t c) {
	Binned::Chunk& K = out.chunks[c];
	std::vector<uint64_t>& pairs = K.pairs;
	const size_t e = std::min(P.tubes.size(), (c + 1) * CH);
	for (size_t ti = c * CH; ti < e; ti++) {
		const Tube& t = P.tubes[ti];
		// never hand the GPU a broken shape: one NaN pixel in DCS's HDR scene spreads to a black screen
		if (!finite3(t.a) || !finite3(t.b) || !finite3(t.no) || !std::isfinite(t.s) || !std::isfinite(t.rho) || !finite3(t.em) || !finite3(t.col) ||
		    t.s <= 0 || len(t.b - t.a) > 1e5 || len(t.a - cv.pos) > 1e6) { K.culled++; continue; }
		// invisible: peak optical depth across the tube and peak glow both below what a pixel can show
		const double peak = 1.7724538509 * t.s;
		if (t.rho * peak < 2e-3 && std::max({t.em.x, t.em.y, t.em.z}) * peak < 2e-3) { K.culled++; continue; }
		if (!std::isfinite(t.ja) || !std::isfinite(t.jb) || t.ja < 0 || t.jb < 0) { K.culled++; continue; }
		V3 ab[2] = {rel(t.a), rel(t.b)};
		{   // a joint's cross-fade reaches past the tube's end (tube_integral: to TUBE_JOINT_CUT joint widths)
			const V3 u = norm(ab[1] - ab[0]);
			ab[0] = ab[0] - u * (TUBE_JOINT_CUT * tube_end_w(t.ja, t.s)); ab[1] = ab[1] + u * (TUBE_JOINT_CUT * tube_end_w(t.jb, t.s));   // (a free end: its radius)
		}
		// how far out the tube is listed: 3 sigma, or less for a faint one - only as far as it still adds a 2000th
		// (optical depth or glow) to a pixel. Old trails are wide and faint: this is most of their footprint
		const double vis_peak = std::max({t.rho, t.em.x, t.em.y, t.em.z}) * peak;
		const double r3 = t.s * (tight_tubes ? std::clamp(std::sqrt(std::log(std::max(vis_peak / 5e-4, 1.0001))), 1.0, 3.0) : 3.0) + cam_margin_m;
		int x0, y0, x1, y1;
		// where the whole tube is well in front of the camera its place on the screen comes straight from its line there: a tile
		// is kept if it is within the tube's reach of it - its radius there (3 sigma; widened for the stretch of a shape off the
		// picture's middle), plus half a tile's diagonal. (Its box in WORLD axes, seen on screen, is for a long tube lying across
		// the picture mostly tiles the tube is nowhere near: measured in DCS, 4 of 5 of an old trail's tile entries - and its
		// eight corners were most of the work here)
		bool tight = false, in_box = true;
		double pa[2] = {0, 0}, pb[2] = {0, 0}, reach = 0;
		const double za = dot(ab[0], cv.fwd), zb = dot(ab[1], cv.fwd);
		if (tight_tubes && za > 2.0 * r3 + 1.0 && zb > 2.0 * r3 + 1.0) {
			double rad = 0, off = 0;   // off: how far off the picture's middle (tangent squared)
			auto proj = [&](const V3& p, double z, double o[2]) {
				const double iz = 1.0 / z, tx = dot(p, cv.right) * iz, ty = dot(p, cv.up) * iz;
				o[0] = cv.W * 0.5 + tx * fx; o[1] = cv.H * 0.5 - ty * fy;
				off = std::max(off, tx * tx + ty * ty);
				rad = std::max(rad, r3 / (z - r3) * std::max(fx, fy) * (1.0 + tx * tx + ty * ty));
			};
			proj(ab[0], za, pa); proj(ab[1], zb, pb);
			reach = rad + 0.7072 * tile + 2.0;
			tight = true;
			if (off < 2.0 * (cv.tan_h * cv.tan_h + cv.tan_v * cv.tan_v)) {   // (farther off to the side its reach is stretched out of all measure: its box then)
			in_box = false;
			const double m = rad + 2.0, mnx = std::min(pa[0], pb[0]) - m, mxx = std::max(pa[0], pb[0]) + m, mny = std::min(pa[1], pb[1]) - m, mxy = std::max(pa[1], pb[1]) + m;
			if (mxx < 0 || mxy < 0 || mnx >= cv.W || mny >= cv.H) continue;
			x0 = int(std::max(mnx, 0.0)) / tile; x1 = std::min(out.tiles_x - 1, int(std::min(mxx, cv.W - 1.0)) / tile);
			y0 = int(std::max(mny, 0.0)) / tile; y1 = std::min(out.tiles_y - 1, int(std::min(mxy, cv.H - 1.0)) / tile);
			}
		}
		if (in_box) {
			V3 lo(std::min(ab[0].x, ab[1].x) - r3, std::min(ab[0].y, ab[1].y) - r3, std::min(ab[0].z, ab[1].z) - r3);
			V3 hi(std::max(ab[0].x, ab[1].x) + r3, std::max(ab[0].y, ab[1].y) + r3, std::max(ab[0].z, ab[1].z) + r3);
			box((lo + hi) * 0.5, (hi - lo) * 0.5, x0, y0, x1, y1);
			if (x1 < x0) continue;
		}
		if (x0 == 0 && y0 == 0 && x1 == out.tiles_x - 1 && y1 == out.tiles_y - 1) K.whole++;
		GTube g{};
		const V3 ga = rel(t.a), gb = rel(t.b);   // the tube itself (the box above is wider by its joints)
		for (int k = 0; k < 3; k++) { g.a[k] = float(ga[k]); g.b[k] = float(gb[k]); g.col[k] = float(t.col[k]); g.em[k] = float(t.em[k]); }
		g.s = float(t.s); g.rho = float(t.rho);
		g.p0 = float(t.ja); g.p1 = float(t.jb);   // joint widths at a / b
		g.n[0] = float(t.no.x); g.n[1] = float(t.no.y); g.n[2] = float(t.no.z); g.n[3] = !(std::isfinite(t.nk) && t.nk > 0) ? 0.0f : t.lit < 0 ? float(t.nk)   // (tube_billow: 1000 x (1 + its sun share in %) + 200 + 20 x its level)
		         : float((t.air ? 600000.0 : t.fire ? 400000.0 : t.soot ? 200000.0 : 0.0) + 1000.0 * (1.0 + std::round(std::clamp(t.lit, 0.0, 1.0) * 100.0)) + 200.0 + 20.0 * std::clamp(std::isfinite(t.lvl) ? t.lvl : 0.0, -8.0, 30.0));
		if (tight) {
			const uint32_t id = uint32_t(K.tubes.size());
			const double ex = pb[0] - pa[0], ey = pb[1] - pa[1], e2 = std::max(ex * ex + ey * ey, 1e-9);
			bool any = false;
			for (int y = y0; y <= y1; y++)
				for (int x = x0; x <= x1; x++) {
					const double cx = (x + 0.5) * tile - pa[0], cy = (y + 0.5) * tile - pa[1];
					const double k = std::clamp((cx * ex + cy * ey) / e2, 0.0, 1.0), dx = cx - k * ex, dy = cy - k * ey;
					if (dx * dx + dy * dy > reach * reach) continue;
					pairs.push_back((uint64_t(y * out.tiles_x + x) << 32) | id);
					any = true;
				}
			if (!any) continue;
		} else
		put(pairs, uint32_t(K.tubes.size()), x0, y0, x1, y1);
		K.tubes.push_back(g);
		{ const double x = std::log(std::max(len((ga + gb) * 0.5), 0.1)); K.sw += vis_peak; K.swx += vis_peak * x; K.swxx += vis_peak * x * x; }
	}
	};
	{   // (test only: what goes up with a negative density or a negative colour)
		size_t nt = 0, nb = 0;
		for (auto& t : P.tubes) nt += t.rho < 0 || t.col.x < 0 || t.col.y < 0 || t.col.z < 0 || t.s <= 0;
		for (auto& b : P.blobs) nb += b.rho < 0 || b.col.x < 0 || b.col.y < 0 || b.col.z < 0;
		out.neg_tubes = nt; out.neg_blobs = nb;
	}
	auto blob_chunk = [&](size_t c) {
	Binned::Chunk& K = out.chunks[n_tc + c];
	std::vector<uint64_t>& pairs = K.pairs;
	const size_t e = std::min(P.blobs.size(), (c + 1) * CH);
	for (size_t bi = c * CH; bi < e; bi++) {
		const Blob& b = P.blobs[bi];
		bool bad = !finite3(b.c) || !std::isfinite(b.rho) || !finite3(b.em) || !finite3(b.col) || len(b.c - cv.pos) > 1e6;
		for (int i = 0; i < 3 && !bad; i++) for (int j = 0; j < 3; j++) bad |= !std::isfinite(b.M[i][j]);
		if (bad) { K.culled++; continue; }
		const double peak = 1.7724538509 / std::sqrt(std::max(sym3_min_eig(b.M), 1e-12));  // through the longest axis
		if (b.rho * peak < 2e-3 && std::max({b.em.x, b.em.y, b.em.z}) * peak < 2e-3) { K.culled++; continue; }
		V3 c = rel(b.c);
		// the ellipsoid's true 3-sigma box (8 corners), not a sphere around its longest axis: stretched slices are
		// long and thin and a sphere dragged them into many tiles they never touch
		V3 h = ellipsoid_half_extents(b.M);
		// (tight_blobs, as tight_tubes: only as far out as the puff still adds a 2000th - optical depth or glow - to a
		// pixel; an old puff is wide and faint, and a camera inside its full 3-sigma box drew it over the whole screen)
		if (tight_blobs) {
			const double vis_peak = std::max({b.rho, b.em.x, b.em.y, b.em.z}) * peak;
			h = h * (std::clamp(std::sqrt(std::log(std::max(vis_peak / 5e-4, 1.0001))), 1.0, 3.0) / 3.0);
		}
		h = h + V3(cam_margin_m, cam_margin_m, cam_margin_m);
		int x0, y0, x1, y1;
		box(c, h, x0, y0, x1, y1);
		if (x1 < x0) continue;
		if (x0 == 0 && y0 == 0 && x1 == out.tiles_x - 1 && y1 == out.tiles_y - 1) K.whole++;
		GBlob g{};
		for (int k = 0; k < 3; k++) { g.c[k] = float(c[k]); g.col[k] = float(b.col[k]); g.em[k] = float(b.em[k]); }
		g.rho = float(b.rho);
		g.p0 = float(b.seed); g.p1 = float(b.churn);   // billow erosion: seed (< 0 = smooth), churn
		if (P.nz.roll > 0 && b.seed >= 0) {
			// a rolling billow: its turn (blob_erosion: round the axis k from its seed, by churn x roll) worked out
			// here once per billow, as a unit quaternion's vector part (w >= 0) - not six sines and cosines per pixel
			const double ka = b.seed * 2.399, kb = b.seed * 0.618, h = 0.5 * b.churn * P.nz.roll;
			const double sg = std::cos(h) < 0 ? -1.0 : 1.0, sh = sg * std::sin(h);
			g.m1[2] = float(std::sin(ka) * std::cos(kb) * sh); g.m1[3] = float(std::sin(kb) * sh);
			g.p1 = float(std::cos(ka) * std::cos(kb) * sh);
		}
		g.m0[0] = float(b.M[0][0]); g.m0[1] = float(b.M[0][1]); g.m0[2] = float(b.M[0][2]); g.m0[3] = float(b.M[1][1]);
		g.m1[0] = float(b.M[1][2]); g.m1[1] = float(b.M[2][2]);
		put(pairs, uint32_t(K.blobs.size()) | 0x80000000u, x0, y0, x1, y1);
		K.blobs.push_back(g);
		{ const double vp = std::max({b.rho, b.em.x, b.em.y, b.em.z}) * peak, x = std::log(std::max(len(c), 0.1)); K.sw += vp; K.swx += vp * x; K.swxx += vp * x * x; }
	}
	};
	if (par) {
		par(n_tc, [&](size_t c) { tube_chunk(c); });
		par(n_bc, [&](size_t c) { blob_chunk(c); });
	} else {
		for (size_t c = 0; c < n_tc; c++) tube_chunk(c);
		for (size_t c = 0; c < n_bc; c++) blob_chunk(c);
	}
	// put the chunks together: each chunk's shape numbers are moved on by the shapes of the chunks before it
	{
		double sw = 0, swx = 0, swxx = 0;
		for (size_t c = 0; c < n_tc + n_bc; c++) { sw += out.chunks[c].sw; swx += out.chunks[c].swx; swxx += out.chunks[c].swxx; }
		out.dist_w = sw;
		out.dist_mean = sw > 0 ? swx / sw : 0.0;
		out.dist_sd = sw > 0 ? std::sqrt(std::max(swxx / sw - out.dist_mean * out.dist_mean, 0.0)) : 0.0;
	}
	out.whole_tubes = out.whole_blobs = 0;
	for (size_t c = 0; c < n_tc + n_bc; c++) (c < n_tc ? out.whole_tubes : out.whole_blobs) += out.chunks[c].whole;
	std::vector<uint32_t> base(n_tc + n_bc, 0);
	for (size_t c = 0; c < n_tc; c++) { base[c] = uint32_t(out.tubes.size()); out.tubes.insert(out.tubes.end(), out.chunks[c].tubes.begin(), out.chunks[c].tubes.end()); out.culled += out.chunks[c].culled; }
	for (size_t c = n_tc; c < n_tc + n_bc; c++) { base[c] = uint32_t(out.blobs.size()); out.blobs.insert(out.blobs.end(), out.chunks[c].blobs.begin(), out.chunks[c].blobs.end()); out.culled += out.chunks[c].culled; }
	out.range.assign(size_t(nt) * 2, 0);
	out.max_per_tile = 0; out.busy_tiles = 0;
	cnt.assign(size_t(nt), 0);
	out.blob_entries = out.tube_entries = 0;
	for (size_t c = 0; c < n_tc + n_bc; c++) {
		for (uint64_t pr : out.chunks[c].pairs) cnt[size_t(pr >> 32)]++;
		(c < n_tc ? out.tube_entries : out.blob_entries) += out.chunks[c].pairs.size();
	}
	cur.resize(size_t(nt));
	uint32_t total = 0;
	for (int i = 0; i < nt; i++) {
		const uint32_t n = uint32_t(std::min<size_t>(cnt[size_t(i)], max_per_tile));   // a tile keeps its first max_per_tile
		out.max_per_tile = std::max<size_t>(out.max_per_tile, n);
		out.busy_tiles += n > 0;
		out.range[size_t(i) * 2] = total;
		out.range[size_t(i) * 2 + 1] = n;
		cur[size_t(i)] = total;
		total += n;
	}
	out.list.resize(total);
	for (size_t c = 0; c < n_tc + n_bc; c++)   // in the order found: a tile's list is in the same order as before
		for (uint64_t pr : out.chunks[c].pairs) {
			const size_t ti = size_t(pr >> 32);
			if (cur[ti] - out.range[ti * 2] < out.range[ti * 2 + 1]) out.list[cur[ti]++] = uint32_t(pr) + base[c];   // (bit 31, a puff's, is kept)
		}
}

} // namespace mfx
