// Cloud occlusion along a trail (the project lead 2026-12-18: "there is a very real likelihood of a missile smoke trail
// going through a cloud layer and this needs to be visible"). A burst is small: one probe at its densest point tells how
// much cloud is in front of all of it. A trail can run from under a cloud deck up through it, so one reading for the
// whole trail showed it all in front of the cloud or all behind it. Instead a trail gets probes at points along it, and
// each piece of its smoke is dimmed by the cloud in front of its own stretch, interpolated between the probes either
// side of it.
//
// The probe points are pinned to the trail's own smoke samples (every stride-th by its number), not to fractions of its
// length: a reading is kept per point and eased over time, so a point that moved along the trail as it grew would carry
// one place's reading to another. The stride is a power of two chosen so the points are about spacing_px apart on the
// screen (at most max_n of them); doubling it keeps every other point, and it changes only once the spacing is well off
// (hysteresis), so the set does not flip back and forth while the view moves. One more point rides the missile's head,
// so smoke being laid into a cloud dims as it goes in.
#pragma once
#include "damage_trail.hpp"
#include "impacts_bin.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace mfx {

constexpr uint64_t TRAIL_HEAD_SEG = ~0ull;   // the head's probe (a sample's is its number + 1; 0 = a burst's own)

struct TrailAnchor { uint64_t seg; V3 p; };

// where on the screen a world point is (px); false behind the camera or nearer than 1 m
inline bool screen_of(const CamView& cv, const V3& p, double& sx, double& sy, double& z)
{
	const V3 d = p - cv.pos;
	z = dot(d, cv.fwd);
	if (z <= 1.0) return false;
	sx = cv.W * 0.5 + dot(d, cv.right) / z * (cv.W * 0.5 / cv.tan_h);
	sy = cv.H * 0.5 - dot(d, cv.up) / z * (cv.H * 0.5 / cv.tan_v);
	return true;
}

// the points along a trail to probe this frame, in the order the smoke was laid (the head last); updates T.probe_stride
inline std::vector<TrailAnchor> trail_probe_anchors(LiveTrail& T, double now, const DamageCfg& dc, const CamView& cv, double spacing_px, int max_n)
{
	std::vector<TrailAnchor> out;
	if (T.s.empty() || max_n <= 0) return out;
	const double from_t = T.handoff ? T.stock_end_t - T.stock_blend_s : -1e30;   // (the game's own trail is drawn before it)
	auto laid = [&](const TrailSample& q) { return q.t >= from_t && q.op > 0.01; };
	// how long the trail is on the screen, and over how many samples (measured on every COARSE-th sample: a missile lays
	// one every 0.05 s, and placing them all every frame for this alone would cost more than the rest of the probes)
	constexpr uint64_t COARSE = 8;
	double L = 0, px = 0, py = 0;
	bool have = false;
	size_t n_on = 0;
	for (const auto& q : T.s) {
		if (q.n % COARSE) continue;
		if (!laid(q)) { have = false; continue; }
		double sx, sy, z;
		if (!screen_of(cv, trail_pos(q, now, dc), sx, sy, z)) { have = false; continue; }
		n_on += COARSE;
		if (have) L += std::hypot(sx - px, sy - py);
		px = sx; py = sy; have = true;
	}
	if (n_on == 0) T.probe_stride = 0;
	else {
		const int want = int(std::clamp(std::floor(L / std::max(spacing_px, 1.0)), 1.0, double(max_n)));
		const double ideal = std::max(1.0, double(n_on) / want);   // samples between two points
		// the points must reach the trail's far end: at most max_n of them over ALL its smoke (the project lead 2026-12-18:
		// a trail hidden in a cloud showed again at burnout - the stride chosen while it was young was kept as it grew, the
		// cap cut the points off below the cloud, and once the point riding the missile was gone the smoke up in the cloud
		// took the reading of the last point, under it)
		uint64_t first_n = 0, last_n = 0; bool any = false;
		for (const auto& q : T.s) if (laid(q)) { if (!any) first_n = q.n; last_n = q.n; any = true; }
		const double reach = any ? double(last_n - first_n + 1) / max_n : 1.0;   // the stride below which they cannot
		const uint32_t cur = T.probe_stride;
		if (cur == 0 || ideal > cur * 1.7 || ideal < cur * 0.6 || cur < reach) {
			uint32_t s = 1;
			while ((s < ideal || s < reach) && s < (1u << 30)) s <<= 1;
			T.probe_stride = s;
		}
		const TrailSample* last = nullptr;
		for (const auto& q : T.s) {
			if (!laid(q)) continue;
			last = &q;
			if (q.n % T.probe_stride == 0 && int(out.size()) < max_n) out.push_back({q.n + 1, trail_pos(q, now, dc)});
		}
		// a finished trail: its last smoke too (no point rides the missile any more; this one stays put, its reading with it)
		if (T.ended && last && (out.empty() || out.back().seg != last->n + 1)) out.push_back({last->n + 1, trail_pos(*last, now, dc)});
	}
	if (!T.ended && T.head_t > -1e8 && now - T.head_t < 1.0 && T.op_now > 0.01 && T.head_t >= from_t) out.push_back({TRAIL_HEAD_SEG, T.head_p});
	return out;
}

// more points where the cloud's edge is (the project lead 2026-12-18): between two neighbouring points whose readings
// differ by more than jump, the samples on a finer grid (stride / sub; still pinned to sample numbers, so their readings
// stay put) are added - at most max_extra in all. T_of(seg): a point's reading, < 0 none yet
template <class TOf>
inline void trail_refine(const LiveTrail& T, double now, const DamageCfg& dc, std::vector<TrailAnchor>& A, const TOf& T_of,
                         double jump = 0.25, uint32_t sub = 4, int max_extra = 12)
{
	if (A.size() < 2 || T.probe_stride < 2 || T.s.empty()) return;
	const uint32_t fine = std::max<uint32_t>(1, T.probe_stride / std::max<uint32_t>(sub, 1));
	const uint64_t n0 = T.s.front().n;
	std::vector<TrailAnchor> out;
	int extra = 0;
	for (size_t i = 0; i < A.size(); i++) {
		out.push_back(A[i]);
		if (i + 1 >= A.size() || A[i].seg == TRAIL_HEAD_SEG || A[i + 1].seg == TRAIL_HEAD_SEG) continue;
		const double ta = T_of(A[i].seg), tb = T_of(A[i + 1].seg);
		if (ta < 0 || tb < 0 || std::fabs(ta - tb) <= jump) continue;
		const uint64_t a = A[i].seg - 1, b = A[i + 1].seg - 1;
		for (uint64_t n = a + fine; n < b && extra < max_extra; n += fine) {
			if (n < n0 || n - n0 >= T.s.size()) continue;
			const TrailSample& q = T.s[size_t(n - n0)];
			if (q.n != n || q.op <= 0.01) continue;
			out.push_back({n + 1, trail_pos(q, now, dc)});
			extra++;
		}
	}
	A.swap(out);
}

// how much a piece of smoke's density is scaled for a cloud of transmittance T in front of it: its opacity goes about as
// T (density by -ln(1 - T (1 - e^-k)) / k; its glow is scaled by T itself)
inline double cloud_rho_scale(double T)
{
	const double k = 2.0;
	T = std::clamp(T, 0.0, 1.0);
	return T <= 0 ? 0.0 : -std::log(1.0 - T * (1.0 - std::exp(-k))) / k;
}

// every piece of a trail's smoke dimmed by the cloud in front of its own stretch (the stretches set up once, and the
// density scale from a table: a long trail has thousands of pieces every frame)
inline void trail_dim(Prims& P, const std::vector<AnchorT>& A)
{
	if (A.empty()) return;
	bool any = false;
	for (auto& a : A) any |= a.T < 0.999;
	if (!any) return;
	static const auto lut = [] {
		std::array<float, 257> t{};
		for (int i = 0; i <= 256; i++) t[i] = float(cloud_rho_scale(i / 256.0));
		return t;
	}();
	struct Seg { V3 a, ab; double inv_l2, Ta, dT; };   // (Ta, dT: the cloud's depth -ln T, as trail_T_at)
	std::vector<Seg> S;
	auto od = [](double T) { return -std::log(std::clamp(T, 1e-3, 1.0)); };
	if (A.size() == 1) S.push_back({A[0].p, V3(), 0.0, od(A[0].T), 0.0});
	for (size_t j = 0; j + 1 < A.size(); j++) {
		const V3 ab = A[j + 1].p - A[j].p;
		const double l2 = dot(ab, ab);
		S.push_back({A[j].p, ab, l2 > 1e-9 ? 1.0 / l2 : 0.0, od(A[j].T), od(A[j + 1].T) - od(A[j].T)});
	}
	auto T_at = [&](const V3& p) {   // = trail_T_at
		double best = 1e300, T = S[0].Ta;
		for (const Seg& g : S) {
			const V3 ap = p - g.a;
			const double u = std::clamp(dot(ap, g.ab) * g.inv_l2, 0.0, 1.0);
			const V3 d = ap - g.ab * u;
			const double d2 = dot(d, d);
			if (d2 < best) { best = d2; T = g.Ta + g.dT * u; }
		}
		return T >= -std::log(1e-3) - 1e-9 ? 0.0 : std::clamp(std::exp(-T), 0.0, 1.0);
	};
	auto rho_k = [&](double T) {
		const double x = T * 256.0;
		const int i = std::min(int(x), 255);
		return double(lut[i]) + (double(lut[i + 1]) - double(lut[i])) * (x - i);
	};
	for (auto& t : P.tubes) {
		const double T = T_at((t.a + t.b) * 0.5);
		if (T < 0.999) { t.rho *= rho_k(T); t.em = t.em * T; }
	}
	for (auto& b : P.blobs) {
		const double T = T_at(b.c);
		if (T < 0.999) { b.rho *= rho_k(T); b.em = b.em * T; }
	}
}


// a burst's light scattered by the cloud round it, at night (the project lead 2026-12-18: "blur this out so it looks like an
// explosion in the cloud, as in the water vapour flashing and diffusing the explosion, kind of like lightning in a
// cloud"). Cloud occlusion dims a burst's glow by T, the cloud's transmittance in front of it (the direct light). The
// rest, 1 - T, is not lost: the droplets scatter it many times and it leaves the cloud over a wide area round the burst
// (impacts.hlsl ps_cloud_glow lights the cloud's own shape with it). The patch is wider the deeper the burst sits (light
// spreads about as far as it travels through the cloud: mean free path x optical depth -ln T, never less than a cloud
// cell's min_spread_m) and holds the light taken from the direct view. Its profile, 1 / (1 + d^2 / S^2)^1.5, has a long
// tail and no edge; over the plane it sums to 2 pi S^2 x its centre, so centre x 2 pi S^2 = strength x (1 - T) x the
// burst's whole glow. Units as the shader's: a primitive's em is glow per metre along the ray,
// so its whole light is em x its volume (Gaussian: pi^1.5 / sqrt(det M) for a blob, pi s^2 L for a tube), and the
// patch's centre is glow integrated along the ray, the quantity ps_main draws.
struct GlowCfg { double strength = 0.6, mfp_m = 60.0, min_spread_m = 150.0, max_spread_m = 1500.0, min_T = 0.01; };
struct GlowSpot { V3 c; V3 I; double S = 0; };   // centre (world), glow at the patch's centre (integrated em), spread (m, Gaussian sigma)

inline double blob_volume(const double M[3][3])
{
	const double det = M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
	                   M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
	return det > 1e-30 ? 5.568327996831708 / std::sqrt(det) : 0.0;   // pi^1.5 / sqrt(det M)
}

// a burst's whole light (sum of em x volume, per channel), where it comes from (weighted by brightness) and how far it
// spreads round that centre (m^2); false: nothing glows
struct GlowSource { V3 c, L; double r2 = 0; };
inline bool glow_source(const Prims& P, GlowSource& out)
{
	V3 L(0, 0, 0), cw(0, 0, 0);
	double W = 0;
	struct Src { V3 c; double w, r2; };
	std::vector<Src> src;
	auto add = [&](const V3& c, const V3& em, double vol, double r2) {
		const double e = std::max({em.x, em.y, em.z});
		if (!(e > 0) || !(vol > 0)) return;
		L = L + em * vol;
		const double w = e * vol;
		cw = cw + c * w; W += w;
		src.push_back({c, w, r2});
	};
	for (const auto& b : P.blobs) {
		const double v = blob_volume(b.M);
		add(b.c, b.em, v, std::cbrt(v * v) / 3.14159265358979);   // (a sphere of that volume: sigma^2 = (v / pi^1.5)^(2/3))
	}
	for (const auto& t : P.tubes) {
		const double l = len(t.b - t.a);
		add((t.a + t.b) * 0.5, t.em, 3.14159265358979 * t.s * t.s * std::max(l, 1e-3), t.s * t.s + l * l / 12.0);
	}
	if (W <= 0) return false;
	out.c = cw * (1.0 / W);
	out.L = L;
	double r2 = 0;
	for (const auto& s : src) { const V3 d = s.c - out.c; r2 += s.w * (dot(d, d) + s.r2); }
	out.r2 = r2 / W;
	return true;
}

// the patch for one burst (its light before the cloud dims it) behind cloud of transmittance T; false: nothing to draw
inline bool cloud_glow_spot(const GlowSource& G, double T, const GlowCfg& g, GlowSpot& out)
{
	T = std::clamp(T, 0.0, 1.0);
	const double scat = 1.0 - T;
	if (scat < 1e-3) return false;
	const double tau = -std::log(std::max(T, g.min_T));
	const double sc = g.mfp_m * tau;
	const double S = std::clamp(std::sqrt(G.r2 + sc * sc), g.min_spread_m, std::max(g.max_spread_m, g.min_spread_m));
	out.c = G.c;
	out.S = S;
	out.I = G.L * (g.strength * scat / (2.0 * 3.14159265358979 * S * S));
	return std::max({out.I.x, out.I.y, out.I.z}) > 1e-5;
}
inline bool cloud_glow_spot(const Prims& P, double T, const GlowCfg& g, GlowSpot& out)
{
	GlowSource G;
	return glow_source(P, G) && cloud_glow_spot(G, T, g, out);
}

// below the cloud (the project lead 2026-12-18: "below cloud, we should cast our fireball onto the dcs clouds"): the
// burst lights the cloud's base above it as a lamp lights a ceiling. Where a pixel's ray meets the base, at r from the
// burst and the light arriving at cos_i to the base, the base shows albedo / pi x the burst's light x cos_i / r^2
// (Lambert; a Gaussian puff's light is its em x volume in every direction). This is the burst's part of that, worked
// out per pixel by ps_cloud_glow from the burst's position under the base.
inline double cast_on_base(const V3& burst, double base_y, const V3& at)
{
	const V3 v = at - burst;
	const double r2 = dot(v, v), h = base_y - burst.y;
	if (h <= 0 || r2 < 1e-6) return 0.0;
	return (h / std::sqrt(r2)) / std::max(r2, 1.0);
}

}  // namespace mfx
