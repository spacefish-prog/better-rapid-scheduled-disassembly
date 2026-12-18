// missile_fx add-on: pure math, no Windows/D3D dependency (unit-tested natively: addon/tests/test_math.cpp).
// Recognises DCS's projection and view matrices in its constant buffers (docs/CAMERA.md).
#pragma once
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <cstring>

namespace mfx {

struct Cam {            // the hook's camera (UDP packets), DCS world: x north, y up, z east
	double pos[3];
	double fwd[3], up[3], right[3];
	double t;
	uint32_t updates;
	double ground;      // terrain height under the camera (optional 15th field; newer hooks), for test bursts
	bool has_ground;
};

// one camera packet from mfx_logic.lua (UDP to 127.0.0.1:CAM_PORT, every simulation frame):
//   "MFXC1 seq model_t px py pz fx fy fz ux uy uz rx ry rz [ground]"   (fwd/up/right = LoGetCameraPosition x/y/z axes;
//   ground = terrain height under the camera, newer hooks only)
constexpr int CAM_PORT = 42071;
inline bool parse_cam_packet(const char* s, Cam& c, unsigned long long& seq)
{
	double v[13], gnd = 0;
	const int n = std::sscanf(s, "MFXC1 %llu %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", &seq, &v[0], &v[1], &v[2], &v[3], &v[4],
	                          &v[5], &v[6], &v[7], &v[8], &v[9], &v[10], &v[11], &v[12], &gnd);
	if (n != 14 && n != 15) return false;
	for (double x : v) if (!std::isfinite(x)) return false;
	c.has_ground = n == 15 && std::isfinite(gnd);
	c.ground = c.has_ground ? gnd : 0;
	c.t = v[0];
	for (int i = 0; i < 3; i++) { c.pos[i] = v[1 + i]; c.fwd[i] = v[4 + i]; c.up[i] = v[7 + i]; c.right[i] = v[10 + i]; }
	return true;
}

// "MFXG1 lat lon year month day seconds_of_day utc_offset_h" (mfx_logic.lua send_geo, ~every 2 s): where and when the
// mission is, for the real sun (lead 2026-11-28: at night our smoke was lit like noon)
// cloud_base_m / cloud_thick_m: the mission's cloud layer (m above sea level; base < 0 = none or not sent - an older hook)
struct Geo { double lat = 0, lon = 0, secs = 0, utc = 0; int year = 0, month = 0, day = 0; double cloud_base_m = -1, cloud_thick_m = 0; };
inline bool parse_geo_packet(const char* s, Geo& g)
{
	double cb = -1, ct = 0;
	const int n = std::sscanf(s, "MFXG1 %lf %lf %d %d %d %lf %lf %lf %lf", &g.lat, &g.lon, &g.year, &g.month, &g.day, &g.secs, &g.utc, &cb, &ct);
	if (n != 7 && n != 9) return false;
	if (!(std::isfinite(g.lat) && std::isfinite(g.lon) && std::isfinite(g.secs) && std::isfinite(g.utc))) return false;
	g.cloud_base_m = n == 9 && std::isfinite(cb) && std::isfinite(ct) && cb >= 0 && ct > 0 ? cb : -1;
	g.cloud_thick_m = g.cloud_base_m >= 0 ? ct : 0;
	return std::fabs(g.lat) <= 90 && std::fabs(g.lon) <= 180 && g.year > 1900 && g.year < 2200 && g.month >= 1 && g.month <= 12 &&
	       g.day >= 1 && g.day <= 31 && g.secs >= 0 && std::fabs(g.utc) <= 14;
}
// the sun's elevation and azimuth (degrees; azimuth from true north, clockwise) - the usual low-precision solar formulas,
// good to a fraction of a degree, which is plenty for lighting smoke
inline void sun_position(const Geo& g, double& el_deg, double& az_deg)
{
	const double R = 0.017453292519943295;
	int Y = g.year, M = g.month;
	if (M <= 2) { Y -= 1; M += 12; }
	const int A = Y / 100, B = 2 - A + A / 4;
	const double jd0 = std::floor(365.25 * (Y + 4716)) + std::floor(30.6001 * (M + 1)) + g.day + B - 1524.5;   // 0h UTC
	const double jd = jd0 + (g.secs - g.utc * 3600.0) / 86400.0;
	const double n = jd - 2451545.0;
	const double L = std::fmod(280.460 + 0.9856474 * n, 360.0), gm = std::fmod(357.528 + 0.9856003 * n, 360.0) * R;
	const double lam = (L + 1.915 * std::sin(gm) + 0.020 * std::sin(2 * gm)) * R;
	const double eps = (23.439 - 0.0000004 * n) * R;
	const double ra = std::atan2(std::cos(eps) * std::sin(lam), std::cos(lam));
	const double dec = std::asin(std::sin(eps) * std::sin(lam));
	const double gmst_h = std::fmod(18.697374558 + 24.06570982441908 * n, 24.0);
	const double ha = (gmst_h * 15.0 + g.lon) * R - ra;
	const double lat = g.lat * R;
	const double sel = std::sin(lat) * std::sin(dec) + std::cos(lat) * std::cos(dec) * std::cos(ha);
	el_deg = std::asin(std::clamp(sel, -1.0, 1.0)) / R;
	az_deg = std::atan2(-std::sin(ha), std::tan(dec) * std::cos(lat) - std::sin(lat) * std::cos(ha)) / R;
	if (az_deg < 0) az_deg += 360.0;
}

struct ProjInfo {
	float tan_half_v = 0, near_m = 0, aspect = 0;
	float off[4] = {0, 0, 0, 0};    // m2, m6, m8, m9: off-centre / jitter terms (as stored)
	int lay = -1;                    // 1: m14 = +-1 and near in m11; 0: m11 = +-1 and near in m14
};

// Perspective projection with reversed Z and an infinite far plane (DCS). aspect_ref <= 0 skips the aspect check.
inline bool test_proj(const float* m, float aspect_ref, ProjInfo& out)
{
	const float m0 = m[0], m5 = m[5];
	if (!(m0 > 0.05f && m5 > 0.05f && m5 < 30.0f)) return false;
	if (aspect_ref > 0 && std::fabs(m5 / m0 - aspect_ref) > 0.03f * aspect_ref) return false;
	const int zero[] = {1, 3, 4, 7, 12, 13, 15};
	for (int i : zero) if (!(std::fabs(m[i]) < 1e-4f)) return false;
	const int small[] = {2, 6, 8, 9};
	for (int i : small) if (!(std::fabs(m[i]) <= 0.05f)) return false;
	if (!(std::fabs(m[10]) < 0.02f)) return false;
	const float a11 = std::fabs(m[11]), a14 = std::fabs(m[14]);
	float near_m; int lay;
	if (std::fabs(a14 - 1.0f) < 0.001f) { near_m = a11; lay = 1; }
	else if (std::fabs(a11 - 1.0f) < 0.001f) { near_m = a14; lay = 0; }
	else return false;
	if (!(near_m > 0.001f && near_m < 5.0f)) return false;
	out.tan_half_v = 1.0f / m5;
	out.near_m = near_m;
	out.aspect = m5 / m0;
	out.off[0] = m[2]; out.off[1] = m[6]; out.off[2] = m[8]; out.off[3] = m[9];
	out.lay = lay;
	return true;
}

// 48 signed axis permutations, index = 8 * p + signs (bit k flips output component k).
inline void perm_apply(int perm, const float in[3], float out[3])
{
	static const int base[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
	const int p = perm / 8, s = perm % 8;
	for (int k = 0; k < 3; k++) out[k] = in[base[p][k]] * ((s >> k) & 1 ? -1.0f : 1.0f);
}

struct ViewInfo {
	int lay = -1, perm = -1;
	float min_dot = 0;
};

// Rotation-only view (camera-relative rendering): rows (lay 1) or columns (lay 0) are the camera's
// forward, up, right in DCS world axes after a signed permutation; translation ~ 0.
inline bool test_view(const float* m, const Cam& cam, ViewInfo& out, float min_dot = 0.995f)
{
	for (int lay = 1; lay >= 0; lay--) {
		float v[4][3];
		for (int r = 0; r < 4; r++)
			for (int c = 0; c < 3; c++) v[r][c] = lay ? m[4 * r + c] : m[4 * c + r];
		bool ok = true;
		for (int r = 0; r < 3 && ok; r++) {
			const float l = std::sqrt(v[r][0] * v[r][0] + v[r][1] * v[r][1] + v[r][2] * v[r][2]);
			ok = std::fabs(l - 1.0f) <= 0.02f;
		}
		if (!ok) continue;
		auto dot = [](const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
		if (std::fabs(dot(v[0], v[1])) > 0.02f || std::fabs(dot(v[0], v[2])) > 0.02f || std::fabs(dot(v[1], v[2])) > 0.02f) continue;
		if (std::sqrt(dot(v[3], v[3])) > 0.001f) continue;
		const double* ref[3] = {cam.fwd, cam.up, cam.right};
		for (int perm = 0; perm < 48; perm++) {
			float worst = 2.0f;
			for (int r = 0; r < 3; r++) {
				float w[3];
				perm_apply(perm, v[r], w);
				const float d = float(w[0] * ref[r][0] + w[1] * ref[r][1] + w[2] * ref[r][2]);
				if (d < worst) worst = d;
			}
			if (worst >= min_dot) { out.lay = lay; out.perm = perm; out.min_dot = worst; return true; }
		}
	}
	return false;
}

// Look for the camera world position as float3 at any 4-byte offset (tolerance in metres). Returns error or -1.
inline double match_pos_f3(const unsigned char* p, const Cam& cam, double tol)
{
	float f[3];
	std::memcpy(f, p, 12);
	const double d0 = f[0] - cam.pos[0], d1 = f[1] - cam.pos[1], d2 = f[2] - cam.pos[2];
	const double e = std::sqrt(d0 * d0 + d1 * d1 + d2 * d2);
	return e <= tol ? e : -1.0;
}

inline double match_pos_d3(const unsigned char* p, const Cam& cam, double tol)
{
	double f[3];
	std::memcpy(f, p, 24);
	const double d0 = f[0] - cam.pos[0], d1 = f[1] - cam.pos[1], d2 = f[2] - cam.pos[2];
	const double e = std::sqrt(d0 * d0 + d1 * d1 + d2 * d2);
	return e <= tol ? e : -1.0;
}

// Whether a depth buffer of w x h can be the scene's for a w_out x h_out picture: the same size, or (an upscaler -
// DLSS, FSR, XeSS - renders the 3-D scene smaller and scales it up at the end) smaller with the same shape, down to a
// third of the size (the strongest upscaling modes).
inline bool scene_size_ok(uint32_t w, uint32_t h, uint32_t w_out, uint32_t h_out)
{
	if (!w || !h || !w_out || !h_out || w > w_out || h > h_out || 3 * w < w_out || 3 * h < h_out) return false;
	const double a = double(w) / h, b = double(w_out) / h_out;
	return std::fabs(a - b) <= 0.01 * b;
}

// The HDR scene's depth buffer: among the depths DCS's HDR scene drew with last frame (at least min_hdr draws each, of
// the right size), the one with the most draws over the WHOLE frame. Counting only the HDR draws is a near-tie under
// some cloud presets (lead 2026-11-28: the real scene depth 4-5 HDR draws, another depth 6), so
// the pick flipped as the camera moved and impacts were depth-tested against the wrong buffer; over the whole frame
// they are far apart (hundreds of draws against ~20). Returns 0 when no depth qualifies; *frame_n = its frame draws.
template <class Map, class SizeOk>
inline uint64_t pick_hdr_depth(const Map& hdr_draws, const Map& frame_draws, SizeOk size_ok, uint32_t min_hdr,
                               uint32_t* frame_n)
{
	uint64_t best = 0;
	uint32_t best_frame = 0, best_hdr = 0;
	for (const auto& kv : hdr_draws) {
		const uint64_t res = kv.first;
		const uint32_t hdr = kv.second;
		if (hdr < min_hdr || !size_ok(res)) continue;
		const auto it = frame_draws.find(res);
		const uint32_t frame = it != frame_draws.end() ? std::max<uint32_t>(it->second, hdr) : hdr;
		// most whole-frame draws; ties by HDR draws, then by handle (the map's order is not stable)
		if (best == 0 || frame > best_frame || (frame == best_frame && (hdr > best_hdr || (hdr == best_hdr && res < best)))) {
			best = res; best_frame = frame; best_hdr = hdr;
		}
	}
	if (frame_n) *frame_n = best_frame;
	return best;
}

// Cloud occlusion: ease a burst's measured cloud transmittance towards a new reading over TIME, not per reading.
// A per-reading ease (0.35) is almost no smoothing at 100+ fps (~3 frames), so the frame-to-frame noise of the reading
// reached the screen as whole-burst flicker (lead 2026-12-02). dt = seconds since the last reading, tau_s = time
// constant; tau_s <= 0 takes the new value at once.
inline double ease_over_time(double cur, double target, double dt, double tau_s)
{
	if (!(tau_s > 0) || !(dt > 0)) return tau_s > 0 ? cur : target;
	return cur + (target - cur) * (1.0 - std::exp(-dt / tau_s));
}

} // namespace mfx
