// missile_fx: aircraft wakes that move our smoke - the wing-tip vortex pair every lifting wing (and a rotor in forward
// flight) trails behind it, and a rotor's downwash. Pure math, no Windows/D3D: tested natively (addon/tests/test_wake.cpp).
//
// The project lead 2026-12-17: "allow smoke from missiles and from damage that we draw to be affected by rotor wash and
// wing vortices". What it does:
//   * the hook sends every aircraft near the camera once per simulation frame ("MFXA1 ...", parse_air_packet)
//   * each aircraft lays a wake element every lay_s seconds: where it was, which way it flew, which way its lift
//     pointed (from its acceleration: a 6 g turn makes 6 times the circulation), its span, weight and speed
//   * every frame, each piece of our smoke (a smoke tube's two ends, a puff's centre) is moved by the wake elements
//     near it, by how far the air there has moved since the element was laid. The smoke's own motion (wind drift,
//     rise, spread) is unchanged: the wake's displacement is added on top, so it is the same every frame for the
//     same moment (nothing accumulates, nothing drifts off with the frame rate).
//
// Vortex pair: two counter-rotating vortices (Lamb-Oseen cores) b0 = pi/4 x span apart, circulation
// Gamma0 = n W / (rho V b0). The pair sinks at w0 = Gamma0 / (2 pi b0), carrying the air between them down with it
// (its "oval"); air near each core winds round it. Because the whole flow scales with Gamma, a smoke particle's path,
// in units of b0, depends only on how far the pair has sunk (also in b0): one table of tracer paths (PairMap, computed
// once) serves every aircraft. The circulation holds for onset x tau0 (tau0 = b0 / w0), then decays over decay x tau0;
// near the ground the pair stops sinking about b0/2 above it.
//
// Rotor downwash: momentum theory - the far wake moves at 2 v_i, v_i = W / (2 rho A sqrt(V^2 + v_i^2)). Each element
// is a slug of air pushed down from the disk; it slows (slug_tau_s) and stops at the ground, where it spreads out
// along it. Smoke under the disk is pushed down by each slug that passes it - continuous hover = continuous push -
// but never deeper than the slugs reach, and on the ground it is pushed outwards. In forward flight the rotor's wake
// rolls up into a vortex pair like a wing's (blended in between rotor_pair_ms).
#pragma once
#include "impacts_sim.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <unordered_map>
#include <vector>

namespace mfx {

// ---------------------------------------------------------------- the hook's aircraft packet
// "MFXA1 seq model_t id kind x y z vx vy vz fx fy fz agl damage span length mass wind_x wind_z type"
//   kind 1 = aeroplane, 2 = helicopter; f = the nose's direction (from heading and pitch); agl = height above the
//   ground (m); damage 0..1 (1 - life / life0, 1 = a burning wreck; -1 = unknown); span / length (m) and mass (kg) from
//   the unit's description, <= 0 = unknown (the config's defaults); wind = the mission wind at the aircraft (m/s)
struct AirIn {
	uint64_t id = 0;
	int kind = 1;
	double t = 0;
	V3 p, v, f, wind;
	double agl = 1e9, damage = 0, span = -1, length = -1, mass = -1;
	std::string type;
};
inline bool parse_air_packet(const char* s, AirIn& a, unsigned long long& seq)
{
	unsigned long long id = 0;
	double v[19];
	char type[64] = {0};
	const int n = std::sscanf(s, "MFXA1 %llu %lf %llu %d %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %63s", &seq, &v[0], &id, &a.kind,
	                          &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8], &v[9], &v[10], &v[11], &v[12], &v[13], &v[14], &v[15], &v[16], type);
	if (n != 21) return false;
	for (int i = 0; i <= 16; i++) if (!std::isfinite(v[i])) return false;
	if (a.kind != 1 && a.kind != 2) return false;
	a.id = id; a.t = v[0];
	a.p = V3(v[1], v[2], v[3]); a.v = V3(v[4], v[5], v[6]); a.f = V3(v[7], v[8], v[9]);
	a.agl = v[10]; a.damage = v[11]; a.span = v[12]; a.length = v[13]; a.mass = v[14];
	a.wind = V3(std::fabs(v[15]) < 200 ? v[15] : 0, 0, std::fabs(v[16]) < 200 ? v[16] : 0);
	a.type = type;
	// sanity: anything absurd is refused rather than drawn (a wake 1e6 m wide moves every piece of smoke in the sky)
	if (len(a.v) > 2000 || std::fabs(a.p.x) > 1e7 || std::fabs(a.p.y) > 1e5 || std::fabs(a.p.z) > 1e7) return false;
	if (a.span > 200 || a.length > 200 || a.mass > 1e6) return false;
	return true;
}

// ---------------------------------------------------------------- the vortex pair's tracer map
// In units of the pair's spacing b0 and with the pair sinking at speed 1: vortices at y = +-0.5, z = 0 (y to the right
// of the flight path, z along the lift), the right one turning so the air between them goes down. A particle starting
// at (y0, z0) relative to where the pair was laid has moved by (dy, dz) once the pair has sunk s spans. Far from the
// pair (dy, dz) -> 0; the table fades to 0 at its edge.
struct PairMap {
	// wide: a passing pair leaves air several spans to the side drifted by a few tenths of a span (an edge closer in
	// would squeeze the smoke there into a band); the last FADE spans ease it to nothing
	static constexpr double Y1 = 6.0, Z0 = -9.0, Z1 = 6.0, S1 = 8.0, FADE = 1.5;
	static constexpr int NY = 97, NZ = 121, NS = 65;   // 0.125 b0 across and along the lift, 0.125 b0 of sinking
	static constexpr double CORE = 0.08;               // Lamb-Oseen core radius / b0 (aircraft: ~0.05-0.1)
	std::vector<float> d;                              // [((iy * NZ + iz) * NS + is) * 2 + (0: dy, 1: dz)]
	bool ready() const { return d.size() == size_t(NY) * NZ * NS * 2; }
	static double dy_step() { return 2.0 * Y1 / (NY - 1); }
	static double dz_step() { return (Z1 - Z0) / (NZ - 1); }
	static double ds_step() { return S1 / (NS - 1); }
	// the pair's velocity field in its own (sinking) frame
	static void vel(double y, double z, double& vy, double& vz)
	{
		vy = 0; vz = 1.0;   // the frame sinks at 1: the still air far away rises through it
		for (int i = -1; i <= 1; i += 2) {
			const double qy = y - 0.5 * i, qz = z, r2 = qy * qy + qz * qz;
			// Gamma = 2 pi (so the pair sinks at 1); the right vortex (i = +1) turns anticlockwise seen from behind
			const double k = (r2 > 1e-12 ? (1.0 - std::exp(-r2 / (CORE * CORE))) / r2 : 1.0 / (CORE * CORE)) * i;
			vy += -qz * k; vz += qy * k;
		}
	}
	void build()
	{
		std::vector<float> out(size_t(NY) * NZ * NS * 2, 0.0f);
		const double ds = ds_step();
		// mirror symmetry: (dy, dz)(-y0) = (-dy, dz)(y0); the middle column is its own mirror
		for (int iy = NY / 2; iy < NY; iy++) {
			const double y0 = -Y1 + iy * dy_step();
			for (int iz = 0; iz < NZ; iz++) {
				const double z0 = Z0 + iz * dz_step();
				double y = y0, z = z0, s = 0;
				for (int is = 0; is < NS; is++) {
					const double s_to = is * ds;
					while (s < s_to - 1e-12) {
						// step: about 0.08 rad round the nearer core, at most 0.02 b0 of sinking
						const double r2 = std::min((y - 0.5) * (y - 0.5) + z * z, (y + 0.5) * (y + 0.5) + z * z);
						const double h = std::min({0.02, 0.08 * std::max(r2, CORE * CORE), s_to - s});
						double k1y, k1z, k2y, k2z, k3y, k3z, k4y, k4z;
						vel(y, z, k1y, k1z);
						vel(y + 0.5 * h * k1y, z + 0.5 * h * k1z, k2y, k2z);
						vel(y + 0.5 * h * k2y, z + 0.5 * h * k2z, k3y, k3z);
						vel(y + h * k3y, z + h * k3z, k4y, k4z);
						y += h / 6.0 * (k1y + 2 * k2y + 2 * k3y + k4y);
						z += h / 6.0 * (k1z + 2 * k2z + 2 * k3z + k4z);
						s += h;
					}
					// in the still air's frame: the particle's place minus where it started, and the frame's own sinking
					const float dy = float(y - y0), dz = float(z - z0 - s_to);
					const size_t a = ((size_t(iy) * NZ + iz) * NS + is) * 2, b = ((size_t(NY - 1 - iy) * NZ + iz) * NS + is) * 2;
					out[a] = dy; out[a + 1] = dz;
					out[b] = -dy; out[b + 1] = dz;
				}
			}
		}
		d.swap(out);
	}
	// trilinear; outside the table (and fading over its last FADE spans): no displacement
	bool lookup(double y0, double z0, double s, double& dy, double& dz) const
	{
		dy = dz = 0;
		if (!ready() || !(s > 0)) return false;
		if (!(std::fabs(y0) < Y1) || !(z0 > Z0) || !(z0 < Z1)) return false;
		const double edge = std::min({Y1 - std::fabs(y0), z0 - Z0, Z1 - z0}) / FADE;
		const double fy = (y0 + Y1) / dy_step(), fz = (z0 - Z0) / dz_step(), fs = std::min(s, S1) / ds_step();
		const int iy = std::min(int(fy), NY - 2), iz = std::min(int(fz), NZ - 2), is = std::min(int(fs), NS - 2);
		const double a = fy - iy, b = fz - iz, c = fs - is;
		double r[2] = {0, 0};
		for (int k = 0; k < 2; k++)
			for (int dyi = 0; dyi < 2; dyi++)
				for (int dzi = 0; dzi < 2; dzi++)
					for (int dsi = 0; dsi < 2; dsi++) {
						const double w = (dyi ? a : 1 - a) * (dzi ? b : 1 - b) * (dsi ? c : 1 - c);
						r[k] += w * d[((size_t(iy + dyi) * NZ + (iz + dzi)) * NS + (is + dsi)) * 2 + k];
					}
		const double fe = std::clamp(edge, 0.0, 1.0), fade = fe * fe * (3.0 - 2.0 * fe);
		dy = r[0] * fade; dz = r[1] * fade;
		return true;
	}
};

// ---------------------------------------------------------------- wake elements
struct WakeEl {
	double t0 = 0;
	V3 c, f, s, u, wind;          // where; flight direction, right, lift direction (unit); the wind it drifts with
	double sp_prev = 1, sp_next = 1;   // metres to the neighbouring elements along the path (the hat's two halves)
	double agl = 1e9;             // height above the ground where it was laid
	// vortex pair (pair_w > 0)
	double pair_w = 0, b0 = 0, gam0 = 0, tau0 = 1;
	// rotor downwash (down_w > 0)
	double down_w = 0, R = 0, vw = 0, slug = 0;
	V3 lo, hi;                    // the box it can ever reach (before wind drift)
};
inline double air_density(double alt_m) { return 1.225 * std::pow(std::clamp(1.0 - 2.25577e-5 * alt_m, 0.2, 1.2), 4.2559); }
inline double smooth01(double a, double b, double x) { if (b <= a) return x >= b ? 1.0 : 0.0; double k = std::clamp((x - a) / (b - a), 0.0, 1.0); return k * k * (3.0 - 2.0 * k); }

// the time the pair has had at full strength by age dt (its decay folded in), in seconds
inline double pair_eff_t(const WakeEl& e, double dt, double onset, double decay)
{
	const double T1 = onset * e.tau0, td = std::max(decay * e.tau0, 1e-3);
	return std::min(dt, T1) + (dt > T1 ? td * (1.0 - std::exp(-(dt - T1) / td)) : 0.0);
}

struct WakeCfg {
	// the project lead 2026-12-17: "the wake only affects the wreck smoke and fire" - a missile's burst is left alone
	// (born at its target, it was being curled up by that aircraft's own vortices); false = all our smoke
	bool wrecks_only = true;
	bool on = true;
	double life_s = 90, lay_s = 0.1, max_seg_m = 30, strength = 1, rotor_strength = 1;
	double onset = 3.0, decay = 2.0, slug_tau_s = 3.0, outwash = 1.0, accel_smooth_s = 0.3, max_disp_m = 250;
	double pair_lo = 10, pair_hi = 30;          // helicopter: forward speed (m/s) over which the downwash rolls up into a pair
	double plane_span = 12, plane_mass = 15000, helo_radius = 7.5, helo_mass = 9000, min_plane_ms = 30;
	const Json* rotor = nullptr;                // rotor_radius_m: per helicopter type
	explicit WakeCfg(const Json& cfg)
	{
		const Json& w = cfg["wake"];
		if (w.type != Json::Obj) { on = false; return; }
		on = w["enabled"].type == Json::Null ? true : w["enabled"].b;
		wrecks_only = w["wrecks_only"].type == Json::Null ? true : w["wrecks_only"].b;
		life_s = std::clamp(w["life_s"].d(life_s), 1.0, 600.0);
		lay_s = std::clamp(w["lay_s"].d(lay_s), 0.02, 2.0);
		max_seg_m = std::clamp(w["max_seg_m"].d(max_seg_m), 2.0, 500.0);
		strength = std::clamp(w["strength"].d(strength), 0.0, 10.0);
		rotor_strength = std::clamp(w["rotor_strength"].d(rotor_strength), 0.0, 10.0);
		onset = std::clamp(w["onset_t0"].d(onset), 0.0, 50.0);
		decay = std::clamp(w["decay_t0"].d(decay), 0.05, 50.0);
		slug_tau_s = std::clamp(w["slug_tau_s"].d(slug_tau_s), 0.1, 60.0);
		outwash = std::clamp(w["outwash"].d(outwash), 0.0, 5.0);
		accel_smooth_s = std::clamp(w["accel_smooth_s"].d(accel_smooth_s), 0.0, 5.0);
		max_disp_m = std::clamp(w["max_disp_m"].d(max_disp_m), 0.0, 5000.0);
		pair_lo = w["rotor_pair_ms"].lo(pair_lo); pair_hi = w["rotor_pair_ms"].hi(pair_hi);
		const Json& df = w["defaults"];
		plane_span = std::clamp(df["plane_span_m"].d(plane_span), 1.0, 100.0);
		plane_mass = std::clamp(df["plane_mass_kg"].d(plane_mass), 100.0, 5e5);
		helo_radius = std::clamp(df["helo_rotor_radius_m"].d(helo_radius), 1.0, 30.0);
		helo_mass = std::clamp(df["helo_mass_kg"].d(helo_mass), 100.0, 1e5);
		min_plane_ms = std::clamp(df["min_plane_ms"].d(min_plane_ms), 1.0, 200.0);
		rotor = &w["rotor_radius_m"];
	}
	// a helicopter's rotor radius: the config's table by type (exact name, else the longest listed name contained in
	// it), else half its span when that is plausibly the rotor, else the default
	double rotor_radius(const std::string& type, double span) const
	{
		if (rotor && rotor->type == Json::Obj) {
			size_t best = 0;
			double r = -1;
			for (auto& [k, v] : rotor->obj) {
				if (k.empty() || v.type != Json::Num) continue;
				if (k == type) return std::clamp(v.d(), 1.0, 30.0);
				if (k.size() > best && type.find(k) != std::string::npos) { best = k.size(); r = v.d(); }
			}
			if (r > 0) return std::clamp(r, 1.0, 30.0);
		}
		return span > 6 ? std::clamp(0.5 * span, 2.0, 20.0) : helo_radius;
	}
};

// ---------------------------------------------------------------- aircraft and their wakes
struct AirTrack {
	AirIn last;                   // the newest packet
	V3 acc;                       // smoothed acceleration (m/s^2)
	bool has_acc = false;
	double last_lay_t = -1e9;
	V3 last_lay_p;
	uint64_t packets = 0;
	std::deque<WakeEl> els;       // oldest first
};

struct WakeField {
	std::unordered_map<uint64_t, AirTrack> air;
	size_t n_elements() const { size_t n = 0; for (auto& [id, a] : air) n += a.els.size(); return n; }

	// a new packet: smooth the acceleration (lift = acceleration + gravity, across the flight path), lay an element
	void update(const AirIn& a, const WakeCfg& wc)
	{
		AirTrack& tr = air[a.id];
		const bool first = tr.packets == 0;
		if (!first) {
			const double dt = a.t - tr.last.t;
			if (dt < -1.0) { tr = AirTrack(); }   // the mission restarted (model time went back): a new track
			else if (dt <= 1e-4) { tr.last.damage = a.damage; tr.last.agl = a.agl; return; }   // the same moment again (slow motion, pause)
			else if (dt < 1.0) {
				const V3 araw = (a.v - tr.last.v) / dt;
				const double k = wc.accel_smooth_s > 0 ? 1.0 - std::exp(-dt / wc.accel_smooth_s) : 1.0;
				if (len(araw) < 200) tr.acc = tr.has_acc ? tr.acc + (araw - tr.acc) * k : araw;
				tr.has_acc = true;
			} else {
				tr.has_acc = false;   // a long gap: start the smoothing again
			}
		}
		tr.last = a; tr.packets++;
		if (!wc.on) return;
		const double V = len(a.v);
		const double since = a.t - tr.last_lay_t;
		const double moved = tr.els.empty() ? 1e9 : len(a.p - tr.last_lay_p);
		if (!(since >= wc.lay_s || moved >= wc.max_seg_m)) return;
		WakeEl e;
		if (!make_element(tr, a, wc, V, std::min(since, 0.5), e)) { tr.last_lay_t = a.t; tr.last_lay_p = a.p; return; }
		if (!tr.els.empty() && a.t - tr.els.back().t0 < 1.0) {
			const double gap = std::max(len(e.c - tr.els.back().c), 0.5);
			tr.els.back().sp_next = gap; e.sp_prev = gap;
		}
		tr.els.push_back(e);
		tr.last_lay_t = a.t; tr.last_lay_p = a.p;
	}

	bool make_element(const AirTrack& tr, const AirIn& a, const WakeCfg& wc, double V, double dt_since, WakeEl& e) const
	{
		const double g = 9.81;
		const bool helo = a.kind == 2;
		if (!helo && (V < wc.min_plane_ms || a.agl < 1.0)) return false;   // a plane on the ground / taxiing: no lift
		e.t0 = a.t; e.wind = a.wind; e.agl = std::max(a.agl, 0.0);
		e.f = V > 3 ? a.v / V : (len(a.f) > 0.5 ? norm(a.f) : V3(1, 0, 0));
		// the lift: acceleration + gravity, the part across the flight path; n = its size in g
		V3 L = (tr.has_acc ? tr.acc : V3()) + V3(0, g, 0);
		L = L - e.f * dot(L, e.f);
		double n = len(L) / g;
		e.u = n > 0.05 ? L / (n * g) : V3(0, 1, 0);
		if (std::fabs(dot(e.u, e.f)) > 0.2) e.u = norm(V3(0, 1, 0) - e.f * e.f.y);   // flying straight up/down: keep sane
		n = std::clamp(n, 0.0, 9.0);
		e.s = norm(cross(e.f, e.u));
		const double rho = air_density(a.p.y);
		const double mass = a.mass > 0 ? a.mass : (helo ? wc.helo_mass : wc.plane_mass);
		const double W = mass * g;
		e.c = a.p;
		if (helo) {
			e.R = wc.rotor_radius(a.type, a.span);
			e.c = a.p + e.u * 1.5;   // the rotor hub, above the fuselage
			e.agl = std::max(a.agl + 1.5, 0.0);
			const double A = 3.14159265 * e.R * e.R;
			const double T = std::max(n, 0.3) * W;
			double vi = std::sqrt(T / (2 * rho * A));
			for (int i = 0; i < 12; i++) vi = T / (2 * rho * A * std::sqrt(V * V + vi * vi));
			e.vw = 2.0 * vi;
			e.pair_w = smooth01(wc.pair_lo, wc.pair_hi, V) * wc.rotor_strength;
			e.down_w = (1.0 - 0.8 * smooth01(wc.pair_lo, wc.pair_hi, V)) * wc.rotor_strength;
			e.slug = e.vw * std::clamp(dt_since, 0.02, 0.5);
			e.b0 = 0.785398 * 2.0 * e.R;
		} else {
			const double span = a.span > 0 ? a.span : wc.plane_span;
			e.b0 = 0.785398 * span;
			e.pair_w = wc.strength;
		}
		if (e.pair_w > 0) {
			const double Vp = std::max(V, helo ? wc.pair_lo : wc.min_plane_ms);
			e.gam0 = n * W / (rho * Vp * e.b0);
			const double w0 = e.gam0 / (2 * 3.14159265 * e.b0);
			e.tau0 = e.b0 / std::max(w0, 0.02);
		}
		e.sp_prev = e.sp_next = std::max(V * wc.lay_s, 1.0);
		// the box it can ever reach (before drift): the pair's table domain down to its furthest sinking; the slugs'
		// column to the ground and the outwash round it
		const double reach_sp = std::max(V * wc.lay_s, wc.max_seg_m) + 2.0;
		V3 lo = e.c, hi = e.c;
		auto add = [&](const V3& p) { lo = V3(std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)); hi = V3(std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)); };
		if (e.pair_w > 0) {
			const double sink = std::min((wc.onset + wc.decay) * e.b0, std::max(e.agl - 0.5 * e.b0, 0.0)) + 1.0 * e.b0;
			for (int i = 0; i < 8; i++)
				add(e.c + e.f * ((i & 1) ? reach_sp : -reach_sp) + e.s * ((i & 2) ? PairMap::Y1 * e.b0 : -PairMap::Y1 * e.b0) +
				    e.u * ((i & 4) ? PairMap::Z1 * e.b0 : -(sink + 3.0 * e.b0)));
		}
		if (e.down_w > 0) {
			const double reach = std::min(e.vw * wc.slug_tau_s, e.agl) + e.R;
			const double out = 3.0 * e.R + std::max(e.vw * wc.slug_tau_s - e.agl, 0.0) * wc.outwash + e.slug;
			for (int i = 0; i < 8; i++)
				add(e.c + V3((i & 1) ? out : -out, (i & 2) ? 0.6 * e.R : -reach, (i & 4) ? out : -out));
		}
		e.lo = lo; e.hi = hi;
		return true;
	}

	// forget what has died away, and aircraft not heard from for a while (their wakes stay until they die)
	void prune(double now, const WakeCfg& wc)
	{
		for (auto it = air.begin(); it != air.end();) {
			auto& els = it->second.els;
			while (!els.empty() && (now - els.front().t0 > wc.life_s || now - els.front().t0 < -1.0)) els.pop_front();
			while (els.size() > 4000) els.pop_front();
			if (els.empty() && (now - it->second.last.t > 30.0 || now < it->second.last.t - 1.0)) it = air.erase(it);
			else ++it;
		}
	}

	// the elements whose reach, drifted with the wind to now, touches the box lo..hi
	// skip: an aircraft whose own wake is left out (a wreck's own smoke - see displace)
	void candidates(const V3& lo, const V3& hi, double now, std::vector<const WakeEl*>& out, uint64_t skip = 0) const
	{
		out.clear();
		for (auto& [id, tr] : air) {
			if (skip && uint64_t(id) == skip) continue;
			const auto& els = tr.els;
			// in chunks of 16: one box test per chunk first (an element's reach and drift only grow with its age)
			for (size_t c0 = 0; c0 < els.size(); c0 += 16) {
				const size_t c1 = std::min(c0 + 16, els.size());
				V3 clo = els[c0].lo, chi = els[c0].hi;
				for (size_t i = c0 + 1; i < c1; i++) {
					clo = V3(std::min(clo.x, els[i].lo.x), std::min(clo.y, els[i].lo.y), std::min(clo.z, els[i].lo.z));
					chi = V3(std::max(chi.x, els[i].hi.x), std::max(chi.y, els[i].hi.y), std::max(chi.z, els[i].hi.z));
				}
				const V3 d0 = els[c0].wind * std::max(now - els[c0].t0, 0.0), d1 = els[c1 - 1].wind * std::max(now - els[c1 - 1].t0, 0.0);
				clo = clo + V3(std::min(d0.x, d1.x), 0, std::min(d0.z, d1.z));
				chi = chi + V3(std::max(d0.x, d1.x), 0, std::max(d0.z, d1.z));
				if (clo.x > hi.x || chi.x < lo.x || clo.y > hi.y || chi.y < lo.y || clo.z > hi.z || chi.z < lo.z) continue;
				for (size_t i = c0; i < c1; i++) {
					const WakeEl& e = els[i];
					if (now <= e.t0) continue;
					const V3 dr = e.wind * (now - e.t0);
					const V3 elo = e.lo + dr, ehi = e.hi + dr;
					if (elo.x > hi.x || ehi.x < lo.x || elo.y > hi.y || ehi.y < lo.y || elo.z > hi.z || ehi.z < lo.z) continue;
					out.push_back(&e);
				}
			}
		}
	}

	// how far the air at p has been moved by the wakes in cands, by now
	// what an element is at `now`, worked out once per frame (not once per piece of smoke)
	struct Prep { const WakeEl* e; V3 c, lo, hi; double dt, s, T; };
	static void prepare(double now, const std::vector<const WakeEl*>& cands, const WakeCfg& wc, std::vector<Prep>& out)
	{
		out.clear();
		for (const WakeEl* ep : cands) {
			const WakeEl& e = *ep;
			const double dt = now - e.t0;
			if (!(dt > 0)) continue;
			Prep q{ep, e.c + e.wind * dt, e.lo + e.wind * dt, e.hi + e.wind * dt, dt, 0, 0};
			if (e.pair_w > 0) {
				q.s = pair_eff_t(e, dt, wc.onset, wc.decay) / e.tau0;
				q.s = std::min(q.s, std::max(e.agl - 0.5 * e.b0, 0.0) / e.b0);   // near the ground the pair stops sinking
			}
			if (e.down_w > 0) q.T = e.vw * wc.slug_tau_s * (1.0 - std::exp(-dt / wc.slug_tau_s));   // the slug's travel
			out.push_back(q);
		}
	}
	static V3 at(const V3& p, double now, const std::vector<const WakeEl*>& cands, const WakeCfg& wc, const PairMap& pm)
	{
		std::vector<Prep> prep;
		prepare(now, cands, wc, prep);
		return at(p, prep, wc, pm);
	}
	static V3 at(const V3& p, const std::vector<Prep>& prep, const WakeCfg& wc, const PairMap& pm)
	{
		V3 d;
		double down = 0, down_cap = 0, out_cap = 0;
		V3 outv;
		bool helo_hit = false;
		double ground = -1e9;
		for (const Prep& q : prep) {
			if (p.x < q.lo.x || p.x > q.hi.x || p.y < q.lo.y || p.y > q.hi.y || p.z < q.lo.z || p.z > q.hi.z) continue;
			const WakeEl& e = *q.e;
			const V3& c = q.c;
			const V3 r = p - c;
			const double xf = dot(r, e.f);
			const double h = xf >= 0 ? 1.0 - xf / e.sp_next : 1.0 + xf / e.sp_prev;   // along the path: a hat, the neighbours add to 1
			if (e.pair_w > 0 && h > 0 && pm.ready()) {
				const double s = q.s;
				double dy, dz;
				if (s > 0 && pm.lookup(dot(r, e.s) / e.b0, dot(r, e.u) / e.b0, s, dy, dz)) d += (e.s * dy + e.u * dz) * (e.b0 * h * e.pair_w);
			}
			if (e.down_w > 0) {
				// the slug: travelled T down the rotor's axis, stopped by the ground
				const double T = q.T;
				const double Tg = std::min(T, e.agl);
				const double a = -dot(r, e.u);   // depth below the disk
				const V3 rad = r + e.u * a;
				const double rho_ax = len(rad);
				const double Rw = std::min(e.R * (0.78 + 0.12 * std::max(a, 0.0) / e.R), 2.0 * e.R);
				const double wr = std::exp(-std::pow(rho_ax / Rw, 4.0));
				if (a > -0.5 * e.R && wr > 1e-3) {
					const double above = a < 0 ? 1.0 + a / (0.5 * e.R) : 1.0;   // drawn in from just above the disk
					const double frac = std::clamp((Tg - a) / std::max(e.slug, 1e-3), 0.0, 1.0);
					down += e.slug * frac * wr * above * e.down_w;
					down_cap = std::max(down_cap, std::min(e.vw * wc.slug_tau_s, e.agl) - a);   // where its slugs end up
					helo_hit = true;
				}
				const double eg = e.c.y - e.agl;
				ground = std::max(ground, eg);
				if (T > e.agl) {
					// on the ground: spreading out from under the disk
					const double To = (T - e.agl) * wc.outwash;
					const double hg = p.y - eg;
					const V3 hor(p.x - c.x, 0, p.z - c.z);
					const double rh = len(hor);
					const double wg = hg > -1.0 ? std::exp(-std::max(hg, 0.0) / (0.5 * e.R)) : 0.0;
					if (wg > 1e-3 && rh > 1e-3) {
						const double frac = std::clamp((To + 0.8 * e.R - rh) / std::max(e.slug, 1e-3), 0.0, 1.0);
						outv += hor * (e.slug * frac * wg * smooth01(0.2 * e.R, 0.8 * e.R, rh) * e.down_w / rh);
						out_cap = std::max(out_cap, To + 0.8 * e.R - rh);
						helo_hit = true;
					}
				}
			}
		}
		if (helo_hit) {
			// never pushed deeper than the slugs reach, nor into the ground; never further out than the outwash reaches
			down = std::min(down, std::max(down_cap, 0.0));
			if (ground > -1e8) down = std::min(down, std::max(p.y - ground - 0.5, 0.0));
			d += V3(0, -down, 0);
			const double ol = len(outv);
			if (ol > std::max(out_cap, 0.0)) outv = outv * (std::max(out_cap, 0.0) / ol);
			d += outv;
		}
		const double dl = len(d);
		if (!std::isfinite(dl)) return V3();
		if (dl > wc.max_disp_m) d = d * (wc.max_disp_m / dl);
		return d;
	}

	// move every piece of one shot's smoke (tube ends, puffs, shadow envelopes) by the wakes; false = none near it
	// skip: the aircraft whose wreck this smoke is - its own wake is left out (the project lead 2026-12-17: the wreck's
	// smoke "spawning BELOW the target sometimes and then curling and whisping back up": laid along the jet's own path, it
	// sat in its own sinking vortex pair, was carried down with it, and sprang back as it drifted out of the pair's reach)
	bool displace(Prims& P, double now, const WakeCfg& wc, const PairMap& pm, std::vector<const WakeEl*>& scratch, uint64_t skip = 0) const
	{
		if (!wc.on || air.empty() || (P.tubes.empty() && P.blobs.empty())) return false;
		V3 lo(1e30, 1e30, 1e30), hi(-1e30, -1e30, -1e30);
		auto add = [&](const V3& p, double r) {
			lo = V3(std::min(lo.x, p.x - r), std::min(lo.y, p.y - r), std::min(lo.z, p.z - r));
			hi = V3(std::max(hi.x, p.x + r), std::max(hi.y, p.y + r), std::max(hi.z, p.z + r));
		};
		for (auto& t : P.tubes) { add(t.a, 0); add(t.b, 0); }
		for (auto& b : P.blobs) add(b.c, 0);
		candidates(lo, hi, now, scratch, skip);
		if (scratch.empty()) return false;
		std::vector<Prep> prep;
		prepare(now, scratch, wc, prep);
		for (auto& t : P.tubes) { t.a += at(t.a, prep, wc, pm); t.b += at(t.b, prep, wc, pm); }
		for (auto& b : P.blobs) b.c += at(b.c, prep, wc, pm);
		for (auto& b : P.occ) b.c += at(b.c, prep, wc, pm);
		return true;
	}
};

}  // namespace mfx
