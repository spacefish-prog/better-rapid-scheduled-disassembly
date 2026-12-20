// Missile motor smoke (the project lead 2026-12-17: "Replace the missile smoke based on their data stored in the game";
// earlier: "DCS engine has smokeless motors, and also dynamic motor burn outs. We need to respect this so we don't
// destroy pilots ability to see missiles guiding, or make it too easy to spot a burned out motor").
// The hook reads each missile type's motor from the game's own weapon data and sends it with the missile (MFXM1): when
// the motor burns after launch (boost, sustain), how much smoke it makes then (0 smokeless .. 1 a full trail), its
// colour, whether cold air makes a trail even of a smokeless motor, and where its nozzle is. The smoke is laid only
// while the motor burns, at that strength; after burnout nothing more is laid and what was laid drifts and fades.
#pragma once
#include "damage_trail.hpp"
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace mfx {

struct MotorIn {
	bool known = false;   // the game had data for this type ("-" otherwise: the config's defaults)
	double b0 = 0, b1 = 0, ob = 0, s0 = 0, s1 = 0, os = 0;   // boost and sustain windows (s after launch), their opacity
	V3 col = V3(0.8, 0.8, 0.8);
	bool cold = false;   // smoke_opacity_type 1: an exhaust contrail at contrail_below_c and colder
	double xback = 1.5;  // nozzle behind the missile's centre (m)
	double mb = 0, tb = 0, ms = 0, ts = 0;   // boost and sustain: propellant flow (kg/s) and thrust (N), the game's; 0 = not sent
	double dia = 0;      // its body's diameter (m; the game's Diam), 0 = not known
};
struct MissileIn {
	uint64_t id = 0;
	double t = 0, flight = -1;   // flight: s since launch (< 0 unknown)
	std::string name;
	V3 p, v, wind;
	V3 fwd;   // its body's axis (" O fx fy fz"; zero: not sent - along its velocity)
	MotorIn mo;
	ShotIn::Ground ground;   // " G cx cz g ...": the terrain round where it was first seen (its launcher; first seconds only)
};
// "MFXM1 seq t id name px py pz vx vy vz flight wx wz d b0 b1 ob s0 s1 os r g b cold xback" (or "... wx wz -")
inline bool parse_missile_packet(const char* s, MissileIn& m, unsigned long long& seq)
{
	if (std::strncmp(s, "MFXM1 ", 6) != 0) return false;
	unsigned long long id = 0;
	char name[96] = {0};
	double px, py, pz, vx, vy, vz, fl, wx, wz;
	int n = 0;
	if (std::sscanf(s + 6, "%llu %lf %llu %95s %lf %lf %lf %lf %lf %lf %lf %lf %lf%n", &seq, &m.t, &id, name, &px, &py, &pz, &vx, &vy, &vz, &fl, &wx, &wz, &n) != 13) return false;
	const double vals[] = {m.t, px, py, pz, vx, vy, vz, fl, wx, wz};
	for (double v : vals) if (!std::isfinite(v)) return false;
	m.id = id; m.name = name; m.p = V3(px, py, pz); m.v = V3(vx, vy, vz); m.flight = fl; m.wind = V3(wx, 0, wz);
	double d, b0, b1, ob, s0, s1, os, r, g, b, xb, dm = 0, f4[4] = {0, 0, 0, 0}; int cold = 0;
	const int nf = std::sscanf(s + 6 + n, "%lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %d %lf %lf %lf %lf %lf %lf", &d, &b0, &b1, &ob, &s0, &s1, &os, &r, &g, &b, &cold, &xb, &dm, &f4[0], &f4[1], &f4[2], &f4[3]);
	const int nm = nf >= 13 ? 13 : nf;
	if (nm == 12 || nm == 13) {   // (13: with its diameter; 17: and its propellant flow and thrust; an older hook sends 12)
		const double mv[] = {b0, b1, ob, s0, s1, os, r, g, b, xb};
		bool ok = true;
		for (double v : mv) if (!std::isfinite(v)) ok = false;
		if (ok) {
			m.mo.known = true;
			m.mo.b0 = b0; m.mo.b1 = b1; m.mo.ob = std::clamp(ob, 0.0, 1.0);
			m.mo.s0 = s0; m.mo.s1 = s1; m.mo.os = std::clamp(os, 0.0, 1.0);
			m.mo.col = V3(std::clamp(r, 0.0, 1.0), std::clamp(g, 0.0, 1.0), std::clamp(b, 0.0, 1.0));
			m.mo.cold = cold != 0;
			m.mo.xback = std::clamp(xb, 0.0, 20.0);
			if (nf == 17 && std::isfinite(f4[0] + f4[1] + f4[2] + f4[3])) {
				m.mo.mb = std::clamp(f4[0], 0.0, 5000.0); m.mo.tb = std::clamp(f4[1], 0.0, 2e7);
				m.mo.ms = std::clamp(f4[2], 0.0, 5000.0); m.mo.ts = std::clamp(f4[3], 0.0, 2e7);
			}
			m.mo.dia = nm == 13 && std::isfinite(dm) ? std::clamp(dm, 0.0, 3.0) : 0.0;
		}
	}
	(void)d;
	// " O fx fy fz": its body's axis (the nozzle behind it, the exhaust out along it)
	if (const char* op = std::strstr(s + 6 + n, " O ")) {
		double fx, fy, fz;
		if (std::sscanf(op + 3, "%lf %lf %lf", &fx, &fy, &fz) == 3 && std::isfinite(fx) && std::isfinite(fy) && std::isfinite(fz)) {
			const V3 f(fx, fy, fz);
			if (len(f) > 0.5) m.fwd = norm(f);
		}
	}
	// " G cx cz g ..." at the end: the terrain round its launcher, the burst lines' ground block (first seconds only)
	if (const char* gp = std::strstr(s + 6 + n, " G ")) {
		double cx = 0, cz = 0; int k = 0;
		if (std::sscanf(gp + 3, "%lf %lf%n", &cx, &cz, &k) == 2 && std::isfinite(cx) && std::isfinite(cz)) {
			ShotIn::Ground g;
			if (parse_ground(gp + 3 + k, g)) { g.cx = cx; g.cz = cz; m.ground = std::move(g); }
		}
	}
	return true;
}

// the wind by height round the camera (MFXP1 t cx cz gy n  y wx wz ...; mfx_logic.lua send_wind): each bit of smoke
// takes the wind at its own height (the project lead 2026-12-18: "the layers of wind shear should be visible in the
// contrails"), the launch clouds the wind at the surface
struct WindProfile {
	double t = -1e9, gy = 0;
	std::vector<double> y;
	std::vector<V3> w;
	bool ok(double now) const { return y.size() >= 2 && std::fabs(now - t) < 15.0; }
	V3 at(double h) const
	{
		if (y.empty()) return V3();
		if (h <= y.front()) return w.front();
		if (h >= y.back()) return w.back();
		size_t i = 1;
		while (i < y.size() && y[i] < h) i++;
		const double u = (h - y[i - 1]) / std::max(y[i] - y[i - 1], 1e-6);
		return w[i - 1] * (1.0 - u) + w[i] * u;
	}
};
inline bool parse_wind_packet(const char* s, WindProfile& P)
{
	if (std::strncmp(s, "MFXP1 ", 6) != 0) return false;
	double t, cx, cz, gy; int n = 0, k = 0;
	if (std::sscanf(s + 6, "%lf %lf %lf %lf %d%n", &t, &cx, &cz, &gy, &n, &k) != 5 || n < 2 || n > 64 || !std::isfinite(t) || !std::isfinite(gy)) return false;
	WindProfile R; R.t = t; R.gy = gy;
	const char* p = s + 6 + k;
	for (int i = 0; i < n; i++) {
		double y, wx, wz; int m = 0;
		if (std::sscanf(p, "%lf %lf %lf%n", &y, &wx, &wz, &m) != 3 || !std::isfinite(y) || !std::isfinite(wx) || !std::isfinite(wz) || std::fabs(wx) > 500 || std::fabs(wz) > 500) return false;
		p += m;
		if (!R.y.empty() && y <= R.y.back()) continue;   // (heights rising)
		R.y.push_back(y); R.w.push_back(V3(wx, 0, wz));
	}
	if (R.y.size() < 2) return false;
	P = std::move(R);
	return true;
}

struct MotorSmokeCfg {
	bool on = true;
	double density_x = 1.0, albedo_x = 0.85, min_op = 0.02;
	double contrail_c = -20.0, contrail_op = 0.3, sea_c = 15.0, lapse = 6.5;   // ISA: sea_c - lapse per km
	double unknown_op = 0.6, unknown_burn = 6.0;   // a type the game had no data for
	// its smoke as wide as its exhaust (the project lead 2026-12-17: "the amount of smoke to match the size of the missile
	// ... too narrow a tube initially and the hot exhaust is wider than the tube"): the trail starts at r0_per_diam x the
	// body's diameter (and grows in proportion); a type with no diameter keeps the trail's own r0
	double r0_per_diam = 1.5;
	// the burning motor lighting its own smoke (the project lead 2026-12-18: "anyway to have the missile motor light up
	// the smoke behind it?"): a warm light at the nozzle, light_glow strong, falling off as R^2 / (d^2 + R^2) over
	// light_radius_m - as the wreck's fire lights its smoke (wreck.hpp fire_light)
	double light_glow = 0, light_radius_m = 12.0;
	V3 light_col = V3(1.0, 0.55, 0.25);
	static constexpr int CFG_SLOT = 6;
	explicit MotorSmokeCfg(const Json& cfg)
	{
		const Json& m = cfg["missile_smoke"];
		if (m.type != Json::Obj) { on = false; return; }
		on = m["enabled"].type == Json::Null ? true : m["enabled"].b;
		density_x = std::clamp(m["density_x"].d(density_x), 0.0, 20.0);
		albedo_x = std::clamp(m["albedo_x"].d(albedo_x), 0.0, 2.0);
		min_op = std::clamp(m["min_opacity"].d(min_op), 0.0, 1.0);
		contrail_c = m["contrail_below_c"].d(contrail_c);
		contrail_op = std::clamp(m["contrail_opacity"].d(contrail_op), 0.0, 1.0);
		sea_c = m["sea_level_c"].d(sea_c);
		lapse = std::clamp(m["lapse_c_per_km"].d(lapse), 0.0, 20.0);
		unknown_op = std::clamp(m["unknown"]["opacity"].d(unknown_op), 0.0, 1.0);
		unknown_burn = std::clamp(m["unknown"]["burn_s"].d(unknown_burn), 0.0, 600.0);
		r0_per_diam = std::clamp(m["r0_per_diam"].d(r0_per_diam), 0.0, 20.0);
		light_glow = std::max(0.0, m["motor_light"]["glow"].d(0.0));
		{   // at night only, fading through twilight like the scene light (the project lead 2026-12-18: "we shouldn't be
			// drawing a light behind the rocket in daytime. this looks bad"): the mission's sun, written into the config's
			// light.live_sun by the core; full with it 6 deg under the horizon, none 6 deg up (no live sun: daylight)
			const Json& ls = cfg["light"]["live_sun"];
			const double el = ls.type == Json::Obj ? ls["elevation"].d(35.0) : 35.0;
			const double x = std::clamp((el + 6.0) / 12.0, 0.0, 1.0);
			light_glow *= 1.0 - x * x * (3.0 - 2.0 * x);
		}
		light_radius_m = std::max(0.5, m["motor_light"]["radius_m"].d(light_radius_m));
		const Json& lc = m["motor_light"]["colour"];
		if (lc.type == Json::Arr && lc.arr.size() >= 3) light_col = V3(lc[0].d(), lc[1].d(), lc[2].d());
	}
	// the air's temperature at height y (m), ISA lapse to the tropopause
	double air_c(double y) const { return sea_c - lapse * std::clamp(y, 0.0, 11000.0) / 1000.0; }
};
// how much smoke the motor lays at this moment (0 = none: not burning, or smokeless in warm air), and its colour
// (mdot, ve: the propellant it burns and how fast the exhaust leaves; not in the game's data: a solid motor's for its
// diameter - ~400 kg/s per m2 across fits the known ones, 2300 m/s)
struct MotorSmoke { double op = 0; V3 col; const char* why = "off"; bool burning = false; double mdot = 0, ve = 2300; };
inline MotorSmoke motor_smoke(const MissileIn& m, const MotorSmokeCfg& c)
{
	MotorSmoke r;
	r.col = m.mo.col;
	if (m.flight < 0) { r.why = "launch unseen"; return r; }
	const double f = m.flight;
	bool burning = false;
	if (m.mo.known) {
		if (f >= m.mo.b0 && f < m.mo.b1) { burning = true; r.op = m.mo.ob; r.why = "boost"; }
		if (f >= m.mo.s0 && f < m.mo.s1) { burning = true; if (m.mo.os >= r.op) { r.op = m.mo.os; r.why = "sustain"; } }
	} else if (f < c.unknown_burn) { burning = true; r.op = c.unknown_op; r.why = "unknown type"; }
	if (!burning) { r.op = 0; r.why = "burnt out"; return r; }
	{
		const bool sust = m.mo.known && f >= m.mo.s0 && f < m.mo.s1 && !(f >= m.mo.b0 && f < m.mo.b1);
		const double md = sust ? m.mo.ms : m.mo.mb, th = sust ? m.mo.ts : m.mo.tb, di = m.mo.dia > 0 ? m.mo.dia : 0.2;
		const bool jet = m.mo.known && (sust ? m.mo.s1 - m.mo.s0 : m.mo.b1 - m.mo.b0) > 60.0;   // (minutes of burning: a jet engine)
		r.mdot = md > 0.01 ? md : (jet ? 4.0 : 400.0) * di * di;
		r.ve = md > 0.01 && th > 0 ? std::clamp(th / md, 800.0, 3500.0) : 2300.0;
	}
	r.burning = true;   // (lit, smoke or none: a smokeless motor's flame lights the smoke round it too)
	// cold air: even a smokeless motor leaves a white trail
	if (m.mo.cold && c.air_c(m.p.y) <= c.contrail_c && c.contrail_op > r.op) { r.op = c.contrail_op; r.col = V3(0.95, 0.95, 0.97); r.why = "contrail"; }
	r.op *= c.density_x;
	if (r.op < c.min_op) { r.op = 0; r.why = "smokeless"; }
	return r;
}

// where its nozzle is: behind its centre along its body's axis (its flight path when no axis was sent)
inline V3 nozzle_of(const MissileIn& m)
{
	const double sp = len(m.v);
	const V3 f = len(m.fwd) > 0.5 ? m.fwd : (sp > 1 ? m.v / sp : V3(1, 0, 0));
	return m.p - f * m.mo.xback;
}

// one missile packet into its trail: the smoke it lays now (none when the motor is out or smokeless), from its nozzle
inline MotorSmoke missile_feed(LiveTrail& T, const MissileIn& m, const MotorSmokeCfg& mc, const DamageCfg& dc)
{
	const MotorSmoke ms = motor_smoke(m, mc);
	AirIn a;
	a.id = m.id; a.kind = 1; a.t = m.t; a.p = m.p; a.v = m.v; a.wind = m.wind; a.type = m.name;
	const double sp = len(m.v);
	a.f = len(m.fwd) > 0.5 ? m.fwd : (sp > 1 ? m.v / sp : V3(1, 0, 0));   // (its body's axis: the nozzle behind it, the exhaust along it)
	a.length = m.mo.xback / std::max(dc.plane_aft, 0.05);   // the emitter: at its nozzle
	a.damage = ms.op > 0 ? 0.5 : 0.0;   // (below min_damage: nothing laid, the trail's head stops)
	T.missile = true;
	if (ms.op > 0) { T.op_now = ms.op; T.alb_now = ms.col * mc.albedo_x; }
	if (ms.burning) { T.motor_t = m.t; T.motor_p = nozzle_of(m); T.motor_v = m.v; }
	const size_t n_before = T.s.size();
	const double t_prev = T.head_t;
	// (its samples seg_radii apart however fast it flies: the path between two packets filled in, along the curve that
	// meets both packets' places and velocities)
	if (dc.seg_radii > 0 && T.sized) T.seg_m = std::clamp(dc.seg_radii * sample_r0(T, false, dc), dc.max_seg_m / 2.5, dc.max_seg_m);
	if (T.seg_m > 0 && !T.ended && a.damage > 0 && T.head_t > -1e8 && a.t > T.head_t && a.t - T.head_t < 0.5) {
		const AirIn b = [&] { AirIn x = a; x.t = T.head_t; x.p = T.feed_p; x.v = T.head_v; x.f = len(T.head_f) > 0.5 ? T.head_f : a.f; return x; }();
		const double dt = a.t - b.t;
		const int k = std::clamp(int(2.0 * len(a.p - b.p) / T.seg_m), 0, 32);
		for (int i = 1; i <= k; i++) {
			const double u = double(i) / (k + 1), u2 = u * u, u3 = u2 * u;
			AirIn c = a;
			c.t = b.t + dt * u;
			c.p = b.p * (2 * u3 - 3 * u2 + 1) + b.v * (dt * (u3 - 2 * u2 + u)) + a.p * (-2 * u3 + 3 * u2) + a.v * (dt * (u3 - u2));
			c.v = b.v * (1 - u) + a.v * u;
			c.f = norm(b.f * (1 - u) + a.f * u);
			trail_feed(T, c, dc);
		}
	}
	T.feed_p = a.p;
	trail_feed(T, a, dc);
	// near its launcher: the ground under each new sample, for its smoke to ride along
	if (m.ground.known()) for (size_t i = std::min(n_before, T.s.size()); i < T.s.size(); i++) T.s[i].gy = m.ground.at(T.s[i].p.x, T.s[i].p.z);
	// by its physics (plume.hpp): what the motor put into each metre of it
	if (dc.plume.on && ms.op > 0) {
		auto lay = [&](const V3& p, double t, const V3& v, double gy) { return plume_lay(dc.plume, ms.mdot, ms.ve, ms.op, p, t, v, m.wind, gy > -1e29 ? p.y - gy : p.y, m.mo.dia); };
		trail_lay(T, dc.plume, [&](const TrailSample& q) { return lay(q.p, q.t, q.v, q.gy); });
		// the smoke under it, in its blast for as long as it is near (PlumeCfg blast_k)
		const double dt = std::min(T.head_t - t_prev, 1.0);   // (t_prev unset: the first packet, nothing under it yet)
		if (dc.plume.blast_m > 0 && dt > 0 && t_prev > -1e8) {
			const V3 nz = T.head_p, ex = len(a.f) > 0.5 ? a.f * -1.0 : V3(0, -1, 0);
			const double sp1 = len(m.v - m.wind), J = std::max(ms.mdot * ms.ve, 0.0), U0 = dc.plume.blast_k * std::sqrt(J / isa_air(nz.y).rho) * std::clamp((ms.ve - sp1) / std::max(ms.ve, 1.0), 0.0, 1.0);
			for (size_t i = T.s.size(); i-- > 0;) {
				TrailSample& q = T.s[i];
				if (T.s.back().pl.arc - q.pl.arc > dc.plume.blast_m) break;
				if (!q.pl.ok()) continue;
				const double age = std::max(T.head_t - q.t, 0.0), r = plume_radius(q.pl, dc.plume, age) + 0.1 * len(q.blown);
				const V3 d = q.p + m.wind * age - nz;   // (where it was laid: the jet's own line, not where it has been blown)
				const double x = dot(d, ex);
				if (x < 1.0) continue;
				const double lat2 = std::max(dot(d, d) - x * x, 0.0), w = 0.12 * x + r;
				const double ends = 1.0 - smooth01(0.6 * dc.plume.blast_m, dc.plume.blast_m, x);
				const double u = std::min(U0 / std::max(x, 20.0), ms.ve) * dc.plume.blast_mean * std::exp(-lat2 / (w * w)) * ends;
				q.blown = q.blown + ex * (u * dt);
				q.whirl += dc.plume.blast_turn * u * dt / std::max(0.12 * x + r, 1.0);   // (the jet's shear over its width there)
			}
		}
		if (T.head_t > -1e8) T.pl_now = lay(T.head_p, T.head_t, T.head_v, T.s.empty() ? -1e30 : T.s.back().gy);
	}
	// sized by its body, once (trail_feed set an aircraft's size from its span: a missile has none)
	if (!T.sized && !T.s.empty()) {
		T.sized = true;
		if (m.mo.dia > 0 && mc.r0_per_diam > 0) T.size = std::clamp(mc.r0_per_diam * m.mo.dia / std::max(dc.r0_plane, 0.01), 0.2, 8.0);
	}
	return ms;
}

// the motor's light on smoke, while it burns: added to each shape's glow by its distance from the nozzle (a tube: from
// its nearest point), sized as wreck.hpp fire_light sizes it. Its own trail and launch cloud, and (the project lead
// 2026-12-18: "make our rocket motors light up the smoke around them at night, particularly from launch sites, or other
// smoke plumes they travel through") any other smoke it passes: other launch clouds, trails, bursts, wrecks' smoke. A
// smokeless motor lights it too - its flame burns all the same.
// (scaled by how opaque each shape is - smoke scatters the light it stops: a thin, big puff catches little; reach_x: the
// light's reach x this, the launch cloud's longer so its glow fades as the missile climbs away rather than cutting out)
// a burning motor as a light, wherever its smoke is or is not (smokeless ones too): its nozzle, velocity, when last
// seen burning (game time), and the missile's id
struct MotorLight { double t = -1e30; V3 p, v; uint64_t id = 0; };
inline bool motor_burning(const MotorLight& M, double now, const MotorSmokeCfg& mc) { return mc.light_glow > 0 && M.t > -1e8 && now - M.t <= 0.5; }
inline bool motor_burning(const LiveTrail& T, double now, const MotorSmokeCfg& mc)
{
	return mc.light_glow > 0 && T.missile && T.motor_t > -1e8 && now - T.motor_t <= 0.5;   // (not T.ended: that is "no smoke laid now" - a smokeless motor still burns)
}
// the light of a motor at its nozzle nz on the shapes of P (reach_x: its reach x this)
inline void motor_light_at(const V3& nz, const MotorSmokeCfg& mc, Prims& P, double reach_x = 1.0)
{
	const double R2 = mc.light_radius_m * mc.light_radius_m * reach_x * reach_x;
	const V3 L = mc.light_col * mc.light_glow;
	auto fall = [&](const V3& x) { const V3 dd = x - nz; return R2 / (dot(dd, dd) + R2); };
	for (auto& t : P.tubes) {
		if (t.rho <= 0) continue;
		const V3 ab = t.b - t.a;
		const double L2 = std::max(dot(ab, ab), 1e-9), u = std::clamp(dot(nz - t.a, ab) / L2, 0.0, 1.0);
		const double f = fall(t.a + ab * u);
		if (f < 1e-3) continue;
		t.em += L * (f / std::max(t.s / 3.0, 0.5) * (1.0 - std::exp(-1.7725 * t.rho * t.s)));
	}
	for (auto& b : P.blobs) {
		if (b.rho <= 0) continue;
		const double f = fall(b.c);
		if (f < 1e-3) continue;
		const double r = std::cbrt(1.0 / std::sqrt(std::max(b.M[0][0] * b.M[1][1] * b.M[2][2], 1e-18)));
		b.em += L * (f / std::max(r / 3.0, 0.5) * (1.0 - std::exp(-1.7725 * b.rho * r)));
	}
}
inline void motor_light(const MotorLight& M, double now, const MotorSmokeCfg& mc, const DamageCfg& dc, Prims& P, double reach_x = 1.0)
{
	if (!motor_burning(M, now, mc)) return;
	motor_light_at(M.p + M.v * (std::clamp(now - M.t, 0.0, dc.head_lead_s) - dc.head_gap_s), mc, P, reach_x);   // (where the missile is drawn: head_pos)
}
inline void motor_light(const LiveTrail& T, double now, const MotorSmokeCfg& mc, const DamageCfg& dc, Prims& P, double reach_x = 1.0)
{
	if (!motor_burning(T, now, mc)) return;
	motor_light_at(T.motor_p + T.motor_v * (std::clamp(now - T.motor_t, 0.0, dc.head_lead_s) - dc.head_gap_s), mc, P, reach_x);
}

}  // namespace mfx
