// A rocket trail from its physics (the project lead 2026-12-20: "build the volumetric smoke of the missile trails off of
// physical modeling instead of tuning. This means we model the physics and let the trail fall out naturally").
//
// Each metre of trail is laid with what the motor put into it: its propellant flow mdot (kg/s) and exhaust speed Ve (m/s)
// come from the game's own data for the missile, V is its speed through the air:
//   smoke   sig = smoke_m2_per_kg x opacity x mdot / V      (m2 of light stopped per metre: mass x extinction per kg)
//   push    M   = mdot (Ve - V) / V                         (momentum per metre, backward along the body)
//   heat    B   = g (mdot / V) heat / (cp T)                (buoyant force per metre, N/m)
// and from then on the air does the rest. The trail is a line of smoke of radius r(t) mixing air in at its edge, dr/dt =
// jet x (its speed through the air) + thermal x (its rising speed) + the air's own turbulence:
//   the first two, momentum and heat shared with the air taken in:  r^3 = r0^3 + 3 / (pi rho) (jet M t + thermal B t^2 / 2)
//   turbulence (Richardson: an eddy of the trail's own size, (eps r)^(1/3)):  r^(2/3) grows by 2/3 turb eps^(1/3) t
// A stable atmosphere stops the rise after half a period of its own oscillation (N). The jet's own largest eddies, as wide as
// the trail and a few widths long, bend it and swell it (they grow as it does, small kinks giving way to long ones); the
// air's eddies, one field shared by every trail, carry it about. Opacity is only ever sig spread over the width: it thins
// because it spreads. Pure math, tested natively (addon/tests/test_plume.cpp).
//
// A burning wreck's smoke (the project lead 2026-12-20: "physically model this phenomena like we do the missile smoke. This
// means heat and expansion modeled, along with speed of the falling aircraft") is the same line of smoke with another source
// (fire_lay): its fuel burns at mdot = burn x burning area, faster in a faster wind (Babrauskas' law for pool fires), and
//   smoke   sig = soot yield x soot's extinction x mdot / V      heat    B = g (mdot / V) heat / (cp T)
//   push    M   = -drag / V      (what the air takes off a falling body stays in its wake: air dragged along after it)
#pragma once
#include "impacts_sim.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mfx {

struct PlumeCfg {
	bool on = false;
	// light stopped per kg of propellant burnt by a fully smoky motor: ~30 % of it comes out as alumina, in particles of 2 .. 3
	// um - 3 / (3900 kg/m3 x 2.5 um) = 300 m2 per kg of them, and some more for the water that condenses on them
	double smoke_m2_kg = 120;
	double heat_J = 5e6;        // heat left in the air per kg of propellant
	double jet = 0.20;          // the exhaust's spread: dr/dt over its speed (measured: ~0.1 for a jet into still air, 0.1 .. 0.8 for the wakes of bodies)
	double thermal = 0.25;      // the same for a rising line of hot air (measured: ~0.25 .. 0.3)
	double turb = 0.6;          // Richardson's constant for a cloud of size r
	double air_x = 1.0;         // the air's turbulence (dissipation) x this
	double brunt = 0.011;       // the air's stability N (1/s): the standard atmosphere's
	double eddy = 0.9, eddy_len = 6.0, eddy_swell = 0.35;   // the jet's own largest eddies: displacement / radius, length / radius, swelling
	// the motor's flame as the game draws it, in body diameters (an SA-10's, measured in captures 2026-12-20: ~55 m long, 9 m
	// across, straight back along its body): the smoke goes out through it, burning - not seen yet - and leaves it as wide as
	// it is (the project lead: "our smoke comes out narrower than the flame instead of 'developing from the flame'")
	double flame_len = 100, flame_r = 8, flame_s = 0.03;   // length, radius at its end; how long the exhaust takes to cross it (s)
	double whole = 0;           // an eddy smaller than about this x the smoke's radius only mixes it, never carries all of it (0 = all do)
	// the blast from above (the project lead 2026-12-20: "the amount of time a given parcel of smoke spends being pushed by rocket
	// exhaust from above it ... billows develop down low near the launcher as they get whirled and twirled by the launching
	// missile"): a jet's air moves at blast_k sqrt(thrust / rho) / distance down its middle (measured: ~7), blast_mean of that over
	// its width. Smoke in it is carried on by it, and turned over once per radian its width is passed; what the ground stops
	// spreads out over it. Summed while the motor burns above it: seconds of it at a launcher, next to nothing high up
	double blast_k = 7.0, blast_mean = 0.35, blast_m = 800, blast_turn = 1.0;   // blast_m: no farther than this (m); 0 = off
	double fade_from = 0.5;     // the last of the smoke is taken away from this share of life_s on (a limit on the work, not physics)
	PlumeCfg() = default;
	explicit PlumeCfg(const Json& p)
	{
		if (p.type != Json::Obj) return;
		on = p["enabled"].type == Json::Null ? true : p["enabled"].b;
		smoke_m2_kg = std::clamp(p["smoke_m2_per_kg"].d(smoke_m2_kg), 0.0, 1e5);
		heat_J = std::clamp(p["heat_mj_per_kg"].d(heat_J / 1e6), 0.0, 50.0) * 1e6;
		jet = std::clamp(p["jet_spread"].d(jet), 0.001, 1.0);
		thermal = std::clamp(p["thermal_spread"].d(thermal), 0.001, 2.0);
		turb = std::clamp(p["turbulent_spread"].d(turb), 0.0, 5.0);
		air_x = std::clamp(p["air_turbulence_x"].d(air_x), 0.0, 1000.0);
		eddy = std::clamp(p["eddy_radii"].d(eddy), 0.0, 5.0);
		eddy_len = std::clamp(p["eddy_length_radii"].d(eddy_len), 1.0, 50.0);
		eddy_swell = std::clamp(p["eddy_swell"].d(eddy_swell), 0.0, 1.5);
		flame_len = std::clamp(p["flame"]["length_diam"].d(flame_len), 0.0, 1000.0);
		flame_r = std::clamp(p["flame"]["radius_diam"].d(flame_r), 0.0, 100.0);
		flame_s = std::clamp(p["flame"]["cross_s"].d(flame_s), 0.001, 1.0);
		whole = std::clamp(p["eddy_carries_radii"].d(whole), 0.0, 20.0);
		blast_k = std::clamp(p["blast"]["speed"].d(blast_k), 0.0, 20.0); blast_mean = std::clamp(p["blast"]["mean"].d(blast_mean), 0.0, 1.0);
		blast_m = p["blast"].type == Json::Obj ? std::clamp(p["blast"]["reach_m"].d(blast_m), 0.0, 3000.0) : 0.0; blast_turn = std::clamp(p["blast"]["turn"].d(blast_turn), 0.0, 10.0);
		fade_from = std::clamp(p["fade_from"].d(fade_from), 0.0, 0.99);
	}
};

struct Air { double rho, T; };
inline Air isa_air(double y) { y = std::clamp(y, -500.0, 25000.0); const double T = 288.15 - 0.0065 * std::min(y, 11000.0); return {1.225 * std::exp(-y / 9000.0), T}; }
// the air's turbulence: energy dissipated (m2/s3) - the wind over the ground (u* ~ 0.06 of it), dying out above the ground's
// layer (~1 km), over the weak turbulence the free air always has
inline double air_eps(double wind, double agl)
{
	const double us = 0.06 * wind, z = std::max(agl, 3.0);
	return us * us * us / (0.4 * z) * std::exp(-z / 600.0) + 1.5e-4 * (1.0 + 2.0 * std::exp(-z / 800.0));
}

constexpr int AIR_EDDIES = 5;            // the air's eddies that carry a trail about: 25, 50 .. 400 m
inline double air_eddy_m(int k) { return 25.0 * double(1 << k); }
constexpr double PLUME_LUMP_AGE = 2.0;   // the surface's lumps are as long as they are wide at this age (s)
struct PlumeLaid {
	double r0 = 0;                       // its radius as it leaves the nozzle (m); 0 = not laid by this model
	double sig = 0, M = 0, B = 0;        // per metre: smoke (m2), momentum (N s, signed: backward +), buoyancy (N)
	double ve = 0;                       // its speed backward through the air at the nozzle (m/s; < 0: dragged along, a missile faster than its exhaust)
	double rho = 1.2, eps13 = 0.05;      // the air there: density, (dissipation)^(1/3)
	double V = 100;                      // its speed through the air when laid
	double fl = 0, fr = 0;               // the flame it leaves through: how far back it is blown in it, its radius at the end (m)
	double au = 0;                       // its place along the trail in its own radii (a few seconds old): the lumps' scale
	double arc = 0;                      // its place along the trail (m)
	double seg = 0;                      // the distance to the one before it (m)
	double r2 = 0;                       // its radius at PLUME_LUMP_AGE (kept: 0 = not worked out)
	// its texture's place: where it was laid in the air it was laid into, stretch by stretch (each by the wind there) - for life.
	// The pattern rides with the smoke; read where the smoke is now in one air, any difference in wind slid all of it through the
	// pattern ("the whole tube rotates uniformly", the project lead 2026-12-20)
	V3 at;
	V3 air[AIR_EDDIES];                  // which way each of the air's eddies there carries it
	bool ok() const { return r0 > 0; }
};
// which way the air's eddies at x (in the air's own frame) carry the smoke there
inline void plume_air(PlumeLaid& q, const V3& x)
{
	for (int k = 0; k < AIR_EDDIES; k++) {
		const V3 p = x * (1.0 / air_eddy_m(k)) + V3(13.7, 5.1, 29.3) * double(k);
		double A[4], B[4], C[4];
		gnoise_d(p, A); gnoise_d(p + V3(31.7, 7.3, 11.1), B); gnoise_d(p + V3(-13.9, 41.3, 5.7), C);
		q.air[k] = V3(A[0], 0.7 * B[0], C[0]);
	}
}
// where the motor's output over the last stretch ends up, per metre. pos: the nozzle; t: when (the air has moved on by wind x t)
inline PlumeLaid plume_lay(const PlumeCfg& c, double mdot, double ve, double opacity, const V3& pos, double t, const V3& v, const V3& wind, double agl, double dia = 0)
{
	PlumeLaid q;
	const Air a = isa_air(pos.y);
	const double V = std::max(len(v - wind), 15.0);   // (standing in its own exhaust: the launch cloud's business)
	const double m = std::max(mdot, 0.0) / V;
	q.rho = a.rho;
	q.sig = c.smoke_m2_kg * opacity * m;
	q.ve = ve - V; q.V = V;
	q.fl = 0.6 * c.flame_len * dia * std::clamp(q.ve / std::max(ve, 1.0), 0.0, 1.0);   // (a missile nearly as fast as its exhaust leaves it where it is)
	 q.fr = c.flame_r * dia;
	q.M = m * q.ve;
	q.B = 9.81 * m * c.heat_J / (1005.0 * a.T);
	q.eps13 = std::cbrt(air_eps(len(wind), agl) * c.air_x);
	// the exhaust spread out to the air's pressure, still ~1800 K hot
	q.r0 = std::clamp(std::sqrt(std::max(mdot, 1e-3) / (3.14159265 * a.rho * a.T / 1800.0 * std::max(ve, 500.0))), 0.05, 3.0);
	plume_air(q, pos - wind * t);        // (in the air's own frame: the field drifts with the wind)
	return q;
}

// a burning wreck: what its fire and its fall put into the air
struct FireCfg {
	bool on = false;
	PlumeCfg p;                  // (how the air takes it from there: as a missile's trail)
	// a tumbling wreck neither burns nor falls evenly: its fuel comes out in surges as tanks and lines break open, its drag as it
	// turns its side or its edge to the air. Each x exp(this x smooth noise), over lengths of surge_len of the fire's width
	double surge = 0.9, surge_drag = 0.7, surge_len = 12;
	double burn = 0.054;         // kerosene burnt per m2 of fire and second in still air (kg; measured, big pool fires)
	double burn_wind = 0.15;     // ... and x (1 + this x wind (m/s) / the fire's width (m)) in a wind
	double area = 0.35;          // the fire's area with full tanks, of span x length
	double soot = 0.10;          // kg of soot per kg of kerosene burnt (measured: 0.04 .. 0.15, the bigger the fire the more)
	double soot_m2_kg = 8700;    // light stopped per kg of soot (measured: the same for nearly every fuel)
	double heat_J = 22e6;        // heat left in the air per kg burnt: 43 MJ, ~80 % of it burnt, a third of that radiated away
	double every_s = 0.2, merge_s = 30;   // a sample of its trail this often (s); drawn in pairs once this old (s; 0 = never)
	double flame_w = 10, flame_v = 0.5;   // its flames' length at 100 m/s, in the fire's widths, growing with speed to this power (0 widths: as long as kill.fire.s of its fall)
	double src = 0.4;            // the fire's radius as the smoke leaves it, of a disc of its area
	FireCfg() = default;
	explicit FireCfg(const Json& j) : p(j)
	{
		on = p.on;
		burn = std::clamp(j["burn_kg_m2_s"].d(burn), 0.0, 10.0);
		burn_wind = std::clamp(j["burn_wind"].d(burn_wind), 0.0, 10.0);
		area = std::clamp(j["area_x"].d(area), 0.0, 5.0);
		soot = std::clamp(j["soot_yield"].d(soot), 0.0, 1.0);
		soot_m2_kg = std::clamp(j["soot_m2_per_kg"].d(soot_m2_kg), 0.0, 1e5);
		heat_J = std::clamp(j["heat_mj_per_kg"].d(heat_J / 1e6), 0.0, 50.0) * 1e6;
		every_s = std::clamp(j["every_s"].d(every_s), 0.05, 1.0); merge_s = std::max(j["merge_s"].d(merge_s), 0.0);
		surge = std::clamp(j["surge"].d(surge), 0.0, 3.0); surge_drag = std::clamp(j["surge_drag"].d(surge_drag), 0.0, 3.0); surge_len = std::clamp(j["surge_length"].d(surge_len), 1.0, 200.0);
		flame_w = std::clamp(j["flame_widths"].d(flame_w), 0.0, 200.0); flame_v = std::clamp(j["flame_speed_power"].d(flame_v), 0.0, 1.0);
		src = std::clamp(j["source_x"].d(src), 0.05, 2.0);
	}
};
// the fuel it burns a second (kg/s): A the fire's area (m2), V the air past it (m/s)
inline double fire_burn(const FireCfg& c, double A, double V) { return c.burn * A * (1.0 + c.burn_wind * V / std::max(std::sqrt(std::max(A, 0.01)), 0.5)); }
// per metre fallen: A its fire's area, drag what the air holds it back with (N), smoke_x: the share of its smoke kept
// fallen: how far it has fallen (m), seed: the wreck's own (its surges; their average is 1)
inline PlumeLaid fire_lay(const FireCfg& c, double A, double drag, const V3& pos, double t, const V3& v, const V3& wind, double agl, double smoke_x = 1.0, double fallen = 0, double seed = 0)
{
	PlumeLaid q;
	const Air a = isa_air(pos.y);
	auto surge = [&](double k, double salt) {
		double n = 0, g[4];
		for (int o = 0; o < 2; o++) { gnoise_d(V3(fallen * double(1 << o) * 1.6 / (c.surge_len * std::sqrt(std::max(A, 1.0))) + 0.3, salt + 11.7 * o + 0.4, seed + 0.45), g); n += (o ? 1.2 : 2.2) * g[0]; }
		return std::exp(k * n - 0.2 * k * k);
	};
	if (c.surge_drag > 0) drag *= surge(c.surge_drag, 71.0);
	const double V = std::max(len(v - wind), 15.0), m = fire_burn(c, A, V) / V * (c.surge > 0 ? surge(c.surge, 3.0) : 1.0);
	q.rho = a.rho; q.V = V;
	q.sig = c.soot * c.soot_m2_kg * m * smoke_x;
	q.ve = -V;
	q.M = -std::max(drag, 0.0) / V;
	q.B = 9.81 * m * c.heat_J / (1005.0 * a.T);
	q.eps13 = std::cbrt(air_eps(len(wind), agl) * c.p.air_x);
	q.r0 = std::clamp(c.src * std::sqrt(std::max(A, 0.1) / 3.14159265), 0.2, 12.0);
	plume_air(q, pos - wind * t);
	return q;
}

struct PlumeNow { double r = 0, back = 0, rise = 0; V3 air; };   // its radius, how far it has gone backward and up, and with the air
// how far through the flame smoke of age s is (0 at the nozzle .. 1 out of it)
inline double plume_flame(const PlumeCfg& c, double s) { return s > 36.0 * c.flame_s ? 1.0 : 1.0 - std::exp(-std::max(s, 0.0) / c.flame_s); }   // (exactly 1 in a double by then)
// how much of its smoke shows: none while it burns; and it runs back through the flame, strung out over more length there
inline double plume_shows(const PlumeLaid& q, const PlumeCfg& c, double s)
{
	if (q.fl <= 0) return 1.0;
	const double k = plume_flame(c, s);
	return k * k * k * q.V / (q.V + q.fl / c.flame_s * (1.0 - k));
}
// its radius as it starts to spread: the nozzle's, then the flame's
inline double plume_start(const PlumeLaid& q, const PlumeCfg& c, double s) { return q.fr > q.r0 ? q.r0 + (q.fr - q.r0) * plume_flame(c, s) : q.r0; }
inline double plume_radius(const PlumeLaid& q, const PlumeCfg& c, double s, double* a_out = nullptr, double* b_out = nullptr, double* tt_out = nullptr, double* rs_out = nullptr)
{
	s = std::max(s, 0.0);
	const double k = 3.0 / (3.14159265358979 * q.rho), nt = std::min(c.brunt * s, 3.14159265358979);
	const double tt = c.brunt > 1e-6 ? (1.0 - std::cos(nt)) / (c.brunt * c.brunt) : 0.5 * s * s;   // t^2 / 2, till the air's stability stops it
	const double a = k * c.jet * std::fabs(q.M) * s, b = k * c.thermal * q.B * tt;
	if (a_out) { *a_out = a; *b_out = b; *tt_out = tt; }
	const double rs = plume_start(q, c, s), rb = std::cbrt(rs * rs * rs + a + b);
	if (rs_out) *rs_out = rs;
	const double r23 = std::cbrt(rb * rb) + (2.0 / 3.0) * c.turb * q.eps13 * s;
	return r23 * std::sqrt(r23);
}
inline PlumeNow plume_now(const PlumeLaid& q, const PlumeCfg& c, double s)
{
	PlumeNow n;
	s = std::max(s, 0.0);
	double a, b, tt, rs;
	n.r = plume_radius(q, c, s, &a, &b, &tt, &rs);
	const double cube = rs * rs * rs + a + b, area = 3.14159265358979 * q.rho * n.r * n.r;
	// (exact for a jet alone, a rising line alone, and a width that does not change)
	// (and between the first two - the push does its work early, before the heat has widened it - the geometric mean of what it
	// does in the width it ends up with and in a jet's alone)
	const double cj = rs * rs * rs + a, rj2 = std::cbrt(cj * cj);
	const double back = std::min(std::fabs(q.M) * s / std::sqrt(area * 3.14159265358979 * q.rho * rj2) * std::sqrt((1.0 + 2.0 * a / cube) * (1.0 + 2.0 * a / cj)), std::fabs(q.ve) * s);
	n.back = (q.M < 0 ? -back : back) + q.fl * plume_flame(c, s);
	n.rise = q.B * tt / area * (1.0 + 2.0 * b / cube);
	static const double L23[AIR_EDDIES] = {8.5499, 13.5721, 21.5443, 34.1995, 54.2884};   // air_eddy_m(k)^(2/3)
	for (int k = 0; k < AIR_EDDIES; k++) {   // an eddy of size L turns at (eps L)^(1/3), for L / that long
		const double L = air_eddy_m(k), w = q.eps13 / L23[k];
		const double wr = c.whole * n.r;
		n.air = n.air + q.air[k] * (3.0 * L * (1.0 - std::exp(-w * s)) * L * L / (L * L + wr * wr));
	}
	return n;
}

inline double plume_r2(const PlumeLaid& q, const PlumeCfg& c) { return q.r2 > 0 ? q.r2 : plume_radius(q, c, PLUME_LUMP_AGE); }

// the trail's own largest eddies at its place arc, for its radius now: x, y, z the way it is pushed (in radii), w its swelling
// (the octaves of length round eddy_len x r, sliding to longer ones as it grows; none finer than the samples can carry)
struct PlumeEddy { V3 off; double swell = 0; };
inline PlumeEddy plume_eddy(const PlumeLaid& q, const PlumeCfg& c, double r, uint64_t seed)
{
	PlumeEddy e;
	const double want = std::log2(std::max(std::max(c.eddy_len * r, 3.0 * q.seg), 1.0) / 2.0);
	double W = 0;
	auto h = [&](uint64_t k, uint64_t salt) {
		uint64_t x = (k + salt) * 0x9E3779B97F4A7C15ull ^ seed; x ^= x >> 33; x *= 0xff51afd7ed558ccdull; x ^= x >> 33; x *= 0xc4ceb9fe1a85ec53ull; x ^= x >> 33;
		return double(x >> 11) / double(1ull << 53) * 2.0 - 1.0;
	};
	for (int k = std::max(0, int(std::floor(want - 1.5))); k <= std::min(14, int(std::ceil(want + 1.5))); k++) {
		const double w = 1.0 - std::fabs(double(k) - want) / 1.5;
		if (w <= 0) continue;
		const double x = q.arc / (2.0 * double(1 << k)) * 2.0 + 0.37 * k, f = std::floor(x), t = x - f, u = t * t * (3.0 - 2.0 * t);   // (two random values a length)
		const uint64_t i = uint64_t(f);
		auto n = [&](uint64_t salt) { const uint64_t s = salt * 1000003ull + uint64_t(k) * 7919ull; return h(i, s) * (1.0 - u) + h(i + 1, s) * u; };
		e.off = e.off + V3(n(1), n(2), n(3)) * w;
		e.swell += n(4) * w;
		W += w * w;
	}
	if (W > 0) { const double g = 1.0 / std::sqrt(W); e.off = e.off * (g * c.eddy); e.swell *= g * c.eddy_swell; }
	return e;
}

}  // namespace mfx
