// missile_fx: a ground launch's cloud (the project lead 2026-12-17): "Motor ignition near the ground. This throws a
// large smoke cloud behind the missile. White exhaust mixes with grey and brown dust particles. Like rapidly expanding
// gasses being fired backwards from a static non moving missile. Instead of clipping through the ground or
// disappearing, make the launch smoke create vortices as it hits the ground and expands out from the site. This smoke
// should dissipate, and blanket the site."
//
// One cloud per missile launched near the ground (MFXM1 with the terrain round its launcher). Every puff is worked out
// from its own seed and its age - no state, the same at any frame rate:
//  - the jet: exhaust shed from the nozzle while the missile is still low, fired backwards along the launch line
//    (a narrow cone) at jet speed, slowing, swelling;
//  - the ground: where the jet's path meets the terrain it turns outward along it in every direction (most along the
//    jet's own heading), slowing as it spreads (tau_s); dust is picked up there - grey and brown puffs that start at
//    the strike and roll out with the exhaust;
//  - the vortices: each puff at the spreading front turns round a horizontal ring - forward along the ground, up, back
//    over the top - while the front still moves (the roll dies with the spreading);
//  - the blanket: then it settles low and wide, flattening, drifting downwind and thinning over life_s. Nothing goes
//    under the ground: a puff's centre stays at least its own half-height above the terrain under it.
#pragma once
#include "impacts_sim.hpp"
#include "wake.hpp"   // (smooth01)

namespace mfx {

struct LaunchCfg {
	bool on = true;
	double near_m = 40.0;        // a launch counts as from the ground when the nozzle starts this close to it (m)
	double jet_s = 1.2;          // the motor sheds the cloud's exhaust over its first this-many seconds (low, slow)
	double jet_speed = 70.0;     // exhaust speed out of the nozzle (m/s), slowing over jet_tau
	double jet_tau = 0.6;
	double cone = 0.22;          // the jet's spread (rad)
	int n_exh = 34, n_dust = 22; // puffs
	double spread_ms = 26.0;     // speed along the ground after the strike (m/s), slowing over tau_s
	double tau_s = 2.2;
	double roll_m = 4.0;         // the vortex roll's radius at the front (m)
	double roll_s = 5.0;         // the roll dies over this long after the strike
	double r0 = 1.6, grow = 3.2, max_m = 22.0;   // puff radius: r0 + grow * sqrt(age), at most max_m
	double flat = 0.45;          // the blanket's height / width once settled
	double settle_s = 8.0;       // how long it takes to settle into the blanket
	double life_s = 70.0;        // and to thin away
	double fade_from = 0.6;      // the fade starts at this share of its life (with the missile's own trail: they read as one)
	// (the project lead 2026-12-18: "it needs to dissipate to 1/8th the amount over 10 seconds, and it needs to stop
	// 'rotating' over that time too")
	double decay_8x_s = 10.0;    // its smoke falls to 1/8 in this long (exponential)
	// the dust's own (the project lead 2026-12-18: "now make the dust cloud linger longer"); <= 0: as the exhaust
	double dust_life_s = -1, dust_decay_8x_s = -1;
	double life_of(bool dust) const { return dust && dust_life_s > 0 ? dust_life_s : life_s; }
	double decay_of(bool dust) const { return dust && dust_decay_8x_s > 0 ? dust_decay_8x_s : decay_8x_s; }
	double life_max() const { return std::max(life_s, dust_life_s); }
	double turn_s = 3.0;         // its billows' turning winds down over about this long, then stops
	double dens = 0.55;          // a puff's density (1/m) at r0
	double dust_x = 1.25;        // dust's density against the exhaust's (the project lead 2026-12-18: "turn the smoke from the launch down a bunch and instead add more dust")
	double exh_alb = 0.80;       // white exhaust
	V3 dust_brown = V3(0.42, 0.37, 0.30), dust_grey = V3(0.46, 0.45, 0.44);
	double rise_ms = 0.35;       // the warm exhaust's slow lift once settled (m/s)
	double creep_ms = 1.2;       // after the rush it keeps spreading, slowly (m/s) - never a pocket that just sits
	double thin_pow = 2.2;       // how fast it thins as it grows: density x (r0 / r)^thin_pow
	// (the project lead 2026-12-17: "the rocket motor pushes all the exhaust back, but then when the motor is clear the
	// smoke dissipates in all directions, vorticing up at the edges because it's hot. As it cools the vortices slow and
	// stop and the smoke dissipates")
	// (the project lead 2026-12-18: the SA-11's cloud should "roll out low, trace along the ground, vortex back up around
	// the outer edges, and then dissipate"): the inner sheet's share of the vortex roll and of the hot lift (1 / 0.2 = as
	// before; 0 = it stays on the ground), where the edge starts and is full (the puff's spread speed / spread_ms), and
	// how fast a puff flattens onto the ground once it has struck it (s; < 0 = over settle_s, as before)
	double inner_roll = 1.0, inner_lift = 0.2, edge_from = 0.6, edge_full = 1.2, hug_s = -1;
	double jet_bias = 0.3;       // how much the spread follows the jet's heading (0 = every way alike)
	double hot_rise_ms = 3.0;    // the hot edge's lift (m/s, the fastest-spreading puffs most), dying as it cools...
	double cool_s = 4.0;         // ...over this long; the vortex roll stops with it
	double hot_glow = 1.5;       // fresh exhaust's own glow (its first quarter second)
	// (the project lead 2026-12-17: "include kicked up dust (brown) and flying chunks of particles, dirt grass, etc from
	// behind the site. a small emissive embers from behind the launch would be cool")
	int n_chunks = 40, n_embers = 24;
	double chunk_ms = 18.0;      // how fast the blast throws them (m/s), back and out from the strike, and up
	double chunk_m = 0.25;       // a chunk's size (m)
	V3 dirt = V3(0.22, 0.17, 0.12), grass = V3(0.20, 0.27, 0.10);
	double ember_glow = 6.0, ember_life = 1.6, ember_m = 0.06;
	// its size from the missile's (the project lead 2026-12-18: "adjust the launch cloud size to the size of the launcher.
	// a manpads shouldn't have the same cloud as a buk"): the cloud as tuned is a missile ref_diam_m across (the SA-11's);
	// another is k = (its diameter / ref_diam_m)^exp, clamped to [k_min, k_max] (no diameter known: 1)
	double ref_diam = 0.40, k_exp = 1.0, k_min = 0.15, k_max = 2.5;
	// one site's clouds (the project lead 2026-12-18: "when multiple missiles have launched from a single site, we clamp
	// the amount of smoke that lingers, but keep the duration ... the effect should not be noticeable to the player, no
	// pop in"): clouds launched within site_m of each other are one site; the newest site_full stay whole, each older one
	// keeps site_keep of its puffs for every further newer cloud, its other puffs fading out one by one (each over about
	// site_band / (1 - site_keep) x site_fade_s) as the newer cloud comes in over site_fade_s. Every cloud lives as long as
	// before; the ones left keep their full density (core.cpp launch_site_keep)
	// wind (the project lead 2026-12-18): the cloud fades as if older by 1 + surface wind / wind_fade_ref_ms (at most
	// wind_fade_max_x; 0 = off), and each puff drifts off the wind's line by up to wind_scatter_deg_per_ms x the wind
	// (at most wind_scatter_max_deg): "surface level wind should increase the variation in the smoke direction"
	double wfade_ref = 0, wfade_max = 3, wscat_per = 0, wscat_max = 50;
	// the dust (the project lead 2026-12-18: "the dust should linger around the site more. make it heavier and smear more
	// along the path of the wind"): it drifts at dust_drift_x of the wind, each puff its own share (most near the site, a
	// few carried far: smeared along the wind's path), stretched along the wind by 1 + dust_smear_per_ms x the wind as it
	// ages; the wind's extra fading dust_fade_x as strong as on the exhaust; lifted dust_lift_x as much by the hot gas
	double dust_drift_x = 1.0, dust_smear = 0, dust_wfade_x = 1.0, dust_lift_x = 0.6;
	// the blast kicking the dust up (the project lead 2026-12-18: "get kicked up higher"): each dust puff is thrown up
	// kick_lo .. hi m (the slow inner dust near the blast the most) over about kick_s, then sinks back over sink_s (heavy
	// dust); while up it stays rounder (round: 0 = as flat as the blanket, 1 = round). 0 m = off
	double kick_lo = 0, kick_hi = 0, kick_s = 1.0, kick_sink_s = 20.0, kick_round = 0.7;
	// (the project lead 2026-12-18: the dust "should also not leave a ring in the middle as it traverses the ground with
	// wind. it perfectly holds its shape"): its spread speeds drawn as u^dust_fill_pow (0.7 = as the exhaust; higher =
	// more slow puffs, the middle filled)
	double dust_fill_pow = 0.7;
	bool site_on = true;
	double site_m = 150, site_keep = 0.3, site_fade_s = 8, site_band = 0.25;
	int site_full = 2;
	double size_k(double diam) const { return diam > 0 ? std::clamp(std::pow(diam / ref_diam, k_exp), k_min, k_max) : 1.0; }
	// this cloud's settings at size k: lengths and speeds x k, times x sqrt(k) (a small cloud clears sooner, never just
	// blinks out), puffs and pieces x sqrt(k) (at least a few), a small cloud's puffs denser by 1 / sqrt(k) - a MANPADS'
	// puff stays a white puff, not a see-through wisp
	LaunchCfg scaled(double k) const
	{
		LaunchCfg c = *this;
		if (!(k > 0) || std::fabs(k - 1.0) < 1e-9) return c;
		const double q = std::sqrt(k);
		c.jet_speed *= k; c.spread_ms *= k; c.creep_ms *= k; c.roll_m *= k; c.r0 *= k; c.grow *= k; c.max_m *= k;
		c.kick_lo *= k; c.kick_hi *= k; c.kick_s *= q; c.kick_sink_s *= q;
		c.chunk_m *= k; c.hot_rise_ms *= q; c.rise_ms *= q; c.chunk_ms *= q;
		if (c.hug_s > 0) c.hug_s *= q; c.jet_s *= q; c.jet_tau *= q; c.tau_s *= q; c.roll_s *= q; c.settle_s *= q; c.life_s *= q; c.decay_8x_s *= q; if (c.dust_life_s > 0) c.dust_life_s *= q; if (c.dust_decay_8x_s > 0) c.dust_decay_8x_s *= q; c.turn_s *= q; c.cool_s *= q;
		c.dens /= q;
		auto n = [&](int x) { return x <= 0 ? 0 : std::max(std::min(x, 4), int(std::lround(x * q))); };
		c.n_exh = n(n_exh); c.n_dust = n(n_dust); c.n_chunks = n(n_chunks); c.n_embers = n(n_embers);
		return c;
	}
	static constexpr int CFG_SLOT = 5;
	explicit LaunchCfg(const Json& cfg)
	{
		const Json& c = cfg["launch_cloud"];
		if (c.type != Json::Obj) { on = false; return; }
		on = c["enabled"].type == Json::Null ? true : c["enabled"].b;
		near_m = c["near_ground_m"].d(near_m);
		jet_s = std::max(0.1, c["jet_s"].d(jet_s));
		jet_speed = std::max(1.0, c["jet_speed_ms"].d(jet_speed));
		jet_tau = std::max(0.05, c["jet_tau_s"].d(jet_tau));
		cone = std::clamp(c["cone_rad"].d(cone), 0.0, 1.2);
		n_exh = std::clamp(int(c["exhaust_puffs"].d(n_exh)), 0, 200);
		n_dust = std::clamp(int(c["dust_puffs"].d(n_dust)), 0, 200);
		spread_ms = std::max(0.0, c["spread_ms"].d(spread_ms));
		tau_s = std::max(0.1, c["spread_tau_s"].d(tau_s));
		roll_m = std::max(0.0, c["roll_m"].d(roll_m));
		roll_s = std::max(0.1, c["roll_s"].d(roll_s));
		r0 = std::max(0.2, c["r0_m"].d(r0));
		grow = std::max(0.0, c["grow"].d(grow));
		max_m = std::max(r0, c["max_m"].d(max_m));
		flat = std::clamp(c["flat"].d(flat), 0.1, 1.0);
		settle_s = std::max(0.5, c["settle_s"].d(settle_s));
		life_s = std::max(2.0, c["life_s"].d(life_s));
		fade_from = std::clamp(c["fade_from"].d(fade_from), 0.0, 0.95);
		decay_8x_s = std::max(0.5, c["decay_8x_s"].d(decay_8x_s));
		dust_life_s = c["dust_life_s"].d(dust_life_s); if (dust_life_s > 0) dust_life_s = std::max(2.0, dust_life_s);
		dust_decay_8x_s = c["dust_decay_8x_s"].d(dust_decay_8x_s); if (dust_decay_8x_s > 0) dust_decay_8x_s = std::max(0.5, dust_decay_8x_s);
		turn_s = std::max(0.1, c["turn_s"].d(turn_s));
		dens = std::max(0.0, c["density"].d(dens));
		dust_x = std::max(0.0, c["dust_density_x"].d(dust_x));
		exh_alb = std::clamp(c["exhaust_albedo"].d(exh_alb), 0.0, 1.0);
		const Json& b = c["dust_brown"];
		if (b.type == Json::Arr && b.arr.size() >= 3) dust_brown = V3(b[0].d(), b[1].d(), b[2].d());
		const Json& g = c["dust_grey"];
		if (g.type == Json::Arr && g.arr.size() >= 3) dust_grey = V3(g[0].d(), g[1].d(), g[2].d());
		rise_ms = c["rise_ms"].d(rise_ms);
		creep_ms = std::max(0.0, c["creep_ms"].d(creep_ms));
		thin_pow = std::clamp(c["thin_pow"].d(thin_pow), 0.5, 4.0);
		jet_bias = std::clamp(c["jet_bias"].d(jet_bias), 0.0, 1.0);
		hot_rise_ms = std::max(0.0, c["hot_rise_ms"].d(hot_rise_ms));
		cool_s = std::max(0.1, c["cool_s"].d(cool_s));
		hot_glow = std::max(0.0, c["hot_glow"].d(hot_glow));
		inner_roll = std::clamp(c["inner_roll"].d(inner_roll), 0.0, 1.0);
		inner_lift = std::clamp(c["inner_lift"].d(inner_lift), 0.0, 2.0);
		edge_from = std::max(0.0, c["edge_from"].d(edge_from));
		edge_full = std::max(edge_from + 0.01, c["edge_full"].d(edge_full));
		hug_s = c["hug_s"].d(hug_s);
		{
			const Json& kk = c["dust_kick"];
			kick_lo = std::clamp(kk["m"].lo(kick_lo), 0.0, 500.0); kick_hi = std::clamp(kk["m"].hi(kick_hi), kick_lo, 500.0);
			kick_s = std::clamp(kk["s"].d(kick_s), 0.05, 30.0);
			kick_sink_s = std::clamp(kk["sink_s"].d(kick_sink_s), 0.5, 600.0);
			kick_round = std::clamp(kk["round"].d(kick_round), 0.0, 1.0);
		}
		{
			const Json& w = c["wind"];
			wfade_ref = std::max(0.0, w["fade_ref_ms"].d(0.0)); wfade_max = std::max(1.0, w["fade_max_x"].d(wfade_max));
			wscat_per = std::max(0.0, w["scatter_deg_per_ms"].d(0.0)); wscat_max = std::clamp(w["scatter_max_deg"].d(wscat_max), 0.0, 180.0);
			dust_drift_x = std::clamp(w["dust_drift_x"].d(dust_drift_x), 0.0, 2.0);
			dust_smear = std::max(0.0, w["dust_smear_per_ms"].d(0.0));
			dust_wfade_x = std::clamp(w["dust_fade_x"].d(dust_wfade_x), 0.0, 1.0);
			dust_lift_x = std::clamp(w["dust_lift_x"].d(dust_lift_x), 0.0, 2.0);
			dust_fill_pow = std::clamp(w["dust_fill_pow"].d(dust_fill_pow), 0.2, 4.0);
		}
		const Json& st = c["site"];
		if (st.type == Json::Obj) {
			site_on = st["enabled"].type == Json::Null ? true : st["enabled"].b;
			site_m = std::max(1.0, st["radius_m"].d(site_m));
			site_full = std::clamp(int(st["full"].d(site_full)), 1, 64);
			site_keep = std::clamp(st["keep"].d(site_keep), 0.0, 1.0);
			site_fade_s = std::max(0.1, st["fade_s"].d(site_fade_s));
			site_band = std::clamp(st["band"].d(site_band), 0.02, 0.9);
		}
		const Json& sz = c["size_from_diam"];
		if (sz.type == Json::Obj) {
			ref_diam = std::max(0.01, sz["ref_m"].d(ref_diam));
			k_exp = std::clamp(sz["exp"].d(k_exp), 0.0, 3.0);
			k_min = std::clamp(sz["min"].d(k_min), 0.01, 1.0);
			k_max = std::max(k_min, sz["max"].d(k_max));
		}
		const Json& ch = c["chunks"];
		n_chunks = std::clamp(int(ch["count"].d(n_chunks)), 0, 300);
		chunk_ms = std::max(0.0, ch["speed_ms"].d(chunk_ms));
		chunk_m = std::clamp(ch["size_m"].d(chunk_m), 0.02, 3.0);
		const Json& em = c["embers"];
		n_embers = std::clamp(int(em["count"].d(n_embers)), 0, 300);
		ember_glow = std::max(0.0, em["glow"].d(ember_glow));
		ember_life = std::max(0.1, em["life_s"].d(ember_life));
		ember_m = std::clamp(em["size_m"].d(ember_m), 0.01, 1.0);
	}
};

struct LaunchCloud {
	uint64_t id = 0, seed = 1;
	double t0 = 0;               // the launch (model time)
	V3 p0;                       // the nozzle at launch
	V3 u = V3(0, 1, 0);          // the launch line (the way the missile goes)
	double acc = 60.0;           // the missile's early acceleration along u (m/s^2), from its first packets
	double k = 1.0;              // its size (LaunchCfg::size_k of the missile's diameter): draw with LaunchCfg::scaled(k)
	double keep = 1.0;           // the share of its puffs drawn this frame (newer clouds at its site: core.cpp launch_site_keep)
	V3 wind;
	ShotIn::Ground ground;
	double gy(double x, double z) const { return ground.known() ? ground.at(x, z) : p0.y - 3.0; }
	double end_t(const LaunchCfg& c) const { return t0 + c.life_max() + 2.0; }
};

namespace launch_detail {
inline uint64_t mix(uint64_t k)
{
	k += 0x632BE59BD9B4E019ull; k = (k ^ (k >> 30)) * 0xBF58476D1CE4E5B9ull; k = (k ^ (k >> 27)) * 0x94D049BB133111EBull; return k ^ (k >> 31);
}
inline double u01(uint64_t h, int k) { return double((mix(h + uint64_t(k) * 0x9E3779B97F4A7C15ull) >> 11) & 0xFFFFF) / double(0xFFFFF); }
}

// one puff at time `now`: false = not there (not shed yet, or gone)
struct LaunchPuff { V3 c, ax[3], sig; double rho; V3 alb, em; double churn; uint32_t key; };
inline bool launch_puff(const LaunchCloud& C, int i, double now, const LaunchCfg& c, LaunchPuff& out)
{
	using namespace launch_detail;
	const bool dust = i >= c.n_exh;
	const uint64_t h = mix(C.seed * 0x9E3779B97F4A7C15ull + uint64_t(i) * 7919u + 11u);
	const V3 up(0, 1, 0);
	// the jet's direction: back down the launch line, in a cone
	const V3 back = norm(V3() - C.u);
	const V3 a0 = norm(std::fabs(back.y) < 0.9 ? cross(back, up) : cross(back, V3(1, 0, 0))), a1 = cross(back, a0);
	const double ang = 6.2832 * u01(h, 0), cr = c.cone * std::sqrt(u01(h, 1));
	const V3 d = norm(back + (a0 * std::cos(ang) + a1 * std::sin(ang)) * std::tan(cr));
	// shed at te after the launch, from the nozzle where the missile was then
	// (shed evenly through the ignition - the cloud builds as the gas comes out, the project lead 2026-12-18: "it just
	// appears - it's not like hot gas makes it such")
	const double te = c.jet_s * (dust ? 0.15 + 0.6 * u01(h, 2) : u01(h, 2));
	const V3 e = C.p0 + C.u * (0.5 * C.acc * te * te);
	const double a = now - C.t0 - te;   // this puff's age
	const double life = c.life_of(dust);
	if (a < 0 || a > life) return false;
	// along the jet: x(t) = V tau (1 - exp(-t/tau)); where its path meets the ground (or never: a level jet)
	const double vj = c.jet_speed * (0.8 + 0.4 * u01(h, 3));
	auto jet_x = [&](double t) { return vj * c.jet_tau * (1.0 - std::exp(-t / c.jet_tau)); };
	const double reach = vj * c.jet_tau;   // as far as the jet goes
	// the strike: step along the path to the first point under the terrain (a few metres apart is plenty)
	double s_hit = -1;
	{
		const int N = 40;
		double prev = e.y - C.gy(e.x, e.z);
		for (int k = 1; k <= N; k++) {
			const double s = reach * double(k) / N;
			const V3 q = e + d * s;
			const double ab = q.y - C.gy(q.x, q.z);
			if (ab <= 0) { s_hit = reach * (double(k - 1) + prev / std::max(prev - ab, 1e-6)) / N; break; }
			prev = ab;
		}
	}
	// when the jet gets there (jet_x(t) = s_hit)
	double t_hit = -1;
	if (s_hit >= 0 && s_hit < reach * 0.999) t_hit = -c.jet_tau * std::log(1.0 - s_hit / reach);
	V3 wind(C.wind.x, 0.0, C.wind.z);
	if (c.wscat_per > 0) {   // (its own way off the wind's line, more in a stronger wind)
		const double sc = std::min(c.wscat_per * len(wind), c.wscat_max) * 0.017453 * (2.0 * u01(h, 13) - 1.0), cs = std::cos(sc), sn = std::sin(sc);
		wind = V3(wind.x * cs - wind.z * sn, 0.0, wind.x * sn + wind.z * cs) * (0.75 + 0.5 * u01(h, 14));
	}
	double wk = c.wfade_ref > 0 ? std::min(1.0 + len(V3(C.wind.x, 0.0, C.wind.z)) / c.wfade_ref, c.wfade_max) : 1.0;   // (fading faster in a wind)
	if (dust) wk = 1.0 + (wk - 1.0) * c.dust_wfade_x;   // (heavy dust: less)
	const double wspd = len(V3(C.wind.x, 0.0, C.wind.z));
	const double sz_k = 0.8 + 0.4 * u01(h, 4);
	// (the project lead 2026-12-18: "I don't want a suddenly appearing puff, i want a rapid expansion of hot gas, that
	// interacts with the ground and expands and cools"): every puff leaves the nozzle small and swells with the way the
	// gas has come - along the jet, then out along the ground - and a little more with its age
	const double r_noz = 0.4 * c.r0 * sz_k;
	double r = r_noz;
	double travelled = 0;
	V3 pos;
	double settle = 0, roll_k = 0, edge_w = 0, kick_w = 0;
	V3 radial(1, 0, 0);
	const bool struck = t_hit >= 0;
	if (!struck) return false;   // shed too high for the jet to reach the ground: the missile's own trail is the smoke there
	if (a < t_hit) {
		if (dust) return false;          // dust starts at the strike
		pos = e + d * jet_x(a);          // still in the jet
		travelled = jet_x(a);
	} else {
		// along the ground from the strike: mostly the way the jet was heading, some every way
		const V3 H = e + d * s_hit;
		const V3 dh(d.x, 0.0, d.z);
		const double dl = len(dh);
		const double az = 6.2832 * u01(h, 5);
		const V3 any(std::cos(az), 0.0, std::sin(az));
		// (the project lead 2026-12-18: a launcher at 20 degrees throws its smoke back, not round; only one firing straight
		// up - an S-300 - makes a ring): how much the spread follows the jet goes with how level the jet is
		const double bias = dl > 0.02 ? c.jet_bias * std::min(1.0, dl) : 0.0;
		radial = norm(any * (1.0 - bias) + (dl > 1e-6 ? dh / dl : any) * bias + any * 1e-3);
		const double ta = a - t_hit;
		// (every distance out, the middle too: one sheet, not a ring of separate clumps - the project lead 2026-12-18)
		const double along = dl > 1e-6 ? dot(radial, dh / dl) : 0.0;   // -1 forward .. 1 the jet's way
		const double v0 = c.spread_ms * (0.12 + 1.25 * std::pow(u01(h, 6), dust ? c.dust_fill_pow : 0.7)) * (dust ? 0.85 : 1.0) * std::max(0.15, 1.0 + 0.9 * bias * along);
		// the rush (v0, slowing over tau_s), then a slow creep outward that never stops: the cloud keeps spreading
		const double R = v0 * c.tau_s * (1.0 - std::exp(-ta / c.tau_s)) + c.creep_ms * (0.6 + 0.8 * u01(h, 11)) * std::max(0.0, ta - c.tau_s);
		const double drift = ta - 4.0 * (1.0 - std::exp(-ta / 4.0));   // picking up the wind
		// (heavy dust: carried at its own share of the wind - most stay near the site, a few go far: a smear along it)
		const double dk = dust ? c.dust_drift_x * (0.12 + 0.88 * u01(h, 15) * u01(h, 15)) : 1.0;
		pos = V3(H.x, 0.0, H.z) + radial * R + wind * (drift * dk);
		travelled = s_hit + R;
		// the vortex roll at the front: round a horizontal ring, forward along the ground, up, back over the top
		roll_k = std::exp(-ta / std::min(c.roll_s, c.cool_s));   // (the roll stops as it cools)
		// (the edge - the fastest-spreading puffs - curls up like rising hot air: its vortex ring grows and lifts while
		// hot, the project lead 2026-12-18; the slow inner smoke stays low)
		const double edge = smooth01(c.edge_from, c.edge_full, v0 / std::max(c.spread_ms, 1e-3));
		edge_w = edge;
		const double rr = c.roll_m * (0.6 + 0.8 * u01(h, 7)) * smooth01(0.0, 0.6, ta) * (1.0 + 1.5 * edge * (1.0 - std::exp(-ta / c.cool_s))) *
		                  (c.inner_roll + (1.0 - c.inner_roll) * edge);   // (the inner sheet: its share of the roll)
		const double turned = rr > 0.1 ? (v0 * c.tau_s * (1.0 - std::exp(-ta / c.tau_s))) / rr : 0.0;   // the front's travel / the roll's radius
		const double ph = 1.2 * (u01(h, 8) - 0.5) + turned;   // (the front rolls together: a shared phase, a little scatter)
		pos = pos + (radial * std::cos(ph) + up * std::sin(ph)) * (rr * roll_k);
		settle = smooth01(0.0, c.hug_s >= 0 ? std::max(c.hug_s, 0.05) : c.settle_s, ta);
		// its height: riding the roll near the ground, then the blanket; the warm exhaust lifts a little later on
		const double gy = C.gy(pos.x, pos.z);
		const double lift = dust ? 0.0 : c.rise_ms * std::max(0.0, ta - c.settle_s * 0.5) * (0.5 + u01(h, 9));
		// the hot edge curling up: buoyant while hot, the fastest-spreading (the edge) most, stopping as it cools
		const double hot = c.hot_rise_ms * (c.inner_lift + 1.6 * edge) * c.cool_s * (1.0 - std::exp(-ta / c.cool_s)) * (dust ? c.dust_lift_x : 1.0);
		// the blast kicking it up: thrown up fast, sinking back slowly (the inner dust, near the blast, highest)
		double kick = 0;
		if (dust && c.kick_hi > 0) {
			const double K = (c.kick_lo + (c.kick_hi - c.kick_lo) * u01(h, 16)) * (0.55 + 0.45 * (1.0 - edge));
			kick = K * (1.0 - std::exp(-ta / c.kick_s)) * std::exp(-ta / c.kick_sink_s);
			kick_w = c.kick_round * std::clamp(kick / std::max(0.5 * K, 0.5), 0.0, 1.0);
		}
		pos.y = gy + (rr * roll_k) * (1.0 + std::sin(ph)) + lift + hot + kick;
	}
	// its shape: round in the jet, flattening into the blanket; out on the ground at least a third as big as its distance
	// from the strike and stretched round the ring, so neighbours run together into one rolling front
	const double Rh = struck && a >= t_hit ? len(V3(pos.x - (e + d * s_hit).x, 0.0, pos.z - (e + d * s_hit).z)) : 0.0;
	r = std::min(r_noz + 0.32 * travelled + 0.5 * c.grow * std::sqrt(std::max(a, 0.0)) * sz_k, c.max_m);
	(void)Rh;
	double fl = 1.0 - (1.0 - c.flat) * settle * (1.0 - 0.6 * edge_w);   // (the curling edge stays rounder than the sheet on the ground)
	fl = fl + (1.0 - fl) * kick_w;   // (kicked up: rounder while it is up)
	const double arc = std::clamp(1.0 + 0.6 * Rh / std::max(r, 0.5), 1.0, 3.0);
	V3 sig(r, r * fl, r * arc);
	{   // never under the ground: its centre at least its half-height above the terrain under it
		const double gy = C.gy(pos.x, pos.z);
		pos.y = std::max(pos.y, gy + 0.55 * sig.y);
	}
	V3 ax0 = radial, ax1 = up, ax2 = norm(cross(radial, up));
	double smear_k = 1.0;   // (dust stretched along the wind: the same dust, thinner)
	if (dust && c.dust_smear > 0 && wspd > 0.5 && a > 0) {   // (smeared along the wind as it ages)
		const V3 wd(C.wind.x / wspd, 0.0, C.wind.z / wspd);
		const double sm = 1.0 + c.dust_smear * wspd * (1.0 - std::exp(-a / 8.0));
		ax0 = wd; ax2 = norm(cross(wd, up));
		sig = V3(r * sm, sig.y, sig.z);
		smear_k = sm;
	}
	// how much smoke: fading in fast, thinning as it spreads (its smoke shared over a bigger puff), gone by life_s
	// (dust is picked up as the front passes: fading in over 0.4 s of its own)
	const double fin = dust ? smooth01(0.0, 0.5, a - std::max(t_hit, 0.0)) : smooth01(0.0, 0.3, a), fout = 1.0 - smooth01(c.fade_from * life, life, a * wk);
	const double spread = std::min((c.r0 * sz_k) / r, 1.2);   // (small and young: denser; spread out: thin)
	double rho = (C.keep >= 1.0 ? 1.0 : [&] {   // (thinned by newer clouds at its site: this puff's turn in a fixed order)
		const double r = u01(h, 12) * (1.0 - c.site_band);
		return smooth01(r, r + c.site_band, C.keep);
	}()) * c.dens * fin * fout * std::exp(-2.0794 * a * wk / c.decay_of(dust))   /* (ln 8: 1/8 over decay_8x_s) */ * std::pow(spread, c.thin_pow) * (1.0 / std::max(fl, 0.3)) * (dust ? c.dust_x : 1.0) / smear_k;
	(void)roll_k;
	// its colour: white exhaust; dust from brown to grey
	if (dust) {
		const double m = u01(h, 10);
		out.alb = c.dust_brown * (1.0 - m) + c.dust_grey * m;
	} else {
		const double g = c.exh_alb * (0.92 + 0.08 * u01(h, 10));
		out.alb = V3(g, g, g * 0.99);
	}
	// hot: fresh exhaust glows a little (its first quarter second), then it is smoke cooling
	out.em = dust ? V3() : V3(1.0, 0.55, 0.22) * (c.hot_glow * std::exp(-a / 0.25) * std::min(1.0, rho * r * 2.0));
	out.c = pos; out.ax[0] = ax0; out.ax[1] = ax1; out.ax[2] = ax2; out.sig = sig; out.rho = rho;
	out.churn = 0.9 * c.turn_s * (1.0 - std::exp(-a / c.turn_s));   // (turning, winding down to a stop)
	out.key = uint32_t(C.seed) * 31u + 60000u + uint32_t(i);
	return rho * r >= 5e-4;
}

inline void launch_primitives(const LaunchCloud& C, double now, const LaunchCfg& c, const Light& L, Prims& P, bool noise)
{
	if (!c.on || now < C.t0 || now > C.end_t(c)) return;
	const int n = c.n_exh + c.n_dust;
	for (int i = 0; i < n; i++) {
		LaunchPuff q;
		if (!launch_puff(C, i, now, c, q)) continue;
		Blob B;
		B.c = q.c;
		make_M(q.ax, q.sig, B.M);
		B.rho = q.rho;
		B.alb = q.alb;
		B.em = q.em;
		B.col = L.lit(B.alb);
		if (noise) { B.seed = double(launch_detail::mix(C.seed + uint64_t(i)) % 4096); B.churn = q.churn; }
		B.key = q.key;
		B.slot = uint32_t(i);
		P.blobs.push_back(B);
	}
}

// the blast's flying bits: chunks of dirt and turf thrown up from where the jet strikes behind the launcher, flying
// ballistically (a little drag), landing and lying a moment; and small glowing embers thrown back with the blast, burning
// out in flight. Each from its own seed and age.
// cam, px_angle: the camera and one pixel's angle - a chunk under a pixel fades with its size instead of being
// widened into a dot (the project lead 2026-12-18: "they should be pixel, almost sub pixel size at altitude")
inline void launch_debris(const LaunchCloud& C, double now, const LaunchCfg& c, const Light& L, Prims& P, const V3& cam = V3(), double px_angle = 0.0)
{
	using namespace launch_detail;
	const double age = now - C.t0;
	if (age < 0 || age > 12.0) return;
	// where the jet's axis strikes the ground (stepped as launch_puff does); the jet back down the launch line
	const V3 back = norm(V3() - C.u);
	V3 H = C.p0;
	{
		double prev = C.p0.y - C.gy(C.p0.x, C.p0.z);
		for (int k = 1; k <= 60; k++) {
			const V3 q = C.p0 + back * (double(k) * 1.0);
			const double ab = q.y - C.gy(q.x, q.z);
			if (ab <= 0) { H = C.p0 + back * (double(k - 1) + prev / std::max(prev - ab, 1e-6)); break; }
			prev = ab; H = q;
		}
		H.y = C.gy(H.x, H.z);
	}
	const V3 bh = norm(V3(back.x, 0.0, back.z) + V3(1e-4, 0, 0));
	// (the project lead 2026-12-18: the dirt "need[s] to get kicked up when the rocket motor ignites, not when it's
	// launched" - an S-300's motor lights 19 m up): thrown once the blast has got down to the ground - the jet's travel
	// from the nozzle (x(t) = V tau (1 - e^-t/tau), as launch_puff's); out of its reach: no dirt
	double t_reach = 0;
	{
		const double d = len(H - C.p0), reach = c.jet_speed * c.jet_tau;
		if (d >= 0.999 * reach) return;
		t_reach = -c.jet_tau * std::log(1.0 - d / reach);
	}
	const double g = 9.81, k_drag = 0.35;
	auto fly = [&](const V3& v0, double t, V3& p, bool& landed, double& t_land) {
		// x(t) = v0 (1 - e^-kt) / k, gravity on top (a simple drag); stop at the ground
		const double e = (1.0 - std::exp(-k_drag * t)) / k_drag;
		p = H + V3(v0.x * e, v0.y * e - 0.5 * g * t * t, v0.z * e) + V3(0, 0.3, 0);
		landed = false; t_land = 1e9;
		const double gy = C.gy(p.x, p.z);
		if (p.y <= gy) {   // landed: where it first came down (stepped back)
			double lo = 0, hi = t;
			for (int i = 0; i < 20; i++) { const double m = 0.5 * (lo + hi); const double em = (1.0 - std::exp(-k_drag * m)) / k_drag;
				const V3 pm = H + V3(v0.x * em, v0.y * em - 0.5 * g * m * m, v0.z * em) + V3(0, 0.3, 0); if (pm.y > C.gy(pm.x, pm.z)) lo = m; else hi = m; }
			const double el = (1.0 - std::exp(-k_drag * lo)) / k_drag;
			p = H + V3(v0.x * el, v0.y * el - 0.5 * g * lo * lo, v0.z * el) + V3(0, 0.3, 0);
			p.y = C.gy(p.x, p.z);
			landed = true; t_land = lo;
		}
	};
	for (int i = 0; i < c.n_chunks; i++) {
		const uint64_t h = mix(C.seed * 31u + uint64_t(i) * 104729u + 7u);
		const double te = t_reach + 0.5 * c.jet_s * u01(h, 0);   // thrown while the blast is on the ground
		const double t = age - te;
		if (t < 0) continue;
		const double az = 6.2832 * u01(h, 1);
		const V3 side(std::cos(az), 0.0, std::sin(az));
		const V3 out = norm(bh * 1.4 + side);   // back and out
		const double loft = u01(h, 7) < 0.25 ? 1.8 + 0.6 * u01(h, 8) : 1.0;   // (a quarter thrown high: the project lead 2026-12-18)
		const V3 v0 = out * (c.chunk_ms * (0.4 + 0.8 * u01(h, 2)) / std::sqrt(loft)) + V3(0, c.chunk_ms * (0.3 + 0.7 * u01(h, 3)) * loft, 0);
		V3 p; bool landed; double tl;
		fly(v0, t, p, landed, tl);
		const double lie = landed ? t - tl : 0.0;
		if (lie > 3.0) continue;
		const double uz = u01(h, 4);
		const double r = c.chunk_m * (0.15 + 1.85 * uz * uz * uz);   // (mostly small, a few big: the project lead 2026-12-18)
		Blob B;
		B.c = p + V3(0, landed ? 0.4 * r : 0.0, 0);
		// a shape of its own, tumbling (the project lead 2026-12-18: "all small oval sized pieces ... more random shaped"):
		// its three sizes apart (flakes, slivers, clods), turning about its own axis at its own rate until it lands, and
		// its outline broken up by the crisp billow noise - still one shape per chunk
		const double spin = (4.0 + 10.0 * u01(h, 9)) * (landed ? tl : t);
		const V3 k = norm(V3(u01(h, 10) - 0.5, u01(h, 11) - 0.5, u01(h, 12) - 0.5) + V3(1e-3, 0, 0));
		auto rot = [&](const V3& v) { const double cs = std::cos(spin), sn = std::sin(spin); return v * cs + cross(k, v) * sn + k * (dot(k, v) * (1.0 - cs)); };
		const V3 b0 = norm(cross(k, std::fabs(k.y) < 0.9 ? V3(0, 1, 0) : V3(1, 0, 0))), b1 = cross(k, b0);
		const V3 ax[3] = {rot(b0), rot(b1), k};
		const double sx = 0.5 + 1.2 * u01(h, 5), sy = 0.25 + 0.9 * u01(h, 13), sz = 0.4 + 1.0 * u01(h, 14);
		make_M(ax, V3(r * sx, r * sy, r * sz), B.M);
		B.seed = double(h % 4096) + CRISP_SEED; B.churn = 0.0;
		B.rho = 6.0 / r * (landed ? 1.0 - lie / 3.0 : 1.0);   // solid
		if (px_angle > 0) {   // smaller than a pixel: as faint as it is small (the renderer widens it to a pixel only)
			const double px = len(p - cam) * px_angle;
			if (r < px) { const double k = r / px; B.rho *= k * k; if (k < 0.2) continue; }
		}
		B.alb = u01(h, 6) < 0.6 ? c.dirt : c.grass;
		B.col = L.lit(B.alb);
		B.key = uint32_t(C.seed) * 31u + 70000u + uint32_t(i);
		B.slot = uint32_t(1000 + i);
		P.blobs.push_back(B);
	}
	for (int i = 0; i < c.n_embers; i++) {
		const uint64_t h = mix(C.seed * 37u + uint64_t(i) * 15485863u + 3u);
		const double te = 0.8 * c.jet_s * u01(h, 0);
		const double t = age - te;
		const double life = c.ember_life * (0.4 + 1.2 * u01(h, 1));
		if (t < 0 || t > life) continue;
		const double az = 6.2832 * u01(h, 2);
		const V3 side(std::cos(az), 0.0, std::sin(az));
		const V3 v0 = norm(bh * 2.0 + side + V3(0, 0.8, 0)) * (1.6 * c.chunk_ms * (0.5 + 0.8 * u01(h, 3)));
		V3 p; bool landed; double tl;
		fly(v0, t, p, landed, tl);
		if (landed && t - tl > 0.3) continue;
		const double k = 1.0 - t / life;
		const double fl = 0.7 + 0.3 * std::sin(40.0 * t + 6.2832 * u01(h, 4));
		Blob B;
		B.c = p;
		const V3 vn = norm(v0 + V3(0, -g * t, 0) + V3(0, 1e-3, 0));
		const V3 a0 = norm(std::fabs(vn.y) < 0.9 ? cross(vn, V3(0, 1, 0)) : cross(vn, V3(1, 0, 0))), a1 = cross(vn, a0);
		const V3 ax[3] = {a0, a1, vn};
		make_M(ax, V3(c.ember_m, c.ember_m, c.ember_m * 3.0), B.M);   // a short streak along its flight
		B.rho = 0.0;
		B.alb = V3();
		B.col = V3();
		B.em = V3(1.0, 0.45, 0.12) * (c.ember_glow * k * k * fl);
		if (px_angle > 0) {   // smaller than a pixel: its glow as small as it is (the project lead 2026-12-18: at distance the
			// dust "look[s] like glowing embers but not up close") - the renderer widens a shape under a pixel to a pixel
			// at the same brightness, so a 6 cm ember 3 km off shone ~2000x its own light as a whole glowing pixel
			const double px = len(p - cam) * px_angle;
			if (c.ember_m < px) { const double kp = c.ember_m / px; B.em = B.em * (kp * kp); if (kp < 0.05) continue; }
		}
		B.key = uint32_t(C.seed) * 31u + 80000u + uint32_t(i);
		B.slot = uint32_t(2000 + i);
		P.blobs.push_back(B);
	}
}

inline void launch_bounds(const LaunchCloud& C, double now, const LaunchCfg& c, V3& lo, V3& hi)
{
	const double R = c.spread_ms * c.tau_s * 1.5 + c.jet_speed * c.jet_tau + c.max_m + (len(C.wind) + 1.4 * c.creep_ms) * std::max(0.0, now - C.t0) + c.roll_m;
	const double Rd = c.chunk_ms * 3.0 + 20.0;   // (the thrown bits)
	lo = C.p0 - V3(std::max(R, Rd), std::max(R, Rd), std::max(R, Rd)); hi = C.p0 + V3(std::max(R, Rd), R * 0.5 + 0.5 * C.acc * c.jet_s * c.jet_s + Rd + c.kick_hi, std::max(R, Rd));   // (kick: the dust thrown up)
}

}  // namespace mfx
