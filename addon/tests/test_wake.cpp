#include <set>
#include <map>
// Native tests of addon/src/wake.hpp (aircraft wakes moving our smoke) and addon/src/damage_trail.hpp (damaged
// aircraft's smoke). Build + run: addon/build.sh test
#include "../src/damage_trail.hpp"
#include "../src/wreck.hpp"
#include "../src/missile_smoke.hpp"
#include "../src/launch_cloud.hpp"
#include "../src/impacts_bin.hpp"

#include <array>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <sstream>

using namespace mfx;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

static std::string slurp(const char* p)
{
	std::ifstream f(p, std::ios::binary);
	std::stringstream ss;
	ss << f.rdbuf();
	return ss.str();
}
static bool finite3(const V3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

static AirIn plane(double t, V3 p, V3 v, double damage = 0)
{
	AirIn a;
	a.id = 7; a.kind = 1; a.t = t; a.p = p; a.v = v; a.f = norm(v); a.agl = p.y; a.damage = damage;
	a.span = 11.0; a.length = 17.0; a.mass = 12000; a.type = "test_jet";
	return a;
}

int main(int argc, char** argv)
{
	const char* root = argc > 1 ? argv[1] : "..";
	Json cfg;
	CHECK(JsonParser::parse(slurp((std::string(root) + "/config/impacts.json").c_str()), cfg), "config/impacts.json does not parse");
	// the real ignition (fire 1..5 s after the kill, flaring up, smoke building up) is checked on its own below; every
	// other wreck check runs with the fire catching at the kill itself, so it measures what it is about
	const Json cfg_real = cfg;
	{
		Json& ig = cfg.obj["wreck"].obj["ignition"];
		ig.type = Json::Obj;
		Json z; z.type = Json::Num; z.num = 0.0;
		Json on; on.type = Json::Arr; on.arr = {z, z};
		ig.obj["onset_s"] = on;
		Json f; f.type = Json::Num; f.num = 0.05; ig.obj["flare_s"] = f;
		Json b0; b0.type = Json::Num; b0.num = 0.0; ig.obj["smoke_build_s"] = b0;
	}
	const WakeCfg wc(cfg);
	CHECK(wc.on, "wake block missing or off in config/impacts.json");
	const DamageCfg dc(cfg);
	CHECK(dc.on, "damage_smoke block missing or off in config/impacts.json");
	{   // a wreck's smoke leaves it narrow and blossoms within its first seconds (an ordinary trail does not)
		const double r0 = 2.0, a0 = trail_radius(r0, 0.0, dc, 4.0, true), a2 = trail_radius(r0, 2.0, dc, 4.0, true);
		CHECK(a0 < 0.4 * r0 && a2 > 3.0 * a0, "a wreck's smoke: %.2f m at the wreck, %.2f m 2 s on (should start narrow and blossom)", a0, a2);
		CHECK(trail_radius(r0, 0.0, dc, 1.0, false) == r0, "an ordinary trail's smoke changed its start");
	}

	// a burning wreck's billows (seed >= CRISP_SEED) take their own fine detail; every other billow is untouched
	{
		Noise nz; nz.on = 1; nz.amp = 0.3; nz.edge = 0.35; nz.detail = 0.12; nz.freq = 1.0; nz.detail_freq = 2.3;
		nz.c_detail = 0.12; nz.c_edge = 0.35; nz.c_wisp = 0; nz.c_sharp = 0;
		const double M[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
		double diff = 0;
		Noise nc = nz; nc.c_detail = 0.5; nc.c_edge = 0.9; nc.c_wisp = 0.5; nc.c_sharp = 0.3;
		for (int i = 0; i < 64; ++i) {
			const V3 r(0.3 * std::sin(i * 1.7), 0.4 * std::cos(i * 2.3), 0.5 * std::sin(i * 0.7));
			const double q = dot(r, r) * 4.0, s0 = 1000 + i;
			diff = std::max(diff, std::fabs(blob_erosion(r, q, M, s0 + CRISP_SEED, 0, nc) - blob_erosion(r, q, M, s0 + CRISP_SEED, 0, nz)));
			CHECK(blob_erosion(r, q, M, s0, 0, nc) == blob_erosion(r, q, M, s0, 0, nz), "an ordinary billow took the wreck's detail");
		}
		CHECK(diff > 0.05, "a wreck's billow ignores its own detail (largest change %.3f)", diff);
	}

	// ---------------------------------------------------------------- falling debris, and flames shaped by speed
	{
		const WreckCfg kc(cfg);
		const Light Ld(cfg);
		auto wreck_at = [&](double span, V3 v) {
			KillIn k; k.a = plane(100.0, V3(0, 3000, 0), v, 1.0);
			k.a.id = 77; k.a.span = span; k.a.length = span; k.a.mass = 12000; k.a.type = "debris_test"; k.a.agl = 2800; k.a.wind = V3(5, 0, -3);
			k.g_step = 500; for (int i = 0; i < 12; i++) k.ground.push_back(200.0);
			return make_wreck(k, kc, dc, nullptr);
		};
		auto run_to = [&](Wreck& W, double& s, double t) { for (; s < 100.0 + t; s += 1.0 / 30) advance(W, s, kc, dc); };
		{   // the fireball: a core of flame that glows (little soot while hot), smoke developing behind it, not a smoke core
			Wreck W = wreck_at(14, V3(220, -30, 0));
			double s = 100.0;
			run_to(W, s, W.t_ign - 100.0 + 0.7);
			Prims P; fireball_primitives(W, s, kc, Ld, P, false);
			double em_core = 0, em_smoke = 0, soot_core = 0, soot_smoke = 0; int n_core = 0, behind = 0, n_smoke = 0;
			std::map<uint32_t, V3> core_at;
			for (auto& B : P.blobs) if (B.slot % 3 == 0) core_at[B.slot / 3] = B.c;
			const V3 fwd = norm(W.bodies[0].v - W.wind);
			for (auto& B : P.blobs) {
				const double sz = 1.0 / std::sqrt(std::max(sym3_min_eig(B.M), 1e-12));
				const double e = B.em.x + B.em.y + B.em.z;
				if (B.slot % 3 == 0) { em_core += e; soot_core += B.rho * sz; n_core++; }
				else { em_smoke += e; soot_smoke += B.rho * sz; n_smoke++; if (dot(B.c - core_at[B.slot / 3], fwd) < 0) behind++; }
			}
			CHECK(n_core > 0 && n_smoke > 0, "no fireball lobes alight 0.7 s after ignition");
			CHECK(em_core > 2.0 * em_smoke, "the fireball's glow is not in its core (core %.3g, smoke %.3g)", em_core, em_smoke);
			CHECK(soot_core < soot_smoke, "the fireball's core is sootier than the smoke around it (core %.3g, smoke %.3g)", soot_core, soot_smoke);
			CHECK(behind * 4 >= n_smoke * 3, "the fireball's smoke is not behind its flame on a fast wreck (%d of %d behind)", behind, n_smoke);
		}
		{   // the fireball's lobes are left behind by the wreck and stay behind as it slows (never pulled back onto it)
			Wreck W = wreck_at(14, V3(300, -20, 0));
			double s = 100.0;
			run_to(W, s, W.t_ign - 100.0 + 0.15);
			double last = -1e9, worst = 0; int n = 0;
			const V3 fwd0 = norm(W.bodies[0].v - W.wind);
			for (int f = 0; f < 30; f++) {   // the first lobe (slot 0: it lights first), every 0.1 s of its life
				Prims P; fireball_primitives(W, s, kc, Ld, P, false);
				for (auto& B : P.blobs) if (B.slot == 0) {
					const double aft = dot(W.bodies[0].p - B.c, fwd0);
					if (last > -1e8) worst = std::max(worst, last - aft);
					last = aft; n++;
				}
				run_to(W, s, s - 100.0 + 0.1);
			}
			CHECK(n >= 5 && worst < 1.0, "the fireball's first lobe slid %.1f m forward onto the wreck as it slowed (%d samples)", worst, n);
		}
		{   // a lobe never whirls round the wreck with its tumble (the project lead 2026-12-18: the fireball "starts at a
			// different position around the wreck and then zips around"): spun at DCS's fastest reported tumble, the
			// first lobe's place beside the airframe (across the air's way) holds still while it rides it
			Wreck W = wreck_at(56, V3(220, -20, 0));
			W.bodies[0].w = V3(0.3, 12.0, 4.0);
			double s = 100.0;
			run_to(W, s, W.t_ign - 100.0 + 0.35);
			const Wreck::Lobe& L0 = W.lobes[0];
			const double rel_end = W.t_ign + L0.delay + lobe_let_go(L0, kc) - 100.0;
			V3 first; bool have = false; double worst = 0;
			for (; s - 100.0 < rel_end - 0.02; ) {
				const WreckBody& b = W.bodies[0];
				V3 d; double sp, sw;
				const V3 c = lobe_centre(W, L0, s - W.t_ign - L0.delay, kc, d, sp, sw) + d * sw;   // (its sweep put back)
				const V3 rel = c - b.p;
				if (!have) { first = rel; have = true; } else worst = std::max(worst, len(rel - first));
				run_to(W, s, s - 100.0 + 1.0 / 30);
			}
			CHECK(have && worst < 0.5, "a lobe moved %.1f m round its tumbling wreck while riding it", worst);
		}
		// sparks and streamers tail off over the fall; a spark is a hot streak (no smoke), never brighter than the fire
		Wreck W = wreck_at(10, V3(220, -30, 0));
		double s = 100.0;
		int sp2 = 0, sp20 = 0, heads = 0;
		double brightest = 0, fire_peak = 0;
		{   // its shedding waits for its own start, a while after its fire caught (never with the light-up)
			CHECK(W.bodies[0].debris_t >= W.bodies[0].t_ign + kc.debris_after_lo - 1e-9 && W.bodies[0].debris_t <= W.bodies[0].t_ign + kc.debris_after_hi + 1e-9,
			      "debris starts %.2f s after its fire (config %.1f .. %.1f)", W.bodies[0].debris_t - W.bodies[0].t_ign, kc.debris_after_lo, kc.debris_after_hi);
			run_to(W, s, W.bodies[0].debris_t - 100.0 - 0.05);
			Prims D; debris_primitives(W, 0, s, kc, &Ld, D);
			CHECK(D.tubes.empty() && D.blobs.empty(), "debris shed before its start (%u tubes)", unsigned(D.tubes.size()));
		}
		for (double t0 : {2.0, 20.0}) {
			const double t = W.bodies[0].debris_t - 100.0 + t0;
			run_to(W, s, t);
			Prims D; debris_primitives(W, 0, s, kc, &Ld, D);
			Prims T = trail_primitives(*W.bodies[0].trail, s, cfg);
			for (auto& b : T.blobs) fire_peak = std::max(fire_peak, std::max({b.em.x, b.em.y, b.em.z}));
			for (auto& b : T.tubes) if (b.fire) fire_peak = std::max(fire_peak, 1.7725 * b.s * b.em.x);   // (its flames: what a look through one sees)
			for (auto& tb : D.tubes) {
				if (tb.rho > 0) continue;
				if (tb.s >= 0.1) { heads++; continue; }   // a molten drop or its flame tongue; sparks are thinner
				(t0 < 5 ? sp2 : sp20)++;
				brightest = std::max(brightest, 1.7725 * tb.s * std::max({tb.em.x, tb.em.y, tb.em.z}));   // (as a look through it sees it, like the flames)
			}
		}
		CHECK(sp2 >= 10 && sp20 < sp2 && heads >= 1, "debris: %d sparks at 2 s, %d at 20 s, %d streamer heads (should tail off)", sp2, sp20, heads);
		CHECK(brightest > 0 && brightest < fire_peak, "a spark (%.2f) as bright as the fire (%.2f): a squib, not hot debris", brightest, fire_peak);
		// a big aircraft's pieces: lighter smoke, and their fire trail gone by pieces.fire_s
		Wreck B = wreck_at(56.8, V3(220, -30, 0));
		double sb = 100.0;
		int tries = 0;
		while (B.bodies.size() < 2 && tries++ < 20) { B = wreck_at(56.8 + 0.01 * tries, V3(220, -30, 0)); }
		if (B.bodies.size() >= 2) {
			// a piece burns a few seconds, then burns out: dimmer, redder, gone (the project lead 2026-12-17)
			const double be = B.bodies[1].burn_end - 100.0, burn = B.bodies[1].burn_end - B.bodies[1].t_ign;
			CHECK(burn >= kc.piece_burn_lo - 1e-6 && burn <= kc.piece_burn_hi + 1e-6, "a piece burns %.1f s (config %.1f .. %.1f)", burn, kc.piece_burn_lo, kc.piece_burn_hi);
			// its fire catches on its own, never with the main wreck's (the project lead 2026-12-18)
			for (size_t i = 1; i < B.bodies.size(); i++)
				CHECK(std::fabs(B.bodies[i].t_ign - B.t_ign) >= kc.piece_ign_gap - 1e-9, "piece %u lit %.2f s from the main fire (at least %.1f)", unsigned(i), B.bodies[i].t_ign - B.t_ign, kc.piece_ign_gap);
			{   // and its fireball lobes light with it, not with the main wreck
				bool ok = true;
				for (auto& L : B.lobes) if (L.body > 0) {
					Wreck C = B; for (auto& Lc : C.lobes) Lc.st = 0;
					Prims P; fireball_primitives(C, B.t_ign + 0.5 * kc.piece_ign_gap, kc, Ld, P, false);
					for (auto& bl : P.blobs) ok &= C.lobes[bl.slot / 3].body == 0 || C.bodies[C.lobes[bl.slot / 3].body].t_ign <= B.t_ign + 0.5 * kc.piece_ign_gap;
					break;
				}
				CHECK(ok, "a piece's fireball lit before its own fire");
			}
			auto licks = [&](double& red) {
				Prims P; burning_primitives(B, 1, sb, kc, Ld, P, false);
				double g = 0, rx = 0, gy = 0;
				for (auto& b : P.blobs) { g += std::max({b.em.x, b.em.y, b.em.z}); rx += b.em.x; gy += b.em.y; }
				red = rx > 0 ? gy / rx : 0;   // green over red: lower = redder
				return g;
			};
			// (averaged over 0.3 s: each lick swells in and dies back on its own, so one frame says little)
			auto mean = [&](double from, double& red) {
				double g = 0, r = 0; int m = 0;
				for (double t = from; t < from + 0.3; t += 1.0 / 60, m++) { double rr = 0; run_to(B, sb, t); g += licks(rr); r += rr; }
				red = r / m; return g / m;
			};
			double red0 = 0, red1 = 0, red2 = 0;
			const double g0 = mean(be - 0.8, red0);
			const double g1 = mean(be + 0.5 * kc.piece_burnout_s, red1);
			run_to(B, sb, be + kc.piece_burnout_s + 0.1);
			const double g2 = licks(red2);
			CHECK(g0 > 0 && g1 < g0 && red1 < red0 && g2 == 0, "a piece burning out: glow %.1f -> %.1f -> %.1f, green/red %.2f -> %.2f (should dim, redden, go)", g0, g1, g2, red0, red1);
			run_to(B, sb, be + kc.piece_burnout_s + 1.0);
			Prims T = trail_primitives(*B.bodies[1].trail, sb, cfg);
			double g = 0; for (auto& b : T.blobs) g += std::max({b.em.x, b.em.y, b.em.z});
			CHECK(g == 0, "a piece's fire trail still burns after it burnt out (glow %.2f)", g);
			CHECK(B.bodies[1].trail->dens_x < 1.0 && B.bodies[0].trail->dens_x == 1.0, "a piece's smoke as strong as the main wreck's");
			std::printf("piece: burns %.1f s, glow %.1f -> %.1f burning out -> %.1f\n", be, g0, g1, g2);
		}
		// slow: the flames rise and wrap the airframe; fast: they stream aft
		auto lick_rise = [&](V3 v) {
			Wreck S = wreck_at(10, v);
			double ss = 100.0;
			run_to(S, ss, 1.5);
			Prims P; burning_primitives(S, 0, ss, kc, Ld, P, false);
			const V3 d = norm(S.bodies[0].v - S.wind);
			double up = 0, aft = 0; int n = 0;
			for (size_t i = 0; i + 3 < P.blobs.size(); i += 4) { const V3 l = P.blobs[i + 3].c - P.blobs[i].c; up += l.y; aft += -dot(l, d); n++; }
			return std::pair<double, double>(n ? up / n : 0, n ? aft / n : 0);
		};
		const auto slow = lick_rise(V3(8, -6, 0)), fast = lick_rise(V3(220, -30, 0));
		CHECK(slow.first > 0.5 && fast.second > slow.second, "flames: slow rise %.1f m, aft %.1f m; fast aft %.1f m (slow should wrap, fast stream)", slow.first, slow.second, fast.second);
	}

	// ---------------------------------------------------------------- burning by its fuel: none, none at all; less, less
	{
		const WreckCfg kf(cfg);
		const Light Lf(cfg);
		auto burn = [&](double kg, double& fb_r, double& lick_g, double& trail_g, double& smoke) {
			KillIn k; k.a = plane(100.0, V3(0, 3000, 0), V3(200, -20, 0), 1.0);
			k.a.id = 93; k.a.span = 11; k.a.length = 17; k.a.mass = 12000; k.a.type = "fuel_test"; k.a.agl = 2800; k.a.wind = V3(5, 0, -3);
			k.g_step = 500; for (int i = 0; i < 12; i++) k.ground.push_back(200.0);
			k.fuel_kg = kg; k.fuel_max = kg < 0 ? -1 : 4000;
			Wreck W = make_wreck(k, kf, dc, nullptr);
			double s = 100.0;
			fb_r = 0; for (auto& L : W.lobes) fb_r = std::max(fb_r, L.R);
			lick_g = trail_g = smoke = 0;
			for (; s < 106.0; s += 1.0 / 30) {
				advance(W, s, kf, dc);
				Prims P; burning_primitives(W, 0, s, kf, Lf, P, false); fireball_primitives(W, s, kf, Lf, P, false); debris_primitives(W, 0, s, kf, &Lf, P);
				for (auto& b : P.blobs) lick_g += std::max({b.em.x, b.em.y, b.em.z});
				for (auto& t : P.tubes) lick_g += std::max({t.em.x, t.em.y, t.em.z});
			}
			Prims T = trail_primitives(*W.bodies[0].trail, s, cfg);
			// (smoke: the soot, not the fire trail's glowing clumps - young smoke is flame, not soot, inside its fire)
			for (auto& b : T.blobs) { const double e = std::max({b.em.x, b.em.y, b.em.z}); trail_g += e; if (e < 1e-4) smoke = std::max(smoke, b.rho); }
			for (auto& t : T.tubes) { if (t.fire) trail_g += t.em.x; else if (t.soot) smoke = std::max(smoke, t.rho * t.s); }
		};
		double r0, g0, t0, s0, r1, g1, t1, s1, r2, g2, t2, s2;
		burn(0.0, r0, g0, t0, s0);
		burn(800.0, r1, g1, t1, s1);
		burn(-1.0, r2, g2, t2, s2);
		CHECK(r0 == 0 && g0 == 0 && t0 == 0 && s0 == 0, "no fuel: fireball %.1f m, flames %.1f, fire trail %.1f, smoke %.3f (should all be none)", r0, g0, t0, s0);
		CHECK(r1 > 0 && r1 < r2 && g1 > 0 && s1 > 0 && s1 < s2, "a fifth of its fuel: fireball %.1f m (full %.1f), smoke %.3f (full %.3f) - should burn, smaller", r1, r2, s1, s2);
		std::printf("fuel: none -> nothing; 20%% -> fireball lobes %.1f m (full %.1f), smoke %.3f (full %.3f)\n", r1, r2, s1, s2);
	}

	// ---------------------------------------------------------------- missile motor smoke, from the REAL hook's packets
	// (tests/check.py writes them: the hook read each motor from the game's data; see missile_smoke.hpp)
	{
		std::ifstream f(std::string(root) + "/addon/tests/data/lua_missile.txt");
		std::string line;
		std::map<std::string, std::vector<MissileIn>> by;
		int bad = 0;
		while (std::getline(f, line)) { MissileIn m; unsigned long long sq = 0; if (parse_missile_packet(line.c_str(), m, sq)) by[m.name].push_back(m); else bad++; }
		{   // the launcher's ground block (" G cx cz g ..."), parsed by the burst lines' own parse_ground
			const MissileIn& f = by["SA5B55"].front();
			CHECK(f.ground.known() && std::fabs(f.ground.cx - f.p.x) < 0.06 && std::fabs(f.ground.cz - f.p.z) < 0.06,
			      "SA5B55's first packet: the ground round its launcher (known %d, centre %.1f %.1f vs %.1f %.1f)", int(f.ground.known()), f.ground.cx, f.ground.cz, f.p.x, f.p.z);
		}
		CHECK(bad == 0 && by.size() == 5 && by.count("SA-6_3M9"), "the hook's missile lines: %d unreadable, %zu types (should be 0, 5, with SA-6_3M9)", bad, by.size());
		Json mcfg = cfg;   // the renderer's missile settings: damage_smoke overlaid by missile_smoke.trail (as core.cpp builds g_mcfg)
		for (auto& [k, v] : cfg["missile_smoke"]["trail"].obj) mcfg.obj["damage_smoke"].obj[k] = v;
		// (the trail as tuned, the physics switched off: test_plume.cpp has the physics)
		{ Json f; f.type = Json::Bool; f.b = false; mcfg.obj["damage_smoke"].obj["physics"].obj["enabled"] = f; }
		const MotorSmokeCfg mc(cfg);
		const DamageCfg mdc(mcfg);
		// at a moment: how much smoke it lays and why
		auto at = [&](const std::string& n, double flight) {
			MissileIn m = by[n].front(); m.flight = flight; return motor_smoke(m, mc);
		};
		auto ch = [](const MotorSmoke& m, double op, const char* why) { return std::fabs(m.op - op) < 1e-6 && std::strcmp(m.why, why) == 0; };
		CHECK(by["AIM_120C"].size() && ch(at("AIM_120C", 4.0), 0.3, "contrail") && ch(at("AIM_120C", 8.5), 0.0, "burnt out"),
		      "AIM-120C at 9000 m: a smoke-reduced motor (0.05) in -43 C air: contrail 0.3 while it burns, none after 8 s (%.2f %s, %.2f %s)",
		      at("AIM_120C", 4.0).op, at("AIM_120C", 4.0).why, at("AIM_120C", 8.5).op, at("AIM_120C", 8.5).why);
		CHECK(by["SA5B55"].size() && ch(at("SA5B55", 0.5), 0.0, "burnt out") && ch(at("SA5B55", 5.0), 1.0, "boost") && ch(at("SA5B55", 12.0), 0.0, "burnt out"),
		      "SA-5: nothing before its 0.9 s ignition, full smoke in boost, none after 11.5 s");
		CHECK(by["AIM_9X"].size() && ch(at("AIM_9X", 3.0), 0.5, "sustain") && ch(at("AIM_9X", 6.0), 0.0, "burnt out"),
		      "AIM-9X at 2000 m (warm air): 0.5 while its motor burns (0 .. 5.2 s), none after (%.2f %s)", at("AIM_9X", 3.0).op, at("AIM_9X", 3.0).why);
		CHECK(by["SA2V755"].size() && ch(at("SA2V755", 2.0), mc.unknown_op, "unknown type") && ch(at("SA2V755", mc.unknown_burn + 1.0), 0.0, "burnt out"),
		      "SA-2 (not in the game's data): the defaults");
		{ MissileIn m = by["SA5B55"].front(); m.flight = -1; CHECK(motor_smoke(m, mc).op == 0, "a missile whose launch was not seen lays smoke"); }
		// warm air: the AIM-9X's own smoke, smokeless-motor in warm air: none
		{ MissileIn m = by["AIM_120C"].front(); m.p.y = 1000; m.flight = 4.0; const MotorSmoke s = motor_smoke(m, mc);
		  CHECK(s.op == 0 && std::strcmp(s.why, "smokeless") == 0 || s.op == 0.05 * mc.density_x, "AIM-120C low (warm): its own faint smoke only (%.3f %s)", s.op, s.why); }
		// the SA-5's trail, fed the hook's real packets: smoke laid in boost, its nozzle behind it, none laid after burnout
		LiveTrail T;
		for (auto& m : by["SA5B55"]) missile_feed(T, m, mc, mdc);
		int in_boost = 0, after = 0, before = 0;
		double worst_nozzle = 0;
		for (auto& q : T.s) {
			// (the packet time of the matching missile position)
			const double fl = q.t - (by["SA5B55"].front().t - by["SA5B55"].front().flight);
			if (fl < 0.9 - 0.05) before++; else if (fl < 11.5 + 0.05) in_boost++; else after++;   // (flight is from when it last moved: a frame of slack)
		}
		for (auto& m : by["SA5B55"]) {
			if (m.flight < 1.0 || m.flight > 11.0) continue;
			for (auto& q : T.s) if (std::fabs(q.t - m.t) < 1e-6) {
				const V3 back = m.p - norm(m.v) * 4.1;
				worst_nozzle = std::max(worst_nozzle, len(q.p - back));
			}
		}
		CHECK(before == 0 && in_boost > 50 && after == 0 && worst_nozzle < 0.01,
		      "the SA-5's trail: %d samples before ignition, %d in boost, %d after burnout; nozzle off by %.3f m (should be 0, many, 0, ~0)", before, in_boost, after, worst_nozzle);
		CHECK(!T.s.empty() && std::fabs(T.s.back().op - 1.0) < 1e-9 && std::fabs(T.s.back().alb.x - mc.albedo_x) < 1e-9, "the SA-5's smoke: opacity %.2f, albedo %.2f",
		      T.s.empty() ? -1.0 : T.s.back().op, T.s.empty() ? -1.0 : T.s.back().alb.x);
		const double tend = by["SA5B55"].back().t;
		Prims P = trail_primitives(T, tend + 1.0, mcfg);
		CHECK(!P.tubes.empty(), "the SA-5's trail draws nothing");
		{   // the launch view: a missile launched beside the camera - ours drawn only from where the game's kept pieces end
			auto amount = [](const Prims& Q) { double a = 0; for (auto& t : Q.tubes) a += t.rho * t.s * t.s * len(t.b - t.a); for (auto& b : Q.blobs) a += std::max(b.rho, 0.0); return a; };
			const double full = amount(P);
			LiveTrail Th = T; Th.handoff = true;   // its end not known yet: none of ours
			const double none = amount(trail_primitives(Th, tend + 1.0, mcfg));
			const double t_launch = by["SA5B55"].front().t - by["SA5B55"].front().flight;
			Th.stock_end_t = t_launch + 5.0; Th.stock_blend_s = 0.6;   // the game's next piece 5 s after launch: ours from there
			const double part = amount(trail_primitives(Th, tend + 1.0, mcfg));
			Th.handoff = false;
			const double off = amount(trail_primitives(Th, tend + 1.0, mcfg));
			std::printf("launch view: our smoke %.3g in full, %.3g while the game's trail is kept, %.3g from 5 s on\n", full, none, part);
			CHECK(full > 0 && none < 1e-9 * full && part > 0.1 * full && part < 0.9 * full && std::fabs(off - full) < 1e-9 * full,
			      "launch view: full %.3g, none %.3g, part %.3g, off %.3g", full, none, part, off);
		}
		{   // the launch core: smoke laid low at the launcher keeps expanding and is mostly gone in 30 s; the same trail laid
			// high is untouched
			auto amount = [](const Prims& Q) { double a = 0; for (auto& t : Q.tubes) a += t.rho * t.s * t.s * len(t.b - t.a); for (auto& b : Q.blobs) a += std::max(b.rho, 0.0); return a; };
			LiveTrail Tlo = T, Thi = T;
			for (auto& q : Tlo.s) q.gy = q.p.y - 2.0;
			for (auto& q : Thi.s) q.gy = -1e30;
			const double lo = amount(trail_primitives(Tlo, tend + 30.0, mcfg)), hi = amount(trail_primitives(Thi, tend + 30.0, mcfg));
			std::printf("launch core: smoke left 30 s on, laid low at the launcher %.3g, laid in the air %.3g\n", lo, hi);
			CHECK(mcfg["damage_smoke"]["launch_core"].type == Json::Obj && hi > 0 && lo < 0.1 * hi, "launch core: low %.3g vs in the air %.3g (should be < 10%%)", lo, hi);
		}
		{   // its body's axis, not its flight path (the project lead 2026-12-18: an SA-10 pitching over after its vertical
			// launch - "our smoke is not drawn from the exhaust of the rocket, but from the center"): flying level while
			// pointing straight up, its smoke is laid under it (behind its body) and blown down, out of the nozzle
			MissileIn m = by["SA5B55"].front();
			m.v = V3(200, 0, 0); m.fwd = V3(0, 1, 0); m.flight = 1.0;
			LiveTrail Tb;
			missile_feed(Tb, m, mc, mdc);
			const V3 laid = Tb.s.empty() ? V3() : Tb.s.back().p;
			const V3 later = Tb.s.empty() ? V3() : trail_pos(Tb.s.back(), m.t + 0.2, mdc);
			std::printf("body axis: smoke laid %.2f m below the missile's centre, %.2f m ahead; 0.2 s on %.1f m lower than laid\n", m.p.y - laid.y, laid.x - m.p.x, laid.y - later.y);
			CHECK(!Tb.s.empty() && std::fabs((m.p.y - laid.y) - m.mo.xback) < 1e-6 && std::fabs(laid.x - m.p.x) < 1e-6 && later.y < laid.y - 1.0,
			      "body axis: smoke laid %.2f m below (should be the nozzle, %.2f m), %.2f m ahead (0), %.2f m lower 0.2 s on", m.p.y - laid.y, m.mo.xback, laid.x - m.p.x, laid.y - later.y);
			MissileIn mp; unsigned long long sq = 0;
			CHECK(parse_missile_packet("MFXM1 1 10.0 7 X 0 0 0 100 0 0 1.0 0 0 - O 0.0000 1.0000 0.0000", mp, sq) && std::fabs(mp.fwd.y - 1.0) < 1e-9, "body axis: ' O fx fy fz' not read");
		}
		{   // the head: no full-width wall at the missile - thin and narrow at the nozzle, as before well behind it
			LiveTrail Th; for (size_t k = 0; k < 120 && k < by["SA5B55"].size(); k++) missile_feed(Th, by["SA5B55"][k], mc, mdc);
			const double tn = by["SA5B55"][std::min<size_t>(119, by["SA5B55"].size() - 1)].t + 0.01;
			const Prims Q = trail_primitives(Th, tn, mcfg);
			const V3 N = head_pos(Th, tn, mdc);   // (where its smoke starts: head_gap_s behind the nozzle)
			const double L = mcfg["damage_smoke"]["head_taper"]["length_radii"].d(10) * sample_r0(Th, false, mdc);
			double near_os = 0, far_os = 0, near_s = 1e9, far_s = 0;
			for (auto& t : Q.tubes) {
				const double d = len((t.a + t.b) * 0.5 - N);
				if (d < 0.1 * L) { near_os = std::max(near_os, t.rho * t.s); near_s = std::min(near_s, t.s); }
				if (d > 1.5 * L && d < 3.0 * L) { far_os = std::max(far_os, t.rho * t.s); far_s = std::max(far_s, t.s); }
			}
			std::printf("head taper: at the nozzle density x width %.3g, radius %.2f m; past the taper %.3g, %.2f m (taper %.1f m)\n", near_os, near_s, far_os, far_s, L);
			// (narrower at the nozzle by about the configured tip_r: 0.5 since the project lead 2026-12-18, "slightly narrower
			// than the exhaust flame"; no taper would leave it as wide as behind)
			const double tip_r = mcfg["damage_smoke"]["head_taper"]["tip_r"].d(0.25);
			CHECK(far_os > 0 && near_os < 0.15 * far_os && near_s < (tip_r + 0.2) * far_s, "head taper: nozzle %.3g / %.2f m vs behind %.3g / %.2f m (tip_r %.2f)", near_os, near_s, far_os, far_s, tip_r);
		}
		{   // wind (the project lead 2026-12-18): by height from MFXP1, the layers shearing a climbing trail, fading it faster
			WindProfile wp;
			CHECK(parse_wind_packet("MFXP1 100.0 0 0 150 3 152 4.00 0.00 1150 -10.00 0.00 3000 -20.00 5.00", wp) && wp.ok(101.0) && !wp.ok(130.0),
			      "wind profile: MFXW1 not read");
			{ WindProfile wx; CHECK(!parse_wind_packet("MFXW1 100.0 0 0 150 3 152 4 0 1150 -10 0 3000 -20 5", wx), "wind profile: read a wreck packet's tag (MFXW1 is the wreck's)"); }
			const V3 w650 = wp.at(650.0);
			CHECK(std::fabs(w650.x - (4.0 - 14.0 * (650.0 - 152.0) / 998.0)) < 1e-9 && std::fabs(wp.at(0).x - 4.0) < 1e-9 && std::fabs(wp.at(5000).z - 5.0) < 1e-9, "wind profile: at 650 m %.2f (should be -2.99)", w650.x);
			// a missile climbing straight up through it: its smoke low drifts east, high west, 20 s on
			LiveTrail Tw; MissileIn m = by["SA5B55"].front();
			m.fwd = V3(0, 1, 0); m.v = V3(0, 300, 0);
			const double t0 = m.t;
			for (int k = 0; k <= 60; k++) { m.t = t0 + 0.05 * k; m.flight = 1.0 + 0.05 * k; m.p = V3(0, 150 + 15.0 * k, 0); m.wind = wp.at(m.p.y); missile_feed(Tw, m, mc, mdc); }
			double lo_x = 0, hi_x = 0;
			for (auto& q : Tw.s) { const V3 p2 = trail_pos(q, t0 + 20.0, mdc); if (q.p.y < 300) lo_x = std::max(lo_x, p2.x); if (q.p.y > 900) hi_x = std::min(hi_x, p2.x); }
			std::printf("wind shear: 20 s on, the trail's low end %.0f m east, its high end %.0f m west\n", lo_x, -hi_x);
			CHECK(lo_x > 30 && hi_x < -100, "wind shear: low end %.0f m, high end %.0f m (should go opposite ways)", lo_x, hi_x);
			// stronger wind, less smoke left
			auto amount = [](const Prims& Q) { double a = 0; for (auto& t : Q.tubes) a += t.rho * t.s * t.s * len(t.b - t.a); for (auto& b : Q.blobs) a += std::max(b.rho, 0.0); return a; };
			LiveTrail Tc = T, Ts = T;
			for (auto& q : Tc.s) q.wind = V3();
			for (auto& q : Ts.s) q.wind = V3(20, 0, 0);
			const double calm = amount(trail_primitives(Tc, tend + 15.0, mcfg)), windy = amount(trail_primitives(Ts, tend + 15.0, mcfg));
			std::printf("wind fade: trail smoke 15 s on, calm %.3g, in 20 m/s %.3g\n", calm, windy);
			CHECK(mdc.wfade_ref > 0 && windy < 0.7 * calm && windy > 0, "wind fade: calm %.3g, windy %.3g", calm, windy);
		}
		{   // missile smoke's own light: sun_white makes the whole sunlit light (sun x 0.6 + sky x 0.9) neutral at the same
			// brightness - not the sun alone, which left the sky's blue on every sunlit trail (the project lead 2026-12-18)
			Json lc; JsonParser::parse(R"({"light": {"sun": [1.6, 1.41, 1.15], "sky": [0.36, 0.46, 0.66], "sun_white": 1.0}})", lc);
			const Light Lw(lc);
			const V3 all = Lw.sun * 0.6 + Lw.sky * 0.9;
			const double l0 = 0.2126 * (1.6 * 0.6 + 0.36 * 0.9) + 0.7152 * (1.41 * 0.6 + 0.46 * 0.9) + 0.0722 * (1.15 * 0.6 + 0.66 * 0.9);
			CHECK(std::fabs(all.x - all.y) < 1e-6 && std::fabs(all.z - all.y) < 1e-6 && std::fabs(all.y - l0) < 1e-6,
			      "sun_white: sunlit light %.3f %.3f %.3f (should be %.3f grey)", all.x, all.y, all.z, l0);
			const V3 white = Lw.lit(V3(0.81, 0.81, 0.81));
			CHECK(std::fabs(white.x - white.z) < 1e-6, "sunlit white smoke tinted: %.3f %.3f %.3f", white.x, white.y, white.z);
			Light Ls = Lw; Ls.shade(0.0, 1.0);
			const V3 shaded = Ls.lit(V3(0.81, 0.81, 0.81));
			CHECK(shaded.z > shaded.x * 1.3, "in full shade the sky's blue still shows: %.3f %.3f %.3f", shaded.x, shaded.y, shaded.z);
		}
		{   // a missile's smoke starts behind it, never over it (the project lead 2026-12-18: "projects ahead of the missile")
			const_cast<DamageCfg&>(mdc).head_gap_s = 0.03;   // (shipped at 0 since the render lag fix; the gap itself still works)
			LiveTrail Tg; Tg.missile = true; Tg.head_t = 10.0; Tg.head_p = V3(0, 3000, 0); Tg.head_v = V3(470, 0, 0);
			const double fresh = head_pos(Tg, 10.0, mdc).x, old = head_pos(Tg, 10.042, mdc).x;
			std::printf("missile head: %.1f m behind a fresh packet, %.1f m on from a 42 ms old one (drawn ~a frame behind: %.1f m)\n", -fresh, old, 470.0 * (0.042 - 0.0167));
			CHECK(fresh < -5.0 && old < 470.0 * (0.042 - 0.0167), "missile smoke ahead of the drawn missile: fresh %.1f, old %.1f", fresh, old);
			const_cast<DamageCfg&>(mdc).head_gap_s = 0.0;
		}
		{   // the exhaust swells by how much faster than the missile it leaves (the project lead 2026-12-18: "missile is engulfed
			// in its smoke while flying"): the full bloom at launch, a narrow trail behind a fast missile
			CHECK(mdc.swell_speed > 0, "swell_speed_ms missing from the shipped missile trail");
			const double r0 = 2.0, sw = std::clamp(1.0 - 470.0 / mdc.swell_speed, mdc.swell_min, 1.0);
			const double fast_now = trail_radius(r0, 100.0 / 470.0, mdc, 1.0, false, 1.0), fast = trail_radius(r0, 100.0 / 470.0, mdc, 1.0, false, sw);
			const double sl = std::clamp(1.0 - 30.0 / mdc.swell_speed, mdc.swell_min, 1.0);
			const double slow_full = trail_radius(r0, 100.0 / 30.0, mdc, 1.0, false, 1.0), slow = trail_radius(r0, 100.0 / 30.0, mdc, 1.0, false, sl);
			std::printf("exhaust swell: 100 m behind a missile at 470 m/s %.1f m wide (full swell %.1f); 100 m from the launcher %.1f (%.1f)\n", 2 * fast, 2 * fast_now, 2 * slow, 2 * slow_full);
			CHECK(fast < 0.6 * fast_now && slow > 0.95 * slow_full, "swell: fast %.2f vs %.2f, launch %.2f vs %.2f", fast, fast_now, slow, slow_full);
		}
		{   // far away a trail's puffs hand their smoke to its tube (the project lead 2026-12-18: a dotted line of beads)
			LiveTrail Tp; for (size_t k = 0; k < 120 && k < by["SA5B55"].size(); k++) missile_feed(Tp, by["SA5B55"][k], mc, mdc);
			const double tn = by["SA5B55"][std::min<size_t>(119, by["SA5B55"].size() - 1)].t + 5.0;
			auto smoke = [](const Prims& P, double& tubes, double& puffs) {
				tubes = 0; puffs = 0;
				for (auto& t : P.tubes) tubes += t.rho * 3.14159 * t.s * t.s * len(t.b - t.a);
				for (auto& b : P.blobs) puffs += b.rho * 5.568 / std::sqrt(std::max(b.M[0][0] * b.M[1][1] * b.M[2][2], 1e-30));
			};
			TrailShade near_ts; near_ts.cam = Tp.head_p + V3(300, 0, 0); near_ts.px = 2.0 * std::tan(0.5) / 1080.0;
			TrailShade far_ts = near_ts; far_ts.cam = Tp.head_p + V3(60000, 0, 0);
			double tn_, pn_, tf_, pf_;
			smoke(trail_primitives(Tp, tn, mcfg, 1.0, 1.0, near_ts), tn_, pn_);
			smoke(trail_primitives(Tp, tn, mcfg, 1.0, 1.0, far_ts), tf_, pf_);
			std::printf("far trail: puffs %.3g -> %.3g, tube %.3g -> %.3g (all %.3g -> %.3g)\n", pn_, pf_, tn_, tf_, tn_ + pn_, tf_ + pf_);
			CHECK(mdc.puff_px_hi > 0, "puff_fade_px missing from the shipped config");
			CHECK(pn_ > 0 && pf_ < 0.05 * pn_, "a far trail keeps its puffs: %.3g of %.3g", pf_, pn_);
			CHECK(tf_ > tn_ && (tf_ + pf_) > 0.5 * (tn_ + pn_) && (tf_ + pf_) < 2.0 * (tn_ + pn_), "a far trail's smoke: tube %.3g -> %.3g, all %.3g -> %.3g", tn_, tf_, tn_ + pn_, tf_ + pf_);
		}
		{   // as wide as its exhaust: an SA-5 (0.86 m across) starts at r0_per_diam x 0.86, not the aircraft's 0.35 m
			const double want = mc.r0_per_diam * 0.86;
			double young = 1e9;
			for (auto& t : P.tubes) young = std::min(young, t.s);
			std::printf("missile size: SA-5 trail's youngest tube %.2f m (r0 %.2f m from its diameter)\n", young, want);
			CHECK(T.sized && young > 0.9 * want, "the SA-5's trail not sized by its diameter: youngest tube %.2f m, r0 %.2f m", young, want);
			LiveTrail T9s; for (auto& m : by["AIM_9X"]) missile_feed(T9s, m, mc, mdc);   // and a small one stays small
			CHECK(T9s.sized && std::fabs(T9s.size * mdc.r0_plane - mc.r0_per_diam * 0.127) < 1e-6, "the AIM-9X's trail: r0 %.3f m (should be %.3f)", T9s.size * mdc.r0_plane, mc.r0_per_diam * 0.127);
		}
		{   // the burning motor lights its own smoke near the nozzle, not far back; nothing once it has burnt out (at night:
			// by day it is off, and a day config made this check pass with no light at all)
			Json nc = cfg;
			{ Json sun; sun.type = Json::Obj; Json e; e.type = Json::Num; e.num = -20.0; sun.obj["elevation"] = e;
			  nc.obj["light"].type = Json::Obj; nc.obj["light"].obj["live_sun"] = sun; }
			const MotorSmokeCfg mn(nc);
			CHECK(mn.light_glow > 0, "motor light: none at night in the shipped config");
			LiveTrail Tl; for (size_t k = 0; k < 120 && k < by["SA5B55"].size(); k++) missile_feed(Tl, by["SA5B55"][k], mn, mdc);   // (still burning)
			const double tn = by["SA5B55"][std::min<size_t>(119, by["SA5B55"].size() - 1)].t;
			Prims Pl = trail_primitives(Tl, tn, mcfg);
			motor_light(Tl, tn, mn, mdc, Pl);
			// (what is seen: a tube's glow per metre x its width - the light is spread thinner over wider smoke - the brightest
			// within 20 m of the nozzle against the brightest past four of the light's radii; per metre alone, narrowing the
			// trail, the project lead 2026-12-18, raised it with no change on the screen)
			double near_em = 0, far_em = 0;
			const V3 hn = head_pos(Tl, tn, mdc);   // (where its smoke starts and its light sits: head_gap_s behind the packet)
			for (auto& t : Pl.tubes) { const double d = len((t.a + t.b) * 0.5 - hn); if (d < 20) near_em = std::max(near_em, t.em.x * t.s); else if (d > 4.0 * mn.light_radius_m) far_em = std::max(far_em, t.em.x * t.s); }
			LiveTrail To; for (auto& m : by["SA5B55"]) missile_feed(To, m, mn, mdc);
			Prims Pb = trail_primitives(To, by["SA5B55"].back().t + 1.0, mcfg);   // (burnt out)
			motor_light(To, by["SA5B55"].back().t + 1.0, mn, mdc, Pb);
			double out_em = 0; for (auto& t : Pb.tubes) out_em = std::max(out_em, t.em.x);
			std::printf("motor light: glow on the smoke near the nozzle %.2f, far back %.3f, after burnout %.3f\n", near_em, far_em, out_em);
			CHECK(near_em > 0.05 && far_em < 0.3 * near_em && out_em == 0, "motor light: near %.2f, far %.3f, burnt out %.3f", near_em, far_em, out_em);
			// another plume it passes (the project lead 2026-12-18: "light up the smoke around them ... other smoke plumes
			// they travel through"): a puff beside the nozzle lights, one far off does not
			auto puff_at = [&](const V3& c) { Prims P; Blob b{}; b.c = c; const V3 ax[3] = {V3(1, 0, 0), V3(0, 1, 0), V3(0, 0, 1)};
			                                  make_M(ax, V3(8, 8, 8), b.M); b.rho = 0.3; P.blobs.push_back(b); return P; };
			Prims nearP = puff_at(Tl.motor_p + V3(15, 0, 0)), farP = puff_at(Tl.motor_p + V3(2000, 0, 0));
			motor_light(Tl, tn, mn, mdc, nearP, 2.0); motor_light(Tl, tn, mn, mdc, farP, 2.0);
			std::printf("motor light on other smoke: a puff 15 m off %.3f, 2 km off %.5f\n", nearP.blobs[0].em.x, farP.blobs[0].em.x);
			CHECK(nearP.blobs[0].em.x > 0.05 && farP.blobs[0].em.x == 0.0, "motor light on other smoke: near %.3f, far %.5f", nearP.blobs[0].em.x, farP.blobs[0].em.x);
			// a smokeless motor's flame lights it all the same (an AIM-120C made smokeless, in warm air, burning)
			LiveTrail Ts; MissileIn ma = by["AIM_120C"].front(); ma.p.y = 1000; ma.flight = 4.0; ma.mo.ob = ma.mo.os = 0; ma.mo.cold = false;
			CHECK(motor_smoke(ma, mn).op == 0, "(the test's smokeless motor lays smoke)");
			missile_feed(Ts, ma, mn, mdc);
			Prims sP = puff_at(Ts.motor_p + V3(10, 0, 0));
			motor_light(Ts, ma.t, mn, mdc, sP, 2.0);
			CHECK(motor_burning(Ts, ma.t, mn) && sP.blobs[0].em.x > 0.05, "a smokeless motor lights no smoke: %.3f", sP.blobs[0].em.x);
		}
		{   // chaotic puffing along the path: neighbouring stretches of one age differ in width (not one smooth tube)
			Prims Pc = trail_primitives(T, by["SA5B55"].back().t + 3.0, mcfg);
			double jump = 0; int nj = 0;
			for (size_t k = 1; k < Pc.tubes.size(); k++) { jump += std::fabs(std::log(Pc.tubes[k].s / std::max(Pc.tubes[k - 1].s, 1e-6))); nj++; }
			jump /= std::max(nj, 1);
			std::printf("missile puffing: mean width jump between neighbouring stretches %.0f%%\n", 100.0 * (std::exp(jump) - 1.0));
			CHECK(nj > 10 && jump > 0.08, "the missile trail too uniform along its path: mean width jump %.0f%%", 100.0 * (std::exp(jump) - 1.0));
		}
		{   // billowing with age: the old smoke carries more of its smoke in puffs, and bigger ones, than the young
			const double tq = by["SA5B55"].back().t;
			Prims Py = trail_primitives(T, tq + 0.5, mcfg), Po = trail_primitives(T, tq + 15.0, mcfg);
			auto share = [](const Prims& Q) {   // (of all the smoke there: each shape's density over its volume)
				double b = 0, t = 0;
				for (auto& x : Q.blobs) b += x.rho * 5.568 / std::sqrt(std::max(x.M[0][0] * x.M[1][1] * x.M[2][2], 1e-30));
				for (auto& x : Q.tubes) t += x.rho * 3.14159 * x.s * x.s * len(x.b - x.a);
				return b / std::max(b + t, 1e-12);
			};
			const double sy = share(Py), so = share(Po);
			std::printf("missile billow: the puffs' share of the smoke %.2f young, %.2f after 15 s\n", sy, so);
			CHECK(so > sy + 0.1, "the missile trail does not billow with age: puffs' share %.2f young, %.2f old", sy, so);
		}
		{   // no joint cross-fade longer than 2 tube radii: a missile's 45 m segments once cross-faded over ~22 m, and each
		    // tube's thin core ran on through it - a line sticking out of every bend, ahead and behind
			double worst = 0;
			for (auto& t : P.tubes) worst = std::max(worst, std::max(t.ja, t.jb) / std::max(t.s, 1e-9));
			CHECK(worst <= 2.0 + 1e-9, "the SA-5's trail: a joint cross-fade of %.1f tube radii (at most 2)", worst);
		}
		{   // no needle-shaped puff: along the trail at most 3 x across (a missile's 45 m sample gaps once made them 100+ m
		    // long and half a metre wide - the leading spikes)
			double worst = 0;
			Prims Pq = trail_primitives(T, by["SA5B55"][40].t + 1.0, mcfg);
			for (auto& b : Pq.blobs) {
				// the eigen-extent of M (exp(-x'Mx)): the longest and shortest sigma from the largest / smallest eigenvalue
				double m[3][3]; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) m[i][j] = b.M[i][j];
				double tr = m[0][0] + m[1][1] + m[2][2], lmax = 0, lmin = 1e300;
				for (int k = 0; k < 64; k++) { (void)k; }
				// power iteration for the largest; the smallest via the largest of (tr*I - M)
				auto pit = [&](double sh) { double v[3] = {1, 0.7, 0.3}, l = 0; for (int it = 0; it < 200; it++) { double w[3];
					for (int i = 0; i < 3; i++) { w[i] = (sh > 0 ? sh * v[i] : 0) - (sh > 0 ? 1 : -1) * (m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2]); }
					l = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]); for (int i = 0; i < 3; i++) v[i] = w[i] / l; } return l; };
				lmax = pit(0); lmin = tr - pit(tr);
				if (lmin > 0) worst = std::max(worst, std::sqrt(lmax / lmin));
			}
			CHECK(!Pq.blobs.empty() || mcfg["damage_smoke"]["puffs_every"].d(0) <= 0, "the SA-5's trail: no puffs to check");
			CHECK(worst <= 3.0 + 1e-6, "the SA-5's trail: a puff %.1f times longer than wide (at most 3)", worst);
			std::printf("trail puffs: SA-5 %zu puffs, longest %.2f x its width\n", Pq.blobs.size(), worst);
		}
		Prims P2 = trail_primitives(T, tend + mdc.life_hi + 5.0, mcfg);
		CHECK(P2.tubes.empty() && P2.blobs.empty(), "the SA-5's trail still drawn after its smoke's life");
		// the AIM-9X's smoke: half as strong as the SA-5's (its motor's opacity 0.5) - laid so, whatever their sizes
		LiveTrail T9;
		for (auto& m : by["AIM_9X"]) missile_feed(T9, m, mc, mdc);
		CHECK(!T9.s.empty() && std::fabs(T9.s.back().op - 0.5) < 1e-9 && std::fabs(T.s.back().op - 1.0) < 1e-9, "the AIM-9X's smoke laid at %.2f (0.5), the SA-5's at %.2f (1.0)",
		      T9.s.empty() ? -1.0 : T9.s.back().op, T.s.back().op);
	}

	// ---------------------------------------------------------------- layer sharpening never goes outside the colours there
	{   // white exhaust 3 m in front of brown dust, thin puffs, opaque: the trend read off to the front overshot to black
		KBuf kb(6, 1.0);
		kb.add(2.0, 100.0, 0.4, V3(0.80, 0.80, 0.79));
		kb.add(2.0, 103.0, 0.4, V3(0.20, 0.17, 0.12));
		const V3 c = kb.colour();
		const V3 avg = kb.fc * (1.0 / kb.ftau);
		const double mean = kb.mt / kb.ftau, var = std::max(kb.mtt / kb.ftau - mean * mean, 0.0) + kb.mww / kb.ftau;
		const V3 cov = kb.ct * (1.0 / kb.ftau) - avg * mean;
		const V3 old = avg - cov * (1.0 * (1.0 - std::exp(-0.5 * kb.ftau)) / (std::sqrt(var) + 1e-3));
		std::printf("layer sharpening: pale over dark -> %.2f %.2f %.2f (the old trend: %.2f %.2f %.2f)\n", c.x, c.y, c.z, old.x, old.y, old.z);
		CHECK(c.x >= 0.2 - 1e-9 && c.x <= 0.8 + 1e-9 && c.z >= 0.12 - 1e-9 && c.z <= 0.79 + 1e-9, "layer sharpening outside the colours there: %.2f %.2f %.2f", c.x, c.y, c.z);
		KBuf kb2(6, 1.0);   // and the other way: dark in front of pale - never past white
		kb2.add(2.0, 100.0, 0.4, V3(0.20, 0.17, 0.12));
		kb2.add(2.0, 103.0, 0.4, V3(0.80, 0.80, 0.79));
		const V3 c2 = kb2.colour();
		CHECK(c2.x <= 0.8 + 1e-9 && c2.x >= 0.2 - 1e-9, "layer sharpening: dark over pale -> %.2f (outside 0.2 .. 0.8)", c2.x);
	}

	// ---------------------------------------------------------------- a ground launch's cloud
	{   // sized by its missile: an SA-11 (0.40 m) as tuned, a MANPADS (0.072 m) a small cloud that is still there
		const LaunchCfg l0(cfg);
		CHECK(std::fabs(l0.size_k(0.40) - 1.0) < 1e-9 && std::fabs(l0.size_k(0.0) - 1.0) < 1e-9, "launch cloud: an SA-11 / unknown diameter not at full size (%.3f, %.3f)", l0.size_k(0.40), l0.size_k(0.0));
		LaunchCloud C;
		C.seed = 777; C.t0 = 100.0; C.acc = 90.0; C.wind = V3(3, 0, 1); C.u = norm(V3(0.35, 0.92, 0.15)); C.p0 = V3(1000, 142.5, 2000);
		C.ground.n = 1; C.ground.step = 50; C.ground.cx = 1000; C.ground.cz = 2000; C.ground.h = {140.0};
		auto extent = [&](double k, int& n) {
			const LaunchCfg c = l0.scaled(k);
			double R = 0; n = 0;
			for (int i = 0; i < c.n_exh + c.n_dust; i++) { LaunchPuff q; if (!launch_puff(C, i, C.t0 + 3.0, c, q)) continue; n++; R = std::max(R, len(V3(q.c.x - C.p0.x, 0, q.c.z - C.p0.z)) + q.sig.x); }
			return R;
		};
		{   // one site's older clouds thinned (launch_cloud.site): whole at keep 1, about keep of the puffs at full density
			// at keep 0.3, and the smoke falling smoothly in between - no puff popping out
			const LaunchCfg c = l0;
			auto total = [&](double keep, int& n, double& rmax) {
				LaunchCloud D = C; D.keep = keep;
				double a = 0; n = 0; rmax = 0;
				for (int i = 0; i < c.n_exh + c.n_dust; i++) { LaunchPuff q; if (!launch_puff(D, i, D.t0 + 6.0, c, q)) continue; n++; a += q.rho * q.sig.x; }
				return a;
			};
			int n1 = 0, n3 = 0, nn = 0; double r = 0;
			const double a1 = total(1.0, n1, r), a3 = total(c.site_keep, n3, r);
			double worst = 0, prev = a1;
			for (int k = 1; k <= 200; k++) { const double a = total(1.0 - (1.0 - c.site_keep) * k / 200.0, nn, r); worst = std::max(worst, std::fabs(prev - a) / a1); prev = a; }
			std::printf("launch site: a cloud whole %d puffs, thinned to keep %.2f: %d puffs, %.0f%% of its smoke; biggest step %.2f%% of it\n", n1, c.site_keep, n3, 100.0 * a3 / a1, 100.0 * worst);
			CHECK(c.site_on && n3 < 0.5 * n1 && a3 > 0.15 * a1 && a3 < 0.5 * a1 && worst < 0.03, "launch site: %d -> %d puffs, %.2f of the smoke, step %.3f", n1, n3, a3 / a1, worst);
		}
		{   // the launch cloud in a surface wind: the exhaust fades faster; the heavy dust lingers, smeared along the wind's
			// path, and its puffs drift off the wind's line
			LaunchCloud Wc = C, Cc = C; Wc.wind = V3(15, 0, 0); Cc.wind = V3();
			double ew = 0, ec = 0, dw = 0, dc2 = 0, xmin = 1e9, xmax = -1e9, cxmin = 1e9, cxmax = -1e9, zmin = 1e9, zmax = -1e9;
			for (int i = 0; i < l0.n_exh + l0.n_dust; i++) {
				const bool du = i >= l0.n_exh;
				LaunchPuff q, q0;
				const bool hw = launch_puff(Wc, i, Wc.t0 + 10.0, l0, q), hc = launch_puff(Cc, i, Cc.t0 + 10.0, l0, q0);
				if (hc) (du ? dc2 : ec) += q0.rho * q0.sig.x * q0.sig.z;
				if (hw) { (du ? dw : ew) += q.rho * q.sig.x * q.sig.z; if (du) { xmin = std::min(xmin, q.c.x); xmax = std::max(xmax, q.c.x); } }
				if (hw && hc) { zmin = std::min(zmin, q.c.z - q0.c.z); zmax = std::max(zmax, q.c.z - q0.c.z); }
				if (hw && hc && du) { cxmin = std::min(cxmin, q.c.x - q0.c.x); cxmax = std::max(cxmax, q.c.x - q0.c.x); }   // (how far each dust puff is carried)
			}
			std::printf("launch cloud in 15 m/s at 10 s: exhaust %.0f%% of calm, dust %.0f%%; dust carried %.0f m along the wind at its least .. most apart (smear), extent %.0f m; puffs %.0f m across it\n",
			            100.0 * ew / ec, 100.0 * dw / dc2, cxmax - cxmin, xmax - xmin, zmax - zmin);
			CHECK(l0.wfade_ref > 0 && ew < 0.7 * ec && dw > 0.7 * dc2 && (cxmax - cxmin) > 40.0 && zmax - zmin > 20.0,
			      "launch cloud in wind: exhaust %.2f, dust %.2f of calm, smear %.0f m, %.0f m across", ew / ec, dw / dc2, cxmax - cxmin, zmax - zmin);
		}
		const double km = l0.size_k(0.072);
		int nb = 0, nm = 0;
		const double Rb = extent(1.0, nb), Rm = extent(km, nm);
		std::printf("launch cloud size: Buk %.1f m across at 3 s (%d puffs), MANPADS %.1f m (%d puffs, x%.2f)\n", 2 * Rb, nb, 2 * Rm, nm, km);
		CHECK(km < 0.3 && nm >= 4 && Rm > 0 && Rm < 0.45 * Rb, "launch cloud: a MANPADS' cloud %.1f m (Buk %.1f m), %d puffs", Rm, Rb, nm);
	}
	{
		const LaunchCfg lc(cfg);
		CHECK(lc.on, "launch_cloud off in the config");
		LaunchCloud C;
		C.seed = 12345; C.t0 = 100.0; C.acc = 90.0; C.wind = V3(3, 0, 1);
		C.u = norm(V3(0.35, 0.92, 0.15));
		C.p0 = V3(1000, 142.5, 2000);
		C.ground.n = 1; C.ground.step = 50; C.ground.cx = 1000; C.ground.cz = 2000; C.ground.h = {140.0};
		const Light Lt(cfg);
		int under = 0, n2 = 0, n30 = 0, n80 = 0, dust = 0, white = 0;
		double reach2 = 0, reach20 = 0, hi30 = 0, rise_seen = 0;
		for (double t : {0.3, 1.0, 2.0, 3.0, 5.0, 10.0, 20.0, 30.0, 45.0, 80.0}) {
			Prims P;
			launch_primitives(C, C.t0 + t, lc, Lt, P, false);
			const int nl = lc.n_exh + lc.n_dust;
			for (int i = 0; i < nl; i++) {
				LaunchPuff q;
				if (!launch_puff(C, i, C.t0 + t, lc, q)) continue;
				if (q.c.y < 140.0 + 0.55 * q.sig.y - 1e-6) under++;
				const double R = len(V3(q.c.x - C.p0.x, 0, q.c.z - C.p0.z));
				if (t == 2.0) { reach2 = std::max(reach2, R); n2++; }
				if (t == 10.0) reach20 = std::max(reach20, R);   // (10 s: it is gone by 18 s since 2026-12-18, "hanging around the launch site too much")
				if (t == 10.0) { hi30 = std::max(hi30, q.c.y - 140.0); n30++; }
				// the roll: a struck puff lifted off the ground by its vortex (above its own resting height)
				if (t >= 1.0 && t <= 4.0 && std::fabs(q.ax[1].y - 1.0) < 1e-9 && q.c.y - 140.0 < 30.0) rise_seen = std::max(rise_seen, q.c.y - 140.0 - 0.55 * q.sig.y);
				if (q.alb.x > q.alb.z + 0.05) dust++; else if (q.alb.x > 0.55) white++;   // (exhaust: neutral, above the grey dust - albedo 0.62 since 2026-12-18, "too white")
			}
			if (t == 80.0) n80 = int(P.blobs.size());
		}
		std::printf("launch cloud: %d puffs at 2 s reaching %.0f m, %.0f m at 10 s; at 10 s %d puffs, highest %.1f m above the ground; rolled up to %.1f m; %d dust, %d exhaust sightings\n",
		            n2, reach2, reach20, n30, hi30, rise_seen, dust, white);
		CHECK(under == 0, "launch cloud: %d puffs under the ground", under);
		CHECK(n2 > 10 && reach20 > reach2 + 15.0, "launch cloud: not spreading out from the site (%.0f m at 2 s, %.0f m at 10 s)", reach2, reach20);
		// (its hot edges curl up while hot - the project lead 2026-12-17 - but it is no column: under 35 m)
		CHECK(n30 > 10 && hi30 < 50.0, "launch cloud: no low blanket at 10 s (%d puffs, highest %.1f m)", n30, hi30);
		{   // hot gas expanding from the nozzle, never a puff appearing at full size: small at 0.1 s, many times bigger by 2 s
			double r01 = 0, r2 = 0; int n01 = 0;
			for (int i = 0; i < lc.n_exh + lc.n_dust; i++) {
				LaunchPuff q;
				if (launch_puff(C, i, C.t0 + 0.1, lc, q)) { r01 = std::max(r01, q.sig.x); n01++; }
				if (launch_puff(C, i, C.t0 + 2.0, lc, q)) r2 = std::max(r2, q.sig.x);
			}
			std::printf("launch cloud expanding: %d puffs at 0.1 s, the biggest %.1f m; the biggest at 2 s %.1f m\n", n01, r01, r2);
			CHECK(n01 > 0 && r01 < 3.0 && r2 > 4.0 * r01, "launch cloud: not expanding from the nozzle (%.1f m at 0.1 s, %.1f m at 2 s)", r01, r2);
		}
		{   // the edge curls up like rising hot air (the project lead 2026-12-18): at 6 s the outer third of the puffs higher
			// than the inner third
			std::vector<std::pair<double, double>> rh;   // (distance out, height)
			for (int i = 0; i < lc.n_exh; i++) { LaunchPuff q; if (launch_puff(C, i, C.t0 + 6.0, lc, q)) rh.push_back({len(V3(q.c.x - C.p0.x, 0, q.c.z - C.p0.z)), q.c.y - 140.0}); }
			std::sort(rh.begin(), rh.end());
			const size_t k3 = rh.size() / 3;
			double in = 0, out = 0;
			for (size_t i = 0; i < k3; i++) { in += rh[i].second; out += rh[rh.size() - 1 - i].second; }
			std::printf("launch cloud edge: inner third %.1f m up, outer third %.1f m up at 6 s\n", in / std::max<size_t>(k3, 1), out / std::max<size_t>(k3, 1));
			CHECK(k3 > 5 && out > 1.5 * in + 2.0 * k3 / k3, "launch cloud: the edge does not curl up (inner %.1f m, outer %.1f m)", in / std::max<size_t>(k3, 1), out / std::max<size_t>(k3, 1));
		}
		CHECK(rise_seen > 1.0, "launch cloud: no roll up off the ground at the front (%.1f m)", rise_seen);
		CHECK(dust > 0 && white > 0, "launch cloud: dust %d, exhaust %d - should have both", dust, white);
		CHECK(n80 == 0, "launch cloud: %d puffs left after its life", n80);
		{   // the dust lingers after the exhaust has gone (the project lead 2026-12-18: "make the dust cloud linger longer")
			int d30 = 0, e30 = 0;
			for (int i = 0; i < lc.n_exh + lc.n_dust; i++) { LaunchPuff q; if (launch_puff(C, i, C.t0 + 30.0, lc, q)) (i >= lc.n_exh ? d30 : e30)++; }
			std::printf("launch cloud at 30 s: %d dust puffs, %d exhaust\n", d30, e30);
			CHECK(lc.dust_life_s > lc.life_s && d30 > 10 && e30 == 0, "launch cloud at 30 s: %d dust, %d exhaust (dust should linger, exhaust be gone)", d30, e30);
		}
		{   // it keeps spreading and thinning: wider and thinner at 40 s than at 15 s (never a pocket that sits)
			double w15 = 0, w40 = 0, d15 = 0, d40 = 0; int k15 = 0, k40 = 0;
			for (int i = 0; i < lc.n_exh + lc.n_dust; i++) {
				LaunchPuff q;
				if (launch_puff(C, i, C.t0 + 4.0, lc, q)) { w15 = std::max(w15, len(V3(q.c.x - C.p0.x, 0, q.c.z - C.p0.z)) + q.sig.x); d15 += q.rho * q.sig.y; k15++; }
				if (launch_puff(C, i, C.t0 + 10.0, lc, q)) { w40 = std::max(w40, len(V3(q.c.x - C.p0.x, 0, q.c.z - C.p0.z)) + q.sig.x); d40 += q.rho * q.sig.y; k40++; }
			}
			d15 /= std::max(k15, 1); d40 /= std::max(k40, 1);
			std::printf("launch cloud spreading: %.0f m wide at 4 s, %.0f m at 10 s; opacity through a puff %.3f -> %.3f\n", w15, w40, d15, d40);
			CHECK(w40 > w15 + 5.0 && d40 < 0.8 * d15,   /* (it lingers as long as the trail: the project lead 2026-12-17) */ "launch cloud: not spreading and thinning (%.0f -> %.0f m, %.3f -> %.3f)", w15, w40, d15, d40);
		}
		{   // the blast's thrown bits: chunks up in the air at 1 s, on (never in) the ground by 4 s, gone by 12; embers glowing early, out by 5 s
			int air1 = 0, under = 0, ch4 = 0, emb05 = 0, emb5 = 0; double hmax = 0;
			for (double t : {0.5, 1.0, 4.0, 5.0, 12.5}) {
				Prims Q; launch_debris(C, C.t0 + t, lc, Lt, Q);
				for (auto& b : Q.blobs) {
					const bool ember = b.em.x > 0;
					if (!ember && b.c.y < 140.0 - 1e-6) under++;
					if (t == 1.0 && !ember && b.c.y > 141.0) { air1++; hmax = std::max(hmax, b.c.y - 140.0); }
					if (t == 4.0 && !ember) ch4++;
					if (t == 0.5 && ember) emb05++;
					if (t == 5.0 && ember) emb5++;
					if (t == 12.5) under += 1000;   // (nothing left)
				}
			}
			std::printf("launch debris: %d chunks in the air at 1 s (up to %.0f m), %d lying at 4 s, %d embers at 0.5 s, %d at 5 s\n", air1, hmax, ch4, emb05, emb5);
			CHECK(under == 0 && air1 > 10 && ch4 > 0 && emb05 > 5 && emb5 == 0, "launch debris: underground/leftover %d, in the air %d, lying %d, embers %d -> %d", under, air1, ch4, emb05, emb5);
		}
		{   // seen from 5 km (a pixel there ~4.4 m across): the chunks fade or go, never solid dots widened to a pixel
			Prims Qn, Qf; launch_debris(C, C.t0 + 1.0, lc, Lt, Qn); launch_debris(C, C.t0 + 1.0, lc, Lt, Qf, C.p0 + V3(0, 3000, 4000), 2.0 * std::tan(0.5 * 0.9) / 1080.0);
			int near_n = 0, far_n = 0; double far_rho = 0, near_rho = 0;
			for (auto& b : Qn.blobs) if (b.em.x <= 0) { near_n++; near_rho += b.rho; }
			for (auto& b : Qf.blobs) if (b.em.x <= 0) { far_n++; far_rho += b.rho; }
			std::printf("launch debris from 5 km: %d of %d chunks drawn, %.4f of their density\n", far_n, near_n, far_rho / std::max(near_rho, 1e-12));
			CHECK(far_n < near_n / 2 && far_rho < 0.05 * near_rho, "launch debris from 5 km: %d of %d chunks, %.3f of the density", far_n, near_n, far_rho / std::max(near_rho, 1e-12));
			// and the embers: their glow as small as they are, never a whole glowing pixel (the project lead 2026-12-18:
			// at distance the dust "look[s] like glowing embers but not up close")
			Prims En, Ef; launch_debris(C, C.t0 + 0.5, lc, Lt, En); launch_debris(C, C.t0 + 0.5, lc, Lt, Ef, C.p0 + V3(0, 3000, 4000), 2.0 * std::tan(0.5 * 0.9) / 1080.0);
			double near_em = 0, far_em = 0; int near_e = 0;
			for (auto& b : En.blobs) if (b.em.x > 0) { near_em += b.em.x; near_e++; }
			for (auto& b : Ef.blobs) if (b.em.x > 0) far_em += b.em.x;
			std::printf("launch embers from 5 km: %.5f of their glow\n", far_em / std::max(near_em, 1e-12));
			CHECK(near_e > 5 && far_em < 0.01 * near_em, "launch embers from 5 km keep %.3f of their glow (%d near)", far_em / std::max(near_em, 1e-12), near_e);
		}
		{   // up in the air (an aircraft's launch): the jet meets no ground - no dust, nothing rolls along it
			LaunchCloud A = C; A.p0.y = 140.0 + 3000.0; int d2 = 0;
			for (int i = lc.n_exh; i < lc.n_exh + lc.n_dust; i++) { LaunchPuff q; if (launch_puff(A, i, A.t0 + 5.0, lc, q)) d2++; }
			CHECK(d2 == 0, "launch cloud high up: %d dust puffs", d2);
		}
	}

	// ---------------------------------------------------------------- the crash-site fire: where it comes down with fuel
	// (off in the config since 2026-12-17 - "killing performance and just looks like hot air balloons"; checked switched on)
	{
		Json ccfg = cfg;
		{ Json on; on.type = Json::Bool; on.b = true; ccfg.obj["wreck"].obj["crash"].obj["enabled"] = on; }
		const WreckCfg kf(ccfg);
		const WreckCfg koff(cfg);
		const Light Lf(cfg);
		auto crash = [&](double kg, Wreck& W, double& s) {
			KillIn k; k.a = plane(100.0, V3(0, 600, 0), V3(150, -60, 0), 1.0);
			k.a.id = 94; k.a.span = 14; k.a.length = 18; k.a.mass = 15000; k.a.type = "crash_test"; k.a.agl = 400; k.a.wind = V3(6, 0, 0);
			k.g_step = 500; for (int i = 0; i < 12; i++) k.ground.push_back(200.0);
			k.fuel_kg = kg; k.fuel_max = 4000;
			W = make_wreck(k, kf, dc, nullptr);
			for (s = 100.0; s < 160.0 && W.bodies[0].landed_t < 0; s += 1.0 / 30) advance(W, s, kf, dc);
		};
		Wreck W; double s = 0;
		crash(3000.0, W, s);
		CHECK(W.bodies[0].landed_t > 0, "the crash test wreck never came down");
		{ Prims P0; crash_primitives(W, W.bodies[0].landed_t - 0.5, kf, Lf, P0, false); CHECK(P0.blobs.empty(), "crash fire before it came down (%zu)", P0.blobs.size()); }
		const double t0 = W.bodies[0].landed_t, burn = W.crash_burn(kf);
		// the smoke comes off the fires on the ground as damage-smoke trails (crash_smoke_feed), one per fire on its path
		std::vector<std::shared_ptr<LiveTrail>> trails;
		double ft = t0;
		auto feed_to = [&](double t) { for (; ft < t; ft += 1.0 / 30) crash_smoke_feed(W, kf, dc, ft, trails); };
		auto look = [&](double t, double& glow, double& top, double& down, double& alb) {
			feed_to(t);
			Prims P; crash_primitives(W, t, kf, Lf, P, false);
			glow = 0; top = -1e9; down = -1e9; alb = 0; int ns = 0;
			for (auto& b : P.blobs) glow += std::max({b.em.x, b.em.y, b.em.z});
			{   // (the smoke: one sheet off the burning slick)
				Prims T; crash_smoke_primitives(W, t, kf, dc, Lf, T, false);
				const double age_from = t - 20.0;   // (its smoke laid in the last 20 s: what is there now)
				(void)age_from;
				for (auto& tb : T.tubes) { top = std::max(top, std::max(tb.a.y, tb.b.y) - W.bodies[0].p.y); down = std::max(down, std::max(tb.a.x, tb.b.x) - W.bodies[0].p.x); }
				for (auto& b : T.blobs) { top = std::max(top, b.c.y - W.bodies[0].p.y); down = std::max(down, b.c.x - W.bodies[0].p.x); }
				// (the colour of the young smoke, laid in the last 5 s: burning dark, smouldering grey)
				for (auto& tb : T.tubes) if (tb.em.x <= 0) { alb += tb.col.y; ns++; }
			}
			if (ns) alb /= ns;
			return P.blobs.size();
		};
		double g1, h1, d1, a1, g2, h2, d2, a2, g3, h3, d3, a3;
		look(t0 + 40.0, g1, h1, d1, a1);
		CHECK(g1 > 0 && h1 > 100 && d1 > 50, "40 s after the crash: flames %.1f, smoke %.0f m up, %.0f m downwind (should burn, rise > 100 m, lean > 50 m downwind)", g1, h1, d1);
		{   // it mushrooms: smoke that has reached the ceiling has spread far wider than smoke still on its way up
			Prims T; crash_smoke_primitives(W, t0 + 60.0, kf, dc, Lf, T, false);
			double r_top = 0, r_mid = 1e9, ztop = -1e9;
			for (auto& tb : T.tubes) ztop = std::max(ztop, tb.a.y);
			for (auto& tb : T.tubes) { if (tb.a.y > 0.9 * ztop) r_top = std::max(r_top, tb.s); else if (tb.a.y > 0.3 * (ztop - W.bodies[0].p.y) + W.bodies[0].p.y && tb.a.y < 0.6 * (ztop - W.bodies[0].p.y) + W.bodies[0].p.y) r_mid = std::min(r_mid, tb.s); }
			CHECK(r_top > 2.0 * r_mid && r_mid < 1e8, "the crash smoke does not mushroom (top %.0f m wide, halfway up %.0f m)", r_top, r_mid);
		}
		look(t0 + burn + 30.0, g2, h2, d2, a2);
		CHECK(g2 == 0 && h2 > 0, "smouldering: flames %.1f, smoke %.0f m up - should be no flames, smoke still rising", g2, h2);
		const size_t n3 = look(W.crash_end(kf) + 0.5, g3, h3, d3, a3);
		CHECK(n3 == 0, "the crash site still drawn after it ended (%zu)", n3);
		// smooth: no flame tongue or puff jumps on in one frame (60 fps)
		std::map<uint32_t, double> last, peak, worst;
		for (double t = t0 + 10.0; t < t0 + 16.0; t += 1.0 / 60) {
			Prims P; crash_primitives(W, t, kf, Lf, P, false);
			std::map<uint32_t, double> now;
			for (auto& b : P.blobs) if (b.em.x > 0) now[b.key] += b.em.x;
			for (auto& [k, g] : now) peak[k] = std::max(peak[k], g);
			if (!last.empty()) { std::set<uint32_t> ks; for (auto& [k, g] : now) ks.insert(k); for (auto& [k, g] : last) ks.insert(k);
				for (auto k : ks) worst[k] = std::max(worst[k], std::fabs((now.count(k) ? now[k] : 0) - (last.count(k) ? last[k] : 0))); }
			last = now;
		}
		double wmax = 0; for (auto& [k, w] : worst) if (peak[k] > 0) wmax = std::max(wmax, w / peak[k]);
		CHECK(wmax < 0.2, "a crash-fire tongue jumps %.0f%% of its peak in one frame (should swell, not flash)", wmax * 100);
		{ Prims P; crash_primitives(W, t0 + 40.0, koff, Lf, P, false); CHECK(koff.crash_on || P.blobs.empty(), "the crash fire switched off, yet drawn (%zu)", P.blobs.size()); }
		Wreck E; double se = 0;
		crash(0.0, E, se);
		{ Prims P; crash_primitives(E, E.bodies[0].landed_t + 20.0, kf, Lf, P, false); CHECK(P.blobs.empty(), "no fuel, yet a crash fire (%zu)", P.blobs.size()); }
		std::printf("crash fire: burns %.0f s; at 40 s smoke %.0f m up, %.0f m downwind; worst flame step %.0f%%/frame\n", burn, h1, d1, wmax * 100);
	}

	// ---------------------------------------------------------------- the fire catches 1..5 s on, flares up; its smoke builds up
	{
		const WreckCfg kr(cfg_real);
		const Light Lr(cfg_real);
		KillIn k; k.a = plane(100.0, V3(0, 3000, 0), V3(200, -20, 0), 1.0);
		k.a.id = 91; k.a.span = 10; k.a.length = 15; k.a.mass = 12000; k.a.type = "ignition_test"; k.a.agl = 2800; k.a.wind = V3(5, 0, -3);
		k.g_step = 500; for (int i = 0; i < 12; i++) k.ground.push_back(200.0);
		Wreck W = make_wreck(k, kr, dc, nullptr);
		const double on = W.t_ign - W.t_kill;
		CHECK(on >= kr.onset_lo - 1e-9 && on <= kr.onset_hi + 1e-9 && kr.onset_lo >= 1.0 && kr.onset_hi <= 5.0, "the fire catches %.2f s after the kill (config %.1f .. %.1f)", on, kr.onset_lo, kr.onset_hi);
		auto glow_at = [&](double t, double* smoke) {
			double s0 = 100.0;
			Wreck V = W;
			for (; s0 < t; s0 += 1.0 / 30) advance(V, s0, kr, dc);
			Prims P;
			fireball_primitives(V, s0, kr, Lr, P, false);
			burning_primitives(V, 0, s0, kr, Lr, P, false);
			Prims T = trail_primitives(*V.bodies[0].trail, s0, cfg_real);
			double g = 0;
			for (auto& b : P.blobs) g += std::max({b.em.x, b.em.y, b.em.z});
			for (auto& b : T.blobs) g += std::max({b.em.x, b.em.y, b.em.z});
			for (auto& t : T.tubes) if (t.fire) g += t.em.x;
			if (smoke) { *smoke = 0; for (auto& tb : T.tubes) if (!tb.fire) *smoke = std::max(*smoke, tb.rho * tb.s); for (auto& b : T.blobs) *smoke = std::max(*smoke, b.rho); }
			return g;
		};
		double sm_before = 0, sm_early = 0, sm_late = 0;
		const double g_before = glow_at(W.t_ign - 0.3, &sm_before), g_early = glow_at(W.t_ign + 0.4, &sm_early), g_full = glow_at(W.t_ign + 3.5, &sm_late);
		CHECK(g_before == 0 && sm_before < 1e-9, "before the fire catches: glow %.2f, smoke %.4f (should be none)", g_before, sm_before);
		CHECK(g_early > 0 && g_early < 0.6 * g_full, "the fire flaring up: %.1f just after it catches, %.1f at full (should start small)", g_early, g_full);
		CHECK(sm_early < 0.6 * sm_late, "its smoke building up: %.3f just after, %.3f later", sm_early, sm_late);
		std::printf("ignition: %.1f s after the kill; glow %.1f -> %.1f, smoke %.3f -> %.3f\n", on, g_early, g_full, sm_early, sm_late);
	}

	// ---------------------------------------------------------------- our smoke hides our fire; the fire lights the smoke
	{
		auto ball = [](V3 c, double r, double rho, V3 em) {
			Blob B; B.c = c; const V3 ax[3] = {V3(1, 0, 0), V3(0, 1, 0), V3(0, 0, 1)}; make_M(ax, V3(r, r, r), B.M);
			B.rho = rho; B.alb = V3(0.03, 0.03, 0.03); B.col = B.alb; B.em = em; return B;
		};
		auto glow_of = [&](double z_fire, double z_smoke, double rho) {
			Prims P;
			P.blobs.push_back(ball(V3(0, 0, z_fire), 2.0, 0.01, V3(3, 1.5, 0.3)));
			P.blobs.push_back(ball(V3(0, 0, z_smoke), 6.0, rho, V3()));
			const Shaded sh = shade(V3(), V3(0, 0, 1), 1e7, P);
			return sh.col.x;
		};
		const double bare = glow_of(100, 400, 0.0), behind = glow_of(100, 60, 3.0), front = glow_of(100, 200, 3.0);
		CHECK(behind < 0.25 * bare && front > 0.8 * bare, "our fire through our dense smoke: bare %.2f, behind the smoke %.2f, in front of it %.2f", bare, behind, front);
		Prims F;
		F.blobs.push_back(ball(V3(0, 0, 0), 2.0, 0.01, V3(3, 1.5, 0.3)));
		F.blobs.push_back(ball(V3(3, 0, 0), 3.0, 1.0, V3()));
		F.blobs.push_back(ball(V3(200, 0, 0), 3.0, 1.0, V3()));
		fire_light(F, 0.25);
		CHECK(F.blobs[1].em.x > 0.05 && F.blobs[2].em.x < 0.01 * F.blobs[1].em.x && F.blobs[1].em.x > F.blobs[1].em.z,
		      "the fire's light on smoke beside it %.3f, 200 m off %.4f (should light what is near, warm)", F.blobs[1].em.x, F.blobs[2].em.x);
	}

	// ---------------------------------------------------------------- the hook's packet
	{
		AirIn a;
		unsigned long long seq = 0;
		const char* ok = "MFXA1 12 104.2500 16777731 1 100.5 3000.0 -250.25 200.0 0.0 10.0 0.9988 0.0 0.0499 2999.0 0.420 11.36 17.32 14000 3.50 -2.25 MiG-29S";
		CHECK(parse_air_packet(ok, a, seq), "a good aircraft packet refused");
		{   // a fire's plume: rises fast off the fire, slower and slower higher up (w ~ z^-1/3), never down
			const double z1 = plume_z(9.0, 4.0, 1.0), z10 = plume_z(9.0, 4.0, 10.0), z11 = plume_z(9.0, 4.0, 11.0), z40 = plume_z(9.0, 4.0, 40.0);
			CHECK(plume_z(9.0, 4.0, 0.0) == 0.0 && z1 > 5.0 && z10 > z1 && z40 > z10, "plume height: %.1f, %.1f, %.1f m after 1, 10, 40 s", z1, z10, z40);
			CHECK(z11 - z10 < z1, "the plume does not slow with height (%.1f m in the 11th s, %.1f m in the 1st)", z11 - z10, z1);
		}
		{   // the motor's light on its smoke: at night only, fading through twilight (none by day)
			auto at = [&](double el) {
				Json c = cfg;
				Json sun; sun.type = Json::Obj; Json e; e.type = Json::Num; e.num = el; sun.obj["elevation"] = e;
				c.obj["light"].type = Json::Obj; c.obj["light"].obj["live_sun"] = sun;
				return MotorSmokeCfg(c).light_glow;
			};
			const double day = at(30.0), dusk = at(0.0), night = at(-10.0);
			CHECK(day == 0.0 && night > 0.0 && dusk > 0.0 && dusk < night, "motor light by the sun: day %.3f, dusk %.3f, night %.3f", day, dusk, night);
		}
		{   // a kill long after the first damage (lost control, fell later): no wreck effects; within 10 s: drawn
			const WreckCfg wc(cfg);
			CHECK(wc.lethal_within_s == 10.0, "lethal_within_s default");
			CHECK(!late_kill(-1, 50.0, wc) && !late_kill(40.0, 49.0, wc) && !late_kill(40.0, 50.0, wc), "a kill within 10 s of the hit, or never seen damaged, not drawn");
			CHECK(late_kill(40.0, 50.5, wc) && late_kill(10.0, 200.0, wc), "a kill long after the first damage drawn");
			CHECK(!late_kill(300.0, 20.0, wc), "a mission restart (kill before the old damage) treated as late");
		}
		CHECK(seq == 12 && a.id == 16777731ull && a.kind == 1 && std::fabs(a.t - 104.25) < 1e-9 && std::fabs(a.p.z + 250.25) < 1e-9 &&
		      std::fabs(a.damage - 0.42) < 1e-9 && std::fabs(a.span - 11.36) < 1e-9 && std::fabs(a.mass - 14000) < 1e-9 &&
		      std::fabs(a.wind.x - 3.5) < 1e-9 && std::fabs(a.wind.z + 2.25) < 1e-9 && a.type == "MiG-29S", "aircraft packet read wrong");
		CHECK(!parse_air_packet("MFXA1 12 104.25 1 3 0 0 0 0 0 0 1 0 0 0 0 -1 -1 -1 0 0 x", a, seq), "kind 3 accepted");
		CHECK(!parse_air_packet("MFXA1 12 104.25 1 1 nan 0 0 0 0 0 1 0 0 0 0 -1 -1 -1 0 0 x", a, seq), "NaN position accepted");
		CHECK(!parse_air_packet("MFXA1 12 104.25 1 1 0 0 0 0 0 0 1 0 0 0 0 -1 -1 -1 0 0", a, seq), "packet without a type accepted");
		CHECK(!parse_air_packet("MFXA1 12 104.25 1 1 0 0 0 5000 0 0 1 0 0 0 0 -1 -1 -1 0 0 x", a, seq), "5 km/s aircraft accepted");
		CHECK(!parse_air_packet("MFXC1 1 2 3", a, seq), "camera packet read as an aircraft");
		// what the REAL hook sent (tests/check.py writes it from tests/hook_sim.lua): every line parses, and means what
		// the hook meant - a jet (kind 1, 200 m/s north, hit: damage 0.6) and a hovering helicopter (kind 2)
		std::ifstream f(std::string(root) + "/addon/tests/data/lua_aircraft.txt");
		std::string line;
		int n = 0, jets = 0, helos = 0, hit = 0;
		WakeField wf;
		LiveTrail T;
		while (std::getline(f, line)) {
			if (line.empty()) continue;
			n++;
			AirIn b;
			if (!parse_air_packet(line.c_str(), b, seq)) { CHECK(false, "the hook's aircraft line does not parse: %s", line.c_str()); continue; }
			if (b.kind == 1) { jets++; CHECK(b.type == "MiG-29S" && std::fabs(b.span - 11.36) < 1e-9 && std::fabs(b.mass - 14000) < 1e-9 && std::fabs(b.f.x - 1) < 1e-9, "jet line read wrong: %s", line.c_str()); }
			if (b.kind == 2) { helos++; CHECK(b.type == "Mi-8MT" && std::fabs(b.agl - 300) < 1e-9 && len(b.v) == 0, "helicopter line read wrong: %s", line.c_str()); }
			if (b.damage > 0) { hit++; CHECK(std::fabs(b.damage - 0.6) < 1e-9 && std::fabs(b.v.x - 200) < 1e-6, "hit jet line read wrong: %s", line.c_str()); }
			wf.update(b, wc);
			if (b.id == 401) trail_feed(T, b, dc);
		}
		CHECK(n == 6 && jets == 4 && helos == 2 && hit == 2, "hook's aircraft lines: %d (%d jets, %d helicopters, %d hit)", n, jets, helos, hit);
		CHECK(!wf.air.empty() && !T.s.empty() && T.sev_max > 0, "the hook's packets made no wake / no damage smoke");
	}

	// ---------------------------------------------------------------- the vortex pair's tracer map
	PairMap pm;
	{
		const auto t0 = std::chrono::steady_clock::now();
		pm.build();
		const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
		CHECK(pm.ready(), "tracer map not built");
		std::printf("tracer map: %d x %d x %d built in %.0f ms\n", PairMap::NY, PairMap::NZ, PairMap::NS, ms);
		CHECK(ms < 4000, "tracer map takes %.0f ms to build (built when the renderer loads)", ms);
		double dy, dz;
		// between the vortices: carried down with the pair (within about a span of it)
		for (double s : {1.0, 2.0, 4.0}) {
			pm.lookup(0.0, 0.0, s, dy, dz);
			CHECK(dz < -(s - 1.1) && dz > -(s + 1.1) && std::fabs(dy) < 0.05, "middle of the pair: (%.2f, %.2f) after sinking %.1f spans", dy, dz, s);
		}
		// just inboard of the right vortex: goes down at first (the pair's downwash between its vortices)
		pm.lookup(0.3, 0.0, 0.05, dy, dz);
		CHECK(dz < -0.02, "air inboard of the right vortex does not go down (dz %.3f)", dz);
		// just outboard of the right vortex: goes up at first
		// (half a span out: closer in, a particle turns faster than the table's sinking steps follow - smoke there smears)
		pm.lookup(1.0, 0.0, 0.1, dy, dz);
		CHECK(dz > 0.0, "air outboard of the right vortex does not go up (dz %.3f)", dz);
		// mirror symmetry
		double dy2, dz2;
		pm.lookup(0.73, -0.41, 2.6, dy, dz);
		pm.lookup(-0.73, -0.41, 2.6, dy2, dz2);
		CHECK(std::fabs(dy + dy2) < 1e-4 && std::fabs(dz - dz2) < 1e-4, "not mirror-symmetric: (%.4f, %.4f) vs (%.4f, %.4f)", dy, dz, dy2, dz2);
		// close to a core: it winds round it (distance to the core, in the pair's frame, about kept)
		pm.lookup(0.62, 0.05, 1.5, dy, dz);
		const double r0c = std::hypot(0.12, 0.05), r1c = std::hypot(0.62 + dy - 0.5, 0.05 + dz + 1.5);
		CHECK(std::fabs(r1c - r0c) < 0.08, "air near a core does not wind round it (%.3f -> %.3f spans from it)", r0c, r1c);
		// against an independent fine-step trace of the same pair (away from the cores, where the table is meant to be
		// exact): the drift a passing pair leaves, out to several spans
		{
			double worst = 0;
			for (auto [y0, z0, s] : std::vector<std::array<double, 3>>{{2.5, 2.5, 4}, {2.5, 0, 4}, {0, 2.5, 4}, {1.5, 0, 4}, {1.2, -3.0, 6}, {-3.5, 1.0, 5}, {0.0, -2.0, 3}}) {
				double y = y0, z = z0, ss = 0;
				const double h = 1e-4;
				while (ss < s - 1e-12) {
					double ay, az, by, bz;
					PairMap::vel(y, z, ay, az);
					PairMap::vel(y + 0.5 * h * ay, z + 0.5 * h * az, by, bz);
					y += h * by; z += h * bz; ss += h;
				}
				pm.lookup(y0, z0, s, dy, dz);
				worst = std::max(worst, std::hypot(dy - (y - y0), dz - (z - z0 - s)));
			}
			CHECK(worst < 0.03, "tracer map differs from a fine trace by %.3f spans", worst);
			std::printf("tracer map vs a fine trace: worst %.4f spans\n", worst);
		}
		CHECK(!pm.lookup(PairMap::Y1 + 0.1, 0.0, 1.0, dy, dz) && dy == 0 && dz == 0, "outside the table must be still air");
		CHECK(!pm.lookup(0.0, 0.0, 0.0, dy, dz), "no displacement before the pair sank");
		// every entry finite
		bool all_ok = true;
		for (float v : pm.d) all_ok &= std::isfinite(v) && std::fabs(v) < 50;
		CHECK(all_ok, "tracer map has non-finite or absurd entries");
	}

	// ---------------------------------------------------------------- a jet in straight, level flight
	{
		WakeField wf;
		const V3 V(200, 0, 0);
		const double dt = 1.0 / 60;
		for (int i = 0; i <= 6 * 60; i++) { const double t = i * dt; wf.update(plane(t, V3(200 * t, 3000, 0), V), wc); }
		const size_t n_el = wf.n_elements();
		CHECK(n_el > 40 && n_el < 120, "%u elements for 6 s of flight", unsigned(n_el));
		// the pair laid at x = 400 (t = 2 s), looked at 20 s later: sunk by about w0 x its effective time
		const double rho = air_density(3000), b0 = 0.785398 * 11.0;
		const double gam = 12000 * 9.81 / (rho * 200 * b0), w0 = gam / (2 * 3.14159265 * b0), tau0 = b0 / w0;
		WakeEl ref; ref.tau0 = tau0;
		const double sink = w0 * pair_eff_t(ref, 20.0, wc.onset, wc.decay);
		std::vector<const WakeEl*> cand;
		const V3 p(400, 3000, 0);
		wf.candidates(p, p, 22.0, cand);
		const V3 d = WakeField::at(p, 22.0, cand, wc, pm);
		CHECK(d.y < -0.5 * sink && d.y > -1.6 * sink - b0, "air on the flight path sank %.1f m in 20 s (pair: %.1f m, w0 %.2f m/s, Gamma %.0f)", -d.y, sink, w0, gam);
		std::printf("jet wake: Gamma %.0f m2/s, w0 %.2f m/s, tau0 %.1f s; the path's air sank %.1f m in 20 s\n", gam, w0, tau0, -d.y);
		// far to the side: still
		const V3 side(400, 3000, 120);
		wf.candidates(side, side, 22.0, cand);
		CHECK(len(WakeField::at(side, 22.0, cand, wc, pm)) < 0.2, "air 120 m to the side moved %.2f m", len(WakeField::at(side, 22.0, cand, wc, pm)));
		// ahead of the aircraft: nothing (it has not been there)
		const V3 ahead(200 * 6.0 + 60, 3000, 0);
		wf.candidates(ahead, ahead, 6.0, cand);
		CHECK(len(WakeField::at(ahead, 6.0, cand, wc, pm)) < 1e-6, "air ahead of the aircraft moved");
		// smooth along the path and in time (no steps between elements, nothing that jumps frame to frame)
		double worst_x = 0, worst_t = 0;
		V3 prev_d;
		for (int k = 0; k <= 400; k++) {
			const V3 q(300 + k * 0.5, 3000 - 2.0, 3.0);
			wf.candidates(q, q, 15.0, cand);
			const V3 dq = WakeField::at(q, 15.0, cand, wc, pm);
			if (k) worst_x = std::max(worst_x, len(dq - prev_d));
			prev_d = dq;
			const V3 dq2 = WakeField::at(q, 15.0 + 1.0 / 60, cand, wc, pm);
			worst_t = std::max(worst_t, len(dq2 - dq));
		}
		CHECK(worst_x < 0.6, "the wake steps along the path: %.2f m between points 0.5 m apart", worst_x);
		CHECK(worst_t < 0.3, "the wake jumps %.2f m in one frame", worst_t);
		std::printf("smoothness: worst %.3f m per 0.5 m along the path, %.3f m per frame\n", worst_x, worst_t);
		// the wake dies away: pruned after life_s
		wf.prune(6.0 + wc.life_s + 1.0, wc);
		CHECK(wf.n_elements() == 0, "%u elements left after the wake's life", unsigned(wf.n_elements()));
	}

	// ---------------------------------------------------------------- a hard turn: more lift, tilted
	{
		WakeField wf;
		const double V = 200, g = 9.81, a = 5 * g, R = V * V / a, om = V / R, dt = 1.0 / 60;
		for (int i = 0; i <= 3 * 60; i++) {
			const double t = i * dt, th = om * t;
			wf.update(plane(t, V3(R * std::sin(th), 3000, R * (1 - std::cos(th))), V3(V * std::cos(th), 0, V * std::sin(th))), wc);
		}
		const WakeEl& e = wf.air[7].els.back();
		const double n = len(V3(0, g, 0) + V3(-std::sin(om * 3) * a, 0, std::cos(om * 3) * a)) / g;   // ~5.1 g
		const double rho = air_density(3000), b0 = 0.785398 * 11.0, gam1 = 12000 * g / (rho * V * b0);
		CHECK(e.gam0 > 0.8 * n * gam1 && e.gam0 < 1.2 * n * gam1, "5 g turn: circulation %.0f, expected about %.0f (%.1f g)", e.gam0, n * gam1, n);
		CHECK(e.u.y > 0.1 && e.u.y < 0.4, "5 g turn: lift should lean into the turn (up component %.2f)", e.u.y);
	}

	// ---------------------------------------------------------------- a hovering helicopter
	{
		WakeField wf;
		const double dt = 1.0 / 60, ground = 100.0, hub_agl = 30.0;
		for (int i = 0; i <= 20 * 60; i++) {
			AirIn h;
			h.id = 9; h.kind = 2; h.t = i * dt; h.p = V3(0, ground + hub_agl - 1.5, 0); h.v = V3(); h.f = V3(1, 0, 0);
			h.agl = hub_agl - 1.5; h.mass = 11000; h.type = "Mi-8MT";
			wf.update(h, wc);
		}
		const WakeEl& e = wf.air[9].els.back();
		CHECK(std::fabs(e.R - 10.65) < 0.01, "Mi-8 rotor radius from the config: %.2f", e.R);
		CHECK(e.vw > 15 && e.vw < 35, "Mi-8 hover: far-wake downwash %.1f m/s (momentum theory ~22)", e.vw);
		std::vector<const WakeEl*> cand;
		auto disp = [&](const V3& p) { wf.candidates(p, p, 20.0, cand); return WakeField::at(p, 20.0, cand, wc, pm); };
		const V3 under(0, ground + 20, 2);
		const V3 du = disp(under);
		CHECK(du.y < -5, "smoke 10 m under the rotor pushed down only %.1f m in 20 s of hover", -du.y);
		CHECK(under.y + du.y >= ground - 1e-6, "smoke pushed into the ground (%.1f m below it)", ground - (under.y + du.y));
		const V3 far(0, ground + 20, 80);
		CHECK(len(disp(far)) < 0.01, "smoke 80 m away moved %.2f m", len(disp(far)));
		const V3 low(16, ground + 1.0, 0);
		const V3 dl = disp(low);
		CHECK(dl.x > 1.0, "outwash: smoke on the ground 1.5 rotor radii out pushed out only %.2f m", dl.x);
		std::printf("hover: downwash %.1f m/s, under the rotor pushed %.1f m down, on the ground pushed %.1f m out\n", e.vw, -du.y, dl.x);
	}

	// ---------------------------------------------------------------- displacing a shot's primitives
	{
		WakeField wf;
		for (int i = 0; i <= 120; i++) { const double t = i / 60.0; wf.update(plane(t, V3(200 * t, 1000, 0), V3(200, 0, 0)), wc); }
		Prims P, P0;
		for (int k = 0; k < 20; k++) {
			Tube T{V3(150 + k * 5.0, 999, -40), V3(150 + k * 5.0, 999, 40), 2.0, 0.1, V3(0.5, 0.5, 0.5), V3()};
			P.tubes.push_back(T);
		}
		// a joined trail across the path: the tubes must stay joined
		for (int k = 0; k < 10; k++) P.tubes.push_back(Tube{V3(220, 1000, -20 + k * 4.0), V3(220, 1000, -16 + k * 4.0), 1.0, 0.1, V3(), V3()});
		Blob B; B.c = V3(260, 998, 2); B.rho = 0.1; P.blobs.push_back(B); P.occ.push_back(B);
		P0 = P;
		std::vector<const WakeEl*> scratch;
		CHECK(wf.displace(P, 12.0, wc, pm, scratch), "a shot across the wake not displaced");
		double moved = 0;
		for (size_t i = 0; i < P.tubes.size(); i++) moved = std::max({moved, len(P.tubes[i].a - P0.tubes[i].a), len(P.tubes[i].b - P0.tubes[i].b)});
		CHECK(moved > 2.0, "smoke on the wake's path moved at most %.2f m", moved);
		CHECK(len(P.blobs[0].c - P0.blobs[0].c) > 1.0 && len(P.occ[0].c - P.blobs[0].c) < 1e-9, "puff / its shadow envelope moved differently");
		double gap = 0;
		for (size_t k = 21; k < 30; k++) gap = std::max(gap, len(P.tubes[k].a - P.tubes[k - 1].b));
		CHECK(gap < 1e-9, "a joined trail came apart (%.3f m)", gap);
		Prims Q = P0;
		WakeField none;
		CHECK(!none.displace(Q, 12.0, wc, pm, scratch) && len(Q.tubes[0].a - P0.tubes[0].a) == 0, "no aircraft: smoke must not move");
		// a wreck's own smoke is never moved by its own wake (it sank with its own vortex pair and sprang back)
		Prims O = P0;
		const uint64_t own = wf.air.begin()->first;
		CHECK(wf.air.size() == 1 && !wf.displace(O, 12.0, wc, pm, scratch, own) && len(O.blobs[0].c - P0.blobs[0].c) == 0,
		      "a wreck's smoke moved by its own aircraft's wake");
		// far from the wake: untouched, and cheaply (no candidates)
		Prims F;
		F.tubes.push_back(Tube{V3(5000, 1000, 5000), V3(5010, 1000, 5000), 2.0, 0.1, V3(), V3()});
		CHECK(!wf.displace(F, 12.0, wc, pm, scratch), "smoke 7 km away found wake candidates");
	}

	// ---------------------------------------------------------------- cost: many aircraft, a big shot
	{
		WakeField wf;
		for (int k = 0; k < 30; k++)
			for (int i = 0; i <= 60 * 60; i += 2) {
				const double t = i / 60.0;
				AirIn a = plane(t, V3(200 * t - 6000, 1900 + 7 * k, -150 + 10 * k), V3(200, 0, 0));   // all 30 through the smoke
				a.id = 100 + k;
				wf.update(a, wc);
			}
		Prims P;
		Rng r(3);
		for (int i = 0; i < 3000; i++) { const V3 a(r.uni(-100, 100), 2000 + r.uni(-100, 100), r.uni(-100, 100)); P.tubes.push_back(Tube{a, a + V3(3, 0, 0), 2.0, 0.1, V3(), V3()}); }
		for (int i = 0; i < 1500; i++) { Blob B; B.c = V3(r.uni(-100, 100), 2000 + r.uni(-100, 100), r.uni(-100, 100)); B.rho = 0.1; P.blobs.push_back(B); }
		std::vector<const WakeEl*> scratch;
		const auto t0 = std::chrono::steady_clock::now();
		wf.displace(P, 61.0, wc, pm, scratch);
		const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
		bool finite = true;
		for (auto& t : P.tubes) finite &= finite3(t.a) && finite3(t.b);
		for (auto& b : P.blobs) finite &= finite3(b.c);
		CHECK(finite, "non-finite smoke after displacement");
		std::printf("cost: %u elements from 30 aircraft, 7500 smoke points in the wakes' way: %.2f ms (%u candidates)\n",
		            unsigned(wf.n_elements()), ms, unsigned(scratch.size()));
		CHECK(scratch.size() > 100, "the cost test's wakes miss the smoke (%u candidates)", unsigned(scratch.size()));
		CHECK(ms < 25, "displacing one big shot through 30 wakes takes %.1f ms", ms);
	}

	// ---------------------------------------------------------------- the damaged aircraft's own smoke
	{
		auto fly = [&](double damage, double secs, LiveTrail& T) {
			T.seed = 77;
			for (int i = 0; i <= int(secs * 60); i++) { const double t = i / 60.0; trail_feed(T, plane(t, V3(150 * t, 2000, 0), V3(150, 0, 0), damage), dc); }
		};
		LiveTrail light, heavy, fire, none;
		fly(0.3, 10, light); fly(0.65, 10, heavy); fly(0.95, 10, fire); fly(0.0, 10, none);
		CHECK(none.s.empty(), "an undamaged aircraft trails smoke");
		CHECK(light.s.size() > 60 && light.s.size() < 140, "%u samples for 10 s", unsigned(light.s.size()));
		auto optical = [](const Prims& P) { double s = 0; for (auto& t : P.tubes) s += t.rho * t.s * len(t.b - t.a); for (auto& b : P.blobs) s += b.rho; return s; };
		auto glows = [](const Prims& P) { double g = 0; for (auto& t : P.tubes) if (t.rho == 0) g += t.em.x; return g; };
		const Prims Pl = trail_primitives(light, 10.0, cfg), Ph = trail_primitives(heavy, 10.0, cfg), Pf = trail_primitives(fire, 10.0, cfg);
		CHECK(!Pl.tubes.empty() && !Pl.blobs.empty(), "damage smoke made %u tubes, %u puffs", unsigned(Pl.tubes.size()), unsigned(Pl.blobs.size()));
		CHECK(optical(Ph) > 1.3 * optical(Pl), "heavier damage is not denser smoke (%.2f vs %.2f)", optical(Ph), optical(Pl));
		CHECK(glows(Pl) == 0 && glows(Ph) == 0 && glows(Pf) > 0, "flame: light %.2f heavy %.2f burning %.2f (only a burning aircraft has one)", glows(Pl), glows(Ph), glows(Pf));
		double bright_l = 0, bright_f = 0;
		for (auto& b : Pl.blobs) bright_l += b.alb.x / Pl.blobs.size();
		for (auto& b : Pf.blobs) bright_f += b.alb.x / Pf.blobs.size();
		CHECK(bright_f < bright_l, "burning smoke not darker than light damage smoke (%.2f vs %.2f)", bright_f, bright_l);
		// the newest smoke reaches the aircraft's emitter (no gap behind it)
		const V3 em = dc.emitter(plane(10.0, V3(1500, 2000, 0), V3(150, 0, 0)));
		double nearest = 1e9;
		for (auto& t : Pl.tubes) if (t.rho > 0) nearest = std::min({nearest, len(t.a - em), len(t.b - em)});
		CHECK(nearest < 0.5, "the trail stops %.1f m short of the aircraft", nearest);
		// all finite, inside its bounds
		V3 lo, hi;
		trail_bounds(fire, 10.0, cfg, lo, hi);
		bool inside = true, finite = true;
		for (auto& t : Pf.tubes) { finite &= finite3(t.a) && finite3(t.b) && std::isfinite(t.rho); for (const V3& q : {t.a, t.b}) inside &= q.x >= lo.x && q.x <= hi.x && q.y >= lo.y && q.y <= hi.y && q.z >= lo.z && q.z <= hi.z; }
		for (auto& b : Pf.blobs) { finite &= finite3(b.c) && std::isfinite(b.rho); inside &= b.c.x >= lo.x && b.c.x <= hi.x && b.c.y >= lo.y && b.c.y <= hi.y; }
		CHECK(finite && inside, "damage smoke: finite %d, inside its bounds %d", finite, inside);
		// puffs keep their slots frame to frame (the renderer caches each puff's light by slot)
		const Prims P2 = trail_primitives(light, 10.0 + 1.0 / 60, cfg);
		size_t same = 0;
		for (auto& b : Pl.blobs) for (auto& c : P2.blobs) if (b.slot == c.slot && b.key == c.key && len(b.c - c.c) < 0.5) { same++; break; }
		CHECK(same + 1 >= Pl.blobs.size(), "puffs changed slots between frames (%u of %u kept)", unsigned(same), unsigned(Pl.blobs.size()));
		// smooth frame to frame (nothing pops as samples merge or the head moves on)
		double worst = 0;
		for (int k = 0; k < 600; k++) {
			const double a = 10.0 + k / 60.0;
			LiveTrail T2 = light;
			const Prims A = trail_primitives(T2, a, cfg), B2 = trail_primitives(T2, a + 1.0 / 60, cfg);
			worst = std::max(worst, std::fabs(optical(A) - optical(B2)) / std::max(optical(A), 1e-9));
		}
		CHECK(worst < 0.05, "a stopped trail's smoke jumps %.1f%% between frames", worst * 100);
		// once the aircraft is gone, the smoke fades away entirely
		const double gone = light.done_t(dc) + 1.0;
		CHECK(trail_primitives(light, gone, cfg).tubes.empty() && trail_primitives(light, gone, cfg).blobs.empty(), "smoke left after its life");
		// smoke per metre falls as the aircraft flies faster
		LiveTrail slow, fast;
		slow.seed = fast.seed = 5;
		for (int i = 0; i <= 600; i++) { const double t = i / 60.0; trail_feed(slow, plane(t, V3(60 * t, 2000, 0), V3(60, 0, 0), 0.5), dc); trail_feed(fast, plane(t, V3(240 * t, 2000, 0), V3(240, 0, 0), 0.5), dc); }
		double ds = 0, df = 0;
		for (auto& t : trail_primitives(slow, 10.0, cfg).tubes) ds = std::max(ds, t.rho);
		for (auto& t : trail_primitives(fast, 10.0, cfg).tubes) df = std::max(df, t.rho);
		CHECK(ds > 2.0 * df, "smoke at 60 m/s not denser than at 240 m/s (%.3f vs %.3f)", ds, df);
		// a hovering, burning helicopter: its own downwash pushes its smoke down
		WakeField wf;
		LiveTrail H;
		H.seed = 3;
		for (int i = 0; i <= 15 * 60; i++) {
			AirIn h;
			h.id = 11; h.kind = 2; h.t = i / 60.0; h.p = V3(0, 160, 0); h.v = V3(); h.f = V3(1, 0, 0); h.agl = 60; h.mass = 11000; h.type = "Mi-8MT"; h.damage = 0.9;
			wf.update(h, wc);
			trail_feed(H, h, dc);
		}
		Prims PH = trail_primitives(H, 15.0, cfg);
		double y_before = 0, y_after = 0;
		for (auto& b : PH.blobs) y_before += b.c.y / PH.blobs.size();
		std::vector<const WakeEl*> scratch;
		wf.displace(PH, 15.0, wc, pm, scratch);
		for (auto& b : PH.blobs) y_after += b.c.y / PH.blobs.size();
		bool above_ground = true;
		for (auto& b : PH.blobs) above_ground &= b.c.y >= 100.0 - 1e-6;
		CHECK(y_after < y_before - 10 && above_ground, "hovering Mi-8's smoke: mean height %.1f -> %.1f m (ground 100), above ground %d", y_before, y_after, above_ground);
		// a kill: DCS drops the aircraft at once; the hook sends it on, burning, for 1.5 s along its last track, then
		// nothing. Its smoke must start there, stay after the packets stop (the flame going), and fade by done_t
		{
			LiveTrail K;
			K.seed = 5;
			for (int i = 0; i <= 90; i++) { const double t = 20.0 + i / 60.0; trail_feed(K, plane(t, V3(200 * t, 7600, 0), V3(200, 0, 0), 1.0), dc); }
			const Prims P1 = trail_primitives(K, 21.6, cfg);
			K.ended = true;   // what impacts_frame does 2 s after the last packet
			const Prims P3 = trail_primitives(K, 24.0, cfg), P9 = trail_primitives(K, K.done_t(dc) + 0.1, cfg);
			bool fin = true;
			for (auto& t : P3.tubes) fin &= std::isfinite(t.a.x + t.a.y + t.b.z + t.rho);
			for (auto& b : P3.blobs) fin &= std::isfinite(b.c.x + b.c.y + b.c.z + b.rho);
			CHECK(K.s.size() >= 10 && optical(P1) > 5 && glows(P1) == 0, "a kill's 1.5 s of smoke: %u samples, optical %.2f, glow %.2f (its fire is the wreck's pockets, never the trail's)", unsigned(K.s.size()), optical(P1), glows(P1));
			CHECK(optical(P3) > 5 && glows(P3) == 0 && fin, "after the kill: smoke stays (optical %.2f), the flame is gone (%.2f), finite %d", optical(P3), glows(P3), fin);
			CHECK(optical(P9) < 1e-6, "a kill's smoke has not faded by its end (%.3f)", optical(P9));
			// it does not hang where it was shed: 20 s on it has sunk and spread (the project lead: "spread out more over
			// time and fall slowly")
			{
				const TrailSample& q = K.s[K.s.size() / 2];
				const double r0k = sample_r0(K, true, dc), r20 = trail_radius(r0k, 20.0, dc, sample_grow(K, true, dc), true);
				const double dy = trail_pos(q, q.t + 20.0, dc).y - trail_pos(q, q.t + 0.5, dc).y;
				CHECK(dy < -12.0 && r20 > 8.0 * r0k, "a wreck's smoke 20 s on: %.1f m lower, %.1f x as wide", -dy, r20 / r0k);
			}
			std::printf("kill smoke: %u samples, optical %.1f at the kill, %.1f 2.5 s later, gone by %.0f s\n", unsigned(K.s.size()), optical(P1), optical(P3), K.done_t(dc) - 21.5);
		}
		std::printf("damage smoke: %u tubes / %u puffs (light), optical %.2f / %.2f / %.2f (light / heavy / burning); hovering Mi-8 smoke pushed from %.0f to %.0f m\n",
		            unsigned(Pl.tubes.size()), unsigned(Pl.blobs.size()), optical(Pl), optical(Ph), optical(Pf), y_before, y_after);
	}

	// ---------------------------------------------------------------- a kill: the fuel fireball and the falling wreck
	{
		const WreckCfg kc(cfg);
		CHECK(kc.on, "wreck block missing or off in config/impacts.json");
		auto glow = [](const Prims& P) { double g = 0; for (auto& b : P.blobs) g += b.em.x; for (auto& t : P.tubes) g += t.em.x; return g; };
		auto kill_of = [&](double span, double mass, double alt, const char* ty, uint64_t id) {
			KillIn k;
			k.a = plane(100.0, V3(0, alt, 0), V3(220, 0, 0), 1.0);
			k.a.id = id; k.a.span = span; k.a.length = span; k.a.mass = mass; k.a.type = ty; k.a.agl = alt - 200;
			k.a.wind = V3(5, 0, -3);
			k.g_step = 500;
			for (int i = 0; i < 12; i++) k.ground.push_back(200.0 + 40.0 * i);   // rising ground ahead
			return k;
		};
		// the packet: the aircraft's fields, then the ground along its track
		{
			KillIn k;
			unsigned long long seq = 0;
			CHECK(parse_kill_packet("MFXK1 9 100.5000 401 1 10.00 7600.00 20.00 200.000 0.000 0.000 1.0000 0.0000 0.0000 7400.0 1.000 56.80 49.00 224595 3.00 -4.00 B-52H G 500 200.0 210.5 260.0", k, seq), "kill packet does not parse");
			CHECK(seq == 9 && k.a.id == 401 && std::fabs(k.a.span - 56.8) < 1e-9 && k.g_step == 500 && k.ground.size() == 3 && std::fabs(k.ground[1] - 210.5) < 1e-9 && k.a.type == "B-52H",
			      "kill packet read wrong (seq %llu id %llu span %.2f step %.0f %u heights)", seq, (unsigned long long)k.a.id, k.a.span, k.g_step, unsigned(k.ground.size()));
			CHECK(!parse_kill_packet("MFXA1 9 100.5 401 1 1 2 3 4 5 6 1 0 0 7 1 11 12 13 0 0 X", k, seq), "an aircraft packet read as a kill");
			CHECK(parse_kill_packet("MFXK1 9 100.5000 401 1 10.00 7600.00 20.00 200.000 0.000 0.000 1.0000 0.0000 0.0000 7400.0 1.000 56.80 49.00 224595 3.00 -4.00 B-52H", k, seq) && k.ground.empty(),
			      "a kill packet without the ground must still parse (flat ground under it)");
		}
		// what the REAL hook sent for a kill (tests/check.py writes it from tests/hook_sim.lua): it parses, means what the
		// hook meant (the jet as last seen, the ground along its heading), and its wreck flies down to that ground
		{
			std::ifstream f(std::string(root) + "/addon/tests/data/lua_kill.txt");
			std::string line;
			std::getline(f, line);
			KillIn k;
			unsigned long long seq = 0;
			CHECK(parse_kill_packet(line.c_str(), k, seq), "the hook's kill line does not parse: %s", line.c_str());
			CHECK(k.a.id == 401 && k.a.type == "MiG-29S" && std::fabs(k.a.v.x - 200) < 1e-6 && std::fabs(k.a.p.y - 3000) < 1e-6 && k.g_step == 500 && k.ground.size() == 12,
			      "the hook's kill line read wrong: %s", line.c_str());
			CHECK(k.fuel_kg == 1240 && k.fuel_max == 3376, "the hook's kill line: fuel %.0f of %.0f kg (should be 1240 of 3376)", k.fuel_kg, k.fuel_max);
			Wreck H = make_wreck(k, kc, dc, nullptr);
			for (int i = 1; i <= 90 * 60; i++) advance(H, k.a.t + i / 60.0, kc, dc);
			CHECK(H.bodies[0].landed_t > 0 && std::fabs(H.bodies[0].p.y - k.ground[0]) < 1e-6, "the hook's kill: the wreck at %.1f m, landed %d", H.bodies[0].p.y, H.bodies[0].landed_t > 0);
		}
		// DCS's own wreck, as the REAL hook reported it (tests/check.py writes it): the main piece follows it, never
		// jumping, and comes down where DCS says (on the reports alone: the hook's ground here is sea level, the wreck
		// reported down at 2900 m)
		{
			std::ifstream fk(std::string(root) + "/addon/tests/data/lua_kill.txt"), fw(std::string(root) + "/addon/tests/data/lua_wreck.txt");
			std::string line;
			std::getline(fk, line);
			KillIn k;
			unsigned long long seq = 0;
			CHECK(parse_kill_packet(line.c_str(), k, seq), "kill line");
			std::vector<WreckTrack> rep;
			while (std::getline(fw, line)) {
				if (line.empty()) continue;
				WreckTrack w;
				CHECK(parse_wreck_packet(line.c_str(), w, seq), "the hook's wreck line does not parse: %s", line.c_str());
				rep.push_back(w);
			}
			CHECK(rep.size() >= 15 && rep[0].id == 401 && rep.back().air == false && std::fabs(rep[0].v.x - 200) < 1e-6, "the hook's wreck lines read wrong (%u)", unsigned(rep.size()));
			Wreck H = make_wreck(k, kc, dc, nullptr);
			start_trails(H, kc, dc);
			size_t ri = 0;
			double worst_step = 0, err_late = 0, lie_dot = 0;
			V3 prev = H.bodies[0].p;
			for (int i = 1; i <= 6 * 60; i++) {
				const double now = k.a.t + i / 60.0;
				while (ri < rep.size() && rep[ri].t <= now) track(H, rep[ri++]);
				advance(H, now, kc, dc);
				const WreckBody& b = H.bodies[0];
				worst_step = std::max(worst_step, len(b.p - prev) - len(b.v) / 60.0);
				prev = b.p;
				if (std::fabs(now - 13.5) < 1.0 / 120) { err_late = len(b.p - (V3(-2000 + 200 * 13.5, 3000 - 25 * 1.5 * 1.5, 500))); lie_dot = dot(b.ax[0], V3(0, -0.6, 0.8)); }
			}
			CHECK(err_late < 15.0, "following DCS's wreck: %.1f m off its reported path 1.5 s in", err_late);
			CHECK(rep[0].lies && std::fabs(rep[0].nose.z - 0.8) < 1e-3 && std::fabs(rep[0].top.y - 0.8) < 1e-3, "the hook's report of how the wreck lies reads wrong");
			CHECK(lie_dot > 0.99, "the wreck does not lie as DCS's does (nose . DCS's nose %.3f)", lie_dot);
			CHECK(worst_step < 3.0, "the wreck jumps %.1f m in a frame while being pulled onto DCS's", worst_step);
			CHECK(H.bodies[0].landed_t > 0 && len(H.bodies[0].p - rep.back().p) < 2.0 && H.bodies[0].trail->ended,
			      "down where DCS said: %.0f %.0f %.0f (DCS: %.0f %.0f %.0f), landed %d", H.bodies[0].p.x, H.bodies[0].p.y, H.bodies[0].p.z, rep.back().p.x, rep.back().p.y, rep.back().p.z, H.bodies[0].landed_t > 0);
			std::printf("following DCS's wreck: %.1f m off 1.5 s in, worst extra step %.2f m; ", err_late, worst_step);
			// a "down" report that still carries its impact speed: it lands there all the same, and stays
			Wreck H2 = make_wreck(k, kc, dc, nullptr);
			WreckTrack a0 = rep[0], dn = rep.back();
			dn.v = V3(150, -60, 10);
			track(H2, a0);
			advance(H2, a0.t + 0.5, kc, dc);
			dn.t = a0.t + 0.5;
			track(H2, dn);
			for (int i = 1; i <= 5 * 60; i++) advance(H2, dn.t + i / 60.0, kc, dc);
			CHECK(H2.bodies[0].landed_t > 0 && len(H2.bodies[0].p - dn.p) < 2.0, "a down report with a speed: %.1f m from where DCS put it, landed %d",
			      len(H2.bodies[0].p - dn.p), H2.bodies[0].landed_t > 0);
			// the burning wreck (the project lead: "not a lightsabre"; "black ON THE WRECK"): its fire is ragged pockets on
			// the airframe, never a glowing tube; its smoke black; a flying damaged jet's smoke stays grey
			Wreck B = make_wreck(k, kc, dc, nullptr);
			start_trails(B, kc, dc);
			const double t5 = k.a.t + 5.0;
			advance(B, t5, kc, dc);
			Light lt(cfg);
			Prims PB = trail_primitives(*B.bodies[0].trail, t5, cfg);
			int glow_tubes = 0;
			double alb_max = 0;
			for (auto& t : PB.tubes) { if (len(t.em) > 0 && !t.fire) glow_tubes++; }   // (flames: torn tongues, not a glowing tube)
			for (auto& bl : PB.blobs) alb_max = std::max(alb_max, bl.alb.x);
			const size_t nb0 = PB.blobs.size();
			burning_primitives(B, 0, t5, kc, lt, PB, false);
			int hot = 0;
			double far = 0;
			V3 lo(1e30, 1e30, 1e30), hi(-1e30, -1e30, -1e30);
			fireball_bounds(B, t5, kc, lo, hi);
			for (size_t i = nb0; i < PB.blobs.size(); i++) {
				const Blob& bl = PB.blobs[i];
				if (len(bl.em) > 0.05) hot++;
				far = std::max(far, len(bl.c - B.bodies[0].p));
				CHECK(bl.c.x > lo.x && bl.c.x < hi.x && bl.c.y > lo.y && bl.c.y < hi.y && bl.c.z > lo.z && bl.c.z < hi.z, "a fire pocket outside the wreck's box");
			}
			CHECK(glow_tubes == 0, "the wreck's trail still draws %d glowing tubes (the lightsabre)", glow_tubes);
			{   // its fire trail (as DCS draws one): glowing clumps along the first second of smoke behind it, none beyond
				int fire_blobs = 0;
				double far_fire = 0;
				for (auto& bl : PB.blobs) if (len(bl.em) > 0.05) { fire_blobs++; far_fire = std::max(far_fire, len(bl.c - B.bodies[0].p)); }
				for (auto& t : PB.tubes) if (t.fire) { fire_blobs++; far_fire = std::max(far_fire, len(t.a - B.bodies[0].p)); }
				const double sp = len(B.bodies[0].v);
				CHECK(fire_blobs >= 8 && far_fire > 10 && far_fire < 90,   // (as long as its fire is big, however fast: the project lead 2026-12-20)
				      "the fire trail: %d clumps, reaching %.0f m behind a wreck at %.0f m/s", fire_blobs, far_fire, sp);
				std::printf("fire trail %d clumps over %.0f m; ", fire_blobs, far_fire);
			}
			CHECK(PB.blobs.size() - nb0 >= 3 && hot >= 2, "the burning wreck: %u fire pockets, %d glowing", unsigned(PB.blobs.size() - nb0), hot);
			CHECK(far < 60.0, "a lick of fire %.0f m from the wreck: it should cling to it", far);
			// each lick's root (its first blob) on the skin: within the airframe's length along it, near its centreline
			{
				// (the farthest a root sits: half the airframe out, plus a torn-off lick's root let go half its length)
				double worst = 0;
				const WreckBody& wb = B.bodies[0];
				const double r0 = std::max(kc.fire_r_span * B.span, kc.fire_r_min), lk_max = r0 * 1.5 * 5.5 * 1.6;
				const double allow = 0.6 * std::max(B.length, B.span) + 0.62 * lk_max;
				for (size_t i = nb0; i < PB.blobs.size(); i += 4) worst = std::max(worst, len(PB.blobs[i].c - wb.p) / allow);
				CHECK(worst < 1.0, "a lick rooted %.2f x as far from the airframe as it may be", worst);
			}
			CHECK(alb_max < 0.12, "the wreck's smoke is grey (albedo %.2f), not black", alb_max);
			std::printf("burning: %u pockets, %d glowing, within %.0f m; ", unsigned(PB.blobs.size() - nb0), hot, far);
		}
		// the fall: a B-52 killed at 7600 m, the ground rising along its track
		const KillIn kb = kill_of(56.8, 200000, 7600, "B-52H", 401);
		Wreck W = make_wreck(kb, kc, dc, nullptr);
		CHECK(!W.bodies.empty() && W.bodies.size() <= size_t(1 + kc.pieces_max) && !W.lobes.empty(), "%u bodies, %u lobes", unsigned(W.bodies.size()), unsigned(W.lobes.size()));
		const Light Lt(cfg);
		double prev_y = 1e9, speed_late = 0, t_land = -1, worst_jump = 0;
		Prims prevP;
		bool fin = true;
		double fb_glow_early = 0, fb_glow_late = 0, fb_behind = 0;
		for (int f = 0; f <= 240 * 60; f++) {
			const double now = 100.0 + f / 60.0;
			advance(W, now, kc, dc);
			const WreckBody& b = W.bodies[0];
			fin &= finite3(b.p) && finite3(b.v);
			if (b.landed_t < 0) { CHECK(b.p.y <= prev_y + 3.0 || now - 100.0 < 2.0, "the wreck climbs at %.1f s (%.1f -> %.1f)", now - 100.0, prev_y, b.p.y); prev_y = b.p.y; }
			else if (t_land < 0) t_land = b.landed_t;
			if (std::fabs(now - 150.0) < 1e-9) speed_late = len(b.v - W.wind);
			if (f == 30 || f == 150) {
				Prims P;
				fireball_primitives(W, now, kc, Lt, P, true);
				if (f == 30) {
					fb_glow_early = glow(P);
					V3 c; double w = 0;
					for (auto& bl : P.blobs) { c = c + bl.c * bl.rho; w += bl.rho; }
					if (w > 0) fb_behind = dot(b.p - c * (1.0 / w), norm(b.v - W.wind));   // the fire's centre behind the airframe
					for (auto& bl : P.blobs) fin &= finite3(bl.c) && std::isfinite(bl.rho) && finite3(bl.em);
				} else fb_glow_late = glow(P);
			}
			// the fireball frame to frame, once every lobe has lit and swollen: no jumps (its smoke's amount)
			if (now - 100.0 >= kc.ignite_s + 3.0 * kc.rise_s && now - 100.0 <= 2.0) {
				Prims P;
				fireball_primitives(W, now, kc, Lt, P, true);
				auto mass = [](const Prims& Q) {
					double m = 0;
					for (auto& bl : Q.blobs) {
						const auto& M = bl.M;
						const double d = M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
						m += bl.rho / std::sqrt(std::max(d, 1e-30));
					}
					return m;
				};
				const double a = mass(P), bb = mass(prevP);
				if (a > 1 && bb > 1) worst_jump = std::max(worst_jump, std::fabs(a - bb) / bb);
				prevP = P;
			}
		}
		{
			Prims P;
			double t_last = W.t_ign; for (auto& bd : W.bodies) t_last = std::max(t_last, bd.t_ign);   // (each piece lights on its own)
			fireball_primitives(W, t_last + kc.fb_life_hi + kc.ignite_s + 0.1, kc, Lt, P, true);
			CHECK(P.blobs.empty(), "the fireball is still there after %.1f s (%u puffs)", kc.fb_life_hi + kc.ignite_s + 0.1, unsigned(P.blobs.size()));
		}
		CHECK(fin, "the wreck or its fire went non-finite");
		CHECK(t_land > 0, "the wreck never reached the ground in 240 s");
		const WreckBody& b0 = W.bodies[0];
		CHECK(std::fabs(b0.p.y - W.ground_at(b0.p)) < 1e-6 && b0.p.y > 200.0, "landed at %.1f m, the ground there %.1f m", b0.p.y, W.ground_at(b0.p));
		CHECK(t_land < 0 || speed_late > 0, "speed at 50 s");
		CHECK(fb_glow_early > 0 && fb_glow_late < 0.25 * fb_glow_early, "the fire glows at 0.5 s (%.2f) and has cooled by 2.5 s (%.2f)", fb_glow_early, fb_glow_late);
		CHECK(fb_behind > 0, "the relative wind sweeps the fire aft (its centre %.1f m behind the airframe)", fb_behind);
		CHECK(worst_jump < 0.08, "the fireball jumps %.0f%% between frames", worst_jump * 100);
		// the trail: from the kill to the ground, burning, continuous
		const LiveTrail& T = *b0.trail;
		CHECK(T.ended && !T.s.empty(), "the trail must end when the wreck lands (ended %d, %u samples)", T.ended, unsigned(T.s.size()));
		double gap = 0;
		for (size_t i = 1; i < T.s.size(); i++) gap = std::max(gap, len(T.s[i].p - T.s[i - 1].p));
		CHECK(gap < dc.max_seg_m + 30.0, "the trail has a %.0f m gap", gap);
		CHECK(T.s.back().t - W.t_kill > 20 && std::fabs(T.s.back().p.y - b0.p.y) < 60.0, "the trail stops %.0f m above the ground after %.0f s", T.s.back().p.y - b0.p.y, T.s.back().t - W.t_kill);
		// a new wreck's trails start at the kill, before any time has passed (a box and a life from the first frame)
		{
			Wreck S = make_wreck(kb, kc, dc, nullptr);
			start_trails(S, kc, dc);
			bool started = true;
			for (auto& bd : S.bodies) started &= !bd.trail->s.empty() && bd.trail->head_t > -1e8 && len(bd.trail->origin - kb.a.p) < 30.0;
			CHECK(started, "a new wreck's trails are empty until it has moved");
		}
		// deterministic: the same kill falls the same way
		{
			Wreck A = make_wreck(kb, kc, dc, nullptr), B = make_wreck(kb, kc, dc, nullptr);
			advance(A, 130.0, kc, dc); advance(B, 130.0, kc, dc);
			CHECK(len(A.bodies[0].p - B.bodies[0].p) < 1e-9 && A.bodies.size() == B.bodies.size(), "the same kill must fall the same way");
		}
		// a fighter: no pieces, a smaller fire
		{
			Wreck F = make_wreck(kill_of(11.4, 15000, 3000, "MiG-29S", 402), kc, dc, nullptr);
			CHECK(F.bodies.size() == 1, "a fighter broke into %u pieces", unsigned(F.bodies.size()));
			Prims Pb, Pf;
			advance(W, 0, kc, dc);
			Wreck W2 = make_wreck(kb, kc, dc, nullptr);
			double tb = W2.t_ign; for (auto& bd : W2.bodies) tb = std::max(tb, bd.t_ign);   // (once its last piece has lit)
			tb += 0.5;
			advance(W2, tb, kc, dc); advance(F, F.t_ign + 0.5, kc, dc);
			fireball_primitives(W2, tb, kc, Lt, Pb, true); fireball_primitives(F, F.t_ign + 0.5, kc, Lt, Pf, true);
			V3 lo(1e30, 1e30, 1e30), hi(-1e30, -1e30, -1e30), lo2 = lo, hi2 = hi;
			for (auto& bl : Pb.blobs) { lo = V3(std::min(lo.x, bl.c.x), std::min(lo.y, bl.c.y), std::min(lo.z, bl.c.z)); hi = V3(std::max(hi.x, bl.c.x), std::max(hi.y, bl.c.y), std::max(hi.z, bl.c.z)); }
			for (auto& bl : Pf.blobs) { lo2 = V3(std::min(lo2.x, bl.c.x), std::min(lo2.y, bl.c.y), std::min(lo2.z, bl.c.z)); hi2 = V3(std::max(hi2.x, bl.c.x), std::max(hi2.y, bl.c.y), std::max(hi2.z, bl.c.z)); }
			CHECK(len(hi - lo) > 2.0 * len(hi2 - lo2), "a B-52's fireball (%.0f m) is not much bigger than a fighter's (%.0f m)", len(hi - lo), len(hi2 - lo2));
			// inside its bounds
			V3 blo(1e30, 1e30, 1e30), bhi(-1e30, -1e30, -1e30);
			fireball_bounds(W2, tb, kc, blo, bhi);
			bool inside = true;
			for (auto& bl : Pb.blobs) inside &= bl.c.x >= blo.x && bl.c.x <= bhi.x && bl.c.y >= blo.y && bl.c.y <= bhi.y && bl.c.z >= blo.z && bl.c.z <= bhi.z;
			CHECK(inside, "fireball puffs outside its bounds");
			std::printf("kill: B-52 fireball %.0f m across at 0.5 s, fighter %.0f m; ", len(hi - lo), len(hi2 - lo2));
		}
		// an aircraft already trailing smoke: its trail carries on from the wreck
		{
			auto T0 = std::make_shared<LiveTrail>();
			for (int i = 0; i <= 120; i++) { const double t = 98.0 + i / 60.0; trail_feed(*T0, plane(t, V3(220 * (t - 100.0), 7600, 0), V3(220, 0, 0), 0.5), dc); }
			const size_t n0 = T0->s.size();
			Wreck A = make_wreck(kb, kc, dc, T0);
			advance(A, 105.0, kc, dc);
			CHECK(A.bodies[0].trail == T0 && T0->s.size() > n0 + 20 && T0->s.front().t < 98.5, "the damage trail does not carry on from the wreck (%u -> %u samples)", unsigned(n0), unsigned(T0->s.size()));
		}
		// cost: 8 burning wrecks, a frame of fireball + trail primitives
		{
			std::vector<Wreck> Ws;
			for (int i = 0; i < 8; i++) { KillIn k = kill_of(i % 2 ? 56.8 : 11.4, 50000, 6000, "x", 500 + i); k.a.p.z = 300.0 * i; Ws.push_back(make_wreck(k, kc, dc, nullptr)); }
			for (auto& w : Ws) advance(w, 130.0, kc, dc);
			const auto t0 = std::chrono::steady_clock::now();
			size_t n = 0;
			for (auto& w : Ws) {
				advance(w, 130.0 + 1.0 / 60, kc, dc);
				for (auto& bd : w.bodies) { Prims P = trail_primitives(*bd.trail, 130.0 + 1.0 / 60, cfg); n += P.tubes.size() + P.blobs.size(); }
				Prims P; fireball_primitives(w, 101.0, kc, Lt, P, true); n += P.blobs.size();
			}
			const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
			CHECK(ms < 4.0, "8 burning wrecks take %.2f ms a frame", ms);
			std::printf("8 wrecks %.2f ms a frame (%u shapes); fell to the ground in %.0f s from 7600 m, %.0f m/s at 50 s, fire %.1f m behind the airframe\n",
			            ms, unsigned(n), t_land - 100.0, speed_late, fb_behind);
		}
	}

	{   // a missile trail's stretch in a cloud's shadow: no sun left at full strength, its sky light dimmed by the AO
		const std::vector<AnchorT> sun{{V3(0, 0, 0), 0.0}, {V3(100, 0, 0), 1.0}}, ao{{V3(0, 0, 0), 0.4}, {V3(100, 0, 0), 1.0}};
		const TrailShade ts{&sun, 1.0, 0.3, &ao, 1.0}, plain{&sun, 0.85, 0.3};
		const auto [s0, k0] = ts.at(V3(0, 0, 0));
		const auto [s1, k1] = ts.at(V3(100, 0, 0));
		const auto [sp, kp] = plain.at(V3(0, 0, 0));
		CHECK(s0 < 1e-9 && std::fabs(k0 - 0.4) < 1e-9 && std::fabs(s1 - 1.0) < 1e-9 && std::fabs(k1 - 1.0) < 1e-9 && sp > 0.1 && std::fabs(kp - 0.7) < 1e-9,
		      "trail shade: in shadow sun %.2f sky %.2f, in sun %.2f %.2f; without AO %.2f %.2f", s0, k0, s1, k1, sp, kp);
	}
	{   // missile smoke respects the shade, whatever DCS's exposure (the project lead 2026-12-20: two launch sites, one under cloud, "both have the
		// same colored white missile smoke"): in full shadow well under half as bright as in the sun; half shade in between
		auto num = [](double x) { Json j; j.type = Json::Num; j.num = x; return j; };
		auto lit = [&](double expo, double sun_sh) {
			Json m = cfg; for (auto& [k, v] : cfg["missile_smoke"]["light"].obj) m.obj["light"].obj[k] = v;
			Json ls; ls.type = Json::Obj; ls.obj["elevation"] = num(62); ls.obj["azimuth"] = num(229); ls.obj["exposure"] = num(expo); m.obj["light"].obj["live_sun"] = ls;
			Light L(m); L.shade(sun_sh, 0.7 + 0.3 * sun_sh); return L.lit(V3(0.855, 0.855, 0.855)).y;
		};
		for (double e : {0.3, 0.55, 0.75, 1.1}) {
			const double sun = lit(e, 1), half = lit(e, 0.4), shade = lit(e, 0);
			std::printf("missile smoke at exposure %.2f: sun %.2f, 40 %% sun %.2f, shade %.2f\n", e, sun, half, shade);
			CHECK(shade < 0.5 * sun && half > shade && half <= sun, "its shade does not show: %.2f against %.2f in the sun", shade, sun);
		}
	}
	{   // an air-to-air missile's trail: sampled as finely for its size as a SAM's, blooming as much in the end, still narrow
		// just behind it (the project lead 2026-12-20: "don't curve and bend and bloom like SAM trails do")
		Json m = cfg; for (auto& [k, v] : cfg["missile_smoke"]["trail"].obj) m.obj["damage_smoke"].obj[k] = v;
		{ Json f; f.type = Json::Bool; f.b = false; m.obj["damage_smoke"].obj["physics"].obj["enabled"] = f; }
		const DamageCfg md(m); const MotorSmokeCfg mc(cfg);
		LiveTrail T; T.seed = 3;
		for (double t = 0; t < 4.0; t += 0.04) {
			MissileIn q; q.id = 5; q.t = t; q.flight = t; q.name = "x"; q.p = V3(900 * t, 5000 + 40 * t * t, 0); q.v = V3(900, 80 * t, 0); q.fwd = norm(q.v);
			q.mo.known = true; q.mo.b1 = 9; q.mo.ob = 0.8; q.mo.dia = 0.178; missile_feed(T, q, mc, md);
		}
		double worst = 0, off = 0;
		for (size_t i = 2; i < T.s.size(); i++) worst = std::max(worst, len(T.s[i].p - T.s[i - 1].p));
		for (auto& q : T.s) { const double x = q.p.x + 1.5; off = std::max(off, std::fabs(q.p.y - (5000 + 40 * (x / 900) * (x / 900)))); }
		CHECK(worst < 26 && off < 0.6, "an AAM's samples are up to %.1f m apart, %.2f m off its path", worst, off);
		Prims P0 = trail_primitives(T, 3.96, m), P1 = trail_primitives(T, 9.0, m);
		double near_s = 0, old_s = 0; int n = 0;
		for (auto& t : P0.tubes) if (T.head_p.x - t.b.x < 100) near_s = std::max(near_s, t.s);
		for (auto& t : P1.tubes) { old_s += t.s; n++; }
		old_s /= std::max(n, 1);
		std::printf("AAM trail: samples up to %.1f m apart; %.1f m wide within 100 m of it, %.1f m on average 5 s later\n", worst, 2 * near_s, 2 * old_s);
		CHECK(near_s < 3.0 && old_s > 3.5 * sample_r0(T, false, md), "an AAM trail's bloom: %.2f m near it, %.2f m later", near_s, old_s);
	}
	CHECK(!cfg["missile_smoke"]["launch_view"]["enabled"].b, "a fighter's missile must have our trail from the rail, no cut from the game's (the project lead 2026-12-20)");
	if (fails) { std::printf("%d wake/damage check(s) FAILED\n", fails); return 1; }
	std::printf("wake + damage smoke OK\n");
	return 0;
}
