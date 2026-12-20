// Native tests of addon/src/plume.hpp: a missile's trail from its motor's physics. Build + run: addon/build.sh test
#include "../src/missile_smoke.hpp"
#include "../src/wreck.hpp"
#include "../src/impacts_bin.hpp"
#include <chrono>
#include <cstdio>
#include <fstream>
#include <sstream>
using namespace mfx;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

struct Shape { double dia, mb, tb, burn, v0, v1, acc, op, y0; bool up; };
static const Shape SA10{0.508, 87.74, 210000, 10.6, 25, 1600, 190, 1.0, 12, true}, R27{0.23, 11.17, 25634, 6.0, 280, 1000, 130, 0.9, 5000, false};
static LiveTrail fly(const Shape& s, const MotorSmokeCfg& mc, const DamageCfg& dc, double dt = 0.03, double wind = 0)
{
	LiveTrail T; T.seed = 4242; V3 p(0, s.y0, 0); double v = s.v0, ang = s.up ? 1.5 : 0.0;
	for (double t = 0; t < s.burn; t += dt) {
		const V3 d(std::cos(ang), std::sin(ang), 0);
		MissileIn q; q.id = 9; q.t = t; q.flight = t; q.name = "x"; q.p = p; q.v = d * v; q.fwd = d; q.wind = V3(0, 0, wind);
		q.mo.known = true; q.mo.b1 = s.burn; q.mo.ob = s.op; q.mo.dia = s.dia; q.mo.mb = s.mb; q.mo.tb = s.tb; q.mo.xback = 2;
		if (s.up) { q.ground.n = 1; q.ground.h = {0}; }
		missile_feed(T, q, mc, dc);
		p = p + d * (v * dt); v = std::min(s.v1, v + s.acc * dt); if (s.up && ang > 0.7) ang -= 0.1 * dt;
	}
	return T;
}

int main(int argc, char** argv)
{
	std::ifstream f(std::string(argc > 1 ? argv[1] : "..") + "/config/impacts.json"); std::stringstream ss; ss << f.rdbuf();
	Json cfg; CHECK(JsonParser::parse(ss.str(), cfg), "config/impacts.json does not parse");
	Json m = cfg; for (auto& [k, v] : cfg["missile_smoke"]["trail"].obj) m.obj["damage_smoke"].obj[k] = v;
	const DamageCfg dc(m); const MotorSmokeCfg mc(cfg); const PlumeCfg& c = dc.plume;
	CHECK(c.on, "the trail physics is off in the shipped config");

	{   // the closed forms against the equations stepped through time: a jet, a rising line, both, in still and turbulent air
		const V3 v(0, 300, 0);
		PlumeLaid q = plume_lay(c, 87.7, 2393, 1.0, V3(0, 500, 0), 0, v, V3(), 500);
		const double pi = 3.14159265358979;
		for (int mode = 0; mode < 3; mode++) {
			PlumeLaid k = q; PlumeCfg kc = c; kc.turb = 0; kc.brunt = 0;
			if (mode == 0) k.B = 0; else if (mode == 1) k.M = 0;
			double r = k.r0, x = 0, z = 0; const double dt = 2e-4;
			for (double t = 0; t < 10; t += dt) {
				const double A = pi * k.rho * r * r, u = k.M / A, w = k.B * (t + 0.5 * dt) / A;
				r += (kc.jet * u + kc.thermal * w) * dt; x += u * dt; z += w * dt;
			}
			const PlumeNow n = plume_now(k, kc, 10);
			CHECK(std::fabs(n.r / r - 1) < 0.01, "mode %d: radius %.2f, stepped %.2f", mode, n.r, r);
			CHECK((x < 1 || std::fabs(n.back / x - 1) < 0.2) && (z < 1 || std::fabs(n.rise / z - 1) < 0.2), "mode %d: back %.1f (%.1f), up %.1f (%.1f)", mode, n.back, x, n.rise, z);
		}
	}
	{   // what must fall out of it
		auto at = [&](double mdot, double ve, double V, double y, double wind, double s) { return plume_now(plume_lay(c, mdot, ve, 1, V3(0, y, 0), 0, V3(V, 0, 0), V3(0, 0, wind), y, mdot > 50 ? 0.508 : 0.23), c, s); };
		const double slow = at(87.7, 2393, 60, 100, 0, 3).r, fast = at(87.7, 2393, 1200, 100, 0, 3).r;
		const double behind = at(11.17, 2295, 800, 5000, 0, 0.1).r, later = at(11.17, 2295, 800, 5000, 0, 10).r;
		const double calm = at(87.7, 2393, 600, 100, 0, 40).r, windy = at(87.7, 2393, 600, 100, 15, 40).r;
		std::printf("plume: SA-10 at 60 m/s %.1f m radius after 3 s, at 1200 m/s %.1f; R-27 %.2f m 80 m behind it, %.1f m after 10 s; 40 s on, calm %.1f, in 15 m/s of wind %.1f; risen %.1f m\n",
		            slow, fast, behind, later, calm, windy, at(87.7, 2393, 600, 100, 0, 40).rise);
		CHECK(slow > 2 * fast, "a slow missile's trail must bloom wider");
		CHECK(behind < 2.0 && later > 2 * behind, "narrow behind the missile, wider later");
		CHECK(windy > 1.2 * calm, "wind must spread it faster");
		CHECK(at(87.7, 2393, 600, 100, 0, 40).rise > 5 && at(87.7, 2393, 600, 100, 0, 600).rise < 2000, "hot smoke rises, and stops");
		CHECK(at(87.7, 2393, 2900, 20000, 0, 2).back < 0 && at(87.7, 2393, 500, 1000, 0, 2).back > 0, "faster than its exhaust, its smoke is dragged along; slower, blown back");
	}
	for (const Shape* s : {&SA10, &R27}) {   // the drawn trail carries the smoke the motor made: no more, no less, however old
		const LiveTrail T = fly(*s, mc, dc);
		double laid = 0;
		for (auto& q : T.s) { CHECK(q.pl.ok(), "a sample without its physics"); if (q.p.y > 300) laid += q.pl.sig * q.pl.seg; }
		for (double age : {0.5, 5.0, 25.0}) {
			const Prims P = trail_primitives(T, s->burn + age, m);
			double drawn = 0, worst_s = 0;
			for (auto& t : P.tubes) { CHECK(std::isfinite(t.rho + t.s + t.a.x + t.b.y) && t.s > 0, "not finite"); if (t.a.y > 300) drawn += (t.lit >= 0 ? billow_keeps(P.nz) : 1.0) * 3.14159 * t.rho * t.s * t.s * len(t.b - t.a); worst_s = std::max(worst_s, t.s); }
			for (auto& b : P.blobs) if (b.c.y > 300) drawn += b.rho * 5.568 / std::sqrt(b.M[0][0] * b.M[1][1] * b.M[2][2]);
			std::printf("smoke: laid %.0f m2, drawn %.0f m2 %.1f s after burnout (widest %.0f m)\n", laid, drawn, age, worst_s);
			CHECK(drawn > 0.75 * laid && drawn < 1.25 * laid, "drawn %.0f of %.0f m2", drawn, laid);
		}
	}
	{   // no jumps: each shape moves smoothly from frame to frame while nothing is merged
		const LiveTrail T = fly(SA10, mc, dc, 0.03, 6);
		double worst = 0;
		for (double t = SA10.burn + 1; t < SA10.burn + 8; t += 0.5) {
			const Prims A = trail_primitives(T, t, m), B = trail_primitives(T, t + 0.01, m);
			if (A.tubes.size() != B.tubes.size()) continue;
			for (size_t i = 0; i < A.tubes.size(); i++) worst = std::max(worst, len(B.tubes[i].a - A.tubes[i].a - V3(0, 0, 0.06)));
		}
		CHECK(worst < 0.5, "a point of the trail jumps %.2f m in 10 ms", worst);
	}
	for (const Shape* sh : {&SA10, &R27}) for (double cut : {0.5, 1.5, 4.0}) {   // all of it inside its box, from the first moments on (or it is cut off at the screen's edge)
		Shape s1 = *sh; s1.burn = cut; const LiveTrail T = fly(s1, mc, dc);
		for (double age : {0.0, 0.5, 3.0, 20.0}) {
			const double now = cut - 0.03 + age; V3 lo, hi; trail_bounds(T, now, m, lo, hi); double out = 0;
			for (auto& t : trail_primitives(T, now, m).tubes) for (const V3& e : {t.a, t.b}) out = std::max({out, lo.x - e.x + 2 * t.s, e.x + 2 * t.s - hi.x, lo.y - e.y + 2 * t.s, e.y + 2 * t.s - hi.y, lo.z - e.z + 2 * t.s, e.z + 2 * t.s - hi.z});
			CHECK(out <= 0, "%.1f m of it outside its box, %.1f s after a %.1f s burn", out, age, cut);
		}
	}
	{   // its texture rides with the smoke: in a wind that changes with height, launched in still air, it never slides through it
		LiveTrail T; T.seed = 5; V3 p(0, 20, 0); double v = 25;
		for (double t = 0; t < 8; t += 0.03) { MissileIn q; q.id = 9; q.t = t; q.flight = t; q.name = "x"; q.p = p; q.v = V3(0.2, 1, 0) * v; q.fwd = norm(q.v); q.wind = V3(0, 0, 0.008 * p.y); q.mo.known = true; q.mo.b1 = 10.6; q.mo.ob = 1; q.mo.dia = 0.508; q.mo.mb = 87.74; q.mo.tb = 210000; q.mo.xback = 2; q.ground.n = 1; q.ground.h = {0}; missile_feed(T, q, mc, dc); p = p + q.v * 0.03; v += 190 * 0.03; }
		T.ended = true; double slide = 0, slip = 0; int n = 0;
		const Prims A = trail_primitives(T, 12.0, m), B = trail_primitives(T, 12.5, m);
		CHECK(A.tubes.size() == B.tubes.size(), "not the same stretches");
		for (size_t i = 0; i < std::min(A.tubes.size(), B.tubes.size()); i++) { slide = std::max(slide, len(B.tubes[i].no + (B.tubes[i].b - B.tubes[i].a) * 0.5 - A.tubes[i].no - (A.tubes[i].b - A.tubes[i].a) * 0.5) / A.tubes[i].s); if (i && len(A.tubes[i - 1].b - A.tubes[i].a) < 1e-6) { slip += len(A.tubes[i - 1].no + (A.tubes[i - 1].b - A.tubes[i - 1].a) - A.tubes[i].no) / A.tubes[i].s; n++; } }
		std::printf("in wind shear: the texture slides %.3f of its radius through the smoke in half a second, slips %.2f of its radius between stretches\n", slide, slip / std::max(n, 1));
		CHECK(slide < 0.05 && slip / std::max(n, 1) < 0.45, "slides %.2f, slips %.2f", slide, slip / std::max(n, 1));
	}
	{   // its eddies turn parts of it, never the whole tube as one (the project lead 2026-12-20: "the whole tube rotates uniformly which looks
		// off"): how far the cross-section turns as a block, against how far the smoke in it moves at all
		double block = 0, moved = 0; int n = 0;
		for (int i = 0; i < 1500; i++) {
			const double r = 8.9 * std::exp2((i % 7) / 7.0);   // (the trail's radius in the noise's units: one octave to the next)
			const V3 c(137.1 * (i % 37), 91.7 * (i % 11), 53.3 * (i % 19)); V3 d[60], p[60], mean;
			for (int k = 0; k < 60; k++) { const double an = 2.399963 * k, q = r * std::sqrt((k + 0.5) / 60); p[k] = V3(0, q * std::cos(an), q * std::sin(an)); d[k] = vortices(c + p[k], 1.0) - (c + p[k]); mean = mean + d[k] * (1.0 / 60); }
			double tw = 0, rr = 0, m2 = 0; for (int k = 0; k < 60; k++) { const V3 e = d[k] - mean; tw += p[k].y * e.z - p[k].z * e.y; rr += dot(p[k], p[k]); m2 += dot(d[k], d[k]); }
			block += tw / rr * tw / rr * rr / 60; moved += m2 / 60; n++;
		}
		std::printf("eddies: %.0f %% of the smoke's turning is the whole tube's (as one block)\n", 100 * std::sqrt(block / moved));
		CHECK(std::sqrt(block / moved) < 0.2 && moved / n > 0.3, "the tube turns as one: %.2f", std::sqrt(block / moved));
	}
	{   // the blast from above (the project lead 2026-12-20): long and hard on smoke laid at the launcher, next to none high up; none once
		// the motor is out; the smoke it turns over bulges into billows, the same smoke in all
		const LiveTrail T = fly(SA10, mc, dc), U = [&] { DamageCfg d0 = dc; d0.plume.blast_m = 0; return fly(SA10, mc, d0); }();
		auto at = [&](const LiveTrail& Z, double y) { const TrailSample* b = &Z.s[0]; for (auto& q : Z.s) if (std::fabs(q.p.y - y) < std::fabs(b->p.y - y)) b = &q; return *b; };
		const TrailSample lo = at(T, 30), mid = at(T, 400), hi = at(T, 4000);
		std::printf("blast from above: smoke laid 30 m up is blown %.0f m and turned %.1f rad, 400 m up %.0f m / %.1f, 4 km up %.1f m / %.1f\n", len(lo.blown), lo.whirl, len(mid.blown), mid.whirl, len(hi.blown), hi.whirl);
		CHECK(lo.whirl > 2 * mid.whirl && mid.whirl > 2 * hi.whirl && len(lo.blown) > 10 && len(lo.blown) < 80 && lo.blown.y < 0, "the blast does not fall off with height");
		CHECK(len(at(U, 30).blown) == 0 && at(U, 30).whirl == 0, "the blast switched off, still blowing");
		auto wide = [&](const LiveTrail& Z) { double w = 0; int n = 0; for (auto& t : trail_primitives(Z, SA10.burn + 2, m).tubes) if (t.a.y < 250) { w += t.s; n++; } return w / std::max(n, 1); };
		CHECK(wide(T) > 1.15 * wide(U), "low smoke no wider for it: %.1f m, without %.1f", wide(T), wide(U));
	}
	{   // its box kept between frames (trail_bounds): frame after frame, burning and after, every bit of it inside
		for (const Shape* sh : {&SA10, &R27}) {
			LiveTrail T; T.seed = 4242; V3 p(0, sh->y0, 0); double v = sh->v0, ang = sh->up ? 1.5 : 0.0, out = 0; int frames = 0;
			for (double t = 0; t < sh->burn + 30; t += t < sh->burn ? 1 / 60.0 : 0.11) {
				if (t < sh->burn) {
					const V3 d(std::cos(ang), std::sin(ang), 0); MissileIn q; q.id = 9; q.t = t; q.flight = t; q.name = "x"; q.p = p; q.v = d * v; q.fwd = d; q.wind = V3(2, 0, 9);
					q.mo.known = true; q.mo.b1 = sh->burn; q.mo.ob = sh->op; q.mo.dia = sh->dia; q.mo.mb = sh->mb; q.mo.tb = sh->tb; q.mo.xback = 2; if (sh->up) { q.ground.n = 1; q.ground.h = {0}; }
					missile_feed(T, q, mc, dc); p = p + d * (v / 60); v = std::min(sh->v1, v + sh->acc / 60); if (sh->up && ang > 0.7) ang -= 0.1 / 60;
				} else T.ended = true;
				V3 lo, hi; trail_bounds(T, t, m, lo, hi); frames++;
				if (frames % 7 == 0) for (auto& q : trail_primitives(T, t, m).tubes) for (const V3& e : {q.a, q.b}) out = std::max({out, lo.x - e.x + 2 * q.s, e.x + 2 * q.s - hi.x, lo.y - e.y + 2 * q.s, e.y + 2 * q.s - hi.y, lo.z - e.z + 2 * q.s, e.z + 2 * q.s - hi.z});
			}
			CHECK(out <= 0, "%.1f m of it outside its kept box", out);
		}
	}
	{   // settings kept with the config are the ones read fresh, and a changed copy never keeps them
		Json k = m; compile_cfg<Light, FrameCfg, DamageCfg, TrailLook, WreckCfg, MotorSmokeCfg>(k);
		CHECK(k.compiled.v && !Json(k).compiled.v, "a copy carried the settings along");
		const LiveTrail T = fly(SA10, mc, dc, 0.03, 6);
		const Prims A = trail_primitives(T, 20, m), B = trail_primitives(T, 20, k);
		CHECK(A.tubes.size() == B.tubes.size() && A.nz.b_carve == B.nz.b_carve && A.nz.lift_top == B.nz.lift_top && A.layers == B.layers, "other settings");
		double w = 0; for (size_t i = 0; i < A.tubes.size(); i++) w = std::max({w, len(A.tubes[i].a - B.tubes[i].a), std::fabs(A.tubes[i].rho - B.tubes[i].rho), len(A.tubes[i].col - B.tubes[i].col)});
		CHECK(w == 0, "other shapes (%g)", w);
	}
	{   // the haze's curves from tables
		double wl = 0, wd = 0; const ToneTables& t = tone_tables();
		for (int i = 0; i <= 100000; i++) { const double c = i * 1e-5, x = std::pow(10.0, -5 + 8 * c); wl = std::max(wl, std::fabs(srgb_enc1(aces1(t.to_light(c))) - srgb_enc1(aces1(aces_inv_1(srgb_dec1(c)))))); wd = std::max(wd, std::fabs(t.to_display(x) - srgb_enc1(aces1(x)))); }
		std::printf("tone tables: off by at most %.6f and %.6f of white\n", wl, wd);
		CHECK(wl < 4e-4 && wd < 4e-4, "tone tables off by %.5f, %.5f", wl, wd);
	}
	{   // far off, stretches shorter than a pixel drawn as one: far fewer, the same smoke; up close nothing changes
		const LiveTrail T = fly(SA10, mc, dc);
		auto all = [&](double dist, size_t& n, double& smoke) { TrailShade ts; ts.px = 0.00104; ts.cam = V3(0, 3000, dist); const Prims P = trail_primitives(T, SA10.burn + 8, m, 1, 1, ts); n = P.tubes.size(); smoke = 0; for (auto& t : P.tubes) smoke += t.rho * t.s * t.s * len(t.b - t.a); };
		size_t n0, n1, n2; double s0, s1, s2; { const Prims P = trail_primitives(T, SA10.burn + 8, m); n0 = P.tubes.size(); s0 = 0; for (auto& t : P.tubes) s0 += t.rho * t.s * t.s * len(t.b - t.a); }
		all(2000, n1, s1); all(90000, n2, s2);
		std::printf("a trail's stretches: %zu in all, %zu at 2 km, %zu at 90 km; its smoke %.3f and %.3f of it\n", n0, n1, n2, s1 / s0, s2 / s0);
		CHECK(n2 < 0.75 * n0 && std::fabs(s1 / s0 - 1) < 0.02 && std::fabs(s2 / s0 - 1) < 0.07, "%zu -> %zu, smoke x%.3f", n0, n2, s2 / s0);
	}
	{   // it never goes into the ground, and its box holds all of it
		const LiveTrail T = fly(SA10, mc, dc, 0.03, 6);
		for (double age : {1.0, 20.0, 60.0}) {
			const double now = SA10.burn + age;
			const Prims P = trail_primitives(T, now, m);
			V3 lo, hi; trail_bounds(T, now, m, lo, hi);
			for (auto& t : P.tubes) {
				CHECK(t.a.y >= 0.5 && t.b.y >= 0.5, "smoke under the ground (%.1f)", std::min(t.a.y, t.b.y));
				CHECK(t.a.x >= lo.x && t.a.x <= hi.x && t.a.z >= lo.z && t.a.z <= hi.z && t.a.y <= hi.y, "a tube outside the trail's box at %.0f s", age);
			}
		}
		const auto t0 = std::chrono::steady_clock::now();
		size_t n = 0; for (int i = 0; i < 50; i++) n += trail_primitives(T, 12.0 + 0.01 * i, m).tubes.size();
		std::printf("cost: %.2f ms a frame for an SA-10's whole trail (%zu tubes)\n", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 50, n / 50);
	}
	{   // the hook's line with the motor's flow and thrust; an older one without
		MissileIn a, b; unsigned long long sq;
		CHECK(parse_missile_packet("MFXM1 1 1.0 9 X 0 500 0 300 0 0 1.0 3 -4 0.90 0.90 4.50 1.000 4.50 19.40 0.500 1 1 1 0 3.15 0.400 42.860 106000 9.870 18000 O 1 0 0", a, sq) && a.mo.known && a.mo.ms == 9.87 && a.mo.dia == 0.4 && a.fwd.x == 1, "flow and thrust not read");
		CHECK(parse_missile_packet("MFXM1 1 1.0 9 X 0 500 0 300 0 0 1.0 3 -4 0.90 0.90 4.50 1.000 4.50 19.40 0.500 1 1 1 0 3.15 0.400 O 1 0 0", b, sq) && b.mo.known && b.mo.mb == 0 && b.mo.dia == 0.4, "an older hook's line");
		a.flight = 2; const MotorSmoke s1 = motor_smoke(a, mc); a.flight = 10; const MotorSmoke s2 = motor_smoke(a, mc); b.flight = 2;
		CHECK(std::fabs(s1.mdot - 42.86) < 1e-9 && std::fabs(s1.ve - 106000 / 42.86) < 1e-6 && std::fabs(s2.mdot - 9.87) < 1e-9, "boost %.1f kg/s, sustain %.1f", s1.mdot, s2.mdot);
		CHECK(motor_smoke(b, mc).mdot > 20 && motor_smoke(b, mc).mdot < 100, "a motor of unknown flow: %.1f kg/s", motor_smoke(b, mc).mdot);
	}
	{   // the smoke comes out of the flame: unseen and on the body's axis in it, as wide as it where it ends (the project lead's
		// capture: an SA-10 at 330 m/s turning, its smoke half as wide as the flame and under it)
		const PlumeLaid q = plume_lay(c, 87.74, 2393, 1, V3(0, 600, 0), 0, V3(330, 0, 0), V3(), 600, 0.508);
		const double fl = c.flame_len * 0.508, fr = c.flame_r * 0.508;
		double s = 0; while (330 * s + plume_now(q, c, s).back < fl) s += 1e-4;   // (its age at the flame's end)
		const double r = plume_radius(q, c, s);
		std::printf("flame: %.0f m long, %.1f m radius; the smoke is %.1f m there, %.3f s old, %.0f %% of it showing; %.0f %% at a fifth of the way\n", fl, fr, r, s, 100 * plume_shows(q, c, s), 100 * plume_shows(q, c, s / 5));
		CHECK(r > 0.65 * fr && r < 1.5 * fr, "smoke %.1f m, flame %.1f m", r, fr);
		CHECK(plume_shows(q, c, s / 5) < 0.05 && plume_shows(q, c, s) > 0.1 && plume_shows(q, c, 0.3) > 0.99, "the smoke must show as it leaves the flame");
	}
	{   // its surface (tube_billow): lumps however dense it is - across a dense tube the light and the outline vary; far off, under
		// the pixels, exactly its average, so nothing changes with distance but the detail
		Prims P; frame_settings(P, m, Light(m));
		Tube t; t.a = V3(-60, 0, 0); t.b = V3(60, 0, 0); t.s = 5; t.rho = 2; t.nk = P.nz.b_nk; t.no = V3(3, 3 + 24 * t.nk, 0.4); t.lit = 0;
		auto at = [&](double x, double y, double pix, double* rl) { P.nz.pix_ang = pix; return tube_erosion(V3(60 + x, y, 0), y * y / 25, t, P.nz, rl, 300, V3(0, 0, 1)); };
		double lo = 9, hi = 0, elo = 9, ehi = 0, sum = 0; int n = 0;
		for (double x = -50; x < 50; x += 0.7) { double r; at(x, 0, 0.0005, &r); lo = std::min(lo, r); hi = std::max(hi, r); const double e = at(x, 8, 0.0005, &r); elo = std::min(elo, e); ehi = std::max(ehi, e);
			for (double y = -12; y <= 12; y += 0.5) { sum += at(x, y, 0.0005, &r) * std::exp(-y * y / 25) * 0.5; n++; } }
		const double keeps = sum / n * 49 / (1.7724538509 * 5);
		double far_r; const double f1 = at(0, 4, 0.2, &far_r), f2 = at(17, 4, 0.2, &far_r);
		std::printf("surface: light %.2f .. %.2f along its middle, smoke %.3f .. %.3f at its edge; %.2f of it left (made up for %.2f)\n", lo, hi, elo, ehi, keeps, billow_keeps(P.nz));
		CHECK(hi - lo > 0.2 && ehi > 5 * elo, "a dense trail's surface is smooth: light %.2f .. %.2f, edge %.3f .. %.3f", lo, hi, elo, ehi);
		CHECK(f1 == f2, "far off it must be even");
		CHECK(keeps > 0.7 * billow_keeps(P.nz) && keeps < 1.8 * billow_keeps(P.nz), "the surface keeps %.2f, made up for %.2f", keeps, billow_keeps(P.nz));
	}
	{   // no tiger stripes (the project lead 2026-12-20): however much the trail has widened since its lumps' places were counted,
		// they are about as long as they are wide - the light's changes per radius along it against across it
		Prims P; frame_settings(P, m, Light(m));
		for (double lvl : {-1.5, 0.0, 0.5, 2.0, 3.3}) {
			const double s = 5 * std::exp2(lvl), len_ = 60 * s;
			Tube t; t.a = V3(-len_ / 2, 0, 0); t.b = V3(len_ / 2, 0, 0); t.s = s; t.rho = 10 / s; t.nk = P.nz.b_nk; t.no = V3(3, 3 + len_ / 5 * t.nk, 0); t.lit = 0; t.lvl = lvl;
			P.nz.pix_ang = 1e-5;
			auto light = [&](double x, double y) { double r; tube_erosion(V3(len_ / 2 + x, y, 0), y * y / (s * s), t, P.nz, &r, 300, V3(0, 0, 1)); return r; };
			double al = 0, ac = 0;
			for (int i = 0; i < 300; i++) { const double x = (i - 150) * 0.15 * s, e = 0.02 * s; al += std::fabs(light(x + e, 0) - light(x - e, 0)); ac += std::fabs(light(x, e) - light(x, -e)); }
			std::printf("lumps: widened x%.1f, changing %.2f times as fast along the trail as across it\n", std::exp2(lvl), al / ac);
			CHECK(al / ac < 1.6 && al / ac > 0.2, "striped: %.2f", al / ac);
		}
		const LiveTrail T = fly(SA10, mc, dc);
		CHECK(trail_primitives(T, SA10.burn + 5, m).blobs.empty(), "puffs drawn on top of the trail's own lumps");
	}
	// ---------------------------------------------------------------- a burning wreck's smoke (fire_lay; the project lead 2026-12-20)
	const DamageCfg wdc(cfg); const WreckCfg wc(cfg); const FireCfg& fc = wdc.fire;
	CHECK(fc.on, "the wreck's physics is off in the shipped config");
	auto fall = [&](double V, double fuel, double span, double secs, Wreck& W) {
		KillIn k; k.a.id = 77; k.a.kind = 1; k.a.t = 100; k.a.p = V3(0, 9000, 0); k.a.v = V3(V, 0, 0); k.a.f = V3(1, 0, 0); k.a.wind = V3(0, 0, 5); k.a.agl = 9000; k.a.damage = 1;
		k.a.span = span; k.a.length = 1.4 * span; k.a.type = "x"; k.fuel_kg = 4000 * fuel; k.fuel_max = 4000;
		W = make_wreck(k, wc, wdc, nullptr); start_trails(W, wc, wdc);
		const double end = W.t_ign + secs; for (double t = 100; t < end; t += 1 / 60.0) advance(W, t, wc, wdc);
		return W.t_sim;
	};
	{   // heat and the speed of the fall
		const V3 p(0, 3000, 0); const double A = 60, mg = 15000 * 9.81;
		auto at = [&](double V, double D, double s, double heat = 1) { FireCfg c = fc; c.heat_J *= heat; return plume_now(fire_lay(c, A, D, p, 0, V3(0, -V, 0), V3(), 3000), c.p, s); };
		auto sig = [&](double V) { return fire_lay(fc, A, mg, p, 0, V3(0, -V, 0), V3(), 3000).sig; };
		std::printf("wreck: burns %.1f kg/s at 110 m/s; radius %.1f m after 1 s, %.1f after 10, %.1f after 40; risen %.0f m by then; soot a metre %.0f m2 at 60 m/s, %.0f at 250\n",
		            fire_burn(fc, A, 110), at(110, mg, 1).r, at(110, mg, 10).r, at(110, mg, 40).r, at(110, mg, 40).rise, sig(60), sig(250));
		CHECK(at(110, mg, 40).r > 1.02 * at(110, mg, 40, 0).r && at(110, mg, 40).rise > 5, "the fire's heat must widen its smoke and lift it");
		CHECK(sig(250) < 0.7 * sig(60), "a faster wreck must leave less soot a metre");
		CHECK(fire_burn(fc, A, 250) > 1.3 * fire_burn(fc, A, 60), "a fire burns faster in a faster wind");
		CHECK(at(250, mg * 5, 5).r > 1.15 * at(110, mg, 5).r, "a fast wreck's bigger drag must mix its smoke wider");
		CHECK(at(110, mg, 5).back < -5, "the air a wreck drags along must take its smoke after it (%.1f)", at(110, mg, 5).back);
		CHECK(at(110, mg, 40).r > 2 * at(110, mg, 1).r, "it must keep expanding");
	}
	{   // the drawn smoke is the soot the fire made; falling at its terminal speed its drag is its weight; nothing out of the box
		Wreck W; const double now = fall(220, 1, 11.4, 30, W);
		const WreckBody& b = W.bodies[0]; LiveTrail& T = *b.trail;
		CHECK(std::fabs(b.drag_a - 9.81) < 2.5, "falling steadily, the air holds it with %.1f m/s2", b.drag_a);
		double laid = 0, drawn = 0; int bad = 0;
		auto counts = [&](double age) { return age > 2.5 && age < 25; };   // (out of the flames, before the last of it is taken away)
		const double t_full = W.t_ign + wc.smoke_build_s;
		for (auto& q : T.s) if (q.kill && q.t > t_full && counts(now - q.t)) laid += q.pl.sig * q.pl.seg;
		TrailShade ts; const Prims P = trail_primitives(T, now, cfg, 1, 1, ts);
		Prims F; frame_settings(F, cfg, Light(cfg)); const double keep = billow_keeps(soot_noise(F.nz));
		V3 lo, hi; trail_bounds(T, now, cfg, lo, hi);
		double y0 = 1e30, y1 = -1e30; for (auto& q : T.s) if (q.kill && q.t > t_full && counts(now - q.t)) { const double y = trail_pos(q, now, wdc).y; y0 = std::min(y0, y); y1 = std::max(y1, y); }
		for (auto& t : P.tubes) {
			if (t.fire) continue;
			if (!t.soot) bad++;
			CHECK(std::isfinite(t.rho + t.s + t.a.x + t.b.y + t.no.x + t.lvl), "not finite");
			CHECK(t.a.y - t.s > lo.y && t.a.y + t.s < hi.y && t.a.x > lo.x && t.a.z < hi.z, "smoke outside the trail's box");
			const double y = 0.5 * (t.a.y + t.b.y); if (y > y0 && y < y1) drawn += keep * 3.14159 * t.rho * t.s * t.s * len(t.b - t.a);
		}
		std::printf("wreck smoke: laid %.0f m2, drawn %.0f m2 (%zu tubes, %zu fire shapes), held by the air with %.1f m/s2\n", laid, drawn, P.tubes.size(), P.blobs.size(), b.drag_a);
		CHECK(bad == 0, "%d stretches of it drawn without its surface", bad);
		CHECK(drawn > 0.75 * laid && drawn < 1.3 * laid, "drawn %.0f of %.0f m2 of soot", drawn, laid);
		for (auto& q : P.blobs) CHECK(q.em.x > 0 || q.rho < 1, "a puff of smoke on top of the trail's own body");
		double worst = 0;   // smooth from frame to frame
		for (double t = now; t < now + 3; t += 0.4) {
			LiveTrail Z = T; Z.ended = true;
			const Prims a = trail_primitives(Z, t, cfg), c = trail_primitives(Z, t + 0.01, cfg);
			if (a.tubes.size() == c.tubes.size()) for (size_t i = 0; i < a.tubes.size(); i++) if (!a.tubes[i].fire) worst = std::max(worst, len(c.tubes[i].a - a.tubes[i].a));
		}
		CHECK(worst < 1.6, "a point of it jumps %.2f m in 10 ms", worst);
		{   // its flames reach the wreck in every frame, and in a wind its stretches read one field of air: each where the last one ends
			KillIn k; k.a.id = 78; k.a.kind = 1; k.a.t = 100; k.a.p = V3(0, 9000, 0); k.a.v = V3(220, 0, 0); k.a.f = V3(1, 0, 0); k.a.wind = V3(6, 0, 20); k.a.agl = 9000; k.a.damage = 1; k.a.span = 11.4; k.a.length = 16; k.a.type = "x";
			Wreck G = make_wreck(k, wc, wdc, nullptr); start_trails(G, wc, wdc);
			double gap = 0, slip = 0, t = 100; int ns = 0;
			for (; t < G.t_ign + 12; t += 1 / 60.0) {
				advance(G, t, wc, wdc);
				if (t < G.t_ign + 6) continue;
				const Prims Q = trail_primitives(*G.bodies[0].trail, t, cfg);
				double nr = 1e9; for (auto& q : Q.tubes) if (q.fire) nr = std::min({nr, len(q.a - G.bodies[0].p), len(q.b - G.bodies[0].p)});
				gap = std::max(gap, nr);
				const Tube* p = nullptr; for (auto& q : Q.tubes) if (q.soot && !q.fire) { if (p && len(p->b - q.a) < 1e-6) slip += len(p->no + (p->b - p->a) - q.no) / q.s, ns++; p = &q; }
			}
			slip /= std::max(ns, 1);
			std::printf("wreck in wind: flames at most %.1f m from it, its texture slips %.3f of its radius between stretches\n", gap, slip);
			CHECK(gap < 4.0 && slip < 0.35, "flames %.1f m off the wreck, texture slipping %.2f radii", gap, slip);
		}
		for (double V : {60.0, 200.0, 300.0}) {   // as much fire a second however fast it falls
			LiveTrail Z; Z.emit_s = fc.every_s; Z.seed = 3; AirIn a; a.id = 1; a.kind = 1; a.damage = 1; a.span = 11.4; a.length = 1e-6; a.f = V3(1, 0, 0); a.v = V3(V, 0, 0);
			for (double t = 0; t < 6; t += 1 / 60.0) { a.t = t; a.p = V3(V * t, 5000, 0); trail_feed(Z, a, wdc); trail_lay(Z, fc.p, [&](const TrailSample& q) { return fire_lay(fc, 60, 1.5e5, q.p, q.t, q.v, V3(), 5000); }); Z.pl_now = Z.s.back().pl; }
			double n = 0, far = 0; for (auto& q : trail_primitives(Z, a.t, cfg).tubes) if (q.fire) { n += q.em.x * q.s * q.s * len(q.b - q.a); far = std::max(far, len(q.a - a.p)); }
			std::printf("wreck fire at %.0f m/s: light %.0f, reaching %.0f m behind it\n", V, n, far);
			CHECK(n > 5 && far > 12 && far < 75, "its flames: light %.0f, %.0f m long at %.0f m/s", n, far, V);
		}
		{   // a falling B-52 at 300 kts: a flame one to two of its lengths long; longer when faster, but far less than in step
			auto flame = [&](double V) { const double S = 56.8 * 49, A = fc.area * S * std::pow(S / 200, -0.3); LiveTrail Z; Z.emit_s = fc.every_s; AirIn a; a.id = 1; a.kind = 1; a.damage = 1; a.span = 56.8; a.length = 1e-6; a.f = V3(1, 0, 0); a.v = V3(V, 0, 0);
				for (double t = 0; t < 6; t += 1 / 60.0) { a.t = t; a.p = V3(V * t, 5000, 0); trail_feed(Z, a, wdc); trail_lay(Z, fc.p, [&](const TrailSample& q) { return fire_lay(fc, A, 2e6, q.p, q.t, q.v, V3(), 5000); }); Z.pl_now = Z.s.back().pl; }
				double far = 0; for (auto& q : trail_primitives(Z, a.t, cfg).tubes) if (q.fire) far = std::max(far, len(q.a - a.p)); return far / 49; };
			const double f100 = flame(100), f154 = flame(154), f300 = flame(300);
			std::printf("a B-52's flame: %.2f of its lengths at 100 m/s, %.2f at 300 kts, %.2f at 300 m/s\n", f100, f154, f300);
			CHECK(f154 > 0.9 && f154 < 2.0 && f300 > 1.2 * f100 && f300 < 2.2 * f100, "%.2f %.2f %.2f", f100, f154, f300);
		}
		Wreck E; fall(220, 0, 11.4, 10, E); double any = 0; for (auto& t : trail_primitives(*E.bodies[0].trail, E.t_sim, cfg).tubes) any += t.rho + t.em.x;
		CHECK(any == 0, "smoke off a wreck with no fuel");
		auto mean_sig = [](const LiveTrail& Z) { double m = 0; int n = 0; for (auto& q : Z.s) if (q.kill) { m += q.pl.sig; n++; } return m / n; };
		Wreck S; fall(220, 0.2, 11.4, 30, S); std::printf("soot a metre: full %.0f m2, a fifth of the fuel %.0f\n", mean_sig(T), mean_sig(*S.bodies[0].trail)); CHECK(mean_sig(*S.bodies[0].trail) < 0.75 * mean_sig(T), "little fuel must make less smoke");
	}
	{   // never a black hole (the project lead 2026-12-20: "the center of the smoke column loses all it's definition"): thick smoke in a
		// cloud's full shadow, as DCS exposes it then, keeps light and shade a screen can show, close by and far off
		Json lc = cfg; { auto num = [](double x) { Json j; j.type = Json::Num; j.num = x; return j; }; Json ls; ls.type = Json::Obj; ls.obj["elevation"] = num(62); ls.obj["azimuth"] = num(229); ls.obj["exposure"] = num(0.83); lc.obj["light"].obj["live_sun"] = ls; }
		Wreck W; const double now = fall(220, 1, 56.8, 20, W);
		const LiveTrail& T = *W.bodies[0].trail;
		for (double share : {0.0, 1.0}) for (double dist : {400.0, 2500.0, 8000.0}) {
			Prims P = trail_primitives(T, now, lc, share, 0.3 * share + 0.7); P.nz.pix_ang = 0.00104;
			double lo = 1e9, hi = 0, m = 0; int n = 0;
			for (auto& t : P.tubes) { if (!t.soot || t.rho * t.s < 0.3) continue;
				const V3 c = (t.a + t.b) * 0.5, o = c + V3(0, 0, -dist);
				for (double y : {-0.5, -0.2, 0.0, 0.2, 0.5}) { const Shaded s = shade(o, norm(c + V3(0.7 * y * t.s, y * t.s, 0) - o), 1e7, P); if (s.trans > 0.35) continue; const double b = 255 * s.col.y / (1 - s.trans); lo = std::min(lo, b); hi = std::max(hi, b); m += b; n++; } }
			m /= std::max(n, 1);
			std::printf("thick smoke %s, %.1f km: %.0f .. %.0f of 255, %.0f on average (%d places)\n", share > 0 ? "in the sun" : "under a cloud", dist / 1000, lo, hi, m, n);
			CHECK(n > 10 && m > 15 && m < 90 && hi - lo > 20, "its middle: %.0f .. %.0f", lo, hi);
		}
	}
	{   // its texture: the same soot however it is spread (strands, distance), coming apart as it spreads, with detail at every size
		Prims P; frame_settings(P, cfg, Light(cfg));
		{   // what the air mixes away for good: nothing of young smoke, its share of old; its thin parts go, its dense rolls stay
			Tube t; t.a = V3(-400, 0, 0); t.b = V3(400, 0, 0); t.s = 20; t.rho = 0.02; t.nk = P.nz.b_nk; t.soot = true; t.lit = 1;
			auto left = [&](double lvl, double* none) { t.lvl = lvl; double m = 0; int n = 0, z = 0; P.nz.pix_ang = 1e-5; for (int i = 0; i < 4000; i++) { t.no = V3(977.0 * (i % 60), 31.0 * (i % 7), 53.0 * (i % 11)); double r; const double v = tube_erosion(V3(400 + 1.7 * (i % 300), 0, 0), 0, t, P.nz, &r, 300, V3(0, 0, 1)); m += v; z += v < 0.02; n++; } if (none) *none = double(z) / n; return m / n; };
			double holes = 0, h0 = 0; const double gone = P.nz.s_gone; double young = left(0.35, &h0), old = left(1.0, &holes); P.nz.s_gone = 0; young /= left(0.35, nullptr); old /= left(1.0, nullptr); P.nz.s_gone = gone;
			std::printf("dissolving: %.2f of young smoke left, %.2f of old, %.0f %% of it clear gaps (young %.0f %%)\n", young, old, 100 * holes, 100 * h0);
			CHECK(young > 0.99 && old < 0.8 && old > 0.3 && holes > h0, "young %.2f, old %.2f, gaps %.2f", young, old, holes);
		}
		P.nz.s_gone = 0;
		for (double old : {0.0, 0.5, 0.99}) {
			Tube t; t.a = V3(-400, 0, 0); t.b = V3(400, 0, 0); t.s = 20; t.rho = 0.02; t.nk = P.nz.b_nk; t.soot = true; t.lit = 1; t.lvl = old;
			auto look = [&](double x, double y, double pix) { P.nz.pix_ang = pix; double r; return tube_erosion(V3(400 + x, y, 0), y * y / 400, t, P.nz, &r, 300, V3(0, 0, 1)); };
			Noise flat = P.nz; flat.s_carve = 0; const Noise nz0 = P.nz;
			double m = 0, v = 0, fine = 0; int n = 0;
			P.nz = flat; for (double x = -350; x < 350; x += 1.7) for (double y : {-9.0, 0.0, 9.0}) { t.no = V3(977.0 * (n % 60), 31.0 * (n % 7), 53.0 * (n % 11)); const double a = look(x, y, 1e-5), b = look(x + 0.5, y, 1e-5); m += a; v += a * a; fine += std::fabs(a - b); n++; }
			P.nz = nz0; m /= n; v = std::sqrt(v / n - m * m);
			std::printf("soot texture, %.0f %% come apart: average %.2f, varying by %.2f; half a metre along, by %.3f\n", 100 * old, m, v, fine / n);
			CHECK(m > 0.8 && m < 1.25, "its strands make or lose smoke: %.2f", m);
			CHECK(v > (old > 0.9 ? 0.45 : 0.15) && fine / n > 0.012, "no texture: %.2f, %.3f", v, fine / n);
			P.nz.s_carve = 0; CHECK(std::fabs(look(0, 5, 0.5) - 1) < 1e-6, "far off it must be its average"); P.nz = nz0;
		}
		// no seams ("long linear strands"): two stretches meeting at a bend have the same texture at the same place
		Tube u, v; for (Tube* t : {&u, &v}) { t->rho = 0.02; t->s = 20; t->nk = P.nz.b_nk; t->lit = 1; t->soot = true; t->lvl = 0.6; }
		u.a = V3(0, 0, 0); u.b = V3(22, 0, 0); v.a = u.b; v.b = v.a + norm(V3(1, -0.7, 0.3)) * 22; u.no = V3(500, 60, 7); v.no = u.no + (v.a - u.a);
		double worst = 0, other = 0; P.nz.pix_ang = 1e-5; P.nz.s_carve = 0;
		for (int i = -20; i <= 20; i++) { const V3 at = u.b + V3(0, 0.8 * i, 0.5 * i), d(0, 0, 1); double r; auto q_of = [&](const Tube& t) { const V3 ax = norm(t.b - t.a), w = at - t.a, p = w - ax * dot(w, ax); return dot(p, p) / 400; };
			P.nz.pix_ang = 0.0;
			const Noise n0 = P.nz; const double a = tube_billow(at - u.a, q_of(u), u, n0, &r, 300, d, 300.001), b = tube_billow(at - v.a, q_of(v), v, n0, &r, 300, d, 300.001); (void)a; (void)b;
			Tube far = v; far.no = far.no + V3(400, 0, 0); worst += std::fabs(a - b); other += std::fabs(a - tube_billow(at - far.a, q_of(far), far, n0, &r, 300, d, 300.001)); }
		std::printf("soot across a bend: %.2f apart (unrelated smoke %.2f)\n", worst / 41, other / 41);
		CHECK(worst < 0.5 * other, "a seam in the smoke at every bend");
	}
	if (fails) std::printf("%d plume check(s) FAILED\n", fails); else std::printf("plume OK\n");
	return fails ? 1 : 0;
}
