// Native tests of addon/src/impacts_sim.hpp (the C++ port of bench/debris.py that feeds the GPU shader).
// Build + run: addon/build.sh test
#include "../src/impacts_bin.hpp"
#include "../src/mfx_math.hpp"

#include <cstdio>
#include <cstring>
#include <thread>
#include <fstream>
#include <map>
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

static V3 v3(const Json& a) { return V3(a[0].d(), a[1].d(), a[2].d()); }

static double axial_spread(const Shot& S, double age, const Json& cfg)
{
	Prims P = primitives(S, age, cfg);
	double lo = 1e30, hi = -1e30;
	for (auto& b : P.blobs)
		if (b.rho > 0) { double p = dot(b.c - S.p0, S.axis); lo = std::min(lo, p); hi = std::max(hi, p); }
	return hi - lo;
}

int main(int argc, char** argv)
{
	const char* root = argc > 1 ? argv[1] : "..";
	Json cfg;
	CHECK(JsonParser::parse(slurp((std::string(root) + "/config/impacts.json").c_str()), cfg), "config/impacts.json does not parse");
	CHECK(cfg["missiles"]["R-73"]["type"].str == "continuous_rod", "config read wrong");
	Json bad;
	CHECK(!JsonParser::parse("{\"a\": [1, 2,", bad), "malformed JSON accepted");

	// integrals vs brute force
	Rng r(7);
	double worst_t = 0, worst_b = 0;
	for (int k = 0; k < 60; k++) {
		V3 a = V3(r.uni(-30, 30), r.uni(-30, 30), 120 + r.uni(-30, 30));
		V3 b = a + norm(r.normal3()) * r.uni(20, 60);
		double s = r.uni(0.5, 3.0);
		V3 tgt = a + (b - a) * r.uni(0.3, 0.7) + r.normal3() * (s * 0.7);
		V3 d = norm(tgt);
		double zmax = k % 3 ? 1e6 : len(tgt) + r.uni(-2 * s, 2 * s);
		double I = tube_integral(V3(), d, a, b, s, zmax);
		double ref = 0, dt = std::min(400.0, zmax) / 20000;
		for (int i = 0; i < 20000; i++) {
			V3 p = d * ((i + 0.5) * dt);
			V3 ab = b - a;
			double h = std::clamp(dot(p - a, ab) / dot(ab, ab), 0.0, 1.0);
			V3 q = p - (a + ab * h);
			ref += std::exp(-dot(q, q) / (s * s)) * dt;
		}
		if (ref > 0.05 * s) worst_t = std::max(worst_t, std::fabs(I - ref) / ref);
	}
	CHECK(worst_t < 0.08, "tube integral off by %.1f%%", worst_t * 100);
	for (int k = 0; k < 40; k++) {
		V3 c(r.uni(-20, 20), r.uni(-20, 20), 150 + r.uni(-20, 20));
		V3 e1 = norm(r.normal3()), e2 = norm(cross(e1, norm(r.normal3()))), e3 = cross(e1, e2);
		V3 axes[3] = {e1, e2, e3};
		V3 sig(r.uni(1, 12), r.uni(1, 12), r.uni(1, 12));
		double M[3][3];
		make_M(axes, sig, M);
		V3 tgt = c + r.normal3() * 4.0;
		V3 d = norm(tgt);
		double zmax = k % 2 ? 1e6 : len(tgt);
		double I = blob_integral(V3(), d, c, M, zmax);
		double ref = 0, dt = std::min(400.0, zmax) / 40000;
		for (int i = 0; i < 40000; i++) {
			V3 x = d * ((i + 0.5) * dt) - c;
			V3 Mx(M[0][0] * x.x + M[0][1] * x.y + M[0][2] * x.z, M[1][0] * x.x + M[1][1] * x.y + M[1][2] * x.z, M[2][0] * x.x + M[2][1] * x.y + M[2][2] * x.z);
			ref += std::exp(-dot(Mx, x)) * dt;
		}
		if (ref > 1e-3) worst_b = std::max(worst_b, std::fabs(I - ref) / ref);
	}
	CHECK(worst_b < 0.01, "blob integral off by %.2f%%", worst_b * 100);

	// physics
	ShotIn in;
	in.pos = V3(0, 5000, 0); in.vel = V3(480, -110, 360); in.kg = 7.4; in.weapon = "P_73"; in.seed = 42;
	Shot R73 = simulate(in, cfg);
	CHECK(R73.type == "continuous_rod" && R73.ring_n > 10 && R73.disc.on && !R73.ball.on, "R-73 must be rod: type %s ring %d", R73.type.c_str(), R73.ring_n);
	V3 cen;
	int nr = 0;
	for (auto& p : R73.pieces) if (p.kind == Piece::Rod) { cen += p.p[3]; nr++; }
	cen = cen / nr;
	double maxax = 0, maxr = 0;
	for (auto& p : R73.pieces) if (p.kind == Piece::Rod) { V3 o = p.p[3] - cen; maxax = std::max(maxax, std::fabs(dot(o, R73.axis))); maxr = std::max(maxr, len(o)); }
	CHECK(maxax < 0.1 * maxr, "rod ring not perpendicular to the axis (%.2f vs %.2f)", maxax, maxr);
	// 'less sooty' (lead 2026-11-24): the smoke still stretches along the path, but tens of metres, not hundreds
	double e = axial_spread(R73, 0.01, cfg), l = axial_spread(R73, 2.0, cfg);
	CHECK(e < 15 && l > 30 && l < 160, "rod smoke must stretch tens of metres: %.1f m at 0.01 s, %.1f m at 2 s", e, l);
	Json classic;
	CHECK(JsonParser::parse(slurp((std::string(root) + "/config/impacts_classic.json").c_str()), classic), "impacts_classic.json does not parse");
	{
		Shot C = simulate(in, classic);
		double lc = axial_spread(C, 2.0, classic);
		CHECK(lc > 100, "classic look keeps the long stretch (%.1f m at 2 s)", lc);
		CHECK(lc > 1.5 * l, "the new look must stretch clearly less than classic (%.1f vs %.1f)", l, lc);
	}

	Shot R73b = simulate(in, cfg);
	CHECK(R73b.pieces.size() == R73.pieces.size() && R73b.pieces[5].p.back().x == R73.pieces[5].p.back().x, "same seed must repeat");
	ShotIn in2 = in; in2.seed = 43;
	CHECK(simulate(in2, cfg).pieces[0].p.back().x != R73.pieces[0].p.back().x, "different seed must differ");
	ShotIn i54 = in; i54.weapon = "AIM_54A_Mk47"; i54.kg = 60.8;
	Shot A54 = simulate(i54, cfg);
	{   // a burst small on the screen: fewer, bigger puffs, the same smoke; between two levels nothing pops (view_lod)
		auto smoke_of = [](const Prims& P) { double m = 0; for (auto& b : P.blobs) m += b.rho * 5.568327996831708 / std::sqrt(std::max(
			b.M[0][0] * (b.M[1][1] * b.M[2][2] - b.M[1][2] * b.M[2][1]) - b.M[0][1] * (b.M[1][0] * b.M[2][2] - b.M[1][2] * b.M[2][0]) + b.M[0][2] * (b.M[1][0] * b.M[2][1] - b.M[1][1] * b.M[2][0]), 1e-30)); return m; };
		Shot F = A54;
		const double age = 3.0;
		F.view_lod = 1.0; const Prims full = primitives(F, age, cfg);
		F.view_lod = 0.05; const Prims far = primitives(F, age, cfg);
		F.view_lod = 0.30; const Prims a = primitives(F, age, cfg);
		F.view_lod = 0.31; const Prims b = primitives(F, age, cfg);
		const double sf = smoke_of(full), sr = smoke_of(far);
		std::printf("view lod: puffs %zu at full detail, %zu at 0.05; smoke %.3g vs %.3g; 0.30 -> 0.31: %.3g -> %.3g\n", full.blobs.size(), far.blobs.size(), sf, sr, smoke_of(a), smoke_of(b));
		CHECK(far.blobs.size() * 3 < full.blobs.size(), "a far burst keeps %zu of %zu puffs", far.blobs.size(), full.blobs.size());
		CHECK(std::abs(sr / sf - 1.0) < 0.25, "a far burst's smoke %.3g vs %.3g at full detail", sr, sf);
		CHECK(std::abs(smoke_of(b) / smoke_of(a) - 1.0) < 0.05, "a small step in detail jumps the smoke %.3g -> %.3g", smoke_of(a), smoke_of(b));
	}
	CHECK(A54.type == "continuous_rod" && A54.disc.R > 1.5 * R73.disc.R, "AIM-54: rod, larger disc (%.1f vs %.1f)", A54.disc.R, R73.disc.R);
	ShotIn i120 = in; i120.weapon = "AIM_120C"; i120.kg = 22; i120.vel = V3(700, -100, 500);
	Shot A120 = simulate(i120, cfg);
	CHECK(A120.ball.on && !A120.disc.on, "AIM-120 must use the blast ball");
	e = axial_spread(A120, 0.01, cfg); l = axial_spread(A120, 2.0, cfg);
	CHECK(e < 15 && l > 30 && l < 160, "blast ball must stretch tens of metres: %.1f / %.1f", e, l);
	// glow variation (lead 2026-11-24): sparks and rods differ in size, brightness and colour; wobble bends their paths
	{
		double wmin = 1e9, wmax = 0, gmin = 1e9, gmax = 0, hmin = 1, hmax = 0, bend = 0;
		for (auto& p : A54.pieces) {
			if (p.kind == Piece::Chunk || p.p.size() < 9) continue;
			wmin = std::min(wmin, p.width); wmax = std::max(wmax, p.width);
			gmin = std::min(gmin, p.glow_k); gmax = std::max(gmax, p.glow_k);
			hmin = std::min(hmin, p.hue); hmax = std::max(hmax, p.hue);
			// deviation of the midpoint from the straight start-end line (gravity alone bends < 1 m in these life spans)
			V3 a = p.p.front(), b = p.p.back(), m = p.p[p.p.size() / 2];
			V3 ab = b - a;
			double h = std::clamp(dot(m - a, ab) / std::max(dot(ab, ab), 1e-9), 0.0, 1.0);
			bend = std::max(bend, len(m - (a + ab * h)));
		}
		CHECK(wmax > 1.8 * wmin && gmax > 1.8 * gmin && hmax - hmin > 0.6, "glows hardly vary: width %.2f..%.2f bright %.2f..%.2f hue %.2f..%.2f",
		      wmin, wmax, gmin, gmax, hmin, hmax);
		CHECK(bend > 1.0, "wobble does not bend the glowing paths (max bend %.2f m)", bend);
	}
	// burning pieces flicker and shed embers (not steady flares)
	{
		double imin = 1e9, imax = 0;
		size_t glowing_max = 0;
		for (int k = 0; k < 40; k++) {
			double age = 0.2 + k * 0.02;
			Prims P = primitives(A54, age, cfg, 0);
			size_t glowing = 0;
			double brightest = 0;
			for (auto& t : P.tubes) {
				double e = t.em.x + t.em.y + t.em.z;
				if (e > 0 && t.rho == 0) { glowing++; brightest = std::max(brightest, e * t.s); }
			}
			glowing_max = std::max(glowing_max, glowing);
			imin = std::min(imin, brightest); imax = std::max(imax, brightest);
		}
		CHECK(imax > 1.4 * imin, "burning heads do not flicker (%.3f..%.3f)", imin, imax);
		CHECK(glowing_max > A54.pieces.size() / 4, "no embers shed (%u glowing tubes at most)", unsigned(glowing_max));
	}
	// trails start soft and keep up with their pieces (lead 2026-11-24 slow motion: a flat-ended trail used to pop in
	// a whole segment behind the fragments): at every early moment each burning piece's trail ends at the piece, and
	// the smoke at the burst point is nearly clear
	double rho_full = 0;   // the trails' full density, once past the fade-in
	for (auto& t : primitives(A120, 0.5, cfg, 0).tubes) rho_full = std::max(rho_full, t.rho);
	for (double age : {0.03, 0.08}) {
		Prims P = primitives(A120, age, cfg, 0);
		int attached = 0, burning = 0;
		double rho_origin = 0, rho_max = 0;
		for (auto& t : P.tubes) if (t.rho > 0) {
			rho_max = std::max(rho_max, t.rho);
			if (len(t.a - A120.p0) < 1.0) rho_origin = std::max(rho_origin, t.rho);
		}
		for (auto& pc : A120.pieces) {
			if (pc.kind != Piece::Chunk || age > pc.burn) continue;
			burning++;
			for (auto& t : P.tubes) if (t.rho > 0 && len(t.b - pc.at(age)) < 1e-6) { attached++; break; }
		}
		CHECK(burning > 3 && attached == burning, "at %.2f s only %d of %d burning pieces have a trail reaching them", age, attached, burning);
		CHECK(rho_max > 0 && rho_origin < 0.1 * rho_full, "trail starts hard at the burst point (%.3f vs full %.3f at %.2f s)", rho_origin, rho_full, age);
	}
	// physics never blows up (lead 2026-11-24: a fast SA-10's light piece flew to 1e25 m, every pixel turned NaN and
	// DCS's screen went black): every path point and every primitive stays finite and near the burst, for every
	// warhead, speed and seed
	{
		const char* W[] = {"SA5B55", "SA9M38", "AIM_54A_Mk47", "AIM_120C", "P_73", "AIM_9X", "UNKNOWN_SAM"};
		const double K[] = {133, 70, 60.8, 22, 7.4, 9.4, 300};
		int bad_path = 0, bad_prim = 0, shots = 0;
		double far = 0;
		for (int w = 0; w < 7; w++)
			for (double sp : {150.0, 700.0, 1261.0, 1400.0})
				for (uint64_t sd = 1; sd <= 6; sd++) {
					ShotIn fz = in; fz.weapon = W[w]; fz.kg = K[w]; fz.seed = sd * 7919 + w;
					fz.vel = norm(V3(-0.2, -0.3, -0.93)) * sp;
					Shot X = simulate(fz, cfg);
					shots++;
					for (auto& p : X.pieces)
						for (auto& q : p.p) {
							double d = len(q - X.p0);
							if (!std::isfinite(d) || d > 20000) { bad_path++; break; }
							far = std::max(far, d);
						}
					for (double age : {0.05, 0.5, 2.0, 6.0}) {
						Prims P = primitives(X, age, cfg, 1);
						for (auto& t : P.tubes) if (!std::isfinite(t.a.x + t.b.x + t.s + t.rho + t.em.x + t.col.x) || len(t.b - X.p0) > 20000) bad_prim++;
						for (auto& b : P.blobs) if (!std::isfinite(b.c.x + b.rho + b.em.x + b.col.x + b.M[0][0]) || len(b.c - X.p0) > 20000) bad_prim++;
					}
				}
		CHECK(bad_path == 0 && bad_prim == 0, "physics blew up: %d bad paths, %d bad primitives over %d shots", bad_path, bad_prim, shots);
		std::printf("stability: %d shots, all finite, farthest piece %.0f m from its burst\n", shots, far);
	}
	// billow erosion (lead 2026-11-24: "the billows shape is the most cartoony"): outlines break up (many rays near a
	// billow's edge lose a lot of smoke, the cores barely change), the cloud keeps most of its body, and it is the same
	// every time for a given shot and moment (fixed to the billows, not random per frame)
	{
		ShotIn bi = in; bi.weapon = "SA5B55"; bi.kg = 133; bi.seed = 9;
		Shot X = simulate(bi, cfg);
		Prims P = primitives(X, 1.5, cfg, 0), Q = P;
		Q.nz.on = 0;
		CHECK(P.nz.on > 0.5, "billow noise is not configured");
		V3 c = X.p0 + carry(X.V, 1.5, 0.08) + V3(0, 0.8 * X.lift(1.5), 0);
		V3 side = norm(cross(X.axis, V3(0, 1, 0))), up = norm(cross(side, X.axis));
		V3 cam = c - side * 400.0;
		Rng rr(3);
		Prims P2 = primitives(X, 1.5, cfg, 0);
		for (int k = 0; k < 20; k++) {   // fixed to the billows: the same shot at the same moment shades identically
			V3 d = norm(c + X.axis * rr.uni(-60, 60) + up * rr.uni(-45, 45) - cam);
			CHECK(shade(cam, d, 1e7, P2).trans == shade(cam, d, 1e7, P).trans, "erosion not repeatable");
		}
		int edge_rays = 0, edge_cut = 0, core_rays = 0;
		double a_on = 0, a_off = 0;
		int core_kept = 0;
		for (int k = 0; k < 3000; k++) {
			V3 aim = c + X.axis * rr.uni(-60, 60) + up * rr.uni(-45, 45);
			V3 d = norm(aim - cam);
			double a1 = 1 - shade(cam, d, 1e7, P).trans, a0 = 1 - shade(cam, d, 1e7, Q).trans;
			a_on += a1; a_off += a0;
			if (a0 > 0.15 && a0 < 0.7) { edge_rays++; edge_cut += a1 < 0.6 * a0; }
			if (a0 > 0.97) { core_rays++; core_kept += a1 > 0.8; }
		}
		// the project lead 2026-12-04 asked for less blotchy smoke: erosion was cut back (noise amp/edge), so far fewer
		// edges are broken up than before (was > 1 in 10) - but some still must be, or the edges are smooth cartoon shapes
		CHECK(edge_rays > 50 && edge_cut > edge_rays / 40, "edges not broken up: %d of %d edge rays lost > 40%% of their smoke", edge_cut, edge_rays);
		CHECK(core_rays > 50 && core_kept > core_rays * 3 / 4, "erosion eats the cores: %d of %d stay dense", core_kept, core_rays);
		CHECK(a_on > 0.55 * a_off && a_on < a_off, "cloud body changed too much (coverage %.0f vs %.0f)", a_on, a_off);
		std::printf("billow erosion: %d/%d edge rays broken up, %d/%d cores kept, coverage %.0f%% of smooth\n",
		            edge_cut, edge_rays, core_kept, core_rays, 100 * a_on / a_off);
	}
	// the explosion cloud dwells (lead 2026-11-24: "the main explosion smoke ball can remain a while longer"): an SA-10
	// cloud is still there at 40 s, bigger but not ballooned, carried by the wind, and drawn with far fewer billows
	{
		ShotIn lw = in; lw.weapon = "SA5B55"; lw.kg = 133; lw.seed = 4; lw.wind = V3(6, 0, -8);   // 10 m/s
		Shot X = simulate(lw, cfg);
		CHECK(X.ball.life >= 30, "SA-10 cloud lives only %.0f s", X.ball.life);
		auto centre_size = [&](double age, V3& c, double& rad, size_t& n) {
			Prims P = primitives(X, age, cfg, 0);
			c = V3(); double m = 0; n = 0;
			for (auto& b : P.blobs) if (b.rho > 0) { double w = b.rho; c += b.c * w; m += w; n++; }
			c = c * (1.0 / std::max(m, 1e-12));
			rad = 0; for (auto& b : P.blobs) if (b.rho > 0) rad = std::max(rad, len(b.c - c));
		};
		V3 c1, c40; double r1, r40; size_t n1, n40;
		centre_size(1.0, c1, r1, n1); centre_size(40.0, c40, r40, n40);
		V3 moved = c40 - c1;
		CHECK(n40 > 0 && r40 > 1.3 * r1 && r40 < 6.0 * r1, "cloud at 40 s: radius %.0f m vs %.0f m at 1 s", r40, r1);
		CHECK(std::fabs(moved.x - 6 * 39) < 30 && std::fabs(moved.z + 8 * 39) < 30, "cloud did not drift with the wind (%.0f, %.0f)", moved.x, moved.z);
		CHECK(n40 < n1 / 2, "an old cloud must be drawn with fewer billows (%u vs %u)", unsigned(n40), unsigned(n1));
		// still visible: a ray through its middle at 40 s
		V3 side = norm(cross(X.axis, V3(0, 1, 0)));
		double t40 = shade(c40 - side * 3000.0, side, 1e7, primitives(X, 40.0, cfg, 0)).trans;
		CHECK(t40 < 0.9, "cloud invisible at 40 s (transmittance %.2f)", t40);
		std::printf("dwell: life %.0f s; at 40 s radius %.0f m (1 s: %.0f), %u billows (1 s: %u), drifted %.0f m, transmittance %.2f\n",
		            X.ball.life, r40, r1, unsigned(n40), unsigned(n1), len(moved), t40);
	}
	// no stepping (lead 2026-11-25: the billows "step through various shapes"): over the cloud's whole life, one frame
	// (1/60 s) later the billows have changed only a little everywhere - shapes evolve, they never jump
	{
		ShotIn st = in; st.weapon = "SA5B55"; st.kg = 133; st.seed = 6; st.wind = V3(4, 0, 3);
		Shot X = simulate(st, cfg);
		V3 side = norm(cross(X.axis, V3(0, 1, 0))), up = norm(cross(side, X.axis));
		// a shape swap changes MANY pixels at once; a drifting crisp edge changes a few, a little
		double worst = 0, worst_age = 0, worst_frac = 0, frac_age = 0;
		for (double age = 2.0; age < 40.0; age += 0.37) {
			V3 c = X.p0 + carry(X.V, age, 0.08) + V3(0, 0.8 * X.lift(age), 0) + X.drift(age);
			V3 cam = c - side * 900.0;
			// the cloud's billows only: a fast trail's tip legitimately sweeps a crisp edge across a pixel in one frame
			Prims A = primitives(X, age, cfg, 0), B = primitives(X, age + 1.0 / 60.0, cfg, 0);
			A.tubes.clear(); B.tubes.clear();
			int changed = 0, smoky = 0;
			for (int y = 0; y < 24; y++)
				for (int x = 0; x < 32; x++) {
					V3 d = norm(c + X.axis * ((x - 15.5) * 7.0) + up * ((y - 11.5) * 7.0) - cam);
					double ta = shade(cam, d, 1e7, A).trans, dt = std::fabs(ta - shade(cam, d, 1e7, B).trans);
					smoky += ta < 0.98;
					changed += dt > 0.05;
					if (dt > worst) { worst = dt; worst_age = age; }
				}
			double frac = smoky ? double(changed) / smoky : 0.0;
			if (frac > worst_frac) { worst_frac = frac; frac_age = age; }
		}
		CHECK(worst < 0.3 && worst_frac < 0.03, "billows jump: %.0f%% of the cloud's pixels changed in one frame at %.1f s (worst pixel %.2f at %.1f s)",
		      100 * worst_frac, frac_age, worst, worst_age);
		std::printf("no stepping: at most %.1f%% of cloud pixels change noticeably per frame, worst pixel %.2f\n", 100 * worst_frac, worst);
	}
	// relief (lead 2026-11-27: billows "very undetailed"): light and shade across the bulges - the cloud's brightness
	// varies clearly more from pixel to pixel with relief than without, and it is not darker overall
	{
		ShotIn rl = in; rl.weapon = "SA5B55"; rl.kg = 133; rl.seed = 9;
		Shot X = simulate(rl, cfg);
		Prims P = primitives(X, 1.5, cfg, 1), Q = P;
		Q.nz.relief = 0;
		CHECK(P.nz.relief > 0, "relief not configured");
		V3 c = X.p0 + carry(X.V, 1.5, 0.08) + V3(0, 0.8 * X.lift(1.5), 0);
		V3 side = norm(cross(X.axis, V3(0, 1, 0))), up = norm(cross(side, X.axis));
		V3 cam = c - side * 400.0;
		// detail = fine-scale contrast: mean brightness difference between neighbouring pixels 0.4 m apart, in the body
		auto stats = [&](const Prims& R, double& mean, double& sd) {
			const int W = 90, H = 60;
			std::vector<double> lum(W * H, -1);
			for (int y = 0; y < H; y++)
				for (int x = 0; x < W; x++) {
					V3 d = norm(c + X.axis * ((x - W / 2) * 0.4) + up * ((y - H / 2) * 0.4) - cam);
					Shaded sh = shade(cam, d, 1e7, R);
					if (sh.trans < 0.2) lum[y * W + x] = sh.col.x + sh.col.y + sh.col.z;
				}
			double s1 = 0, sm = 0; int n = 0;
			for (int y = 0; y < H; y++)
				for (int x = 0; x + 1 < W; x++) {
					double a0 = lum[y * W + x], a1 = lum[y * W + x + 1];
					if (a0 < 0 || a1 < 0) continue;
					s1 += std::fabs(a1 - a0); sm += a0; n++;
				}
			sd = n ? s1 / n : 0; mean = n ? sm / n : 0;
			return n;
		};
		double m1, d1, m0, d0;
		int n1 = stats(P, m1, d1), n0 = stats(Q, m0, d0);
		CHECK(n1 > 200 && n0 > 200 && d1 > 1.25 * d0 && m1 > 0.9 * m0, "relief adds no detail: fine contrast %.4f vs %.4f, mean %.3f vs %.3f", d1, d0, m1, m0);
		std::printf("relief: fine contrast %.4f vs %.4f without, mean brightness %.3f vs %.3f\n", d1, d0, m1, m0);
	}
	// a big warhead is not a scaled-up small one (lead 2026-11-24, SA-10): more burning pieces, each only a little
	// bigger; more, finer billows; and smoke no thicker to look through than a reference-size burst
	{
		ShotIn ref = in; ref.weapon = "SA5B55"; ref.kg = 20; ref.seed = 5;      // reference size (scale 1)
		ShotIn bigs = ref; bigs.kg = 133;                                         // SA-10 (scale 1.88)
		double n_ref = 0, n_big = 0, hw_ref = 0, hw_big = 0;
		for (uint64_t sd = 1; sd <= 6; sd++) {
			ref.seed = bigs.seed = sd;
			Shot R = simulate(ref, cfg), B = simulate(bigs, cfg);
			for (auto& p : R.pieces) if (p.kind == Piece::Chunk) { n_ref++; hw_ref += p.head_w / std::pow(p.size, 0.8); }
			for (auto& p : B.pieces) if (p.kind == Piece::Chunk) { n_big++; hw_big += p.head_w / std::pow(p.size, 0.8); }
		}
		Shot B = simulate(bigs, cfg), R = simulate(ref, cfg);
		double sc = B.scale;
		CHECK(n_big > 2.0 * n_ref, "a big warhead must throw many more pieces (%.0f vs %.0f)", n_big, n_ref);
		CHECK(hw_big / n_big < 1.4 * hw_ref / n_ref, "pieces of a big warhead must not grow with it (head %.2f vs %.2f, scale %.2f)",
		      hw_big / n_big, hw_ref / n_ref, sc);
		size_t bb = primitives(B, 1.0, cfg, 0).blobs.size(), br = primitives(R, 1.0, cfg, 0).blobs.size();
		CHECK(bb > 2.5 * br, "a big ball needs more billows (%u vs %u)", unsigned(bb), unsigned(br));
		// optical depth straight through the ball's middle, at 1.5 s
		auto tau_mid = [&](const Shot& X) {
			Prims P = primitives(X, 1.5, cfg, 0);
			V3 c = X.p0 + carry(X.V, 1.5, 0.08) + V3(0, 0.8 * X.lift(1.5), 0);
			V3 side = norm(cross(X.axis, V3(0, 1, 0)));
			V3 o = c - side * 2000.0;
			double t = 0;
			for (auto& b : P.blobs) t += b.rho * blob_integral(o, side, b.c, b.M, 1e7);
			return t;
		};
		double tb = tau_mid(B), tr = tau_mid(R);
		CHECK(tb < 1.5 * tr, "a big ball must not be much blacker to look through (tau %.2f vs %.2f)", tb, tr);
		std::printf("big warhead: %.1fx pieces, head %.2fx, %.1fx billows, tau %.2f vs %.2f\n", n_big / n_ref,
		            (hw_big / n_big) / (hw_ref / n_ref), double(bb) / br, tb, tr);
	}
	// no blown-out smoke in full sun (lead 2026-11-27: "completely blown out in sun light ... a weird rainbow around their
	// edges"): every lit smoke colour stays below the display's white, and limiting it never shifts its hue
	{
		double worst = 0, hue_err = 0;
		ShotIn sn = in; sn.weapon = "SA2V755"; sn.kg = 195;
		Shot X = simulate(sn, cfg);
		for (double age : {0.8, 3.0, 10.0}) {
			Prims P = primitives(X, age, cfg, 1);
			for (auto& b : P.blobs) if (b.rho > 0) worst = std::max({worst, b.col.x, b.col.y, b.col.z});
			for (auto& t : P.tubes) if (t.rho > 0) worst = std::max({worst, t.col.x, t.col.y, t.col.z});
		}
		for (V3 c : {V3(1.3, 1.1, 0.9), V3(2.0, 0.5, 0.2), V3(0.9, 0.95, 1.4)}) {
			V3 k = soft_clip(c);
			hue_err = std::max({hue_err, std::fabs(k.y / k.x - c.y / c.x), std::fabs(k.z / k.x - c.z / c.x)});
			worst = std::max({worst, k.x, k.y, k.z});
		}
		CHECK(worst <= 0.95 + 1e-9 && hue_err < 1e-12, "smoke colour %.3f above the limit or hue shifted (%.2e)", worst, hue_err);
		std::printf("sunlit smoke: brightest channel %.3f (limit 0.95), hue kept\n", worst);
	}
	// smoke greys with age: an old rod-disc puff is lighter than a fresh one
	{
		Prims young = primitives(R73, 0.2, cfg), old = primitives(R73, 3.0, cfg);
		auto alb = [](const Prims& P) { for (auto& b : P.blobs) if (b.rho > 0) return b.alb.x + b.alb.y + b.alb.z; return 0.0; };
		CHECK(alb(old) > 1.2 * alb(young), "smoke does not grey with age (%.3f -> %.3f)", alb(young), alb(old));
	}
	// debris weights vary: in a typical SA-10 shot the burning pieces leave at clearly different speeds
	int varied = 0;
	for (uint64_t sd = 1; sd <= 5; sd++) {
		ShotIn isa = in; isa.weapon = "SA5B55"; isa.kg = 133; isa.seed = sd;
		Shot SA10 = simulate(isa, cfg);
		double vmin = 1e9, vmax = 0;
		for (auto& p : SA10.pieces)
			if (p.kind == Piece::Chunk && p.p.size() > 5) { double v = len(p.p[5] - p.p[0]) / p.t[5]; vmin = std::min(vmin, v); vmax = std::max(vmax, v); }
		varied += vmax > 1.6 * vmin;
	}
	CHECK(varied >= 3, "burning pieces leave at similar speeds in %d of 5 SA-10 shots", 5 - varied);
	// streamers differ (lead 2026-11-24): most are small, a few large; small ones are thinner, dimmer, burn shorter,
	// slow down and drop sooner, and wander more (light pieces, less inertia, pushed about by turbulence)
	{
		int n = 0, small = 0, large = 0;
		double hw_min = 1e9, hw_max = 0, g_min = 1e9, g_max = 0, b_min = 1e9, b_max = 0;
		double curl_s = 0, curl_l = 0, keep_s = 0, keep_l = 0, drop_s = 0, drop_l = 0;
		int ns = 0, nl = 0;
		for (uint64_t sd = 1; sd <= 8; sd++) {
			ShotIn is = in; is.seed = sd;
			if (sd & 1) { is.weapon = "SA5B55"; is.kg = 133; } else { is.weapon = "AIM_120C"; is.kg = 22; is.vel = V3(700, -100, 500); }
			Shot X = simulate(is, cfg);
			for (auto& p : X.pieces) {
				if (p.kind != Piece::Chunk) continue;
				n++;
				small += p.size < 0.5; large += p.size > 0.7;
				hw_min = std::min(hw_min, p.head_w / X.scale); hw_max = std::max(hw_max, p.head_w / X.scale);
				double g = p.glow * p.glow_k; g_min = std::min(g_min, g); g_max = std::max(g_max, g);
				b_min = std::min(b_min, p.burn); b_max = std::max(b_max, p.burn);
				if (p.t.size() < 40 || (p.size > 0.4 && p.size < 0.7)) continue;
				// over the first 0.6 s: how much the path curls off its chord, speed kept, height lost vs ballistic start
				size_t k = 36;
				V3 a = p.p[0], c = p.p[k], m = p.p[k / 2];
				V3 ab = c - a;
				double h = std::clamp(dot(m - a, ab) / std::max(dot(ab, ab), 1e-9), 0.0, 1.0);
				double curl = len(m - (a + ab * h)) / std::max(len(ab), 1e-6);
				double v0 = len(p.p[2] - p.p[0]) / p.t[2], v1 = len(p.p[k] - p.p[k - 2]) / (p.t[k] - p.t[k - 2]);
				// heading down at the same moment (1.5 s): gained dive angle (sin), i.e. gravity taking over from momentum
				if (p.t.size() < 95) continue;
				V3 u0 = norm(p.p[2] - p.p[0]), u1 = norm(p.p[90] - p.p[88]);
				double drop = u0.y - u1.y;
				if (p.size <= 0.4) { curl_s += curl; keep_s += v1 / v0; drop_s += drop; ns++; }
				else { curl_l += curl; keep_l += v1 / v0; drop_l += drop; nl++; }
			}
		}
		CHECK(small > n / 2 && large >= 3 && large < n / 4, "size mix wrong: %d small, %d large of %d", small, large, n);
		CHECK(hw_max > 3 * hw_min && g_max > 3 * g_min && b_max > 3 * b_min,
		      "streamers too alike: head %.2f..%.2f glow %.2f..%.2f burn %.1f..%.1f", hw_min, hw_max, g_min, g_max, b_min, b_max);
		CHECK(ns > 5 && nl > 2, "too few small (%d) or large (%d) pieces to compare", ns, nl);
		curl_s /= ns; curl_l /= nl; keep_s /= ns; keep_l /= nl; drop_s /= ns; drop_l /= nl;
		CHECK(curl_s > 2 * curl_l, "small pieces do not wander more (curl %.4f vs %.4f)", curl_s, curl_l);
		CHECK(keep_s < keep_l, "small pieces do not slow faster (speed kept %.2f vs %.2f)", keep_s, keep_l);
		CHECK(drop_s > drop_l + 0.2, "small pieces do not turn earthward sooner (dive gained %.2f vs %.2f)", drop_s, drop_l);
		// tumbling (lead 2026-11-24 "nothing tumbles"): every sized piece spins; small ones faster; spin slows with speed
		{
			ShotIn is = in; is.weapon = "SA5B55"; is.kg = 133; is.seed = 3;
			Shot X = simulate(is, cfg);
			double rate_s = 0, rate_l = 0; int cs = 0, cl = 0, spun = 0, slowed = 0, chunks = 0;
			for (auto& p : X.pieces) {
				if (p.kind != Piece::Chunk) continue;
				chunks++;
				if (p.ph.size() != p.t.size() || p.t.size() < 70) continue;
				spun++;
				double early = (p.ph[6] - p.ph[0]) / p.t[6], late = (p.ph[66] - p.ph[60]) / (p.t[66] - p.t[60]);
				slowed += late < early;
				if (p.size < 0.4) { rate_s += early; cs++; } else if (p.size > 0.6) { rate_l += early; cl++; }
			}
			CHECK(spun >= chunks / 2 && slowed == spun, "tumble: %d of %d long-lived pieces spin, %d slow down", spun, chunks, slowed);
			CHECK(cs && cl && rate_s / cs > 1.3 * rate_l / cl, "small pieces must tumble faster (%.1f vs %.1f rad/s)", cs ? rate_s / cs : 0, cl ? rate_l / cl : 0);
		}
		std::printf("streamers: %d pieces, %d small, %d large; curl %.4f vs %.4f, speed kept %.2f vs %.2f, dive gained %.2f vs %.2f\n",
		            n, small, large, curl_s, curl_l, keep_s, keep_l, drop_s, drop_l);
	}
	Prims P = primitives(R73, 0.3, cfg);
	double lmin = 1e9, lmax = 0;
	for (auto& b : P.blobs) if (b.rho > 0) { double lu = b.col.x + b.col.y + b.col.z; lmin = std::min(lmin, lu); lmax = std::max(lmax, lu); }
	// (1.3x, was 1.5x: the project lead 2026-12-02 wanted less range between lit and shaded smoke - "too white in some
	// areas and too gray in others")
	CHECK(lmax > 1.3 * lmin, "no self-shadowing (%.3f..%.3f)", lmin, lmax);
	CHECK(primitives(R73, R73.life_max + 1, cfg).blobs.empty(), "nothing must be drawn after life_max");
	{   // the pixel floor widens only the directions thinner than it (the project lead 2026-12-19: a burning wreck 64 km off
		// drawn as "a massive dancing red and orange shape": a thin flame's length was scaled with its width)
		const V3 u = norm(V3(1, 0.4, 0.2)), e1 = norm(cross(u, V3(0, 1, 0))), e2 = cross(u, e1);
		const V3 ax[3] = {e1, e2, u};
		const double px = 0.00098, d = 64418.0, floor_m = 0.8 * px * d;
		auto sig = [](const Blob& b, const V3& v) { double q = 0; const double w[3] = {v.x, v.y, v.z}; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) q += w[i] * b.M[i][j] * w[j]; return 1.0 / std::sqrt(q); };
		auto run = [&](const V3& s, double dist) { Prims P; Blob b{}; b.c = V3(0, 0, dist); make_M(ax, s, b.M); b.rho = 1; b.em = V3(1, 1, 1); P.blobs.push_back(b); footprint(P, V3(0, 0, 0), px, 0.8); return P.blobs[0]; };
		const Blob far = run(V3(0.5, 0.5, 6), d), mid = run(V3(0.5, 0.5, 6), 2000.0), ball = run(V3(2, 2, 2), d), near_b = run(V3(0.5, 0.5, 6), 200.0);
		std::printf("pixel floor: a 0.5 x 6 m flame at 64 km %.1f x %.1f m (floor %.1f), at 2 km %.2f x %.2f m\n", sig(far, e1), sig(far, u), floor_m, sig(mid, e1), sig(mid, u));
		CHECK(std::fabs(sig(far, u) - floor_m) < 0.01 && std::fabs(sig(far, e1) - floor_m) < 0.01, "a far flame is a dot of the floor's size");
		CHECK(std::fabs(sig(mid, u) - 6.0) < 1e-6 && std::fabs(sig(mid, e1) - 0.8 * px * 2000.0) < 1e-6, "only its thin directions are widened");
		CHECK(std::fabs(sig(ball, u) - floor_m) < 0.01 && std::fabs(ball.em.x - std::pow(2.0 / floor_m, 2)) < 1e-6, "a round puff: its glow through the middle by the square root of its area");
		CHECK(near_b.em.x == 1.0 && std::fabs(sig(near_b, u) - 6.0) < 1e-9, "nothing widened near");
	}
	{   // a burst blots out as much of the world near as far (the project lead 2026-12-20: "explosions and trails at a distance
		// are scaled too large ... giant black blobs"; 700 m2 at 1 km was 40 000 m2 at 80): the integral of its opacity over
		// the picture, in m2, with the pixel floor and the level of detail of its distance
		const double px = 2.0 * std::tan(29.35 * 0.017453292519943295) / 1080;
		auto area_at = [&](const char* w, double kg, double v, double age, double D) {
			ShotIn in; in.weapon = w; in.kg = kg; in.seed = 7; in.pos = V3(0, 6000, 0); in.vel = V3(v, 0, 0);
			Shot S = simulate(in, cfg);
			V3 lo, hi; shot_bounds(S, age, lo, hi);
			const double rad = 0.5 * len(hi - lo);
			S.view_lod = std::clamp(rad / D / px / cfg["view_lod"]["full_px"].d(120), cfg["view_lod"]["min"].d(0.02), 1.0);
			Prims P = primitives(S, age, cfg);
			V3 c; double ww = 0; for (auto& b : P.blobs) { c = c + b.c * b.rho; ww += b.rho; } c = c * (1.0 / ww);
			const V3 cam = c + V3(0, 0, -D);
			footprint(P, cam, px, cfg["min_pixel_footprint"].d(0.8), cfg["tube_filter_px"].d(0));
			const double half = std::min(0.6 * rad, 250.0) + 8 * px * D, step = std::max(half / 40, 0.5 * px * D) / D;
			const int R = int(half / D / step) + 1;
			double A = 0;
			for (int y = -R; y <= R; y++) for (int x = -R; x <= R; x++) {
				const V3 d = norm(V3(x * step, y * step, 1));
				double tau = 0;
				for (auto& b : P.blobs) tau += b.rho * blob_integral(V3(), d, b.c - cam, b.M, 1e7);
				for (auto& t : P.tubes) tau += t.rho * tube_integral(V3(), d, t.a - cam, t.b - cam, t.s, 1e7, nullptr, t.ja, t.jb);
				A += (1 - std::exp(-tau)) * std::pow(step * D, 2);
			}
			return A;
		};
		for (double D : {20000.0, 80000.0}) {
			const double a0 = area_at("AIM_120C", 20, 900, 8, 1500), a1 = area_at("AIM_120C", 20, 900, 8, D), s0 = area_at("SA5B55", 133, 1200, 8, 1500), s1 = area_at("SA5B55", 133, 1200, 8, D);
			std::printf("distance scaling: AIM-120 burst %.0f m2 at 1.5 km, %.0f at %.0f km; SA-10 %.0f, %.0f\n", a0, a1, D / 1000, s0, s1);
			CHECK(a1 < 1.6 * a0 && a1 > 0.6 * a0 && s1 < 2.5 * s0 && s1 > 0.6 * s0, "a burst covers a different area at %.0f km", D / 1000);
		}
	}
	{   // haze: nothing at 100 m, a lot at 20 km along the ground, less from high up; far smoke goes towards the haze
		Haze h; h.on = true; h.measured = true; h.exposure = 1.0;
		h.bR = V3(5.8e-6, 13.5e-6, 28e-6); h.bMe = V3(12.5e-6, 12.5e-6, 12.5e-6); h.HR = 8000; h.HM = 1600;
		h.cam = V3(0, 300, 0); h.I_hdr = V3(1.2, 1.3, 1.5);
		const V3 Tn = h.trans(V3(100, 300, 0)), Tf = h.trans(V3(20000, 300, 0)), Th = h.trans(V3(20000, 3300, 0));
		CHECK(Tn.x > 0.99 && Tn.z > 0.99, "haze at 100 m must be almost nothing (%.3f %.3f)", Tn.x, Tn.z);
		CHECK(Tf.y < 0.8 && Tf.z < Tf.x, "20 km of low haze must hide much of the smoke, blue more than red (%.2f %.2f %.2f)", Tf.x, Tf.y, Tf.z);
		CHECK(Th.y > Tf.y, "a path climbing out of the haze must be clearer (%.2f vs %.2f)", Th.y, Tf.y);
		V3 c(0.3, 0.3, 0.3), e(1, 1, 1), cn = c, en = e, cf = c, ef = e;
		h.apply(V3(100, 300, 0), cn, en); h.apply(V3(20000, 300, 0), cf, ef);
		CHECK(std::fabs(cn.y - c.y) < 0.01, "near smoke must keep its colour (%.3f)", cn.y);
		CHECK(cf.y > c.y + 0.1 && ef.y < e.y, "far smoke must lighten towards the haze and its glow dim (%.2f, %.2f)", cf.y, ef.y);
		std::printf("haze: T at 100 m %.3f, at 20 km low %.2f / %.2f / %.2f, climbing %.2f; grey 0.30 at 20 km -> %.2f\n", Tn.y, Tf.x, Tf.y, Tf.z, Th.y, cf.y);
		{   // far black smoke takes on the haze's colour behind it, never bluer than it (the project lead 2026-12-18: a navy
			// plume) - compared in the game's HDR scene, where the haze is mixed (the tone curve shifts a darker colour's ratios)
			Haze hb = h; hb.I_hdr = V3(0.30, 0.40, 0.50);
			V3 k(0.02, 0.02, 0.02), ke(0, 0, 0);
			hb.apply(V3(40000, 300, 0), k, ke);
			auto hdr = [&](double c) { return aces_inv_1(srgb_dec1(c)) / hb.exposure; };
			const double kr = hdr(k.z) / hdr(k.x), br = hb.I_hdr.z / hb.I_hdr.x;
			std::printf("haze on far black smoke (HDR): blue / red %.2f; the haze behind it %.2f\n", kr, br);
			CHECK(kr <= br + 0.02, "far black smoke bluer than the haze behind it: %.2f vs %.2f", kr, br);
		}
	}

	// binning is conservative: every pixel a shape visibly touches lies in a tile the shape was assigned to, for shapes
	// in front of, beside, straddling, behind and around the camera (near-plane clipping, lead 2026-11-24 cockpit case)
	{
		CamView cv;
		cv.pos = V3(100, 5000, -50); cv.fwd = norm(V3(0.8, -0.1, 0.6)); cv.right = norm(cross(cv.fwd, V3(0, 1, 0)));
		cv.up = cross(cv.right, cv.fwd); cv.tan_v = std::tan(0.5); cv.tan_h = cv.tan_v * 16.0 / 9.0; cv.near_m = 0.02; cv.W = 320; cv.H = 180;
		const int tile = 16;
		Rng rb(21);
		int missed = 0, missed_t = 0, checked = 0, full_wrong = 0, behind_drawn = 0;
		for (int trial = 0; trial < 120; trial++) {
			Prims P;
			int kind = trial % 5;  // 0 ahead, 1 beside/straddling, 2 behind, 3 around the camera, 4 tube passing by
			V3 off = kind == 0 ? cv.fwd * rb.uni(20, 200) + rb.normal3() * 10.0
			       : kind == 1 ? cv.right * rb.uni(-15, 15) + cv.up * rb.uni(-8, 8) + cv.fwd * rb.uni(-6, 6)
			       : kind == 2 ? cv.fwd * -rb.uni(30, 120) + rb.normal3() * 5.0
			       : kind == 3 ? rb.normal3() * 0.5 : cv.right * rb.uni(-6, 6) + cv.fwd * rb.uni(-20, 20);
			if (kind == 4) {
				Tube t{cv.pos + off - cv.fwd * 30.0, cv.pos + off + cv.fwd * 30.0 + cv.up * rb.uni(-5, 5), rb.uni(0.5, 2.0), 0.5, V3(0.3, 0.3, 0.3), V3()};
				P.tubes.push_back(t);
			} else {
				V3 e1 = norm(rb.normal3()), e2 = norm(cross(e1, norm(rb.normal3()))), e3 = cross(e1, e2);
				V3 axes[3] = {e1, e2, e3};
				Blob B;
				B.c = cv.pos + off;
				// 'ahead' and 'behind' shapes stay farther from the camera than their own 3-sigma extent
				const double long_s = (kind == 0 || kind == 2) ? rb.uni(2, 8) : rb.uni(4, 30);
				if (kind == 0) off = cv.fwd * rb.uni(60, 200) + rb.normal3() * 10.0;
				if (kind == 2) off = cv.fwd * -rb.uni(60, 200) + rb.normal3() * 5.0;
				make_M(axes, V3(rb.uni(1, 6), rb.uni(1, 6), long_s), B.M);
				B.rho = rb.uni(0.0, 1.0) < 0.5 ? 0.5 : std::exp(rb.uni(std::log(0.002), std::log(0.5)));   // (faint ones too: tight_blobs)
				B.alb = B.col = V3(0.2, 0.2, 0.2);
				P.blobs.push_back(B);
			}
			Binned Bn, Bt;
			bin(P, cv, tile, Bn);
			bin(P, cv, tile, Bt, 4096, true, {}, true);   // tight_blobs: must still cover every visibly touched pixel
			std::vector<char> hit(size_t(Bn.tiles_x * Bn.tiles_y), 0), hit_t(hit.size(), 0);
			for (int i = 0; i < Bn.tiles_x * Bn.tiles_y; i++) { hit[size_t(i)] = Bn.range[size_t(i) * 2 + 1] > 0; hit_t[size_t(i)] = Bt.range[size_t(i) * 2 + 1] > 0; }
			const double rho_v = P.tubes.empty() ? P.blobs[0].rho : 0.5;
			int vis = 0;
			for (int y = 0; y < cv.H; y += 2)
				for (int x = 0; x < cv.W; x += 2) {
					double nx = (x + 0.5) / cv.W * 2 - 1, ny = 1 - (y + 0.5) / cv.H * 2;
					V3 d = norm(cv.fwd + cv.right * (nx * cv.tan_h) + cv.up * (ny * cv.tan_v));
					double I = P.tubes.empty() ? blob_integral(V3(), d, P.blobs[0].c - cv.pos, P.blobs[0].M, 1e7)
					                           : tube_integral(V3(), d, P.tubes[0].a - cv.pos, P.tubes[0].b - cv.pos, P.tubes[0].s, 1e7);
					if (I * rho_v < 1e-3) continue;   // not visibly touched
					vis++; checked++;
					if (!hit[size_t((y / tile) * Bn.tiles_x + x / tile)]) missed++;
					if (!hit_t[size_t((y / tile) * Bn.tiles_x + x / tile)]) missed_t++;
				}
			if (kind == 2 && Bn.busy_tiles > 0 && vis == 0) behind_drawn++;
			if (kind == 0 && Bn.busy_tiles == size_t(Bn.tiles_x * Bn.tiles_y) && vis < cv.W * cv.H / 8) full_wrong++;
		}
		CHECK(checked > 1000 && missed == 0, "binning dropped %d of %d visibly touched pixels", missed, checked);
		CHECK(missed_t == 0, "tight_blobs binning dropped %d of %d visibly touched pixels", missed_t, checked);
		CHECK(behind_drawn == 0, "%d shapes entirely behind the camera were still binned", behind_drawn);
		CHECK(full_wrong == 0, "%d small shapes ahead were binned as whole-screen", full_wrong);
		std::printf("binning: %d visible pixels checked, %d missed\n", checked, missed);
	}

	// a tube seen along its own axis from inside it (the project lead 2026-12-18: rings round where a trail points): the
	// depth its smoke is sampled at stays on the tube and moves smoothly as the ray turns through the axis
	{
		const V3 a(0.3, 0.2, 5), b(0.3, 0.2, 65);
		double worst = 0, prev = -1, lo = 1e30, hi = -1e30;
		for (double e = -0.08; e <= 0.08; e += 0.0005) {
			double tc = 0;
			tube_integral(V3(), norm(V3(e, 0.3 * e, 1)), a, b, 3.0, 1e7, &tc);
			lo = std::min(lo, tc); hi = std::max(hi, tc);
			if (prev >= 0) worst = std::max(worst, std::fabs(tc - prev));
			prev = tc;
		}
		CHECK(lo > 4 && hi < 66 && worst < 0.5, "along a tube: its smoke's depth leaves the tube or jumps (%.1f .. %.1f m, worst step %.2f m)", lo, hi, worst);
		std::printf("along a tube: smoke depth %.1f .. %.1f m, worst step %.3f m\n", lo, hi, worst);
	}

	// the camera on a segment's extended axis, 100 m before it (the ring dipole where a trail points): rays near the axis
	// get what is really along them - against a brute-force sum along each ray - and nothing changes suddenly
	{
		const V3 a(0.4, 0.1, 100), b(0.4, 0.1, 130);
		const double s = 2.0;
		double worst = 0;
		auto sweep = [&](double step, bool check) {
			double wj = 0, prev = -1;
			for (double e = -0.06; e <= 0.06; e += step) {
				const V3 d = norm(V3(e, 0.7 * e, 1));
				const double I = tube_integral(V3(), d, a, b, s, 1e7);
				if (check) {
					double ref = 0;
					for (double t = 0; t < 200; t += 0.01) {
						const V3 p = d * t - a;
						if (p.z < 0 || p.z > 30) continue;   // (the axis is z)
						ref += std::exp(-(p.x * p.x + p.y * p.y) / (s * s)) * 0.01;
					}
					worst = std::max(worst, std::fabs(I - ref));
				}
				if (prev >= 0) wj = std::max(wj, std::fabs(I - prev));
				prev = I;
			}
			return wj;
		};
		const double j4 = sweep(0.0004, true), j1 = sweep(0.0001, false);   // a jump stays as large at the finer step
		CHECK(worst < 3.0 && j1 < 0.4 * j4, "along a segment from far: off by up to %.2f (of up to 30); worst change %.3f / %.3f at steps of 4 / 1", worst, j4, j1);
		std::printf("along a segment from 100 m: off by up to %.2f of 30 against a brute-force sum; worst change %.3f / %.3f at steps of 4 / 1\n", worst, j4, j1);
	}

	// a free end seen square on (the project lead 2026-12-18: where a motor cuts out or the burst starts "our smoke ends
	// with a hard square edge"): it fades over the tube's radius - no steeper than across a joint
	{
		const V3 a(0, 0, 60), b(12, 0, 60);
		double prev = -1, top = 1e-9, st = 0;
		for (double x = 9.0; x <= 15.0; x += 0.05) {
			const double I = tube_integral(V3(), norm(V3(x, 0, 60)), a, b, 1.0, 1e7);
			if (prev >= 0) st = std::max(st, std::fabs(I - prev));
			prev = I; top = std::max(top, I);
		}
		CHECK(st / top < 0.06, "a free end is cut off square: steepest 5 cm change %.3f of the tube's smoke", st / top);
		std::printf("free end square on: steepest 5 cm change %.3f of the tube's smoke\n", st / top);
	}

	// the runaway motor laid by our missile smoke (the project lead 2026-12-18): with runaway_live the burst draws the
	// motor's flame but no longer its own trail of tubes
	{
		ShotIn si = in; si.weapon = "SA2V755"; si.kg = 196; si.flight_s = 12; si.runaway = 1; si.seed = 7;
		Shot S = simulate(si, cfg);
		const Piece* mp = nullptr;
		for (auto& pc : S.pieces) if (pc.kind == Piece::Motor) mp = &pc;
		CHECK(mp != nullptr, "runaway: no motor piece with runaway forced");
		if (mp) {
			const double age = std::min(1.5, 0.5 * mp->burn);
			Prims own = primitives(S, age, cfg, 0);
			S.runaway_live = true;
			Prims live = primitives(S, age, cfg, 0);
			auto glowing = [](const Prims& P) { int n = 0; for (auto& t : P.tubes) n += t.rho <= 0 && std::max({t.em.x, t.em.y, t.em.z}) > 0; return n; };
			CHECK(live.tubes.size() < own.tubes.size() && glowing(live) == glowing(own) && glowing(live) > 0,
			      "runaway_live: tubes %zu -> %zu, flame tubes %d -> %d (its smoke tubes go, its flame stays)", own.tubes.size(), live.tubes.size(), glowing(own), glowing(live));
			std::printf("runaway laid by our missile smoke: the burst's tubes %zu -> %zu, flame kept (%d)\n", own.tubes.size(), live.tubes.size(), glowing(live));
		}
	}

	// smoke in depth order (DepthBins, the project lead 2026-12-18: "our smoke should not be visible behind our smoke"):
	// a dense puff in front hides a dense one behind it, whichever colour; and nothing jumps as the one behind moves
	// through the bins
	{
		auto puff = [](double z, double sig, double rho, double grey) {
			Blob b; b.c = V3(0, 0, z);
			for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) b.M[i][j] = i == j ? 1.0 / (sig * sig) : 0.0;
			b.rho = rho; b.alb = b.col = V3(grey, grey, grey); b.em = V3();
			return b;
		};
		auto colour_of = [](const Prims& P) { Shaded sh = shade(V3(), V3(0, 0, 1), 1e7, P); const double a = 1 - sh.trans; return a > 1e-9 ? sh.col.x / a : 0.0; };
		Prims P;
		P.order_lo = std::log(20.0); P.order_k = (DEPTH_BINS - 1) / (std::log(2000.0) - std::log(20.0));
		P.blobs = {puff(60, 6, 0.6, 0.9), puff(300, 20, 0.2, 0.05)};   // both about optical depth 6 through the middle
		const double white_front = colour_of(P);
		P.blobs = {puff(60, 6, 0.6, 0.05), puff(300, 20, 0.2, 0.9)};
		const double dark_front = colour_of(P);
		Prims Q = P; Q.order_k = 0; Q.layers = 6; Q.layer_sharp = 1.0;
		Q.blobs = {puff(60, 6, 0.6, 0.9), puff(300, 20, 0.2, 0.05)};
		const double old_white_front = colour_of(Q);
		CHECK(white_front > 0.85 && dark_front < 0.1, "depth order: the front puff must hide the one behind (white in front %.3f, dark in front %.3f)", white_front, dark_front);
		// a cloud of many puffs over 40-90 m in front of a dense dark trail at 400 m (the ghosts in DCS): the old layering
		// reads one linear trend off the whole ray, and the trail behind shows through
		auto cloud = [&](double grey_front, double grey_back) {
			std::vector<Blob> v;
			for (int i = 0; i < 10; i++) v.push_back(puff(40 + 5.5 * i, 5, 0.6 / 10 * 10 / std::sqrt(3.14159) / 5 * 6, grey_front));
			v.push_back(puff(400, 15, 0.25, grey_back));
			return v;
		};
		P.blobs = cloud(0.9, 0.05); Q.blobs = P.blobs;
		const double bins_cloud = colour_of(P), old_cloud = colour_of(Q);
		CHECK(bins_cloud > 0.85, "depth order: a deep white cloud must hide the dark trail behind it (%.3f; old layering %.3f)", bins_cloud, old_cloud);
		// a thinner white veil (optical depth ~2, 86% opaque) in front of a dense dark mass (~6) at 400 m: the ghost case -
		// the right colour is the veil's over the 14% of the mass that shows through it (exact front to back)
		{
			const double s1 = 8, s2 = 15, t1 = 2.0, t2 = 6.0;   // optical depth through each puff's middle = rho sqrt(pi) sigma
			P.blobs = {puff(60, s1, t1 / (1.7724538509 * s1), 0.9), puff(400, s2, t2 / (1.7724538509 * s2), 0.05)};
			Q.blobs = P.blobs;
			const double ref = (0.9 * (1 - std::exp(-t1)) + 0.05 * std::exp(-t1) * (1 - std::exp(-t2))) / (1 - std::exp(-t1 - t2));
			const double vb = colour_of(P), vo = colour_of(Q);
			CHECK(std::fabs(vb - ref) < 0.03, "depth order: veil before a dark mass %.3f, should be %.3f (old layering %.3f)", vb, ref, vo);
			std::printf("depth order: a white veil (86%%) before a dark mass: %.3f, exact %.3f, old layering %.3f\n", vb, ref, vo);
		}
		// continuity: the one behind swept from in front of the white puff to far behind it, through every bin edge, in
		// steps of 1% and of 0.1%: a jump stays as large at the finer step, a smooth change shrinks with it
		auto worst_step = [&](double r) {
			double worst = 0, prev = -1;
			for (double z = 25; z < 1500; z *= r) {
				P.blobs = {puff(60, 6, 0.6, 0.9), puff(z, 6, 0.6, 0.05)};
				const double c = colour_of(P);
				if (prev >= 0) worst = std::max(worst, std::fabs(c - prev));
				prev = c;
			}
			return worst;
		};
		const double w1 = worst_step(1.01), w01 = worst_step(1.001);
		CHECK(w01 < w1 * 0.25, "depth order: the colour jumps (worst change %.4f at 1%% steps, %.4f at 0.1%%)", w1, w01);
		std::printf("depth order: white in front %.3f, dark in front %.3f (old layering %.3f); deep white cloud before a dark trail %.3f (old layering %.3f); worst change %.4f / %.4f at 1%% / 0.1%% steps\n",
		            white_front, dark_front, old_white_front, bins_cloud, old_cloud, w1, w01);
	}

	// off-screen skip is safe: whenever shot_on_screen says no, the shot's real primitives bin to no tiles
	{
		Rng rc(33);
		int skipped = 0, wrong = 0, total = 0;
		for (const char* w : {"P_73", "SA5B55", "AIM_54A_Mk47"}) {
			ShotIn si = in; si.weapon = w; si.kg = std::string(w) == "SA5B55" ? 133 : (std::string(w) == "P_73" ? 7.4 : 60.8);
			Shot S = simulate(si, cfg);
			for (int k = 0; k < 150; k++) {
				double age = rc.uni(0.0, std::min(S.life_max, 12.0));
				CamView cv;
				cv.pos = S.p0 + rc.normal3() * rc.uni(50, 900);
				V3 look = norm(rc.normal3());
				cv.fwd = look; cv.right = norm(cross(look, std::fabs(look.y) < 0.95 ? V3(0, 1, 0) : V3(1, 0, 0)));
				cv.up = cross(cv.right, cv.fwd); cv.tan_v = std::tan(rc.uni(0.3, 0.7)); cv.tan_h = cv.tan_v * 16.0 / 9.0;
				cv.near_m = 0.02; cv.W = 320; cv.H = 180;
				total++;
				if (shot_on_screen(S, age, cv)) continue;
				skipped++;
				Prims P = primitives(S, age, cfg, 0);
				Binned Bn;
				bin(P, cv, 16, Bn);
				if (Bn.busy_tiles) wrong++;
			}
		}
		CHECK(wrong == 0, "%d of %d off-screen-judged shots actually had visible shapes", wrong, skipped);
		CHECK(skipped > total / 5, "off-screen test hardly ever skips (%d of %d): bounds too loose", skipped, total);
		std::printf("off-screen skip: %d of %d random views skipped, 0 wrongly\n", skipped, total);
	}

	// cross-language seam (lead 2026-11-24 "wire it up"): the REAL mfx_logic.lua's event lines (written by
	// tests/check.py from the hook harness) parse with the core's parser and become the right shots
	{
		std::string ev = slurp((std::string(root) + "/addon/tests/data/lua_events.txt").c_str());
		CHECK(!ev.empty(), "addon/tests/data/lua_events.txt missing (python3 tests/check.py)");
		int parsed = 0;
		size_t a = 0, nl;
		while ((nl = ev.find('\n', a)) != std::string::npos) {
			std::string line = ev.substr(a, nl - a);
			a = nl + 1;
			if (line.empty()) continue;
			ShotIn ei;
			double t = 0;
			unsigned long long seq = 0;
			bool ok = parse_event_line(line.c_str(), ei, t, seq);
			CHECK(ok, "core cannot parse Lua's event line '%s'", line.c_str());
			if (!ok) continue;
			parsed++;
			Shot X = simulate(ei, cfg);
			if (ei.weapon == "AIM_120C")
				CHECK(X.key == "AIM-120" && std::fabs(X.kg_drawn - 0.9) < 1e-9 && std::fabs(len(ei.vel) - 1000) < 1e-6 && t == 8.0,
				      "AIM-120 event -> %s, %.2f kg drawn, %.0f m/s at %.2f s", X.key.c_str(), X.kg_drawn, len(ei.vel), t);
			CHECK(std::fabs(ei.wind.x - 3.0) < 1e-6 && std::fabs(ei.wind.z + 4.0) < 1e-6, "event wind not carried (%.2f, %.2f)", ei.wind.x, ei.wind.z);
			if (ei.weapon == "SA5B55") CHECK(X.key == "SA-10" && X.type == "he_frag" && X.kg_drawn == 133, "SA-10 event -> %s %s %.0f kg", X.key.c_str(), X.type.c_str(), X.kg_drawn);
			if (ei.weapon == "SA2V755") CHECK(X.key == "SA-2" && std::fabs(ei.flight_s - 3.0) < 0.05, "SA-2 event -> %s, %.2f s since launch", X.key.c_str(), ei.flight_s);
			else CHECK(ei.flight_s == -1, "%s: already flying when the hook started, launch time must be unknown (%.2f)", ei.weapon.c_str(), ei.flight_s);
			if (ei.weapon == "SA-6_3M9") CHECK(X.key == "SA-6" && X.kg_drawn == 59 && ei.a2a_hint == 0, "SA-6 event -> %s %.0f kg", X.key.c_str(), X.kg_drawn);
			CHECK(!X.pieces.empty() && X.life_max > 1, "event shot %s draws nothing", ei.weapon.c_str());
			// the hook's ground block reaches the sim: 9 x 9, 150 m apart, centred on the burst, sea level (water)
			CHECK(ei.ground.known() && ei.ground.n == 9 && ei.ground.step == 150 && ei.ground.water && ei.ground.cx == ei.pos.x &&
			      ei.ground.cz == ei.pos.z && ei.ground.at(ei.pos.x, ei.pos.z) == 0, "%s: the hook's ground block did not arrive", ei.weapon.c_str());
		}
		CHECK(parsed == 4, "parsed %d of the 4 Lua events", parsed);
		ShotIn u; u.weapon = "SOME_NEW_AAM"; u.kg = 10; u.a2a_hint = 1;
		CHECK(std::fabs(simulate(u, cfg).kg_drawn - 3.0) < 1e-9, "unknown air-to-air missile must take the a2a factor from DCS's flag");
		u.a2a_hint = 0;
		CHECK(simulate(u, cfg).kg_drawn == 10, "unknown surface-to-air missile is drawn at full mass");
		std::printf("Lua events: %d parsed and simulated\n", parsed);
	}

	// cross-language seam: the REAL hook's camera packets (tests/check.py) parse with
	// the renderer's own parser into exactly the camera the harness gave DCS
	{
		std::string cs = slurp((std::string(root) + "/addon/tests/data/lua_camera.txt").c_str());
		CHECK(!cs.empty(), "addon/tests/data/lua_camera.txt missing (python3 tests/check.py)");
		int parsed = 0;
		unsigned long long last = 0;
		size_t a = 0, nl;
		while ((nl = cs.find('\n', a)) != std::string::npos) {
			std::string line = cs.substr(a, nl - a);
			a = nl + 1;
			if (line.empty()) continue;
			Cam c{};
			unsigned long long seq = 0;
			bool ok = parse_cam_packet(line.c_str(), c, seq);
			CHECK(ok, "renderer cannot parse the hook's camera packet '%s'", line.c_str());
			if (!ok) continue;
			parsed++;
			CHECK(seq > last, "camera packet sequence must rise");
			last = seq;
			CHECK(c.pos[0] == 0 && c.pos[1] == 2000 && c.pos[2] == 0 && std::fabs(c.fwd[0] - 0.6) < 1e-9 && std::fabs(c.fwd[2] - 0.8) < 1e-9 &&
			      c.up[1] == 1 && std::fabs(c.right[0] + 0.8) < 1e-9 && std::fabs(c.right[2] - 0.6) < 1e-9 && c.t > 0,
			      "camera packet decoded wrong (pos %.1f %.1f %.1f fwd %.3f %.3f %.3f t %.3f)", c.pos[0], c.pos[1], c.pos[2], c.fwd[0], c.fwd[1], c.fwd[2], c.t);
		}
		CHECK(parsed == 5, "parsed %d of 5 camera packets", parsed);
		Cam junk{};
		unsigned long long sq = 0;
		CHECK(!parse_cam_packet("MFXC1 1 2 3", junk, sq) && !parse_cam_packet("MFXC1 1 nan 0 0 0 0 0 0 0 0 0 0 0 0", junk, sq),
		      "short or non-finite camera packets must be rejected");
		std::printf("camera packets: %d parsed\n", parsed);
	}

	// cross-language seam: the REAL hook's terrain packets for test bursts (tests/check.py: line 1 sea level, line 2 a
	// sloped plane 200 + 0.1 x + 0.05 z) parse into a grid that gives the terrain's height anywhere on it
	{
		std::string ts = slurp((std::string(root) + "/addon/tests/data/lua_terrain.txt").c_str());
		const size_t nl = ts.find('\n');
		CHECK(nl != std::string::npos, "addon/tests/data/lua_terrain.txt missing (python3 tests/check.py)");
		if (nl != std::string::npos) {
			ShotIn::Ground sea, hill;
			CHECK(parse_terrain_packet(ts.substr(0, nl).c_str(), sea) && sea.known() && sea.n == 9 && sea.step == 150 && sea.water &&
			      sea.cx == 330 && sea.cz == 440 && sea.at(330, 440) == 0, "sea-level terrain packet decoded wrong");
			const bool ok = parse_terrain_packet(ts.substr(nl + 1).c_str(), hill) && hill.known() && !hill.water;
			CHECK(ok, "hilly terrain packet not parsed");
			double worst = 0;
			Rng r(5);
			for (int i = 0; ok && i < 2000; i++) {
				const double x = hill.cx + r.uni(-600, 600), z = hill.cz + r.uni(-600, 600);
				worst = std::max(worst, std::fabs(hill.at(x, z) - (200 + 0.1 * x + 0.05 * z)));
			}
			CHECK(worst < 0.1, "hilly terrain packet: height off by %.2f m somewhere on the grid", worst);
			ShotIn::Ground junk;
			CHECK(!parse_terrain_packet("MFXT1 1 2", junk) && !parse_terrain_packet("MFXT1 1 2 g 150 3 1 2", junk) &&
			      !parse_terrain_packet("MFXC1 1 2 g 0 1 0 1", junk), "short or foreign terrain packets must be rejected");
			// line 3: a shoreline along x = 300 (sea below): the water mask from DCS's surface type at every grid point
			const size_t nl2 = ts.find('\n', nl + 1);
			ShotIn::Ground shore;
			CHECK(nl2 != std::string::npos && parse_terrain_packet(ts.substr(nl2 + 1).c_str(), shore) && shore.wm.size() == 81 &&
			      shore.water_at(100, 440) && shore.water_at(-500, 0) && !shore.water_at(400, 440) && !shore.water_at(900, 900),
			      "shoreline terrain packet: water mask not decoded (sea below x = 300)");
			std::printf("terrain packets: sea level, hills and a shoreline, worst height error %.3f m\n", worst);
		}
	}

	{   // the real sun (lead 2026-11-28: at night our smoke was lit like noon) - solar position against known cases
		auto sun = [](double lat, double lon, int y, int m, int d, double hh, double utc, double& el, double& az) {
			Geo g; g.lat = lat; g.lon = lon; g.year = y; g.month = m; g.day = d; g.secs = hh * 3600.0; g.utc = utc;
			sun_position(g, el, az);
		};
		double el, az;
		sun(0, 0, 2026, 3, 20, 12.0, 0, el, az);
		CHECK(el > 85, "equinox noon on the equator: sun overhead (elevation %.1f)", el);
		sun(0, 0, 2026, 3, 20, 6.5, 0, el, az);
		CHECK(el > 2 && el < 12 && az > 80 && az < 100, "equinox sunrise on the equator: low in the east (elevation %.1f azimuth %.1f)", el, az);
		sun(42, 42, 2026, 6, 21, 12.0, 4, el, az);   // Caucasus, mission clock 12:00 at UTC+4 = solar 10:48
		CHECK(el > 60 && el < 72 && az > 110 && az < 175, "Caucasus midsummer, 12:00 mission time: high in the south-east (elevation %.1f azimuth %.1f)", el, az);
		sun(42, 42, 2026, 6, 21, 23.0, 4, el, az);
		CHECK(el < -10, "Caucasus 23:00: below the horizon (elevation %.1f)", el);
		sun(42, 42, 2026, 6, 21, 23.0 + 24.0, 4, el, az);   // mission clock past midnight: the next day
		CHECK(el < -10, "mission clock past midnight still works (elevation %.1f)", el);
		Geo g;
		CHECK(parse_geo_packet("MFXG1 42.25000 41.75000 2026 6 21 43200.0 4.00", g) && g.month == 6 && std::fabs(g.lon - 41.75) < 1e-9,
		      "geo packet parse");
		CHECK(!parse_geo_packet("MFXG1 42 41 2026 13 21 43200 4", g) && !parse_geo_packet("MFXG1 nan 41 2026 6 21 43200 4", g) &&
		      !parse_geo_packet("MFXC1 1 2 3", g), "bad geo packets rejected");
		std::string gs = slurp((std::string(root) + "/addon/tests/data/lua_geo.txt").c_str());
		CHECK(!gs.empty(), "addon/tests/data/lua_geo.txt missing (python3 tests/check.py)");
		int gp = 0;
		size_t a = 0, nl;
		while ((nl = gs.find('\n', a)) != std::string::npos) {
			std::string line = gs.substr(a, nl - a);
			a = nl + 1;
			if (line.empty()) continue;
			Geo h;
			const bool ok = parse_geo_packet(line.c_str(), h);
			CHECK(ok, "renderer cannot parse the hook's geo packet '%s'", line.c_str());
			if (ok) { gp++; CHECK(std::fabs(h.lat - 42.25) < 1e-6 && std::fabs(h.lon - 41.75) < 1e-6 && h.year == 2026 && h.month == 6 && h.day == 21 && std::fabs(h.utc - 4) < 1e-9,
			                       "geo packet decoded wrong: %s", line.c_str()); }
		}
		CHECK(gp >= 2, "parsed %d hook geo packets", gp);
		// lighting: a live sun where the fixed one is changes nothing; a sun below the horizon leaves the smoke dark
		Json day = cfg, night = cfg;
		auto put = [](Json& c, double e, double az) {
			Json ls; ls.type = Json::Obj;
			Json n1; n1.type = Json::Num; n1.num = e; Json n2; n2.type = Json::Num; n2.num = az;
			ls.obj["elevation"] = n1; ls.obj["azimuth"] = n2;
			c.obj["light"].obj["live_sun"] = ls;
		};
		const Light fixed(cfg);
		put(day, cfg["light"]["sun_dir_deg"]["elevation"].d(35), cfg["light"]["sun_dir_deg"]["azimuth"].d(120));
		put(night, -30, 300);
		const Light Ld(day), Ln(night);
		const V3 cf = fixed.lit(fixed.smoke_alb), cd = Ld.lit(Ld.smoke_alb), cn = Ln.lit(Ln.smoke_alb);
		CHECK(len(cf - cd) < 1e-6 && len(fixed.sun_dir - Ld.sun_dir) < 1e-9, "a live sun at the configured place must change nothing");
		CHECK(cn.x < 0.1 * cf.x && cn.y < 0.1 * cf.y && cn.z < 0.1 * cf.z && len(Ln.sun) < 1e-9,
		      "night: no sunlight, smoke at most a tenth as bright (%.4f vs %.4f)", cn.y, cf.y);
		std::printf("sun: night smoke %.4f of day %.4f\n", cn.y, cf.y);
		// DCS's measured sky (twilight): brighter than the curve -> it wins; dimmer -> the curve stays; capped at day
		auto with_sky = [&](double e, double k) {
			Json c = cfg;
			put(c, e, 300);
			Json arr; arr.type = Json::Arr;
			for (double x : {0.36 * k, 0.46 * k, 0.66 * k}) { Json n; n.type = Json::Num; n.num = x; arr.arr.push_back(n); }
			c.obj["light"].obj["live_sun"].obj["sky"] = arr;
			return Light(c);
		};
		Json dusk_c = cfg; put(dusk_c, -4, 300);
		const Light dusk(dusk_c), dusk_bright = with_sky(-4, 0.9), dusk_dim = with_sky(-4, 0.05), night_dim = with_sky(-30, 0.01), over = with_sky(-4, 5.0);
		CHECK(dusk_bright.sky.y > dusk.sky.y * 1.2, "dusk: a bright measured DCS sky lifts the smoke's sky light (%.3f vs %.3f)", dusk_bright.sky.y, dusk.sky.y);
		CHECK(std::fabs(dusk_dim.sky.y - dusk.sky.y) < 1e-9 && std::fabs(night_dim.sky.y - Ln.sky.y) < 1e-9,
		      "a dimmer measured sky leaves the curve (and the approved night look) alone");
		CHECK(over.sky.y <= fixed.sky.y * 1.0001, "a measured sky never lights the smoke above the configured day sky (%.3f vs %.3f)", over.sky.y, fixed.sky.y);
		const Light day_blue = with_sky(35, 1.4), day_dim = with_sky(35, 0.3);
		Json noon_c = cfg; put(noon_c, 35, 300);
		const Light noon(noon_c);
		CHECK(len(day_blue.sky - noon.sky) < 1e-12 && len(day_dim.sky - noon.sky) < 1e-12,
		      "sun high: the measured sky has no say (no blue flicker by day)");
	}

	// cross-language: shade() on the Python bench's own primitives must reproduce the bench's shading
	Json ref;
	std::string rs = slurp((std::string(root) + "/addon/tests/data/shade_ref.json").c_str());
	if (rs.empty() || !JsonParser::parse(rs, ref)) {
		CHECK(false, "addon/tests/data/shade_ref.json missing (python3 -I bench/export_shade_ref.py)");
	} else {
		double worst = 0;
		int n = 0;
		for (auto& c : ref["cases"].arr) {
			Prims Q;
			for (auto& t : c["tubes"].arr) Q.tubes.push_back({v3(t["a"]), v3(t["b"]), t["s"].d(), t["rho"].d(), v3(t["col"]), v3(t["em"])});
			for (auto& b : c["blobs"].arr) {
				Blob B;
				B.c = v3(b["c"]);
				for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) B.M[i][j] = b["M"][i][j].d();
				B.rho = b["rho"].d(); B.col = v3(b["col"]); B.em = v3(b["em"]);
				Q.blobs.push_back(B);
			}
			V3 cam = v3(c["cam"]);
			for (size_t k = 0; k < c["rays"].arr.size(); k++) {
				Shaded s = shade(cam, v3(c["rays"][k]["d"]), c["rays"][k]["z"].d(), Q);
				const Json& x = c["expected"][k];
				double err = std::max({std::fabs(s.col.x - x["col"][0].d()), std::fabs(s.col.y - x["col"][1].d()),
				                       std::fabs(s.col.z - x["col"][2].d()), std::fabs(s.trans - x["trans"].d())});
				worst = std::max(worst, err);
				n++;
			}
		}
		CHECK(n == 192 && worst < 2e-4, "C++ shade differs from the Python bench: worst %.2e over %d rays", worst, n);
		std::printf("cross-language shade: %d rays, worst difference %.2e\n", n, worst);
	}

	// missile names (lead 2026-11-28: "loads of different A, B, C models ... concerned impacts.json doesn't take this into
	// account"): every air-to-air and surface-to-air missile in DCS's database maps to a config entry; overlapping names
	// go to the right family (exact name first, then the longest match); new variants still find their family
	{
		std::string names = slurp((std::string(root) + "/addon/tests/data/dcs_missiles.txt").c_str());
		CHECK(!names.empty(), "addon/tests/data/dcs_missiles.txt missing");
		int n = 0, unmatched = 0;
		size_t a = 0, nl;
		while ((nl = names.find('\n', a)) != std::string::npos) {
			std::string line = names.substr(a, nl - a);
			a = nl + 1;
			if (line.empty() || line[0] == '#') continue;
			std::string w = line.substr(0, line.find('\t'));
			std::string key; const Json* m = nullptr;
			n++;
			if (!missile_entry(cfg, w, key, m)) { unmatched++; std::printf("  DCS missile without a config entry: %s\n", w.c_str()); }
		}
		CHECK(n > 90 && unmatched == 0, "%d of %d DCS missiles have no config entry", unmatched, n);
		auto fam = [&](const char* w) { std::string key; const Json* m = nullptr; return missile_entry(cfg, w, key, m) ? key : std::string("-"); };
		const char* want[][2] = {{"SA9M33", "SA-8"}, {"SA9M330", "SA-15"}, {"SA9M333", "SA-13"}, {"SA9M38M1", "SA-11"}, {"SA5B27", "SA-3"},
		                         {"SA48H6E2", "SA-10"}, {"SA5B55", "SA-10"}, {"R_550_M1", "Magic"}, {"R_550", "Magic"}, {"AIM_9X", "AIM-9"},
		                         {"AIM-9P5", "AIM-9"}, {"Rb_24J", "AIM-9"}, {"HB-AIM-7E", "AIM-7"}, {"SeaSparrow", "AIM-7"}, {"P_27PE", "R-27"},
		                         {"P_60", "R-60"}, {"R-60", "R-60"}, {"MICA_T", "MICA"}, {"SA9M311", "SA-19"}, {"SA2V755", "SA-2"},
		                         {"AIM_9Z", "AIM-9"}, {"AIM_54D_Mk99", "AIM-54"}, {"P_27PZ", "R-27"}};   // the last three: future variants
		for (auto& p : want) CHECK(fam(p[0]) == p[1], "%s is drawn as '%s', not '%s'", p[0], fam(p[0]).c_str(), p[1]);
		{   // the rule itself, independent of today's entry names (they happen to sort the specific entry first): an entry
			// that sorts first with a SHORTER fragment must not win
			Json adv;
			JsonParser::parse(R"({"missiles": {"A": {"match": ["X1"]}, "B": {"match": ["X12"]}, "C": {"match": ["Y"]}}})", adv);
			std::string key; const Json* m = nullptr;
			CHECK(missile_entry(adv, "X12", key, m) && key == "B", "exact name lost to a shorter fragment (%s)", key.c_str());
			CHECK(missile_entry(adv, "X123", key, m) && key == "B", "longest match lost to an earlier shorter one (%s)", key.c_str());
			CHECK(missile_entry(adv, "X19", key, m) && key == "A" && !missile_entry(adv, "Z", key, m), "fragment fallback broken");
		}
		ShotIn mt; mt.weapon = "MICA_T"; mt.kg = 12; mt.a2a_hint = 0;   // DCS files it as air-to-ground: the entry must still say air-to-air
		CHECK(std::fabs(simulate(mt, cfg).kg_drawn - 12 * cfg["a2a_kg_factor"].d()) < 1e-9, "MICA-IR not drawn at the air-to-air size");
		std::printf("missile names: %d DCS air-to-air / surface-to-air missiles, %d without an entry\n", n, unmatched);
	}

	// smoke layering (lead 2026-11-28: billows "painted on with cotton pads"): a dense billow in front hides the one
	// behind it (its colour wins, not the average); as two billows pass each other the colour changes smoothly (no seam,
	// no pop); the opacity is the same as without layering; and the billow settings at extremes stay finite
	{
		auto two = [&](double z_red, int layers) {
			Prims P;
			P.layers = layers;
			V3 ax[3] = {V3(1, 0, 0), V3(0, 1, 0), V3(0, 0, 1)};
			Blob r, g;
			r.c = V3(0, 0, z_red); make_M(ax, V3(3, 3, 3), r.M); r.rho = 1.5; r.col = V3(0.9, 0.1, 0.1);
			g.c = V3(0, 0, 100); make_M(ax, V3(3, 3, 3), g.M); g.rho = 1.5; g.col = V3(0.1, 0.9, 0.1);
			P.blobs = {g, r};   // the far one first: the order in the list must not matter
			return shade(V3(), V3(0, 0, 1), 1e7, P);
		};
		Shaded avg = two(80, 0), lay = two(80, 6);
		CHECK(std::fabs(avg.trans - lay.trans) < 1e-12, "layering changed the opacity (%.6f vs %.6f)", lay.trans, avg.trans);
		CHECK(lay.col.x > 2.5 * lay.col.y && std::fabs(avg.col.x - avg.col.y) < 1e-9,
		      "layering: the dense red billow in front must hide the green one behind (r %.3f g %.3f; averaged r %.3f g %.3f)", lay.col.x, lay.col.y, avg.col.x, avg.col.y);
		// continuous, not merely steep: dense billows (optical depth ~8) swap over ~2 m, but a smaller step must give a
		// proportionally smaller change (a seam - a jump - would not shrink)
		auto worst_step = [&](double h) {
			double w = 0, prev = two(85, 6).col.x;
			for (double z = 85 + h; z <= 115; z += h) { double c = two(z, 6).col.x; w = std::max(w, std::fabs(c - prev)); prev = c; }
			return w;
		};
		const double worst = worst_step(0.05), fine_step = worst_step(0.005);
		CHECK(worst / std::max(fine_step, 1e-12) > 7.0 && worst < 0.05, "layering: a seam as two billows pass each other (step %.4f at 5 cm, %.5f at 5 mm)", worst, fine_step);
		Shot S = simulate([] { ShotIn i; i.weapon = "SA5B55"; i.kg = 133; i.vel = V3(900, 0, 0); i.seed = 3; return i; }(), cfg);
		Json c2 = cfg;
		c2.obj["smoke_layers"].type = Json::Num; c2.obj["smoke_layers"].num = 8;
		for (const char* k : {"surface", "shape", "crease", "rim", "sharp", "wisp", "roll"}) { auto& j = c2.obj["billow"].obj["noise"].obj[k]; j.type = Json::Num; j.num = 3.0; }
		bool fin = true;
		double opq = 0;
		for (double age : {0.3, 3.0, 20.0}) {
			Prims P = primitives(S, age, c2);
			CHECK(P.layers == 8 && P.nz.sharp == 3.0, "billow settings not read from the config");
			for (int k = 0; k < 400; k++) {
				V3 d = norm(S.p0 + V3(std::sin(k * 1.7) * 40, std::cos(k * 0.9) * 40, std::sin(k * 0.3) * 40) - V3(-300, 6000, -200));
				Shaded sh = shade(V3(-300, 6000, -200), d, 1e7, P);
				fin &= std::isfinite(sh.col.x) && std::isfinite(sh.col.y) && std::isfinite(sh.col.z) && std::isfinite(sh.trans) && sh.col.x <= 1.0 && sh.col.x >= 0;
				opq += 1 - sh.trans;
			}
		}
		CHECK(fin, "billow settings at 3.0 / 8 layers: a non-finite or out-of-range pixel");
		CHECK(opq > 10, "billow settings at extremes erased the cloud (summed opacity %.1f)", opq);
		std::printf("smoke layering: front billow r %.3f g %.3f (averaged %.3f / %.3f), worst step passing %.4f\n", lay.col.x, lay.col.y, avg.col.x, avg.col.y, worst);
	}

	// what reaches the shader (the project lead 2026-12-02: smoke in "blotches", no billowing): the frame joined from
	// its bursts must carry the billow noise and layering settings, not only the shapes - the renderer once joined the
	// shapes alone and DCS drew every billow smooth and unlayered. And a rolling billow's turn, packed per billow for
	// the shader, is the turn blob_erosion makes.
	{
		Shot S = simulate([] { ShotIn i; i.weapon = "SA2V755"; i.kg = 196; i.vel = V3(700, 0, 0); i.seed = 5; return i; }(), cfg);
		Prims one = primitives(S, 3.0, cfg), all;
		double one_churn = 0;   // the billows' churn at this age (all of a burst's billows share it)
		for (auto& b : one.blobs) if (b.seed >= 0) one_churn = b.churn;
		merge(all, Prims());   // a burst with nothing on screen first: it must not blank the settings
		merge(all, one);
		merge(all, Prims());
		CHECK(one.nz.on > 0.5 && one.layers > 0, "the config no longer sets billow noise / smoke layers (test needs both)");
		CHECK(all.nz.on > 0.5 && all.nz.amp == one.nz.amp && all.nz.relief == one.nz.relief && all.nz.roll == one.nz.roll &&
		      all.layers == one.layers && all.blobs.size() == one.blobs.size() && all.tubes.size() == one.tubes.size(),
		      "the joined frame lost the billow noise / layering settings (noise on %.0f, layers %d)", all.nz.on, all.layers);
		CamView cv;
		cv.pos = S.p0 + V3(0, 0, -400); cv.fwd = V3(0, 0, 1); cv.right = V3(1, 0, 0); cv.up = V3(0, 1, 0);
		cv.tan_v = std::tan(0.5); cv.tan_h = cv.tan_v * 16 / 9; cv.near_m = 0.1; cv.W = 1280; cv.H = 720;
		Binned B;
		bin(all, cv, 32, B);
		CHECK(B.nz.on > 0.5 && B.layers == one.layers, "binning lost the billow noise / layering settings");
		{   // binning on several threads gives exactly what one pass gives (chunks put together in order): many chunks,
			// run backwards and on threads
			Prims many;
			for (int r = 0; r < 7; r++) merge(many, one);
			Binned A1, A2;
			bin(many, cv, 32, A1);
			const ParFor par = [](size_t n, const std::function<void(size_t)>& f) {
				std::vector<std::thread> ts;
				for (size_t i = n; i-- > 0;) ts.emplace_back([&f, i] { f(i); });
				for (auto& t : ts) t.join();
			};
			bin(many, cv, 32, A2, 4096, true, par);
			const bool same = A1.tubes.size() == A2.tubes.size() && A1.blobs.size() == A2.blobs.size() && A1.list == A2.list && A1.range == A2.range &&
			                  A1.culled == A2.culled && A1.max_per_tile == A2.max_per_tile && A1.busy_tiles == A2.busy_tiles &&
			                  std::memcmp(A1.tubes.data(), A2.tubes.data(), A1.tubes.size() * sizeof(GTube)) == 0 &&
			                  std::memcmp(A1.blobs.data(), A2.blobs.data(), A1.blobs.size() * sizeof(GBlob)) == 0;
			CHECK(same && many.blobs.size() + many.tubes.size() > 3 * 256, "threaded binning differs from one pass (%zu shapes, list %zu vs %zu)",
			      many.blobs.size() + many.tubes.size(), A1.list.size(), A2.list.size());
			CHECK(A1.blob_entries + A1.tube_entries >= A1.list.size() && A1.blob_entries > 0, "entry counts by kind wrong");
		}
		double worst = 0;
		int turned = 0;
		for (auto& g : B.blobs) {
			if (g.p0 < 0) continue;
			// the shader's turn of a test vector (impacts.hlsl blob_erosion) against blob_erosion's own
			const V3 q(g.m1[2], g.m1[3], g.p1), v(0.3, -1.1, 0.7);
			const V3 gpu = v + cross(q, cross(q, v) + v * std::sqrt(std::max(1.0 - dot(q, q), 0.0))) * 2.0;
			const double seed = g.p0, ka = seed * 2.399, kb = seed * 0.618, th = one_churn * all.nz.roll;
			const V3 k(std::sin(ka) * std::cos(kb), std::sin(kb), std::cos(ka) * std::cos(kb));
			const V3 cpu = v * std::cos(th) + cross(k, v) * std::sin(th) + k * (dot(k, v) * (1.0 - std::cos(th)));
			worst = std::max(worst, len(gpu - cpu));
			turned++;
		}
		CHECK(turned > 50 && worst < 1e-5, "a rolling billow's turn as packed for the shader differs from blob_erosion's (worst %.2e over %d)", worst, turned);
		std::printf("frame settings: noise and %d layers carried; %d billows' turn packed, worst error %.1e\n", all.layers, turned, worst);
	}
	// tubes are listed only in the tiles their line on screen reaches (an old trail's long, askew segments were listed
	// in every tile of their box): nothing a pixel can show is lost, and the lists are much shorter
	{
		ShotIn si = in; si.weapon = "SA2V755"; si.kg = 196; si.seed = 42;
		Shot S = simulate(si, cfg);
		size_t e_tight = 0, e_box = 0;
		int checked = 0, lost = 0;
		double worst = 0;
		for (double age : {3.0, 20.0}) {
			Prims P = primitives(S, age, cfg, 0);
			P.blobs.clear();
			CamView cv;
			V3 side = norm(cross(S.axis, V3(0, 1, 0)));
			cv.fwd = norm(side * 0.9 + S.axis * 0.3 + V3(0, 0.25, 0)); cv.right = norm(cross(V3(0, 1, 0), cv.fwd)); cv.up = cross(cv.fwd, cv.right);
			cv.pos = S.p0 - cv.fwd * 500.0; cv.W = 960; cv.H = 540; cv.tan_v = std::tan(0.5); cv.tan_h = cv.tan_v * 960.0 / 540.0;
			Binned T, B;
			bin(P, cv, 32, T);
			bin(P, cv, 32, B, 4096, false);
			e_tight += T.list.size(); e_box += B.list.size();
			CHECK(T.tubes.size() <= B.tubes.size(), "tight tiles: more tubes than the box listed");
			// every pixel where a tube adds something visible: its tile lists that tube
			std::vector<std::vector<char>> has(size_t(T.tiles_x * T.tiles_y), std::vector<char>(T.tubes.size(), 0));
			for (int ti = 0; ti < T.tiles_x * T.tiles_y; ti++)
				for (uint32_t k = 0; k < T.range[size_t(2 * ti + 1)]; k++) {
					const uint32_t e = T.list[T.range[size_t(2 * ti)] + k];
					if (!(e & 0x80000000u)) has[size_t(ti)][e] = 1;
				}
			for (size_t i = 0; i < T.tubes.size(); i += 3) {
				const GTube& g = T.tubes[i];
				const V3 a(g.a[0], g.a[1], g.a[2]), b(g.b[0], g.b[1], g.b[2]);
				const double vis = std::max({double(g.rho), double(g.em[0]), double(g.em[1]), double(g.em[2])});
				for (int py = 4; py < cv.H; py += 8)
					for (int px = 4; px < cv.W; px += 8) {
						const double nx = (px + 0.5) / cv.W * 2 - 1, ny = 1 - (py + 0.5) / cv.H * 2;
						const V3 d = norm(cv.fwd + cv.right * (nx * cv.tan_h) + cv.up * (ny * cv.tan_v));
						const double v = tube_integral(V3(), d, a, b, g.s, 1e7, nullptr, g.p0, g.p1) * vis;
						if (v < 1e-3) continue;
						checked++;
						if (!has[size_t((py / 32) * T.tiles_x + px / 32)][i]) { lost++; worst = std::max(worst, v); }
					}
			}
		}
		CHECK(checked > 1000 && lost == 0, "tight tiles: %d of %d visible tube pixels are in a tile that does not list the tube (worst %.4f)", lost, checked, worst);
		CHECK(e_tight < e_box, "tight tiles list no fewer entries (%zu vs %zu)", e_tight, e_box);
		std::printf("tight tiles: %zu tile entries where the boxes gave %zu; %d visible tube pixels checked, none lost\n", e_tight, e_box, checked);
	}
	// smoke layering cannot be hijacked (lead 2026-12-02: sharp flecks inside the cloud): a contribution that adds next
	// to nothing changes next to nothing, however far in front of the smoke it is
	{
		KBuf a(6, 1.0), b(6, 1.0);
		for (KBuf* k : {&a, &b}) { k->add(2.0, 600.0, 0.5, V3(0.8, 0.8, 0.8)); k->add(2.0, 601.0, 0.5, V3(0.6, 0.6, 0.6)); }
		b.add(1e-6, 540.0, 3.0, V3(0.02, 0.02, 0.02));
		CHECK(len(a.colour() - b.colour()) < 1e-3, "layering: a wisp of nothing far in front changed the smoke's colour by %.4f", len(a.colour() - b.colour()));
	}
	// the roll tails off (lead 2026-12-02: "that rolling and billowing should tail off as the effect progresses"), and
	// smoke trails carry the billows' bulges, unbroken from one segment to the next
	{
		ShotIn si = in; si.weapon = "SA2V755"; si.kg = 196; si.seed = 42;
		Shot S = simulate(si, cfg);
		auto churn = [&](double age) { double c = -1; for (auto& b : primitives(S, age, cfg, 0).blobs) if (b.seed >= 0) c = b.churn; return c; };
		const double c1 = churn(1.0), c2 = churn(2.0), c9 = churn(9.0), c10 = churn(10.0);
		CHECK(c1 > 0 && c2 > c1 && c10 >= c9 && (c10 - c9) < 0.35 * (c2 - c1), "the billows' roll does not tail off (%.3f %.3f .. %.3f %.3f)", c1, c2, c9, c10);
		Prims P = primitives(S, 2.0, cfg, 0);
		int bulged = 0, joined = 0;
		std::vector<double> miss;
		for (size_t i = 0; i + 1 < P.tubes.size(); i++) {
			const Tube& A = P.tubes[i]; const Tube& B = P.tubes[i + 1];
			bulged += A.nk > 0;
			if (!(A.nk > 0 && B.nk == A.nk && A.jb > 0 && B.ja == A.jb && len(A.b - B.a) < 1e-6)) continue;
			// at the joint both segments look the noise up at the same place: tube_erosion's along coordinate, A's at its
			// end b (no.y) = B's at its end a (no.x) (each kept under 8192 by a multiple of it), and the same roll (no.z).
			// (Before 2026-12-18 these tubes carried a 3-D offset from an older lookup, which tube_erosion read as along /
			// roll: up to ~60 texels in one short segment, "tiger striping" on the burst's streamers)
			double da = std::fabs(A.no.y - B.no.x);
			da = std::fabs(da - 8192.0 * std::round(da / 8192.0));
			miss.push_back(std::max(da, std::fabs(A.no.z - B.no.z)));
			joined++;
		}
		std::sort(miss.begin(), miss.end());
		const double worst = miss.empty() ? 99 : miss[miss.size() / 2];
		CHECK(bulged > 20 && joined > 20 && worst < 4.0, "trail bulges: %d trail tubes with bulges, %d joints, typical mismatch %.2f texels (a bulge is 16)", bulged, joined, worst);
		std::printf("roll: %.2f rad in the first 2 s, %.3f rad in the tenth; trail bulges on %d tubes, typical mismatch at %d joints %.2f texels\n", c2, c10 - c9, bulged, joined, worst);
	}

	// trail joints (the project lead 2026-12-02: "hard lines through the streamers", the glow behind the hot point
	// "steps instead of being a gradient"): a trail's segments cross-fade into each other. Their weights add up to one
	// along the chain (no smoke added or lost); across a joint the trail's smoke changes smoothly (its glow goes
	// through the same weights); with trail_blend 0 the hard cuts are back
	{
		// a straight chain of unlike tubes, seen side-on: with every joint the same width the summed weights are one
		auto weight_sum = [](double x, double j) {
			double sum = 0;
			const double xs[5] = {0, 4, 7, 15, 18};
			for (int i = 0; i < 4; i++) {
				const V3 a(xs[i], 0, 50), b(xs[i + 1], 0, 50);
				sum += tube_integral(V3(), norm(V3(x, 0, 50)), a, b, 1.0, 1e7, nullptr, i > 0 ? j : 0, i < 3 ? j : 0);
			}
			return sum;
		};
		double dev = 0;
		const double ref = tube_integral(V3(), norm(V3(9, 0, 50)), V3(0, 0, 50), V3(18, 0, 50), 1.0, 1e7);
		for (double x = 3; x <= 15; x += 0.25) dev = std::max(dev, std::fabs(weight_sum(x, 1.2) / tube_integral(V3(), norm(V3(x, 0, 50)), V3(-40, 0, 50), V3(60, 0, 50), 1.0, 1e7) - 1.0));
		CHECK(ref > 1.0 && dev < 0.02, "trail joints: the segments' weights do not add up to one along the chain (off by %.3f)", dev);

		Shot S = simulate([] { ShotIn i; i.weapon = "SA2V755"; i.kg = 196; i.vel = V3(700, 0, 0); i.seed = 42; return i; }(), cfg);
		Json hard = cfg;
		hard.obj["trail_blend"].type = Json::Num; hard.obj["trail_blend"].num = 0;
		// the steepest change of smoke along the trails' axes relative to the trail's own level: walk each joint from 1.5 m before to 1.5 m after it in 5 cm steps, looking square on to the trail there
		auto steepest = [&](const Json& c, int& joints) {
			Prims P = primitives(S, 1.2, c);
			double worst = 0;
			joints = 0;
			for (size_t i = 0; i + 1 < P.tubes.size(); i++) {
				const Tube& A = P.tubes[i]; const Tube& Bt = P.tubes[i + 1];
				if (A.rho <= 0 || Bt.rho <= 0 || len(A.b - Bt.a) > 1e-9) continue;   // consecutive segments of one trail
				if (c["trail_blend"].d(0.5) > 0) CHECK(A.jb > 0 && A.jb == Bt.ja, "a trail joint without a shared width (%.3f / %.3f)", A.jb, Bt.ja);
				else CHECK(A.jb == 0 && Bt.ja == 0, "trail_blend 0 must leave hard cuts");
				if (len(A.b - A.a) < 3 || len(Bt.b - Bt.a) < 3) continue;
				const V3 u = norm(Bt.b - A.a), side = norm(cross(u, V3(0.3, 1, 0.2)));
				const V3 eye = A.b + side * 300.0;
				Prims two;
				two.tubes = {A, Bt};
				// (trail_blend 0: a 1 mm joint - a hard cut; a width of 0 would be a free end, which fades over the radius)
				if (c["trail_blend"].d(0.5) <= 0) { two.tubes[0].jb = 1e-3; two.tubes[1].ja = 1e-3; }
				double prev_t = -1, top_t = 1e-9, st = 0;
				for (double x = -1.5; x <= 1.5; x += 0.05) {
					Shaded sh = shade(eye, norm(A.b + u * x - eye), 1e7, two);
					const double t = -std::log(std::max(sh.trans, 1e-12));
					if (prev_t >= 0) st = std::max(st, std::fabs(t - prev_t));
					prev_t = t; top_t = std::max(top_t, t);
				}
				worst = std::max(worst, st / top_t);
				joints++;
			}
			return worst;
		};
		int nb = 0, nh = 0;
		const double soft = steepest(cfg, nb), cut = steepest(hard, nh);
		CHECK(nb > 20 && nb == nh, "trail joints: too few joints to judge (%d / %d)", nb, nh);
		CHECK(soft < 0.12 && cut > 2.5 * soft, "trail joints: a step across a joint (steepest 5 cm change %.3f of the trail's smoke; hard cuts %.3f)", soft, cut);
		std::printf("trail joints: weights within %.3f of one; steepest 5 cm step across %d joints %.3f of the trail (hard cuts: %.3f)\n", dev, nb, soft, cut);
	}

	// the SA-2's runaway motor (lead 2026-11-28): only while its motor still burns, never with no launch time, and the
	// rest of the burst is the same with or without it; the path corkscrews irregularly (no clean helix), stays finite
	{
		auto sa2 = [&](double flight, int runaway, uint64_t seed) {
			ShotIn in; in.weapon = "SA2V755"; in.kg = 196; in.pos = V3(0, 6000, 0); in.vel = V3(650, 80, 0); in.seed = seed;
			in.flight_s = flight; in.runaway = runaway;
			return simulate(in, cfg);
		};
		auto motor = [](const Shot& S) -> const Piece* { for (auto& p : S.pieces) if (p.kind == Piece::Motor) return &p; return nullptr; };
		const double end = cfg["missiles"]["SA-2"]["runaway"]["motor_end_s"].d();
		CHECK(end > 5, "SA-2 runaway: motor_end_s missing");
		CHECK(motor(sa2(12, 1, 5)), "forced runaway with the motor burning: no motor piece");
		CHECK(!motor(sa2(end + 1, 1, 5)), "runaway after the motor burnt out");
		CHECK(!motor(sa2(end - 0.2, 1, 5)), "runaway with only 0.2 s of burn left (min_left_s)");
		CHECK(!motor(sa2(-1, 1, 5)), "runaway with no launch time (multiplayer / missile already flying)");
		CHECK(!motor(sa2(12, 0, 5)), "runaway although switched off for this shot");
		{   // other missiles never; a burst's other pieces are untouched by the runaway
			ShotIn in; in.weapon = "SA5B55"; in.kg = 133; in.vel = V3(900, 0, 0); in.flight_s = 5; in.runaway = 1;
			CHECK(!motor(simulate(in, cfg)), "an SA-10 grew a runaway motor (only missiles with a runaway block)");
			Shot A = sa2(12, 1, 9), B = sa2(12, 0, 9);
			CHECK(A.pieces.size() == B.pieces.size() + 1, "runaway changed the piece count beyond the motor itself");
			// compared without the motor itself: pieces added after it (hot bits) sit one place later in A
			std::vector<const Piece*> ao;
			for (auto& p : A.pieces) if (p.kind != Piece::Motor) ao.push_back(&p);
			bool same = ao.size() == B.pieces.size();
			for (size_t i = 0; i < B.pieces.size() && same; i++) same = len(ao[i]->p.back() - B.pieces[i].p.back()) == 0;
			CHECK(same, "the runaway changed other pieces of the burst (its own random stream)");
		}
		int n_run = 0;
		for (uint64_t sd = 1; sd <= 400; sd++) n_run += motor(sa2(12, -1, sd)) != nullptr;
		const double ch = cfg["missiles"]["SA-2"]["runaway"]["chance"].d();
		CHECK(std::fabs(n_run / 400.0 - ch) < 0.08, "runaway by chance: %d of 400, chance %.2f", n_run, ch);
		// the path: keeps going past the burst, curls (sideways deviation from a straight line), irregular turn rate,
		// finite; the burst stays within the shot's bounds and its primitives are sane while the flame burns
		double worst_rate_cv = 1e9, max_dev_min = 1e9, past_min = 1e9;
		bool finite = true, inside = true;
		for (uint64_t sd = 1; sd <= 20; sd++) {
			Shot S = sa2(12, 1, sd);
			const Piece* m = motor(S);
			if (!m) { CHECK(false, "seed %llu: no motor", (unsigned long long)sd); continue; }
			for (auto& p : m->p) finite &= std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && len(p - S.p0) < 2e4;
			double past = -1e9;   // at some point well past the blast site (it may loop back: a thrashing motor)
			for (auto& p : m->p) past = std::max(past, dot(p - S.p0, S.axis));
			past_min = std::min(past_min, past);
			double dev = 0;
			const V3 a = m->p.front(), b = m->p.back(), u = norm(b - a);
			for (auto& p : m->p) { V3 w = p - a; dev = std::max(dev, len(w - u * dot(w, u))); }
			max_dev_min = std::min(max_dev_min, dev);
			std::vector<double> rate;   // turn rate (rad/s) over 0.25 s windows
			for (size_t i = 15; i + 15 < m->p.size(); i += 15) {
				V3 d0 = norm(m->p[i] - m->p[i - 15]), d1 = norm(m->p[i + 15] - m->p[i]);
				rate.push_back(std::acos(std::clamp(dot(d0, d1), -1.0, 1.0)) / 0.25);
			}
			double mu = 0, var = 0;
			for (double r : rate) mu += r / rate.size();
			for (double r : rate) var += (r - mu) * (r - mu) / rate.size();
			worst_rate_cv = std::min(worst_rate_cv, std::sqrt(var) / std::max(mu, 1e-9));
			for (double age : {0.5, 3.0, std::min(m->burn, 6.0)}) {
				V3 lo, hi; shot_bounds(S, age, lo, hi);
				V3 h = m->at(std::min(age, m->burn));
				inside &= h.x > lo.x && h.y > lo.y && h.z > lo.z && h.x < hi.x && h.y < hi.y && h.z < hi.z;
				Prims P = primitives(S, age, cfg);
				for (auto& t : P.tubes) finite &= std::isfinite(t.s) && std::isfinite(t.rho) && std::isfinite(t.em.x) && std::isfinite(t.a.x) && std::isfinite(t.b.x);
			}
		}
		CHECK(finite, "runaway motor: non-finite or runaway (> 20 km) position / primitive");
		CHECK(inside, "runaway motor outside the shot's bounds (would be culled off screen)");
		// 150 m: ~5 radii of an SA-2's burst cloud (ball ~30 m). A thrashing motor sheds speed fast (that keeps its loops
		// tight), so the worst of 20 carries ~200 m before it loops back; most go much further
		CHECK(past_min > 150, "runaway motor never got past the blast site (%.0f m along the path at worst)", past_min);
		CHECK(max_dev_min > 20, "runaway motor flies nearly straight (%.0f m off a straight line at least)", max_dev_min);
		CHECK(worst_rate_cv > 0.25, "runaway corkscrew too regular (turn-rate variation %.2f): a clean helix", worst_rate_cv);
		std::printf("runaway motor: %d/400 by chance (%.2f), >= %.0f m past the burst, >= %.0f m off straight, turn-rate variation >= %.2f\n",
		            n_run, ch, past_min, max_dev_min, worst_rate_cv);
	}

	// pieces that come down on the ground (the project lead 2026-12-01): every glowing piece ends where it first meets
	// the ground from above, with a small impact there; unknown ground = exactly the burst as before
	{
		CHECK(cfg["ground_impact"].type == Json::Obj, "impacts.json: ground_impact block missing");
		auto low = [&](uint64_t seed, double gy, bool with_ground) {
			ShotIn in; in.weapon = "SA5B55"; in.kg = 133; in.pos = V3(0, gy + 150, 0); in.vel = V3(900, -250, 0); in.seed = seed;
			if (with_ground) { in.ground.n = 1; in.ground.h = {gy}; in.ground.cx = 0; in.ground.cz = 0; }
			return simulate(in, cfg);
		};
		int n_hits = 0, n_shots_hit = 0;
		bool under = false, at_ground = true, same = true, prims_ok = true, inside = true, sane_cut = true;
		const size_t cap = size_t(cfg["ground_impact"]["max_per_shot"].d());
		for (uint64_t sd = 1; sd <= 10; sd++) {
			Shot A = low(sd, 1000, true), B = low(sd, 1000, false);
			CHECK(B.hits.empty(), "ground impacts with no ground known");
			CHECK(A.pieces.size() == B.pieces.size(), "the ground changed the piece count");
			CHECK(A.hits.size() <= cap, "%zu impacts, more than max_per_shot %zu", A.hits.size(), cap);
			n_hits += int(A.hits.size()); n_shots_hit += !A.hits.empty();
			for (size_t i = 0; i < A.pieces.size(); i++) {
				const Piece& a = A.pieces[i], &b = B.pieces[i];
				for (auto& p : a.p) under |= p.y < 1000 - 1e-3;   // nothing flies on underground
				// the path is the same up to the ground (the cut keeps every sample above it, then the crossing point)
				for (size_t k = 0; k + 1 < a.p.size() && same; k++) same = len(a.p[k] - b.p[k]) == 0;
				if (a.p.size() < b.p.size()) {
					const double end = (a.kind == Piece::Spark || a.kind == Piece::Rod) ? a.life : a.glow_t();   // (an ember tail flies on past its burn)
					sane_cut &= std::fabs(a.p.back().y - 1000) < 1e-6 && end == double(a.t.back()) && a.t.size() == a.p.size() &&
					            (a.ph.empty() || a.ph.size() == a.p.size());
				}
			}
			for (auto& h : A.hits) at_ground &= std::fabs(h.p.y - 1000) < 1e-6 && h.r > 0 && h.life > 0;
			for (auto& h : A.hits) {
				for (double da : {0.01, 0.2, 1.0, 0.95 * h.life}) {
					const double age = h.t + da;
					Prims P = primitives(A, age, cfg);
					bool dust = false;
					for (auto& b : P.blobs) {
						prims_ok &= std::isfinite(b.rho) && std::isfinite(b.c.x) && std::isfinite(b.em.x) && b.rho >= 0;
						dust |= b.rho > 0 && b.c.y > 1000 && b.c.y < 1000 + 20 * h.r + 30 && std::fabs(b.c.x - h.p.x) < 6 * h.r + 50;
					}
					prims_ok &= dust;
					V3 lo, hi;
					shot_bounds(A, age, lo, hi);
					inside &= h.p.x >= lo.x && h.p.x <= hi.x && h.p.y >= lo.y && h.p.y <= hi.y && h.p.z >= lo.z && h.p.z <= hi.z;
				}
			}
			CHECK(A.life_max >= B.life_max - 1e-9 || !A.hits.empty(), "life_max shrank");
		}
		CHECK(!under, "a piece flew on below the ground");
		CHECK(n_shots_hit == 10 && n_hits >= 20, "an SA-10 150 m above the ground, diving: %d impacts over %d of 10 shots", n_hits, n_shots_hit);
		CHECK(at_ground, "an impact not on the ground, or with no size / life");
		CHECK(same, "the ground changed a piece's path above it (its own random stream)");
		CHECK(sane_cut, "a cut path: its end is not the crossing point, or its samples / life disagree");
		CHECK(prims_ok, "an impact draws no dust puff near the ground, or a non-finite one");
		CHECK(inside, "an impact outside the shot's bounds (would be culled off screen)");
		{   // high above the ground: nothing reaches it, the burst is exactly as before
			ShotIn in; in.weapon = "AIM_120C"; in.kg = 22; in.pos = V3(0, 8000, 0); in.vel = V3(900, 0, 0); in.seed = 3;
			Shot B = simulate(in, cfg);
			in.ground.n = 1; in.ground.h = {0};
			Shot A = simulate(in, cfg);
			bool eq = A.hits.empty() && A.pieces.size() == B.pieces.size() && A.life_max == B.life_max;
			for (size_t i = 0; i < A.pieces.size() && eq; i++) eq = A.pieces[i].p.size() == B.pieces[i].p.size();
			CHECK(eq, "an AIM-120 8 km up: the ground changed the burst");
		}
		{   // the runaway motor striking the ground: its trail cut points and flame directions stay consistent
			int struck = 0;
			for (uint64_t sd = 1; sd <= 10; sd++) {
				ShotIn in; in.weapon = "SA2V755"; in.kg = 196; in.pos = V3(0, 300, 0); in.vel = V3(650, -60, 0); in.seed = sd;
				in.flight_s = 12; in.runaway = 1; in.ground.n = 1; in.ground.h = {0};
				Shot S = simulate(in, cfg);
				for (auto& p : S.pieces)
					if (p.kind == Piece::Motor) {
						const bool ok = !p.cut.empty() && p.cut.back() == p.p.size() - 1 && p.ax.size() == p.p.size() && p.burn == double(p.t.back());
						CHECK(ok || p.p.back().y > 1e-6, "seed %llu: runaway motor cut at the ground inconsistently", (unsigned long long)sd);
						struck += p.p.back().y < 1e-6;
						for (double age = 0; age < S.life_max; age += 0.37) { Prims P = primitives(S, age, cfg); (void)P; }
					}
			}
			CHECK(struck >= 3, "a runaway motor 300 m up, diving: struck the ground in only %d of 10", struck);
		}
		{   // the hook's ground block: parsed, centred on the burst, bilinear between the grid points; junk = no ground
			ShotIn e; double t; unsigned long long sq;
			CHECK(parse_event_line("7 1.000 100.00 500.00 -200.00 1.00 -1.00 0.00 20.00 0 SA5B55 0.00 0.00 -1.00 g 400.0 3 "
			                       "0 0 0 10 10 10 20 20 20 0", e, t, sq) && e.ground.known() && e.ground.n == 3 && !e.ground.water,
			      "event line with a ground block not parsed");
			CHECK(std::fabs(e.ground.at(100, -200) - 10) < 1e-9 && std::fabs(e.ground.at(300, -200) - 15) < 1e-9 &&
			      std::fabs(e.ground.at(100 + 5000, 0) - 20) < 1e-9 && std::fabs(e.ground.at(100 - 5000, 0) - 0) < 1e-9,
			      "ground grid: centre %.2f, half-way %.2f, past the edges", e.ground.at(100, -200), e.ground.at(300, -200));
			CHECK(parse_event_line("7 1.000 0 5 0 1 -1 0 20 0 X 0 0 -1 g 0 1 2.5 1", e, t, sq) && e.ground.known() && e.ground.water &&
			      e.ground.at(1e4, 1e4) == 2.5, "a one-point ground block over water");
			CHECK(parse_event_line("7 1.000 0 5 0 1 -1 0 20 0 X 0 0 -1 g 400 3 1 2", e, t, sq) && !e.ground.known(), "a short ground block must leave the ground unknown");
			CHECK(parse_event_line("7 1.000 0 5 0 1 -1 0 20 0 X 0 0 -1", e, t, sq) && !e.ground.known(), "no ground block: ground unknown");
			Cam c{};
			CHECK(parse_cam_packet("MFXC1 3 1 0 2000 0 1 0 0 0 1 0 0 0 1 123.5", c, sq) && c.has_ground && c.ground == 123.5, "camera packet's ground");
			CHECK(parse_cam_packet("MFXC1 3 1 0 2000 0 1 0 0 0 1 0 0 0 1", c, sq) && !c.has_ground, "camera packet with no ground");
		}
		{   // a burst over a shoreline (lead 2026-12-02: splashes on the land were water): each splash by where it struck
			ShotIn in; in.weapon = "SA5B55"; in.kg = 133; in.pos = V3(-75, 60, 0); in.vel = V3(0, -60, 400); in.seed = 4;   // on the coast (water_at's 0.5 line)
			in.ground.n = 9; in.ground.step = 150; in.ground.h.assign(81, 0.0); in.ground.wm.resize(81);
			for (int i = 0; i < 9; i++) for (int j = 0; j < 9; j++) in.ground.wm[i * 9 + j] = (i - 4) * 150 < 0;   // sea at x < 0
			in.ground.water = false;   // the centre's flag alone would make every splash dust
			Shot S = simulate(in, cfg);
			int wet = 0, dry = 0, wrong = 0;
			for (auto& h : S.hits) { (h.water ? wet : dry)++; if (h.water != in.ground.water_at(h.p.x, h.p.z)) wrong++; }
			CHECK(wet > 3 && dry > 3 && wrong == 0, "shoreline burst: %d water splashes, %d dust, %d on the wrong side", wet, dry, wrong);
			const Json& gi = cfg["ground_impact"];
			const V3 wa(gi["water_albedo"][0].d(), gi["water_albedo"][1].d(), gi["water_albedo"][2].d());
			const V3 da(gi["dust_albedo"][0].d(), gi["dust_albedo"][1].d(), gi["dust_albedo"][2].d());
			int bw = 0, bd = 0;
			for (double age = 0; age < 3; age += 0.1) {
				Prims P = primitives(S, age, cfg, 0);
				for (auto& b : P.blobs) { if (len(b.alb - wa) < 1e-9) bw++; if (len(b.alb - da) < 1e-9) bd++; }
			}
			CHECK(bw > 0 && bd > 0, "shoreline burst draws %d water and %d dust puffs: both kinds expected", bw, bd);
			ShotIn::Ground g;
			CHECK(parse_ground("g 150 3 0 0 0 0 0 0 0 0 0 1 m 01010", g) && g.known() && g.water && g.wm.empty(),
			      "a short water mask must leave the centre flag alone in charge");
			CHECK(parse_ground("g 150 3 0 0 0 0 0 0 0 0 0 0 m 111000000", g) && g.wm.size() == 9 && !g.water && g.water_at(-150, 0) && !g.water_at(150, 0),
			      "a 3 x 3 water mask (x-major) decoded wrong");
		}
		{   // splash puffs keep their colour-cache slot for life (lead 2026-12-02: small water splashes looked like dirt -
			// a splash starting or settling shifted the others' slots onto other puffs' cached colours, e.g. the flash's black)
			ShotIn in; in.weapon = "SA5B55"; in.kg = 133; in.pos = V3(0, 80, 0); in.vel = V3(400, -50, 0); in.seed = 11;
			in.ground.n = 1; in.ground.h = {0}; in.ground.water = true;
			Shot S = simulate(in, cfg);
			const Json& wj = cfg["ground_impact"]["water_albedo"];
			const V3 wa(wj[0].d(), wj[1].d(), wj[2].d());
			std::map<uint32_t, V3> first;   // slot -> where its puff was first seen (less the wind drift)
			int moved = 0, drawn = 0;
			for (double age = 0; age < S.life_max; age += 0.01) {
				Prims P = primitives(S, age, cfg, 0);
				for (auto& b : P.blobs) {
					if (len(b.alb - wa) > 1e-9 || b.seed >= 0) continue;   // the small (smooth) splashes; a big one's billows spread
					drawn++;
					const V3 at = b.c - S.in.wind * age;
					auto it = first.find(b.slot);
					if (it == first.end()) first[b.slot] = at;
					else if (std::fabs(it->second.x - at.x) + std::fabs(it->second.z - at.z) > 0.5) moved++;
				}
			}
			CHECK(drawn > 100 && moved == 0, "small splash puffs: %d draws, %d took another puff's slot", drawn, moved);
		}
		std::printf("ground impacts: %d over 10 low SA-10 bursts (cap %zu each)\n", n_hits, cap);
	}

	if (fails) std::printf("%d FAILED\n", fails);
	else std::printf("impacts OK (tube %.2f%%, blob %.3f%%)\n", worst_t * 100, worst_b * 100);
	return fails ? 1 : 0;
}
