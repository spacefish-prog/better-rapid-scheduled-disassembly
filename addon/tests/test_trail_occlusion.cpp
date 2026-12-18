// Native tests of addon/src/trail_occlusion.hpp: cloud occlusion along a trail (probe points pinned to the trail's
// samples, each piece of smoke dimmed by its own stretch's cloud). Build + run: addon/build.sh test
#include "../src/trail_occlusion.hpp"

#include <cstdio>
#include <fstream>
#include <set>
#include <sstream>

using namespace mfx;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

// a missile climbing straight up from the origin at 300 m/s, a sample every 0.05 s (15 m), laid up to time `now`
static LiveTrail climb(double now, double from_t = 0)
{
	LiveTrail T;
	T.missile = true;
	uint64_t n = 0;
	for (double t = from_t; t <= now + 1e-9; t += 0.05) {
		TrailSample q{};
		q.t = t; q.p = V3(0, 300.0 * t, 0); q.v = V3(0, 300, 0); q.n = n++; q.op = 1.0;
		T.s.push_back(q);
	}
	T.next_n = n;
	T.head_t = now; T.head_p = V3(0, 300.0 * now, 0); T.op_now = 1.0;
	return T;
}

// a camera 8 km north of the climb, at 1 km, looking south (x north, y up, z east)
static CamView cam()
{
	CamView cv;
	cv.pos = V3(8000, 1000, 0); cv.fwd = V3(-1, 0, 0); cv.up = V3(0, 1, 0); cv.right = V3(0, 0, -1);
	cv.tan_h = std::tan(0.5 * 1.2); cv.tan_v = cv.tan_h * 1080.0 / 1920.0; cv.near_m = 0.1; cv.W = 1920; cv.H = 1080;
	return cv;
}

int main()
{
	const DamageCfg dc{Json()};   // (no config: defaults; no drift: carry_s and rise do move the samples a little, the same for every frame below)
	const CamView cv = cam();

	{   // anchors: a handful, spaced on the screen, pinned to sample numbers, the head last
		LiveTrail T = climb(10.0);
		auto A = trail_probe_anchors(T, 10.0, dc, cv, 40, 10);
		CHECK(A.size() >= 4 && A.size() <= 11, "anchor count %zu", A.size());
		CHECK(!A.empty() && A.back().seg == TRAIL_HEAD_SEG, "the head's probe comes last");
		CHECK(T.probe_stride >= 1 && (T.probe_stride & (T.probe_stride - 1)) == 0, "stride %u not a power of two", T.probe_stride);
		for (size_t i = 0; i + 1 < A.size(); i++) CHECK((A[i].seg - 1) % T.probe_stride == 0, "anchor %zu off the stride", i);
		// on the screen, neighbours are about the spacing apart or more
		double px = 0, py = 0, z = 0, minsep = 1e30;
		for (size_t i = 0; i + 1 < A.size(); i++) {
			double sx, sy;
			CHECK(screen_of(cv, A[i].p, sx, sy, z), "anchor %zu behind the camera", i);
			if (i) minsep = std::min(minsep, std::hypot(sx - px, sy - py));
			px = sx; py = sy;
		}
		CHECK(minsep >= 20, "anchors only %.1f px apart", minsep);

		// the trail grows a little and the camera holds: the same points (the readings stay where they were taken)
		const uint32_t s0 = T.probe_stride;
		std::set<uint64_t> before;
		for (auto& a : A) if (a.seg != TRAIL_HEAD_SEG) before.insert(a.seg);
		LiveTrail T2 = climb(10.5);
		T2.probe_stride = s0;
		auto A2 = trail_probe_anchors(T2, 10.5, dc, cv, 40, 10);
		CHECK(T2.probe_stride == s0, "stride flipped %u -> %u on a small change", s0, T2.probe_stride);
		size_t kept = 0;
		for (auto& a : A2) kept += before.count(a.seg);
		CHECK(kept == before.size(), "only %zu of %zu points kept", kept, before.size());
		// a wanted spacing that puts the ideal stride a little past the current one (32 -> ~42): no flip to a new set yet
		LiveTrail T3 = climb(10.5);
		T3.probe_stride = s0;
		trail_probe_anchors(T3, 10.5, dc, cv, 95, 10);
		CHECK(T3.probe_stride == s0, "stride flipped %u -> %u inside the hysteresis", s0, T3.probe_stride);
		// much further away (shorter on the screen): the stride doubles at least, and the points kept are a subset
		CamView far = cv; far.pos = V3(60000, 1000, 0);
		auto A3 = trail_probe_anchors(T2, 10.5, dc, far, 40, 10);
		CHECK(T2.probe_stride > s0, "stride %u did not grow far away", T2.probe_stride);
		for (auto& a : A3) if (a.seg != TRAIL_HEAD_SEG) CHECK(before.count(a.seg) || (a.seg - 1) % s0 == 0, "far anchor not on the old grid");
	}
	{   // the points reach the trail's far end however it grew, and a finished trail keeps one at its last smoke (the
		// project lead 2026-12-18: hidden in the cloud while the missile flew, shown again at burnout)
		LiveTrail young = climb(3.0);
		trail_probe_anchors(young, 3.0, dc, cv, 40, 10);
		LiveTrail T = climb(11.5);
		T.probe_stride = 16;   // (kept from when it was young: on the box, an SA-10's 230 samples at every 16th - points to sample 144)
		CHECK(young.probe_stride >= 1, "young stride");
		auto A = trail_probe_anchors(T, 11.5, dc, cv, 40, 10);
		uint64_t top = 0;
		for (auto& a : A) if (a.seg != TRAIL_HEAD_SEG) top = std::max(top, a.seg - 1);
		CHECK(double(top) >= 0.85 * double(T.s.back().n), "points stop at sample %llu of %llu (stride %u)", (unsigned long long)top, (unsigned long long)T.s.back().n, T.probe_stride);
		T.ended = true;
		auto E = trail_probe_anchors(T, 11.5, dc, cv, 40, 10);
		CHECK(!E.empty() && E.back().seg == T.s.back().n + 1, "an ended trail's last smoke has no point");
		for (auto& a : E) CHECK(a.seg != TRAIL_HEAD_SEG, "an ended trail keeps the missile's point");
	}
	{   // more points at the cloud's edge: only between neighbours whose readings jump, on the finer grid, capped
		LiveTrail T = climb(10.0);
		auto A = trail_probe_anchors(T, 10.0, dc, cv, 40, 10);
		const uint32_t st = T.probe_stride;
		std::vector<uint64_t> base;
		for (auto& a : A) if (a.seg != TRAIL_HEAD_SEG) base.push_back(a.seg);
		CHECK(base.size() >= 4 && st >= 4, "base points %zu stride %u", base.size(), st);
		const uint64_t edge = base[base.size() / 2];   // clear up to here, behind cloud after
		auto T_of = [&](uint64_t seg) { return seg == TRAIL_HEAD_SEG ? 0.0 : (seg <= edge ? 1.0 : 0.0); };
		auto R = A;
		trail_refine(T, 10.0, dc, R, T_of, 0.25, 4, 12);
		size_t added = R.size() - A.size();
		CHECK(added == 3, "points added at the edge: %zu", added);
		for (size_t i = 1; i < R.size(); i++) if (R[i].seg != TRAIL_HEAD_SEG && R[i - 1].seg != TRAIL_HEAD_SEG) CHECK(R[i].seg > R[i - 1].seg, "points out of order");
		for (auto& a : R) if (a.seg != TRAIL_HEAD_SEG) CHECK((a.seg - 1) % (st / 4) == 0, "edge point off the fine grid");
		auto R2 = A;
		trail_refine(T, 10.0, dc, R2, [](uint64_t) { return 1.0; }, 0.25, 4, 12);
		CHECK(R2.size() == A.size(), "points added with no edge");
		auto R3 = A;
		trail_refine(T, 10.0, dc, R3, T_of, 0.25, 4, 1);
		CHECK(R3.size() == A.size() + 1, "cap not kept");
	}
	{   // the launch view: smoke laid while the game's own trail is drawn gets no probe
		LiveTrail T = climb(10.0);
		T.handoff = true; T.stock_end_t = 3.0; T.stock_blend_s = 0.5;
		auto A = trail_probe_anchors(T, 10.0, dc, cv, 40, 10);
		for (auto& a : A) if (a.seg != TRAIL_HEAD_SEG) CHECK(T.s[a.seg - 1].t >= 2.5, "probe on the game's own trail (t %.2f)", T.s[a.seg - 1].t);
		// an ended trail has no head point; nothing on screen: no points
		T.ended = true;
		auto Ae = trail_probe_anchors(T, 10.0, dc, cv, 40, 10);
		CHECK(Ae.empty() || Ae.back().seg != TRAIL_HEAD_SEG, "an ended trail's head probed");
		CamView back = cv; back.fwd = V3(1, 0, 0); back.right = V3(0, 0, 1);
		CHECK(trail_probe_anchors(T, 10.0, dc, back, 40, 10).empty(), "points behind the camera");
	}
	{   // interpolation: under the deck clear, above it behind all of it, in between a gradient
		std::vector<AnchorT> A = {{V3(0, 0, 0), 1.0}, {V3(0, 1000, 0), 1.0}, {V3(0, 2000, 0), 0.0}, {V3(0, 3000, 0), 0.0}};
		CHECK(std::abs(trail_T_at(A, V3(0, 500, 0)) - 1.0) < 1e-9, "below the deck dimmed");
		// in the deck the cloud's depth runs straight between the readings: half way to a point behind all of it (read
		// 0, taken as 1e-3) the smoke is mostly hidden, not half seen
		const double geo_mid = std::exp(0.5 * std::log(1e-3)), geo_07 = std::exp(0.7 * std::log(1e-3));
		CHECK(std::abs(trail_T_at(A, V3(5, 1500, 0)) - geo_mid) < 1e-6, "in the deck %.4f (want %.4f)", trail_T_at(A, V3(5, 1500, 0)), geo_mid);
		CHECK(std::abs(trail_T_at(A, V3(5, 1500, 0), false) - 0.5) < 1e-6, "straight (the sun's share) %.3f", trail_T_at(A, V3(5, 1500, 0), false));
		{ const std::vector<AnchorT> B = {{V3(0, 0, 0), 0.8}, {V3(0, 100, 0), 0.2}};
		  CHECK(std::abs(trail_T_at(B, V3(0, 50, 0)) - std::sqrt(0.8 * 0.2)) < 1e-9, "depth between two readings: %.4f", trail_T_at(B, V3(0, 50, 0))); }
		CHECK(std::abs(trail_T_at(A, V3(0, 2600, 0))) < 1e-9, "above the deck shows");
		CHECK(std::abs(trail_T_at(A, V3(0, 3500, 0))) < 1e-9, "past the last point: its reading");
		CHECK(std::abs(trail_T_at({{V3(0, 0, 0), 0.3}}, V3(0, 9e3, 0)) - 0.3) < 1e-9, "one point: its reading for all");

		Prims P;
		P.tubes.push_back({V3(0, 100, 0), V3(0, 200, 0), 1, 1.0, V3(1, 1, 1), V3(1, 1, 1)});
		P.tubes.push_back({V3(0, 2500, 0), V3(0, 2600, 0), 1, 1.0, V3(1, 1, 1), V3(1, 1, 1)});
		Blob b{}; b.c = V3(0, 1500, 0); b.rho = 1.0; b.em = V3(1, 1, 1);
		P.blobs.push_back(b);
		trail_dim(P, A);
		CHECK(P.tubes[0].rho == 1.0 && P.tubes[0].em.x == 1.0, "smoke under the deck dimmed");
		CHECK(P.tubes[1].rho == 0.0 && P.tubes[1].em.x == 0.0, "smoke above the deck still drawn (rho %.3f)", P.tubes[1].rho);
		CHECK(P.blobs[0].rho > 0.0 && P.blobs[0].rho < 0.2 && std::abs(P.blobs[0].em.x - geo_mid) < 1e-6, "smoke in the deck: rho %.3f em %.4f", P.blobs[0].rho, P.blobs[0].em.x);
		// the table-driven scale matches the formula (the blob in the deck: T 0.5)
		CHECK(std::abs(P.blobs[0].rho - cloud_rho_scale(geo_mid)) < 1e-4, "rho %.5f vs %.5f", P.blobs[0].rho, cloud_rho_scale(geo_mid));
		{   // between two table entries (T 0.3)
			Prims R; Blob c{}; c.c = V3(0, 1700, 0); c.rho = 1.0; c.em = V3(1, 1, 1); R.blobs.push_back(c);
			trail_dim(R, A);
			CHECK(std::abs(R.blobs[0].rho - cloud_rho_scale(geo_07)) < 1e-5, "rho off the table's grid: %.6f vs %.6f", R.blobs[0].rho, cloud_rho_scale(geo_07));
		}
		// the trail_dim search = trail_T_at, at points all round the trail
		for (double y = -500; y <= 3500; y += 37) {
			Prims R; Blob c{}; c.c = V3(13, y, -7); c.rho = 1.0; c.em = V3(1, 1, 1); R.blobs.push_back(c);
			trail_dim(R, A);
			CHECK(std::abs(R.blobs[0].em.x - std::min(1.0, trail_T_at(A, c.c))) < 1e-9 || trail_T_at(A, c.c) >= 0.999, "dim vs T_at at y %.0f", y);
		}
		// no readings: unchanged
		Prims Q = P; trail_dim(Q, {});
		CHECK(Q.blobs[0].rho == P.blobs[0].rho, "dimmed with no readings");
	}
	CHECK(std::abs(cloud_rho_scale(1.0) - 1.0) < 1e-12 && cloud_rho_scale(0.0) == 0.0 && cloud_rho_scale(0.5) > 0 && cloud_rho_scale(0.5) < 0.5, "rho scale");

	{   // the clouds' shadow along a trail, read at the same points: each piece lit by its own stretch's
		std::ifstream f("../config/impacts.json", std::ios::binary);
		std::stringstream ss; ss << f.rdbuf();
		Json cfg;
		CHECK(JsonParser::parse(ss.str(), cfg), "config/impacts.json does not parse (run from addon/)");
		LiveTrail T = climb(6.0);
		T.missile = false;   // (ordinary trail smoke: the config's damage_smoke)
		for (auto& q : T.s) q.sev = 0.5;
		T.head_sev = 0.5;
		auto lum = [](const V3& c) { return 0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z; };
		const std::vector<AnchorT> sun = {{V3(0, 0, 0), 1.0}, {V3(0, 800, 0), 1.0}, {V3(0, 1000, 0), 0.0}, {V3(0, 1800, 0), 0.0}};   // in the shade above 1 km
		const Prims P0 = trail_primitives(T, 6.0, cfg, 1.0, 1.0);
		const Prims P1 = trail_primitives(T, 6.0, cfg, 1.0, 1.0, TrailShade{&sun, 1.0, 0.3});
		CHECK(!P0.tubes.empty() && P0.tubes.size() == P1.tubes.size(), "trail tubes %zu / %zu", P0.tubes.size(), P1.tubes.size());
		int lo_same = 0, hi_darker = 0, lo_n = 0, hi_n = 0;
		for (size_t i = 0; i < P0.tubes.size() && i < P1.tubes.size(); i++) {
			const double y = 0.5 * (P0.tubes[i].a.y + P0.tubes[i].b.y);
			if (y < 700) { lo_n++; lo_same += std::abs(lum(P0.tubes[i].col) - lum(P1.tubes[i].col)) < 1e-9; }
			if (y > 1100) { hi_n++; hi_darker += lum(P1.tubes[i].col) < 0.8 * lum(P0.tubes[i].col); }
		}
		CHECK(lo_n > 5 && lo_same == lo_n, "smoke in the sun changed: %d of %d", lo_same, lo_n);
		CHECK(hi_n > 5 && hi_darker == hi_n, "smoke in the cloud's shadow not darker: %d of %d", hi_darker, hi_n);
		int bs = 0, bn = 0;
		for (auto& b : P1.blobs) if (b.c.y > 1100) { bn++; bs += b.sun_sh >= 0 && b.sun_sh < 0.01; }
		CHECK(bn == 0 || bs == bn, "puffs in the shadow keep it for their relights: %d of %d", bs, bn);
		// the puff lighter honours a puff's own shade, and leaves one without it as before
		Light L(cfg);
		Blob a{}; a.c = V3(0, 0, 0); a.rho = 0; a.alb = V3(0.6, 0.6, 0.6);
		for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) a.M[i][j] = i == j ? 1.0 : 0.0;
		std::vector<Blob> two = {a, a};
		two[1].sun_sh = 0.0; two[1].sky_sh = 0.7;
		light_blobs(two, L);
		std::vector<Blob> ref = {a};
		Light Ls = L; Ls.shade(0.0, 0.7);
		light_blobs(ref, Ls);
		std::vector<Blob> plain = {a};
		light_blobs(plain, L);
		CHECK(std::abs(lum(two[0].col) - lum(plain[0].col)) < 1e-12, "an unshaded puff changed");
		{   // missile smoke under a cloud's shadow, as shipped: darker the deeper the shade, and in full shade as dark against
			// its sunlit self as the game's own ground (~0.2 .. 0.35 in its picture, 2026-12-18; it was 0.87 with the
			// overcast fill light and 15% of the sun left on - the project lead: trails in deep shadow "as bright as the
			// others"); its sun by the full shadow, its sky as cloud_shadow_sky (core: cloud_shadow_ao); the bursts' light
			// has no extra display dimming
			Json m = cfg;
			Json& ml = m.obj["light"];
			for (auto& [k, v] : cfg["missile_smoke"]["light"].obj) ml.obj[k] = v;
			auto puff = [&](const Json& c, double sh) {
				Light l(c); l.shade(sh, 1.0 - 0.3 * (1.0 - sh));
				Blob w = a; w.alb = V3(0.8, 0.8, 0.8); std::vector<Blob> o = {w}; light_blobs(o, l); return lum(o[0].col);
			};
			double prev = 1e9;
			for (double sh = 1.0; sh >= -1e-9; sh -= 0.1) { const double v = puff(m, sh); CHECK(v < prev + 1e-9, "missile smoke brighter in deeper shade (share %.1f: %.3f)", sh, v); prev = v; }
			const double r = puff(m, 0.0) / puff(m, 1.0);
			CHECK(r > 0.18 && r < 0.45, "missile smoke in full shade %.2f of sunlit (the game's ground: ~0.2 .. 0.35)", r);
			CHECK(Light(cfg).shadow_display == 1.0, "the bursts' light dims in shade too");
			Json mc = cfg;
			for (auto& [k, v] : cfg["missile_smoke"]["light"].obj) mc.obj["light"].obj[k] = v;
			CHECK(Light(mc).shadow_display == 1.0, "missile smoke ships with the extra shade dimming on (the project lead: the lighter shading)");
		}
		CHECK(std::abs(lum(two[1].col) - lum(ref[0].col)) < 1e-12 && lum(two[1].col) < lum(two[0].col), "a puff's own shade: %.4f vs %.4f", lum(two[1].col), lum(ref[0].col));
	}
	{   // night cloud glow: the light the cloud takes from a burst's direct view comes back as a soft patch
		Prims P;
		Blob b{};
		b.c = V3(100, 2000, 50);
		const V3 ax[3] = {V3(1, 0, 0), V3(0, 1, 0), V3(0, 0, 1)};
		make_M(ax, V3(6, 6, 6), b.M);
		b.em = V3(10, 6, 2);
		P.blobs.push_back(b);
		const double vol = blob_volume(b.M);
		CHECK(std::abs(vol - 5.568327996831708 * 216.0) < 1e-6 * vol, "Gaussian volume %.3f", vol);
		{   // a small burst lights at least a cloud cell
			GlowSpot c0;
			CHECK(cloud_glow_spot(P, 0.6, GlowCfg{}, c0) && std::abs(c0.S - GlowCfg{}.min_spread_m) < 1e-9, "spread %.0f m, the cell's %.0f m", c0.S, GlowCfg{}.min_spread_m);
		}
		GlowCfg g;
		g.min_spread_m = 1.0;   // (below: how the spread follows the cloud's depth, without the cell's floor)
		GlowSpot a, d;
		CHECK(!cloud_glow_spot(P, 1.0, g, a), "a burst in clear air lights no cloud");
		CHECK(cloud_glow_spot(P, 0.6, g, a) && cloud_glow_spot(P, 0.02, g, d), "a burst behind cloud lights it");
		// all the patch's light (centre x 2 pi S^2, its profile 1 / (1 + d^2 / S^2)^1.5) = strength x (1 - T) x the burst's own
		const double La = a.I.x * 2.0 * 3.14159265358979 * a.S * a.S, want = g.strength * 0.4 * 10.0 * vol;
		{   // (that profile does sum to 2 pi S^2 x its centre)
			double sum = 0;
			const double S0 = 1.0, dr = 1e-3;
			for (double r = 0.5 * dr; r < 2000.0; r += dr * (1.0 + r)) { const double w = dr * (1.0 + r); sum += 2.0 * 3.14159265358979 * r * std::pow(1.0 + r * r / (S0 * S0), -1.5) * w; }
			CHECK(std::abs(sum / (2.0 * 3.14159265358979) - 1.0) < 0.01, "profile sums to %.4f x 2 pi S^2", sum / (2.0 * 3.14159265358979));
		}
		CHECK(std::abs(La - want) < 1e-6 * want, "patch light %.3f, scattered light %.3f", La, want);
		CHECK(d.S > a.S, "deeper in the cloud the patch spreads wider (%.0f m vs %.0f m)", d.S, a.S);
		CHECK(d.I.x < a.I.x * 0.6, "and its centre is dimmer for it");
		CHECK(a.S >= g.min_spread_m && d.S <= g.max_spread_m, "spread within its limits");
		CHECK(len(a.c - b.c) < 1e-9, "centred on the light");
		CHECK(std::abs(a.I.y / a.I.x - 0.6) < 1e-9, "the burst's colour kept");
		Blob smoke = b;
		smoke.em = V3(0, 0, 0);
		smoke.c = V3(5000, 0, 0);
		P.blobs.push_back(smoke);
		GlowSpot e;
		CHECK(cloud_glow_spot(P, 0.6, g, e) && len(e.c - b.c) < 1e-9, "dark smoke neither adds light nor moves the centre");
		Prims dark;
		dark.blobs.push_back(smoke);
		CHECK(!cloud_glow_spot(dark, 0.1, g, e), "smoke without fire lights nothing");
	}
	{   // below the cloud: a burst lights the base above it as a lamp a ceiling
		const V3 b(0, 1000, 0);
		const double base = 1500, h = base - b.y;
		const double over = cast_on_base(b, base, V3(0, base, 0)), side = cast_on_base(b, base, V3(h, base, 0));
		CHECK(std::abs(over - 1.0 / (h * h)) < 1e-15, "straight above: 1 / h^2");
		CHECK(std::abs(side / over - std::pow(0.5, 1.5)) < 1e-9, "h to the side: cos^3 = %.3f of straight above", side / over);
		CHECK(cast_on_base(V3(0, 1600, 0), base, V3(0, base, 0)) == 0.0, "a burst above the base does not light it from below");
		CHECK(cast_on_base(b, base, V3(0, base, 0)) > cast_on_base(V3(0, 500, 0), base, V3(0, base, 0)) * 3.9, "nearer the base, brighter");
	}
	std::printf("%s (trail occlusion)\n", fails ? "FAILED" : "ok");
	return fails ? 1 : 0;
}
