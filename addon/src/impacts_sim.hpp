// missile_fx impacts: the physics and the analytic primitives of a missile detonation (C++ port of bench/debris.py).
// Portable C++ (no Windows, no D3D): unit-tested natively (addon/tests/test_impacts.cpp). The core uploads the
// primitives each frame; the GPU shader (impacts.hlsl) evaluates exactly the shade() maths below, per pixel.
//
// Coordinates: DCS world, x north, y up, z east, metres (double on the CPU). Primitives handed to the GPU are
// camera-relative floats. Look and every number come from config/impacts.json.
#pragma once
#include <cstdio>
#include "mini_json.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <vector>

namespace mfx {

struct V3 {
	double x = 0, y = 0, z = 0;
	V3() = default;
	V3(double x, double y, double z) : x(x), y(y), z(z) {}
	V3 operator+(const V3& o) const { return {x + o.x, y + o.y, z + o.z}; }
	V3 operator-(const V3& o) const { return {x - o.x, y - o.y, z - o.z}; }
	V3 operator*(double k) const { return {x * k, y * k, z * k}; }
	V3 operator/(double k) const { return {x / k, y / k, z / k}; }
	V3 operator-() const { return {-x, -y, -z}; }
	V3& operator+=(const V3& o) { x += o.x; y += o.y; z += o.z; return *this; }
	double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};
inline double dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(const V3& a, const V3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double len(const V3& a) { return std::sqrt(dot(a, a)); }
inline V3 norm(const V3& a) { double l = len(a); return l > 1e-12 ? a / l : V3(1, 0, 0); }
inline V3 mul(const V3& a, const V3& b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }

static const V3 HOT(1.0, 0.42, 0.10), WHITE(1.0, 0.85, 0.55);

// ---------------------------------------------------------------- deterministic random numbers (per shot seed)
struct Rng {
	uint64_t s[4];
	explicit Rng(uint64_t seed)
	{
		for (auto& v : s) {  // splitmix64
			seed += 0x9E3779B97F4A7C15ull;
			uint64_t z = seed;
			z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
			z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
			v = z ^ (z >> 31);
		}
	}
	static uint64_t rotl(uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
	uint64_t next()
	{  // xoshiro256**
		uint64_t r = rotl(s[1] * 5, 7) * 9, t = s[1] << 17;
		s[2] ^= s[0]; s[3] ^= s[1]; s[1] ^= s[2]; s[0] ^= s[3]; s[2] ^= t; s[3] = rotl(s[3], 45);
		return r;
	}
	double u01() { return (next() >> 11) * (1.0 / 9007199254740992.0); }
	double uni(double a, double b) { return a + (b - a) * u01(); }
	double range(const Json& j, double def = 0) { return uni(j.lo(def), j.hi(def)); }
	double normal()
	{
		double u = std::max(u01(), 1e-300), v = u01();
		return std::sqrt(-2.0 * std::log(u)) * std::cos(6.283185307179586 * v);
	}
	V3 normal3() { double a = normal(), b = normal(), c = normal(); return {a, b, c}; }
};

// ---------------------------------------------------------------- shot simulation
struct Piece {
	enum Kind { Spark, Rod, Chunk, Motor } kind = Spark;
	std::vector<float> t;
	std::vector<V3> p;
	// a chunk's trail cut points (primitives), kept from frame to frame: working them out walks the piece's whole
	// path, and they change only with the two settings they are made from
	mutable std::vector<size_t> cut_cache;
	mutable double cut_seg = -1, cut_fade = -1;
	double stretch = 1;   // trails_last_with_cloud: the trail's smoke ages this many times slower (simulate)
	double life = 0, burn = 0, smoke_s = 0, smoke = 0, glow = 0, width = 0.15, head_w = 0.35, r0 = 0.5, grow = 0.5;
	double spin = 0, wig = 0.8, wig_f = 0.11;
	double glow_k = 1, hue = 0.4, streak_k = 1;  // per-piece variation of glows (lead 2026-11-24)
	double size = 1;  // chunks: 0..1 relative size (1 = heaviest section)
	bool smooth = false;  // a smooth trail (the streamer, lead 2026-12-04): no puff beading, no bulges - it spreads into haze
	// ember tail (lead 2026-12-04): the hot head keeps glowing and falling until glow_end after its smoke stops at burn
	// (the same smoke, a longer burn); <= burn = none
	double glow_end = -1;
	double glow_t() const { return glow_end > burn ? glow_end : burn; }
	// tumbling (lead 2026-11-24 "nothing tumbles"): spin rate (Hz at speed), lift as a fraction of drag, and the
	// spin phase (rad) at each kept path sample; empty = not tumbling
	double tumble_f = 0, lift = 0;
	std::vector<float> ph;
	int ring = -1;
	// Motor (the SA-2's runaway sustainer, lead 2026-11-28): the flame's direction (backwards out of the nozzle) at each
	// kept sample, the trail's segment cut points (fixed per piece), flame length and the trail's smoke albedo
	std::vector<V3> ax;
	std::vector<uint32_t> cut;
	double flame_l = 0, fade_s = 0.15;
	V3 alb;
	V3 at(double tt) const
	{
		if (t.empty()) return {};
		if (tt <= t.front()) return p.front();
		if (tt >= t.back()) return p.back();
		size_t i = size_t(std::upper_bound(t.begin(), t.end(), float(tt)) - t.begin());
		double k = (tt - t[i - 1]) / std::max(1e-9, double(t[i] - t[i - 1]));
		return p[i - 1] * (1 - k) + p[i] * k;
	}
	double phase_at(double tt) const
	{
		if (ph.empty()) return 0;
		if (tt <= t.front()) return ph.front();
		if (tt >= t.back()) return ph.back();
		size_t i = size_t(std::upper_bound(t.begin(), t.end(), float(tt)) - t.begin());
		double k = (tt - t[i - 1]) / std::max(1e-9, double(t[i] - t[i - 1]));
		return ph[i - 1] * (1 - k) + ph[i] * k;
	}
};

struct ShotIn {
	V3 pos, vel;
	double kg = 20;
	std::string weapon;
	uint64_t seed = 1;
	int a2a_hint = -1;   // from DCS (Export level3): 1 air-to-air, 0 not, -1 unknown; used only for missiles not in the config
	V3 wind;             // the mission's wind at the burst (m/s, world x/z), from the Lua hook: all smoke drifts with it
	double flight_s = -1;  // seconds since launch (the hook's first sight of the missile); < 0 = unknown
	int runaway = -1;      // the runaway motor: -1 = by chance (config), 1 = always when the motor is still burning, 0 = never
	bool real = false;     // a burst from the game (not a test burst): may throw a streamer (add_streamer)
	// the ground round the burst, from the hook: an n x n grid of terrain heights centred on (cx, cz), step metres
	// apart, x-major (n = 1: one flat height everywhere); n = 0 = unknown, nothing hits the ground. water: over water.
	// Pieces that reach it end there with a small impact (ground_impact in the config)
	struct Ground {
		int n = 0;
		double step = 0, cx = 0, cz = 0;
		std::vector<double> h;
		bool water = false;            // at the centre (and everywhere, without a mask)
		std::vector<uint8_t> wm;       // optional: water at each grid point (x-major, like h); empty = `water` everywhere
		bool known() const { return n > 0 && h.size() == size_t(n) * size_t(n); }
		// is (x, z) water? Over a shoreline the grid points disagree: the nearer side wins (bilinear >= 0.5)
		bool water_at(double x, double z) const
		{
			if (wm.size() != h.size()) return water;
			if (n == 1 || step <= 0) return wm[0] != 0;
			const double half = 0.5 * (n - 1);
			const double fx = std::clamp((x - cx) / step + half, 0.0, double(n - 1)), fz = std::clamp((z - cz) / step + half, 0.0, double(n - 1));
			const int i = std::min(int(fx), n - 2), j = std::min(int(fz), n - 2);
			const double a = fx - i, b = fz - j;
			const double w = (wm[i * n + j] * (1 - b) + wm[i * n + j + 1] * b) * (1 - a) + (wm[(i + 1) * n + j] * (1 - b) + wm[(i + 1) * n + j + 1] * b) * a;
			return w >= 0.5;
		}
		double at(double x, double z) const   // bilinear; past the grid's edge, its edge
		{
			if (n == 1 || step <= 0) return h[0];
			const double half = 0.5 * (n - 1);
			const double fx = std::clamp((x - cx) / step + half, 0.0, double(n - 1)), fz = std::clamp((z - cz) / step + half, 0.0, double(n - 1));
			const int i = std::min(int(fx), n - 2), j = std::min(int(fz), n - 2);
			const double a = fx - i, b = fz - j;
			return (h[i * n + j] * (1 - b) + h[i * n + j + 1] * b) * (1 - a) + (h[(i + 1) * n + j] * (1 - b) + h[(i + 1) * n + j + 1] * b) * a;
		}
	} ground;
};

// the optional ground block after an event line's 14 fields: "g step n h(0,0) h(0,1) .. h(n-1,n-1) water [m mask]"
// (mask: n*n characters 0/1, water at each grid point; newer hooks)
inline bool parse_ground(const char* s, ShotIn::Ground& g)
{
	while (*s == ' ' || *s == '\t') s++;
	if (*s != 'g' || (s[1] != ' ' && s[1] != '\t')) return false;
	char* e = nullptr;
	const char* p = s + 1;
	const double step = std::strtod(p, &e);
	if (e == p || !std::isfinite(step) || step < 0) return false;
	p = e;
	const long n = std::strtol(p, &e, 10);
	if (e == p || n < 1 || n > 9) return false;
	std::vector<double> h;
	for (long i = 0; i < n * n; i++) {
		p = e;
		const double v = std::strtod(p, &e);
		if (e == p || !std::isfinite(v)) return false;
		h.push_back(v);
	}
	p = e;
	const long w = std::strtol(p, &e, 10);
	g.water = e != p && w == 1;
	g.wm.clear();
	p = e;
	while (*p == ' ' || *p == '\t') p++;
	if (p[0] == 'm' && (p[1] == ' ' || p[1] == '\t')) {
		p += 2;
		while (*p == ' ' || *p == '\t') p++;
		std::vector<uint8_t> wm;
		while ((*p == '0' || *p == '1') && wm.size() < size_t(n * n)) wm.push_back(uint8_t(*p++ - '0'));
		if (wm.size() == size_t(n * n) && !(*p == '0' || *p == '1')) g.wm = std::move(wm);   // a bad mask: the centre flag only
	}
	g.n = int(n); g.step = step; g.h = std::move(h);
	return true;
}

// the hook's terrain ahead of the camera, for test bursts (mfx_logic.lua send_test_ground, ~every 0.5 s on the camera
// port): "MFXT1 cx cz g step n h(0,0) .. h(n-1,n-1) water" - the event line's ground block, centred on (cx, cz)
inline bool parse_terrain_packet(const char* s, ShotIn::Ground& g)
{
	double cx, cz;
	int off = -1;
	if (std::sscanf(s, "MFXT1 %lf %lf%n", &cx, &cz, &off) != 2 || off <= 0 || !std::isfinite(cx) || !std::isfinite(cz)) return false;
	ShotIn::Ground t;
	if (!parse_ground(s + off, t)) return false;
	t.cx = cx; t.cz = cz;
	g = std::move(t);
	return true;
}

// one line of mfx_events.txt as mfx_logic.lua writes it: "seq model_t x y z vx vy vz kg a2a weapon [wind_x wind_z [flight_s]]"
inline bool parse_event_line(const char* line, ShotIn& in, double& t, unsigned long long& seq)
{
	double x, y, z, vx, vy, vz, kg;
	int a2a = -1;
	char weapon[64] = {0};
	double wx = 0, wz = 0;   // optional (older hooks did not send the wind)
	double fl = -1;          // optional (older hooks did not send the time since launch)
	int off = -1;
	int n = std::sscanf(line, "%llu %lf %lf %lf %lf %lf %lf %lf %lf %d %63s %lf %lf %lf%n", &seq, &t, &x, &y, &z, &vx, &vy, &vz, &kg, &a2a, weapon, &wx, &wz, &fl, &off);
	if (n != 11 && n != 13 && n != 14) return false;
	// optional (older hooks did not send the ground): the terrain round the burst, centred on it
	in.ground = {};
	if (n == 14 && off > 0 && parse_ground(line + off, in.ground)) { in.ground.cx = x; in.ground.cz = z; }
	in.flight_s = n == 14 && std::isfinite(fl) ? fl : -1;
	in.wind = V3(std::isfinite(wx) ? wx : 0, 0, std::isfinite(wz) ? wz : 0);
	in.pos = V3(x, y, z);
	in.vel = V3(vx, vy, vz);
	in.kg = kg > 0 ? kg : 20.0;
	in.weapon = weapon;
	in.a2a_hint = a2a;
	return true;
}

struct Slices { int n = 1; double tau0 = 0.4, tau1 = 0.4, neck = 0; int ring_blobs = 10; };

struct Shot {
	ShotIn in;
	std::string key, type;
	double kg_drawn = 0, scale = 1;
	V3 V, axis, e1, e2, p0;
	std::vector<Piece> pieces;
	// the runaway motor's smoke laid by our missile smoke (the renderer feeds a live missile trail along the motor's path,
	// the project lead 2026-12-18: "i want the sa-2 runaway motor to match our custom smoke"): primitives() then draws
	// only its flame, not the trail of tubes below
	bool runaway_live = false;
	int ring_n = 0;
	double ring_break_t = 0;
	struct Disc { bool on = false; double R, rise, grow, th, rho, life, roll; Slices st; std::vector<double> jitter; } disc;
	struct Ball { bool on = false; double R, rise, grow, rho, life, burn, glow, spread; int lumps; Slices st; std::vector<V3> off; std::vector<double> sz; } ball;
	struct Column { bool on = false; double L, r, glow, burn, smoke, rho; Slices st; } column;
	struct Flash { bool on = false; double R, grow, glow, decay; } flash;
	// long-lived smoke (lead 2026-11-24: "the main explosion smoke ball can remain a while longer"): expansion, billow
	// spread and rise slow down with age - slow(age) ~ age early, ~ sqrt(age * slow_s) later - while the whole cloud
	// drifts with the wind at full speed. slow_s = 0: linear, as before (classic look)
	double slow_s = 0;
	// how much detail it is drawn with (0..1; set by the renderer each frame from its size on the screen, eased): its
	// clouds' puff counts are multiplied by it - fewer, bigger puffs, the same smoke (the project lead 2026-12-18: "visible
	// out to 100km, but at much lower detail ... LODs that switch dynamically and without popin")
	double view_lod = 1.0;
	double pixel_m = 0;   // how big a pixel is where it is (m; set each frame by the renderer, 0: not known) - no detail finer than it
	double slow(double age) const { return slow_s > 0 ? age / std::sqrt(1.0 + age / slow_s) : age; }
	V3 drift(double age) const { return in.wind * age; }
	// how far the smoke has lifted, as a multiple of each kind's own rate (the project lead 2026-12-02: the cloud
	// "hovering too long" - its rise stalled with its expansion after slow_s): rise_k x, stalling after rise_slow_s
	// instead (0 = with the expansion, as before)
	double rise_k = 1.0, rise_slow_s = 0;
	// how much of the sun / the sky's light reaches this burst (1 = all): set by the caller each frame, e.g. under a cloud
	double sun_shade = 1.0, sky_shade = 1.0;
	double overcast = -1.0;   // its fill light under a cloud (Light::overcast) when >= 0; < 0: the config's
	double lift(double age) const
	{
		const double t = rise_slow_s > 0 ? rise_slow_s : slow_s;
		return rise_k * (t > 0 ? age / std::sqrt(1.0 + age / t) : age);
	}
	// how much of the cloud is left at age/life = k: classic thins from the start; long-lived smoke holds its body for
	// the first ~35 % of its life (expansion alone thins it), then dissipates smoothly to nothing
	double fade(double k) const
	{
		k = std::clamp(k, 0.0, 1.0);
		if (slow_s <= 0) return std::pow(1.0 - k, 1.5);
		double u = std::clamp((k - 0.35) / 0.65, 0.0, 1.0);
		return 1.0 - u * u * (3.0 - 2.0 * u);
	}
	std::vector<V3> billow_off;
	std::vector<double> billow_sz;
	std::vector<double> trail_phase;  // 4 per entry
	// a glowing piece that came down on the ground (ground_hits): when and where, how big (m), how long its dust stays,
	// and whether it puffs billowing dust (big) or a plain puff
	struct Hit { double t; V3 p; double r, life; bool big, water = false; };
	std::vector<Hit> hits;
	double life_max = 0;              // after this nothing is drawn
};

inline V3 carry(const V3& V, double t, double tau) { return V * (tau * (1.0 - std::exp(-t / tau))); }

// which config entry draws this DCS weapon: an exact name wins; otherwise the LONGEST listed name or fragment contained
// in it (2026-11-28: entries were tried alphabetically and the first fragment won, so overlapping names - SA9M33 (SA-8)
// inside SA9M330 (SA-15) and SA9M333 (SA-13) - would have picked whichever entry came first)
inline bool missile_entry(const Json& cfg, const std::string& weapon, std::string& key, const Json*& m)
{
	size_t best = 0;
	for (auto& [k, e] : cfg["missiles"].obj)
		for (auto& pat : e["match"].arr) {
			if (pat.type != Json::Str || pat.str.empty()) continue;
			if (weapon == pat.str) { key = k; m = &e; return true; }
			if (pat.str.size() > best && weapon.find(pat.str) != std::string::npos) { best = pat.str.size(); key = k; m = &e; }
		}
	return best > 0;
}

// wobble (m/s^2): a smoothly changing random sideways push, so glowing pieces fly slightly irregular, curving paths.
// turb: the same push as a fraction of the piece's own drag force (drag * v^2): an aerodynamic buffet, so light
// pieces (more drag per mass) are thrown about hard while fast and only flutter (a fraction of g) once they have
// slowed to terminal speed and fall; heavy sections barely deviate (lead 2026-11-24)
inline void integrate(Piece& pc, V3 p, V3 v, double drag, double t_end, Rng* rng = nullptr, double wobble = 0,
                      double turb = 0, double dt = 1.0 / 120.0, int keep_every = 2)
{
	const V3 G(0, -9.81, 0);
	int n = int(std::ceil(std::max(t_end, 0.0) / dt));
	V3 w_cur, w_next;
	const bool wob_on = rng && (wobble > 0 || turb > 0);
	if (wob_on) { w_cur = rng->normal3(); w_next = rng->normal3(); }
	const int seg = 4;  // a new wobble target every seg * dt (~33 ms), blended
	// tumbling: the spin slows with the airspeed that drives it (to ~35 % at a slow fall); an uneven spinning piece
	// makes lift that turns with it, so the path corkscrews, and spirals down like a leaf once slow
	const bool tumble = pc.tumble_f > 0;
	double phase = tumble && rng ? rng->uni(0, 6.283185307179586) : 0.0;
	for (int i = 0; i <= n; i++) {
		if (i % keep_every == 0 || i == n) { pc.t.push_back(float(i * dt)); pc.p.push_back(p); if (tumble) pc.ph.push_back(float(phase)); }
		double sv = len(v);
		V3 side;   // sideways pushes: lift turning with the tumble, turbulent buffet
		if (tumble && sv > 1e-3) {
			V3 u = v * (1.0 / sv);
			V3 n1 = norm(cross(u, std::fabs(u.y) < 0.9 ? V3(0, 1, 0) : V3(1, 0, 0))), n2 = cross(u, n1);
			side += (n1 * std::cos(phase) + n2 * std::sin(phase)) * (pc.lift * drag * sv * sv);
			phase += 6.283185307179586 * pc.tumble_f * (0.35 + 0.65 * std::min(1.0, sv / 150.0)) * dt;
		}
		if (wob_on) {
			if (i % seg == 0 && i) { w_cur = w_next; w_next = rng->normal3(); }
			double k = double(i % seg) / seg;
			V3 w = (w_cur * (1 - k) + w_next * k) * (wobble + turb * drag * sv * sv);
			if (sv > 1e-3) { V3 u = v * (1.0 / sv); w = w - u * dot(w, u); }   // sideways only: bends the path, no speed-up
			side += w;
		}
		// a sideways push may turn the path at most ~17 degrees per step (a light piece at 1000 m/s has a drag force
		// of thousands of g; uncapped, one step could fling it anywhere)
		const double side_max = (0.3 * sv + 1.0) / dt, side_n = len(side);
		if (side_n > side_max) side = side * (side_max / side_n);
		v += (G + side) * dt;
		// quadratic drag, implicit: can only slow the piece, never overshoot. The explicit step blew up when
		// drag * speed * dt > 1 (lead 2026-11-24: a fast SA-10's light pieces flew off to 1e25 m, every pixel turned NaN
		// and DCS's HDR pipeline blacked out the whole screen)
		v = v * (1.0 / (1.0 + drag * len(v) * dt));
		p += v * dt;
	}
}

// the SA-2's runaway sustainer (lead 2026-11-28: test footage where the warhead goes off but "the rocket motor keeps
// sending the missile on an uncontrolled randomly corkscrewing pattern past the blast site"). The motor section is
// still pushing (thrust along its axis) with no guidance left; its damaged wings / fins make lift in a direction that
// turns with its roll, so the path corkscrews. NOT a clean helix (lead 2026-11-23: "perfect helical shapes. awful"):
// the roll rate, the lift and a slower, wandering turn all drift at random (smoothed noise, wander_s), with sudden
// kicks (kick_per_s) that jerk it onto a new course or reverse the roll. Lift scales with dynamic pressure relative to
// the motor's own cruise speed (top_speed_ms; lift_g / turn_g are the pulls there), capped at side_max_g: it keeps
// thrashing for its whole burn instead of straightening out as drag slows it from the burst speed (lead 2026-11-28:
// "needs to change direction a lot more frequently, more corkscrewing"). Sampled every 2 steps; cut points for the trail fixed per piece.
inline void integrate_motor(Piece& pc, V3 p, V3 v, const Json& rw, Rng& rng, double burn, double dt = 1.0 / 120.0)
{
	const double g = 9.81;
	const V3 G(0, -g, 0);
	const double thrust = rng.range(rw["thrust_g"], 4.0) * g;
	const double vtop = std::max(rng.range(rw["top_speed_ms"], 550.0), 100.0);   // straight flight: thrust = drag here
	const double k = thrust / (vtop * vtop);
	const double ind = rw["lift_drag"].d(0.5);                                     // extra drag while pulling hard
	double roll_hz = rng.range(rw["roll_hz"], 0.7) * (rng.u01() < 0.5 ? -1.0 : 1.0);
	const double lift = rng.range(rw["lift_g"], 20.0) * g, turn = rng.range(rw["turn_g"], 4.0) * g;
	const double turn_hz = rng.range(rw["turn_hz"], 0.1) * (rng.u01() < 0.5 ? -1.0 : 1.0);
	const double wander = rw["wander"].d(0.6), tau = std::max(rw["wander_s"].d(0.7), 0.05), kick = rw["kick_per_s"].d(0.4);
	const double side_max = rw["side_max_g"].d(45.0) * g, aoa = rw["flame_aoa"].d(0.25);
	// the thrashing builds up over onset_s: it carries on past the blast site first (the footage), then goes wild
	const double onset = std::max(rw["onset_s"].d(0.0), 0.0);
	double phase = rng.uni(0, 6.283185307179586), tphase = rng.uni(0, 6.283185307179586);
	double ow = 0, ol = 0, ot = 0;                       // smoothed noise (unit variance): roll rate, lift, turn
	V3 u = norm(v), n1 = norm(cross(u, std::fabs(u.y) < 0.9 ? V3(0, 1, 0) : V3(1, 0, 0)));
	const int n = int(std::ceil(std::max(burn, 0.0) / dt));
	const double ou_k = std::sqrt(2.0 * dt / tau);
	for (int i = 0; i <= n; i++) {
		const double sv = std::max(len(v), 1e-3);
		u = v * (1.0 / sv);
		n1 = norm(n1 - u * dot(n1, u));                    // carried along with the velocity: no basis flips
		const V3 n2 = cross(u, n1);
		ow += -ow * dt / tau + ou_k * rng.normal();
		ol += -ol * dt / tau + ou_k * rng.normal();
		ot += -ot * dt / tau + ou_k * rng.normal();
		if (rng.u01() < kick * dt) {                       // a sudden jerk: a new lift direction, sometimes a roll reversal
			phase += rng.uni(-2.5, 2.5);
			tphase += rng.uni(-2.0, 2.0);
			if (rng.u01() < 0.3) roll_hz = -roll_hz;
		}
		const double qd = (sv / vtop) * (sv / vtop);       // dynamic pressure, relative to its cruise speed
		phase += 6.283185307179586 * roll_hz * (1.0 + wander * std::clamp(ow, -1.6, 1.6)) * dt;
		tphase += 6.283185307179586 * turn_hz * dt;
		const double on = onset > 0 ? std::min(1.0, i * dt / onset) : 1.0, ramp = on * on * (3.0 - 2.0 * on);
		const double lf = lift * std::max(0.0, 1.0 + wander * ol) * qd * ramp, tf = turn * std::max(0.0, 1.0 + wander * ot) * qd * ramp;
		V3 side = (n1 * std::cos(phase) + n2 * std::sin(phase)) * lf + (n1 * std::cos(tphase) + n2 * std::sin(tphase)) * tf;
		double sn = len(side);
		if (sn > side_max) { side = side * (side_max / sn); sn = side_max; }
		if (i % 2 == 0 || i == n) {
			pc.t.push_back(float(i * dt));
			pc.p.push_back(p);
			// the body points a little off its path, into the turn (angle of attack): the flame swings with the roll
			pc.ax.push_back(-norm(u + (sn > 1e-6 ? side * (aoa / std::max(side_max, 1.0)) : V3())));
		}
		v += (u * thrust + side + G) * dt;
		v = v * (1.0 / (1.0 + k * (1.0 + ind * sn / std::max(thrust, 1.0)) * len(v) * dt));   // implicit: never overshoots
		p += v * dt;
	}
	// trail cut points: a segment runs on while it stays straight (<= ~5 degrees) and short (seg_m), at most 8 samples
	const double seg_m = rw["trail_seg_m"].d(40.0);
	pc.cut.push_back(0);
	while (pc.cut.back() + 1 < pc.p.size()) {
		const size_t q = pc.cut.back();
		size_t j = q + 1;
		const V3 d0 = norm(pc.p[j] - pc.p[q]);
		while (j + 1 < pc.p.size() && j - q < 8 && len(pc.p[j + 1] - pc.p[q]) < seg_m && dot(norm(pc.p[j + 1] - pc.p[j]), d0) > 0.996) j++;
		pc.cut.push_back(uint32_t(j));
	}
}

// the motor section of a missile whose warhead went off while its motor still burned: config missiles.<key>.runaway.
// Only while the motor is still burning (lead 2026-11-28: "obviously"): the hook's time since launch must be known and
// before motor_end_s (a few tenths of a second left at least). Then it happens with `chance`; in.runaway = 1 always.
// Its own random stream (seed ^ constant): every other part of the burst is the same with or without it.
inline bool add_runaway(Shot& S, const Json& m, const Json& cfg)
{
	const Json& rw = m["runaway"];
	if (rw.type != Json::Obj || S.in.runaway == 0 || S.in.flight_s < 0) return false;
	const double left = rw["motor_end_s"].d(0.0) - S.in.flight_s;
	if (left < rw["min_left_s"].d(0.5)) return false;
	Rng rng(S.in.seed ^ 0xA5A5F00DC0FFEEull);
	if (S.in.runaway != 1 && rng.u01() >= rw["chance"].d(0.0)) return false;
	Piece pc;
	pc.kind = Piece::Motor;
	pc.burn = std::min(left, rw["max_burn_s"].d(12.0));
	pc.smoke_s = rng.range(rw["smoke_s"], 18.0);
	pc.smoke = rw["smoke"].d(0.4);
	pc.r0 = rw["trail_r0_m"].d(0.9);
	pc.grow = rw["trail_grow_m_per_s"].d(1.4);
	pc.glow = rw["glow"].d(5.0);
	pc.head_w = rw["flame_width_m"].d(0.7);
	pc.flame_l = rng.range(rw["flame_length_m"], 10.0);
	pc.fade_s = rw["trail_fade_s"].d(0.15);
	pc.spin = rng.uni(0, 100);
	pc.glow_k = rng.uni(0.85, 1.15);
	const Json& a = rw["trail_albedo"];
	pc.alb = a.type == Json::Arr && a.arr.size() >= 3 ? V3(a[0].d(), a[1].d(), a[2].d()) : V3(0.62, 0.6, 0.57);
	// the motor sits behind the warhead; the blast slows it and knocks it a little off line
	const V3 kickv = norm(rng.normal3()) * rng.range(rw["blast_kick_ms"], 25.0);
	integrate_motor(pc, S.p0 - S.axis * rw["behind_m"].d(3.0), S.V * rng.range(rw["inherit"], 0.9) + kickv, rw, rng, pc.burn);
	S.pieces.push_back(std::move(pc));
	(void)cfg;
	return true;
}

// ember tail (lead 2026-12-04): with "ember_tail.chance", a burning piece's hot head glows on for "extend" x its burn
// after its smoke stops. Its own random stream (seed, piece): nothing else in the shot changes
inline void roll_ember_tail(Piece& pc, const Json& et, uint64_t seed, uint64_t k)
{
	if (et.type != Json::Obj) return;
	Rng r(seed ^ (0xE3B7A11Full + k * 0x9E3779B97F4A7C15ull));
	if (r.u01() < et["chance"].d(0.0)) pc.glow_end = pc.burn * std::max(1.0, r.range(et["extend"], 2.0));
}

// a missile's burst (lead 2026-12-04): with "streamer.chance", a brief, fast burning piece carries straight on out of
// the blast along the missile's path and burns out. Real bursts only (not test bursts); its own random stream, so
// nothing else in the shot changes
inline bool add_streamer(Shot& S, const Json& cfg)
{
	const Json& st = cfg["streamer"];
	if (st.type != Json::Obj || !S.in.real || len(S.V) < st["min_speed_ms"].d(100.0)) return false;
	Rng rng(S.in.seed ^ 0x5717EA3E12345ull);
	if (rng.u01() >= st["chance"].d(0.0)) return false;
	Piece pc;
	pc.kind = Piece::Chunk;
	pc.size = 1;
	pc.burn = rng.range(st["burn_s"], 0.4);
	pc.smoke_s = rng.range(st["smoke_s"], 3.0);
	pc.smoke = st["smoke"].d(0.25);
	pc.glow = st["glow"].d(4.0);
	pc.glow_k = rng.uni(0.85, 1.15);
	pc.hue = rng.range(st["hue"], 0.25);
	pc.streak_k = st["streak"].d(1.5);
	pc.r0 = st["trail_r0_m"].d(0.5);
	pc.grow = st["trail_grow_m_per_s"].d(0.8);
	pc.head_w = st["head_width_m"].d(0.9);
	pc.spin = rng.uni(0, 100);
	pc.wig = 0; pc.wig_f = 0.11;   // straight: no wander
	pc.smooth = st["smooth_trail"].type == Json::Null || st["smooth_trail"].b;   // smoke that spreads, not a twisted rope
	const V3 kick = norm(rng.normal3()) * rng.range(st["kick_ms"], 10.0);   // the blast knocks it a little off line
	roll_ember_tail(pc, st["ember_tail"], S.in.seed, 999);
	integrate(pc, S.p0, S.V * rng.range(st["inherit"], 0.9) + kick, st["drag"].d(0.002), pc.glow_t(), &rng, 0.0, 0.0);
	S.pieces.push_back(std::move(pc));
	return true;
}

// hot debris (lead 2026-12-04: "more bits of hot debris ... no smoke, just sparks"): small glowing bits thrown out of
// the blast, slower and heavier than the sparks, that arc and fall while they cool from orange to deep red and fade.
// Per warhead type ("hot_bits"); its own random stream, so nothing else in the shot changes
inline void add_hot_bits(Shot& S, const Json& cfg)
{
	const Json& hb = cfg["warhead_types"][S.type]["hot_bits"];
	if (hb.type != Json::Obj) return;
	Rng rng(S.in.seed ^ 0x40B175E1D5ull);
	const double big = std::max(S.scale, 1.0);
	const int n = int(std::lround(rng.range(hb["count"]) * std::pow(big, hb["count_scale_pow"].d(1.0))));
	for (int i = 0; i < n; i++) {
		Piece pc;
		pc.kind = Piece::Spark;
		pc.life = rng.range(hb["life_s"], 2.5);
		pc.glow = hb["glow"].d(2.5) * rng.uni(0.6, 1.3);
		pc.glow_k = 1.0;
		pc.width = hb["width_m"].d(0.15) * rng.uni(0.7, 1.3);
		pc.hue = rng.range(hb["hue"], 0.5);
		pc.streak_k = hb["streak"].d(1.0);
		const V3 v = S.V * rng.range(hb["inherit"], 0.3) + norm(rng.normal3()) * rng.range(hb["speed_ms"], 120.0);
		integrate(pc, S.p0, v, hb["drag"].d(0.03) * rng.uni(0.7, 1.4), pc.life, &rng, hb["wobble"].d(3.0));
		S.pieces.push_back(std::move(pc));
	}
}

// draws one piece's glow variation from the config's "glow_variation" ranges
inline void vary_glow(Piece& pc, Rng& rng, const Json& gv, double& drag)
{
	pc.width *= rng.range(gv["size"], 1.0);
	pc.glow_k = rng.range(gv["brightness"], 1.0);
	pc.hue = rng.range(gv["hue"], 0.4);
	pc.streak_k = rng.range(gv["streak"], 1.0);
	drag *= rng.range(gv["drag"], 1.0);
}

// glow colour: hue 0 = white-hot, 1 = deep orange-red
inline V3 glow_color(double hue)
{
	static const V3 RED(1.0, 0.25, 0.05);
	return hue < 0.6 ? WHITE * (1 - hue / 0.6) + HOT * (hue / 0.6) : HOT * (1 - (hue - 0.6) / 0.4) + RED * ((hue - 0.6) / 0.4);
}

inline Slices read_slices(const Json& j, double def_tau)
{
	Slices s;
	if (j.type != Json::Obj) { s.tau0 = s.tau1 = def_tau; return s; }
	s.n = int(j["slices"].d(1));
	s.tau0 = j["tau_s"].lo(def_tau);
	s.tau1 = j["tau_s"].hi(def_tau);
	s.neck = j["neck"].d(0);
	s.ring_blobs = int(j["ring_blobs"].d(10));
	return s;
}

// pieces that come down on the ground (the project lead, 2026-12-01: "a small check for whether a streamer or particle
// hits the ground (from above) and make a small impact"): every glowing piece's path is cut where it first crosses the
// ground from above - it ends there, nothing flies on underground - and the hit is recorded for a small puff of dust
// (white spray over water); no flash (the project lead 2026-12-02: "just the small dust puff").
// The ground is the hook's grid round the burst (ShotIn::ground); unknown ground or
// no "ground_impact" in the config: nothing changes. Only while the piece still glows: a burnt-out chunk is not drawn.
// Its own random stream: every other part of the burst is the same with or without the ground.
inline void ground_hits(Shot& S, const Json& cfg)
{
	const Json& gi = cfg["ground_impact"];
	const ShotIn::Ground& G = S.in.ground;
	if (gi.type != Json::Obj || !G.known()) return;
	Rng rng(S.in.seed ^ 0x6E0D1A57B0DEull);
	const Json& rw = gi["radius_per_width"];
	for (auto& pc : S.pieces) {
		if (pc.p.size() < 2) continue;
		auto above = [&](size_t k) { return pc.p[k].y - G.at(pc.p[k].x, pc.p[k].z); };
		double h0 = above(0);
		if (h0 <= 0) continue;   // starts underground (a burst below a hill top): leave it alone
		for (size_t k = 1; k < pc.p.size(); k++) {
			const double h1 = above(k);
			if (h1 > 0) { h0 = h1; continue; }
			const double f = h0 / (h0 - h1), dt = double(pc.t[k] - pc.t[k - 1]);
			const double th = double(float(pc.t[k - 1] + f * dt));   // exactly the stored sample time: t <= burn holds
			const V3 ph = pc.p[k - 1] + (pc.p[k] - pc.p[k - 1]) * f;
			const double speed = len(pc.p[k] - pc.p[k - 1]) / std::max(dt, 1e-6);
			// its size, and its end moves to the ground
			double r = 0;
			bool big = false;
			if (pc.kind == Piece::Spark || pc.kind == Piece::Rod) {
				r = rw[pc.kind == Piece::Spark ? "spark" : "rod"].d(3.0) * pc.width;
				pc.life = std::min(pc.life, th);
			} else {
				r = rw[pc.kind == Piece::Motor ? "motor" : "chunk"].d(3.5) * pc.head_w;
				big = true;
				pc.burn = std::min(pc.burn, th);
				if (pc.glow_end > 0) pc.glow_end = std::min(pc.glow_end, th);
			}
			// cut the path at the ground: the crossing point is its last sample
			const float ph_k = pc.ph.empty() ? 0.f : pc.ph[k];
			pc.t.resize(k + 1); pc.p.resize(k + 1);
			pc.t[k] = float(th); pc.p[k] = ph;
			if (!pc.ph.empty()) { pc.ph.resize(k + 1); pc.ph[k] = float(pc.ph[k - 1] + f * (ph_k - pc.ph[k - 1])); }
			if (!pc.ax.empty()) pc.ax.resize(k + 1);
			if (!pc.cut.empty()) {
				while (!pc.cut.empty() && pc.cut.back() > k) pc.cut.pop_back();
				if (pc.cut.empty() || pc.cut.back() < k) pc.cut.push_back(uint32_t(k));
			}
			// a faster piece throws up more
			r *= std::clamp(std::sqrt(speed / std::max(gi["ref_speed_ms"].d(250.0), 1.0)), 0.5, 1.6);
			const bool wet = G.water_at(ph.x, ph.z);   // where it struck: over a shoreline, some on land, some in the water
			const double life = rng.range(wet ? gi["water_life_s"] : gi["dust_life_s"], 3.0) * (big ? 1.0 : 0.5);
			if (r > 0.05) S.hits.push_back({th, ph, r, life, big, wet});
			break;
		}
	}
	// at most max_per_shot impacts drawn: the biggest
	const size_t cap = size_t(std::max(gi["max_per_shot"].d(40.0), 0.0));
	if (S.hits.size() > cap) {
		std::stable_sort(S.hits.begin(), S.hits.end(), [](const Shot::Hit& a, const Shot::Hit& b) { return a.r > b.r; });
		S.hits.resize(cap);
	}
}

inline Shot simulate(const ShotIn& in, const Json& cfg, double t_max = 20.0)
{
	Shot S;
	S.in = in;
	const Json* m = nullptr;
	bool known = missile_entry(cfg, in.weapon, S.key, m);
	S.type = known && (*m)["type"].type == Json::Str ? (*m)["type"].str : "blast_frag";
	const Json& wt = cfg["warhead_types"][S.type];
	bool a2a = known ? (*m)["a2a"].b : in.a2a_hint > 0;   // an unknown missile: DCS's own air-to-air flag (Lua)
	S.kg_drawn = in.kg * (a2a ? cfg["a2a_kg_factor"].d(0.3) : 1.0);
	S.scale = std::cbrt(std::max(S.kg_drawn, 0.1) / cfg["ref_kg"].d(20.0));
	const double scale = S.scale;
	Rng rng(in.seed);
	S.V = in.vel;
	S.axis = norm(S.V);
	V3 tmp = std::fabs(S.axis.y) < 0.9 ? V3(0, 1, 0) : V3(1, 0, 0);
	S.e1 = norm(cross(S.axis, tmp));
	S.e2 = cross(S.axis, S.e1);
	const double roll = rng.uni(0, 6.283185307179586);
	S.p0 = in.pos;
	auto ring_dir = [&](double phi, double tilt) {
		return (S.e1 * std::cos(phi) + S.e2 * std::sin(phi)) * std::cos(tilt) + S.axis * std::sin(tilt);
	};

	const Json& gv = cfg["glow_variation"];
	const double wob = gv["wobble_ms2"].d(0);
	const Json& sp = wt["sparks"];
	int ns = int(std::lround(rng.range(sp["count"]) * std::pow(scale, 1.5)));
	for (int i = 0; i < ns; i++) {
		double phi = rng.uni(0, 6.283185307179586) + roll;
		double tilt = sp["spread_deg"].d(18) * 0.017453292519943295 * rng.normal();
		Piece pc;
		pc.kind = Piece::Spark;
		pc.life = rng.range(sp["life_s"]);
		pc.glow = sp["glow"].d(4);
		pc.width = sp["width_m"].d(0.2) * scale;
		double drag = sp["drag"].d(0.01);
		vary_glow(pc, rng, gv, drag);
		integrate(pc, S.p0, S.V + ring_dir(phi, tilt) * rng.range(sp["speed_ms"]), drag, std::min(pc.life, t_max), &rng, wob);
		S.pieces.push_back(std::move(pc));
	}

	if (wt.has("ring")) {
		const Json& rg = wt["ring"];
		int n = int(std::lround(rng.range(rg["pieces"])));
		double vr = rng.range(rg["speed_ms"]);
		double brk = rng.range(rg["break_radius_m"]) * scale;
		S.ring_break_t = brk / vr;
		double tilt0 = rg["spread_deg"].d(1.5) * 0.017453292519943295 * rng.normal();
		for (int i = 0; i < n; i++) {
			double phi = roll + 6.283185307179586 * i / n + 0.02 * rng.normal();
			double tilt = tilt0 + rg["spread_deg"].d(1.5) * 0.3 * 0.017453292519943295 * rng.normal();
			Piece pc;
			pc.kind = Piece::Rod;
			pc.ring = i;
			pc.life = rng.range(rg["life_s"]);
			pc.glow = rg["glow"].d(5);
			pc.width = rg["width_m"].d(0.25) * scale;
			double drag = 0.004;
			vary_glow(pc, rng, gv, drag);
			integrate(pc, S.p0, S.V * rg["inherit"].d(0.97) + ring_dir(phi, tilt) * (vr * rng.uni(0.97, 1.03)), drag, std::min(pc.life, t_max),
			          &rng, wob * 0.5);
			S.pieces.push_back(std::move(pc));
		}
		S.ring_n = n;
	}

	// burning pieces of the missile (lead 2026-11-24): each has its own SIZE, drawn so most are small and few are
	// large; size drives everything a viewer reads as mass. Small = light scrap: thin, dim, short-burning, slowed fast
	// by drag so it falls sooner, and pushed around by turbulence (big wobble). Large = a heavy section: keeps the
	// missile's speed, flies straight, burns long and bright with a thick trail.
	const Json& ch = wt["chunks"];
	const Json& sd = ch["size"];
	const bool sized = sd.type == Json::Obj;   // the classic look has no "size": every chunk exactly as before
	// a bigger warhead throws MORE burning pieces, each only a little bigger (lead 2026-11-24: SA-10 streamers
	// "looked massive"); at or below the reference size nothing changes
	const double big = sized ? std::max(scale, 1.0) : 1.0;
	const double pscale = sized && scale > 1.0 ? std::pow(scale, ch["size_scale_pow"].d(0.35)) : scale;   // per-piece size
	int nc = int(std::lround(rng.range(ch["count"]) * std::pow(big, ch["count_scale_pow"].d(1.5))));
	const double s_min = sd["min"].d(1.0), s_pow = sd["pow"].d(1.0);
	for (int i = 0; i < nc; i++) {
		V3 dirr = norm(rng.normal3());
		Piece pc;
		pc.kind = Piece::Chunk;
		const double s = sized ? s_min + (1.0 - s_min) * std::pow(rng.u01(), s_pow) : 1.0;   // 1 = largest section
		pc.size = s;
		pc.burn = rng.range(ch["burn_s"]) * (0.3 + 0.7 * s);
		pc.smoke_s = rng.range(ch["smoke_s"]) * (0.4 + 0.6 * s);
		pc.smoke = ch["smoke"].d(0.35) * (0.5 + 0.5 * s);
		pc.glow = ch["glow"].d(2) * (0.45 + 0.55 * s);
		if (sized) {
			pc.glow_k = rng.range(gv["brightness"], 1.0);
			pc.hue = std::clamp(rng.u01() * 0.75 + 0.35 * (1.0 - s), 0.0, 1.0);   // small bits run cooler, redder
			pc.streak_k = rng.range(gv["streak"], 1.0);
		}
		pc.r0 = ch["trail_r0_m"].d(1.4) * pscale * (0.3 + 0.7 * s);
		pc.grow = ch["trail_grow_m_per_s"].d(1.2) * pscale * (0.4 + 0.6 * s);
		pc.head_w = ch["head_width_m"].d(0.8) * pscale * (sized ? std::pow(s, 0.8) * rng.uni(0.8, 1.25) : 1.0);
		double heavy = sized ? std::clamp(0.75 * s + 0.25 * rng.u01(), 0.0, 1.0) : std::pow(rng.u01(), 0.8);  // 1 = keeps the missile's speed
		auto lerp = [](const Json& r, double k) { return r.lo() + (r.hi() - r.lo()) * k; };
		double inh = lerp(ch["inherit"], heavy), drg = lerp(ch["drag"], 1.0 - heavy) / s;   // drag per mass ~ 1/size
		double ej = rng.range(ch["eject_ms"]) * scale;
		pc.spin = rng.uni(0, 100);
		pc.wig = rng.range(ch["wiggle_m_per_s"], 0.8) / std::sqrt(s);
		pc.wig_f = rng.range(ch["wiggle_freq"], 0.11);
		const Json& tb = ch["tumble"];
		if (sized && tb.type == Json::Obj) {
			pc.tumble_f = rng.range(tb["hz"], 2.0) / std::sqrt(s);   // small pieces spin faster
			pc.lift = tb["lift"].d(0.2) * rng.uni(0.5, 1.5);
		}
		roll_ember_tail(pc, ch["ember_tail"], S.in.seed, uint64_t(i));
		const double turb_k = sized ? ch["turbulence"].d(0.0) / s : 0.0;
		if (pc.glow_end > pc.burn) {
			// an ember tail flies on past its burn: its whole path from a COPY of the shared random stream (the part up to
			// the burn is the path it would have had), while a stand-in uses up the shared stream exactly as the shorter path
			// did - nothing after the pieces (the smoke cloud's billows) changes
			Rng own = rng;
			Piece stand_in = pc;
			integrate(stand_in, S.p0, S.V * inh + dirr * ej, drg / pscale, std::min(pc.burn, t_max), &rng, 0.0, turb_k);
			integrate(pc, S.p0, S.V * inh + dirr * ej, drg / pscale, std::min(pc.glow_t(), t_max), &own, 0.0, turb_k);
		} else {
			integrate(pc, S.p0, S.V * inh + dirr * ej, drg / pscale, std::min(pc.burn, t_max), &rng, 0.0, turb_k);
		}
		S.pieces.push_back(std::move(pc));
	}

	if (wt.has("disc")) {
		const Json& dc = wt["disc"];
		auto& d = S.disc;
		d.on = true;
		d.R = rng.range(dc["radius_m"]) * scale; d.rise = dc["rise_s"].d(0.15); d.grow = dc["grow_m_per_s"].d(1.4) * scale * cfg["cloud_expand"].d(1.0);
		d.th = dc["thickness_m"].d(0.9) * scale; d.rho = dc["density"].d(3.5); d.life = rng.range(dc["life_s"]); d.roll = roll;
		d.st = read_slices(dc["stretch"], dc["carry_s"].d(0.35));
		int nb = int(dc["blobs"].d(14));
		for (int i = 0; i < std::max(nb, 1); i++) d.jitter.push_back(rng.uni(0.75, 1.25));
	}
	if (wt.has("ball")) {
		const Json& b = wt["ball"];
		auto& B = S.ball;
		B.on = true;
		B.R = rng.range(b["radius_m"]) * scale; B.rise = b["rise_s"].d(0.08); B.grow = b["grow_m_per_s"].d(1.3) * scale * cfg["cloud_expand"].d(1.0);
		B.rho = b["density"].d(2.5); B.life = rng.range(b["life_s"]) * std::pow(std::max(scale, 1.0), b["life_scale_pow"].d(0.0));
		B.burn = rng.range(b["burn_s"]) * std::sqrt(scale);
		B.glow = b["glow"].d(4); B.lumps = int(b["lumps"].d(3)); B.spread = b["lump_spread"].d(0.45);
		B.st = read_slices(b["stretch"], 0.4);
		for (int i = 0; i < 64; i++) { B.off.push_back(rng.normal3()); B.sz.push_back(rng.uni(0.7, 1.3)); }
	}
	if (wt.has("column")) {
		const Json& co = wt["column"];
		auto& C = S.column;
		C.on = true;
		C.L = rng.range(co["length_m"]) * scale; C.r = co["radius_m"].d(2.2) * scale; C.glow = co["glow"].d(3);
		C.burn = co["burn_s"].d(0.45); C.smoke = co["smoke_s"].d(6); C.rho = co["density"].d(0.5);
		C.st = read_slices(co["stretch"], co["carry_s"].d(0.35));
	}
	S.slow_s = cfg["smoke_slow_s"].d(0.0);
	S.rise_k = cfg["smoke_rise"].d(1.0); S.rise_slow_s = cfg["smoke_rise_slow_s"].d(0.0);
	const Json& bl = cfg["billow"];
	for (int i = 0; i < 8192; i++) S.billow_off.push_back(rng.normal3());
	for (int i = 0; i < 8192; i++) S.billow_sz.push_back(rng.uni(bl["size"].lo(0.35), bl["size"].hi(0.65)));
	for (int i = 0; i < 64 * 4; i++) S.trail_phase.push_back(rng.uni(0, 6.283185307179586));
	if (wt.has("flash")) {
		const Json& fl = wt["flash"];
		S.flash = {true, fl["radius_m"].d(4) * scale, fl["grow_m"].d(6) * scale, fl["glow"].d(6), fl["decay_s"].d(0.07) * std::sqrt(scale)};
	}
	if (known) add_runaway(S, *m, cfg);   // last: its own random stream, nothing above changes
	add_streamer(S, cfg);                 // also its own random stream
	add_hot_bits(S, cfg);                 // its own random stream too
	ground_hits(S, cfg);                  // after every piece flew: cuts paths at the ground; its own random stream
	// the project lead 2026-12-02: "make the streamers last as long as the cloud" - a burst's smoke trails thin out
	// over its cloud's life instead of their own shorter one. The smoke goes through the SAME widening and thinning,
	// only slower (stretch): left to widen at its old rate for three times as long, a trail became a slab of haze
	// tens of metres across - 5 ms of GPU for 400 000 tile entries where the short trails cost 0.25 ms
	if (S.ball.on && cfg["trails_last_with_cloud"].d(0.0) > 0.5)
		for (auto& pc : S.pieces)
			if ((pc.kind == Piece::Chunk || pc.kind == Piece::Motor) && pc.smoke_s > 0 && pc.smoke_s < S.ball.life) {
				// the big pieces' trails only (the project lead 2026-12-02: the thin ones, kept as long as the cloud, were
				// "a bundle of twigs behind the burst"): small pieces keep their own short trails, the largest get the
				// cloud's life, sizes between trails_last_size[0] and [1] something in between
				double k = 1.0;
				if (pc.kind == Piece::Chunk) {
					const double s0 = cfg["trails_last_size"].lo(0.55), s1 = std::max(cfg["trails_last_size"].hi(0.9), s0 + 1e-3);
					k = std::clamp((pc.size - s0) / (s1 - s0), 0.0, 1.0);
					k = k * k * (3.0 - 2.0 * k);
				}
				const double life = pc.smoke_s + (S.ball.life - pc.smoke_s) * k;
				pc.stretch = life / pc.smoke_s;
				pc.smoke_s = life;
			}
	for (auto& h : S.hits) S.life_max = std::max(S.life_max, h.t + h.life);
	for (auto& pc : S.pieces) S.life_max = std::max(S.life_max, pc.kind == Piece::Chunk || pc.kind == Piece::Motor ? std::max(pc.burn + pc.smoke_s, pc.glow_t()) : pc.life);
	if (S.disc.on) S.life_max = std::max(S.life_max, S.disc.life);
	if (S.ball.on) S.life_max = std::max(S.life_max, S.ball.life);
	if (S.column.on) S.life_max = std::max(S.life_max, S.column.smoke);
	return S;
}

// ---------------------------------------------------------------- primitives at one age
// ja / jb: joint widths (m) at a / b. A trail is a chain of tubes, each with ONE radius, density, colour and glow; with a
// hard cut at every joint the trail showed a line across it wherever those change and its fire-lit glow fell off in
// steps behind the head (the project lead 2026-12-02). A joint of width j is a smooth cross-fade over about +-j along
// the axis instead: both tubes at a joint carry the SAME width, so their weights add up to one along the chain - no
// smoke is added or lost, the values just run into each other. 0 = the plain end (a trail's start, the head)
struct Tube { V3 a, b; double s, rho; V3 col, em; double ja = 0, jb = 0; V3 no; double nk = 0;
              double lit = -1, lvl = 0; bool soot = false, fire = false, air = false; };   // air: a missile's, its texture lying in the air as soot's does (no: a's place there, lvl: how far its eddies have wound it, rad)
                // fire: its flames, laid along the tube (no: noise units at a, at b, and its flicker; lvl as a missile's)   // soot: a burning wreck's (tube_billow); no: a's place in the air (m), lvl: 0 .. 1, how far it has come apart
                // lit >= 0: dense billowing smoke (tube_billow), the share of the sun that reaches it   // no, nk: a smoke trail's bulges (tube_erosion): noise texels per metre (0 = smooth) and the lookup's offset
struct Blob { V3 c; double M[3][3]; double rho; V3 alb, col, em; double seed = -1, churn = 0; uint32_t key = 0, slot = 0xffffffffu;
              double sun_sh = -1, sky_sh = 1; };   // sun_sh >= 0: its own cloud shadow (Light::shade), lit with that instead of the light's   // slot: stable per puff over the shot's life   // seed < 0: smooth; key: stable per puff slot

// billow erosion (lead 2026-11-24: "the billows shape is the most cartoony"): smooth 3-D value noise, fixed to each
// billow (its seed) and slowly churning, thins the smoke where the ray passes through it - more towards the billow's
// edge than its core - so outlines go ragged and wispy. Smooth noise, evaluated per pixel: no grain. The GPU shader
// (impacts.hlsl blob_erosion) is a line-for-line copy; keep the two identical.
constexpr double EROSION_Q_CUT = 6.0;   // see blob_erosion
struct Noise { double amp = 0, edge = 0, freq = 1.6, on = 0, detail = 0, detail_freq = 3.1, relief = 0; V3 sun;
               double lift_top = 0;   // the relief's lift rolls off towards max(lift_top, the smoke's own colour); 0 = no limit (Light::top)
               double glow_through = 1.0;   // how strongly our smoke dims the glow behind it (1 = by all its depth; less: fire shows through)
               double lod_bias = 0;   // log2(config "detail_px"): the finest bulge detail drawn, in pixels (blob_erosion lod_of)
               double bulge_m = 0, pix_ang = 0;   // bulge_m: cap on a bulge's real size; pix_ang: one pixel's angle (0 = no fade)
               // billowing, not cotton pads (lead 2026-11-28: "looks like someone painted them on with cotton pads instead
               // of smoke billowing"); all 0 = the look before. surface: the noise sits on each billow's front surface (a 3-D
               // lump) instead of a flat decal at the ray's closest approach; shape: each billow lit as a lump (sunward side
               // bright, far side dark); crease: dark folds between the bulges; rim: thin edges glow with the sun behind;
               // sharp: crisp cauliflower outlines (more contrast at the edge); wisp + wisp_freq: a third, finer octave
               // roll: the bulges ROLL round each billow (radians per unit of churn) instead of the pattern sliding through
               // it - a sliding pattern over a fixed shape is what reads as painted on, in motion
               double surface = 0, shape = 0, crease = 0, rim = 0, sharp = 0, wisp = 0, wisp_freq = 2.4, roll = 0;
               // a burning wreck's smoke and fire (a billow whose seed is CRISP_SEED or more): its own, stronger fine detail -
               // the project lead 2026-12-17: wreck smoke "needs to look like actual burning fuel, not an oil color streak",
               // while missile smoke keeps the softer look of 12-02. config billow.noise.wreck (FrameCB.noise6)
               // a missile trail's surface (tube_billow): config missile_smoke.surface
               double b_nk = 0, b_carve = 0, b_hollow = 0, b_shade = 0, b_crease = 0;
               // a burning wreck's (the same, its own values) and its finer detail: config damage_smoke.kill.surface
               double s_carve = 0, s_strands = 0, s_shade = 0, s_crease = 0, s_fine = 0, s_old = 0, s_fire = 0, s_spin = 0, s_gone = 0, s_fspin = 0, b_spin = 0, b_fine = 0;
               double c_detail = 0, c_edge = 0, c_wisp = 0, c_sharp = 0; };
constexpr double CRISP_SEED = 4096.0;   // a billow's seed at or above this: draw it with Noise's c_* detail
inline double hash3(int x, int y, int z)
{
	uint32_t h = (uint32_t(x) * 73856093u) ^ (uint32_t(y) * 19349663u) ^ (uint32_t(z) * 83492791u);
	h ^= h >> 16; h *= 0x7feb352du; h ^= h >> 15; h *= 0x846ca68bu; h ^= h >> 16;
	return double(h) * (1.0 / 4294967295.0);
}
// billow noise baked into a tileable 64^3 texture (lead 2026-11-27: "the DCS volumetric
// clouds strike the perfect balance between detail and performance"): inverted Worley at 4, 8 and 16 cells per period
// - round cauliflower bulges, with smaller bulges on them - read with ONE trilinear lookup instead of computing value
// noise per pixel. The GPU gets the same bytes (impacts_render.hpp) and filters them in hardware; sample() is that
// filter on the CPU (texel i at integer coordinate i, wrapping).
struct NoiseTex {
	static constexpr int N = 64;
	std::vector<uint8_t> v;
	NoiseTex()
	{
		std::vector<float> f(size_t(N) * N * N);
		auto worley = [&](int x, int y, int z, int cells) {
			const int cs = N / cells;
			int cx = x / cs, cy = y / cs, cz = z / cs;
			double best = 1e9;
			for (int dz = -1; dz <= 1; dz++)
				for (int dy = -1; dy <= 1; dy++)
					for (int dx = -1; dx <= 1; dx++) {
						int gx = cx + dx, gy = cy + dy, gz = cz + dz;
						int wx = ((gx % cells) + cells) % cells, wy = ((gy % cells) + cells) % cells, wz = ((gz % cells) + cells) % cells;
						double px = (gx + hash3(wx, wy, wz + 1000 * cells)) * cs, py = (gy + hash3(wx + 77, wy, wz + 1000 * cells)) * cs,
						       pz = (gz + hash3(wx, wy + 191, wz + 1000 * cells)) * cs;
						double d = (px - x) * (px - x) + (py - y) * (py - y) + (pz - z) * (pz - z);
						best = std::min(best, d);
					}
			return 1.0 - std::min(1.0, std::sqrt(best) / cs);   // 1 at a bulge's centre
		};
		float lo = 1e9f, hi = -1e9f;
		for (int z = 0; z < N; z++)
			for (int y = 0; y < N; y++)
				for (int x = 0; x < N; x++) {
					float n = float(0.55 * worley(x, y, z, 4) + 0.30 * worley(x, y, z, 8) + 0.15 * worley(x, y, z, 16));
					f[(size_t(z) * N + y) * N + x] = n;
					lo = std::min(lo, n); hi = std::max(hi, n);
				}
		v.resize(f.size());
		for (size_t i = 0; i < f.size(); i++) v[i] = uint8_t(std::lround(255.0 * (f[i] - lo) / std::max(hi - lo, 1e-6f)));
		// what the shader reads (the project lead 2026-12-02: bulges "with so much contrast that the details look wrong" -
		// a speckle of detail finer than a pixel, unfiltered, each billow-pixel paying four lookups for it):
		// - RGBA: R = the noise; G, B, A = how it changes over 4 texels along x, y, z (128 = no change, +-127 = +-1), so
		//   the light and shade on a bulge (blob_erosion's relief) comes out of the SAME lookup as the bulge
		// - smaller copies (each texel the mean of 8): a lookup is made in the copy whose texels are about a pixel wide,
		//   so no detail is finer than the picture can show, and it grows in smoothly as a billow grows or comes nearer
		mip.resize(LEVELS);
		mip[0].resize(v.size() * 4);
		auto vb = [&](int x, int y, int z) { return int(v[(size_t(z & (N - 1)) * N + (y & (N - 1))) * N + (x & (N - 1))]); };
		for (int z = 0; z < N; z++)
			for (int y = 0; y < N; y++)
				for (int x = 0; x < N; x++) {
					uint8_t* o = &mip[0][((size_t(z) * N + y) * N + x) * 4];
					const int c = vb(x, y, z);
					auto enc = [&](int d) { return uint8_t(std::clamp(128 + int(std::lround(127.0 * d / 255.0)), 1, 255)); };
					o[0] = uint8_t(c); o[1] = enc(vb(x + 4, y, z) - c); o[2] = enc(vb(x, y + 4, z) - c); o[3] = enc(vb(x, y, z + 4) - c);
				}
		for (int l = 1; l < LEVELS; l++) {
			const int n = N >> l, m = n * 2;
			mip[l].resize(size_t(n) * n * n * 4);
			for (int z = 0; z < n; z++)
				for (int y = 0; y < n; y++)
					for (int x = 0; x < n; x++)
						for (int ch = 0; ch < 4; ch++) {
							int sum = 0;
							for (int k = 0; k < 8; k++)
								sum += mip[l - 1][((size_t(2 * z + (k >> 2)) * m + 2 * y + ((k >> 1) & 1)) * m + 2 * x + (k & 1)) * 4 + ch];
							mip[l][((size_t(z) * n + y) * n + x) * 4 + ch] = uint8_t((sum + 4) / 8);
						}
		}
	}
	static constexpr int LEVELS = 7;   // 64 .. 1 texels
	std::vector<std::vector<uint8_t>> mip;   // [level]: RGBA, (N >> level)^3 texels
	// one trilinear lookup in one copy: p in texels of the full-size texture; out: noise, then its change over 4 texels
	// along x, y, z (-1 .. 1)
	void sample_level(const V3& p, int l, double out[4]) const
	{
		const int n = N >> l;
		const double sc = 1.0 / double(1 << l);
		const double px = (p.x + 0.5) * sc - 0.5, py = (p.y + 0.5) * sc - 0.5, pz = (p.z + 0.5) * sc - 0.5;   // texel i of this copy at i
		const double fx = std::floor(px), fy = std::floor(py), fz = std::floor(pz);
		const int ix = int(fx), iy = int(fy), iz = int(fz);
		const double tx = px - fx, ty = py - fy, tz = pz - fz;
		const std::vector<uint8_t>& m = mip[size_t(l)];
		for (int ch = 0; ch < 4; ch++) {
			auto A = [&](int x, int y, int z) { return double(m[((size_t(z & (n - 1)) * n + (y & (n - 1))) * n + (x & (n - 1))) * 4 + ch]); };
			auto L = [](double a, double b, double k) { return a + (b - a) * k; };
			const double c00 = L(A(ix, iy, iz), A(ix + 1, iy, iz), tx), c10 = L(A(ix, iy + 1, iz), A(ix + 1, iy + 1, iz), tx);
			const double c01 = L(A(ix, iy, iz + 1), A(ix + 1, iy, iz + 1), tx), c11 = L(A(ix, iy + 1, iz + 1), A(ix + 1, iy + 1, iz + 1), tx);
			const double b = L(L(c00, c10, ty), L(c01, c11, ty), tz);
			out[ch] = ch == 0 ? b / 255.0 : (b - 128.0) / 127.0;
		}
	}
	// as the hardware's SampleLevel: between the two nearest copies
	void sample4(const V3& p, double lod, double out[4]) const
	{
		lod = std::clamp(lod, 0.0, double(LEVELS - 1));
		const int l0 = std::min(int(lod), LEVELS - 1), l1 = std::min(l0 + 1, LEVELS - 1);
		const double k = lod - l0;
		double a[4], b[4];
		sample_level(p, l0, a);
		if (k > 0 && l1 != l0) { sample_level(p, l1, b); for (int i = 0; i < 4; i++) a[i] += (b[i] - a[i]) * k; }
		for (int i = 0; i < 4; i++) out[i] = a[i];
	}
	double at(int x, int y, int z) const
	{
		x &= N - 1; y &= N - 1; z &= N - 1;
		return v[(size_t(z) * N + y) * N + x] / 255.0;
	}
	double sample(const V3& p) const   // trilinear, wrapping; p in texels
	{
		double fx = std::floor(p.x), fy = std::floor(p.y), fz = std::floor(p.z);
		int ix = int(fx), iy = int(fy), iz = int(fz);
		double tx = p.x - fx, ty = p.y - fy, tz = p.z - fz;
		auto L = [](double a, double b, double k) { return a + (b - a) * k; };
		double c00 = L(at(ix, iy, iz), at(ix + 1, iy, iz), tx), c10 = L(at(ix, iy + 1, iz), at(ix + 1, iy + 1, iz), tx);
		double c01 = L(at(ix, iy, iz + 1), at(ix + 1, iy, iz + 1), tx), c11 = L(at(ix, iy + 1, iz + 1), at(ix + 1, iy + 1, iz + 1), tx);
		return L(L(c00, c10, ty), L(c01, c11, ty), tz);
	}
};
inline const NoiseTex& noise_tex() { static const NoiseTex t; return t; }
// a smoke trail's bulges (the project lead 2026-12-17: the tubes "have a pattern to them. Make it perlin noise ... the
// tiling is the problem"): the baked 64^3 tile repeated every ~4 m along a missile's trail. Gradient (Perlin-style)
// noise computed where it is read instead - never repeats. One lattice cell per `cell` texels; returns the value
// (-1 .. 1, roughly) and its change per texel. impacts.hlsl gnoise_d is a line-for-line copy: keep them identical.
inline void gnoise_grad(int x, int y, int z, double g[3])
{
	uint32_t h = (uint32_t(x) * 73856093u) ^ (uint32_t(y) * 19349663u) ^ (uint32_t(z) * 83492791u);
	h ^= h >> 16; h *= 0x7feb352du; h ^= h >> 15; h *= 0x846ca68bu; h ^= h >> 16;
	g[0] = double(h & 1023u) / 511.5 - 1.0; g[1] = double((h >> 10) & 1023u) / 511.5 - 1.0; g[2] = double((h >> 20) & 1023u) / 511.5 - 1.0;
}
inline void gnoise_d(const V3& p, double out[4])   // out: value, d/dx, d/dy, d/dz (per unit of p)
{
	const double fx0 = std::floor(p.x), fy0 = std::floor(p.y), fz0 = std::floor(p.z);
	const int ix = int(fx0), iy = int(fy0), iz = int(fz0);
	const double fx = p.x - fx0, fy = p.y - fy0, fz = p.z - fz0;
	auto fade = [](double t) { return t * t * t * (t * (t * 6.0 - 15.0) + 10.0); };
	auto dfade = [](double t) { return 30.0 * t * t * (t * (t - 2.0) + 1.0); };
	const double ux = fade(fx), uy = fade(fy), uz = fade(fz), dux = dfade(fx), duy = dfade(fy), duz = dfade(fz);
	double G[8][3], v[8];
	for (int k = 0; k < 8; k++) {
		const int cx = k & 1, cy = (k >> 1) & 1, cz = (k >> 2) & 1;
		gnoise_grad(ix + cx, iy + cy, iz + cz, G[k]);
		v[k] = G[k][0] * (fx - cx) + G[k][1] * (fy - cy) + G[k][2] * (fz - cz);
	}
	// trilinear blend of the corner values with the quintic weights, and its exact derivative
	const double k0 = v[0], k1 = v[1] - v[0], k2 = v[2] - v[0], k3 = v[4] - v[0], k4 = v[0] - v[1] - v[2] + v[3],
	             k5 = v[0] - v[2] - v[4] + v[6], k6 = v[0] - v[1] - v[4] + v[5], k7 = -v[0] + v[1] + v[2] - v[3] + v[4] - v[5] - v[6] + v[7];
	out[0] = k0 + k1 * ux + k2 * uy + k3 * uz + k4 * ux * uy + k5 * uy * uz + k6 * uz * ux + k7 * ux * uy * uz;
	double gx = 0, gy = 0, gz = 0;   // the gradients' own blend
	for (int c = 0; c < 3; c++) {
		const double g0 = G[0][c], g1 = G[1][c] - G[0][c], g2 = G[2][c] - G[0][c], g3 = G[4][c] - G[0][c], g4 = G[0][c] - G[1][c] - G[2][c] + G[3][c],
		             g5 = G[0][c] - G[2][c] - G[4][c] + G[6][c], g6 = G[0][c] - G[1][c] - G[4][c] + G[5][c],
		             g7 = -G[0][c] + G[1][c] + G[2][c] - G[3][c] + G[4][c] - G[5][c] - G[6][c] + G[7][c];
		const double b = g0 + g1 * ux + g2 * uy + g3 * uz + g4 * ux * uy + g5 * uy * uz + g6 * uz * ux + g7 * ux * uy * uz;
		(c == 0 ? gx : c == 1 ? gy : gz) = b;
	}
	out[1] = gx + dux * (k1 + k4 * uy + k6 * uz + k7 * uy * uz);
	out[2] = gy + duy * (k2 + k5 * uz + k4 * ux + k7 * uz * ux);
	out[3] = gz + duz * (k3 + k6 * ux + k5 * uy + k7 * ux * uy);
}
// the trail's bulge noise at p (texels: the old tile's units), as the old lookup gave it: x = noise 0 .. 1, yzw = its
// change over 4 texels along x, y, z (-1 .. 1). Octaves of 16, 8 and 4 texels (the tile's bulge sizes); each fades
// to nothing as it gets finer than a pixel (tpp: texels per pixel) - what the tile's smaller copies did.
inline void trail_noise(const V3& p, double tpp, double s4[4])
{
	const double cells[3] = {16.0, 8.0, 4.0}, wts[3] = {0.55, 0.30, 0.15};
	double n = 0, dx = 0, dy = 0, dz = 0;
	for (int o = 0; o < 3; o++) {
		const double w = wts[o] * std::clamp(cells[o] / std::max(2.0 * tpp, 1e-9) - 0.5, 0.0, 1.0);
		if (w <= 0) continue;
		double g[4];
		gnoise_d(V3(p.x / cells[o] + 17.0 * o, p.y / cells[o] + 31.0 * o, p.z / cells[o] + 47.0 * o), g);
		n += w * g[0]; dx += w * g[1] / cells[o]; dy += w * g[2] / cells[o]; dz += w * g[3] / cells[o];
	}
	s4[0] = std::clamp(0.5 + 0.9 * n, 0.0, 1.0);
	s4[1] = std::clamp(0.9 * 4.0 * dx, -1.0, 1.0); s4[2] = std::clamp(0.9 * 4.0 * dy, -1.0, 1.0); s4[3] = std::clamp(0.9 * 4.0 * dz, -1.0, 1.0);
}
// relief (out): light on the billow's bulges - one more lookup a step towards the sun tells whether this spot is on
// a bulge's sunlit side (less smoke between it and the sun: brighter) or in a crease (darker). That light-and-shade
// pattern across every bulge is most of why DCS's clouds look detailed (lead 2026-11-27)
// t: distance along the ray (for the pixel-size fade of the finest detail); d: the ray's direction; a: d'Md (how fast
// the billow's density changes along the ray, from blob_integral)
inline double blob_erosion(const V3& rel, double q, const double M[3][3], double seed, double churn, const Noise& nz0,
                           double* relief = nullptr, double t = 0, const V3& d = V3(), double a = 1.0)
{
	Noise nzc;
	const bool crisp = seed >= CRISP_SEED;
	if (crisp) { nzc = nz0; nzc.detail = nz0.c_detail; nzc.edge = nz0.c_edge; nzc.wisp = nz0.c_wisp; nzc.sharp = nz0.c_sharp; }
	const Noise& nz = crisp ? nzc : nz0;
	if (relief) *relief = 1.0;
	if (nz.on < 0.5 || seed < 0) return 1.0;
	// an eroded billow ends at EROSION_Q_CUT: out there the noise has already thinned it to nothing except at the odd
	// bulge top (and that is under 1 % of its core), yet by area a third of a billow's pixels lie there - each paying
	// for the noise lookups. The last stretch fades out smoothly (no ring)
	if (q > EROSION_Q_CUT) return 0.0;
	const double far_fade = std::min(1.0, (EROSION_Q_CUT - q) / 1.5);
	double s = 1.0 / std::sqrt(std::max((M[0][0] + M[1][1] + M[2][2]) / 3.0, 1e-12));   // ~ the billow's sigma
	// towards the viewer, about where the ray enters the billow (~1.4 sigma in front of its closest approach at the
	// centre, nothing at its rim): the bulges sit on a lump and crowd towards its limb, as on a real billow, instead of a
	// flat pattern painted across it. Linear in q, not the exact sqrt(2 - q): that one's infinite slope at the rim made
	// the pattern race there as a cloud grew (flicker, tests "no stepping")
	const V3 rs = rel - d * (nz.surface * std::max(2.0 - q, 0.0) * 0.7071067811865476 / std::sqrt(std::max(a, 1e-12)));
	V3 rn = rs;   // where the noise is read: turned round the billow's own axis when it rolls
	if (nz.roll > 0) {
		const double ka = seed * 2.399, kb = seed * 0.618;
		const V3 k(std::sin(ka) * std::cos(kb), std::sin(kb), std::cos(ka) * std::cos(kb));
		const double th = churn * nz.roll, c = std::cos(th), sn = std::sin(th);
		rn = rs * c + cross(k, rs) * sn + k * (dot(k, rs) * (1.0 - c));
	}
	// two scales (lead 2026-11-27): the BIG bulges follow the billow (freq per sigma: its lumpy outline); the FINE
	// bulges are at most bulge_m metres, so a big cloud carries many small bulges, like real turbulent smoke, instead
	// of a small cloud's few blown up. A bulge is 16 texels.
	const double big = s / std::max(nz.freq, 1e-6);
	double fine = big / std::max(nz.detail_freq, 1e-6);
	if (nz.bulge_m > 0) fine = std::min(fine, nz.bulge_m);
	const V3 off = V3(seed * 1.713, seed * 3.171, seed * 0.931) + V3(7.0, -4.0, 11.0) * (nz.roll > 0 ? 0.0 : churn);
	V3 x = rn * (16.0 / big) + off, xf = rn * (16.0 / fine) + off * 1.7 + V3(17.3, 5.1, 29.7);
	// detail smaller than a few pixels only shimmers (grain): the fine bulges and their relief fade out with distance
	double pix = nz.pix_ang * std::max(t, 0.0);
	double wd = pix > 0 ? std::clamp(fine / pix / 3.0 - 0.5, 0.0, 1.0) : 1.0;
	double wr = pix > 0 ? std::clamp(big / 4.0 / pix / 1.5 - 0.5, 0.0, 1.0) : 1.0;
	const NoiseTex& T = noise_tex();
	// which copy of the texture a lookup reads (NoiseTex): the one whose texels are about detail_px pixels wide for
	// bulges of this size (16 texels a bulge), so nothing finer than that reaches the picture
	auto lod_of = [&](double size) { return pix > 0 ? std::max(0.0, std::log2(std::max(pix * 16.0 / size, 1e-9)) + nz.lod_bias) : 0.0; };
	// a lookup is made only where it shows (the fine bulges fade out with distance, wd), and each brings its own light
	// and shade along: far bursts - most of them, in a fight - cost one lookup per billow and pixel, near ones two
	double s4[4], f4[4] = {0, 0, 0, 0};
	T.sample4(x, lod_of(big), s4);
	double n = s4[0];     // the billow's bulges
	double nd = n;        // the fine bulges
	if (wd > 0) { T.sample4(xf, lod_of(fine), f4); nd = f4[0]; }
	double e = std::clamp(q / 3.0, 0.0, 1.0);
	// the finest octave: wisps that fray the edges (fades out below ~1.5 pixels like the fine bulges)
	double nw = 1.0, ww = 0.0;
	if (nz.wisp > 0) {
		const double fw = fine / std::max(nz.wisp_freq, 1e-6);
		ww = pix > 0 ? std::clamp(fw / pix / 1.5 - 0.5, 0.0, 1.0) : 1.0;
		double w4[4];
		T.sample4(rn * (16.0 / fw) + off * 2.3 + V3(3.7, 23.1, 11.9), lod_of(fw), w4);
		nw = w4[0];
	}
	if (relief && (nz.relief > 0 || nz.shape > 0 || nz.crease > 0 || nz.rim > 0)) {
		double rl = 1.0;
		if (nz.relief > 0) {   // light and shade across both: big lumps, and the fine bulges on them
			// how the noise changes a step (4 texels) towards the sun, from the lookup's own G, B, A
			double rb = nz.sun.x * s4[1] + nz.sun.y * s4[2] + nz.sun.z * s4[3], rf = nz.sun.x * f4[1] + nz.sun.y * f4[2] + nz.sun.z * f4[3];
			rl = 1.0 - nz.relief * (wr * rb * 2.4 + wd * rf * 1.6);
		}
		if (nz.shape > 0) {   // the billow as a lump: its surface normal (the density's gradient) towards the sun
			const V3 g(M[0][0] * rs.x + M[0][1] * rs.y + M[0][2] * rs.z, M[1][0] * rs.x + M[1][1] * rs.y + M[1][2] * rs.z,
			           M[2][0] * rs.x + M[2][1] * rs.y + M[2][2] * rs.z);
			const double gl = len(g);
			if (gl > 1e-12) rl += nz.shape * dot(g, nz.sun) / gl;
		}
		// dark folds between the bulges, bulge tops a little brighter: about the same brightness overall
		if (nz.crease > 0) rl *= 1.0 + nz.crease * (std::min(1.0, (0.65 * n + 0.35 * (n + (nd - n) * wd)) * 1.6) - 0.75) * 1.33;
		if (nz.rim > 0) {   // a thin edge with the sun behind it: light scattered forward through it
			const double b = std::max(0.0, dot(d, nz.sun));
			rl += nz.rim * e * b * b * b * b;
		}
		const bool old = nz.shape <= 0 && nz.crease <= 0 && nz.rim <= 0;
		*relief = std::clamp(rl, old ? 0.45 : 0.3, old ? 1.35 : 1.5);
	}
	double v = 1.0 + nz.amp * (2.0 * n - 1.0) - nz.edge * e * (1.0 - n) * 2.0 - nz.detail * wd * (1.0 - nd) * (0.25 + e) -
	           nz.wisp * ww * (1.0 - nw) * e * 1.5;
	if (nz.sharp > 0) v = 0.5 + (v - 0.5) * (1.0 + 4.0 * nz.sharp * e);   // crisp outlines: steeper towards the edge
	return std::clamp(v, 0.0, 1.0) * far_fade;
}

// lit smoke colours are FINAL-PICTURE colours (the shader turns them into DCS's HDR through its tone curve). Above the
// display's white they would clip channel by channel: blown-out white, and red/green/blue clipping at different points
// across a cloud's edge gave colour fringes (lead 2026-11-27: "completely blown out in sun light ... a weird rainbow
// around their edges"). This rolls the brightest channel off smoothly towards `top` and scales all three together:
// brightness saturates, the hue never shifts.
inline V3 soft_clip(const V3& c, double knee = 0.7, double top = 0.95)
{
	double m = std::max({c.x, c.y, c.z});
	if (m <= knee) return c;
	double w = top - knee;
	double m2 = knee + w * std::tanh((m - knee) / w);
	return c * (m2 / m);
}

// haze between the camera and the smoke (the project lead 2026-12-02: "the explosion clouds aren't partially occluded by
// haze"): our smoke is drawn after the game has hazed its scene, so a distant burst kept full contrast. The air's
// transmittance T from the camera to the smoke comes from the game's own haze coefficients (Rayleigh and aerosol
// extinction per km with their scale heights, plus its fog layer); the haze's own light is added as the game adds it,
// in the linear HDR scene, not in display values (added after the tone curve it barely showed, and a modelled colour
// came out a blue smudge in white haze): smoke_hdr T + (1 - T) I, with I the game's haze radiance measured in its HDR
// scene just above the horizon behind the burst. Colours go to HDR and back with DCS's current exposure.
inline double srgb_dec1(double c) { c = std::clamp(c, 0.0, 1.0); return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4); }
inline double srgb_enc1(double c) { c = std::clamp(c, 0.0, 1.0); return c <= 0.0031308 ? c * 12.92 : 1.055 * std::pow(c, 1.0 / 2.4) - 0.055; }
inline double aces1(double x) { x = std::max(x, 0.0); return std::clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0); }
inline double aces_inv_1(double y)
{
	y = std::clamp(y, 0.0, 0.99);
	const double a = 2.51 - 2.43 * y, b = 0.03 - 0.59 * y, c = -0.14 * y;
	return (-b + std::sqrt(b * b - 4 * a * c)) / (2 * a);
}
// the two curves every hazed shape goes through, six powers of them, from tables: a display value -> the scene's light
// (aces_inv_1(srgb_dec1(c))), and back (srgb_enc1(aces1(x)), by sqrt(x / (1 + x))). Within 1/10000 of the real ones (tested)
struct ToneTables {
	static constexpr int N = 4096;
	float lin[N + 2], disp[N + 2];
	ToneTables()
	{
		for (int i = 0; i <= N + 1; i++) {
			const double u = std::min(double(i) / N, 1.0);
			lin[i] = float(aces_inv_1(srgb_dec1(u)));
			disp[i] = float(srgb_enc1(aces1(u < 1.0 ? u * u / (1.0 - u * u) : 1e12)));
		}
	}
	static double at(const float* t, double u) { const double x = std::clamp(u, 0.0, 1.0) * N; const int i = int(x); return t[i] + (double(t[i + 1]) - t[i]) * (x - i); }
	double to_light(double c) const { return at(lin, c); }
	double to_display(double x) const { x = std::max(x, 0.0); return at(disp, x < 1e9 ? std::sqrt(x / (1.0 + x)) : 1.0); }
};
inline const ToneTables& tone_tables() { static const ToneTables t; return t; }
struct Haze {
	bool on = false;
	V3 bR, bMe;                      // extinction per metre at sea level: Rayleigh, aerosol
	double HR = 8000, HM = 1200;     // scale heights (m)
	double fog_k = 0, fog_top = 0;   // ground fog: extinction per metre below fog_top (m above sea level), 0 = none
	V3 cam;                          // camera (m, y = altitude)
	double exposure = 0;             // DCS's current exposure (0: unknown - no haze)
	bool measured = false;
	V3 I_hdr;                        // the game's haze radiance behind this burst (HDR scene units)
	double gain = 1.0;
	double camR = -1, camM = -1;     // exp(-camera height / HR), / HM: kept by prepare() (< 0: worked out each time)
	void prepare() { camR = std::exp(-std::max(cam.y, 0.0) / HR); camM = std::exp(-std::max(cam.y, 0.0) / HM); }
	V3 trans(const V3& p) const
	{
		const V3 d = p - cam;
		const double L = len(d);
		if (L < 1.0) return V3(1, 1, 1);
		const double h0 = std::max(cam.y, 0.0), h1 = std::max(p.y, 0.0), dh = h1 - h0;
		auto od = [&](double H, double at_cam) {   // integral of exp(-h/H) along the straight path (flat earth: fine to tens of km)
			if (std::fabs(dh) < 1e-3 * H) return L * std::exp(-0.5 * (h0 + h1) / H);
			return L * H / dh * ((at_cam >= 0 ? at_cam : std::exp(-h0 / H)) - std::exp(-h1 / H));
		};
		double ofog = 0;
		if (fog_k > 0 && fog_top > 0) {   // the part of the path below the fog top
			const double lo = std::min(h0, h1), hi = std::max(h0, h1);
			const double frac = hi <= fog_top ? 1.0 : (lo >= fog_top ? 0.0 : (fog_top - lo) / std::max(hi - lo, 1e-6));
			ofog = fog_k * L * frac;
		}
		const V3 tau = bR * od(HR, camR) + bMe * od(HM, camM) + V3(ofog, ofog, ofog);
		return V3(std::exp(-tau.x), std::exp(-tau.y), std::exp(-tau.z));
	}
	void apply(const V3& p, V3& col, V3& em) const
	{
		if (!on || !measured || exposure <= 0) return;
		const V3 T = trans(p);
		const ToneTables& tt = tone_tables();
		// the smoke's own light loses blue first (T per channel); the haze it takes on is the game's own picture behind it
		// (I_hdr), which already carries the game's blue of distance - weighed by ONE grey share, 1 - T's luminance. Per
		// channel it counted the blue twice: a black plume ~40 km off came out navy (28, 45, 83) in front of ground of
		// (144, 176, 208), twice as saturated as the game's own haze at that distance (the project lead 2026-12-18: "the
		// trails have a blue hue to them")
		const double tl = std::clamp(0.2126 * T.x + 0.7152 * T.y + 0.0722 * T.z, 0.0, 1.0);
		auto one = [&](double c, double t, double I) {
			const double h = tt.to_light(c) / exposure;          // our display value -> DCS's HDR scene
			return std::min(tt.to_display((h * t + (1 - tl) * I * gain) * exposure), 0.98);
		};
		col = V3(one(col.x, T.x, I_hdr.x), one(col.y, T.y, I_hdr.y), one(col.z, T.z, I_hdr.z));
		em = mul(em, T);
	}
};

struct Light {
	V3 sun, sky, smoke_alb, soot_alb, sun_dir;
	static constexpr int CFG_SLOT = 0;
	explicit Light(const Json& cfg)
	{
		const Json& L = cfg["light"];
		auto v = [](const Json& a, V3 def) { return a.type == Json::Arr && a.arr.size() >= 3 ? V3(a[0].d(), a[1].d(), a[2].d()) : def; };
		sun = v(L["sun"], V3(1.6, 1.41, 1.15));
		sky = v(L["sky"], V3(0.36, 0.46, 0.66));
		// sun_white (0..1): white smoke stays white in full sun (the project lead 2026-12-18 on missile smoke: "under cloud it
		// looks right, in bright sunlight it looks too beige or grey"); a low sun's warmth (live_sun below) still comes on
		// top. The sun is turned towards the colour that makes the WHOLE sunlit light (lit(): sun x 0.6 + sky x 0.9) a
		// neutral of the same brightness - not towards a neutral sun: with the sun alone neutral, the blue sky's share
		// tinted every sunlit trail sky-blue (the project lead 2026-12-18: "the trails have a blue hue to them"; measured
		// 0.83 : 0.90 : 1 in a capture, against 0.81 : 0.88 : 1 from these weights). In shade (the sun taken away) the
		// sky's blue still shows, as the game's own shaded ground does.
		if (const double sw = std::clamp(L["sun_white"].d(0.0), 0.0, 1.0); sw > 0) {
			// (the sun that makes ws x sun + wk x sky neutral at the same brightness)
			auto neutral_sun = [&](double ws, double wk) {
				const V3 all = sun * ws + sky * wk;
				const double l = 0.2126 * all.x + 0.7152 * all.y + 0.0722 * all.z;
				const V3 n = (V3(l, l, l) - sky * wk) * (1.0 / ws);
				return sun * (1.0 - sw) + V3(std::max(n.x, 0.0), std::max(n.y, 0.0), std::max(n.z, 0.0)) * sw;
			};
			const V3 s69 = neutral_sun(0.6, 0.9), s11 = neutral_sun(1.0, 1.0);
			// lit() weighs sun and sky 0.6 : 0.9 (trails), light_blobs 1 : 1 (puffs in the open): each its own neutral - one
			// sun for both left the puffs warm, and the roll-off then made full sun read dimmer than light shade
			blob_sun = V3(s69.x > 1e-9 ? s11.x / s69.x : 1.0, s69.y > 1e-9 ? s11.y / s69.y : 1.0, s69.z > 1e-9 ? s11.z / s69.z : 1.0);
			sun = s69;
		}
		smoke_alb = v(L["smoke_albedo"], V3(0.55, 0.53, 0.50));
		soot_alb = v(L["soot_albedo"], V3(0.05, 0.05, 0.055));
		double az = L["sun_dir_deg"]["azimuth"].d(120) * 0.017453292519943295;
		double el = L["sun_dir_deg"]["elevation"].d(35) * 0.017453292519943295;
		sun_dir = V3(std::cos(el) * std::cos(az), std::sin(el), std::cos(el) * std::sin(az));
		sun_floor = L["sun_floor"].d(0.2); sky_floor = L["sky_floor"].d(0.35); floor_fall = L["sun_floor_fall"].d(0.25);
		knee = L["smoke_knee"].d(0.7); top = std::max(L["smoke_top"].d(0.95), knee + 0.01);
		overcast = L["overcast_light"].d(0.0);
		shadow_display = std::clamp(L["shadow_display"].d(1.0), 0.0, 1.0);
		overcast_grey = L["overcast_grey"].d(0.0);
		expo_sunny = std::max(0.0, L["shade_exposure"]["sunny"].d(0.0)); expo_max = std::max(1.0, L["shade_exposure"]["max_x"].d(4.0)); expo_over = std::max(1.0, L["shade_exposure"]["overcast_x"].d(1.0));
		// the mission's real sun, written into the frame's settings by the core from the hook's date / time / place:
		// its direction, no sunlight below the horizon, warmer near it, and the sky's light falling to night_sky at night
		const Json& ls = L["live_sun"];
		if (ls.type == Json::Obj) {
			const double e = ls["elevation"].d(35), a = ls["azimuth"].d(120) * 0.017453292519943295, er = e * 0.017453292519943295;
			live_el = e; live_expo = ls["exposure"].d(0);
			sun_dir = V3(std::cos(er) * std::cos(a), std::sin(er), std::cos(er) * std::sin(a));
			auto ss = [](double a0, double a1, double x) { double t = std::clamp((x - a0) / (a1 - a0), 0.0, 1.0); return t * t * (3 - 2 * t); };
			const double warm = 0.8 * ss(12.0, 0.0, e);
			const V3 tint = v(L["low_sun_tint"], V3(1.0, 0.78, 0.55));
			// the sun fades over light.sun_fade_deg (default -2.5..+2.5): DCS still lights the world with a low, reddened sun
			// right down to the horizon (lead 2026-11-28: twilight bursts "still on the dark side" - with -1..+5 only ~12%
			// of the sun reached the smoke at +0.3 deg)
			const double f0 = L["sun_fade_deg"].lo(-2.5), f1 = L["sun_fade_deg"].hi(2.5);
			sun = mul(sun, V3(1, 1, 1) * (1 - warm) + tint * warm) * ss(f0, std::max(f1, f0 + 0.1), e);
			const double night = L["night_sky"].d(0.03);
			const V3 sky_day = sky;
			sky = sky * (night + (1 - night) * ss(-12.0, 6.0, e));
			// DCS's own sky, measured in its picture (core: apply_live_sun): where DCS's atmosphere is brighter than
			// the curve above (dusk, dawn) its light and colour win; never brighter than the configured day sky
			// only with the sun low (fading in from 8 deg down to -2): by day the configured look stays exactly as it was -
			// there the measured sky tied with the curve and flickered the smoke sky-blue (lead 2026-11-28). Part of DCS's
			// sky colour only (sky_from_dcs_saturation), so twilight smoke takes the sky's tint without turning sky-blue
			const double w = ss(8.0, -2.0, e);
			if (ls["sky"].type == Json::Arr && w > 0) {
				auto lum = [](const V3& c) { return 0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z; };
				V3 m = v(ls["sky"], sky);
				const double sat = std::clamp(L["sky_from_dcs_saturation"].d(0.6), 0.0, 1.0);
				m = V3(1, 1, 1) * lum(m) * (1 - sat) + m * sat;
				if (lum(m) > lum(sky_day)) m = m * (lum(sky_day) / lum(m));
				if (lum(m) > lum(sky)) sky = sky * (1 - w) + m * w;
			}
		}
	}
	V3 lit(const V3& alb) const { return clip(mul(alb, sun * 0.6 + sky * 0.9)); }
	V3 blob_sun = V3(1, 1, 1);   // light_blobs' sun = sun x this (sun_white: its own neutral for its 1 : 1 weights)
	// the brightest smoke rolls off from knee towards top (display values): a greyer smoke without sunlit sides that
	// blow out cloud-white (the project lead 2026-12-02)
	V3 clip(const V3& c) const
	{
		const V3 d = soft_clip(c, knee, top) * dim;
		if (expo_k <= 1.0 + 1e-9) return d;
		const ToneTables& tt = tone_tables();
		auto up = [&](double x) { return tt.to_display(tt.to_light(x) * expo_k); };
		return soft_clip(V3(up(d.x), up(d.y), up(d.z)), knee, top);
	}
	// smoke in a cloud's shadow, as the game exposes it (the project lead 2026-12-20: "missile trails look too grey under
	// overcast"). Our colours are final-picture values, right for the exposure of a sunny scene: under scattered cloud the
	// shade stays dark beside the sunlit ground. Under a solid overcast DCS exposes the whole picture up (measured: sunny
	// 0.28 .. 0.44, overcast 0.77 .. 1.16) and its ground comes back to a normal brightness; our smoke stayed at its
	// sunny-day shade. Its light in the shade now goes up by the same factor, through the game's own tone curve
	// (shade_exposure.sunny: the exposure it was set at, max_x: the most it goes up; sunny 0 = off), and as far as it does the
	// shade is an overcast's, whose light is white, not blue sky's, and overcast_x brighter (it comes from the whole deck and
	// scatters round in the smoke). By day only: a dark sky's light is live_sun's.
	double expo_sunny = 0, expo_max = 4.0, expo_over = 1.0, expo_k = 1.0, live_expo = 0, live_el = 35;
	// under a cloud's shadow, the picture value itself (after the roll-off) falls to shadow_display x its sunlit value
	// in full shadow (the project lead 2026-12-18, a capture: white missile smoke climbing through a cloud's shadow stayed
	// white - its sunlit light is far past the roll-off, so taking the sun away first barely showed: 0.88 -> 0.77, and
	// half shade came out brighter than full sun). 1 = no such dimming (the light's shading alone). dim: set by shade()
	double shadow_display = 1.0, dim = 1.0;
	double knee = 0.7, top = 0.95;
	// under a cloud's shadow (the project lead 2026-12-02: shadowed smoke read "like a flak explosion under clouds"):
	// the sunlight the cloud takes away comes back in part as the cloud's own flat, neutral light, overcast x its
	// brightness, lighting the smoke from all round as the sky does
	double overcast = 0.0;
	double overcast_grey = 0.0;   // how far shadowed smoke's sky light turns from sky-blue to neutral grey
	void shade(double sun_shade, double sky_shade)
	{
		dim = 1.0 - (1.0 - shadow_display) * std::clamp(1.0 - sun_shade, 0.0, 1.0);
		double white = 0;
		if (expo_sunny > 0 && live_expo > 0) {
			const double x = std::clamp(live_expo / expo_sunny, 1.0, expo_max), day = std::clamp((live_el - 2.0) / 10.0, 0.0, 1.0);
			white = day * std::clamp(x - 1.0, 0.0, 1.0);
			expo_k = std::pow(x * (1.0 + (expo_over - 1.0) * white), day * std::clamp(1.0 - sun_shade, 0.0, 1.0));
		}
		const V3 lost = sun * (1.0 - sun_shade);
		const double l = 0.2126 * lost.x + 0.7152 * lost.y + 0.0722 * lost.z;
		sun = sun * sun_shade;
		sky = sky * sky_shade;
		// under the cloud the blue sky is hidden too: its light goes towards a neutral grey, overcast_grey x the
		// shadow's depth (the project lead 2026-12-02: a shadowed burst in rain read slate blue against white rain haze)
		const double g = 0.2126 * sky.x + 0.7152 * sky.y + 0.0722 * sky.z, k = std::clamp(std::max(overcast_grey, white) * (1.0 - sun_shade), 0.0, 1.0);
		sky = sky * (1.0 - k) + V3(g, g, g) * k + V3(l, l, l) * overcast;
	}
	double floor_fall = 0.25;   // how fast that scattered sunlight dies away with the smoke in the way
	double sun_floor = 0.2, sky_floor = 0.35;   // light that still reaches shadowed smoke (multiple scattering)
};

// Gaussian ellipsoid with orthonormal axes R (columns) and radii sig: M = R diag(1/sig^2) R^T
inline void make_M(const V3 axes[3], const V3& sig, double M[3][3])
{
	double s[3] = {1.0 / (sig.x * sig.x), 1.0 / (sig.y * sig.y), 1.0 / (sig.z * sig.z)};
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++) {
			double v = 0;
			for (int k = 0; k < 3; k++) v += axes[k][i] * s[k] * axes[k][j];
			M[i][j] = v;
		}
}

inline double erf_as(double x) { return std::erf(x); }
// where a primitive stops costing anything (the shader has the same cuts, impacts.hlsl): a ray that passes more than
// ~3.5 sigma from a billow's centre or a tube's axis (exp(-12): 6 millionths of its peak; binning already ends at 3
// sigma), or beyond a tube's end by more than 3 x its own end softness plus 2.2 x its joint width there (under a
// 1000th of the tube left), gets nothing from it. Most of a tile's (primitive, pixel) pairs end here, before the
// error functions, the billow noise and the layering
constexpr double BLOB_Q_CUT = 12.0, TUBE_Q_CUT = 12.0, TUBE_END_CUT = 3.0, TUBE_JOINT_CUT = 2.2;

// integral of exp(-(x-c)'M(x-c)) along o + t d, t in (0, zmax); also the t of the peak
inline double blob_integral(const V3& o, const V3& d, const V3& c, const double M[3][3], double zmax, double* t_peak = nullptr,
                            double* q_min = nullptr, double* a_out = nullptr)
{
	V3 w = o - c;
	V3 Md(M[0][0] * d.x + M[0][1] * d.y + M[0][2] * d.z, M[1][0] * d.x + M[1][1] * d.y + M[1][2] * d.z, M[2][0] * d.x + M[2][1] * d.y + M[2][2] * d.z);
	V3 Mw(M[0][0] * w.x + M[0][1] * w.y + M[0][2] * w.z, M[1][0] * w.x + M[1][1] * w.y + M[1][2] * w.z, M[2][0] * w.x + M[2][1] * w.y + M[2][2] * w.z);
	double a = std::max(dot(Md, d), 1e-12), b = dot(Md, w), cc = dot(Mw, w);
	double t0 = -b / a, sa = std::sqrt(a);
	if (t_peak) *t_peak = t0;
	if (a_out) *a_out = a;
	const double q = std::max(cc - b * b / a, 0.0);
	if (q_min) *q_min = q;
	if (q > BLOB_Q_CUT) return 0.0;   // the ray passes well outside the billow
	double core = std::sqrt(3.141592653589793 / a) * 0.5 * std::exp(-q);
	double win = erf_as(sa * (zmax - t0)) - erf_as(sa * (0.0 - t0));
	return core * std::clamp(win, 0.0, 2.0);
}

// integral of exp(-r^2/s^2) along the ray for a Gaussian tube around a..b (erf-windowed to the segment and depth)
// a tube end's cross-fade width: a joint's own, or at a free end (no joint: where the smoke starts or stops - a motor
// cutting out, the burst) the tube's radius, as the smoke thins at its edge (the project lead 2026-12-18: "our smoke ends
// with a hard square edge" - seen from the side the ends' softness wa is ~0). The shader and the binning use the same
inline double tube_end_w(double j, double s) { return j > 0 ? j : s; }
inline double tube_integral(const V3& o, const V3& d, const V3& a, const V3& b, double s, double zmax, double* t_close = nullptr,
                            double ja = 0, double jb = 0, double* q_out = nullptr)
{
	ja = tube_end_w(ja, s); jb = tube_end_w(jb, s);
	V3 ax = b - a;
	double L = std::max(len(ax), 1e-6);
	V3 u = ax / L;
	V3 w0 = a - o;
	double du = dot(d, u);
	double sin2 = std::max(1.0 - du * du, 1e-6);
	double wd = dot(w0, d), wu = dot(w0, u);
	double t_r = (wd - du * wu) / sin2, s_l = (du * wd - wu) / sin2;
	double D2 = std::max(dot(w0, w0) - wd * t_r + wu * s_l, 0.0);
	double sn = std::sqrt(sin2);
	if (t_close) *t_close = t_r;
	if (q_out) *q_out = D2 / (s * s);
	double I = 0.0;
	// the ends: as soft as the tube's own roundness seen along the ray (wa), and at a joint its cross-fade width on top
	double wa = s * std::max(std::fabs(du), 1e-3) / sn + 1e-6;
	double w0e = std::sqrt(wa * wa + ja * ja), w1e = std::sqrt(wa * wa + jb * jb);
	if (D2 <= TUBE_Q_CUT * s * s && s_l >= -(TUBE_END_CUT * wa + TUBE_JOINT_CUT * ja) && s_l <= L + TUBE_END_CUT * wa + TUBE_JOINT_CUT * jb) {   // (else well clear of the tube, or beyond an end)
		double full = 1.7724538509055159 * s / sn * std::exp(-D2 / (s * s));
		double win = 0.5 * (erf_as((L - s_l) / w1e) + erf_as(s_l / w0e));
		full = std::min(full * std::clamp(win, 0.0, 1.0), L + 2 * s + ja + jb);
		double wz = s / sn + 1e-6;
		double occl = 0.5 * (1 + erf_as((zmax - t_r) / wz)) * 0.5 * (1 + erf_as(t_r / wz));
		I = full * occl;
	}
	// a ray nearly along the tube (the project lead 2026-12-18: "psychadelic double concentric ring fields", a ring dipole
	// where a trail or column points): the nearest point to the axis is a 0/0 there, and the ends' softness (wa) grew as
	// 1/sin, so every segment's smoke leaked along its whole infinite axis and each end drew a ring through the point the
	// axis aims at. Below sin 0.3 the smoke is summed along the ray instead - the exact density at 9 points over the
	// stretch level with the segment (ends and joints as linear cross-fades at least one sample apart, so adjacent
	// segments still add up to one), in front of the scene and within 3 spreads of its peak - which also gives where it
	// lies (its depth and distance from the axis, for the noise and the depth order); blended in below sin 0.3.
	if (sn < 0.3) {
		const double hh = std::clamp((sn - 0.1) / 0.2, 0.0, 1.0), hb = hh * hh * (3.0 - 2.0 * hh);
		const double sig = s / (sn * 1.4142135623730951);
		const double adu = std::max(std::fabs(du), 1e-3);
		double e0 = ja, e1 = jb;
		double ta = (wu - e0) / du, tb = (L + e1 + wu) / du;   // where the ray is level with the ends (s(t) = t du - wu)
		double A = std::max({std::min(ta, tb), t_r - 3.0 * sig, 0.0}), B = std::min({std::max(ta, tb), t_r + 3.0 * sig, zmax});
		const double hs = std::max(B - A, 0.0) / 8.0 * adu;   // the samples' spacing along the axis
		e0 = std::max(ja, hs); e1 = std::max(jb, hs);
		ta = (wu - e0) / du; tb = (L + e1 + wu) / du;
		A = std::max({std::min(ta, tb), t_r - 3.0 * sig, 0.0}); B = std::min({std::max(ta, tb), t_r + 3.0 * sig, zmax});
		double In = 0.0, tn = t_r, qn = D2 / (s * s);
		if (B > A) {
			const double h = (B - A) / 8.0;
			double sw = 0, swt = 0, swq = 0;
			for (int k = 0; k < 9; k++) {
				const double tk = A + h * k;
				const V3 pk = d * tk - w0;
				const double sk = dot(pk, u);
				const double dist2 = std::max(dot(pk, pk) - sk * sk, 0.0);
				const double ramp = std::clamp((sk + e0) / (2.0 * e0), 0.0, 1.0) * std::clamp((L + e1 - sk) / (2.0 * e1), 0.0, 1.0);
				const double wk = std::exp(-dist2 / (s * s)) * ramp * ((k == 0 || k == 8) ? 0.5 : 1.0);
				sw += wk; swt += wk * tk; swq += wk * dist2;
			}
			In = sw * h;
			if (sw > 1e-300) { tn = swt / sw; qn = swq / sw / (s * s); }
		}
		I = In * (1.0 - hb) + I * hb;
		if (t_close) *t_close = tn * (1.0 - hb) + t_r * hb;
		if (q_out) *q_out = qn * (1.0 - hb) + (D2 / (s * s)) * hb;
	}
	return I;
}

struct Prims {
	std::vector<Tube> tubes;
	std::vector<Blob> blobs;
	std::vector<Blob> occ;   // shadow casters: one soft envelope per billow cluster (fixed count: no flips as puffs drop)
	Noise nz;   // billow erosion settings (config "billow.noise")
	int layers = 0;   // config "smoke_layers": > 0 = nearer smoke hides the smoke behind it (KBuf); 0 = averaged
	double layer_sharp = 1.0;   // config "smoke_layer_sharp" (KBuf::sharp)
	// smoke in depth order (DepthBins): order_k > 0 = on - the bins' scale, log(distance) of the first bin's centre and
	// bins per unit of log(distance); 0 = KBuf as before. Per frame (the renderer sets it; shade() reads it)
	double order_lo = 0, order_k = 0;
};

// one frame's primitives from every burst on screen: the shapes, AND the settings the shader draws them with (billow
// noise, smoke layering). The settings are per frame, not per shape: the first burst that has billow noise sets it
// (a burst without - the classic look - keeps smooth billows by its seeds, whatever the frame's setting), and the
// frame layers as deep as its most layered burst. (Until 2026-12-02 the renderer joined only the shapes: the frame's
// settings stayed at their defaults, so in DCS no billow was ever eroded or lit by its bulges and no smoke layered.)
inline void merge(Prims& all, const Prims& p)
{
	all.tubes.insert(all.tubes.end(), p.tubes.begin(), p.tubes.end());
	all.blobs.insert(all.blobs.end(), p.blobs.begin(), p.blobs.end());
	if (all.nz.on < 0.5 && p.nz.on > 0.5) all.nz = p.nz;
	if (p.layers > all.layers) all.layer_sharp = p.layer_sharp;
	all.layers = std::max(all.layers, p.layers);
	if (p.order_k > 0 && all.order_k <= 0) { all.order_lo = p.order_lo; all.order_k = p.order_k; }
}

// Smoke layering (lead 2026-11-28: billows "painted on with cotton pads"). Without it a pixel's smoke colour is the
// optical-depth-weighted AVERAGE of everything along the ray: a dense billow in front does not hide the ones behind,
// so every billow's light and shade is averaged into one flat colour - no depth, no billow standing out against the
// rest. With it each pixel keeps its nearest K contributions (the rest lumped together behind them) and composites
// them front to back. The order is soft: how much of contribution i lies in front of j is a smooth function of their
// distances along the ray and their depths there, so two billows crossing never leave a seam. Only the colour
// changes: the opacity is still 1 - exp(-total optical depth). K = 0: exactly the average. The shader (impacts.hlsl
// kb_add / kb_colour) is a line-for-line copy and sees the contributions in the same order (tubes, then blobs).
struct KBuf {
	// (the project lead 2026-12-02: "hard edges inside the puff where the billows intersect", "almost seems like z
	// fighting": this used to KEEP the nearest K contributions and lump the rest behind them - which billows were kept
	// flipped from one pixel to the next. A first replacement weighed each contribution by exp(-k depth): a wisp of
	// nothing far in front then outweighed the whole cloud behind it - sharp flecks.)
	// Nothing is picked and nothing can run away: the pixel's smoke has a mean colour, a mean depth, a spread in depth,
	// and a TREND of colour with depth (all weighted by how much smoke each contribution adds). The colour drawn is the
	// trend read off towards the front of the smoke - `sharp` spreads in front of its middle when the smoke is opaque,
	// at its middle (the plain average) when it is thin. Two billows passing each other swap smoothly; a faint
	// contribution counts for as little as it adds, wherever it is.
	double sharp = 0;                    // config "smoke_layer_sharp" (0 = plain average)
	bool any = false;
	double t0 = 0;                       // the first depth (sums are taken about it: small numbers)
	double ftau = 0, mt = 0, mtt = 0, mww = 0;   // sums of tau, tau dt, tau dt^2, tau w^2
	V3 fc, ct;                           // sums of tau c, tau c dt
	V3 cmin, cmax;                       // the darkest and brightest colour among the contributions (per channel)
	explicit KBuf(int layers, double sharp_ = 1.0) : sharp(layers > 0 ? std::max(sharp_, 0.0) : 0.0) {}
	void add(double tau_i, double t_i, double w_i, const V3& c_i)
	{
		if (!any) { any = true; t0 = t_i; cmin = c_i; cmax = c_i; }
		else { cmin = V3(std::min(cmin.x, c_i.x), std::min(cmin.y, c_i.y), std::min(cmin.z, c_i.z)); cmax = V3(std::max(cmax.x, c_i.x), std::max(cmax.y, c_i.y), std::max(cmax.z, c_i.z)); }
		const double dt = t_i - t0;
		ftau += tau_i; fc += c_i * tau_i;
		mt += tau_i * dt; mtt += tau_i * dt * dt; mww += tau_i * w_i * w_i;
		ct += c_i * (tau_i * dt);
	}
	V3 colour() const   // the smoke's colour (not multiplied by its opacity)
	{
		if (ftau <= 1e-12) return V3();
		const V3 avg = fc * (1.0 / ftau);
		if (sharp <= 0) return avg;
		const double mean = mt / ftau;
		const double var = std::max(mtt / ftau - mean * mean, 0.0) + mww / ftau;   // spread in depth, the contributions' own depth included
		const V3 cov = ct * (1.0 / ftau) - avg * mean;                               // colour's trend with depth x var
		const double k = sharp * (1.0 - std::exp(-0.5 * ftau)) / (std::sqrt(var) + 1e-3);
		const V3 c = avg - cov * k;
		// never outside the colours that are there: the trend read off past its front overshot a pale puff over a dark
		// one to 0 - opaque black patches in the shape of the billows' noise, turning with it (the project lead
		// 2026-12-17: "our smoke is being filled with those black rotating shapes"), and past white the other way
		return V3(std::clamp(c.x, std::max(cmin.x, 0.0), std::max(cmax.x, 0.0)), std::clamp(c.y, std::max(cmin.y, 0.0), std::max(cmax.y, 0.0)),
		          std::clamp(c.z, std::max(cmin.z, 0.0), std::max(cmax.z, 0.0)));
	}
};

// Smoke in depth order (the project lead 2026-12-18: "our smoke should not be visible behind our smoke, but instead it is
// fully visible with ghostly white or black shapes in the smoke"). KBuf leans the AVERAGE colour of everything along
// the ray towards its front - a dense trail far behind a dense cloud still showed through it as a ghost. Here each
// contribution goes into DEPTH_BINS bins by its distance along the ray, on one log scale for the whole frame (never per
// tile or per pixel: no seams), split between its two nearest bins by how near it is to each (a billow crossing from one
// bin to the next changes nothing suddenly). The bins are then put together front to back: each bin's own colour,
// covered by everything nearer, as light comes through smoke. Within a bin the smoke is averaged (one bin spans about
// a 1.3-1.5x range of distances: what lies that close together is one cloud). The opacity is unchanged:
// 1 - exp(-total optical depth). The shader (impacts.hlsl db_add / db_resolve) is a line-for-line copy.
constexpr int DEPTH_BINS = 12;
struct DepthBins {
	double lo = 0, k = 0;                // the scale (Prims::order_lo, order_k)
	double tau[DEPTH_BINS] = {};
	V3 c[DEPTH_BINS];                    // sums of colour x optical depth
	DepthBins(double lo_, double k_) : lo(lo_), k(k_) {}
	void add(double tau_i, double t_i, const V3& c_i)
	{
		double u = std::clamp((std::log(std::max(t_i, 0.1)) - lo) * k, 0.0, double(DEPTH_BINS - 1));
		const int b0 = std::min(int(u), DEPTH_BINS - 1), b1 = std::min(b0 + 1, DEPTH_BINS - 1);
		const double f = u - b0;
		tau[b0] += tau_i * (1 - f); c[b0] += c_i * (tau_i * (1 - f));
		tau[b1] += tau_i * f; c[b1] += c_i * (tau_i * f);
	}
	V3 premult() const   // the smoke's colour x its opacity, front to back
	{
		double T = 1.0;
		V3 out;
		for (int b = 0; b < DEPTH_BINS; b++) {
			if (tau[b] <= 1e-9) continue;
			out += c[b] * (T * (1.0 - std::exp(-tau[b])) / tau[b]);
			T *= std::exp(-tau[b]);
		}
		return out;
	}
};

// occluder_stride > 1: shadows from every n-th blob with n x its density (the renderer: O(N^2) -> O(N^2 / n);
// billow puffs come in clusters, so every n-th puff still samples every cluster)
// budget > 0: shadows from about `budget` occluders, chosen by each puff's STABLE key (not its place in the list) and
// weighted by 1/share. As an ageing cloud drops puffs, only puffs near the threshold swap in or out (lead 2026-11-25:
// picking every n-th blob by index re-chose them all at every drop, so the light and shade pattern flipped)
inline void light_blobs(std::vector<Blob>& bl, const Light& L, int occluder_stride = 1, double budget = 0,
                        const std::vector<Blob>* casters = nullptr)
{
	const size_t n = bl.size();
	Light own = L;
	auto sun_sky = [&](const Blob& b, V3& sun, V3& sky) -> const Light& {   // the light, under this puff's own cloud shadow if it has one
		if (b.sun_sh < 0) { sun = L.sun; sky = L.sky; return L; }
		own = L;
		own.shade(b.sun_sh, b.sky_sh);
		sun = own.sun; sky = own.sky;
		return own;
	};
	V3 Ls, Lk;
	if (casters && !casters->empty()) {   // shadows from the cluster envelopes: smooth, and stable over the cloud's life
		for (size_t i = 0; i < n; i++) {
			double ts = 0, tb = 0;
			for (auto& o : *casters) {
				if (o.rho <= 0) continue;
				ts += o.rho * blob_integral(bl[i].c, L.sun_dir, o.c, o.M, 1e7);
				tb += o.rho * blob_integral(bl[i].c, -L.sun_dir, o.c, o.M, 1e7);
			}
			const Light& Lb = sun_sky(bl[i], Ls, Lk);
			V3 sunl = mul(Ls, L.blob_sun) * (std::exp(-ts) * (1.0 - L.sun_floor) + L.sun_floor * std::exp(-L.floor_fall * ts));
			V3 skyl = Lk * (L.sky_floor + (1.0 - L.sky_floor) * std::exp(-0.35 * (ts + tb) * 0.5));
			bl[i].col = Lb.clip(mul(bl[i].alb, sunl + skyl));
		}
		return;
	}
	const size_t st = budget > 0 ? 1 : size_t(std::max(occluder_stride, 1));
	const double share = budget > 0 ? std::min(1.0, budget / std::max<double>(double(n), 1.0)) : 1.0;
	std::vector<size_t> occ;
	for (size_t k = 0; k < n; k += st) {
		if (bl[k].rho <= 0) continue;
		if (budget > 0) {
			uint32_t h = bl[k].key * 2654435761u; h ^= h >> 15; h *= 0x2c1b3c6du; h ^= h >> 12;
			if (double(h) / 4294967296.0 >= share) continue;
		}
		occ.push_back(k);
	}
	const double wgt = budget > 0 ? 1.0 / share : double(st);
	for (size_t i = 0; i < n; i++) {
		double ts = 0, tb = 0;
		for (size_t k : occ) {
			ts += bl[k].rho * wgt * blob_integral(bl[i].c, L.sun_dir, bl[k].c, bl[k].M, 1e7);
			tb += bl[k].rho * wgt * blob_integral(bl[i].c, -L.sun_dir, bl[k].c, bl[k].M, 1e7);
		}
		const Light& Lb = sun_sky(bl[i], Ls, Lk);
		V3 sunl = mul(Ls, L.blob_sun) * (std::exp(-ts) * (1.0 - L.sun_floor) + L.sun_floor * std::exp(-L.floor_fall * ts));
		V3 skyl = Lk * (L.sky_floor + (1.0 - L.sky_floor) * std::exp(-0.35 * (ts + tb) * 0.5));
		bl[i].col = Lb.clip(mul(bl[i].alb, sunl + skyl));
	}
}

// occluder_stride: 1 = exact lighting; > 1 see light_blobs; 0 = no lighting (the caller lights / reuses cached colours)
// the frame-wide drawing settings a shot's primitives carry (billow noise, smoke layering), from the config; true =
// billow noise is on (shared by primitives() and the damage trails, damage_trail.hpp)
inline bool frame_settings_read(Prims& P, const Json& cfg, const Light& L)
{
	const Json& bn = cfg["billow"]["noise"];
	{
		const Json& sf = cfg["missile_smoke"]["surface"];
		P.nz.b_nk = 16.0 / std::clamp(sf["lump_radii"].d(1.8), 0.1, 20.0);   // (its largest lumps, in radii)
		P.nz.b_carve = std::clamp(sf["carve"].d(0.0), 0.0, 0.9); P.nz.b_hollow = std::clamp(sf["hollow"].d(0.0), 0.0, 1.0);
		P.nz.b_spin = std::clamp(sf["vortices"].d(0.0), 0.0, 20.0); P.nz.b_fine = std::clamp(sf["fine"].d(0.0), 0.0, 2.0);
		P.nz.b_shade = std::clamp(sf["shade"].d(0.0), 0.0, 2.0); P.nz.b_crease = std::clamp(sf["crease"].d(0.0), 0.0, 2.0);
	}
	{
		const Json& sf = cfg["damage_smoke"]["kill"]["surface"];
		P.nz.s_carve = std::clamp(sf["carve"].d(0.0), 0.0, 0.9); P.nz.s_strands = std::clamp(sf["strands"].d(0.0), 0.0, 4.0);
		P.nz.s_old = std::clamp(sf["strands_old"].d(P.nz.s_strands), 0.0, 6.0);
		P.nz.s_shade = std::clamp(sf["shade"].d(0.0), 0.0, 2.0); P.nz.s_crease = std::clamp(sf["crease"].d(0.0), 0.0, 2.0);
		P.nz.s_fine = std::clamp(sf["fine"].d(0.0), 0.0, 2.0); P.nz.s_spin = std::clamp(sf["vortices"].d(0.0), 0.0, 20.0); P.nz.s_fspin = std::clamp(sf["flame_vortices"].d(0.0), 0.0, 20.0); P.nz.s_gone = std::clamp(sf["dissolve"].d(0.0), 0.0, 0.9);
		P.nz.s_fire = std::clamp(sf["flames"].d(0.0), 0.0, 6.0);
	}
	P.layers = int(cfg["smoke_layers"].d(0));
	P.layer_sharp = std::clamp(cfg["smoke_layer_sharp"].d(1.0), 0.0, 4.0);
	const bool nz_on = bn.type == Json::Obj && bn["amp"].d(0) + bn["edge"].d(0) > 0;
	// (the project lead 2026-12-18: "i want the flames to glow through" the smoke): config glow_through
	P.nz.glow_through = std::clamp(cfg["glow_through"].d(1.0), 0.0, 1.0);
	if (nz_on) {
		P.nz.amp = bn["amp"].d(0); P.nz.edge = bn["edge"].d(0); P.nz.freq = bn["freq"].d(1.6); P.nz.on = 1;
		P.nz.detail = bn["detail"].d(0); P.nz.detail_freq = bn["detail_freq"].d(3.1);
		P.nz.relief = bn["relief"].d(0); P.nz.sun = L.sun_dir; P.nz.bulge_m = bn["bulge_m"].d(0);
		P.nz.surface = bn["surface"].d(0); P.nz.shape = bn["shape"].d(0); P.nz.crease = bn["crease"].d(0); P.nz.rim = bn["rim"].d(0);
		P.nz.lod_bias = std::log2(std::clamp(bn["detail_px"].d(1.5), 0.25, 16.0));
		P.nz.lift_top = L.top < 0.949 ? L.top : 0.0;
		P.nz.sharp = bn["sharp"].d(0); P.nz.wisp = bn["wisp"].d(0); P.nz.wisp_freq = bn["wisp_freq"].d(2.4); P.nz.roll = bn["roll"].d(0);
		const Json& bw = bn["wreck"];   // absent: a wreck's smoke looks like the rest
		P.nz.c_detail = bw["detail"].d(P.nz.detail); P.nz.c_edge = bw["edge"].d(P.nz.edge);
		P.nz.c_wisp = bw["wisp"].d(P.nz.wisp); P.nz.c_sharp = bw["sharp"].d(P.nz.sharp);
	}
	return nz_on;
}
struct FrameCfg {   // (frame_settings' part of the frame's shapes, kept with the config)
	static constexpr int CFG_SLOT = 1;
	Prims P; V3 sun; double top = 0; bool on = false;
	explicit FrameCfg(const Json& cfg) { const Light L(cfg); on = frame_settings_read(P, cfg, L); sun = L.sun_dir; top = L.top; }
};
inline bool frame_settings(Prims& P, const Json& cfg, const Light& L)
{
	if (!cfg.compiled.v) return frame_settings_read(P, cfg, L);
	const CfgRef<FrameCfg> F(cfg);
	if (F->top != L.top || F->sun.x != L.sun_dir.x || F->sun.y != L.sun_dir.y || F->sun.z != L.sun_dir.z) return frame_settings_read(P, cfg, L);
	P.layers = F->P.layers; P.layer_sharp = F->P.layer_sharp; P.nz = F->P.nz;
	return F->on;
}

inline Prims primitives(const Shot& S, double age, const Json& cfg, int occluder_stride = 1)
{
	Prims P;
	if (age < 0 || age > S.life_max) return P;
	// room for about what the last call made: no growing and copying of the lists while they fill
	static thread_local size_t tubes_hint = 0, blobs_hint = 0;
	P.tubes.reserve(std::min<size_t>(tubes_hint + 64, 8192)); P.blobs.reserve(std::min<size_t>(blobs_hint + 64, 4096));
	const double ex = cfg["exposure_s"].d(0.0125);
	Light L(*CfgRef<Light>(cfg));
	if (S.overcast >= 0) L.overcast = S.overcast;
	L.shade(S.sun_shade, S.sky_shade);
	V3 smoke_c = L.lit(L.smoke_alb), soot_c = L.lit(L.soot_alb);
	const Json& bc = cfg["billow"];
	// (the settings the loops below need, looked up once: a third of a burst's time went on finding them by name again and again)
	const double bc_lod_min = bc["lod_min"].d(1.0), bc_lod_s = std::max(bc["lod_s"].d(1e9), 1e-3), bc_oclip = bc["offset_clip"].d(0.0), bc_shell = bc["shell_radius"].d(1.3);
	const double bc_spread = bc["spread"].d(0.6) * (1.0 + bc["drift_per_s"].d(0.12) * cfg["cloud_expand"].d(1.0) * S.slow(age));
	const double bulge_al = std::max(cfg["damage_smoke"]["bulge_along_stretch"].d(8.0), 0.2);
	const bool meander = cfg["trail_meander"].type == Json::Null || cfg["trail_meander"].b;
	const double meander_s = cfg["trail_meander_s"].d(1.0);
	const double merge2 = cfg["trail_merge_s"].lo(0.0), merge4 = cfg["trail_merge_s"].hi(0.0), merge_soft = cfg["trail_merge_bend"].d(0.3);
	const Json& ch = cfg["warhead_types"][S.type]["chunks"];
	const double ch_fade_s = ch["trail_fade_s"].d(0.0), ch_fire_lit = ch["fire_lit_smoke"].d(0.0), ch_puff_depth = ch["tumble"]["puff_depth"].d(0.6);
	const double ch_flicker = ch["flicker_depth"].d(0.0), ch_sputter = ch["sputter"].d(0.15), ch_glow_depth = ch["tumble"]["glow_depth"].d(0.7), ch_width_depth = ch["tumble"]["width_depth"].d(0.45);
	const double ch_embers = ch["embers_per_s"].d(0.0), ch_elife_lo = ch["ember_life_s"].lo(0.3), ch_elife = ch["ember_life_s"].hi(0.6), ch_eglow = ch["ember_glow"].d(1.0);
	const int K = int(bc["puffs"].d(1));
	const Json& bn = bc["noise"];
	const bool nz_on = frame_settings(P, cfg, L);
	const double nz_churn = bn["churn_per_s"].d(0.15);
	// the project lead 2026-12-02: "that rolling and billowing should tail off as the effect progresses" - the churn
	// slows with the burst's age (to 1/e of its first rate every settle_s), so a billow turns nz_churn x settle_s in all
	const double nz_settle = bn["churn_settle_s"].d(5.0);
	size_t counter = 0;
	auto pow15 = [](double x) { return x > 0 ? x * std::sqrt(x) : 0.0; };
	auto tube = [&](const V3& a, const V3& b, double s, double rho, const V3& col, const V3& em) { P.tubes.push_back({a, b, s, rho, col, em}); };
	// the last tube made is a smoke trail's: give it the trail's bulges (tube_erosion). shed: where this segment's
	// smoke left the piece; r0: the trail's first radius; id: the piece
	const double trail_bulge = nz_on ? cfg["trail_bulge_radii"].d(3.0) : 0.0;
	auto bulges = [&](const V3& shed, double r0, size_t id) {
		if (trail_bulge <= 0 || P.tubes.empty()) return;
		Tube& T = P.tubes.back();
		T.nk = 16.0 / std::max(trail_bulge * r0, 0.25);
		// tube_erosion's coordinates (as damage_trail.hpp bulges): along = each end's distance from the burst in noise
		// units (adjacent segments share their ends: the bulges run on across the joints), roll = one angle per piece.
		// (Until 2026-12-18 this still set a 3-D offset from the older lookup: read as along / roll it put up to ~60
		// texels into one short segment - the project lead's "tiger striping" along the burst's streamers)
		(void)shed;
		const double k_al = T.nk / bulge_al;
		const double off = double((id * 7919u + uint64_t(S.in.seed % 997)) % 997) * 3.1;
		const double ua = len(T.a - S.p0) * k_al + off, ub = len(T.b - S.p0) * k_al + off, base = 8192.0 * std::floor(std::min(ua, ub) / 8192.0);
		T.no = V3(ua - base, ub - base, std::fmod(double(id) * 2.399963 + double(S.in.seed % 61), 6.283185));
	};
	// a trail's segments run into each other (Tube::ja / jb): the tube just added is joined to the trail's previous
	// segment, cross-fading over trail_blend x the shorter of the two (0 = hard cuts, the look before). The segment a
	// piece is still flying through starts at no length, so its joint opens from nothing: no pop. prev: the previous
	// segment's tube (NO_TUBE: none - the trail's first, or the one before was not drawn)
	// how wide a trail gets: it starts widening at its own rate and levels off at trail_max_radii x its first radius
	// (0 = never levels off). A long-lived trail left to widen without end covers most of the screen with smoke too
	// thin to see: 120 000 tile entries and 1.5 ms of GPU at 30-40 s, measured in DCS
	const double trail_max = cfg["trail_max_radii"].d(0.0);
	// (only a trail kept longer than its own life levels off: a short-lived one must spread out and soften as it
	// fades, or it dies as a thin straight line - the project lead 2026-12-02, "long linear strokes")
	auto trail_r = [&](double r0, double grown, double stretch) {
		const double G = (trail_max - 1.0) * r0;
		return trail_max > 1.0 && stretch > 1.05 ? r0 + G * (1.0 - std::exp(-grown / G)) : r0 + grown;
	};
	const double TRAIL_FAINT = 5e-4;   // a trail segment under this optical depth across its middle (x 1.77) is not drawn
	const size_t NO_TUBE = size_t(-1);
	const double trail_blend = std::clamp(cfg["trail_blend"].d(0.5), 0.0, 1.0);
	// the cross-fade at a joint is at most this many tube radii: each tube's thin core runs on along its own axis through
	// the cross-fade, so on a fast object (long segments, a thin tube) a cross-fade of half a segment stuck out of every
	// bend as a thin line tens of metres long, ahead and behind (the project lead 2026-12-17: "the spike runs along the
	// full length of the missile tangentially, going in front and behind")
	const double joint_max_r = std::max(0.0, cfg["trail_joint_max_radii"].d(2.0));
	auto join = [&](size_t& prev) {
		const size_t cur = P.tubes.size() - 1;
		if (prev != NO_TUBE && trail_blend > 0) {
			Tube& A = P.tubes[prev]; Tube& B = P.tubes[cur];
			A.jb = B.ja = std::min(trail_blend * std::min(len(A.b - A.a), len(B.b - B.a)), joint_max_r * std::min(A.s, B.s));
		}
		prev = cur;
	};
	// puffs stretched along the explosion's path (lead 2026-12-04: islands of puff): each puff this many times longer
	// along the shot's axis, the same smoke (density / stretch); set for the ball below, 1 elsewhere
	double puff_ax = 1.0;
	// k_mul: this cluster gets k_mul x the puffs, each 1/sqrt(k_mul) the size (same smoke, finer detail);
	// shell: puffs sit out on the cluster's surface (cauliflower bulges) instead of filling it
	auto blob = [&](const V3& c, const V3 axes[3], const V3& sig, double rho, const V3& alb, const V3& em, bool billow = true,
	                double k_mul = 1.0, bool shell = false) {
		// an ageing, spreading cloud is drawn with fewer, bigger puffs (same smoke): lod 1 -> lod_min over lod_s.
		// nf is fractional; the last puff fades by its fraction, so nothing pops as the count drops
		const double lod = std::max(bc_lod_min, 1.0 / (1.0 + age / bc_lod_s)) * std::clamp(S.view_lod, 0.0, 1.0);
		const double nf = (billow && K > 1) ? std::clamp(K * k_mul * lod, 1.0, 64.0) : 1.0;
		const int n = int(std::ceil(nf - 1e-9));
		const double last_w = nf - std::floor(nf - 1e-9) > 1e-9 ? nf - std::floor(nf - 1e-9) : 1.0;
		const double sk = n > 1 ? std::sqrt(double(K) / nf) : 1.0;
		{   // the cluster as one shadow caster: its puffs spread ~spread*sigma round c, so a wider envelope, same smoke
			const double f = (billow && K > 1) ? std::max(1.0, 1.2 * bc_spread) : 1.0;
			Blob O;
			O.c = c;
			make_M(axes, sig * f, O.M);
			O.rho = rho / (f * f * f);
			P.occ.push_back(O);
		}
		// every cluster owns a FIXED block of puff slots (its full count at lod 1): dropping puffs as a cloud ages must
		// never shift the next clusters' slots, or they all swap shapes at once (lead 2026-11-25: billows "step")
		const int n_slots = (billow && K > 1) ? std::min(int(std::lround(K * k_mul)), 64) : 1;
		size_t idx = counter;
		counter += size_t(std::max(n_slots, n));
		for (int j = 0; j < n; j++) {
			V3 cj = c, sj = sig;
			double kj = 1.0;
			if (n > 1) {
				const V3& o = S.billow_off[(idx + j) % S.billow_off.size()];
				double sz = S.billow_sz[(idx + j) % S.billow_sz.size()];
				const double spread = bc_spread;
				V3 oo = o;
				const double oclip = bc_oclip;   // no puff strays far from its cluster (lead 2026-12-04)
				if (!shell && oclip > 0 && len(oo) > oclip) oo = oo * (oclip / len(oo));
				if (shell) oo = norm(o) * (bc_shell * (0.85 + 0.1 * std::min(len(o), 3.0)));
				cj = c + axes[0] * (oo.x * sig.x * spread) + axes[1] * (oo.y * sig.y * spread) + axes[2] * (oo.z * sig.z * spread);
				sj = sig * (sz * sk);
				kj = (j == n - 1 ? last_w : 1.0) / (nf * sz * sz * sz * sk * sk * sk);
			}
			if (puff_ax != 1.0) { sj.z *= puff_ax; kj /= puff_ax; }
			Blob B;
			B.c = cj;
			make_M(axes, sj, B.M);
			B.rho = rho * kj; B.alb = alb; B.em = em * kj;
			if (billow && nz_on) { B.seed = double((S.in.seed * 2654435761ull + idx + j) % 4096); B.churn = nz_churn * (nz_settle > 0 ? nz_settle * (1.0 - std::exp(-age / nz_settle)) : age); }
			B.key = uint32_t(idx + j) * 7919u + uint32_t(S.in.seed);
			B.slot = uint32_t(idx + j);
			P.blobs.push_back(B);
		}
	};

	// pieces that came down on the ground (ground_hits): a small puff of dust where it struck (no flash) - wider than tall, thrown up quickly, rising a little, spreading, drifting with the wind and
	// settling away; over water a whiter, taller spray. Big pieces (chunks, the runaway motor) billow; sparks just puff
	// drawn FIRST: its puff slots (the renderer's per-puff colour cache) then start at 0 and never move, however many
	// puffs the rest of the burst has at this age
	if (!S.hits.empty()) {
		const Json& gi = cfg["ground_impact"];
		static const V3 up3[3] = {V3(1, 0, 0), V3(0, 1, 0), V3(0, 0, 1)};
		auto arr = [](const Json& a, V3 def) { return a.type == Json::Arr && a.arr.size() >= 3 ? V3(a[0].d(), a[1].d(), a[2].d()) : def; };
		const V3 alb_w = arr(gi["water_albedo"], V3(0.82, 0.85, 0.88)), alb_d = arr(gi["dust_albedo"], V3(0.42, 0.37, 0.30));
		const double throw_s = std::max(gi["throw_s"].d(0.12), 1e-3), grow = gi["grow_m_per_s"].d(0.8), rise = gi["rise_m_per_s"].d(0.6);
		const double dens_d = gi["density"].d(0.8), dens_w = dens_d * gi["water_density"].d(0.7);
		const double tall_d = gi["height"].d(0.55), tall_w = gi["water_height"].d(1.4);
		for (auto& h : S.hits) {
			const V3& alb = h.water ? alb_w : alb_d;   // each splash by where it struck (water spray or dust)
			const double dens = h.water ? dens_w : dens_d, tall = h.water ? tall_w : tall_d;
			const double a = age - h.t;
			// not drawn now (not yet struck / settled): it still holds its puff slots, as blob() would take them - the
			// renderer caches each puff's colour by slot, and a shifting slot showed another puff's colour (a dark flash
			// slot or a shadowed one: small splashes over water looked like dirt, lead 2026-12-02)
			if (a < 0 || a > h.life) { counter += (h.big && K > 1) ? size_t(std::min(int(std::lround(K * 0.5)), 64)) : 1; continue; }
			const double r = h.r * (0.3 + 0.7 * (1.0 - std::exp(-a / throw_s))) + grow * S.slow(a), sy = r * tall;
			const double rho = dens * h.r * h.r * h.r / (r * r * std::max(sy, 0.05)) * S.fade(a / h.life);
			const V3 c = h.p + V3(0, 0.75 * sy + rise * S.slow(a), 0) + S.in.wind * a;
			blob(c, up3, V3(r, sy, r), rho, alb, {}, h.big, 0.5);   // k_mul 0.5: the slot count reserved above
		}
	}

	// continuous-rod ring
	std::vector<const Piece*> rods;
	for (auto& pc : S.pieces) if (pc.kind == Piece::Rod) rods.push_back(&pc);
	if (!rods.empty()) {
		double maxlife = 0, meanlife = 0;
		for (auto* r : rods) { maxlife = std::max(maxlife, r->life); meanlife += r->life / rods.size(); }
		if (age <= maxlife) {
			double fade = std::pow(std::max(0.0, 1.0 - age / meanlife), 1.2);
			if (age < S.ring_break_t) {
				for (size_t i = 0; i < rods.size(); i++)
					tube(rods[i]->at(age), rods[(i + 1) % rods.size()]->at(age), rods[i]->width, 0, {},
					     glow_color(rods[i]->hue * 0.4) * (rods[i]->glow * rods[i]->glow_k * 1.5));
			} else {
				for (auto* r : rods)
					if (age <= r->life)
						tube(r->at(std::max(0.0, age - ex * r->streak_k)), r->at(age), r->width, 0, {},
						     glow_color(std::min(1.0, r->hue * 0.6 + 0.3 * age / r->life)) * (r->glow * r->glow_k * fade));
			}
		}
	}

	for (auto& pc : S.pieces) {
		if (pc.kind == Piece::Motor) {
			// the runaway sustainer: its smoke trail along the corkscrew it flew (unless our missile smoke lays it:
			// runaway_live), and while it burns its flame
			const double te = std::min(age, pc.burn);
			const V3 tcol = L.lit(pc.alb);
			size_t prev = NO_TUBE;
			for (size_t c = 0; !S.runaway_live && c + 1 < pc.cut.size(); c++) {
				const size_t i0 = pc.cut[c], i1 = pc.cut[c + 1];
				if (pc.t[i0] >= te) break;
				const bool live = pc.t[i1] > te;
				const double t1 = live ? te : pc.t[i1];
				const double since = age - 0.5 * (pc.t[i0] + t1);
				if (since > pc.smoke_s) { prev = NO_TUBE; continue; }
				const double r = trail_r(pc.r0, pc.grow * S.slow(since / pc.stretch), pc.stretch);
				double dens = pc.smoke * (pc.r0 / r) * (pc.r0 / r) * pow15(1.0 - since / pc.smoke_s) / std::max(pc.r0, 0.2);
				const double kf = std::clamp(0.5 * (pc.t[i0] + t1) / std::max(pc.fade_s, 1e-3), 0.0, 1.0);
				dens *= kf * kf * (3.0 - 2.0 * kf);
				const double s0 = std::max(0.0, age - pc.t[i0]), s1 = std::max(0.0, age - t1);
				const V3 a0 = pc.p[i0] + S.drift(s0) + V3(0, 0.3 * S.lift(s0), 0);
				const V3 a1 = (live ? pc.at(te) : pc.p[i1]) + S.drift(s1) + V3(0, 0.3 * S.lift(s1), 0);
				if (dens * r < TRAIL_FAINT) { prev = NO_TUBE; continue; }   // spread too thin to show (and wide: costly)
				V3 em = (age <= pc.burn && since < 0.2) ? HOT * (0.6 * dens * (1.0 - since / 0.2)) : V3();   // lit by the flame
				tube(a0, a1, r, dens, tcol, em);
				bulges(pc.p[i0], pc.r0, size_t(&pc - S.pieces.data()));
				join(prev);
				if (live) break;
			}
			if (age <= pc.burn) {
				const double* ph = &S.trail_phase[(size_t(pc.spin) % 64) * 4];
				size_t ia = size_t(std::upper_bound(pc.t.begin(), pc.t.end(), float(age)) - pc.t.begin());
				const V3 fa = pc.ax[std::min(ia > 0 ? ia - 1 : 0, pc.ax.size() - 1)];
				// burning steadily, a little flicker; it gutters and goes out over its last ~0.4 s
				double fl = 1.0 + 0.12 * std::sin(6.2832 * 13.0 * age + ph[0]) + 0.08 * std::sin(6.2832 * 29.0 * age + ph[1]);
				const double out = std::clamp((pc.burn - age) / 0.4, 0.0, 1.0);
				if (out < 1.0 && std::sin(6.2832 * 9.0 * age + ph[2]) < 0.2) fl *= 0.3;   // sputtering out
				const double inten = pc.glow * pc.glow_k * fl * out * out;
				const V3 h = pc.at(age);
				const double Lf = pc.flame_l * (0.85 + 0.15 * fl), w = pc.head_w;
				tube(pc.at(std::max(0.0, age - ex)), h, w * 0.6, 0, {}, WHITE * (inten * 0.8));         // the bright nozzle (exposure streak)
				tube(h, h + fa * (0.45 * Lf), w * 0.55, 0, {}, WHITE * inten);                         // the flame's core
				tube(h + fa * (0.15 * Lf), h + fa * Lf, w * 1.1, 0, {}, glow_color(0.55) * (inten * 0.45));   // the plume
			}
			continue;
		}
		if (pc.kind == Piece::Spark && age <= pc.life) {
			double k = age / pc.life;
			// each spark: its own colour (cooling as it ages), brightness, size and streak length
			tube(pc.at(std::max(0.0, age - ex * pc.streak_k)), pc.at(age), pc.width, 0, {},
			     glow_color(std::min(1.0, pc.hue * 0.7 + 0.5 * k)) * (pc.glow * pc.glow_k * std::pow(1 - k, 1.5)));
		} else if (pc.kind == Piece::Chunk) {
			const double* ph = &S.trail_phase[(size_t(pc.spin) % 64) * 4];
			// how the smoke drifts off the piece's path as it ages. trail_meander (lead 2026-12-04: the smoke "increases the
			// radius of the turns" - a corkscrew around a straight path): three unrelated slow wobbles (no rotating pair, so
			// no helix), growing like sqrt(age) as smoke that diffuses does; false = the old helix growing with age
			auto wander = [&](size_t i) {
				double since_i = std::max(0.0, age - pc.t[i]);
				double f = pc.wig_f;
				if (meander) {
					const double a = pc.wig * std::sqrt(since_i * meander_s);
					V3 w(a * (0.6 * std::sin(0.37 * f * i + ph[0]) + 0.4 * std::sin(0.83 * f * i + ph[3])),
					     0.4 * a * std::sin(0.29 * f * i + ph[1]) + 0.3 * since_i,
					     a * (0.6 * std::sin(0.53 * f * i + ph[2]) + 0.4 * std::sin(1.31 * f * i + ph[0] + ph[3])));
					return pc.p[i] + w + S.drift(since_i);
				}
				V3 w(pc.wig * std::sin(f * i + ph[0]), 0.4 * pc.wig * std::sin(0.65 * f * i + ph[1]) + 0.3, pc.wig * std::cos(1.2 * f * i + ph[2]));
				return pc.p[i] + w * since_i + S.drift(since_i);
			};
			// segment cut points over the whole burning path, fixed per piece (never depend on age, so nothing pops):
			// at least ~1.2 trail radii long (3..12 samples) so a slow, small piece does not pile up tiny tubes, no
			// more than ~1.6 rad of spin (keeps the tumble's puffs), and short (2 samples) during the fade-in
			const double seg_min = 1.2 * pc.r0, fade_s = ch_fade_s;
			if (pc.cut_cache.empty() || pc.cut_seg != seg_min || pc.cut_fade != fade_s) {
				size_t n_burn = 0;
				while (n_burn < pc.t.size() && pc.t[n_burn] <= pc.burn) n_burn++;
				std::vector<size_t>& mk = pc.cut_cache;
				mk.assign(1, 0);
				while (mk.back() + 1 < n_burn) {
					size_t q = mk.back(), step = (fade_s > 0 && pc.t[q] < fade_s) ? 2 : 3;
					if (step == 3)
						while (step < 12 && q + step + 1 < n_burn && len(pc.p[q + step] - pc.p[q]) < seg_min &&
						       (pc.ph.empty() || pc.ph[q + step + 1] - pc.ph[q] < 1.6)) step++;
					mk.push_back(std::min(q + step, n_burn - 1));
				}
				pc.cut_seg = seg_min; pc.cut_fade = fade_s;
			}
			const std::vector<size_t>& cut = pc.cut_cache;
			// the trail reaches the piece's CURRENT position: finished segments, then the growing one up to the piece
			// (lead 2026-11-24 slow motion: trails used to appear a whole segment behind the fragments, then pop in)
			const double te = std::min(age, pc.burn);
			const double fire_lit = ch_fire_lit;
			const double pd = ch_puff_depth;
			size_t prev = NO_TUBE, last_i = size_t(-1);
			V3 last_p;
			auto place = [&](size_t i) { if (i != last_i) { last_p = wander(i); last_i = i; } return last_p; };   // (a stretch starts where the one before it ended)
			// the stretches too short to be seen at this distance drawn as one: LOD_PX of the pixel where the burst is
			constexpr double LOD_PX = 1.25;
			const double lod_m = S.pixel_m * LOD_PX;
			const bool lod = lod_m > 0 && cut.size() > 2;
			// old smoke needs fewer segments: it has spread wide and soft, and every segment costs the same to make and to
			// sort into tiles however old it is. Smoke older than trail_merge_s[0] is drawn two segments as one, older
			// than trail_merge_s[1] four as one - always the same pairs and fours (by place in the trail), so a stretch
			// of trail changes twice in its life and never back. Only where it cannot be seen (measured: merging
			// everything made 60 pixels jump at once, and thin trails went straight - "a bundle of twigs"): the bend
			// the merged segments had, with how far the smoke has wandered by then, must be small against the
			// trail's width at that age
			for (size_t c = 0; c + 1 < cut.size();) {
				size_t m = 1;
				if (lod && !(c & 1))
					for (size_t mm = 2; mm <= 32 && !(c % mm) && c + mm < cut.size() && pc.t[cut[c + mm]] <= te; mm *= 2) {
						double L = 0; const size_t h = mm / 2;   // (along the path, by its halves)
						L = len(pc.p[cut[c + h]] - pc.p[cut[c]]) + len(pc.p[cut[c + mm]] - pc.p[cut[c + h]]);
						if (L > lod_m) break;
						m = mm;
					}
				if (merge2 > 0 && m < 4)
					for (size_t mm = 4; mm > 1; mm /= 2) {
						if (mm <= m || c % mm || c + mm >= cut.size() || pc.t[cut[c + mm]] > te) continue;   // whole, and the piece is past it
						const double at = mm == 4 ? std::max(merge4, merge2) : merge2;
						if (age - pc.t[cut[c + mm]] <= at) continue;
						// judged at the age it merges, not now: the answer never changes
						const V3 ca = pc.p[cut[c]], cb = pc.p[cut[c + mm]], cu = norm(cb - ca);
						double sag = 0;
						for (size_t j = 1; j < mm; j++) { const V3 d = pc.p[cut[c + j]] - ca; sag = std::max(sag, len(d - cu * dot(d, cu))); }
						if (sag + pc.wig * at < merge_soft * trail_r(pc.r0, pc.grow * at / pc.stretch, pc.stretch)) { m = mm; break; }
					}
				size_t i0 = cut[c], i1 = cut[c + m];
				c += m;
				if (pc.t[i0] >= te) break;
				const bool live = pc.t[i1] > te;   // the segment the piece is still flying through
				double t1 = live ? te : pc.t[i1];
				double since = age - 0.5 * (pc.t[i0] + t1);
				if (since > pc.smoke_s) { prev = NO_TUBE; continue; }
				double r = trail_r(pc.r0, pc.grow * since / pc.stretch, pc.stretch);
				double dens = pc.smoke * (pc.r0 / r) * (pc.r0 / r) * pow15(1.0 - since / pc.smoke_s) / std::max(pc.r0, 0.2);
				if (m > 1) {
					if (pc.ph.empty()) dens *= 0.86;   // merged: the puffs' mean (they have long since run together)
				} else if (!pc.ph.empty()) {
					// one smoke puff per turn: denser while the burning face sheds into the wake
					double ph1 = live ? pc.phase_at(te) : pc.ph[i1];
					dens *= 1.0 + pd * std::cos(0.5 * (pc.ph[i0] + ph1));
				} else if (!pc.smooth) {
					double pf = 0.5 + 0.5 * std::sin(0.37 * i0 + ph[3]);
					dens *= 0.45 + 1.1 * pf * pf;
				}
				if (fade_s > 0) {
					// fade in from nothing at the burst point: no flat end cap where the trail starts (lead 2026-11-24)
					double k = std::clamp(0.5 * (pc.t[i0] + t1) / fade_s, 0.0, 1.0);
					dens *= k * k * (3.0 - 2.0 * k);
				}
				if (dens * r < TRAIL_FAINT) { prev = NO_TUBE; continue; }   // spread too thin to show (and wide: costly)
				double g = std::min(1.0, since / 3.0);
				V3 em = (fire_lit > 0 && age <= pc.burn && since < 0.25) ? HOT * (fire_lit * dens * (1.0 - since / 0.25)) : V3();
				{ const V3 pa = place(i0), pb = live ? pc.at(te) : place(i1); tube(pa, pb, r, dens, soot_c * (1 - g) + smoke_c * g, em); }
				if (!pc.smooth) bulges(pc.p[i0], pc.r0, size_t(&pc - S.pieces.data()));
				join(prev);
				if (live) break;
			}
			if (age <= pc.glow_t()) {
				// a burning, disintegrating piece, not a flare (lead 2026-11-24): irregular flicker, occasional sputter,
				// colour drifting yellow-orange .. dull red and cooling as it burns out, embers shed behind it, and the
				// smoke right behind the head lit orange by the fire
				const double depth = ch_flicker;
				const double* ph = &S.trail_phase[(size_t(pc.spin) % 64) * 4];
				double burnt = std::min(age / std::max(pc.burn, 1e-6), 1.0);
				// ember tail: past its smoke, the head cools and fades out until glow_end (no smoke, no new embers)
				const double ember = age > pc.burn ? std::clamp((age - pc.burn) / std::max(pc.glow_t() - pc.burn, 1e-6), 0.0, 1.0) : 0.0;
				double fl = 1.0;
				if (depth > 0) {
					fl = 1.0 + depth * (0.45 * std::sin(6.2832 * 11.0 * age + ph[0]) + 0.3 * std::sin(6.2832 * 23.0 * age + ph[1]) +
					                    0.25 * std::sin(6.2832 * 5.3 * age + ph[2]));
					double sp = 0.5 + 0.5 * std::sin(6.2832 * (0.7 + 0.5 * pc.wig_f) * age + ph[3]);
					if (sp < ch_sputter) fl *= 0.25;   // sputters almost out, then flares back
				}
				double hue = std::clamp(pc.hue * 0.5 + 0.25 + 0.15 * std::sin(6.2832 * 1.7 * age + ph[1]) + 0.45 * burnt + 0.4 * ember, 0.0, 1.0);
				V3 col = depth > 0 ? glow_color(hue) : HOT;
				double inten = pc.glow * pc.glow_k * std::max(fl, 0.0) * (1.0 - 0.6 * burnt) * std::pow(1.0 - ember, 1.5);
				double hw = pc.head_w * (depth > 0 ? (0.85 + 0.3 * std::max(fl - 0.5, 0.0)) * (1.0 - 0.4 * burnt) : 1.0) * (1.0 - 0.5 * ember);
				if (!pc.ph.empty()) {
					// the burning face turns toward and away once per turn (bright .. dim); the outline swings
					// broadside .. edge-on twice per turn
					double tph = pc.phase_at(age);
					double face = 0.5 + 0.5 * std::cos(tph);
					inten *= 1.0 - ch_glow_depth * (1.0 - face * face);
					hw *= 1.0 - ch_width_depth * (1.0 - std::fabs(std::sin(tph)));
				}
				tube(pc.at(std::max(0.0, age - ex * pc.streak_k)), pc.at(age), hw, 0, {}, col * inten);
				// embers: born at the head ~rate per second, drift off, fall and fade dark red
				const double rate = ch_embers * pc.size;
				if (rate > 0) {
					const double elife = ch_elife, eglow = ch_eglow;
					long n0 = long(std::floor((age - elife) * rate)), n1 = long(std::floor(age * rate));
					for (long n = std::max(n0, 0L); n <= n1; n++) {
						uint64_t h = uint64_t(n) * 0x9E3779B97F4A7C15ull ^ uint64_t(pc.spin * 1e6);
						h ^= h >> 31; h *= 0xBF58476D1CE4E5B9ull; h ^= h >> 29;
						double u1 = (h & 0xFFFF) / 65535.0, u2 = ((h >> 16) & 0xFFFF) / 65535.0, u3 = ((h >> 32) & 0xFFFF) / 65535.0;
						double born = (n + u1) / rate;
						double life = ch_elife_lo + (elife - ch_elife_lo) * u2;
						double ea = age - born;
						if (ea < 0 || ea > life || born > pc.burn) continue;
						V3 dir = norm(V3(u1 - 0.5, u2 - 0.5, u3 - 0.5));
						V3 pos = pc.at(born) + dir * (6.0 * ea) + V3(0, -4.9 * ea * ea, 0);
						double k = ea / life;
						V3 ec = glow_color(std::min(1.0, 0.55 + 0.45 * k + 0.2 * u3));
						tube(pos - dir * (0.4 + 3.0 * ex), pos, (0.12 * S.scale + 0.05) * (0.5 + 0.5 * pc.size), 0, {}, ec * (eglow * (1 - k) * (1 - k)));
					}
				}
			}
		}
	}

	auto slice_tau = [](const Slices& st, double k) { return std::exp(std::log(st.tau0) * (1 - k) + std::log(st.tau1) * k); };
	const V3 ax3[3] = {S.e1, S.e2, S.axis};
	const double grey_s = cfg["smoke_grey_s"].d(0);
	const double gk = grey_s > 0 ? std::min(1.0, age / grey_s) * cfg["smoke_grey_max"].d(0.6) : 0.0;
	const V3 soot_aged = L.soot_alb * (1 - gk) + L.smoke_alb * gk;
	if (S.disc.on && age <= S.disc.life) {
		auto& d = S.disc;
		int n_sl = d.st.n;
		double fade = S.fade(age / d.life);
		double r_open = d.R * (1.0 - std::exp(-age / d.rise)) + d.grow * S.slow(age);
		std::vector<V3> cs;
		for (int i = 0; i < n_sl; i++) {
			double k = n_sl > 1 ? double(i) / (n_sl - 1) : 0.0;
			cs.push_back(S.p0 + carry(S.V, age, slice_tau(d.st, k)) + V3(0, 0.6 * S.lift(age), 0) + S.drift(age));
		}
		for (int i = 0; i < n_sl; i++) {
			double k = n_sl > 1 ? double(i) / (n_sl - 1) : 0.0;
			double gap = len(cs[std::min(i + 1, n_sl - 1)] - cs[std::max(i - 1, 0)]) * 0.5;
			double r = std::max(r_open * (1.0 - d.st.neck * k * (1.0 - std::exp(-age / 0.2))), 0.3 * d.R * std::min(1.0, age / d.rise + 0.05));
			double ax_s = std::max(d.th + 0.5 * d.grow * S.slow(age), 0.6 * gap);
			double rho = d.rho * (d.R * d.R * d.th) / (std::max(r, 0.3) * std::max(r, 0.3) * ax_s) / n_sl * fade * (1.0 - 0.45 * k);
			int m = d.st.ring_blobs;
			for (int j = 0; j < m; j++) {
				double phi = d.roll + 6.283185307179586 * j / m + 0.37 * i;
				V3 radial = S.e1 * std::cos(phi) + S.e2 * std::sin(phi);
				V3 tang = cross(S.axis, radial);
				double sz = d.jitter[size_t(i * m + j) % d.jitter.size()];
				V3 axes[3] = {radial, tang, S.axis};
				blob(cs[i] + radial * (r * 0.8), axes, V3(r * 0.32 * sz, r * 0.38 * sz, ax_s), rho * sz, soot_aged, {});
			}
			blob(cs[i], ax3, V3(r * 0.6, r * 0.6, ax_s * 0.8), rho * 0.6, soot_aged, {});
		}
	}

	if (S.ball.on && age <= S.ball.life) {
		auto& b = S.ball;
		const Json& bcfg_ball = cfg["warhead_types"][S.type]["ball"];
		puff_ax = std::max(bcfg_ball["puff_stretch"].d(1.0), 0.1);
		int n_sl = b.st.n;
		double fade = S.fade(age / b.life);
		double r_open = b.R * (1.0 - std::exp(-age / b.rise)) + b.grow * S.slow(age);
		double hot = std::max(0.0, 1.0 - age / b.burn);
		V3 cool = WHITE * hot + mul(HOT * (1 - hot), V3(1.0, 0.75 * hot + 0.25, 0.5 * hot + 0.2));
		// a bigger warhead (lead 2026-11-24, SA-10: "a vastly scaled up small explosion ... the billows look all wrong"):
		// more billows (with the surface area), each about the same real size, and the SAME smoke thickness, not a
		// cloud that gets blacker as it gets bigger. Warheads at or below the reference size are unchanged.
		const bool detail = bc["scale_detail"].b;
		const double big = detail ? std::max(S.scale, 1.0) : 1.0;
		const double k_mul = big * big, thick = 1.0 / big;
		std::vector<V3> cs;
		for (int i = 0; i < n_sl; i++) {
			double k = n_sl > 1 ? double(i) / (n_sl - 1) : 0.0;
			cs.push_back(S.p0 + carry(S.V, age, slice_tau(b.st, k)) + V3(0, 0.8 * S.lift(age), 0) + S.drift(age));
		}
		for (int i = 0; i < n_sl; i++) {
			double k = n_sl > 1 ? double(i) / (n_sl - 1) : 0.0;
			double gap = len(cs[std::min(i + 1, n_sl - 1)] - cs[std::max(i - 1, 0)]) * 0.5;
			double r = std::max(r_open * (1.0 - b.st.neck * k * (1.0 - std::exp(-age / 0.2))), 0.25 * b.R * std::min(1.0, age / b.rise + 0.1));
			double ax_s = std::max(r * 0.85, 0.6 * gap);
			double rho = b.rho * b.R * b.R * b.R / (r * r * ax_s) / n_sl * fade * (1.0 - 0.4 * k) * std::sqrt(1.0 - hot);
			V3 em = cool * (b.glow * std::pow(hot, 1.3) / n_sl / std::max(r / b.R, 0.5));
			if (i == n_sl / 2 && hot > 0 && cfg["glow_halo"].type == Json::Obj) {   // soft glow round the hot fireball
				const Json& hl = cfg["glow_halo"];
				double hr = std::max(r, 0.5 * b.R) * hl["radius"].d(2.6) * 0.7;
				blob(cs[i], ax3, V3(hr, hr, hr * 1.2), 0.0, {}, cool * (b.glow * hl["fire"].d(0.18) * std::pow(hot, 1.3) / std::max(hr, 1.0)), false);
			}
			for (int j = 0; j < b.lumps; j++) {
				size_t q = size_t(i * b.lumps + j) % 64;
				// the lumps follow the explosion's shape (lead 2026-12-04: "disconnected" smoke bits): lump j keeps mostly the
				// same place in every slice (lump_coherence), so they run as streaks through the stretched cloud instead of
				// unrelated blobs; and no lump strays far out (offset_clip, in sigmas)
				const double coh = bcfg_ball["lump_coherence"].d(0.0), clip = bcfg_ball["offset_clip"].d(0.0);
				V3 o = b.off[q] * (1.0 - coh) + b.off[size_t(j) % 64] * coh;
				if (clip > 0 && len(o) > clip) o = o * (clip / len(o));
				o = o * (r * b.spread);
				double sz = b.sz[q];
				blob(cs[i] + o, ax3, V3(r * 0.6 * sz, r * 0.6 * sz, ax_s * 0.6 * sz), rho * thick * sz / b.lumps * 3.0,
				     soot_aged * (1 - 0.3 * k) + L.smoke_alb * (0.3 * k), em / b.lumps, true, k_mul, detail);
			}
		}
	}

	puff_ax = 1.0;
	if (S.column.on && age <= S.column.smoke) {
		auto& co = S.column;
		int n_sl = co.st.n;
		double hot = std::max(0.0, 1.0 - age / co.burn);
		double Lc = co.L * (0.4 + 0.6 * (1 - std::exp(-age / 0.08)));
		double rr = co.r * (0.6 + 0.4 * (1 - std::exp(-age / 0.1))) + 0.4 * S.slow(age);
		double k_age = age / co.smoke;
		if (hot > 0 && cfg["glow_halo"].type == Json::Obj) {   // soft glow round the hot rod-warhead fire column
			const Json& hl = cfg["glow_halo"];
			V3 c = S.p0 + carry(S.V, age, slice_tau(co.st, 0.5)) + S.drift(age);
			double hr = rr * hl["radius"].d(2.6);
			blob(c, ax3, V3(hr, hr, std::max(hr, Lc * 0.6)), 0.0, {}, (WHITE * hot + HOT * (1 - hot)) * (co.glow * hl["fire"].d(0.18) * std::pow(hot, 1.5) / std::max(hr, 1.0)), false);
		}
		for (int i = 0; i < n_sl; i++) {
			double k = n_sl > 1 ? double(i) / (n_sl - 1) : 0.0;
			V3 c = S.p0 + carry(S.V, age, slice_tau(co.st, k)) + S.drift(age);
			blob(c, ax3, V3(rr * (1 - 0.4 * k), rr * (1 - 0.4 * k), Lc * 0.5 / std::sqrt(double(n_sl))),
			     co.rho * std::pow(1 - k_age, 1.5) * (1 - hot) / n_sl, soot_aged,
			     (WHITE * hot + HOT * (1 - hot)) * (co.glow * std::pow(hot, 1.5) / n_sl));
		}
	}

	if (S.flash.on && age <= 8 * S.flash.decay) {
		auto& f = S.flash;
		V3 c = S.p0 + carry(S.V, age, 0.4);
		double r = f.R + f.grow * (1 - std::exp(-age / f.decay));
		double e = std::exp(-age / f.decay);
		blob(c, ax3, V3(r, r, r * 1.3), 0.0, {}, (WHITE * e + HOT * (1 - e)) * (f.glow * e / std::max(r, 1.0)));
		// soft glow round the flash (lead 2026-11-27: "bloom and soft edges for the explosion flash"): a wide, smooth,
		// emission-only halo - light scattered by the air round a very bright source - fading a little slower than
		// the core. Smooth on purpose (no billows): it is light, not smoke
		const Json& hl = cfg["glow_halo"];
		if (hl.type == Json::Obj) {
			double hr = r * hl["radius"].d(2.6), eh = std::exp(-age / (f.decay * hl["flash_decay"].d(1.8)));
			blob(c, ax3, V3(hr, hr, hr * 1.2), 0.0, {}, (WHITE * eh + HOT * (1 - eh)) * (f.glow * hl["flash"].d(0.35) * eh / std::max(hr, 1.0)), false);
		}
	}

	if (occluder_stride > 0) light_blobs(P.blobs, L, occluder_stride, 0, &P.occ);
	tubes_hint = P.tubes.size(); blobs_hint = P.blobs.size();
	return P;
}

// widen primitives narrower than min_px pixels at their distance (density / emission scaled by the same factor)
// the eigenvalues and (orthonormal) eigenvectors of a symmetric 3x3: Jacobi rotations
inline void sym3_eigen(const double M[3][3], double ev[3], V3 ax[3])
{
	double A[3][3], R[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
	for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) A[i][j] = M[i][j];
	const double tiny = 1e-12 * (std::fabs(A[0][0]) + std::fabs(A[1][1]) + std::fabs(A[2][2]));
	for (int sweep = 0; sweep < 8 && std::fabs(A[0][1]) + std::fabs(A[0][2]) + std::fabs(A[1][2]) > tiny; sweep++)
		for (int p = 0; p < 2; p++)
			for (int q = p + 1; q < 3; q++) {
				if (std::fabs(A[p][q]) <= 1e-300) continue;
				const double th = (A[q][q] - A[p][p]) / (2.0 * A[p][q]);
				const double t = (th >= 0 ? 1.0 : -1.0) / (std::fabs(th) + std::sqrt(th * th + 1.0)), c = 1.0 / std::sqrt(t * t + 1.0), sn = t * c;
				for (int k = 0; k < 3; k++) { const double x = A[k][p], y = A[k][q]; A[k][p] = c * x - sn * y; A[k][q] = sn * x + c * y; }
				for (int k = 0; k < 3; k++) { const double x = A[p][k], y = A[q][k]; A[p][k] = c * x - sn * y; A[q][k] = sn * x + c * y; }
				for (int k = 0; k < 3; k++) { const double x = R[k][p], y = R[k][q]; R[k][p] = c * x - sn * y; R[k][q] = sn * x + c * y; }
			}
	for (int i = 0; i < 3; i++) { ev[i] = A[i][i]; ax[i] = V3(R[0][i], R[1][i], R[2][i]); }
}
// tube_filter_px > 0: a tube is blurred by that many pixels instead (width^2 + filter^2, the same smoke across it), the way
// a pixel blurs a thin line - a hard floor drew every part of a far trail narrower than it at the floor's width, the
// head included, so it started at its widest and never seemed to grow (the project lead 2026-12-18: "the trail starts out
// at maximum fatness and then grows from there, but you can't really see the smoke behind it expanding")
// What is widened keeps what it covers (the project lead 2026-12-20: "explosions and trails at a distance are scaled too
// large ... giant black blobs"): a shape widened k times used to be thinned only k times, so it stayed as dark through its
// middle over k (a tube) or k^2 (a puff) times the area - an AIM-120's burst blotted out 700 m2 at 1 km and 40 000 at 80.
// Now the share of the picture it covers, the integral of 1 - exp(-optical depth), is what stays: in optical depths t
// through the middle that is ~sqrt(ln(1 + t^2)) x width for a tube and ~ln(1 + t) x area for a puff, so thin smoke thins
// with the area it is spread over and smoke already opaque loses its opacity only as it truly shrinks under a pixel.
// Glow loses only the square root of that area: fire is far brighter than the white it is drawn with, so a flame smaller than
// a pixel still shows as a faint dot - as far-off fires do - instead of vanishing.
inline double cover_tube(double t, double k) { const double g2 = std::log1p(t * t) * k * k; return std::sqrt(std::expm1(std::min(g2, 600.0))); }   // k: old / new width
inline double cover_puff(double t, double a) { return std::expm1(std::log1p(std::max(t, 0.0)) * a); }                                        // a: old / new area
inline void footprint(Prims& P, const V3& cam, double px_angle, double min_px, double tube_filter_px = 0.0)
{
	constexpr double SQPI = 1.7724538509055159;
	auto widen = [&](Tube& t, double s2) {
		const double k = t.s / std::max(s2, 1e-9);
		if (t.rho > 0) t.rho = cover_tube(SQPI * t.rho * t.s, k) / (SQPI * s2);
		t.em = t.em * (k * std::sqrt(k));
		t.s = s2;
	};
	for (auto& t : P.tubes) {
		const double px = len((t.a + t.b) * 0.5 - cam) * px_angle;
		if (tube_filter_px > 0) { const double f = px * tube_filter_px; widen(t, std::sqrt(t.s * t.s + f * f)); }
		else if (t.s < px * min_px) widen(t, px * min_px);
	}
	for (auto& b : P.blobs) {
		const double dist = len(b.c - cam), smin = dist * px_angle * min_px;
		// each of its own directions widened to the floor by itself. All three used to be scaled by what the thinnest one
		// needed: a burning wreck's flame, 0.5 x 6 m, came out 594 m long at 64 km, a huge streak dancing with the flames
		// (the project lead 2026-12-19: "a distant fire that is causing a massive dancing red and orange shape")
		if (b.M[0][0] + b.M[1][1] + b.M[2][2] <= 1.0 / std::max(smin * smin, 1e-12)) continue;   // (no direction can be thinner)
		double ev[3]; V3 ax[3];
		sym3_eigen(b.M, ev, ax);
		const double smallest = 1.0 / std::sqrt(std::max({ev[0], ev[1], ev[2], 1e-12}));
		if (!(smallest < smin)) continue;
		// through its middle along the line of sight, before and after; the rest of its volume is its area on the screen
		const V3 d = (b.c - cam) * (1.0 / std::max(dist, 1e-9));
		auto depth = [&]() { double q = 0; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) q += d[i] * b.M[i][j] * d[j]; return 1.0 / std::sqrt(std::max(q, 1e-12)); };
		const double d0 = depth();
		double vol = 1.0;   // old / new volume
		V3 sig;
		for (int i = 0; i < 3; i++) {
			const double s0 = 1.0 / std::sqrt(std::max(ev[i], 1e-12)), s1 = std::max(s0, smin);
			(i == 0 ? sig.x : i == 1 ? sig.y : sig.z) = s1;
			vol *= s0 / s1;
		}
		make_M(ax, sig, b.M);
		const double d1 = depth(), area = std::min(vol * d1 / d0, 1.0);
		if (b.rho > 0) b.rho = cover_puff(SQPI * b.rho * d0, area) / (SQPI * d1);
		b.em = b.em * (d0 / d1 * std::sqrt(area));
	}
}

// ---------------------------------------------------------------- conservative world box of a shot at one age
// (for skipping off-screen shots before any primitive / lighting / binning work)
inline void shot_bounds(const Shot& S, double age, V3& lo, V3& hi)
{
	lo = hi = S.p0;
	auto add = [&](const V3& p) {
		lo = V3(std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z));
		hi = V3(std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z));
	};
	double margin = 5.0;
	// smoke carried along the path (slowest .. fastest slices stop at tau * V) plus the rise
	double tau_max = 0.5;
	if (S.disc.on) tau_max = std::max(tau_max, S.disc.st.tau1);
	if (S.ball.on) tau_max = std::max(tau_max, S.ball.st.tau1);
	if (S.column.on) tau_max = std::max(tau_max, S.column.st.tau1);
	add(S.p0 + carry(S.V, age, tau_max) + V3(0, 0.8 * S.lift(age), 0));
	add(S.p0 + V3(0, 0.8 * S.lift(age), 0));
	if (S.disc.on) margin = std::max(margin, 3.0 * (S.disc.R + S.disc.grow * S.slow(age)) + S.disc.th * 3);
	if (S.ball.on) margin = std::max(margin, 3.0 * (S.ball.R * (1 + S.ball.spread) + S.ball.grow * S.slow(age)));
	if (S.column.on) margin = std::max(margin, 3.0 * (S.column.r + 0.4 * S.slow(age)) + S.column.L);
	if (S.flash.on) margin = std::max(margin, 3.0 * (S.flash.R + S.flash.grow) * 1.3);
	for (auto& pc : S.pieces) {
		if (pc.t.empty()) continue;
		if (pc.kind == Piece::Motor) {   // the runaway's corkscrew so far, its smoke's growth and rise, its flame
			const double end = std::min(age, pc.burn);
			for (size_t k = 0; k < pc.t.size() && pc.t[k] <= end; k += 4) add(pc.p[k]);
			add(pc.at(end));
			margin = std::max(margin, 3.0 * (pc.r0 + pc.grow * S.slow(age)) + 0.3 * S.lift(age) + pc.flame_l + 3.0 * pc.head_w);
			continue;
		}
		if (pc.kind == Piece::Chunk) {
			// the trail lies along the path flown so far: sample it, plus the smoke's growth and wander (and a glowing head
			// past the trail's end: ember tail)
			double end = std::min(age, pc.glow_t());
			for (size_t k = 0; k < pc.t.size() && pc.t[k] <= end; k += 4) add(pc.p[k]);   // every bend of a wobbling path
			add(pc.at(end));
			margin = std::max(margin, 3.0 * (pc.r0 + pc.grow * age) + pc.wig * age * 1.5 + 0.4 * age + 3.0 * pc.head_w);
		} else {
			add(pc.at(std::max(0.0, age - 0.05)));
			add(pc.at(age));
			margin = std::max(margin, 3.0 * pc.width + 1.0);
		}
	}
	for (auto& h : S.hits) {   // impacts on the ground: the dust's spread and rise
		const double a = age - h.t;
		if (a < 0 || a > h.life) continue;
		add(h.p);
		margin = std::max(margin, 3.0 * (h.r + 0.8 * S.slow(a)) * 1.5 + 0.6 * S.slow(a) + 2.0);
	}
	// everything smoky drifts with the wind (by up to drift(age)): stretch the box along it
	const V3 dr = S.drift(age);
	lo = V3(std::min(lo.x, lo.x + dr.x), std::min(lo.y, lo.y + dr.y), std::min(lo.z, lo.z + dr.z));
	hi = V3(std::max(hi.x, hi.x + dr.x), std::max(hi.y, hi.y + dr.y), std::max(hi.z, hi.z + dr.z));
	lo = lo - V3(margin, margin, margin);
	hi = hi + V3(margin, margin, margin);
}

// a smoke trail's bulges (the project lead 2026-12-02: "the streamers look vastly different from the billows, add the
// same detail to the streamers"): the billows' noise, light and shade (blob_erosion) on a trail's tube. The bulges
// have ONE size along a whole trail and are placed by where the smoke was shed (Tube::no), so they run on from
// segment to segment (as far as the smoke has not been pulled about since; the joints cross-fade the rest) and stay
// with the smoke as it drifts; on a young, thin trail they are lumps along it, on an
// old, wide one detail across it. Under a few pixels they fade out and cost nothing.
// rel: the ray's closest point to the axis, from the tube's end a; q: its distance from the axis squared, in radii;
// t: its distance from the camera. Returns what is left of the smoke there; *relief: its light and shade
// A missile trail's surface (the project lead 2026-12-20, captures of an SA-10's: "too thick and uniform ... it looks like a
// thick white liquid almost"). Smoke that dense shows only its outside: an outline and the light on it, and both were smooth.
// Here the noise, read on the side facing the camera where the smoke turns opaque, moves that outside in and out - each ray's
// distance from the axis is measured in a radius that is the lumps' own there, so the outline breaks up however dense it is -
// and lights it: the lumps' sunward sides (their upper sides, in a cloud's shadow) bright, the others and the folds between
// darker, the more the denser the smoke (thin smoke lets the light through). With the lumps under a few pixels it is their
// average. The shader (impacts.hlsl tube_billow) is a line-for-line copy.
constexpr double BILLOW_S = 1.25;   // a tube drawn so is this much wider than its smoke (the lumps cut it back)
constexpr double BILLOW_N = 0.6;    // the noise's average, as far as the smoke it leaves goes
// the share of a tube's smoke the surface leaves on average, for the density to make up
inline double billow_keeps(const Noise& nz) { const double g = 1.0 - (1.0 - BILLOW_N) * nz.b_carve; return g * g * (1.0 - (1.0 - BILLOW_N) * nz.b_hollow); }
// The lumps keep their size in the trail's own width as it spreads: across it they ride on the smoke, along it - where it does
// not stretch - they give way to longer ones, each octave fading into the next (T.lvl: log2 of its width over the width its
// places along it, no.x / no.y, were counted in). With one length for life an old trail, several times as wide, showed them
// as thin bands across it (the project lead 2026-12-20: "tiger striped"). They do not turn round the axis ("a rolling tube").
// Up close the ray goes THROUGH the smoke: BILLOW_STEPS samples of the density along it, lit and seen through each other,
// in place of one on its outside - which drew hard rings and contours looking down a trail ("too solid ... particularly
// looking down the long end of the tube").
constexpr int BILLOW_STEPS = 4;
// A burning wreck's soot (T.soot; the project lead 2026-12-20: "we need to add texture to the smoke, as it looks like
// thick black detail-less oil painting blotches. Particularly as it dissipates over time"): the same body, with
//  - detail at every size, not only lumps about its width: two finer octaves of the baked noise (a third and a ninth of its
//    lumps), drawn out along the coarse one's slopes as a real eddy stretches the smaller ones in it, each down to a few pixels
//  - strands: its density there is exp(k n), n the noise - the spread of densities a real mixing plume has, its average kept
//    whatever k (the c below) - and k grows as it spreads (lvl), so it comes apart in wisps and gaps, never an even haze
// Its flames (T.fire) are the same surface, glowing: k stronger, the noise laid along the tube and drawn out (the caller's
// no), so what burns is torn tongues streaming back (the project lead 2026-12-20: "our fire looks like 'blobs' instead of
// 'licks' of flame") - they were round puffs.
constexpr double SOOT_TEX = 0.48, SOOT_TEX_SD = 0.131;   // the baked noise's average and spread (measured)
constexpr double SOOT_SD = 0.111;                         // trail_noise's spread (measured; its average is 0.5)
// Vortices (the project lead 2026-12-20: "control for thermal expansion, cooling, and most importantly EDDIES. VORTICES. Hot
// columns of air cooling as they expand"): hot smoke rising through cold air rolls up. The noise is read through a field of
// eddies - each a ball in which the smoke has been wound round an axis of its own, most at its middle, not at all at its rim
// - so strands, gaps, outline and light all curl. How far it has wound (S, radians) goes with how far the smoke has widened:
// its heat and its spin both thin out over the width, so it winds fast while young and hot and slows as it cools. Three sizes of
// eddy, all smaller than the trail is wide, each its own way and at its own pace - one wider than the trail turned all of it as
// a block ("the whole tube rotates uniformly") (the finest detail hardly follows: turbulence makes it anew all the time, and wound as far it is combed into grooves),
// one hash and one rotation each: far less than one octave of the noise itself. The shader has the same.
inline V3 vortex(const V3& c, double cell, double shift, double S)
{
	const V3 u = (c + V3(shift, 1.7 * shift, 0.6 * shift)) * (1.0 / cell), i(std::floor(u.x), std::floor(u.y), std::floor(u.z));
	uint32_t h = (uint32_t(int(i.x)) * 73856093u) ^ (uint32_t(int(i.y)) * 19349663u) ^ (uint32_t(int(i.z)) * 83492791u);
	h ^= h >> 16; h *= 0x7feb352du; h ^= h >> 15; h *= 0x846ca68bu; h ^= h >> 16;
	const double hx = double(h & 255u) / 255.0, hy = double((h >> 8) & 255u) / 255.0, hz = double((h >> 16) & 255u) / 255.0, hs = double(h >> 24) / 255.0;
	const V3 d = u - i - V3(0.43 + 0.14 * hx, 0.43 + 0.14 * hy, 0.43 + 0.14 * hz);
	const double k = 1.0 - dot(d, d) / (0.43 * 0.43);
	if (k <= 0) return c;
	V3 ax(hy - 0.5, hz - 0.5, hx - 0.5);
	ax = ax * (1.0 / std::sqrt(dot(ax, ax) + 1e-4));
	const double th = S * (hs - 0.5 < 0 ? -1.0 : 1.0) * (0.15 + 1.6 * std::fabs(2.0 * hs - 1.0)) * k * k, cs = std::cos(th), sn = std::sin(th);
	return c + (d * cs + cross(ax, d) * sn + ax * (dot(ax, d) * (1.0 - cs)) - d) * cell;
}
inline V3 vortices(const V3& c, double S) { return S <= 0 ? c : vortex(vortex(vortex(c, 17.0, 5.0, 0.7 * S), 11.0, 60.0, S), 7.0, 23.0, 1.2 * S); }
inline Noise soot_noise(const Noise& nz) { Noise n = nz; n.b_carve = nz.s_carve; n.b_hollow = 0; n.b_shade = nz.s_shade; n.b_crease = nz.s_crease; return n; }
inline double tube_billow(const V3& rel, double q, const Tube& T, const Noise& nz0, double* relief, double t, const V3& d, double zmax)
{
	const bool fire = T.fire, soot = T.soot || fire, air_f = (soot && !fire) || T.air;   // (air_f: read at its place in the air)
	const Noise nz = soot ? soot_noise(nz0) : nz0;
	const double ks = fire ? nz.s_fire : soot ? nz.s_strands + (nz.s_old - nz.s_strands) * std::clamp(T.lvl, 0.0, 1.0) : 0.0;
	const double spin = fire ? nz.s_fspin : soot ? nz.s_spin * std::clamp(T.lvl, 0.0, 1.0) : T.air ? T.lvl : T.no.z;   // (a missile's: its own eddies and the blast from above)
	// how much of it the air has mixed away for good: from its thinnest parts inward, never all of it fading at once
	const double gone = soot && !fire ? nz.s_gone * [](double u) { u = std::clamp(u, 0.0, 1.0); return u * u * (3.0 - 2.0 * u); }((T.lvl - 0.45) / 0.55) : 0.0;
	const V3 ab = T.b - T.a;
	const double L = std::max(len(ab), 1e-6), s = std::max(T.s, 1e-3);
	const V3 ax = ab * (1.0 / L);
	const double al = dot(rel, ax), da = dot(d, ax), tau0 = 1.7724538509 * T.rho * s;
	const V3 perp = rel - ax * al, dp = d - ax * da;
	const V3 side = std::fabs(ax.y) < 0.9 ? V3(0, 1, 0) : V3(1, 0, 0);
	const V3 e1 = norm(cross(ax, side)), e2 = cross(ax, e1);
	const double tpm = nz.b_nk / s, pix = nz.pix_ang * std::max(t, 0.0);
	const double w = pix > 0 ? std::clamp(16.0 / tpm / pix / 2.0 - 0.5, 0.0, 1.0) : 1.0;
	// (soot: octaves of its real width, and read at its place in the air - one field for all of its stretches. Laid out along
	// each stretch's own axis they were wide thin slices, every bend of the trail tilting one's lumps against the next's:
	// "long linear strands", the project lead 2026-12-20)
	const double lev = air_f ? std::log2(s / BILLOW_S) : T.lvl, m = std::floor(lev), bl = lev - m, b = bl * bl * (3.0 - 2.0 * bl), bn = 1.0 / std::sqrt((1.0 - b) * (1.0 - b) + b * b);
	const double k0 = 0.65 * std::exp2(-m), k1 = 0.5 * k0;
	const V3 Lg = norm(V3(0, 1.0 - T.lit, 0) + nz.sun * T.lit + V3(0, 1e-3, 0));
	// (soot hides what is behind it and is lit only from outside, so its light and shade show at once; white smoke passes light on)
	const double thick = 1.0 - std::exp(-(soot ? 1.2 : 0.35) * tau0);
	// at a place in it (p: from the axis, a: along it): the share of the smoke there, and its light
	auto at = [&](const V3& p, double a, double qk, double& light) {
		double n = BILLOW_N, dn = 0, var = SOOT_SD * SOOT_SD * w * w;   // dn: the noise about its average; var: its spread, squared
		V3 gw;
		if (w > 0) {
			double f0[4], f1[4] = {0.5, 0, 0, 0}, xs[3], fi[3] = {0, 0, 0};
			const V3 air = (T.no + ax * a + p) * (nz.b_nk * std::exp2(-m));   // (soot: in noise units of the finer octave)
			const double x = T.no.x + (T.no.y - T.no.x) * std::clamp(a, -0.5 * L, 1.5 * L) / L, y = dot(p, e1) * tpm, z = dot(p, e2) * tpm, pu = pix * tpm * 2.5;
			V3 c0 = air_f ? air : V3(x * k0, y + (fire ? T.no.z : 0.0), z), c1 = air_f ? air * 0.5 : V3(x * k1, c0.y, z);
			const V3 u0 = c0, u1 = c1;
			if (spin > 0) { c0 = vortices(c0, spin); if (b > 0.01) c1 = vortices(c1, spin); }
			trail_noise(c0 + V3(37.0 * m, 11.0, 37.0), pu, f0);
			if (b > 0.01) trail_noise(c1 + V3(37.0 * (m + 1.0), 11.0, 37.0), pu, f1);
			const double n0 = 0.5 + ((f0[0] - 0.5) * (1.0 - b) + (f1[0] - 0.5) * b) * bn;   // (as strong half way between two octaves as in one)
			n = BILLOW_N + (n0 - BILLOW_N) * w; dn = (n0 - 0.5) * w;
			for (int i = 0; i < 3; i++) xs[i] = f0[i + 1] * (1.0 - b) + f1[i + 1] * b;
			const double fine_k = soot ? nz.s_fine : nz.b_fine;
			if (fine_k > 0) {
				const NoiseTex& N3 = noise_tex();
				const V3 dr(xs[1] * 11.0, -xs[0] * 11.0 + xs[2] * 7.0, -xs[1] * 11.0);   // (across the slope: along the eddy's own edge)
				for (int o = 0; o < 2; o++) {
					const double F = o == 0 ? 2.9 : 8.3, wt = fine_k * (o == 0 ? (soot ? -0.24 : 0.24) : 0.16);   // (the first upside down: strands round gaps, not blobs with cracks between)
					const double tpx = pix * tpm * F, fade = tpx > 0 ? std::clamp(16.0 / tpx / 3.0 - 0.5, 0.0, 1.0) : 1.0;   // (a lump of it: 16 texels)
					if (fade <= 0) continue;
					const double lod = tpx > 0 ? std::max(0.0, std::log2(tpx) + 1.0) : 0.0;
					const V3 off = V3(5.0, 23.0, 41.0) * double(o + 1);
					double a4[4], b4[4];
					N3.sample4((u0 + (c0 - u0) * 0.25 + V3(19.0 * m, 0, 0) + dr * 0.5) * F + off, lod, a4);
					if (b > 0.01) { N3.sample4((u1 + (c1 - u1) * 0.25 + V3(19.0 * (m + 1.0), 0, 0) + dr * 0.5) * F + off, lod, b4); for (int i = 0; i < 4; i++) a4[i] += (b4[i] - a4[i]) * b; }
					const double df = (a4[0] - SOOT_TEX) * bn * 2.0 * wt * fade * w;
					n += df; dn += df; var += 4.0 * SOOT_TEX_SD * SOOT_TEX_SD * wt * wt * fade * fade * w * w;
					for (int i = 0; i < 3; i++) fi[i] += a4[i + 1] * 2.2 * wt * fade;
				}
			}
			for (int i = 0; i < 3; i++) xs[i] = xs[i] * bn + fi[i];
			gw = (air_f ? V3(xs[0], xs[1], xs[2]) : ax * xs[0] + e1 * xs[1] + e2 * xs[2]) * w;
		}
		V3 N = p * (1.0 / std::max(len(p), 0.6 * s)) - gw * (soot ? 2.0 : 1.2);
		N = N * (1.0 / std::max(len(N), 1.0));
		light = std::clamp((1.0 + thick * nz.b_shade * (0.6 + 0.4 * T.lit) * (dot(N, Lg) - 0.45 * T.lit)) * (1.0 + thick * nz.b_crease * (n - 0.5 - 0.2 * T.lit) * 1.5), 0.3, 1.5);
		if (soot) {
			// (its light: the fine lumps' too, and the gaps between its strands let the light in from behind)
			light = std::clamp((1.0 + thick * nz.b_shade * (dot(N, Lg) - 0.45 * T.lit)) * (1.0 + (0.3 + 0.7 * thick) * nz.b_crease * (n - 0.6) * 2.0), 0.3, 1.8);
			const double g = std::max(1.0 - nz.b_carve * (1.0 - std::clamp(n, 0.0, 1.0)), 0.1);
			return std::max(std::exp(std::clamp(2.0 * ks * dn - 2.0 * ks * ks * var - std::min(qk * (1.0 / (g * g) - 1.0), 60.0), -60.0, 3.0)) - gone, 0.0);
		}
		const double g = 1.0 - nz.b_carve * (1.0 - n);
		return std::exp(-std::min(qk * (1.0 / (g * g) - 1.0), 60.0)) * (1.0 - nz.b_hollow * (1.0 - n));
	};
	const double near_k = pix > 0 ? std::clamp((s / pix - 8.0) / 12.0, 0.0, 1.0) : 1.0;   // (its radius on the screen: 8 .. 20 px)
	double v1 = 0, r1 = 1, v2 = 0, r2 = 1;
	if (near_k < 1) {   // far: one look, on the side facing the camera, where it turns opaque
		const double dl = std::max(len(dp), 0.2), h = std::sqrt(std::max(std::clamp(std::log(1.0 + tau0), 0.2, 2.5) - q, 0.0)) * s;
		v1 = at(perp - dp * (h / dl), al - da * h / dl, q, r1);
	}
	if (near_k > 0) {
		const double sn2 = std::max(dot(dp, dp), 1e-4), tc = t - dot(perp, dp) / sn2;   // (nearest to the axis)
		const V3 pc = perp + dp * (tc - t);
		const double half = std::sqrt(std::max(4.84 * s * s - dot(pc, pc), 0.0) / sn2);
		double A = std::max(tc - half, 0.0), B = std::min(tc + half, zmax);
		if (std::fabs(da) > 1e-3) {   // (and level with the segment)
			// (its joints' cross-fades included; never outside the stretch within its reach: square on, its ends lie anywhere along
			// the ray, and a place taken from them drew a hairline across the trail)
			const double e = 2.0 * s, u0 = t + (-e - al) / da, u1 = t + (L + e - al) / da, A0 = A, B0 = std::max(A, B);
			A = std::clamp(std::min(u0, u1), A0, B0); B = std::clamp(std::max(u0, u1), A0, B0);
		}
		if (B < A) B = A;
		{
			const double h = std::max(B - A, 0.02 * s) / BILLOW_STEPS;
			double sv = 0, sw = 0, sl = 0, st = 0, Tr = 1;
			for (int k = 0; k < BILLOW_STEPS; k++) {
				const double tk = A + h * (k + 0.5);
				const V3 p = perp + dp * (tk - t);
				const double qk = dot(p, p) / (s * s), wk = std::max(std::exp(-qk), 1e-9);
				double l;
				const double vk = at(p, al + da * (tk - t), qk, l), o = 1.0 - std::exp(-T.rho * wk * vk * h);
				sv += wk * vk; sw += wk; sl += Tr * (o + 1e-9) * l; st += Tr * (o + 1e-9); Tr *= 1.0 - o;
			}
			v2 = sv / sw; r2 = sl / st;
		}
	}
	if (relief) *relief = r1 * (1.0 - near_k) + r2 * near_k;
	return v1 * (1.0 - near_k) + v2 * near_k;
}
inline double tube_erosion(const V3& rel, double q, const Tube& T, const Noise& nz, double* relief, double t, const V3& d = V3(0, 0, 1), double zmax = 1e7)
{
	if (relief) *relief = 1.0;
	if (nz.on < 0.5 || T.nk <= 0) return 1.0;
	if (T.lit >= 0) return tube_billow(rel, q, T, nz, relief, t, d, zmax);
	// in the smoke's own coordinates (damage_trail.hpp bulges): along = the samples' places (no.x at a .. no.y at b),
	// across = the distance from the axis in the tube's radii x nk
	const V3 ab = T.b - T.a;
	const double L = std::max(len(ab), 1e-6);
	const V3 ax = ab * (1.0 / L);
	const double u = dot(rel, ax) / L;
	const V3 perp = rel - ax * (u * L);
	const V3 f1 = norm(std::fabs(ax.y) < 0.9 ? cross(ax, V3(0, 1, 0)) : cross(ax, V3(1, 0, 0))), f2 = cross(ax, f1);
	// rolling round the axis by no.z (its roll angle, damage_trail.hpp bulges), churning with it
	const double cr = std::cos(T.no.z), sn = std::sin(T.no.z);
	const V3 e1 = f1 * cr + f2 * sn, e2 = f2 * cr - f1 * sn;
	const double sr = std::max(T.s, 1e-3), tpm = T.nk / sr;   // noise units per metre across
	const double pix = nz.pix_ang * std::max(t, 0.0);
	const double w = pix > 0 ? std::clamp(16.0 / tpm / pix / 3.0 - 0.5, 0.0, 1.0) : 1.0;
	if (w <= 0) return 1.0;
	double s4[4];
	trail_noise(V3(T.no.x + (T.no.y - T.no.x) * u, dot(perp, e1) * tpm + 11.0, dot(perp, e2) * tpm + 37.0 + 0.8 * T.no.z), pix > 0 ? pix * tpm * std::exp2(nz.lod_bias) : 0.0, s4);
	const V3 gw = ax * s4[1] + e1 * s4[2] + e2 * s4[3];   // (its change, back in the world's directions, for the light)
	const double n = s4[0], e = std::clamp(q / 3.0, 0.0, 1.0);
	double rl = 1.0 - nz.relief * 2.4 * (nz.sun.x * gw.x + nz.sun.y * gw.y + nz.sun.z * gw.z);
	rl *= 1.0 + nz.crease * (std::min(1.0, n * 1.6) - 0.75) * 1.33;
	if (relief) *relief = 1.0 + (std::clamp(rl, 0.3, 1.5) - 1.0) * w;
	const double v = 1.0 + nz.amp * (2.0 * n - 1.0) - nz.edge * e * (1.0 - n) * 2.0;
	return 1.0 + (std::clamp(v, 0.0, 1.0) - 1.0) * w;
}

// a billow's noise is looked up only where the billow adds something a pixel can show: under a 1000th of optical
// depth and of glow it goes in smooth (the difference is under that; an old, thin cloud is mostly such faint overlaps)
inline bool noise_shows(double I, double rho, const V3& em) { return I * rho >= 1e-3 || I * std::max({em.x, em.y, em.z}) >= 1e-3; }

// ---------------------------------------------------------------- CPU reference of the GPU per-pixel shading
// (impacts.hlsl implements exactly this; test_impacts.cpp compares it with the Python bench)
struct Shaded { V3 col; double trans; double depth; };
// the relief's light on a sunlit bulge (rl > 1) rolls off towards top - or the smoke's own colour, if haze has already
// made it brighter - so the bulges of a grey smoke cannot lift it cloud-white (the project lead 2026-12-02). As the shader.
inline V3 relief_lift(const V3& c, double rl, double top)
{
	if (rl <= 1.0 || top <= 0) return c * rl;
	const double cm = std::max({c.x, c.y, c.z}), lim = std::max(top, cm);
	if (cm <= 1e-6 || lim - cm < 1e-4) return c;
	const double w = lim - cm, m2 = cm + w * std::tanh((cm * rl - cm) / w);
	return c * (m2 / cm);
}
// our smoke hides our fire behind it (the project lead 2026-12-17: "our fire effect is not occluded by our smoke"):
// the shapes come unsorted, so where the smoke and the glow sit along the ray is kept as two depth distributions
// (the smoke's: mean and spread, its shapes' own depth included; the glow's: its mean), and the glow is dimmed by the
// smoke in front of it: exp(-tau x P(smoke before glow)), P a logistic stand-in for the normal CDF. impacts.hlsl OC.
struct Occl {
	double t0 = 0, s0 = 0, s1 = 0, s2 = 0, sw = 0, e0 = 0, e1 = 0;
	bool any = false;
	void add(double tau_i, double em_i, double t_i, double w_i)
	{
		if (tau_i <= 0 && em_i <= 0) return;
		if (!any) { any = true; t0 = t_i; }
		const double dt = t_i - t0;
		s0 += tau_i; s1 += tau_i * dt; s2 += tau_i * dt * dt; sw += tau_i * w_i * w_i;
		e0 += em_i; e1 += em_i * dt;
	}
	double through(double k = 1.0) const   // k: Noise::glow_through
	{
		if (s0 <= 1e-6 || e0 <= 1e-9) return 1.0;
		const double m = s1 / s0, te = e1 / e0;
		const double sd = std::sqrt(std::max(s2 / s0 - m * m, 0.0) + sw / s0) + 0.5;
		const double before = 1.0 / (1.0 + std::exp(-1.702 * (te - m) / sd));
		return std::exp(-s0 * before * k);
	}
};
inline Shaded shade(const V3& o, const V3& d, double zmax, const Prims& P)
{
	double tau = 0, wt = 0, wz = 0;
	V3 em;
	Occl oc;
	KBuf kb(P.layers, P.layer_sharp);
	DepthBins db(P.order_lo, P.order_k);
	const bool ordered = P.order_k > 0;
	for (auto& t : P.tubes) {
		double tr, q, rel = 1.0;
		double I = tube_integral(o, d, t.a, t.b, t.s, zmax, &tr, t.ja, t.jb, &q);
		if (I <= 0) continue;   // as the shader: nothing from this one
		if (t.nk > 0 && noise_shows(I, t.rho, t.em)) I *= tube_erosion(o + d * tr - t.a, q, t, P.nz, &rel, tr, d, zmax);
		tau += I * t.rho; if (ordered) db.add(I * t.rho, tr, relief_lift(t.col, rel, P.nz.lift_top)); else kb.add(I * t.rho, tr, t.s, relief_lift(t.col, rel, P.nz.lift_top)); em += t.em * I; wt += I; wz += I * tr;
		oc.add(I * t.rho, I * std::max({t.em.x, t.em.y, t.em.z}), tr, t.s);
	}
	for (auto& b : P.blobs) {
		double tp, q, aa;
		double I = blob_integral(o, d, b.c, b.M, zmax, &tp, &q, &aa);
		if (I <= 0) continue;
		double rel = 1.0;
		if (b.seed >= 0 && noise_shows(I, b.rho, b.em)) I *= blob_erosion(o + d * tp - b.c, q, b.M, b.seed, b.churn, P.nz, &rel, tp, d, aa);
		tau += I * b.rho; if (ordered) db.add(I * b.rho, tp, relief_lift(b.col, rel, P.nz.lift_top)); else kb.add(I * b.rho, tp, 1.0 / std::sqrt(2.0 * std::max(aa, 1e-12)), relief_lift(b.col, rel, P.nz.lift_top)); em += b.em * I; wt += I; wz += I * tp;
		oc.add(I * b.rho, I * std::max({b.em.x, b.em.y, b.em.z}), tp, 1.0 / std::sqrt(2.0 * std::max(aa, 1e-12)));
	}
	double a = 1.0 - std::exp(-tau);
	V3 smoke = tau > 1e-9 ? soft_clip(ordered ? db.premult() * (1.0 / std::max(a, 1e-12)) : kb.colour()) * a : V3();   // as the shader: relief can lift lit bulges past white
	em = em * oc.through(P.nz.glow_through);   // the fire behind our smoke is hidden by it (glow_through of its depth)
	V3 glow(1 - std::exp(-em.x), 1 - std::exp(-em.y), 1 - std::exp(-em.z));
	double gm = std::max({glow.x, glow.y, glow.z});
	return {smoke * (1 - gm) + glow, std::exp(-tau), wt > 1e-6 ? wz / wt : 1e30};
}

} // namespace mfx
