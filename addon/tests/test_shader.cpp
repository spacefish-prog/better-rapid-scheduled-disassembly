// The shader's own trail surface (shaders/impacts.hlsl trail_noise .. tube_billow) against its CPU copy (impacts_sim.hpp):
// the HLSL text itself is compiled here (build.sh cuts it out; clang's vectors read as HLSL's) and both are asked the same
// questions. They are meant to be line-for-line copies - a change to only one of them fails here, not in DCS.
#include "../src/impacts_sim.hpp"
#include <cstdio>
using namespace mfx;
namespace hlsl {
typedef float f3 __attribute__((ext_vector_type(3)));
typedef float f4 __attribute__((ext_vector_type(4)));
typedef int i3 __attribute__((ext_vector_type(3)));
typedef unsigned int uint;
static f4 surf, surf2, surf3, surf4, sunDir, noise2, noise3, order;
inline f3 mk3(float a, float b, float c) { return f3{a, b, c}; }
inline f3 mk3(i3 v) { return f3{float(v.x), float(v.y), float(v.z)}; }
inline f4 mk4(float a, float b, float c, float d) { return f4{a, b, c, d}; }
inline f4 mk4(float a, f3 b) { return f4{a, b.x, b.y, b.z}; }
inline i3 mki(int a, int b, int c) { return i3{a, b, c}; }
inline i3 mki(f3 v) { return i3{int(v.x), int(v.y), int(v.z)}; }
inline float min(float a, float b) { return a < b ? a : b; }
inline float max(float a, float b) { return a > b ? a : b; }
inline float clamp(float x, float a, float b) { return min(max(x, a), b); }
inline f3 clamp(f3 x, float a, float b) { return f3{clamp(x.x, a, b), clamp(x.y, a, b), clamp(x.z, a, b)}; }
inline float saturate(float x) { return clamp(x, 0, 1); }
inline float lerp(float a, float b, float k) { return a + (b - a) * k; }
inline f3 lerp(f3 a, f3 b, float k) { return a + (b - a) * k; }
inline f4 lerp(f4 a, f4 b, float k) { return a + (b - a) * k; }
inline float dot(f3 a, f3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline f3 cross(f3 a, f3 b) { return f3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float length(f3 a) { return std::sqrt(dot(a, a)); }
inline f3 normalize(f3 a) { return a / length(a); }
inline float abs(float x) { return std::fabs(x); }
inline float floor(float x) { return std::floor(x); }
inline f3 floor(f3 v) { return f3{std::floor(v.x), std::floor(v.y), std::floor(v.z)}; }
inline float exp(float x) { return std::exp(x); }
inline float exp2(float x) { return std::exp2(x); }
inline float smoothstep(float a, float b, float x) { const float t = saturate((x - a) / (b - a)); return t * t * (3 - 2 * t); }
inline float log(float x) { return std::log(x); }
inline float log2(float x) { return std::log2(x); }
inline float sqrt(float x) { return std::sqrt(x); }
inline float cos(float x) { return std::cos(x); }
inline float sin(float x) { return std::sin(x); }
inline f4 noise_at(f3 x, float lod) { double o[4]; noise_tex().sample4(V3(x.x, x.y, x.z), lod, o); return f4{float(o[0]), float(o[1]), float(o[2]), float(o[3])}; }
#define float3(...) mk3(__VA_ARGS__)
#define float4(...) mk4(__VA_ARGS__)
#define int3(...) mki(__VA_ARGS__)
// (the types themselves: a name not followed by a bracket)
using float3 = f3; using float4 = f4; using int3 = i3;
#include "../build/surface.inc"
#undef float3
#undef float4
#undef int3
}
int main()
{
	Noise nz; nz.on = 1; nz.b_nk = 16 / 1.8; nz.sun = norm(V3(0.5, 0.6, -0.4));
	nz.b_carve = 0.6; nz.b_hollow = 0.4; nz.b_shade = 0.55; nz.b_crease = 0.5;
	nz.s_carve = 0.6; nz.s_strands = 1.5; nz.s_old = 3.4; nz.s_fine = 1; nz.s_fire = 2.5; nz.s_spin = 4; nz.s_gone = 0.5; nz.s_fspin = 2; nz.b_fine = 0.6; nz.s_shade = 1.2; nz.s_crease = 1;
	auto f = [](const V3& v) { return hlsl::f3{float(v.x), float(v.y), float(v.z)}; };
	hlsl::surf = {0.6f, 0.4f, 0.55f, 0.5f}; hlsl::surf2 = {0.6f, 1.5f, 1.2f, 1.0f}; hlsl::surf3 = {1.0f, 3.4f, 2.5f, 0.6f}; hlsl::surf4 = {4.0f, 0.5f, 2.0f, 0};
	hlsl::sunDir = {float(nz.sun.x), float(nz.sun.y), float(nz.sun.z), 0}; hlsl::order = {0, 0, 0, float(nz.b_nk)};
	Rng R(5); int fails = 0;
	for (int soot = 0; soot < 4; soot++) {
		double worst = 0, sum = 0, worst_l = 0; int n = 0, off = 0;
		for (int i = 0; i < 40000; i++) {
			Tube T; T.s = R.uni(1, 30); T.a = V3(0, 0, 0); T.b = norm(R.normal3()) * R.uni(0.5, 4) * T.s; T.rho = R.uni(0.02, 4) / T.s;
			T.nk = nz.b_nk; T.no = V3(R.uni(0, 500), 0, 0); T.no.y = T.no.x + R.uni(0.5, 4) * T.nk; T.lit = R.uni(0, 1); T.lvl = R.uni(-2, 4); T.no.z = i % 2 ? R.uni(0, 6) : 0;
			if (soot == 3) { T.air = true; T.lvl = R.uni(0, 9); T.no = V3(R.uni(-3000, 3000), R.uni(-3000, 0), R.uni(-500, 500)); } else if (soot == 2) { T.soot = T.fire = true; T.no.z = R.uni(0, 8000); } else if (soot) { T.soot = true; T.lvl = R.uni(0, 1); T.no = V3(R.uni(-3000, 3000), R.uni(-3000, 0), R.uni(-500, 500)); }
			const V3 d = norm(R.normal3());
			const double t = R.uni(2, 80) * T.s, zmax = i % 7 ? 1e7 : t;
			nz.pix_ang = i % 3 ? 0.001 : 0.03; hlsl::noise3 = {0, float(nz.pix_ang), 0, 0};
			V3 rel = (T.b) * R.uni(0, 1) + R.normal3() * (0.6 * T.s);
			const V3 ax = norm(T.b), perp = rel - ax * dot(rel, ax); const double q = dot(perp, perp) / (T.s * T.s);
			double rl; const double a = tube_billow(rel, q, T, nz, &rl, t, d, zmax);
			float gl; const float b = hlsl::tube_billow(f(rel), float(q), {float(T.no.x), float(T.no.y), float(T.no.z), 1}, gl, float(t), f(T.b), float(T.s), float(T.rho), f(d), float(T.lit), float(T.lvl), T.soot, T.fire, T.air, float(zmax));
			// (floats against doubles: at the far edge a share of next to nothing; weighed by what is there to see)
			const double see = std::exp(-q), e = std::fabs(a - b) * see, l = std::fabs(rl - gl) * see * std::min(1.0, a * 20);
			if (!std::isfinite(b) || !std::isfinite(gl)) { std::printf("FAIL the shader's surface gives %f / %f\n", double(b), double(gl)); fails++; break; }
			worst = std::max(worst, e); worst_l = std::max(worst_l, l); sum += e; n++; off += e > 0.02 || l > 0.05;
		}
		std::printf("shader vs CPU, %s: share of the smoke off by %.5f on average (worst %.3f), light at worst %.3f; %d of %d points apart\n", soot == 3 ? "a missile's trail in the air" : soot == 2 ? "its flames" : soot ? "a wreck's soot" : "a missile's trail", sum / std::max(n, 1), worst, worst_l, off, n);
		if (off > n / 200 || sum / std::max(n, 1) > 0.002) { std::printf("FAIL the shader's surface is not the CPU's\n"); fails++; }
	}
	return fails ? 1 : 0;
}
