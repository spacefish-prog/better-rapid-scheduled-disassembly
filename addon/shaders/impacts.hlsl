// missile_fx impacts: per-pixel analytic shading of missile detonations.
// The core simulates each detonation on the CPU (impacts_sim.hpp) and uploads camera-relative primitives binned into
// screen tiles; this shader evaluates exactly impacts_sim.hpp's shade(): Gaussian tubes (trails, streaks, the rod
// ring) and Gaussian ellipsoids (disc, ball, column, flash, billows), each with a closed-form optical depth / glow
// along the pixel's ray, cut by DCS's own depth buffer. No ray-march steps, so no grain.
// Loaded by the core at run time from bin\missile_fx\impacts.hlsl and recompiled when the file changes (no restart).

cbuffer Frame : register(b0)
{
	float4 camF;      // xyz: camera forward (unit, DCS world axes), w: tan(horizontal half-FOV)
	float4 camR;      // xyz: right, w: tan(vertical half-FOV)
	float4 camU;      // xyz: up, w: near plane (m) of DCS's reversed infinite projection
	float4 screen;    // width, height, 1/width, 1/height
	uint4  tiles;     // tiles_x, tiles_y, tile size (px), debug flags
	float4 depthInfo; // x: depth available, y: colour gain (1 on the back buffer; hdr_gain in DCS's HDR scene), z: depth texture width, w: height
	float4 expo;      // x: DCS's current exposure (measured), y: exposure for self-lit glows, z: 1 = exposure-matched HDR output, w: glow HDR gain
	float4 noise;     // billow erosion: x amp, y edge, z freq, w on (impacts_sim.hpp Noise / blob_erosion)
	float4 noise2;    // x detail amount, y detail frequency, z noise texture size (texels), w relief (light on the bulges)
	float4 sunDir;    // xyz: direction to the sun (world), w: billow noise filter (log2 of the finest detail in pixels)
	float4 noise3;    // x bulge_m (cap on a bulge's real size, 0 = none), y one pixel's angle (rad), z depth-write opacity, w smoke layering (KBuf sharp, 0 = off)
	float4 noise4;    // billowing (impacts_sim.hpp Noise): x surface, y shape, z crease, w rim
	float4 noise5;    // x sharp, y wisp, z wisp_freq, w roll
	float4 lift;      // x: the relief's lift rolls off towards max(x, the smoke's own colour); 0 = no limit; y: scene light strength (0 = off), z: its blur (mip)
	float4 noise6;    // a burning wreck's billows (seed >= 4096, impacts_sim.hpp CRISP_SEED): x detail, y edge, z wisp, w sharp
	float4 order;     // smoke in depth order (impacts_sim.hpp DepthBins): x log(distance) of the first bin, y bins per unit of it, z on; w: a missile trail's surface, noise units per radius
	float4 camPos;    // xyz: the camera's world position the shapes were placed from (m); w: 1 = correct it by DCS's own (DcsContext)
	float4 surf;      // a missile trail's surface (tube_billow): x carve, y hollow, z shade, w crease
	float4 surf2;     // a burning wreck's: x carve, y strands, z shade, w crease
	float4 surf3;     // x its finer detail, y strands once spread out, z its flames' strands, w a missile trail's finer detail
	float4 surf4;     // x its vortices' winding once spread out (rad), y what the air mixes away of it, z the flames' vortices
};
// DCS's own per-pass constants (its context buffer, pixel-shader slot 7 in its passes): gOrigin (float4 97) + gCameraPos
// (float4 98) = this pass's camera in the world, exactly, this frame. Bound for the targeting pod's picture (the project
// lead 2026-12-18: "the smoke and effects jitter in place"): the pod's position known on the CPU is a frame or two old
// and the pod is zoomed to a fraction of a degree, so every shape is moved by the difference here.
cbuffer DcsContext : register(b5) { float4 dcsCtx[99]; };
float3 cam_shift()
{
	if (camPos.w < 0.5) return 0;
	const float3 s = (dcsCtx[97].xyz + dcsCtx[98].xyz) - camPos.xyz;
	return all(isfinite(s)) && dot(s, s) < 200.0 * 200.0 ? s : 0;   // (anything far off is not this pass's camera: no change)
}

// DCS's tone curve, measured 2026-11-24 from paired HDR/final captures: final = sRGB(ACESfit(exposure * hdr)).
// Our colours are designed as final-picture colours; going backwards gives the HDR value that DCS turns into them.
// tanh that cannot overflow: the shader's tanh is built from exponentials and gives inf / inf = NaN past ~44 - a pixel
// of NaN is black in the game's picture (the project lead 2026-12-17: the "black rotating shapes" in our brightest smoke
// came from relief_lift's tanh, its divisor the tiny gap between a white puff and the lift limit). It is +-1 by 15.
float safe_tanh(float x) { return tanh(clamp(x, -15.0, 15.0)); }
float3 srgb_to_linear(float3 c) { c = saturate(c); return c <= 0.04045 ? c / 12.92 : pow((c + 0.055) / 1.055, 2.4); }
float3 aces_inverse(float3 y)
{
	y = min(y, 0.99);   // the fit's asymptote is 1.033
	float3 a = 2.51 - 2.43 * y, b = 0.03 - 0.59 * y, c = -0.14 * y;
	return (-b + sqrt(b * b - 4.0 * a * c)) / (2.0 * a);
}
float3 to_hdr(float3 display, float exposure) { return aces_inverse(srgb_to_linear(display)) / max(exposure, 1e-6); }
// impacts_sim.hpp soft_clip: roll the brightest channel off towards 0.95, all three scaled together (no blown-out
// white, no per-channel colour fringes)
float3 soft_clip(float3 c)
{
	const float knee = 0.7, top = 0.95;
	float m = max(c.r, max(c.g, c.b));
	if (m <= knee) return c;
	float w = top - knee;
	return c * ((knee + w * safe_tanh((m - knee) / w)) / m);
}
// self-lit glow: below the knee, the designed look (1 - exp(-em) as a final-picture colour); above it, the HDR value
// keeps rising linearly (C1-continuous) instead of pinning at the tone curve's ceiling, so a brighter head stays
// brighter and blooms wider in DCS's own tonemap/bloom rather than every head clamping to the same white dot
float3 glow_to_hdr(float3 em, float exposure)
{
	const float knee = 1.5, h = 0.05;
	float3 e = min(em, knee);
	float3 base = to_hdr(1.0 - exp(-e), exposure);
	float slope = (to_hdr(1.0 - exp(-knee), exposure).x - to_hdr(1.0 - exp(-(knee - h)), exposure).x) / h;
	return base + max(em - knee, 0.0) * slope;
}

struct Tube { float3 a; float s; float3 b; float rho; float3 col; float ja; float3 em; float jb; float4 nz; };   // nz: a smoke trail's bulges: xyz lookup offset, w texels per metre (0 = smooth)   // ja, jb: joint widths at a, b (impacts_sim.hpp Tube)
struct Blob { float3 c; float rho; float4 m0; float4 m1; float3 col; float seed; float3 em; float churn; };  // M: m0 = (xx, xy, xz, yy), m1 = (yz, zz, -, -); seed < 0 = smooth; a rolling billow: (m1.z, m1.w, churn) = its turn (impacts_bin.hpp)

StructuredBuffer<Tube>  Tubes     : register(t0);
StructuredBuffer<Blob>  Blobs     : register(t1);
StructuredBuffer<uint2> TileRange : register(t2);  // (first, count) into TileList
StructuredBuffer<uint>  TileList  : register(t3);  // primitive index; bit 31 set = blob
#ifdef DEPTH_MS
Texture2DMS<float> Depth : register(t4);
#define LOAD_DEPTH(p) Depth.Load(p, 0)
#else
Texture2D<float> Depth : register(t4);
#define LOAD_DEPTH(p) Depth.Load(int3(p, 0))
#endif

struct VSOut { float4 pos : SV_Position; float2 ndc : TEXCOORD0; };

VSOut vs_main(uint id : SV_VertexID)
{
	VSOut o;
	float2 uv = float2((id << 1) & 2, id & 2);
	o.pos = float4(uv * float2(2, -2) + float2(-1, 1), 0, 1);
	o.ndc = o.pos.xy;
	return o;
}

// Abramowitz-Stegun 7.1.26 (|error| < 1.5e-7), the same as the CPU side's std::erf to well below a colour step
float erf_as(float x)
{
	float s = sign(x);
	x = abs(x);
	float t = 1.0 / (1.0 + 0.3275911 * x);
	float y = 1.0 - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t + 0.254829592) * t * exp(-x * x);
	return s * y;
}

// integral of exp(-r^2/s^2) along the unit ray d from the camera (origin) for a tube around a..b, cut at zmax.
// ja, jb: joint widths - where a trail's segments meet they cross-fade instead of ending in a cut (impacts_sim.hpp).
// The branch is impacts_sim.hpp's TUBE_Q_CUT / TUBE_END_CUT / TUBE_JOINT_CUT: most pixels of a tile are nowhere near a
// given tube and skip the branch: no exponential, none of the four error functions
float tube_integral(float3 d, float3 a, float3 b, float s, float zmax, float ja, float jb, out float t_close, out float q)
{
	// a free end (no joint: where the smoke starts or stops - a motor cutting out, the burst) fades over the tube's own
	// radius, as the smoke thins at its edge: seen from the side the ends' softness (wa) is ~0, and they were cut off
	// square (the project lead 2026-12-18: "our smoke ends with a hard square edge"). impacts_sim.hpp tube_end_w
	ja = ja > 0.0 ? ja : s; jb = jb > 0.0 ? jb : s;
	float3 ax = b - a;
	float L = max(length(ax), 1e-6);
	float3 u = ax / L;
	float3 w0 = a;                       // a - origin
	float du = dot(d, u);
	float sin2 = max(1.0 - du * du, 1e-6);
	float wd = dot(w0, d), wu = dot(w0, u);
	float t_r = (wd - du * wu) / sin2;
	float s_l = (du * wd - wu) / sin2;
	float D2 = max(dot(w0, w0) - wd * t_r + wu * s_l, 0.0);
	float sn = sqrt(sin2);
	t_close = t_r;
	q = D2 / (s * s);
	float wa = s * max(abs(du), 1e-3) / sn + 1e-6;
	float w0e = sqrt(wa * wa + ja * ja), w1e = sqrt(wa * wa + jb * jb);
	float I = 0.0;
	[branch] if (D2 <= 12.0 * s * s && s_l >= -(3.0 * wa + 2.2 * ja) && s_l <= L + 3.0 * wa + 2.2 * jb)
	{
		float full = 1.7724538509 * s / sn * exp(-D2 / (s * s));
		float win = 0.5 * (erf_as((L - s_l) / w1e) + erf_as(s_l / w0e));
		full = min(full * saturate(win), L + 2.0 * s + ja + jb);
		float wz = s / sn + 1e-6;
		I = full * 0.5 * (1.0 + erf_as((zmax - t_r) / wz)) * 0.5 * (1.0 + erf_as(t_r / wz));
	}
	// a ray nearly along the tube (the project lead 2026-12-18: "psychadelic double concentric ring fields", a ring dipole
	// where a trail or column points): the nearest point to the axis is a 0/0 there, and the ends' softness (wa) grew as
	// 1/sin, so every segment's smoke leaked along its whole infinite axis and each end drew a ring through the point the
	// axis aims at. Below sin 0.3 the smoke is summed along the ray instead - the exact density at 9 points over the
	// stretch level with the segment (ends and joints as linear cross-fades at least one sample apart, so adjacent
	// segments still add up to one), in front of the scene and within 3 spreads of its peak - which also gives where it
	// lies (its depth and distance from the axis, for the noise and the depth order); blended in below sin 0.3.
	// impacts_sim.hpp tube_integral, line for line
	[branch] if (sn < 0.3)
	{
		const float hb = smoothstep(0.1, 0.3, sn);
		const float sig = s / (sn * 1.4142136);
		const float adu = max(abs(du), 1e-3);
		float e0 = ja, e1 = jb;
		float ta = (wu - e0) / du, tb = (L + e1 + wu) / du;   // where the ray is level with the ends (s(t) = t du - wu)
		float A = max(max(min(ta, tb), t_r - 3.0 * sig), 0.0), B = min(min(max(ta, tb), t_r + 3.0 * sig), zmax);
		const float hs = max(B - A, 0.0) / 8.0 * adu;   // the samples' spacing along the axis
		e0 = max(ja, hs); e1 = max(jb, hs);
		ta = (wu - e0) / du; tb = (L + e1 + wu) / du;
		A = max(max(min(ta, tb), t_r - 3.0 * sig), 0.0); B = min(min(max(ta, tb), t_r + 3.0 * sig), zmax);
		float In = 0.0, tn = t_r, qn = q;
		if (B > A)
		{
			const float h = (B - A) / 8.0;
			float sw = 0, swt = 0, swq = 0;
			[unroll] for (int k = 0; k < 9; k++)
			{
				const float tk = A + h * k;
				const float3 pk = d * tk - a;
				const float sk = dot(pk, u);
				const float dist2 = max(dot(pk, pk) - sk * sk, 0.0);
				const float ramp = saturate((sk + e0) / (2.0 * e0)) * saturate((L + e1 - sk) / (2.0 * e1));
				const float wk = exp(-dist2 / (s * s)) * ramp * ((k == 0 || k == 8) ? 0.5 : 1.0);
				sw += wk; swt += wk * tk; swq += wk * dist2;
			}
			In = sw * h;
			if (sw > 1e-30) { tn = swt / sw; qn = swq / sw / (s * s); }
		}
		I = lerp(In, I, hb); t_close = lerp(tn, t_r, hb); q = lerp(qn, q, hb);
	}
	return I;
}

// integral of exp(-(x-c)'M(x-c)) along the unit ray d from the camera, t in (0, zmax)
float blob_integral(float3 d, float3 c, float4 m0, float4 m1, float zmax, out float t_peak, out float q_min, out float a_out)
{
	float3x3 M = float3x3(m0.x, m0.y, m0.z,
	                      m0.y, m0.w, m1.x,
	                      m0.z, m1.x, m1.y);
	float3 w = -c;
	float3 Md = mul(M, d);
	float a = max(dot(Md, d), 1e-12);
	float b = dot(Md, w);
	float cc = dot(mul(M, w), w);
	float t0 = -b / a;
	float sa = sqrt(a);
	t_peak = t0;
	a_out = a;
	q_min = max(cc - b * b / a, 0.0);
	float I = 0.0;
	[branch] if (q_min <= 12.0)   // impacts_sim.hpp BLOB_Q_CUT: beyond it the ray is well outside the billow
	{
		float core = sqrt(3.14159265 / a) * 0.5 * exp(-q_min);
		I = core * clamp(erf_as(sa * (zmax - t0)) - erf_as(-sa * t0), 0.0, 2.0);
	}
	return I;
}

// billow erosion: a line-for-line copy of impacts_sim.hpp blob_erosion - keep them identical (one difference in form,
// not in result: a rolling billow's turn arrives worked out per billow, as a quaternion in turn_q). The noise is the CPU's
// baked tileable texture (NoiseTex), filtered by the hardware: texel i sits at coordinate i, so sample at (x + 0.5) / N
// RGBA with smaller copies (mips): r = the noise, gba = its change over 4 texels along x, y, z (the relief's light and
// shade, out of the same lookup); lod picks the copy whose texels are about a pixel wide
Texture3D<float4> NoiseTex : register(t5);
SamplerState NoiseSmp : register(s0);
float4 noise_at(float3 x, float lod)
{
	float4 t = NoiseTex.SampleLevel(NoiseSmp, (x + 0.5) / noise2.z, lod);
	return float4(t.r, t.gba * (255.0 / 127.0) - 128.0 / 127.0);
}
float blob_erosion(float3 rel, float q, float4 m0, float4 m1, float seed, float churn, out float relief, float t, float3 d, float a)   // churn: see Blob
{
	relief = 1.0;
	// (the caller has already checked: noise on, an eroded billow, q <= 6 = EROSION_Q_CUT)
	bool crisp = seed >= 4096.0;
	float n_detail = crisp ? noise6.x : noise2.x, n_edge = crisp ? noise6.y : noise.y, n_wisp = crisp ? noise6.z : noise5.y, n_sharp = crisp ? noise6.w : noise5.x;
	float far_fade = min(1.0, (6.0 - q) / 1.5);
	float s = 1.0 / sqrt(max((m0.x + m0.w + m1.y) / 3.0, 1e-12));
	float3 rs = rel - d * (noise4.x * max(2.0 - q, 0.0) * 0.7071067811865476 / sqrt(max(a, 1e-12)));   // towards the billow's front surface
	float3 rn = rs;
	if (noise5.w > 0) {
		float3 turn_q = float3(m1.z, m1.w, churn);
		rn = rs + 2.0 * cross(turn_q, cross(turn_q, rs) + sqrt(max(1.0 - dot(turn_q, turn_q), 0.0)) * rs);
	}
	float big = s / max(noise.z, 1e-6);
	float fine = big / max(noise2.y, 1e-6);
	if (noise3.x > 0) fine = min(fine, noise3.x);
	float3 off = float3(seed * 1.713, seed * 3.171, seed * 0.931) + float3(7.0, -4.0, 11.0) * (noise5.w > 0 ? 0.0 : churn);
	float3 x = rn * (16.0 / big) + off, xf = rn * (16.0 / fine) + off * 1.7 + float3(17.3, 5.1, 29.7);
	float pix = noise3.y * max(t, 0.0);
	float wd = pix > 0 ? saturate(fine / pix / 3.0 - 0.5) : 1.0;
	float wr = pix > 0 ? saturate(big / 4.0 / pix / 1.5 - 0.5) : 1.0;
	float lod_k = pix > 0 ? log2(max(pix * 16.0, 1e-9)) + sunDir.w : -1e9;   // lod_of(size) = max(0, lod_k - log2(size))
	float4 s4 = noise_at(x, max(0.0, lod_k - log2(big))), f4 = 0;
	float n = s4.x;
	float nd = n;
	[branch] if (wd > 0) { f4 = noise_at(xf, max(0.0, lod_k - log2(fine))); nd = f4.x; }
	float e = saturate(q / 3.0);
	float nw = 1.0, ww = 0.0;
	if (n_wisp > 0) {
		float fw = fine / max(noise5.z, 1e-6);
		ww = pix > 0 ? saturate(fw / pix / 1.5 - 0.5) : 1.0;
		nw = noise_at(rn * (16.0 / fw) + off * 2.3 + float3(3.7, 23.1, 11.9), max(0.0, lod_k - log2(fw))).x;
	}
	if (noise2.w > 0 || noise4.y > 0 || noise4.z > 0 || noise4.w > 0) {
		float rl = 1.0;
		if (noise2.w > 0) {
			float rb = dot(sunDir.xyz, s4.yzw), rf = dot(sunDir.xyz, f4.yzw);
			rl = 1.0 - noise2.w * (wr * rb * 2.4 + wd * rf * 1.6);
		}
		if (noise4.y > 0) {
			float3x3 M = float3x3(m0.x, m0.y, m0.z, m0.y, m0.w, m1.x, m0.z, m1.x, m1.y);
			float3 g = mul(M, rs);
			float gl = length(g);
			if (gl > 1e-12) rl += noise4.y * dot(g, sunDir.xyz) / gl;
		}
		if (noise4.z > 0) rl *= 1.0 + noise4.z * (min(1.0, (0.65 * n + 0.35 * (n + (nd - n) * wd)) * 1.6) - 0.75) * 1.33;
		if (noise4.w > 0) { float b = max(0.0, dot(d, sunDir.xyz)); rl += noise4.w * e * b * b * b * b; }
		bool old = noise4.y <= 0 && noise4.z <= 0 && noise4.w <= 0;
		relief = clamp(rl, old ? 0.45 : 0.3, old ? 1.35 : 1.5);
	}
	float v = 1.0 + noise.x * (2.0 * n - 1.0) - n_edge * e * (1.0 - n) * 2.0 - n_detail * wd * (1.0 - nd) * (0.25 + e) - n_wisp * ww * (1.0 - nw) * e * 1.5;
	if (n_sharp > 0) v = 0.5 + (v - 0.5) * (1.0 + 4.0 * n_sharp * e);
	return saturate(v) * far_fade;
}

// a smoke trail's bulges: impacts_sim.hpp tube_erosion (the caller has checked: noise on, T.nz.w > 0)
// a smoke trail's bulge noise: impacts_sim.hpp gnoise_grad / gnoise_d / trail_noise, line for line - keep them identical
float3 gnoise_grad(int3 c)
{
	uint h = (uint(c.x) * 73856093u) ^ (uint(c.y) * 19349663u) ^ (uint(c.z) * 83492791u);
	h ^= h >> 16; h *= 0x7feb352du; h ^= h >> 15; h *= 0x846ca68bu; h ^= h >> 16;
	return float3(float(h & 1023u), float((h >> 10) & 1023u), float((h >> 20) & 1023u)) / 511.5 - 1.0;
}
float4 gnoise_d(float3 p)
{
	float3 fl = floor(p);
	int3 i = int3(fl);
	float3 f = p - fl;
	float3 u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0), du = 30.0 * f * f * (f * (f - 2.0) + 1.0);
	float3 G0 = gnoise_grad(i), G1 = gnoise_grad(i + int3(1, 0, 0)), G2 = gnoise_grad(i + int3(0, 1, 0)), G3 = gnoise_grad(i + int3(1, 1, 0));
	float3 G4 = gnoise_grad(i + int3(0, 0, 1)), G5 = gnoise_grad(i + int3(1, 0, 1)), G6 = gnoise_grad(i + int3(0, 1, 1)), G7 = gnoise_grad(i + int3(1, 1, 1));
	float v0 = dot(G0, f), v1 = dot(G1, f - float3(1, 0, 0)), v2 = dot(G2, f - float3(0, 1, 0)), v3 = dot(G3, f - float3(1, 1, 0));
	float v4 = dot(G4, f - float3(0, 0, 1)), v5 = dot(G5, f - float3(1, 0, 1)), v6 = dot(G6, f - float3(0, 1, 1)), v7 = dot(G7, f - float3(1, 1, 1));
	float k0 = v0, k1 = v1 - v0, k2 = v2 - v0, k3 = v4 - v0, k4 = v0 - v1 - v2 + v3, k5 = v0 - v2 - v4 + v6, k6 = v0 - v1 - v4 + v5, k7 = -v0 + v1 + v2 - v3 + v4 - v5 - v6 + v7;
	float n = k0 + k1 * u.x + k2 * u.y + k3 * u.z + k4 * u.x * u.y + k5 * u.y * u.z + k6 * u.z * u.x + k7 * u.x * u.y * u.z;
	float3 g0 = G0, g1 = G1 - G0, g2 = G2 - G0, g3 = G4 - G0, g4 = G0 - G1 - G2 + G3, g5 = G0 - G2 - G4 + G6, g6 = G0 - G1 - G4 + G5, g7 = -G0 + G1 + G2 - G3 + G4 - G5 - G6 + G7;
	float3 g = g0 + g1 * u.x + g2 * u.y + g3 * u.z + g4 * u.x * u.y + g5 * u.y * u.z + g6 * u.z * u.x + g7 * u.x * u.y * u.z;
	g += du * float3(k1 + k4 * u.y + k6 * u.z + k7 * u.y * u.z, k2 + k5 * u.z + k4 * u.x + k7 * u.z * u.x, k3 + k6 * u.x + k5 * u.y + k7 * u.x * u.y);
	return float4(n, g);
}
float4 trail_noise(float3 p, float tpp)
{
	float n = 0.0;
	float3 d = 0.0;
	[unroll] for (int o = 0; o < 3; o++) {
		float cell = o == 0 ? 16.0 : (o == 1 ? 8.0 : 4.0), wt = o == 0 ? 0.55 : (o == 1 ? 0.30 : 0.15);
		float w = wt * saturate(cell / max(2.0 * tpp, 1e-9) - 0.5);
		[branch] if (w > 0) {
			float4 g = gnoise_d(p / cell + float3(17.0, 31.0, 47.0) * o);
			n += w * g.x; d += w * g.yzw / cell;
		}
	}
	return float4(saturate(0.5 + 0.9 * n), clamp(0.9 * 4.0 * d, -1.0, 1.0));
}
// a missile trail's surface: impacts_sim.hpp tube_billow, line for line - keep them identical (lit: its share of the sun)
#define BILLOW_N 0.6
#define BILLOW_S 1.25
#define BILLOW_STEPS 4
#define SOOT_TEX 0.48
#define SOOT_TEX_SD 0.131
#define SOOT_SD 0.111
struct Billow { float3 ax, e1, e2, Lg; float x0, x1, L, s, tpm, pix, w, m, b, bn, k0, thick, lit, ks; float3 no; float spin, gone; bool soot, fire, air_f; };
// impacts_sim.hpp vortex / vortices, line for line
float3 vortex(float3 c, float cell, float shift, float S)
{
	const float3 u = (c + float3(shift, 1.7 * shift, 0.6 * shift)) / cell, i = floor(u);
	const int3 j = int3(i);
	uint h = (uint(j.x) * 73856093u) ^ (uint(j.y) * 19349663u) ^ (uint(j.z) * 83492791u);
	h ^= h >> 16; h *= 0x7feb352du; h ^= h >> 15; h *= 0x846ca68bu; h ^= h >> 16;
	const float hx = float(h & 255u) / 255.0, hy = float((h >> 8) & 255u) / 255.0, hz = float((h >> 16) & 255u) / 255.0, hs = float(h >> 24) / 255.0;
	const float3 d = u - i - float3(0.43 + 0.14 * hx, 0.43 + 0.14 * hy, 0.43 + 0.14 * hz);
	const float k = 1.0 - dot(d, d) / (0.43 * 0.43);
	if (k <= 0) return c;
	float3 ax = float3(hy - 0.5, hz - 0.5, hx - 0.5);
	ax = ax / sqrt(dot(ax, ax) + 1e-4);
	const float th = S * (hs - 0.5 < 0 ? -1.0 : 1.0) * (0.15 + 1.6 * abs(2.0 * hs - 1.0)) * k * k, cs = cos(th), sn = sin(th);
	return c + (d * cs + cross(ax, d) * sn + ax * (dot(ax, d) * (1.0 - cs)) - d) * cell;
}
float3 vortices(float3 c, float S) { return S <= 0 ? c : vortex(vortex(vortex(c, 17.0, 5.0, 0.7 * S), 11.0, 60.0, S), 7.0, 23.0, 1.2 * S); }
// at a place in it (p: from the axis, a: along it): the share of the smoke there, and its light
float billow_at(Billow B, float3 p, float a, float qk, out float light)
{
	float n = BILLOW_N, dn = 0, var = SOOT_SD * SOOT_SD * B.w * B.w;
	float3 gw = 0;
	[branch] if (B.w > 0)
	{
		const float3 air = (B.no + B.ax * a + p) * (order.w * exp2(-B.m));
		const float x = B.x0 + (B.x1 - B.x0) * clamp(a, -0.5 * B.L, 1.5 * B.L) / B.L, y = dot(p, B.e1) * B.tpm, z = dot(p, B.e2) * B.tpm, pu = B.pix * B.tpm * 2.5;
		float3 c0 = float3(x * B.k0, y + (B.fire ? B.no.z : 0.0), z), c1 = float3(x * 0.5 * B.k0, c0.y, z);
		if (B.air_f) { c0 = air; c1 = air * 0.5; }
		const float3 u0 = c0, u1 = c1;
		[branch] if (B.spin > 0) { c0 = vortices(c0, B.spin); if (B.b > 0.01) c1 = vortices(c1, B.spin); }
		float4 f0 = trail_noise(c0 + float3(37.0 * B.m, 11.0, 37.0), pu), f1 = float4(0.5, 0, 0, 0);
		[branch] if (B.b > 0.01) f1 = trail_noise(c1 + float3(37.0 * (B.m + 1.0), 11.0, 37.0), pu);
		float n0 = 0.5 + ((f0.x - 0.5) * (1.0 - B.b) + (f1.x - 0.5) * B.b) * B.bn;
		n = BILLOW_N + (n0 - BILLOW_N) * B.w; dn = (n0 - 0.5) * B.w;
		float3 g3 = lerp(f0.yzw, f1.yzw, B.b), fi = 0;
		const float fine_k = B.soot ? surf3.x : surf3.w;
		[branch] if (fine_k > 0)   // its finer detail
		{
			const float3 dr = float3(g3.y * 11.0, -g3.x * 11.0 + g3.z * 7.0, -g3.y * 11.0);
			[unroll] for (int o = 0; o < 2; o++)
			{
				const float F = o == 0 ? 2.9 : 8.3, wt = fine_k * (o == 0 ? (B.soot ? -0.24 : 0.24) : 0.16), tpx = B.pix * B.tpm * F;
				const float fade = tpx > 0 ? saturate(16.0 / tpx / 3.0 - 0.5) : 1.0;
				[branch] if (fade > 0)
				{
					const float lod = tpx > 0 ? max(0.0, log2(tpx) + 1.0) : 0.0;
					const float3 off = float3(5.0, 23.0, 41.0) * float(o + 1);
					float4 a4 = noise_at((u0 + (c0 - u0) * 0.25 + float3(19.0 * B.m, 0, 0) + dr * 0.5) * F + off, lod);
					[branch] if (B.b > 0.01) a4 = lerp(a4, noise_at((u1 + (c1 - u1) * 0.25 + float3(19.0 * (B.m + 1.0), 0, 0) + dr * 0.5) * F + off, lod), B.b);
					const float df = (a4.x - SOOT_TEX) * B.bn * 2.0 * wt * fade * B.w;
					n += df; dn += df; var += 4.0 * SOOT_TEX_SD * SOOT_TEX_SD * wt * wt * fade * fade * B.w * B.w;
					fi += a4.yzw * (2.2 * wt * fade);
				}
			}
		}
		g3 = g3 * B.bn + fi;
		if (B.air_f) gw = g3 * B.w; else gw = (B.ax * g3.x + B.e1 * g3.y + B.e2 * g3.z) * B.w;
	}
	float3 N = p / max(length(p), 0.6 * B.s) - gw * (B.soot ? 2.0 : 1.2);
	N /= max(length(N), 1.0);
	light = clamp((1.0 + B.thick * surf.z * (0.6 + 0.4 * B.lit) * (dot(N, B.Lg) - 0.45 * B.lit)) * (1.0 + B.thick * surf.w * (n - 0.5 - 0.2 * B.lit) * 1.5), 0.3, 1.5);
	[branch] if (B.soot)
	{
		light = clamp((1.0 + B.thick * surf2.z * (dot(N, B.Lg) - 0.45 * B.lit)) * (1.0 + (0.3 + 0.7 * B.thick) * surf2.w * (n - 0.6) * 2.0), 0.3, 1.8);
		const float gs = max(1.0 - surf2.x * (1.0 - saturate(n)), 0.1);
		return max(exp(clamp(2.0 * B.ks * dn - 2.0 * B.ks * B.ks * var - min(qk * (1.0 / (gs * gs) - 1.0), 60.0), -60.0, 3.0)) - B.gone, 0.0);
	}
	float g = 1.0 - surf.x * (1.0 - n);
	return exp(-min(qk * (1.0 / (g * g) - 1.0), 60.0)) * (1.0 - surf.y * (1.0 - n));
}
float tube_billow(float3 rel, float q, float4 tn, out float relief, float t, float3 ab, float s, float rho, float3 d, float lit, float lvl, bool soot, bool fire, bool in_air, float zmax)
{
	Billow B;
	float L = max(length(ab), 1e-6);
	s = max(s, 1e-3);
	float3 ax = ab / L;
	float al = dot(rel, ax), da = dot(d, ax), tau0 = 1.7724538509 * rho * s;
	float3 perp = rel - ax * al, dp = d - ax * da;
	B.spin = fire ? surf4.z : soot ? surf4.x * saturate(lvl) : in_air ? lvl : tn.z;
	B.gone = soot && !fire ? surf4.y * smoothstep(0.45, 1.0, lvl) : 0.0;
	B.soot = soot; B.fire = fire; B.air_f = (soot && !fire) || in_air; B.no = tn.xyz; B.ks = fire ? surf3.z : soot ? lerp(surf2.y, surf3.y, saturate(lvl)) : 0.0;
	const float lev = B.air_f ? log2(s / BILLOW_S) : lvl;
	B.ax = ax; B.L = L; B.s = s; B.lit = lit; B.x0 = tn.x; B.x1 = tn.y;
	const float3 side = abs(ax.y) < 0.9 ? float3(0, 1, 0) : float3(1, 0, 0);
	B.e1 = normalize(cross(ax, side)); B.e2 = cross(ax, B.e1);
	float tpm = order.w / s, pix = noise3.y * max(t, 0.0);
	B.tpm = tpm; B.pix = pix;
	B.w = pix > 0 ? saturate(16.0 / tpm / pix / 2.0 - 0.5) : 1.0;
	B.m = floor(lev);
	float bl = lev - B.m;
	B.b = bl * bl * (3.0 - 2.0 * bl); B.bn = 1.0 / sqrt((1.0 - B.b) * (1.0 - B.b) + B.b * B.b);
	B.k0 = 0.65 * exp2(-B.m);   // (lumps half again as long as they are wide)
	B.Lg = normalize(float3(0, 1.0 - lit, 0) + sunDir.xyz * lit + float3(0, 1e-3, 0));
	B.thick = 1.0 - exp(-(soot ? 1.2 : 0.35) * tau0);
	const float near_k = pix > 0 ? saturate((s / pix - 8.0) / 12.0) : 1.0;
	float v1 = 0, r1 = 1, v2 = 0, r2 = 1;
	[branch] if (near_k < 1)
	{
		float dl = max(length(dp), 0.2), h = sqrt(max(clamp(log(1.0 + tau0), 0.2, 2.5) - q, 0.0)) * s;
		v1 = billow_at(B, perp - dp * (h / dl), al - da * h / dl, q, r1);
	}
	[branch] if (near_k > 0)
	{
		float sn2 = max(dot(dp, dp), 1e-4), tc = t - dot(perp, dp) / sn2;
		float3 pc = perp + dp * (tc - t);
		float hf = sqrt(max(4.84 * s * s - dot(pc, pc), 0.0) / sn2);
		float A = max(tc - hf, 0.0), E = min(tc + hf, zmax);
		if (abs(da) > 1e-3)
		{
			float e = 2.0 * s, u0 = t + (-e - al) / da, u1 = t + (L + e - al) / da, A0 = A, E0 = max(A, E);
			A = clamp(min(u0, u1), A0, E0); E = clamp(max(u0, u1), A0, E0);
		}
		if (E < A) E = A;
		{
			float h = max(E - A, 0.02 * s) / BILLOW_STEPS, sv = 0, sw = 0, sl = 0, st = 0, Tr = 1;
			[loop] for (int k = 0; k < BILLOW_STEPS; k++)
			{
				float tk = A + h * (k + 0.5);
				float3 p = perp + dp * (tk - t);
				float qk = dot(p, p) / (s * s), wk = max(exp(-qk), 1e-9), l;
				float vk = billow_at(B, p, al + da * (tk - t), qk, l), o = 1.0 - exp(-rho * wk * vk * h);
				sv += wk * vk; sw += wk; sl += Tr * (o + 1e-6) * l; st += Tr * (o + 1e-6); Tr *= 1.0 - o;
			}
			v2 = sv / sw; r2 = sl / st;
		}
	}
	relief = lerp(r1, r2, near_k);
	return lerp(v1, v2, near_k);
}
float tube_erosion(float3 rel, float q, float4 tn, out float relief, float t, float3 ab, float s, float rho, float3 d, float zmax)
{
	[branch] if (tn.w >= 1000.0)
	{
		const bool in_air = tn.w >= 600000.0, fire = !in_air && tn.w >= 400000.0, soot = !in_air && tn.w >= 200000.0;   // (+ 200000: a burning wreck's; + 400000: its flames; + 600000: a missile's, in the air)
		tn.w -= in_air ? 600000.0 : fire ? 400000.0 : soot ? 200000.0 : 0.0;
		const float k = floor(tn.w / 1000.0);
		return tube_billow(rel, q, tn, relief, t, ab, s, rho, d, (k - 1.0) * 0.01, (tn.w - 1000.0 * k - 200.0) / 20.0, soot, fire, in_air, zmax);   // (its packing: impacts_bin.hpp)
	}
	relief = 1.0;
	// in the smoke's own coordinates: impacts_sim.hpp tube_erosion, line for line
	float L = max(length(ab), 1e-6);
	float3 ax = ab / L;
	float u = dot(rel, ax) / L;
	float3 perp = rel - ax * (u * L);
	float3 f1 = normalize(abs(ax.y) < 0.9 ? cross(ax, float3(0, 1, 0)) : cross(ax, float3(1, 0, 0))), f2 = cross(ax, f1);
	float cr = cos(tn.z), sn = sin(tn.z);   // rolling round the axis by tn.z, churning with it
	float3 e1 = f1 * cr + f2 * sn, e2 = f2 * cr - f1 * sn;
	float tpm = tn.w / max(s, 1e-3);
	float pix = noise3.y * max(t, 0.0);
	float w = pix > 0 ? saturate(16.0 / tpm / pix / 3.0 - 0.5) : 1.0;
	float v = 1.0;
	[branch] if (w > 0)
	{
		float4 s4 = trail_noise(float3(tn.x + (tn.y - tn.x) * u, dot(perp, e1) * tpm + 11.0, dot(perp, e2) * tpm + 37.0 + 0.8 * tn.z), pix > 0 ? pix * tpm * exp2(sunDir.w) : 0.0);   // (never repeats)
		float3 gw = ax * s4.y + e1 * s4.z + e2 * s4.w;
		float n = s4.x, e = saturate(q / 3.0);
		float rl = 1.0 - noise2.w * 2.4 * dot(sunDir.xyz, gw);
		rl *= 1.0 + noise4.z * (min(1.0, n * 1.6) - 0.75) * 1.33;
		relief = 1.0 + (clamp(rl, 0.3, 1.5) - 1.0) * w;
		v = 1.0 + (saturate(1.0 + noise.x * (2.0 * n - 1.0) - noise.y * e * (1.0 - n) * 2.0) - 1.0) * w;
	}
	return v;
}

// smoke layering: impacts_sim.hpp KBuf, line for line (the smoke's mean colour, and its colour's trend with depth read
// off towards the front; lsharp = 0: the plain average)
struct KB { float t0, mt, mtt, mww, ftau; float3 fc, ct, cmin, cmax; bool any; };
void kb_add(inout KB kb, float tau_i, float t_i, float w_i, float3 c_i)
{
	if (!kb.any) { kb.any = true; kb.t0 = t_i; kb.cmin = c_i; kb.cmax = c_i; }
	else { kb.cmin = min(kb.cmin, c_i); kb.cmax = max(kb.cmax, c_i); }
	float dt = t_i - kb.t0;
	kb.ftau += tau_i; kb.fc += c_i * tau_i;
	kb.mt += tau_i * dt; kb.mtt += tau_i * dt * dt; kb.mww += tau_i * w_i * w_i;
	kb.ct += c_i * (tau_i * dt);
}
// impacts_sim.hpp relief_lift: a sunlit bulge's lift rolls off towards lift.x (or the smoke's own colour if brighter)
float3 relief_lift(float3 c, float rl)
{
	if (rl <= 1.0 || lift.x <= 0) return c * rl;
	float cm = max(c.r, max(c.g, c.b)), lim = max(lift.x, cm);
	if (cm <= 1e-6 || lim - cm < 1e-4) return c;
	float w = lim - cm;
	return c * ((cm + w * safe_tanh((cm * rl - cm) / w)) / cm);
}
float3 kb_colour(KB kb, float lsharp)
{
	if (kb.ftau <= 1e-12) return 0;
	float3 avg = kb.fc / kb.ftau;
	if (lsharp <= 0) return avg;
	float mean = kb.mt / kb.ftau;
	float var = max(kb.mtt / kb.ftau - mean * mean, 0.0) + kb.mww / kb.ftau;
	float3 cov = kb.ct / kb.ftau - avg * mean;
	float k = lsharp * (1.0 - exp(-0.5 * kb.ftau)) / (sqrt(var) + 1e-3);
	return clamp(avg - cov * k, max(kb.cmin, 0.0), max(kb.cmax, 0.0));   // (impacts_sim.hpp KBuf: never outside the colours there)
}

// smoke in depth order: impacts_sim.hpp DepthBins, line for line (each contribution into the two nearest of DEPTH_BINS
// bins on the frame's log-distance scale; the bins put together front to back)
#define DEPTH_BINS 12
void db_add(inout float4 db[DEPTH_BINS], float tau_i, float t_i, float3 c_i)
{
	// (each bin's share max(0, 1 - |u - b|): the same two bins and shares as impacts_sim.hpp's, written as a weighted add
	// to every bin - fixed indices keep the bins in registers; picking two bins by a computed index made the GPU keep
	// them in slower indexable memory, ~35% more GPU time measured in DCS 2026-12-18)
	const float u = clamp((log(max(t_i, 0.1)) - order.x) * order.y, 0.0, float(DEPTH_BINS - 1));
	const float4 v = float4(c_i, 1.0) * tau_i;
	[unroll] for (int b = 0; b < DEPTH_BINS; b++) db[b] += v * saturate(1.0 - abs(u - float(b)));
}
float3 db_premult(float4 db[DEPTH_BINS])
{
	float T = 1.0;
	float3 o = 0;
	[unroll] for (int b = 0; b < DEPTH_BINS; b++) {
		if (db[b].w > 1e-9) { o += db[b].rgb * (T * (1.0 - exp(-db[b].w)) / db[b].w); T *= exp(-db[b].w); }
	}
	return o;
}

// our smoke hides our fire behind it (the project lead 2026-12-17: "our fire effect is not occluded by our smoke"):
// the shapes come unsorted, so where the smoke and the glow sit along the ray is kept as two depth distributions
// (the smoke's: mean and spread, its shapes' own depth included; the glow's: its mean), and the glow is dimmed by the
// smoke in front of it: exp(-tau x P(smoke before glow)), P a logistic stand-in for the normal CDF.
// A line-for-line copy of impacts_sim.hpp Occl.
struct OC { float t0, s0, s1, s2, sw, e0, e1; bool any; };
void oc_add(inout OC oc, float tau_i, float em_i, float t_i, float w_i)
{
	if (tau_i <= 0 && em_i <= 0) return;
	if (!oc.any) { oc.any = true; oc.t0 = t_i; }
	float dt = t_i - oc.t0;
	oc.s0 += tau_i; oc.s1 += tau_i * dt; oc.s2 += tau_i * dt * dt; oc.sw += tau_i * w_i * w_i;
	oc.e0 += em_i; oc.e1 += em_i * dt;
}
float oc_through(OC oc)
{
	if (oc.s0 <= 1e-6 || oc.e0 <= 1e-9) return 1.0;
	float m = oc.s1 / oc.s0, te = oc.e1 / oc.e0;
	float sd = sqrt(max(oc.s2 / oc.s0 - m * m, 0.0) + oc.sw / oc.s0) + 0.5;
	float before = 1.0 / (1.0 + exp(-1.702 * (te - m) / sd));
	return exp(-oc.s0 * before * lift.w);   // (lift.w: glow_through - how strongly our smoke dims the glow behind it)
}

// the game's own light round the pixel (city lights, fires): its picture from before our smoke, blurred (a mip of it)
Texture2D<float4> SceneLight : register(t12);
// SV_Target1 (the depth pass's input, bound only when writing depth): x = DCS-style reversed depth of where our smoke
// sits (its contributions' distance, weighted by their smoke), y = our smoke's opacity
struct PSOut { float4 c : SV_Target0; float2 d : SV_Target1; };

PSOut ps_main(VSOut i)
{
	uint2 pix = uint2(i.pos.xy);
	uint2 tile = pix / tiles.z;
	if (tile.x >= tiles.x || tile.y >= tiles.y) discard;
	uint2 range = TileRange[tile.y * tiles.x + tile.x];
	if (range.y == 0) discard;

	float3 dir = camF.xyz + i.ndc.x * camF.w * camR.xyz + i.ndc.y * camR.w * camU.xyz;  // forward component 1
	float dl = length(dir);
	float3 d = dir / dl;
	float zmax = 1e7;
	if (depthInfo.x > 0.5)
	{
		int2 dp = int2(i.pos.xy * screen.zw * depthInfo.zw);
		float raw = LOAD_DEPTH(dp);
		if (raw > 1e-7) zmax = camU.w / raw * dl;  // reversed infinite depth: view depth = near / raw; along the unit ray x dl
	}

	// the cockpit is sealed (the project lead 2026-12-20: "the missile trails are visible in the cockpit"): flying through
	// smoke - a missile's just fired from the wing - it also filled the half metre between the eye and the panel, the canopy
	// frame and the mirrors. Nothing of ours in front of anything nearer than this: only a cockpit is that close to a camera.
	const float COCKPIT_FROM = 2.5, COCKPIT_TO = 3.5;   // m: none nearer, all of it farther
	const float outside = smoothstep(COCKPIT_FROM, COCKPIT_TO, zmax);
	if (outside <= 0.0) discard;
	float tau = 0, wsum = 0, zt = 0, zw = 0;
	float dbg_rl = 0, dbg_blob = 0, dbg_dark_b = 0, dbg_dark_t = 0;   // (and the near-black contributions: puffs, tubes)   // (debug_tint: the relief and the puffs' share, weighted by smoke)
	float3 em = 0;
	OC oc = (OC)0;   // where along the ray the smoke and the glow sit (impacts_sim.hpp Occl)
	const float lsharp = noise3.w;
	KB kb = (KB)0;
	const bool ordered = order.z > 0.5;
	float4 db[DEPTH_BINS];
	[unroll] for (int bi = 0; bi < DEPTH_BINS; bi++) db[bi] = 0;
	[loop]
	const float3 shift = cam_shift();   // (0 but in the targeting pod: DcsContext)
	for (uint k = 0; k < range.y; k++)
	{
		uint e = TileList[range.x + k];
		float tp;
		if (e & 0x80000000u)
		{
			Blob B = Blobs[e & 0x7fffffffu];
			B.c -= shift;
			float q, aa;
			float I = blob_integral(d, B.c, B.m0, B.m1, zmax, tp, q, aa);
			[branch] if (I > 0)   // nothing from this one (out of reach, or all of it behind the scene): no noise, no layering
			{
				float rl = 1.0;
				// (blob_erosion's own first lines, here as real branches: smooth shapes never pay for the noise
				// lookups, and an eroded billow ends at q = 6, impacts_sim.hpp EROSION_Q_CUT)
				// (and impacts_sim.hpp noise_shows: not where the billow adds under a 1000th)
				[branch] if (noise.w >= 0.5 && B.seed >= 0 && (I * B.rho >= 1e-3 || I * max(B.em.x, max(B.em.y, B.em.z)) >= 1e-3))
				{
					[branch] if (q <= 6.0) I *= blob_erosion(d * tp - B.c, q, B.m0, B.m1, B.seed, B.churn, rl, tp, d, aa);   // camera at the origin
					else I = 0.0;
				}
				tau += I * B.rho; if (ordered) db_add(db, I * B.rho, tp, relief_lift(B.col, rl)); else kb_add(kb, I * B.rho, tp, rsqrt(2.0 * max(aa, 1e-12)), relief_lift(B.col, rl)); em += B.em * I; wsum += I;
				dbg_rl += I * B.rho * rl; dbg_blob += I * B.rho;
				{ float3 cc = relief_lift(B.col, rl); if (max(cc.r, max(cc.g, cc.b)) < 0.05) dbg_dark_b += I * B.rho; }
				oc_add(oc, I * B.rho, I * max(B.em.x, max(B.em.y, B.em.z)), tp, rsqrt(2.0 * max(aa, 1e-12)));
				zt += I * B.rho * tp; zw += I * B.rho;
			}
		}
		else
		{
			Tube T = Tubes[e];
			T.a -= shift; T.b -= shift;
			float tq;
			float I = tube_integral(d, T.a, T.b, T.s, zmax, T.ja, T.jb, tp, tq);
			[branch] if (I > 0)
			{
				float rl = 1.0;
				[branch] if (noise.w >= 0.5 && T.nz.w > 0 && (I * T.rho >= 1e-3 || I * max(T.em.x, max(T.em.y, T.em.z)) >= 1e-3))
					I *= tube_erosion(d * tp - T.a, tq, T.nz, rl, tp, T.b - T.a, T.s, T.rho, d, zmax);
				tau += I * T.rho; if (ordered) db_add(db, I * T.rho, tp, relief_lift(T.col, rl)); else kb_add(kb, I * T.rho, tp, T.s, relief_lift(T.col, rl)); em += T.em * I; wsum += I;
				dbg_rl += I * T.rho * rl;
				{ float3 cc = relief_lift(T.col, rl); if (max(cc.r, max(cc.g, cc.b)) < 0.05) dbg_dark_t += I * T.rho; }
				oc_add(oc, I * T.rho, I * max(T.em.x, max(T.em.y, T.em.z)), tp, T.s);
				zt += I * T.rho * tp; zw += I * T.rho;
			}
		}
	}
	tau *= outside; em *= outside;
	if (ordered) { [unroll] for (int bo = 0; bo < DEPTH_BINS; bo++) db[bo] *= outside; }
	float a = 1.0 - exp(-tau);
	float3 smoke = tau > 1e-9 ? (ordered ? db_premult(db) : kb_colour(kb, lsharp) * a) : 0;
	em *= oc_through(oc);   // the fire behind our smoke is hidden by it
	float3 glow = 1.0 - exp(-em);
	float gm = max(glow.r, max(glow.g, glow.b));
	float trans = exp(-tau);
	float3 col;
	if (expo.z > 0.5)
	{
		// smoke is lit by the scene's own light: it keeps its designed look at DCS's CURRENT exposure; glows are
		// self-lit: a fixed brightness (reference exposure), so they read brighter and bloom more when DCS exposes up
		float3 smoke_unpremult = soft_clip(a > 1e-6 ? smoke / a : 0);   // relief can lift lit bulges past white
		// expo.w: extra HDR gain on self-lit glows, so flashes and fire reach DCS's own bloom
		col = to_hdr(smoke_unpremult, expo.x) * a * (1.0 - gm) + glow_to_hdr(em, expo.y) * max(expo.w, 1e-3);
		// lit by the game's light round it too (as its own smoke is): the blurred picture, scattered by our smoke
		[branch] if (lift.y > 0) col += max(SceneLight.SampleLevel(NoiseSmp, saturate(i.pos.xy * screen.zw), lift.z).rgb, 0.0) * (lift.y * 0.8 * a * (1.0 - gm));
	}
	else
	{
		col = (smoke * (1.0 - gm) + glow) * depthInfo.y;
	}
	// debug_tint (config, live): what made each pixel's smoke colour, as a colour (test only)
	//  1: how far the layering moved it from the plain average (black none .. red 0.5 or more)
	//  2: the bulges' relief (blue: darkened to 0.3, grey: none, red: lifted to 1.5)
	//  3: puffs (green) vs tubes (blue)
	//  4: the depth spread the layering divides by (red: under 0.5 m .. black: 10 m or more)
	uint dmode = (tiles.w >> 1) & 15u;
	if (dmode != 0 && tau > 1e-6)
	{
		float3 dc = 0;
		float ft = max(kb.ftau, 1e-12);
		if (dmode == 1) { float3 avg = kb.fc / ft; float sh = max(abs(kb_colour(kb, lsharp) - avg).r, max(abs(kb_colour(kb, lsharp) - avg).g, abs(kb_colour(kb, lsharp) - avg).b)); dc = float3(saturate(sh / 0.5), 0, 0); }
		else if (dmode == 2) { float r = dbg_rl / max(tau, 1e-12); dc = r < 1.0 ? lerp(float3(0, 0, 1), float3(0.5, 0.5, 0.5), saturate((r - 0.3) / 0.7)) : lerp(float3(0.5, 0.5, 0.5), float3(1, 0, 0), saturate((r - 1.0) / 0.5)); }
		else if (dmode == 3) { float b = dbg_blob / max(tau, 1e-12); dc = float3(0, b, 1.0 - b); }
		else if (dmode == 5) { dc = gm >= 0 ? float3(saturate(gm), 0, 0) : float3(0, 0, 1); }   // the glow blanking the smoke (red), or negative (blue)
		else if (dmode == 0) { }
		else if (dmode == 6 + 2) { dc = float3(saturate(dbg_dark_b / max(tau, 1e-12) * 4.0), 0.3 * saturate(1.0 - (dbg_dark_b + dbg_dark_t) / max(tau, 1e-12) * 4.0), saturate(dbg_dark_t / max(tau, 1e-12) * 4.0)); }   // 8: near-black contributions - red puffs, blue tubes, green none
		else if (dmode == 9) { dc = lift.y > 0 ? saturate(SceneLight.SampleLevel(NoiseSmp, saturate(i.pos.xy * screen.zw), lift.z).rgb * 4.0) : float3(1, 0, 1); }   // 9: the scene light it gets (magenta: off)
		else if (dmode == 7) { float3 av = kb.fc / ft; bool out_ = any(av < kb.cmin - 0.02) || any(av > kb.cmax + 0.02); dc = out_ ? float3(1, 0, 0) : float3(0, 0.4, 0); }   // the average outside the colours there: a negative weight
		else if (dmode == 6) { dc = saturate(kb.fc / ft); }                                         // the plain average colour, raw
		else if (dmode == 4) { float mean = kb.mt / ft; float var = max(kb.mtt / ft - mean * mean, 0.0) + kb.mww / ft; dc = float3(1.0 - saturate((sqrt(var) - 0.5) / 9.5), 0, 0); }
		col = (expo.z > 0.5 ? to_hdr(dc, expo.x) : dc) * a;
	}
	// last line of defence: a non-finite value in DCS's HDR scene spreads through its bloom / exposure to a black screen
	// (on the bits: the compiler may fold isfinite away, as it did - NaN / inf have every exponent bit set)
	if (any((asuint(col) & 0x7f800000u) == 0x7f800000u) || (asuint(trans) & 0x7f800000u) == 0x7f800000u) discard;
	col = min(col, 1000.0);                                       // and nothing near half-float overflow (65504)
	if ((tiles.w & 1u) != 0) { col += float3(0.15, 0, 0); }        // debug: tint every tile with work
	else if (trans > 0.999 && gm < 1e-3) discard;
	PSOut o;
	o.c = float4(col, trans);   // blend: destination = source + destination * alpha (premultiplied, alpha = transmittance)
	float tz = zw > 1e-9 ? zt / zw : 0;   // along the unit ray
	o.d = float2(tz > 1e-3 ? camU.w * dl / tz : 0, 1.0 - trans);   // reversed infinite: raw = near / view depth
	return o;
}

// depth pass (lead 2026-11-27: our explosions drew over damaged aircraft's smoke and fire): where our smoke is at least
// noise3.z opaque, write its depth into DCS's scene depth (depth test: only where we are nearer). Everything DCS draws
// afterwards - smoke, fire, contrails - is then hidden behind our cloud or drawn over it by its own depth, whatever
// order DCS draws in.
#ifdef DEPTH_MS
Texture2DMS<float2> Aux : register(t6);
#define LOAD_AUX(p) Aux.Load(p, 0)
#else
Texture2D<float2> Aux : register(t6);
#define LOAD_AUX(p) Aux.Load(int3(p, 0))
#endif
float ps_depth(VSOut i) : SV_Depth
{
	float2 v = LOAD_AUX(int2(i.pos.xy));
	if (v.y < noise3.z || v.x <= 0) discard;
	return v.x;
}

// cloud occlusion probe (lead 2026-11-28): one small patch of our burst's depth in DCS's scene depth, so DCS's clouds
// can tell how much cloud is in front of the burst.
cbuffer Probe : register(b1) { float4 probe; };   // x: raw depth (reversed infinite: near / view depth)
float ps_probe(VSOut i) : SV_Depth { return probe.x; }

// probe heal (lead 2026-11-28: "a grey square in the middle of every cloud left over after an explosion"): the probe
// patch is left without the cloud behind it. Refill it from the pixels around it: pass 1 (ps_heal_gather) works out
// the fill into a small target, pass 2 (ps_heal_put) writes it back.
cbuffer Heal : register(b2) { float4 heal; };   // x, y: the window's top-left (screen px), z: its column in the small target, w: window size S
#ifdef DEPTH_MS
Texture2DMS<float4> HealScene : register(t10);
float3 scene_px(int2 p) { return (HealScene.Load(p, 0).rgb + HealScene.Load(p, 1).rgb + HealScene.Load(p, 2).rgb + HealScene.Load(p, 3).rgb) * 0.25; }
#else
Texture2D<float4> HealScene : register(t10);
float3 scene_px(int2 p) { return HealScene.Load(int3(p, 0)).rgb; }
#endif
float4 ps_heal_gather(VSOut i) : SV_Target0
{
	int S = int(heal.w);
	int2 l = int2(i.pos.xy) - int2(int(heal.z), 0);      // position in the window
	int2 o = int2(heal.xy);
	float u = l.x / float(S - 1), v = l.y / float(S - 1);
	float3 L = scene_px(o + int2(0, l.y)), R = scene_px(o + int2(S - 1, l.y));
	float3 T = scene_px(o + int2(l.x, 0)), B = scene_px(o + int2(l.x, S - 1));
	float3 c = 0.5 * (lerp(L, R, u) + lerp(T, B, v));
	if (any(!isfinite(c))) c = 0;
	return float4(c, 1);
}
Texture2D<float4> HealFill : register(t11);
float4 ps_heal_put(VSOut i) : SV_Target0
{
	int2 l = int2(i.pos.xy) - int2(heal.xy);
	return HealFill.Load(int3(int(heal.z) + l.x, l.y, 0));
}

// half resolution (the project lead 2026-12-18: flying through our smoke slowed the game; with the camera inside it about
// 150-200 shapes were evaluated at every pixel): when our smoke covers most of the screen, ps_main runs at half the
// scene's size into two small targets (Lo: colour premultiplied + transmittance, cleared to "no smoke"; LoAux: our
// smoke's depth and opacity), and this pass puts them into the scene at full size. Each pixel takes the four nearest
// half-size samples, weighted by distance (bilinear) and by how alike the scene depth they were made with is to its own:
// smoke never bleeds across an edge between near and far (the cockpit frame, an aircraft). When none is alike (a thin
// object narrower than a half-size pixel) it takes the one whose depth is closest. The depth-write pass then reads the
// full-size aux this writes, as at full size.
cbuffer Up : register(b3) { float4 up; };   // x, y: the half-size targets' size; z, w: the full size drawn into
Texture2D<float4> Lo    : register(t7);
Texture2D<float2> LoAux : register(t8);
float up_view_z(float raw) { return raw > 1e-7 ? camU.w / raw : 1e7; }   // (reversed infinite; nothing there: far)
PSOut ps_up(VSOut i)
{
	const float2 hp = i.pos.xy / up.zw * up.xy - 0.5;   // this pixel in half-size pixel units
	const int2 n0 = int2(floor(hp));
	const float2 f = hp - float2(n0);
	float z0 = 1e7;
	if (depthInfo.x > 0.5) z0 = up_view_z(LOAD_DEPTH(int2(i.pos.xy / up.zw * depthInfo.zw)));
	float4 acc = 0;
	float wsum = 0, best_w = -1, best_rel = 1e30;
	int2 best = clamp(n0, int2(0, 0), int2(up.xy) - 1), nearest = best;
	[unroll] for (int k = 0; k < 4; k++) {
		const int2 o = int2(k & 1, k >> 1);
		const int2 n = clamp(n0 + o, int2(0, 0), int2(up.xy) - 1);
		const float wb = (o.x ? f.x : 1.0 - f.x) * (o.y ? f.y : 1.0 - f.y);
		float rel = 0;
		if (depthInfo.x > 0.5) {   // the scene depth this half-size pixel was made with (ps_main's own lookup)
			const float zn = up_view_z(LOAD_DEPTH(int2((float2(n) + 0.5) / up.xy * depthInfo.zw)));
			rel = abs(zn - z0) / max(min(zn, z0), 1e-3);
		}
		const float w = wb * exp(-rel * 40.0);   // (2.5% apart in depth: weight e^-1)
		acc += Lo.Load(int3(n, 0)) * w; wsum += w;
		if (w > best_w) { best_w = w; best = n; }
		if (rel < best_rel) { best_rel = rel; nearest = n; }
	}
	float4 c;
	int2 pick;
	if (wsum > 1e-4) { c = acc / wsum; pick = best; }
	else { c = Lo.Load(int3(nearest, 0)); pick = nearest; }   // an edge none of them shares: the closest in depth
	if (any((asuint(c) & 0x7f800000u) == 0x7f800000u)) discard;
	if (c.a > 0.999 && max(c.r, max(c.g, c.b)) < 1e-5 && (tiles.w & 1u) == 0) discard;   // no smoke here
	PSOut o;
	o.c = c;
	o.d = LoAux.Load(int3(pick, 0));
	return o;
}

// night cloud glow (the project lead 2026-12-18: an explosion in a cloud should light the water vapour round it, "kind of
// like lightning in a cloud"; the first try, a smooth patch on the cloud, "looks like a diffuse orb"): the light the
// cloud takes from a burst's direct view (trail_occlusion.hpp cloud_glow_spot) added back over the cloud round it. Two
// things make it the cloud lighting up, not a ball of light:
// - its spread is the cloud cell's (hundreds of metres), falling off as 1 / (1 + d^2 / S^2)^1.5 - a long tail, no edge;
// - it is the cloud's own shape that lights: each pixel takes it in proportion to how bright the game's cloud already
//   is there against its surroundings (the scene, before us, at a fine mip over a coarse one), so billow tops and
//   edges catch it and folds stay darker - as the moon or the sky lights the same cloud.
// Below the cloud (the project lead 2026-12-18: "below cloud, we should cast our fireball onto the dcs clouds"), a burst
// lights the cloud's base above it as a lamp lights a ceiling: where the pixel's ray meets the base (the mission's
// cloud base, a level plane), albedo / pi x its light x cos_i / r^2 (trail_occlusion.hpp cast_on_base), with the
// cloud's own shape on it as above.
// Only where DCS's clouds are on the screen (its cloud march: alpha = how much cloud is in front of the scene at each
// pixel, a quarter of the scene's size, its slices averaged): the clear night sky round a cloud stays dark. Drawn into
// the HDR scene before our smoke, so our nearer smoke covers it.
cbuffer Glow : register(b4)
{
	float4 glowInfo;   // x: patches, y: the march's slices, z: power on the cloud's opacity
	float4 glowScr;    // the scene's width, height, 1/width, 1/height
	float4 glowExpo;   // x: exposure for self-lit glows, y: glow HDR gain, z: 1 = exposure-matched HDR, w: colour gain otherwise
	float4 glowStr;    // the cloud's shape: x fine mip, y coarse mip, z most it lifts a pixel (x the patch), w power (0 = off)
	float4 glowCamF;   // xyz: camera forward (world, the upscaler's shift in), w: tan(horizontal half-FOV)
	float4 glowCamR;   // xyz: right, w: tan(vertical half-FOV)
	float4 glowCamU;   // xyz: up, w: the cloud base's height over the camera (m; <= 0: no cast - not under it)
	float4 spotP[8];   // w 0, in the cloud: x, y centre (scene px), z 1 / spread^2 (px); w 1, under the base: xyz the burst from the camera (m)
	float4 spotC[8];   // rgb: in the cloud, glow at the centre (integrated along the ray, as ps_main's em); under the base, albedo / pi x its light
};
Texture2DArray<float4> CloudMarch : register(t13);
SamplerState ClampSmp : register(s1);
float glow_lum(float3 c) { return dot(max(c, 0.0), float3(0.2126, 0.7152, 0.0722)); }
float4 ps_cloud_glow(VSOut i) : SV_Target0
{
	const float2 p = i.pos.xy;
	float3 I = 0;
	const int n = min(int(glowInfo.x), 8);
	// the pixel's ray, and where it meets the cloud base (camera under it, looking up)
	const float2 ndc = float2(p.x * glowScr.z * 2.0 - 1.0, 1.0 - p.y * glowScr.w * 2.0);
	const float3 ray = glowCamF.xyz + glowCamR.xyz * (ndc.x * glowCamF.w) + glowCamU.xyz * (ndc.y * glowCamR.w);
	const float hb = glowCamU.w;
	const bool on_base = hb > 0 && ray.y > 1e-4;
	const float3 X = on_base ? ray * (hb / max(ray.y, 1e-4)) : 0;
	[loop] for (int k = 0; k < n; k++)
	{
		[branch] if (spotP[k].w < 0.5)
		{
			const float2 d = p - spotP[k].xy;
			const float q = dot(d, d) * spotP[k].z;
			if (q < 400.0) I += spotC[k].rgb * pow(1.0 + q, -1.5);
		}
		else if (on_base)
		{
			const float3 v = X - spotP[k].xyz;
			const float r2 = dot(v, v), h = hb - spotP[k].y;
			if (h > 0 && r2 > 1e-6) I += spotC[k].rgb * ((h * rsqrt(r2)) / max(r2, 1.0));
		}
	}
	if (max(I.r, max(I.g, I.b)) < 1e-4) discard;
	const float2 uv = saturate(p * glowScr.zw);
	const int sl = clamp(int(glowInfo.y), 1, 4);
	float op = 0;
	[loop] for (int s = 0; s < sl; s++) op += CloudMarch.SampleLevel(ClampSmp, float3(uv, s), 0).a;
	op = saturate(op / sl);   // (saturate turns a NaN into 0)
	I *= pow(max(op, 1e-6), max(glowInfo.z, 0.05)) * step(1e-3, op);
	[branch] if (glowStr.w > 0)
	{
		const float lf = glow_lum(SceneLight.SampleLevel(ClampSmp, uv, glowStr.x).rgb);
		const float lc = glow_lum(SceneLight.SampleLevel(ClampSmp, uv, glowStr.y).rgb);
		const float e = 1e-7 + lc * 1e-3;
		const float r = (lf + e) / (lc + e);
		I *= isfinite(r) ? min(pow(r, glowStr.w), glowStr.z) : 1.0;
	}
	const float3 col = glowExpo.z > 0.5 ? glow_to_hdr(I, glowExpo.x) * max(glowExpo.y, 1e-3) : (1.0 - exp(-I)) * glowExpo.w;
	if (any((asuint(col) & 0x7f800000u) == 0x7f800000u)) discard;   // never a NaN / inf into the picture (black pixels)
	return float4(min(col, 1000.0), 1.0);   // blend: destination = source + destination x 1 (added light)
}
