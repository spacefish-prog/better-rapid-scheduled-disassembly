// missile_fx: volumetric smoke from damaged aircraft (the project lead 2026-12-17: "better volumetric smoke to damaged
// aircraft"). Pure math, no Windows/D3D: tested natively (addon/tests/test_wake.cpp).
//
// The hook reports each aircraft's damage (0..1, from the mission: 1 - life / life0 once it has been hit; a burning
// wreck = 1) in its MFXA1 packets (wake.hpp parse_air_packet). From min_damage up, the aircraft trails smoke: a
// sample every emit_s seconds (or max_seg_m metres) at its emitter (aft of the fuselage on an aeroplane, the engine
// deck under a helicopter's rotor), each sample remembering where it was shed, how fast the aircraft was going and how
// badly it was damaged then. Each frame the samples become a joined smoke tube (with the burst trails' bulges) plus
// billowing puffs every puffs_every samples, lit like the burst smoke. A sample's smoke is carried briefly with the
// aircraft (carry_s), then drifts with the wind, rises, spreads (levelling off at max_radii) and fades over life_s
// (longer the worse the damage). More damage = denser, darker smoke; from fire_damage on (and a burning wreck) a flame
// at the emitter that lights the young smoke. Smoke per metre falls as the aircraft speeds up (the same smoke spread
// over more path). The trail is an ordinary shot to the renderer: the wakes (wake.hpp) move it like any other smoke,
// so a helicopter's downwash pushes its own smoke down and a jet's vortices roll its own trail up.
#pragma once
#include "wake.hpp"
#include "plume.hpp"

#include <deque>

namespace mfx {

struct DamageCfg {
	bool on = false;
	double min_damage = 0.1, fire_damage = 0.7, emit_s = 0.1, max_seg_m = 25;
	double life_lo = 25, life_hi = 70, r0_plane = 0.8, r0_helo = 1.0, grow = 0.8, max_radii = 10;
	double density = 0.5, ref_speed = 100, sp_lo = 0.3, sp_hi = 5, grey_s = 8, grey_max = 0.6;
	double carry_s = 0.05, rise = 0.5, rise_slow_s = 10;
	int puffs_every = 2;
	double puff_share = 0.6, puff_lo = 1.1, puff_hi = 1.8;
	// far away a trail's puffs are a pixel or two each and no longer touch: a dotted line of beads (the project lead
	// 2026-12-18: "grainy in thin parts ... only at distance"). Below puff_fade_px[1] pixels of radius on the screen they
	// hand their smoke back to the trail's tube, all of it by puff_fade_px[0]: one continuous line, the same smoke
	double puff_px_lo = 0, puff_px_hi = 0;
	// the exhaust's swell out of the nozzle by how much faster than the missile it leaves (the project lead 2026-12-18: "missile
	// is engulfed in its smoke while flying" - the full launch bloom, 3.5x in 0.35 s, made a 14 m band ~165 m behind a
	// missile at 470 m/s, over it from a chase view): x (1 - speed / swell_speed_ms), at least swell_min. At launch, all of
	// it; in flight a narrow trail that broadens later. 0 = off (the full swell at any speed)
	double swell_speed = 0, swell_min = 0.15;
	// ... and the rest of that swell comes later, over ~swell_late_s, when the missile is far ahead (the project lead
	// 2026-12-20: air-to-air trails "don't ... bloom like SAM trails do": fired at 300 m/s and up, they lost 85 % of the
	// bloom for good, a SAM's slow first kilometre had all of it). 0 = never, as before
	double swell_late_s = 0;
	// a missile's samples at most this many starting radii apart, whatever its speed (between max_seg_m / 2.5 and max_seg_m):
	// its lumps and sideways bends run by the sample, so a thin fast trail with one every 45 m bent too long and too gently
	// to see, a SAM's, ~10 m apart off the launcher, curled. Filled in between two packets along the path flown. 0 = off
	double seg_radii = 0;
	// billowing with age (the project lead 2026-12-17: missile smoke with "whispier edges ... the tube look is good, but i
	// want it to 'expand' and billow more like smoke does over time"): over billow_s the puffs' share of the smoke goes
	// from puff_share to puff_share_old and they grow to puff_grow_old x - a crisp tube at first, breaking up into billows
	// (0 = off: as before)
	double billow_s = 0, puff_share_old = -1, puff_grow_old = 1.0;
	bool crisp_puffs = false;
	// lumps along the flight path (the project lead 2026-12-17: the tube "looks too uniform along the path of flight"):
	// its width and density swell and thin along the trail, on stretches of about lump_samples samples (value noise
	// along the sample numbers: smooth, never the same twice); 0 = off
	double lump_samples = 0, lump_size = 0, lump_dens = 0;
	// chaotic puffing (the project lead 2026-12-18: "the rocket exhaust causes heat to spread and billow the exhaust in
	// ways where it 'puffs' out along the flight path of the missile, but in a random, chaotic way"): a second, short
	// lump every lump_short_samples, the swelling exponential (a few stretches balloon), and each stretch growing at its
	// own rate (x 2^(+-lump_grow))
	double lump_short_samples = 0, lump_grow = 0, lump_side = 0;
	// hot gas leaving the nozzle (the project lead 2026-12-18: "it looks like a tube extending, rather than a volume of
	// hot gas expanding out the back of a rocket motor"): the smoke leaves at nozzle_frac x its starting radius and
	// swells by expand_radii starting radii over expand_s, then grows on as before; 0 = off
	double expand_radii = 0, expand_s = 0.3, nozzle_frac = 1.0;
	// the bulges along the trail stretched this many times (the project lead 2026-12-18: "an ugly tiger strip pattern":
	// along the trail they were counted in STARTING radii - a fast trail's samples lie ~30 of them apart - while across
	// it they go with the grown radius: many bands across the tube). About the trail's growth: a bulge about as long as
	// wide once grown, a streak along the trail while young
	double bulge_along_stretch = 8.0;
	// the trail's line wandering as it ages (the project lead 2026-12-18: "the tube needs more subtle variations in its
	// trajectory the longer it dissipates"): each sample drifts off its line by smooth 3-D noise of where it was laid
	// (features ~wander_scale_m: neighbours drift together, the line bends, never jitters), wander_m at most, gathering
	// over wander_s; 0 = off
	double wander_m = 0, wander_s = 8.0, wander_scale_m = 120.0;
	// wind (the project lead 2026-12-18): "it should dissipate the clouds faster" - its smoke fades as if older by
	// 1 + wind / fade_ref_ms (at most fade_max_x; 0 = off); "surface level wind should increase the variation in the
	// smoke direction" - near the ground (smoke laid at a launcher: under surface_m[0] above it, none over surface_m[1])
	// its wander grows by 1 + wind / wander_ref_ms (at most wander_max_x)
	double wfade_ref = 0, wfade_max = 3, wwander_ref = 0, wwander_max = 4, wsurf0 = 10, wsurf1 = 80;
	double wander_evolve_s = 0;
	// a rocket's smoke leaves with the exhaust's speed backward (the project lead 2026-12-18: at launch "the smoke ...
	// needs to move slightly behind the missile"): carried with (its velocity - exhaust_ms along it), the air slowing
	// it over carry_s - blasted back behind a slow missile, about where it is laid behind a fast one; 0 = as before
	double exhaust_ms = 0;   // the wander's noise itself moving with the smoke's age: the line keeps writhing (0 = fixed)
	// the bulges rolling round the trail's axis (the project lead 2026-12-18: "a pattern that hangs in the sky. the
	// constantly rolling sprites of the default game helped with this look"): each stretch turns by its age, bulge_spin
	// rad/s while young, slowing as it ages, and churns with it; 0 = still
	double bulge_spin = 0, bulge_spin_slow_s = 10.0;   // its puffs drawn with the crisp fine detail (wisps at the edges), as a wreck's soot
	double flame_lo = 2.5, flame_hi = 9, flame_w = 0.7, flame_glow = 3.5, fire_lit = 0.6;
	double plane_aft = 0.45, plane_len = 16, helo_up = 1.2;
	// how far past its last reported position a trail's head is carried along its velocity (s). DCS draws an object a
	// little behind its newest simulated state, so a head carried to "now" ran ahead of the drawn airframe: on a fast
	// object, the trail's thin young end stuck out in front as a needle (the project lead 2026-12-17: "the spike runs
	// along the full length of the missile tangentially, going in front and behind")
	double head_lead_s = 0.0;
	// a missile's smoke starts this long behind where its last packet puts the nozzle now (the project lead 2026-12-18:
	// "the missile smoke projects ahead of the missile" - its packet was 0 .. 42 ms old frame to frame, carried on up to
	// 33 m, but the game draws the missile itself about a frame behind): the trail never reaches over the missile
	double head_gap_s = 0.0;
	double head_fit_s = 0.0;   // a missile's head: a line fitted over its last packets this far back (s; 0 = the last packet only)
	double puff_stretch_max = 3.0;   // a trail puff: along the trail at most this many times across
	double merge2 = 8, merge4 = 20, bulge_radii = 3.0;
	V3 alb_light = V3(0.62, 0.62, 0.64), alb_heavy = V3(0.06, 0.06, 0.065);
	// (the project lead 2026-12-17, first kill in DCS: "I don't see any smoke" - a B-52's kill drew a 2-3 m wide stream)
	// the smoke, its growth and the flame scale with the aircraft's span (ref_span = 1x, clamped), and the smoke shed
	// once it is destroyed (damage 1: the fuel burning as it breaks up) is a far bigger, denser, faster-growing cloud
	double ref_span = 12, size_lo = 0.5, size_hi = 5, kill_damage = 0.999, kill_r = 3, kill_dens = 4.0, kill_grow = 3;
	V3 kill_alb = V3(0.035, 0.032, 0.03);   // a burning wreck's smoke: black soot
	double kill_grey = 0.25;                // ... greying only this much of an ordinary trail's greying
	double kill_bloom_s = 0.7, kill_bloom_from = 0.25;   // it leaves the wreck at bloom_from of its radius, blossoming over ~bloom_s
	double kill_thin_from_m = 25.0;   // ... or past this radius, whichever comes first (the big plumes: the project lead 2026-12-17)
	double kill_thin = 1.0, kill_thin_from = 8.0;   // ... up to thin_from starting radii; beyond, with its area                 // how a wreck's soot thins as it spreads: (start / now radius)^this (2 = mass kept)
	// shades among a wreck's puffs (the project lead 2026-12-17: "make the smoke darker in some places, but add more
	// grey details as well"): dark_share of them near-black (albedo x dark_alb) and denser (x dark_dens); a share of grey
	// ones (albedo grey_alb, density x grey_dens) growing from grey_share[0] to [1] over grey_age_s - older smoke breaks
	// up into grey
	double sh_dark = 0.3, sh_dark_alb = 0.45, sh_dark_dens = 1.35, sh_grey0 = 0.1, sh_grey1 = 0.35, sh_grey_age = 20;
	double sh_grey_lo = 0.18, sh_grey_hi = 0.32, sh_grey_dens = 0.75;
	double kill_alb_vary = 2.0;             // each puff up to 1 + this times as light, browner (0 = all one black)
	// ... and torn about: each stretch drifts off its own way (drift_ms, slowing over drift_s), its neighbours partly
	// with it (so the column meanders and breaks up, not beads on a string); puffs more varied in size
	double kill_drift = 5.0, kill_drift_s = 5.0, kill_puff_x = 1.6;
	// ... and it does not hang where it was shed (the project lead 2026-12-17: "lingering too long, too close to where it
	// started. it needs to spread out more over time and fall slowly"): it sinks (sink_ms), spreads to max_radii of its
	// own start, and is gone after life_s
	double kill_sink_s = 4.0;   // how long a wreck's soot takes to gather its sinking speed
	double kill_sink = 1.2, kill_max_radii = 18, kill_life = 30;
	double kill_far_exp = 2.0;   // past thin_from: thins as (r1 / r)^this (2 = with its area; more = it dissipates as well)
	double kill_depth = 0.8;   // a wreck's plume: how much lighter its sunward / upper side, darker its far / under side
	double kill_fire_aspect = 2.5;   // a fire-trail clump at most this many times as long as it is wide
	double kill_max_m = 60;
	double kill_fade_last = 0.3;   // a wreck's smoke: the share of its life over which the last of it is taken away
	double kill_diffuse = 1.5;     // m/s: its spread for thinning grows at least this fast, past its drawn size too
	double kill_sp_lo = 0.6, kill_sp_hi = 2.0;   // how much the wreck's speed changes how much smoke a stretch gets   // a wreck's smoke never wider than this radius, however big the aircraft (a B-52's reached ~200 m)
	// ... billowing: mostly puffs (puff_share), one per stretch, churning churn_x faster, breaking off the line as they age
	double kill_puff_share = 0.85, kill_churn_x = 2.0, kill_break = 0.6;
	// ... and its first fire_s burning: a trail of fire clumps (as DCS draws a burning wreck), fire_r_x of the smoke's
	// starting radius, per_seg along each stretch, white-yellow cooling to orange, red, soot
	double kill_fire_s = 1.0, kill_fire_r = 0.7, kill_fire_glow = 3.0, kill_fire_dens = 0.5;
	int kill_fire_per = 3;
	double kill_fire_lit = 0.35;   // its soot just behind the fire glowing dull orange from inside
	PlumeCfg plume;   // a missile's trail from its motor's physics (plume.hpp; damage_smoke.physics, from missile_smoke.trail)
	// its soot while it goes by its physics: as bright as this share of what white missile smoke there would be, fresh and old
	// (damage_smoke.kill.surface.bright)
	double soot_lo = 0.26, soot_hi = 0.38;
	FireCfg fire;     // a burning wreck's from its fire's and its fall's (damage_smoke.kill.physics)
	static constexpr int CFG_SLOT = 2;
	explicit DamageCfg(const Json& cfg)
	{
		const Json& d = cfg["damage_smoke"];
		if (d.type != Json::Obj) return;
		on = d["enabled"].type == Json::Null ? true : d["enabled"].b;
		plume = PlumeCfg(d["physics"]); fire = FireCfg(d["kill"]["physics"]);
		auto v3 = [](const Json& a, V3 def) { return a.type == Json::Arr && a.arr.size() >= 3 ? V3(a[0].d(), a[1].d(), a[2].d()) : def; };
		min_damage = std::clamp(d["min_damage"].d(min_damage), 0.0, 1.0);
		fire_damage = std::clamp(d["fire_damage"].d(fire_damage), 0.0, 1.0);
		flying = d["flying"].type == Json::Null ? false : d["flying"].b;
		emit_s = std::clamp(d["emit_s"].d(emit_s), 0.02, 2.0);
		max_seg_m = std::clamp(d["max_seg_m"].d(max_seg_m), 1.0, 500.0);
		life_lo = std::clamp(d["life_s"].lo(life_lo), 1.0, 600.0); life_hi = std::clamp(d["life_s"].hi(life_hi), life_lo, 600.0);
		r0_plane = std::clamp(d["r0_m"]["plane"].d(r0_plane), 0.05, 20.0);
		r0_helo = std::clamp(d["r0_m"]["helo"].d(r0_helo), 0.05, 20.0);
		grow = std::clamp(d["grow_m_per_s"].d(grow), 0.0, 20.0);
		max_radii = std::clamp(d["max_radii"].d(max_radii), 1.0, 100.0);
		density = std::clamp(d["density"].d(density), 0.0, 50.0);
		ref_speed = std::clamp(d["ref_speed_ms"].d(ref_speed), 1.0, 1000.0);
		sp_lo = std::clamp(d["speed_factor"].lo(sp_lo), 0.01, 100.0); sp_hi = std::clamp(d["speed_factor"].hi(sp_hi), sp_lo, 100.0);
		grey_s = std::max(d["grey_s"].d(grey_s), 0.0); grey_max = std::clamp(d["grey_max"].d(grey_max), 0.0, 1.0);
		carry_s = std::clamp(d["carry_s"].d(carry_s), 0.0, 5.0);
		rise = std::clamp(d["rise_m_per_s"].d(rise), -10.0, 20.0);
		rise_slow_s = std::max(d["rise_slow_s"].d(rise_slow_s), 0.0);
		puffs_every = std::clamp(int(d["puffs_every"].d(puffs_every)), 0, 64);
		puff_share = std::clamp(d["puff_share"].d(puff_share), 0.0, 1.0);
		swell_speed = std::max(0.0, d["swell_speed_ms"].d(swell_speed)); swell_min = std::clamp(d["swell_min"].d(swell_min), 0.0, 1.0);
		swell_late_s = std::max(0.0, d["swell_late_s"].d(0.0)); seg_radii = std::max(0.0, d["seg_radii"].d(0.0));
		if (d["puff_fade_px"].type == Json::Arr) { puff_px_lo = std::max(0.0, d["puff_fade_px"].lo(0)); puff_px_hi = std::max(puff_px_lo + 0.01, d["puff_fade_px"].hi(0)); }
		billow_s = std::max(0.0, d["billow_s"].d(0.0));
		puff_share_old = std::clamp(d["puff_share_old"].d(puff_share), 0.0, 1.0);
		puff_grow_old = std::clamp(d["puff_grow_old"].d(1.0), 0.2, 5.0);
		crisp_puffs = d["crisp_puffs"].type == Json::Bool && d["crisp_puffs"].b;
		lump_samples = std::max(0.0, d["lump_samples"].d(0.0));
		lump_size = std::clamp(d["lump_size"].d(0.0), 0.0, 0.9);
		lump_dens = std::clamp(d["lump_dens"].d(0.0), 0.0, 0.95);
		lump_short_samples = std::max(0.0, d["lump_short_samples"].d(0.0));
		lump_grow = std::clamp(d["lump_grow"].d(0.0), 0.0, 3.0);
		lump_side = std::clamp(d["lump_side"].d(0.0), 0.0, 3.0);
		expand_radii = std::clamp(d["expand_radii"].d(0.0), 0.0, 20.0);
		expand_s = std::max(0.02, d["expand_s"].d(expand_s));
		nozzle_frac = std::clamp(d["nozzle_frac"].d(1.0), 0.05, 1.0);
		bulge_along_stretch = std::clamp(d["bulge_along_stretch"].d(bulge_along_stretch), 0.2, 100.0);
		wander_m = std::max(0.0, d["wander_m"].d(0.0));
		{
			const Json& w = d["wind"];
			wfade_ref = std::max(0.0, w["fade_ref_ms"].d(0.0)); wfade_max = std::max(1.0, w["fade_max_x"].d(wfade_max));
			wwander_ref = std::max(0.0, w["wander_ref_ms"].d(0.0)); wwander_max = std::max(1.0, w["wander_max_x"].d(wwander_max));
			wsurf0 = w["surface_m"].lo(wsurf0); wsurf1 = std::max(wsurf0 + 0.1, w["surface_m"].hi(wsurf1));
		}
		bulge_spin = d["bulge_spin"].d(0.0);
		bulge_spin_slow_s = std::max(0.1, d["bulge_spin_slow_s"].d(bulge_spin_slow_s));
		wander_s = std::max(0.1, d["wander_s"].d(wander_s));
		wander_scale_m = std::max(1.0, d["wander_scale_m"].d(wander_scale_m));
		wander_evolve_s = std::max(0.0, d["wander_evolve_s"].d(0.0));
		exhaust_ms = std::max(0.0, d["exhaust_ms"].d(0.0));
		puff_lo = std::clamp(d["puff_radii"].lo(puff_lo), 0.1, 10.0); puff_hi = std::clamp(d["puff_radii"].hi(puff_hi), puff_lo, 10.0);
		const Json& fl = d["flame"];
		flame_lo = std::clamp(fl["length_m"].lo(flame_lo), 0.0, 100.0); flame_hi = std::clamp(fl["length_m"].hi(flame_hi), flame_lo, 100.0);
		flame_w = std::clamp(fl["width_m"].d(flame_w), 0.05, 20.0);
		flame_glow = std::clamp(fl["glow"].d(flame_glow), 0.0, 100.0);
		fire_lit = std::clamp(fl["lit_smoke"].d(fire_lit), 0.0, 10.0);
		const Json& em = d["emitter"];
		plane_aft = std::clamp(em["plane_aft"].d(plane_aft), -1.0, 1.0);
		head_lead_s = std::clamp(d["head_lead_s"].d(head_lead_s), 0.0, 0.25);
		head_gap_s = std::clamp(d["head_gap_s"].d(head_gap_s), 0.0, 0.25);
		head_fit_s = std::clamp(d["head_fit_s"].d(head_fit_s), 0.0, 1.0);
		puff_stretch_max = std::clamp(d["puff_stretch_max"].d(puff_stretch_max), 1.0, 50.0);
		plane_len = std::clamp(em["plane_length_m"].d(plane_len), 1.0, 100.0);
		helo_up = std::clamp(em["helo_up_m"].d(helo_up), -10.0, 10.0);
		merge2 = d["merge_s"].lo(merge2); merge4 = std::max(d["merge_s"].hi(merge4), merge2);
		bulge_radii = std::max(d["bulge_radii"].d(bulge_radii), 0.0);
		alb_light = v3(d["albedo_light"], alb_light); alb_heavy = v3(d["albedo_heavy"], alb_heavy);
		ref_span = std::clamp(d["size"]["ref_span_m"].d(ref_span), 1.0, 100.0);
		size_lo = std::clamp(d["size"]["scale"].lo(size_lo), 0.05, 20.0); size_hi = std::clamp(d["size"]["scale"].hi(size_hi), size_lo, 20.0);
		const Json& k = d["kill"];
		kill_damage = std::clamp(k["damage"].d(kill_damage), 0.0, 1.0);
		kill_r = std::clamp(k["radius_x"].d(kill_r), 0.1, 20.0);
		kill_dens = std::clamp(k["density_x"].d(kill_dens), 0.0, 20.0);
		kill_alb = v3(k["albedo"], kill_alb); soot_lo = std::clamp(k["surface"]["bright"].lo(soot_lo), 0.0, 1.0); soot_hi = std::clamp(k["surface"]["bright"].hi(soot_hi), soot_lo, 1.0);
		kill_grey = std::clamp(k["grey_x"].d(kill_grey), 0.0, 1.0);
		kill_alb_vary = std::clamp(k["albedo_vary"].d(kill_alb_vary), 0.0, 10.0);
		{
			const Json& sh = k["shades"];
			sh_dark = std::clamp(sh["dark_share"].d(sh_dark), 0.0, 1.0); sh_dark_alb = std::clamp(sh["dark_albedo_x"].d(sh_dark_alb), 0.0, 1.0);
			sh_dark_dens = std::clamp(sh["dark_density_x"].d(sh_dark_dens), 0.0, 10.0);
			sh_grey0 = std::clamp(sh["grey_share"].lo(sh_grey0), 0.0, 1.0); sh_grey1 = std::clamp(sh["grey_share"].hi(sh_grey1), 0.0, 1.0 - sh_dark);
			sh_grey_age = std::clamp(sh["grey_age_s"].d(sh_grey_age), 0.1, 600.0);
			sh_grey_lo = std::clamp(sh["grey_albedo"].lo(sh_grey_lo), 0.0, 1.0); sh_grey_hi = std::clamp(sh["grey_albedo"].hi(sh_grey_hi), sh_grey_lo, 1.0);
			sh_grey_dens = std::clamp(sh["grey_density_x"].d(sh_grey_dens), 0.0, 10.0);
		}
		kill_thin = std::clamp(k["thin_exp"].d(kill_thin), 0.0, 2.0);
		kill_thin_from = std::clamp(k["thin_from_radii"].d(kill_thin_from), 1.0, 1000.0);
		kill_thin_from_m = std::clamp(k["thin_from_m"].d(kill_thin_from_m), 1.0, 10000.0);
		kill_bloom_s = std::clamp(k["bloom_s"].d(kill_bloom_s), 0.0, 10.0);
		kill_bloom_from = std::clamp(k["bloom_from"].d(kill_bloom_from), 0.05, 1.0);
		kill_drift = std::clamp(k["drift_ms"].d(kill_drift), 0.0, 50.0);
		kill_drift_s = std::clamp(k["drift_s"].d(kill_drift_s), 0.1, 60.0);
		kill_puff_x = std::clamp(k["puff_size_x"].d(kill_puff_x), 0.5, 5.0);
		kill_sink = std::clamp(k["sink_ms"].d(kill_sink), -10.0, 20.0);
		kill_sink_s = std::clamp(k["sink_s"].d(kill_sink_s), 0.0, 60.0);
		kill_puff_share = std::clamp(k["puff_share"].d(kill_puff_share), 0.0, 1.0);
		kill_churn_x = std::clamp(k["churn_x"].d(kill_churn_x), 0.0, 10.0);
		kill_break = std::clamp(k["break_radii"].d(kill_break), 0.0, 3.0);
		kill_max_radii = std::clamp(k["max_radii"].d(kill_max_radii), 1.0, 1000.0);
		kill_max_m = std::clamp(k["max_m"].d(kill_max_m), 1.0, 2000.0);
		kill_fire_aspect = std::clamp(k["fire"]["aspect_max"].d(kill_fire_aspect), 1.0, 20.0);
		kill_depth = std::clamp(k["depth"].d(kill_depth), 0.0, 3.0);
		kill_fade_last = std::clamp(k["fade_last"].d(kill_fade_last), 0.01, 1.0);
		kill_diffuse = std::clamp(k["diffuse_ms"].d(kill_diffuse), 0.0, 50.0);
		kill_sp_lo = std::clamp(k["speed_factor"].lo(kill_sp_lo), 0.01, 100.0); kill_sp_hi = std::clamp(k["speed_factor"].hi(kill_sp_hi), kill_sp_lo, 100.0);
		kill_far_exp = std::clamp(k["thin_far_exp"].d(kill_far_exp), 0.0, 6.0);
		kill_life = std::clamp(k["life_s"].d(kill_life), 1.0, 600.0);
		const Json& kf = k["fire"];
		kill_fire_s = std::clamp(kf["s"].d(kill_fire_s), 0.0, 10.0);
		kill_fire_r = std::clamp(kf["radius_x"].d(kill_fire_r), 0.05, 5.0);
		kill_fire_glow = std::clamp(kf["glow"].d(kill_fire_glow), 0.0, 100.0);
		kill_fire_dens = std::clamp(kf["density"].d(kill_fire_dens), 0.0, 20.0);
		kill_fire_per = std::clamp(int(kf["per_stretch"].d(kill_fire_per)), 1, 12);
		kill_fire_lit = std::clamp(kf["lit_smoke"].d(kill_fire_lit), 0.0, 10.0);
		kill_grow = std::clamp(k["grow_x"].d(kill_grow), 0.0, 20.0);
	}
	// the aircraft's size against a fighter's (1 without a known span)
	double size_k(double span) const { return span > 0 ? std::clamp(span / ref_span, size_lo, size_hi) : 1.0; }
	// how badly damaged, 0 (just smoking) .. 1 (destroyed); < 0 = not smoking
	double severity(double damage) const
	{
		if (!(damage >= min_damage) || damage <= 0) return -1;
		return std::clamp((damage - min_damage) / std::max(1.0 - min_damage, 1e-6), 0.0, 1.0);
	}
	bool burning(double damage) const { return damage >= fire_damage && damage > 0; }
	// a damaged aircraft still flying gets no smoke or fire of ours (the project lead 2026-12-17: "damaged jets get NO
	// EFFECT. They're damaged. Not destroyed or wrecked."): only a destroyed one's wreck burns. flying = true restores it
	bool flying = false;
	// where the smoke comes out: aft of an aeroplane's middle; on a helicopter, the engine deck under the rotor
	V3 emitter(const AirIn& a) const
	{
		if (a.kind == 2) return a.p + V3(0, helo_up, 0);
		const double L = a.length > 0 ? a.length : plane_len;
		const double vl = len(a.v);
		const V3 nose = len(a.f) > 0.5 ? norm(a.f) : (vl > 1 ? a.v / vl : V3(1, 0, 0));
		return a.p - nose * (plane_aft * L);
	}
};

// carry: how long the smoke is dragged along with what shed it (< 0: the config's carry_s; a tumbling wreck drags far more)
// a buoyant plume off a fire on the ground (the project lead 2026-12-18: "Physically model a hot column of air rising
// and dragging smoke with it"): smoke let go at the fire rides the column's updraft, which falls off with height as
// w = w0 (z0 / (z + z0))^(1/3) (a plume from a source of radius ~z0); integrated: the height after t seconds
inline double plume_z(double w0, double z0, double t)
{
	z0 = std::max(z0, 0.5);
	const double a = (4.0 / 3.0) * w0 * std::cbrt(z0) * std::max(t, 0.0) + std::pow(z0, 4.0 / 3.0);
	return std::pow(a, 0.75) - z0;
}
// ... and the column widens as it draws in air (entrainment): radius ~ 0.14 x the height risen, from the source's
constexpr double PLUME_SPREAD = 0.14;
struct TrailSample { double t; V3 p, v, wind; double sev, fire; uint64_t n; bool kill = false; double carry = -1;
                     double op = 1.0; V3 alb = V3(-1, 0, 0);   // op, alb: a missile motor's smoke strength and colour (alb.x < 0: by its damage)
                     double au = 0;
                     double gy = -1e30;
                     V3 fwd = V3();   // the body's axis when laid (a rocket's exhaust goes out along it); zero: along v
                     PlumeLaid pl = PlumeLaid();   // a rocket's trail by its physics (plume.hpp), when laid so
                     V3 blown; double whirl = 0;   // by the exhaust from above it since: how far (m), how often turned over (rad) - PlumeCfg blast_k
	                 double rise = -1, rtau = 20; };   // a plume off a fire on the ground (plume_z): rise = its updraft at the source (m/s), rtau = the source's radius (m); rise -1: damage smoke   // the ground under it (a missile's near its launcher: its smoke rides along it)   // its place along the trail in starting radii, fixed when laid: the bulges ride with the smoke

// each stretch of a wreck's smoke lives its own time: kill.life_s x 0.6 .. 1.25 (the longest decides when it is all gone)
constexpr double KILL_LIFE_MAX = 1.25;
inline double kill_life_of(uint64_t n, const DamageCfg&)
{
	uint64_t h = (n + 0x51ED27ull) * 0x9E3779B97F4A7C15ull; h ^= h >> 31; h *= 0xBF58476D1CE4E5B9ull; h ^= h >> 29;
	const double v = double(h & 0xFFFF) / 65535.0;
	return (0.85 + 0.4 * v) / KILL_LIFE_MAX;   // of T.life() (which is the longest): every stretch lasts 0.85 .. 1.25 of kill_life
}
struct LiveTrail {
	uint64_t air_id = 0, seed = 1, next_n = 0;
	int kind = 1;
	double size = 1.0;   // DamageCfg::size_k of its span
	uint32_t slot_base = 0;   // its puffs' lighting slots start here (a shot drawing other puffs too keeps them apart)
	double carry = -1;   // given to every sample shed from now on (see TrailSample)
	double rise_ms = -1, rise_tau = 20;   // smoke off a fire on the ground: its plume's updraft and source radius (TrailSample::rise / rtau)
	double emit_s = -1;   // its own sampling interval (-1: damage_smoke.emit_s)
	double seg_m = 0;     // its own longest stretch between samples (0: damage_smoke.max_seg_m); a missile's: seg_radii
	double dens_x = 1.0;   // its smoke's strength (a wreck's falling debris: lighter than the main wreck)
	double r_cap = 0;   // its smoke never wider than this radius (m; 0: no cap) - a broken-off piece's thin column
	// a missile's motor smoke: given to every sample shed from now on (its strength and colour this moment; see missile_smoke.hpp)
	struct Box { double t0 = 1e30, t1 = -1e30; uint64_t n1 = 0; bool blast = false; V3 lo, hi; };
	mutable Box box;   // trail_bounds' (its samples up to number n1, from t0 to t1)
	bool missile = false; bool sized = false;   // (sized: a missile's trail, by its diameter)
	double op_now = 1.0;
	V3 alb_now = V3(-1, 0, 0);
	// a missile's motor while it burns, smoke or none (its light: missile_smoke.hpp motor_light): its nozzle, velocity
	// and when last seen burning (game time; -1e30 = never)
	double motor_t = -1e30; V3 motor_p, motor_v;
	bool burst_end = false;   // ended by its missile's burst: its smoke runs on into the explosion, no tailing off
	// the launch view (core.cpp): a missile launched beside the camera keeps the game's own trail for its first pieces;
	// ours is drawn only for smoke laid from stock_end_t on (faded in over stock_blend_s before it); 1e30 = not yet known
	bool handoff = false;
	double stock_end_t = 1e30, stock_blend_s = 0.6;
	uint32_t probe_stride = 0;   // cloud occlusion: every how many samples a probe point sits (trail_occlusion.hpp; 0 = none yet)
	double handoff_k(double t) const
	{
		if (!handoff) return 1.0;
		if (stock_end_t > 1e29) return 0.0;
		return smooth01(stock_end_t - stock_blend_s, stock_end_t, t);
	}
	// its fire trail burns out: gone fire_end_s after the kill, its length shrinking logarithmically till then
	// (< 0: never - the main wreck). The project lead 2026-12-17: debris pieces' "flame trail that lasts [no] more than 4
	// or 5 seconds and its length decreases logarithmically over that time"
	double fire_end_s = -1, fire_tau_s = 0.6;
	// a wreck's: when its fire caught (its smoke laid before is none; laid after builds up over build_s, its fire flares
	// up over flare_s). -1e30: from the first sample
	double ign_t = -1e30, build_s = 0, flare_s = 0;
	double smoke_end_t = 1e30, smoke_out_s = 1.0;   // a burnt-out piece: no more smoke laid after smoke_end_t (+ smoke_out_s)
	std::string type;
	double t_start = 0, last_t = -1e9, last_pkt_t = -1e9, sev_max = 0;
	bool ended = false;
	V3 origin;
	std::deque<TrailSample> s;
	// the aircraft now (for the newest stretch of smoke up to it, and its flame)
	PlumeLaid pl_now;   // what its motor lays right now (plume.hpp), for the stretch up to it
	V3 feed_p;   // a missile's own place at its last packet (missile_feed)
	V3 head_p, head_v, head_wind, head_f;   // (head_f: the body's axis, zero = along head_v)
	double head_t = -1e9, head_sev = 0, head_fire = 0;
	bool head_kill = false, any_kill = false;   // any_kill: a wreck's (its life is the kill smoke's)
	double life(const DamageCfg& dc) const { return any_kill ? dc.kill_life * KILL_LIFE_MAX : dc.life_lo + (dc.life_hi - dc.life_lo) * sev_max; }
	// when nothing of it is left to draw (model time)
	double done_t(const DamageCfg& dc) const { return std::max(last_t, head_t) + life(dc) + 1.0; }
};

// a packet for the trail's aircraft: move its head, and shed a sample when it is time
inline void trail_feed(LiveTrail& T, const AirIn& a, const DamageCfg& dc)
{
	const double sev = dc.severity(a.damage);
	const V3 ep = dc.emitter(a);
	if (T.s.empty() && T.head_t < -1e8) { T.t_start = a.t; T.origin = ep; T.air_id = a.id; T.kind = a.kind; T.type = a.type; T.size = dc.size_k(a.span); }
	T.last_pkt_t = a.t;
	if (sev < 0) { T.head_t = -1e9; T.ended = true; return; }   // no longer smoking: what was shed stays and fades
	T.ended = false;
	T.head_p = ep; T.head_v = a.v; T.head_f = len(a.f) > 0.5 ? norm(a.f) : V3(); T.head_wind = a.wind; T.head_t = a.t; T.head_sev = sev; T.head_fire = dc.burning(a.damage) ? 1.0 : 0.0;
	T.head_kill = a.damage >= dc.kill_damage;
	T.sev_max = std::max(T.sev_max, sev);
	const bool due = T.s.empty() || a.t - T.last_t >= (T.emit_s > 0 ? T.emit_s : dc.emit_s) || len(ep - T.s.back().p) >= (T.seg_m > 0 ? T.seg_m : dc.max_seg_m);
	if (due && a.t > T.last_t) {
		const double au_prev = T.s.empty() ? 0.0 : T.s.back().au + len(ep - T.s.back().p) / std::max((T.kind == 2 ? dc.r0_helo : dc.r0_plane) * T.size * (a.damage >= dc.kill_damage ? dc.kill_r : 1.0), 0.05);   // (sample_r0)
		T.s.push_back({a.t, ep, a.v, a.wind, sev, T.head_fire, T.next_n++, a.damage >= dc.kill_damage, T.carry, T.op_now, T.alb_now});
		if (T.rise_ms > 0) { T.s.back().rise = T.rise_ms; T.s.back().rtau = T.rise_tau; }
		T.s.back().au = au_prev;
		if (len(a.f) > 0.5) T.s.back().fwd = norm(a.f);
		if (a.damage >= dc.kill_damage) T.any_kill = true;
		T.last_t = a.t;
	}
	// forget samples whose smoke has gone (the oldest first; never the last two)
	const double life = T.life(dc);
	while (T.s.size() > 2 && a.t - T.s.front().t > life) T.s.pop_front();
	while (T.s.size() > 20000) T.s.pop_front();
}

// the physics of the samples laid since the last call (lay(sample)), and their places along the trail
template <class Lay>
inline void trail_lay(LiveTrail& T, const PlumeCfg& pc, const Lay& lay)
{
	for (size_t i = T.s.size(); i-- > 0 && !T.s[i].pl.ok();) T.s[i].pl = lay(T.s[i]);
	size_t i0 = T.s.size();
	while (i0 > 1 && T.s[i0 - 1].pl.seg <= 0) i0--;
	for (size_t i = std::max<size_t>(i0, 1); i < T.s.size(); i++) {
		PlumeLaid &q = T.s[i].pl; const PlumeLaid& b = T.s[i - 1].pl;
		q.at = b.at + (T.s[i].p - T.s[i - 1].p) - T.s[i].wind * (T.s[i].t - T.s[i - 1].t);
		q.seg = std::max(len(T.s[i].p - T.s[i - 1].p), 1e-6); q.arc = b.arc + q.seg;
		if (q.ok()) q.r2 = plume_radius(q, pc, PLUME_LUMP_AGE);
		q.au = q.ok() ? b.au + q.seg / std::max(q.r2, 1e-3) : b.au;   // (smoke laid before the kill has no physics)
	}
}
// a sample's smoke goes by its physics (a missile's, a burning wreck's), and the air's share of it
inline bool by_physics(const TrailSample& q, const DamageCfg& dc) { return q.pl.ok() && (q.kill ? dc.fire.on : dc.plume.on); }
inline const PlumeCfg& air_of(const TrailSample& q, const DamageCfg& dc) { return q.kill ? dc.fire.p : dc.plume; }
// the way it was pushed: out along a rocket's body; along a wreck's fall (it tumbles), through the air
inline V3 push_dir(const TrailSample& q)
{
	const V3 v = q.kill ? q.v - q.wind : q.v;
	const double vs = len(v);
	return !q.kill && len(q.fwd) > 0.5 ? q.fwd : (vs > 0.1 ? v / vs : V3());
}

// where a sample's smoke is at `now`, and how wide it has grown
inline V3 trail_pos(const TrailSample& q, double now, const DamageCfg& dc, PlumeNow* got = nullptr)   // got: its physics there, when it has any
{
	const double since = std::max(now - q.t, 0.0);
	const double vs = len(q.v);
	if (by_physics(q, dc)) {   // by its physics: pushed back along its body, risen, carried by the wind and its eddies
		const PlumeNow n = plume_now(q.pl, air_of(q, dc), since);
		if (got) *got = n;
		V3 pos = q.p - push_dir(q) * n.back + q.blown + q.wind * since + n.air + V3(0, n.rise, 0);
		if (pos.y < q.gy + 1.0) pos.y = q.gy + 1.0;
		return pos;
	}
	// (a rocket's exhaust: backward out of its nozzle, along its body - not along its flight path, which a missile pitching
	// over after a vertical launch is far off)
	const V3 xd = len(q.fwd) > 0.5 ? q.fwd : (vs > 0.1 ? q.v / vs : V3());
	const V3 vrel = q.v - q.wind - (dc.exhaust_ms > 0 && !q.kill ? xd * dc.exhaust_ms : V3());
	const double cs = q.carry >= 0 ? q.carry : dc.carry_s;
	const V3 carry = cs > 0 ? vrel * (cs * (1.0 - std::exp(-since / cs))) : V3();
	// a wreck's soot settles like something a little heavier than air (the project lead 2026-12-17: "the black smoke needs
	// to fall"): from rest, gathering to kill_sink m/s over ~kill_sink_s
	const double up = q.rise > 0 ? plume_z(q.rise, q.rtau, since)   // (riding a fire's plume)
	                : q.kill ? -dc.kill_sink * (since - dc.kill_sink_s * (1.0 - std::exp(-since / std::max(dc.kill_sink_s, 1e-3))))
	                         : dc.rise * (dc.rise_slow_s > 0 ? since / std::sqrt(1.0 + since / dc.rise_slow_s) : since);
	V3 drift;
	if (q.kill && dc.kill_drift > 0) {   // a burning wreck's smoke torn about: its own way, and its neighbours' (n / 6) partly
		auto dir_of = [](uint64_t k) {
			k += 0x9E3779B97F4A7C15ull; k = (k ^ (k >> 30)) * 0xBF58476D1CE4E5B9ull; k = (k ^ (k >> 27)) * 0x94D049BB133111EBull; k ^= k >> 31;
			const V3 d(((k & 0xFFFF) / 65535.0) - 0.5, -(((k >> 16) & 0xFFFF) / 65535.0) * 0.3, ((k >> 32) & 0xFFFF) / 65535.0 - 0.5);   // (never lifted)
			return d * (0.4 + 1.2 * ((k >> 48) & 0xFFFF) / 65535.0);
		};
		const uint64_t base = q.n ^ (uint64_t(std::fabs(q.p.x) * 7.0) << 20);
		const double f6 = double(q.n % 6) / 6.0;   // between two neighbours' shared ways: smoothly along the trail
		const V3 slow = dir_of((q.n / 6) * 2654435761ull ^ 77) * (1.0 - f6) + dir_of((q.n / 6 + 1) * 2654435761ull ^ 77) * f6;
		const V3 d = slow * 1.3 + dir_of(base) * 0.7;
		drift = d * (dc.kill_drift * dc.kill_drift_s * (1.0 - std::exp(-since / dc.kill_drift_s)));
	}
	if (!q.kill && dc.wander_m > 0) {   // the line wandering with age
		// (the field moving on with the smoke's age: it snakes on as it dissipates - the project lead 2026-12-18)
		const V3 x = q.p * (1.0 / dc.wander_scale_m) + V3(0.37, 0.61, 1.0) * (dc.wander_evolve_s > 0 ? since / dc.wander_evolve_s : 0.0);
		double a[4], b[4], c[4];
		gnoise_d(x, a); gnoise_d(x + V3(31.7, 7.3, 11.1), b); gnoise_d(x + V3(-13.9, 41.3, 5.7), c);
		// (more in a surface wind, near the ground)
		const double ws = (dc.wwander_ref > 0 && q.gy > -1e29) ? (1.0 - smooth01(dc.wsurf0, dc.wsurf1, q.p.y - q.gy)) * len(q.wind) / dc.wwander_ref : 0.0;
		const double wx = std::min(1.0 + ws, dc.wwander_max);
		drift = drift + V3(a[0], 0.6 * b[0], c[0]) * (dc.wander_m * wx * 1.4 * (1.0 - std::exp(-since / dc.wander_s)));
	}
	V3 pos = q.p + carry + q.wind * since + V3(0, up, 0) + drift;
	if (pos.y < q.gy + 1.0) pos.y = q.gy + 1.0;   // (riding along the ground, never into it)
	return pos;
}
// where the trail's newest smoke is now: its last packet carried on by its speed (at most head_lead_s), a missile's held
// head_gap_s behind that (DamageCfg head_gap_s)
// A missile's: from a straight line fitted to its last packets (up to head_fit_s back), not the last packet alone (the
// project lead 2026-12-18: the smoke still flashed in front of and behind the missile with DCS's own frame time - measured,
// the head strayed from its own track by 9 m a frame (p90), 18 m at worst: each packet's time and place do not quite agree)
inline V3 head_pos(const LiveTrail& T, double now, const DamageCfg& dc)
{
	const double tt = std::min(now, T.head_t + dc.head_lead_s) - (T.missile ? dc.head_gap_s : 0.0);
	if (T.missile && dc.head_fit_s > 0 && !T.s.empty()) {
		constexpr int NF = 48;   // (all the samples of the window, however close together)
		double ts[NF]; V3 ps[NF]; int n = 0;
		ts[n] = T.head_t; ps[n] = T.head_p; n++;
		for (size_t i = T.s.size(); i-- > 0 && n < NF;) {
			const TrailSample& q = T.s[i];
			if (T.head_t - q.t > dc.head_fit_s) break;
			if (q.t < T.head_t - 1e-6) { ts[n] = q.t; ps[n] = q.p; n++; }
		}
		if (n >= 3) {
			// (each packet weighed by its age: the oldest fade out over the window's last 40 %, so one leaving or a new one
			// coming in never steps the line - with a hard window the head still jumped ~2 m now and then)
			double w[NF], W = 0, mt = 0; V3 mp(0, 0, 0);
			for (int i = 0; i < n; i++) {
				const double a = (T.head_t - ts[i]) / dc.head_fit_s;
				w[i] = 1.0 - smooth01(0.6, 1.0, a);
				W += w[i]; mt += w[i] * ts[i]; mp = mp + ps[i] * w[i];
			}
			if (W > 1e-6) {
				mt /= W; mp = mp * (1.0 / W);
				double stt = 0; V3 stp(0, 0, 0);
				for (int i = 0; i < n; i++) { const double d = ts[i] - mt; stt += w[i] * d * d; stp = stp + (ps[i] - mp) * (w[i] * d); }
				if (stt > 1e-8) return mp + stp * ((tt - mt) / stt);
			}
		}
	}
	return T.head_p + T.head_v * std::max(tt - T.head_t, -1.0);
}
inline double trail_radius(double r0, double since, const DamageCfg& dc, double grow_x = 1.0, bool kill = false, double swell = 1.0)
{
	const double G = kill ? std::max(std::min((dc.kill_max_radii - 1.0) * r0, dc.kill_max_m - r0), 0.0) : (dc.max_radii - 1.0) * r0, g = dc.grow * grow_x;
	double r = G > 1e-6 ? r0 + G * (1.0 - std::exp(-g * std::max(since, 0.0) / G)) : r0;
	if (!kill && dc.expand_radii > 0) {   // out of the nozzle: from nozzle_frac x r0, swelling fast, then as before
		const double k = 1.0 - std::exp(-std::max(since, 0.0) / dc.expand_s);
		r = r - r0 + r0 * (dc.nozzle_frac + (1.0 - dc.nozzle_frac + dc.expand_radii * swell) * k);
	}
	if (!kill || dc.kill_bloom_s <= 0) return r;
	// a wreck's smoke leaves it narrow, as narrow as what burns, and blossoms as the air brakes it behind the wreck (the
	// project lead 2026-12-17: "the smoke starts small behind the damaged wreck, then blossoms as it slows down")
	const double u = std::max(since, 0.0) / dc.kill_bloom_s, rs = r0 * dc.kill_bloom_from;
	return rs + (r - rs) * (1.0 - std::exp(-u * u));
}
// a sample's starting radius and growth multiplier: the aircraft's size, and a kill's cloud
inline double sample_r0(const LiveTrail& T, bool kill, const DamageCfg& dc)
{
	return (T.kind == 2 ? dc.r0_helo : dc.r0_plane) * T.size * (kill ? dc.kill_r : 1.0);
}
// (a wreck's smoke grows with the square root of the aircraft's size: a B-52's, ~5 fighters across, grew 5x as fast)
inline double sample_grow(const LiveTrail& T, bool kill, const DamageCfg& dc) { return kill || T.missile ? std::sqrt(std::max(T.size, 0.0)) * (kill ? dc.kill_grow : 1.0) : T.size; }
// (a missile's smoke grows with the square root of its size too: sized by its diameter, it starts wide, but a big
// missile's trail spread into a sheet tens of metres across when its growth went with the size itself)

inline uint64_t trail_hash(uint64_t h)
{
	h ^= h >> 33; h *= 0xff51afd7ed558ccdull; h ^= h >> 33; h *= 0xc4ceb9fe1a85ec53ull; h ^= h >> 33;
	return h;
}

// the trail's smoke (and flame) at `now`, lit with the shared light, shaded under a cloud by sun/sky_shade
// a reading taken at points along a trail (trail_occlusion.hpp: the cloud in front of it; or the sun its clouds let
// through), at a point near the trail (in trail order; at least one): the stretch between the two readings it lies
// nearest to, interpolated along it
struct AnchorT { V3 p; double T; };
inline double trail_T_at(const std::vector<AnchorT>& A, const V3& p, bool depth = true)   // depth false: T itself straight (the sun's share)
{
	// between two readings the cloud's depth (-ln T) runs straight, not T itself: haze builds up with distance into a
	// cloud, so smoke going in fades fast and is mostly gone half way to a point deep inside (linearly it stayed half
	// seen there - the project lead 2026-12-18: "the depth that those missile trails extend into the cloud layer")
	if (A.size() == 1) return A[0].T;
	auto od = [](double T) { return -std::log(std::clamp(T, 1e-3, 1.0)); };
	double best = 1e300, T = A[0].T;
	for (size_t j = 0; j + 1 < A.size(); j++) {
		const V3 ab = A[j + 1].p - A[j].p;
		const double l2 = dot(ab, ab);
		const double u = l2 > 1e-9 ? std::clamp(dot(p - A[j].p, ab) / l2, 0.0, 1.0) : 0.0;
		const V3 d = p - (A[j].p + ab * u);
		const double d2 = dot(d, d);
		if (d2 < best) {
			best = d2;
			if (!depth) { T = A[j].T + (A[j + 1].T - A[j].T) * u; continue; }
			const double ta = od(A[j].T), tb = od(A[j + 1].T);
			T = std::exp(-(ta + (tb - ta) * u));
			if (A[j].T <= 1e-3 && A[j + 1].T <= 1e-3) T = 0.0;
		}
	}
	return T;
}

// the cloud shadow along a trail (sun_at: the sun's share read at points along it, the same points as its cloud
// occlusion probes; the project lead 2026-12-18: a trail climbing through a cloud's shadow was lit all as one, bright in
// the shade): each piece lit by its own stretch's, sun_shade = 1 - k (1 - share), sky_shade = 1 - sky (1 - share)
// ao_at (when given): the clouds' ambient occlusion at the same points; its sky light dimmed by ao_k of it as well, as
// the game dims its own ground and dust (a missile's trail: the project lead 2026-12-18, "give the missile trails the
// same shadow" as the launch dust)
struct TrailShade { const std::vector<AnchorT>* sun_at = nullptr; double k = 1.0, sky = 0.3;
                    const std::vector<AnchorT>* ao_at = nullptr; double ao_k = 0.0;
                    V3 cam; double px = 0;   // the camera and one pixel's angle (rad) - its puffs by their size on the screen (0: off)
                    bool on() const { return sun_at && !sun_at->empty(); }
                    std::pair<double, double> at(const V3& p) const
                    {
                        const double s = std::clamp(trail_T_at(*sun_at, p, false), 0.0, 1.0);
                        double sk = 1.0 - sky * (1.0 - s);
                        if (ao_at && !ao_at->empty() && ao_k > 0) sk = std::min(sk, 1.0 - ao_k * (1.0 - std::clamp(trail_T_at(*ao_at, p, false), 0.0, 1.0)));
                        return {1.0 - k * (1.0 - s), sk};
                    } };
// the rest of what a trail's drawing reads from the config, kept with it
struct TrailLook {
	static constexpr int CFG_SLOT = 3;
	bool core_on = false; double core_grow = 1.2, core_8x = 10, core_h0 = 8, core_h1 = 40;   // damage_smoke.launch_core
	Light Lw;   // the light on a wreck's soot (see trail_primitives)
	double nz_churn = 0.15, nz_settle = 5, blend = 0.5, joint_max_r = 2;
	bool taper_on = false; double taper_len = 10, taper_min_px = 0, taper_tip = 0.25; int taper_k = 6;   // damage_smoke.head_taper
	static Json soot_light(const Json& cfg)
	{
		Json j; j.type = Json::Obj; j.obj["light"] = cfg["light"];
		for (auto& [k, v] : cfg["missile_smoke"]["light"].obj) j.obj["light"].obj[k] = v;
		j.obj["light"].type = Json::Obj;
		if (const Json& se = cfg["damage_smoke"]["kill"]["surface"]["shade_exposure"]; se.type == Json::Obj) j.obj["light"].obj["shade_exposure"] = se;
		return j;
	}
	explicit TrailLook(const Json& cfg) : Lw(soot_light(cfg))
	{
		const Json& d = cfg["damage_smoke"]; const Json& lcj = d["launch_core"]; const Json& bn = cfg["billow"]["noise"]; const Json& ht = d["head_taper"];
		core_on = lcj.type == Json::Obj && (lcj["enabled"].type == Json::Null || lcj["enabled"].b);
		core_grow = std::max(0.0, lcj["grow_ms"].d(1.2)); core_8x = std::max(0.5, lcj["decay_8x_s"].d(10.0));
		core_h0 = lcj["height_m"].lo(8.0); core_h1 = std::max(core_h0 + 0.1, lcj["height_m"].hi(40.0));
		nz_churn = bn["churn_per_s"].d(0.15); nz_settle = bn["churn_settle_s"].d(5.0);
		blend = std::clamp(cfg["trail_blend"].d(0.5), 0.0, 1.0); joint_max_r = std::max(0.0, cfg["trail_joint_max_radii"].d(2.0));
		taper_on = ht.type == Json::Obj && (ht["enabled"].type == Json::Null || ht["enabled"].b);
		taper_len = ht["length_radii"].d(10.0); taper_min_px = ht["min_px"].d(0);
		taper_tip = std::clamp(ht["tip_r"].d(0.25), 0.02, 1.0); taper_k = std::clamp(int(ht["pieces"].d(6)), 1, 24);
	}
};
inline Prims trail_primitives(const LiveTrail& T, double now, const Json& cfg, double sun_shade = 1.0, double sky_shade = 1.0, const TrailShade& ts = {})
{
	Prims P;
	const CfgRef<DamageCfg> dc_(cfg); const DamageCfg& dc = *dc_;
	const CfgRef<TrailLook> look(cfg);
	if (T.s.empty()) return P;
	// (its samples by number through one flat list: each is bigger than a block of the deque, whose every [] was a division and
	// two jumps - a quarter of the time here)
	struct List { std::vector<const TrailSample*> p; size_t n; const TrailSample& operator[](size_t i) const { return *p[i]; } } Ts;
	Ts.n = T.s.size(); Ts.p.reserve(Ts.n);
	for (auto& q : T.s) Ts.p.push_back(&q);
	// the launch core (the project lead 2026-12-18: "the core is still too thick. it looks good leaving the tube, but the
	// launcher is left in an absolute haze for over a minute. the core of the launch smoke needs to keep expanding,
	// rolling, and dissipating"): a missile's smoke laid low at its launcher (riding the ground: gy known) keeps growing
	// by grow_ms (thinning with its area as all trail smoke does) and falls to 1/8 over decay_8x_s, instead of holding
	// its body for a third of the trail's life; full under height_m[0] above the ground, none over height_m[1]
	const bool core_on = T.missile && look->core_on;
	const double core_grow = look->core_grow, core_8x = look->core_8x, core_h0 = look->core_h0, core_h1 = look->core_h1;
	auto core_w = [&](const TrailSample& q) { return core_on && q.gy > -1e29 ? 1.0 - smooth01(core_h0, core_h1, q.p.y - q.gy) : 0.0; };
	Light L(*CfgRef<Light>(cfg));
	L.shade(sun_shade, sky_shade);
	const bool nz_on = frame_settings(P, cfg, L);
	// the light at a point of the trail: under its own stretch's cloud shadow (ts), else the trail's
	auto Lat = [&](const V3& p) { if (!ts.on()) return L; Light l = L; const auto [a, b] = ts.at(p); l.shade(a, b); return l; };
	// a wreck's soot by its physics is lit as a missile's white smoke is (missile_smoke.light: DCS's own exposure under cloud, and
	// all), and stands at a share of that on the screen. With the shared light a low albedo under a cloud came out at 5 of 255:
	// no light or shade left to see in it at any distance (the project lead 2026-12-20: "the center of the smoke column loses
	// all it's definition")
	Light Lw = L;
	if (T.any_kill && dc.fire.on) {
		Lw = look->Lw;
		if (!ts.on()) Lw.shade(sun_shade, sky_shade);
	}
	auto soot_lit = [&](const V3& p, double since) {
		Light l = Lw;
		if (ts.on()) { const auto [a, b] = ts.at(p); l.shade(a, b); }
		const V3 c = l.lit(V3(0.855, 0.855, 0.855)) * (dc.soot_lo + (dc.soot_hi - dc.soot_lo) * smooth01(0.0, 25.0, since));
		return V3(c.x * 1.03, c.y * 0.98, c.z * 0.97);
	};
	auto shade_blob = [&](Blob& B) { if (ts.on()) { const auto [a, b] = ts.at(B.c); B.sun_sh = a; B.sky_sh = b; } };   // (for its relights)
	const double nz_churn = look->nz_churn, nz_settle = look->nz_settle;
	const double life = T.life(dc);
	const double trail_blend = look->blend;
	// the cross-fade at a joint is at most this many tube radii: each tube's thin core runs on along its own axis through
	// the cross-fade, so on a fast object (long segments, a thin tube) a cross-fade of half a segment stuck out of every
	// bend as a thin line tens of metres long, ahead and behind (the project lead 2026-12-17: "the spike runs along the
	// full length of the missile tangentially, going in front and behind")
	const double joint_max_r = look->joint_max_r;
	// the aircraft's own stretch and flame: while it reports; when its packets stop, they fade out over 0.5 .. 1 s
	const double head_k = (!T.ended && T.head_t > -1e8) ? std::clamp(2.0 * (1.0 - (now - T.head_t)), 0.0, 1.0) : 0.0;
	const bool head_live = head_k > 0;
	auto fade = [&](double since, bool kill = false, uint64_t n = 0) {   // holds its body for the first ~35 % of its life, then thins away smoothly
		if (!kill) {
			const double u = std::clamp((since / life - 0.35) / 0.65, 0.0, 1.0);
			return since > life ? 0.0 : 1.0 - u * u * (3.0 - 2.0 * u);
		}
		// a wreck's smoke thins as it spreads (dens_of), and each stretch of it dissolves at its own time, gradually:
		// never one edge sweeping the trail away oldest first (the project lead 2026-12-17: "the smoke doesn't thin with
		// age - it just kind of vanishes from oldest to newest")
		const double lf = life * kill_life_of(n, dc);
		// (the project lead 2026-12-17: "some trails dissipate way too quickly and others stay too long ... at least 60s
		// or more of smoke, but ... thin and dissipate with size": its spreading thins it (dens_of); this only takes the
		// last of it away, over the final kill_fade_last of its life)
		const double u = std::clamp((since / lf - (1.0 - dc.kill_fade_last)) / std::max(dc.kill_fade_last, 1e-3), 0.0, 1.0);
		return since > lf ? 0.0 : 1.0 - u * u * (3.0 - 2.0 * u);
	};
	// how long a stretch of its kill smoke burns (fire trail, lit soot): a debris piece's burns out (LiveTrail::fire_end_s)
	double fire_s = dc.kill_fire_s;
	if (T.fire_end_s == 0) fire_s = 0;   // (a wreck with no fuel: no fire trail at all)
	else if (T.fire_end_s > 0) {
		const double age = std::max(0.0, now - std::max(T.t_start, T.ign_t)), tau = std::max(T.fire_tau_s, 1e-3);
		fire_s *= std::max(0.0, 1.0 - std::log1p(std::max(age, 0.0) / tau) / std::log1p(std::max(T.fire_end_s, 1e-3) / tau));
	}
	// the same smoke spread over a wider tube: optical depth across it stays ~ density at its start
	// (lumps: smooth value noise along the samples, -1 .. 1; salt picks an independent one)
	auto lump1 = [&](uint64_t n, uint64_t salt, double every) {
		if (every <= 0) return 0.0;
		const double x = double(n) / every;
		const double f = std::floor(x), t = x - f;
		auto hv = [&](uint64_t k) { return double(trail_hash((k + salt) * 0x9E3779B97F4A7C15ull ^ T.seed) >> 11) / double(1ull << 53) * 2.0 - 1.0; };
		const double u = t * t * (3.0 - 2.0 * t);
		return hv(uint64_t(f)) * (1.0 - u) + hv(uint64_t(f) + 1) * u;
	};	// (long swells, and short sharp ones on top: -1 .. 1 roughly)
	auto lump = [&](uint64_t n, uint64_t salt) {
		const double a = lump1(n, salt, dc.lump_samples), b = lump1(n, salt * 7 + 3, dc.lump_short_samples);
		return dc.lump_short_samples > 0 ? 0.6 * a + 0.7 * b : a;
	};

	// (the wind: its smoke fades as if older)
	auto wind_age = [&](const TrailSample& q, double since) { return dc.wfade_ref > 0 && !q.kill ? since * std::min(1.0 + len(q.wind) / dc.wfade_ref, dc.wfade_max) : since; };
	const bool phys = (T.missile && dc.plume.on) || (T.any_kill && dc.fire.on && T.pl_now.ok());   // (plume.hpp: its smoke spread over its width, nothing else)
	// each sample's physics, worked out once a frame at its own age (its place, width and density each used to solve it again, two
	// or three times over, for every tube it ends)
	struct Once { bool have = false, sw = false; PlumeNow n; PlumeEddy e; V3 pos; double rad = 0; };
	std::vector<Once> memo(phys ? Ts.n : 0);
	const uint64_t n_first = Ts[0].n;
	auto once_of = [&](const TrailSample& q) -> Once* { const size_t i = size_t(q.n - n_first); return i < memo.size() && &Ts[i] == &q ? &memo[i] : nullptr; };
	const double bkeep = 1.0 / (BILLOW_S * BILLOW_S * std::max(billow_keeps(T.missile ? P.nz : soot_noise(P.nz)), 0.05));   // (the surface's lumps cut smoke away: made up for)
	const bool billowing = phys && nz_on && (T.missile ? P.nz.b_carve : P.nz.s_carve) > 0;
	// how long a stretch of it burns: the fire's time, or till it lies a flame's length behind the wreck - that goes by the fire's
	// size, and only gently by how fast it falls (the project lead 2026-12-20: "the main lick of flame is too long down the smoke ... a
	// tesselated string being pulled along"; "should still stretch with airspeed, just not at the magnitude it does now")
	auto burn_of = [&](const TrailSample& q) { return by_physics(q, dc) && dc.fire.flame_w > 0 ? std::min(fire_s, dc.fire.flame_w * 2.0 * q.pl.r0 * std::pow(std::max(q.pl.V, 1.0) / 100.0, dc.fire.flame_v) / std::max(q.pl.V, 1.0)) : fire_s; };
	auto dens_of0 = [&](const TrailSample& q, double since, double r) {
		if (by_physics(q, dc) && q.kill) {
			// (none from before its fire caught, building up as it spreads, none once it has burnt out; none yet in the flames,
			// where the soot still burns; the last of it taken away from fade_from of its life on)
			const double ff = dc.fire.p.fade_from;
			const double build = (T.build_s > 0 ? smooth01(0.0, T.build_s, q.t - T.ign_t) : (q.t >= T.ign_t ? 1.0 : 0.0)) *
			                     (T.smoke_end_t < 1e29 ? 1.0 - smooth01(T.smoke_end_t, T.smoke_end_t + T.smoke_out_s, q.t) : 1.0);
			const double fb = burn_of(q), soot = fb > 1e-3 ? 0.04 + 0.96 * smooth01(0.4 * fb, 1.3 * fb, since) : 1.0;
			if (T.r_cap > 0) r = std::max(r, plume_radius(q.pl, dc.fire.p, since));   // (a piece's, drawn no wider than r_cap, keeps thinning)
			return since > life ? 0.0 : q.pl.sig / (3.14159265358979 * r * r) * build * soot * (1.0 - smooth01(ff, 1.0, since / life));
		}
		if (by_physics(q, dc)) {
			const double u = std::clamp((since / life - dc.plume.fade_from) / (1.0 - dc.plume.fade_from), 0.0, 1.0);
			// what is blown into the ground under the launcher is the launch cloud's
			double air = 1.0;
			if (q.gy > -1e29) { const V3 bd = len(q.fwd) > 0.5 ? q.fwd : norm(q.v); const Once* o = once_of(q); const double down = bd.y * (o && o->have ? o->n.back : plume_now(q.pl, dc.plume, since).back); if (down > 1e-3) air = std::clamp((q.p.y - q.gy) / down, 0.0, 1.0); }
			return since > life ? 0.0 : plume_shows(q.pl, dc.plume, since) * q.pl.sig / (3.14159265358979 * r * r) * air * air * (1.0 - u * u * (3.0 - 2.0 * u)) * T.handoff_k(q.t) *
			       (1.0 - core_w(q) * (1.0 - std::exp(-2.0794 * since / core_8x)));
		}
		const double vr = std::max(len(q.v - q.wind), 1.0);
		const double sp = q.kill ? std::clamp(dc.ref_speed / vr, dc.kill_sp_lo, dc.kill_sp_hi) : std::clamp(dc.ref_speed / vr, dc.sp_lo, dc.sp_hi);
		const double q0 = sample_r0(T, q.kill, dc);
		// a wreck's soot thins only as (q0 / r)^kill_thin, not with the square of its spread (the project lead 2026-12-17:
		// "much less dense than the DCS smoke sprites" - spread to 28 starting radii, the square left it ~800x thinner:
		// see-through, tinted blue by the sky behind it)
		// (narrow at the wreck: at most twice as dense). Past kill_thin_from starting radii it thins as real smoke does,
		// with its area: the same soot spread over more air - how it fades out as it spreads
		double thin = (q0 / r) * (q0 / r);
		if (q.kill) {
			// the biggest plumes too ("the largest smoke plumes are still too dense over time"): past thin_from_m they
			// thin with their area whatever they started as
			r = std::max(r, q0 + dc.kill_diffuse * since);   // it keeps spreading into the air past its drawn size (max_m)
			const double r1 = std::max(std::min(dc.kill_thin_from * q0, dc.kill_thin_from_m), q0);
			thin = r <= r1 ? std::min(std::pow(q0 / r, dc.kill_thin), 2.0) : std::pow(q0 / r1, dc.kill_thin) * std::pow(r1 / r, dc.kill_far_exp);
		}
		const double build = (q.kill ? (T.build_s > 0 ? smooth01(0.0, T.build_s, q.t - T.ign_t) : (q.t >= T.ign_t ? 1.0 : 0.0)) : 1.0) *
		                     (T.smoke_end_t < 1e29 ? 1.0 - smooth01(T.smoke_end_t, T.smoke_end_t + T.smoke_out_s, q.t) : 1.0);
		// where it still burns (the fire trail's first fire_s), it is flame, not soot: the soot builds up as it leaves the
		// fire (the project lead 2026-12-18: "a wedge shaped core of smoke, surrounded by fire" - the smoke started at full
		// soot inside its own flame)
		const double soot = (q.kill && fire_s > 1e-3) ? 0.12 + 0.88 * smooth01(0.35 * fire_s, 1.1 * fire_s, since) : 1.0;
		return dc.density * (q.kill ? dc.kill_dens * T.dens_x : q.op) * (0.3 + 0.7 * q.sev) * sp * thin * fade(wind_age(q, since), q.kill, q.n) * build * soot * T.handoff_k(q.t) / std::max(q0, 0.2) *
		       (1.0 - core_w(q) * (1.0 - std::exp(-2.0794 * wind_age(q, since) / core_8x)));   // (the launch core: dissipating, 1/8 over decay_8x_s)
	};
	auto dens_of = [&](const TrailSample& q, double since, double r) { return dens_of0(q, since, r) * (by_physics(q, dc) || q.kill ? 1.0 : 1.0 + dc.lump_dens * lump(q.n, 77)); };
	// a wreck's old smoke is drawn in pairs (FireCfg merge_s). How far the sample in the middle of a pair has eased onto the
	// straight line between its neighbours: all the way when it goes, so nothing jumps (0: not a middle one, or not yet)
	const uint64_t n_front = Ts[0].n;
	auto eased = [&](const TrailSample& q, const TrailSample*& a, const TrailSample*& b) {
		if (!q.kill || !(q.n & 1) || dc.fire.merge_s <= 0 || q.n <= n_front) return 0.0;
		const size_t i = size_t(q.n - n_front);
		if (i + 1 >= Ts.n || &Ts[i] != &q) return 0.0;
		a = &Ts[i - 1]; b = &Ts[i + 1];
		if (!by_physics(q, dc) || !by_physics(*a, dc) || !by_physics(*b, dc)) return 0.0;
		return smooth01(dc.fire.merge_s - 6.0, dc.fire.merge_s, now - b->t);
	};
	auto swell_of = [&](const TrailSample& q, const PlumeCfg& pc, double r) { return plume_eddy(q.pl, pc, r, T.seed).swell; };
	// own: at its own age now, from its memo (once_of)
	auto rad_of = [&](const TrailSample& q, double since, const Once* own = nullptr) {
		if (by_physics(q, dc)) {
			const PlumeCfg& pc = air_of(q, dc);
			double r = own ? own->n.r : plume_radius(q.pl, pc, since);
			if (q.whirl > 0) {   // blown about from above: mixed wider by it, and what the ground stopped spread out over it
				const double h = std::max(q.p.y - q.gy, 0.0), stopped = q.gy > -1e29 ? std::max(-q.blown.y - h, 0.0) : 0.0;
				r = r * (1.0 + 0.09 * std::min(q.whirl, 8.0)) + 0.1 * len(q.blown) + 0.25 * stopped;
			}
			const double wk = 1.0 + 0.32 * std::min(q.whirl, 8.0);   // (its billows: bulging the more it is turned over)
			double sw = (own && q.whirl <= 0 ? own->e.swell : swell_of(q, pc, r)) * wk;
			const TrailSample *a = nullptr, *b = nullptr;
			if (const double k = eased(q, a, b); k > 0) sw += (0.5 * (swell_of(*a, pc, r) + swell_of(*b, pc, r)) - sw) * k;
			r *= std::exp(sw);
			return q.kill && T.r_cap > 0 ? std::min(r, T.r_cap) : r;
		}
		if (q.rise > 0) return std::min(0.7 * q.rtau + PLUME_SPREAD * plume_z(q.rise, q.rtau, since), dc.kill_max_m);   // (the plume, widening as it rises)
		if (q.kill) { const double r = trail_radius(sample_r0(T, q.kill, dc), since, dc, sample_grow(T, q.kill, dc), q.kill); return T.r_cap > 0 ? std::min(r, T.r_cap) : r; }
		const double gx = dc.lump_grow > 0 ? std::exp2(dc.lump_grow * lump(q.n, 41)) : 1.0;   // (its own rate of growth)
		double sw = (T.missile && dc.swell_speed > 0) ? std::clamp(1.0 - len(q.v - q.wind) / dc.swell_speed, dc.swell_min, 1.0) : 1.0;   // (DamageCfg swell_speed)
		if (dc.swell_late_s > 0) { const double u = std::max(since, 0.0) / dc.swell_late_s; sw += (1.0 - sw) * (1.0 - std::exp(-u * u)); }   // (the rest of it, later)
		return trail_radius(sample_r0(T, q.kill, dc), since, dc, sample_grow(T, q.kill, dc) * gx, q.kill, sw) * std::exp(dc.lump_size * lump(q.n, 13)) +
		       core_w(q) * core_grow * since;   // (the launch core: still expanding)
	};	// lumps pushed sideways too (the project lead 2026-12-18: "make it look less like it's just the width of the lumps
	// but also their direction"): each stretch's centre off the line by lump_side x its radius, in a direction turning
	// smoothly along the trail, square to its flight
	auto pos_of1 = [&](const TrailSample& q, Once* keep = nullptr) {
		PlumeNow n;
		V3 p = trail_pos(q, now, dc, &n);
		if (by_physics(q, dc)) {   // bent by its own eddies, across its length more than along it
			const PlumeCfg& pc = air_of(q, dc);
			const double r = n.r;
			const PlumeEddy e = plume_eddy(q.pl, pc, r, T.seed);
			if (keep) { keep->n = n; keep->e = e; }
			V3 o = e.off;
			const V3 f = push_dir(q);
			o = o - f * (0.7 * dot(o, f));
			p = p + o * ((r - q.pl.r0) * (1.0 + 0.15 * std::min(q.whirl, 8.0)));
			if (p.y < q.gy + 1.0) p.y = q.gy + 1.0;
			return p;
		}
		if (q.kill || dc.lump_side <= 0) return p;
		V3 sd(lump(q.n, 101), lump(q.n, 211), lump(q.n, 307));
		const double vs = len(q.v);
		if (vs > 1e-3) { const V3 f = q.v * (1.0 / vs); sd = sd - f * dot(sd, f); }
		return p + sd * (dc.lump_side * rad_of(q, std::max(now - q.t, 0.0)));
	};
	// (each sample's place worked out once: its tubes and puffs ask for it up to six times)
	auto pos_of = [&](const TrailSample& q) {
		Once* O = once_of(q);
		if (!O) return pos_of1(q);
		if (!O->have) {
			O->pos = pos_of1(q, O);
			const TrailSample *a = nullptr, *b = nullptr;
			if (const double k = eased(q, a, b); k > 0) {
				const double f = (q.pl.arc - a->pl.arc) / std::max(b->pl.arc - a->pl.arc, 1e-6);
				const V3 pa = pos_of1(*a), pb = pos_of1(*b);
				O->pos = O->pos + (pa + (pb - pa) * f - O->pos) * k;
			}
			O->have = true;
			if (by_physics(q, dc)) O->rad = rad_of(q, std::max(now - q.t, 0.0), O);
		}
		return O->pos;
	};
	// a stretch's width: its two ends' at their own ages (the same, to second order, as both at its middle's)
	auto rad_mid = [&](const TrailSample& a, const TrailSample& b, double since) {
		if (by_physics(a, dc) && by_physics(b, dc)) if (const Once *A = once_of(a), *B = once_of(b); A && B) { pos_of(a); pos_of(b); return 0.5 * (A->rad + B->rad); }
		return 0.5 * (rad_of(a, since) + rad_of(b, since));
	};

	auto albedo = [&](double sev, double fire, double since, bool kill = false) {
		if (kill) {   // a burning wreck's fuel: black soot, barely greying
			const double g = dc.grey_s > 0 ? std::min(1.0, since / dc.grey_s) * dc.grey_max * dc.kill_grey : 0.0;
			return dc.kill_alb * (1.0 - g) + dc.alb_light * g;
		}
		const double dark = std::clamp(0.25 + 0.75 * sev * sev + 0.3 * fire, 0.0, 1.0);
		V3 a = dc.alb_light * (1.0 - dark) + dc.alb_heavy * dark;
		const double g = dc.grey_s > 0 ? std::min(1.0, since / dc.grey_s) * dc.grey_max : 0.0;
		return a * (1.0 - g) + dc.alb_light * g;   // soot greys with age
	};
	const double puffy = dc.puffs_every > 0 ? std::max(dc.puff_share, dc.billow_s > 0 ? dc.puff_share_old : 0.0) : 0.0;
	// (how much billowing: smoke shed `since` s ago; a wreck's its own)
	auto billow_k = [&](double since) { return dc.billow_s > 0 ? smooth01(0.0, dc.billow_s, since) : 0.0; };
	// (a missile trail by its physics: none - one body of smoke with its own lumps, tube_billow; as shapes of their own on top
	// of it they read as "a rolling tube, with puffs in it" - the project lead 2026-12-20)
	auto puffy_of = [&](bool kill, double since = 0.0) {
		if (dc.puffs_every <= 0 || (billowing && (T.missile || kill))) return 0.0;   // (smoke laid before a kill keeps its puffs)
		if (kill) return dc.kill_puff_share;
		return dc.puff_share + (dc.puff_share_old - dc.puff_share) * billow_k(since);
	};
	// how much of a puff's share it keeps at its size on the screen (1 = all; 0 = all handed to the tube): DamageCfg puff_px_*
	auto puff_keep = [&](const V3& c, double r) {
		if (ts.px <= 0 || dc.puff_px_hi <= 0) return 1.0;
		return smooth01(dc.puff_px_lo, dc.puff_px_hi, r / (std::max(len(c - ts.cam), 1.0) * ts.px));
	};
	// a tube's share: its own, plus what the puffs round it handed back
	// (by its physics: exactly what the puffs do not carry - the two together are the smoke the motor made)
	auto tube_share = [&](double p, double keep) { return phys ? 1.0 - p * keep : 1.0 - 0.5 * p + p * (1.0 - keep); };
	const size_t NO_TUBE = size_t(-1);
	size_t prev = NO_TUBE;
	auto join = [&]() {
		const size_t cur = P.tubes.size() - 1;
		if (prev != NO_TUBE && trail_blend > 0) {
			Tube& A = P.tubes[prev]; Tube& B = P.tubes[cur];
			A.jb = B.ja = std::min(trail_blend * std::min(len(A.b - A.a), len(B.b - B.a)), joint_max_r * std::min(A.s, B.s));
		}
		prev = cur;
	};
	// a tube's bulges in the smoke's own coordinates (the project lead 2026-12-17/18: "a very visible texture to the
	// tube", "individual textures expanding tangentially along the length"): along the trail, the samples' places
	// (au, fixed when laid) - a bulge rides with the smoke it was born in; across it, the distance from the axis in the
	// tube's CURRENT radii - it swells with the gas. nk: noise units per radius; no: (the along coordinate at a, at b,
	// a cross offset) - impacts_sim.hpp tube_erosion reads them so
	auto bulges = [&](const TrailSample& qa, const TrailSample& qb) {
		if (!nz_on || dc.bulge_radii <= 0 || P.tubes.empty()) return;
		Tube& Tb = P.tubes.back();
		if (billowing && by_physics(qa, dc) && by_physics(qb, dc)) {   // (tube_billow: lumps a little over a radius across, as long as they are wide)
			Tb.s *= BILLOW_S; Tb.rho *= bkeep;
			Tb.lit = ts.on() ? std::clamp(ts.at((Tb.a + Tb.b) * 0.5).first, 0.0, 1.0) : std::clamp(sun_shade, 0.0, 1.0);
			Tb.nk = P.nz.b_nk;
			const PlumeCfg& pc = air_of(qb, dc);
			const double whirl = 0.5 * (std::min(qa.whirl, 8.0) + std::min(qb.whirl, 8.0)) * 0.3;
			auto au_of = [&](const TrailSample& q) {   // (its place in the texture eased as its place in the world)
				const TrailSample *a = nullptr, *b = nullptr;
				const double k = eased(q, a, b);
				return k > 0 ? q.pl.au + (a->pl.au + (b->pl.au - a->pl.au) * (q.pl.arc - a->pl.arc) / std::max(b->pl.arc - a->pl.arc, 1e-6) - q.pl.au) * k : q.pl.au;
			};
			auto place_of = [&](const TrailSample& q) {
				const TrailSample *a = nullptr, *b = nullptr;
				const double k = eased(q, a, b);
				return k > 0 ? q.pl.at + (a->pl.at + (b->pl.at - a->pl.at) * ((q.pl.arc - a->pl.arc) / std::max(b->pl.arc - a->pl.arc, 1e-6)) - q.pl.at) * k : q.pl.at;
			};
			const double so = double(T.seed % 997) * 3.1, ua = au_of(qa) * Tb.nk + so, ub = au_of(qb) * Tb.nk + so, base = 8192.0 * std::floor(ua / 8192.0);
			Tb.no = V3(ua - base, ub - base, 0);   // (z: how far its eddies have wound it - tube_billow)
			// how much wider it is now than the width its places along it were counted in
			const double age = std::max(now - 0.5 * (qa.t + qb.t), 0.0);
			const Once *A = once_of(qa), *B = once_of(qb);
			const double w0 = A && B && A->have && B->have ? 0.5 * (A->n.r + B->n.r) : plume_radius(qb.pl, pc, age);
			const double wide = qb.kill && T.r_cap > 0 ? std::min(w0, T.r_cap) : w0;
			Tb.lvl = std::log2(std::max(wide / std::max(plume_r2(qb.pl, pc), 1e-3), 1e-2));
			if (!qa.kill && P.nz.b_spin > 0) {   // a missile's: its texture in the air too, wound by its own eddies as it widens and by the blast from above
				Tb.air = true; Tb.lvl = whirl + P.nz.b_spin * std::clamp(Tb.lvl / 3.0 + 0.35, 0.0, 1.0);
				Tb.no = (place_of(qa) + place_of(qb) - (Tb.b - Tb.a)) * 0.5;   // (true at its middle: what it has stretched or been squeezed since, shared by its ends)
			}
			// a wreck's soot: 1 + how far it has come apart (tube_billow) - the mixing goes on as it spreads, strands and gaps
			// growing out of an even cloud
			if (qa.kill) {
				// where it is in the air: its stretches all read the one field there (tube_billow)
				Tb.soot = true; Tb.lvl = std::clamp(Tb.lvl / 3.0 + 0.35, 0.0, 1.0);
				Tb.no = (place_of(qa) + place_of(qb) - (Tb.b - Tb.a)) * 0.5;   // (true at its middle: what it has stretched or been squeezed since, shared by its ends)
			}
			return;
		}
		Tb.nk = 16.0 / dc.bulge_radii;
		const double seed_off = double(T.seed % 997) * 3.1;
		double ua = qa.au * Tb.nk / dc.bulge_along_stretch + seed_off, ub = qb.au * Tb.nk / dc.bulge_along_stretch + seed_off;
		const double base = 8192.0 * std::floor(ua / 8192.0);   // (kept small for the GPU's floats, both ends alike)
		// no.z: its roll angle - a phase of its own, turning with the smoke's age, slowing as it ages
		const double age = std::max(now - qa.t, 0.0);
		const double spin = dc.bulge_spin * dc.bulge_spin_slow_s * 2.0 * (std::sqrt(1.0 + age / dc.bulge_spin_slow_s) - 1.0);
		const double phase = double(trail_hash(qa.n * 0x9E3779B97F4A7C15ull ^ T.seed) % 6283) / 1000.0;
		Tb.no = V3(ua - base, ub - base, std::fmod(phase + spin, 6283.0));
	};
	// by its physics, young smoke cut up finely, each piece as old as its place: it crosses the flame in a few hundredths of a
	// second, widening from the nozzle to the flame's own width (from sample q to b, laid at pb0 at time t1; K pieces, finer
	// towards b with pw > 1; fk: its strength)
	auto fine = [&](const TrailSample& q, const TrailSample& b0, const V3& pb0, double t1, int K, double pw, double fk) {
		if (len(pb0 - q.p) < 0.05) return;
		TrailSample a = q;
		V3 pa = pos_of(q);
		for (int k = 1; k <= K; k++) {
			const double f = 1.0 - std::pow(1.0 - double(k) / K, pw), da = len(pb0 - q.p) * f;
			TrailSample b = b0;
			b.t = q.t + (t1 - q.t) * f;
			b.p = q.p + (pb0 - q.p) * f; b.v = q.v + (b0.v - q.v) * f;
			if (len(q.fwd) > 0.5 && len(b0.fwd) > 0.5) b.fwd = norm(q.fwd * (1.0 - f) + b0.fwd * f);
			b.pl.at = q.pl.at + (b0.pl.at - q.pl.at) * f;
			b.blown = q.blown + (b0.blown - q.blown) * f; b.whirl = q.whirl + (b0.whirl - q.whirl) * f;
			b.pl.arc = q.pl.arc + da; b.pl.au = q.pl.au + da / plume_r2(b0.pl, air_of(b0, dc));
			for (int e = 0; e < AIR_EDDIES; e++) b.pl.air[e] = q.pl.air[e] * (1.0 - f) + b0.pl.air[e] * f;
			const V3 pb = k == K && &b0 != &q && b0.n != 0 ? pos_of(b0) : pos_of1(b);
			const double s2 = std::max(now - 0.5 * (a.t + b.t), 0.0), rk = 0.5 * (rad_of(a, s2) + rad_of(b, s2));
			const double dk = 0.5 * (dens_of(a, s2, rk) + dens_of(b, s2, rk)) * tube_share(puffy_of(q.kill, s2), puff_keep(pb, rk)) * fk;
			if (dk * rk >= 5e-4 && len(pb - pa) > 1e-3) {
				P.tubes.push_back({pa, pb, rk, dk, by_physics(b, dc) && b.kill ? soot_lit(pb, s2) : Lat(pb).lit(b.alb.x >= 0 && !b.kill ? b.alb : albedo(b.sev, 0, s2, b.kill)), V3()});
				bulges(a, b);
				join();
			} else prev = NO_TUBE;
			a = b; pa = pb;
		}
	};
	// the tubes: sample to sample, old smoke in pairs and fours (always the same ones, by sample number)
	// and by its physics, samples closer together than can be seen, as one: LOD_PX pixels, or LOD_R of the smoke's own radius
	// (its smallest eddies are ~2 radii long: what a stretch that short bends is a hundredth of its width). The same ones always,
	// by sample number; nothing is worked out for the samples between
	constexpr double LOD_PX = 1.25, LOD_R = 0.35;
	const size_t ns = Ts.n;
	const bool lod = phys && ts.px > 0;
	// (not at the launcher, where the blast and the ground change it from metre to metre)
	auto at_site = [&](const TrailSample& q, double reach) { return !q.kill && (core_w(q) > 0 || len(q.blown) > 0.15 * reach); };
	auto pixel_at = [&](const TrailSample& q) { return std::max(len(q.p + q.wind * std::max(now - q.t, 0.0) - ts.cam), 1.0) * ts.px; };   // (m)
	for (size_t i = 0; i + 1 < ns;) {
		size_t m = 1;
		if (lod && !(Ts[i].n & 1) && i + 2 < ns && by_physics(Ts[i], dc)) {
			const TrailSample& q = Ts[i];
			const double reach = std::max(LOD_PX * pixel_at(q), LOD_R * plume_radius(q.pl, air_of(q, dc), now - q.t));
			if (!at_site(q, reach))
			for (size_t mm = 2; mm <= 32 && !(q.n % mm) && i + mm < ns; mm *= 2) {
				const TrailSample& e = Ts[i + mm];
				if (!by_physics(e, dc) || e.kill != q.kill || e.pl.arc - q.pl.arc > reach) break;
				m = mm;
			}
		}
		for (size_t mm = 4; mm > 1; mm /= 2) {
			if (mm <= m || Ts[i].n % mm || i + mm >= ns) continue;
			const double at = phys && !T.missile ? (mm == 2 ? dc.fire.merge_s : 0.0) : mm == 4 ? dc.merge4 : dc.merge2;
			if (at > 0 && now - Ts[i + mm].t > at) { m = mm; break; }
		}
		const TrailSample &q0 = Ts[i], &q1 = Ts[i + m];
		i += m;
		const double since = now - 0.5 * (q0.t + q1.t);
		if (since > life || since < 0) { prev = NO_TUBE; continue; }
		if (phys && m == 1 && q0.pl.ok() && q1.pl.ok() && now - q1.t < (q1.kill ? 0.5 : 6.0 * dc.plume.flame_s)) {
			const int K = q1.kill ? 2 : 4, Kl = lod ? std::clamp(int(std::ceil(2.0 * (q1.pl.arc - q0.pl.arc) / pixel_at(q1))), 1, K) : K;   // (no finer than half a pixel)
			if (Kl > 1) { fine(q0, q1, q1.p, q1.t, Kl, 1.0, 1.0); continue; }
		}
		const double r = rad_mid(q0, q1, since);
		double dens = 0.5 * (dens_of(q0, since, r) + dens_of(q1, since, r)) * tube_share(puffy_of(q0.kill && q1.kill, since), puff_keep((pos_of(q0) + pos_of(q1)) * 0.5, r));
		// (a wreck's, bent by its eddies, sheared by the wind or squeezed up in its wake: the same soot over the length it has now)
		if (q0.kill && q1.kill && by_physics(q0, dc) && by_physics(q1, dc)) dens *= std::clamp((q1.pl.arc - q0.pl.arc) / std::max(len(pos_of(q1) - pos_of(q0)), 1e-3), 0.2, 1.4);
		if (dens * r < 5e-4) { prev = NO_TUBE; continue; }
		const double fire = std::max(q0.fire, q1.fire);
		const bool kq = q0.kill && q1.kill;
		V3 em = (fire > 0 && since < 0.4 && !kq) ? HOT * (dc.fire_lit * dens * (1.0 - since / 0.4)) : V3();
		P.tubes.push_back({pos_of(q0), pos_of(q1), r, dens, kq && by_physics(q0, dc) ? soot_lit(q0.p, since) : Lat(q0.p).lit(q0.alb.x >= 0 && !kq ? q0.alb : albedo(0.5 * (q0.sev + q1.sev), fire, since, kq)), em});
		bulges(q0, q1);
		join();
	}
	// the newest stretch: from the last sample up to the aircraft (a fresh trail starts at its emitter, never a gap)
	if (head_live) {
		const TrailSample& q = Ts[Ts.n - 1];
		const V3 h = head_pos(T, now, dc);
		const double since = std::max(now - q.t, 0.0) * 0.5;
		TrailSample hq{T.head_t, T.head_p, T.head_v, T.head_wind, T.head_sev, T.head_fire, 0, T.head_kill, T.carry, T.op_now, T.alb_now};
		hq.fwd = T.head_f;
		if (phys) { hq.pl = T.pl_now; hq.pl.arc = q.pl.arc + len(T.head_p - q.p); hq.pl.at = q.pl.at + (h - q.p) - q.wind * std::max(now - q.t, 0.0); hq.pl.seg = q.pl.seg; hq.gy = q.gy; }
		const double r = rad_of(hq, since);
		const double dens = dens_of(hq, since, r) * tube_share(puffy_of(T.head_kill), puff_keep(h, r)) * head_k;
		if (phys && hq.pl.ok() && q.pl.ok()) {
			fine(q, hq, h, std::max(now, q.t + 1e-4), T.head_kill ? 3 : 8, 1.5, head_k);
		} else if (len(h - pos_of(q)) > 0.05 && dens * r >= 5e-4) {
			const V3 em = (T.head_fire > 0 && !T.head_kill) ? HOT * (dc.fire_lit * dens) : V3();
			P.tubes.push_back({pos_of(q), h, r, dens, T.head_kill && phys ? soot_lit(h, 0) : Lat(h).lit(T.alb_now.x >= 0 && !T.head_kill ? T.alb_now : albedo(T.head_sev, T.head_fire, 0, T.head_kill)), em});
			{ TrailSample hb = hq; hb.au = q.au + len(T.head_p - q.p) / std::max(sample_r0(T, T.head_kill, dc), 0.05); bulges(q, hb); }
			join();
		}
	}
	// billowing puffs along it: one every puffs_every samples, each a little bigger than the trail and stretched along
	// it, with the burst clouds' billow noise and lighting (lit by the renderer, by their stable slot = sample number)
	if (dc.puffs_every > 0 && puffy > 0 && !(billowing && T.missile)) {
		for (size_t i = 0; i < ns; i++) {
			const TrailSample& q = Ts[i];
			if (billowing && by_physics(q, dc)) continue;
			if (!q.kill && q.n % uint64_t(dc.puffs_every)) continue;   // (a wreck's: one per stretch)
			const double since = now - q.t;
			if (since > life || since < 0) continue;
			const double r = rad_of(q, since);
			const uint64_t h = trail_hash(q.n * 0x9E3779B97F4A7C15ull ^ T.seed);
			const double u1 = (h & 0xFFFF) / 65535.0, u2 = ((h >> 16) & 0xFFFF) / 65535.0, u3 = ((h >> 32) & 0xFFFF) / 65535.0;
			const double sz = (dc.puff_lo + (dc.puff_hi - dc.puff_lo) * u1) * (q.kill ? 0.75 + (dc.kill_puff_x - 0.75) * u1 * u2 : 1.0 + (dc.puff_grow_old - 1.0) * billow_k(since));
			const double brk = q.kill ? 0.35 + dc.kill_break * std::min(since / std::max(dc.kill_drift_s, 0.1), 1.0) : 0.35;
			const V3 off = norm(V3(u2 - 0.5, u3 - 0.5, u1 - 0.5));
			// (an aircraft's or missile's puffs anywhere across the trail, the middle too: on a ring at brk they left the old
			// smoke hollow - the project lead 2026-12-18: "the tube looks more hollow the longer it sits")
			const double u4 = double((h >> 48) & 0xFFFF) / 65535.0;
			const V3 c = pos_of(q) + off * (brk * r * (q.kill ? 1.0 : u4));
			// along the trail (to the next sample, or the previous one at the end)
			const TrailSample& qn = i + 1 < ns ? Ts[i + 1] : (i > 0 ? Ts[i - 1] : q);
			V3 ax = pos_of(qn) - pos_of(q);
			if (len(ax) < 1e-3) ax = q.v - q.wind;
			if (len(ax) < 1e-3) ax = V3(1, 0, 0);
			const V3 a2 = norm(ax);
			const V3 a0 = norm(std::fabs(a2.y) < 0.9 ? cross(a2, V3(0, 1, 0)) : cross(a2, V3(1, 0, 0)));
			const V3 a1 = cross(a2, a0);
			const double seg = std::max(len(ax) * dc.puffs_every, 0.5 * r);
			const V3 axes[3] = {a0, a1, a2};
			// along the trail at most puff_stretch_max x across: a fast object's samples lie tens of metres apart, and a puff
			// stretched over the whole gap was a needle 100+ m long and half a metre wide, out in front of the head and
			// behind it at every bend (the project lead 2026-12-17: the leading spikes - "it is OUR CODE")
			const V3 sig(r * sz, r * sz, std::clamp(0.6 * seg, r * sz, dc.puff_stretch_max * r * sz));
			// (a puff longer than the stretch it stands for shares it with its neighbours)
			const double own = phys && !q.kill ? std::min(1.0, len(ax) * dc.puffs_every / (1.7724538509 * sig.z)) : 1.0;
			const double rho = own * dens_of(q, since, r) * puffy_of(q.kill, since) * puff_keep(pos_of(q), r) * (r / std::max(sig.x, 1e-3)) * (r / std::max(sig.y, 1e-3));
			if (rho * sig.x < 5e-4) continue;
			Blob B;
			B.c = c;
			make_M(axes, sig, B.M);
			B.rho = rho;
			B.alb = q.alb.x >= 0 && !q.kill ? q.alb : albedo(q.sev, q.fire, since, q.kill);
			if (q.kill && dc.kill_alb_vary > 0) {   // burning fuel's smoke is no one flat black: each puff black to sooty brown
				const double v = ((trail_hash(h ^ 0x9E3779B97F4A7C15ull) >> 20) & 0xFFFF) / 65535.0;
				const double k = 1.0 + dc.kill_alb_vary * v * v;
				B.alb = V3(B.alb.x * k * (1.0 + 0.25 * v), B.alb.y * k, B.alb.z * k * (1.0 - 0.15 * v));
				const double m = std::max({B.alb.x, B.alb.y, B.alb.z});
				if (m > 0.11) B.alb = B.alb * (0.11 / m);   // never lighter than dark soot
				// its shade: dark core, sooty, or grey (more grey as the smoke ages)
				const double w = ((trail_hash(h ^ 0xC2B2AE3D27D4EB4Full) >> 24) & 0xFFFF) / 65535.0;
				const double grey = dc.sh_grey0 + (dc.sh_grey1 - dc.sh_grey0) * std::min(since / dc.sh_grey_age, 1.0);
				if (w < dc.sh_dark) { B.alb = B.alb * dc.sh_dark_alb; B.rho *= dc.sh_dark_dens; }
				else if (w > 1.0 - grey) {
					const double gv = dc.sh_grey_lo + (dc.sh_grey_hi - dc.sh_grey_lo) * ((1.0 - w) / std::max(grey, 1e-3));
					B.alb = V3(gv * 1.02, gv, gv * 0.97);
					B.rho *= dc.sh_grey_dens;
				}
			}
			const Light Lb = Lat(B.c);
			shade_blob(B);
			B.col = Lb.lit(B.alb);
			if (q.kill && dc.kill_depth > 0) {
				// depth across the plume (the project lead 2026-12-17: "It all looks very flat still, with only the edges of
				// the smoke trail being visible"): a puff on the plume's sunward side gets more sun, one on the far side
				// less; one on top more sky, one underneath less - a lit side and a shadowed side, not one flat tone
				const double o = std::min(brk / 0.6, 1.0);   // how far out of the middle it sits
				const double fs = std::max(0.0, 1.0 + dc.kill_depth * o * dot(off, L.sun_dir));
				const double fk = std::max(0.0, 1.0 + 0.6 * dc.kill_depth * o * off.y);
				B.col = Lb.clip(mul(B.alb, Lb.sun * (0.6 * fs) + Lb.sky * (0.9 * fk)));
			}
			B.em = (q.fire > 0 && since < 0.4 && !q.kill) ? HOT * (dc.fire_lit * rho * (1.0 - since / 0.4)) : V3();
			// a wreck's soot, lit from inside where it still burns: patchy (some puffs, each its own strength and hue),
			// flickering each on its own clock - never one smooth gradient (the project lead 2026-12-17: "way too intense
			// and looks fake. it needs to flicker in places like it's burning along the trail")
			if (q.kill && fire_s > 1e-3 && dc.kill_fire_lit > 0 && since < 2.5 * fire_s && q.t >= T.ign_t) {
				const uint64_t hf = trail_hash(h ^ 0x2545F4914F6CDD1Dull);
				const double v1 = (hf & 0xFFFF) / 65535.0, v2 = ((hf >> 16) & 0xFFFF) / 65535.0, v3 = ((hf >> 32) & 0xFFFF) / 65535.0;
				if (v1 < 0.45) {   // burning here
					const double k = 1.0 - since / (2.5 * fire_s);
					const double f1 = 3.0 + 6.0 * v2, ph = 6.2832 * v3;
					const double fl = std::max(0.0, 0.55 + 0.45 * std::sin(6.2832 * f1 * now + ph) + 0.3 * std::sin(6.2832 * 2.3 * f1 * now + 2.0 * ph));
					B.em = glow_color(0.75 + 0.25 * v2) * (dc.kill_fire_lit * (0.3 + 0.7 * v3) * k * k * fl / std::max(r * sz / 3.0, 0.5));
				}
			}
			if (nz_on) { B.seed = double(h % 4096) + (q.kill || dc.crisp_puffs ? CRISP_SEED : 0.0); B.churn = nz_churn * (q.kill ? dc.kill_churn_x : 1.0) * (nz_settle > 0 ? nz_settle * (1.0 - std::exp(-since / nz_settle)) : since); }
			B.key = uint32_t(q.n) * 7919u + uint32_t(T.seed);
			B.slot = T.slot_base + uint32_t(q.kill ? q.n : q.n / uint64_t(dc.puffs_every));   // (a wreck's come after: no clash)
			P.blobs.push_back(B);
			Blob O = B;   // its own shadow envelope
			make_M(axes, sig * 1.2, O.M);
			O.rho = rho / (1.2 * 1.2 * 1.2);
			P.occ.push_back(O);
		}
	}
	// a burning wreck's fire trail (the project lead 2026-12-17: match DCS's first): over its first kill_fire_s, clumps of
	// fire along each stretch of the kill smoke, broken up by the billow noise, white-yellow cooling to orange and red
	// as they fall behind, thickening into the soot they become
	// by its physics: tongues of flame filling the wake they burn in - a hot core and a redder sleeve, torn by the surface's
	// strands (tube_billow, T.fire) - cut finely along it, each piece as hot as its age
	const bool tongues = phys && !T.missile && nz_on && P.nz.s_fire > 0;
	if (tongues && fire_s > 1e-3 && dc.kill_fire_glow > 0) {
		const double flick = std::fmod(now * 26.0, 8192.0);
		for (size_t i = ns; i-- > 0;) {
			const TrailSample& q = Ts[i];
			if (!q.kill || !by_physics(q, dc)) break;
			const bool tail = i + 1 >= ns;
			if (tail && !head_live) continue;
			const double t1 = tail ? std::max(now, q.t + 1e-4) : Ts[i + 1].t;
			const double fb = burn_of(q);
			if (now - t1 > fb) break;
			const V3 pa = pos_of(q), pb = tail ? head_pos(T, now, dc) : pos_of(Ts[i + 1]);
			const double dist = len(pb - pa), vq = len(q.v - q.wind);
			const double lit_k = smooth01(15.0, 60.0, vq) * (T.flare_s > 0 ? smooth01(0.0, T.flare_s, q.t - T.ign_t) : (q.t >= T.ign_t ? 1.0 : 0.0));
			if (dist < 0.05 || lit_k <= 0) continue;
			const double au1 = tail ? q.pl.au + dist / std::max(plume_r2(q.pl, dc.fire.p), 1e-3) : Ts[i + 1].pl.au, r2 = std::max(plume_r2(q.pl, dc.fire.p), 1e-3);
			const int K = std::clamp(int(std::ceil((t1 - q.t) / (0.08 * fb))), 1, 14);
			for (int k = 0; k < K; k++) {
				const double f0 = double(k) / K, f1 = double(k + 1) / K, since = std::max(now - (q.t + (t1 - q.t) * 0.5 * (f0 + f1)), 0.0), a = since / fb;
				if (a >= 1) continue;
				const double rw = plume_radius(q.pl, dc.fire.p, since), hot = std::pow(1.0 - a, 1.2) * lit_k * (tail ? 1.0 - smooth01(0.2, 1.0, now - T.head_t) : 1.0);
				for (int c = 0; c < 2; c++) {   // the core, the sleeve
					Tube F{};
					F.a = pa + (pb - pa) * f0; F.b = pa + (pb - pa) * f1;
					F.s = BILLOW_S * (c == 0 ? 0.28 : 0.62) * rw * std::sqrt(std::max(1.0 - a, 0.02));   // (tapering to its tip)
					const double G = dc.kill_fire_glow * (c == 0 ? 0.36 * hot * (1.0 - 0.4 * a) : 0.22 * hot);
					F.em = glow_color(std::clamp(c == 0 ? 0.3 + 0.7 * a : 0.6 + 0.4 * a, 0.0, 1.0)) * (G / (1.7725 * F.s) * 1.6);
					// (a flame hides what is behind it, as bright as it is: light alone, laid over a blue sky, came out pink)
					F.rho = 0.55 * G / (1.7725 * F.s); F.col = V3(0.95, 0.46, 0.12) * (1.0 - 0.6 * a);
					F.fire = true; F.lit = 0; F.nk = P.nz.b_nk;
					F.lvl = std::log2(std::max(rw / r2, 0.02));
					const double so = double(T.seed % 997) * 3.1 + 400.0 * c, st = 1.8 * F.nk;   // (tongues a little longer than they are wide; the vortices curl them)
					const double ua = (q.pl.au + (au1 - q.pl.au) * f0) * st + so, ub = (q.pl.au + (au1 - q.pl.au) * f1) * st + so, base = 8192.0 * std::floor(ua / 8192.0);
					F.no = V3(ua - base, ub - base, flick + 100.0 * c);
					// it weaves and bulges as it streams back, more the farther behind (the core and the sleeve each its own way)
					auto weave = [&](double u, double ag, double* fat) {
						double g[4], g2[4], g3[4];
						const double t3 = std::fmod(now * 0.9, 1024.0) + 31.0 * c;
						gnoise_d(V3(u / 15.0 + 0.3, t3, 0.4), g); gnoise_d(V3(u / 15.0 + 40.3, t3, 7.4), g2); gnoise_d(V3(u / 11.0 + 80.3, t3 * 1.4, 3.4), g3);
						if (fat) *fat = std::exp(1.1 * g3[0]);
						return V3(g[0], 0.8 * (g[0] - g2[0]), g2[0]) * (0.75 * rw * smooth01(0.0, 0.35, ag));
					};
					double fat = 1.0;
					const double ab = std::clamp((now - (q.t + (t1 - q.t) * f0)) / fb, 0.0, 1.0), ae = std::clamp((now - (q.t + (t1 - q.t) * f1)) / fb, 0.0, 1.0);
					weave(0.5 * (ua + ub), a, &fat);
					F.a = F.a + weave(ua, ab, nullptr); F.b = F.b + weave(ub, ae, nullptr);
					F.s *= fat; F.em = F.em * (1.0 / fat); F.rho /= fat;
					F.ja = F.jb = std::min(0.5 * len(F.b - F.a), F.s);
					P.tubes.push_back(F);
				}
			}
		}
	}
	if (!tongues && fire_s > 1e-3 && dc.kill_fire_glow > 0) {
		const double rk = sample_r0(T, true, dc) * dc.kill_fire_r;
		for (size_t i = ns; i-- > 0;) {
			const TrailSample& q0 = Ts[i];
			if (!q0.kill) break;
			const double s0 = now - q0.t;
			if (s0 > fire_s) break;
			const bool tail = i + 1 >= ns;
			const V3 pa = pos_of(q0);
			V3 pb;
			if (!tail) pb = pos_of(Ts[i + 1]);
			else if (head_live) pb = head_pos(T, now, dc);
			else pb = pa;
			// (as many a second however far apart its samples lie: by the time this stretch took, the newest one's by what it will)
			const double vs = std::max(len(q0.v), 1.0), took = tail ? std::min(T.emit_s, (T.seg_m > 0 ? T.seg_m : dc.max_seg_m) / vs) : Ts[i + 1].t - q0.t;
			const int per = T.emit_s > 0 && by_physics(q0, dc) ? std::clamp(int(std::lround(dc.kill_fire_per * took / dc.emit_s)), 1, 16) : dc.kill_fire_per;
			for (int k = 0; k < per; k++) {
				const uint64_t h = trail_hash((q0.n * 16 + uint64_t(k)) * 0x9E3779B97F4A7C15ull ^ T.seed ^ 0x5bd1e995ull);
				const uint64_t h2 = trail_hash(h ^ 0xA0761D6478BD642Full);
				auto u = [&](int j) { return j < 6 ? ((h >> (j * 10)) & 0x3FF) / 1023.0 : ((h2 >> ((j - 6) * 10)) & 0x3FF) / 1023.0; };
				const double f = (k + u(0)) / per;
				const double t_b = tail ? (head_live ? T.head_t : q0.t) : Ts[i + 1].t;   // (towards the newer end: younger)
				const double since = std::max(s0 - f * std::max(t_b - q0.t, 0.0), 0.0);
				const double a = std::clamp(since / fire_s, 0.0, 1.0);
				const double hot = std::clamp(1.0 - a / 0.8, 0.0, 1.0);
				const double fade = smooth01(0.0, 0.06, since + 0.03) * (1.0 - smooth01(0.6, 1.0, a));
				if (fade <= 0) continue;
				// as big as the gap to the next one at least, stretched along the path: one flame, not a string of beads
				// (the project lead's capture 17:19: our fire came out as separate dots)
				// thinner the faster it goes (the project lead 2026-12-17: "faster wrecks get longer, thinner trails"): the
				// gap is bridged by stretching along the path, not by swelling; slow, it is barely a trail (the flames
				// engulf the airframe instead: burning_primitives)
				const double gap = len(pb - pa) / per;
				const double vq = len(q0.v - q0.wind);
				const double r = rk * (0.6 + 0.8 * u(1)) * std::clamp(std::sqrt(100.0 / std::max(vq, 1.0)), 0.45, 1.4) * (0.7 + 1.1 * a);
				double along = std::max(r * (1.3 + 0.5 * u(6)), 0.7 * gap * (0.8 + 0.4 * u(1)) * (0.7 + 1.1 * a));
				// never a needle (the project lead 2026-12-17: at a distance "the flames still look like the spike out in
				// front of the target ... as it's falling and twisting ... a rotating spike"): a long thin glowing clump
				// is all that is left of the fire far off; the gaps are bridged by the clumps' number, not their length
				along = std::min(along, dc.kill_fire_aspect * r);
				const double trail_k = smooth01(25.0, 80.0, vq) * (T.flare_s > 0 ? smooth01(0.0, T.flare_s, q0.t - T.ign_t) : (q0.t >= T.ign_t ? 1.0 : 0.0));
				if (trail_k <= 0) continue;
				const V3 jit = norm(V3(u(2) - 0.5, u(3) - 0.5, u(4) - 0.5)) * (0.35 * r);
				Blob B;
				B.c = pa + (pb - pa) * f + jit;
				const V3 a2 = len(pb - pa) > 1e-3 ? norm(pb - pa) : V3(0, 1, 0);
				// the newest stretch: nothing reaches past the burning point on the airframe (ahead of the wreck)
				if (tail) along = std::min(along, std::max(2.0 * len(pb - pa) * (1.0 - f), r));
				const V3 a0 = norm(std::fabs(a2.y) < 0.9 ? cross(a2, V3(0, 1, 0)) : cross(a2, V3(1, 0, 0))), a1 = cross(a2, a0);
				const V3 axes[3] = {a0, a1, a2};
				make_M(axes, V3(r, r * (0.75 + 0.25 * u(5)), along), B.M);
				B.rho = dc.kill_fire_dens * (0.15 + 0.85 * (1.0 - hot)) * fade * trail_k * std::min(T.dens_x, 1.0) / std::max(r, 0.5);   // (its soot by the fuel, like the smoke)
				B.alb = dc.kill_alb;
				shade_blob(B);
				B.col = Lat(B.c).lit(B.alb);
				const double hue = std::clamp(0.12 + 0.88 * a, 0.0, 1.0);   // white-yellow, then orange, red
				B.em = glow_color(hue) * (dc.kill_fire_glow * std::pow(hot, 1.3) * fade * trail_k * (0.75 + 0.5 * u(7)) / std::max(r / 3.0, 0.5));
				if (nz_on) { B.seed = double(h % 4096) + CRISP_SEED; B.churn = 1.5 * since; }
				B.key = uint32_t(q0.n) * 131u + uint32_t(k) + uint32_t(T.seed) * 7u + 5000u;
				P.blobs.push_back(B);
			}
		}
	}
	// the flame at the emitter: streaming back along the airflow (upwards when hovering), flickering
	if (head_live && T.head_fire > 0 && dc.flame_glow > 0 && !T.head_kill) {   // (a wreck's fire: wreck.hpp burning_primitives)
		const V3 vrel = T.head_v - T.head_wind;
		const double sp = len(vrel);
		const V3 dir = norm(-vrel + V3(0, 3.0, 0));
		const double ph = double(T.seed % 1000) * 0.0063;
		const double fl = 1.0 + 0.15 * std::sin(6.2832 * 11.0 * now + ph) + 0.1 * std::sin(6.2832 * 23.0 * now + 2.1 * ph) + 0.08 * std::sin(6.2832 * 3.1 * now + ph);
		const double fk = T.size * (T.head_kill ? 0.5 * dc.kill_r : 1.0);   // a destroyed aircraft's fuel burning: a bigger fire
		const double Lf = fk * (dc.flame_lo + (dc.flame_hi - dc.flame_lo) * std::clamp(sp / 150.0, 0.0, 1.0)) * (0.85 + 0.15 * fl);
		const V3 h = head_pos(T, now, dc);
		const double g = dc.flame_glow * fl * head_k;
		P.tubes.push_back({h, h + dir * (0.4 * Lf), fk * dc.flame_w * 0.6, 0, {}, WHITE * (0.8 * g)});          // the hot root
		P.tubes.push_back({h + dir * (0.1 * Lf), h + dir * Lf, fk * dc.flame_w, 0, {}, glow_color(0.5) * (0.5 * g)});   // the flame
	}
	// a missile's head (the project lead 2026-12-18, an SA-10's capture: "the hard line cutoff of the smoke at the missile.
	// make it elliptical to fit the flame of the motor and cutout that hard edge"): over head_taper.length_radii starting
	// radii behind the nozzle its smoke narrows along a quarter ellipse to tip_r of its width at the nozzle and thins to
	// nothing there - a pointed, soft start round the flame instead of a full-width wall. Shapes there are cut into
	// pieces so the taper is smooth.
	// (and once its motor is out, at the last smoke it laid: the trail tails off there too - burnt out, it ended in the same
	// full-width block, a solid tip far away)
	if (T.missile && (head_live || (!T.s.empty() && !T.burst_end))) {
		const bool on = look->taper_on;
		double L = std::max(0.1, look->taper_len * sample_r0(T, false, dc));
		// and at least min_px on the screen (the project lead 2026-12-18: "at a distance, the trail looks like a solid square
		// tip where the missile actually is" - 20 m of taper is under a pixel there, so the trail ended at full strength)
		const V3 end_p = head_live ? head_pos(T, now, dc) : pos_of(Ts[Ts.n - 1]);
		if (ts.px > 0 && look->taper_min_px > 0) L = std::max(L, look->taper_min_px * ts.px * std::max(len(end_p - ts.cam), 1.0));
		const double tip = look->taper_tip;
		const int K = look->taper_k;
		if (on && !(phys && head_live)) {   // (by its physics it starts thin, narrow and unseen in the flame)
			const V3 N = end_p;
			auto fr = [&](double u) { u = std::clamp(u, 0.0, 1.0); return tip + (1.0 - tip) * std::sqrt(std::max(0.0, 1.0 - (1.0 - u) * (1.0 - u))); };
			auto fd = [&](double u) { u = std::clamp(u, 0.0, 1.0); return u * u * (3.0 - 2.0 * u); };
			std::vector<Tube> out;
			out.reserve(P.tubes.size() + 4 * K);
			for (const auto& t : P.tubes) {
				const double da = len(t.a - N), db = len(t.b - N);
				if (std::min(da, db) >= L || t.rho <= 0) { out.push_back(t); continue; }
				const double seg = len(t.b - t.a);
				const int k = seg < 1e-3 ? 1 : K;
				for (int q = 0; q < k; q++) {
					Tube p = t;
					p.a = t.a + (t.b - t.a) * (double(q) / k);
					p.b = t.a + (t.b - t.a) * (double(q + 1) / k);
					if (t.air || t.soot) p.no = t.no + (p.a - t.a);   // (each piece its own place in the texture)
					else if (t.nk > 0) { p.no.x = t.no.x + (t.no.y - t.no.x) * q / k; p.no.y = t.no.x + (t.no.y - t.no.x) * (q + 1) / k; }
					const double u = len((p.a + p.b) * 0.5 - N) / L;
					p.s = t.s * fr(u);
					p.rho = t.rho * fd(u);
					const double jn = std::min(0.5 * seg / k, p.s);   // (the pieces cross-fade into each other)
					p.ja = q == 0 ? t.ja : jn;
					p.jb = q == k - 1 ? t.jb : jn;
					if (p.rho > 0) out.push_back(p);
				}
			}
			P.tubes.swap(out);
			for (auto& b : P.blobs) { const double u = len(b.c - N) / L; if (u < 1.0) b.rho *= fd(u); }
		}
	}
	return P;
}

// a box round everything the trail draws now (for skipping it when off screen)
// (kept for a moment: every sample's place solved every frame for this alone was a quarter of our time, and all of it with
// nothing on the screen. The older samples' box covers the next keep_s: it is taken now and at the end of that time, as each
// moves and spreads one way between; the newest samples and the head every frame)
inline void trail_bounds(const LiveTrail& T, double now, const Json& cfg, V3& lo, V3& hi)
{
	const CfgRef<DamageCfg> dc_(cfg); const DamageCfg& dc = *dc_;
	lo = V3(1e30, 1e30, 1e30); hi = V3(-1e30, -1e30, -1e30);
	auto add = [&](const V3& p, double r) {
		lo = V3(std::min(lo.x, p.x - r), std::min(lo.y, p.y - r), std::min(lo.z, p.z - r));
		hi = V3(std::max(hi.x, p.x + r), std::max(hi.y, p.y + r), std::max(hi.z, p.z + r));
	};
	// (the lumps: up to exp(lump_size x 1.3) wider, growing up to 2^(lump_grow x 1.3) as fast, pushed lump_side radii aside)
	const double lump_k = std::exp(dc.lump_size * 1.3) * std::exp2(dc.lump_grow * 1.3) * (1.0 + dc.lump_side * 1.3);
	const double km = 1.0 + 2.0 * dc.plume.eddy, kf = BILLOW_S * 3.0 * std::exp(2.0 * dc.fire.p.eddy_swell) + 2.0 * dc.fire.p.eddy;
	auto add_sample = [&](const TrailSample& q, double at) {
		if (!by_physics(q, dc)) { add(trail_pos(q, at, dc), 3.0 * dc.puff_hi * std::max(dc.kill_puff_x, dc.puff_grow_old) * trail_radius(sample_r0(T, q.kill, dc), at - q.t, dc, sample_grow(T, q.kill, dc), q.kill) * (q.kill ? 1.0 : lump_k) + 1.0); return; }
		PlumeNow n;
		const V3 p = trail_pos(q, at, dc, &n);
		if (q.kill) { add(p, kf * n.r + 1.0); return; }
		const double wh = std::min(q.whirl, 8.0), r = n.r * (1.0 + 0.09 * wh) + 0.35 * len(q.blown);   // (wider by the blast from above too: rad_of)
		add(p, (3.0 * BILLOW_S * std::exp(1.2 * dc.plume.eddy_swell * (1.0 + 0.32 * wh)) + km * (1.0 + 0.15 * wh)) * r + 1.0);
	};
	const size_t ns = T.s.size();
	LiveTrail::Box& K = T.box;
	if (ns > 24) {
		// (a burning motor's blast moves the smoke under it: looked at often, with room for what it can do meanwhile)
		const bool blast = T.missile && dc.plume.blast_m > 0 && now - T.head_t < 0.5;
		if (!(now >= K.t0 && now <= K.t1) || K.n1 < T.s.front().n || blast != K.blast) {
			const double keep_s = blast ? 0.1 : 0.5;
			K.t0 = now; K.t1 = now + keep_s; K.blast = blast; K.n1 = T.s[ns - 9].n;
			for (size_t i = 0; i + 8 < ns; i++) { add_sample(T.s[i], K.t0); add_sample(T.s[i], K.t1); }
			const double room = blast ? 20.0 : 1.0;
			K.lo = lo - V3(room, room, room); K.hi = hi + V3(room, room, room);
		}
		lo = K.lo; hi = K.hi;
		for (size_t i = size_t(K.n1 - T.s.front().n) + 1; i < ns; i++) add_sample(T.s[i], now);
	} else for (auto& q : T.s) add_sample(q, now);
	if (T.head_t > -1e8) add(head_pos(T, now, dc), T.size * (T.head_kill ? 0.5 * dc.kill_r : 1.0) * dc.flame_hi + 2.0);
	if (lo.x > hi.x) lo = hi = T.origin;
}

}  // namespace mfx
