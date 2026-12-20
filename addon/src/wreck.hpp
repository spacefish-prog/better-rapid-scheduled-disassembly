// missile_fx: a killed aircraft's fuel fireball and its burning wreck falling to the ground (the project lead
// 2026-12-17: "a flash and fireball that stays with the aircraft and envelopes it for 1-3 seconds ... violent ... random
// shapes ... affected by the relative wind, vector ... Then a volumetric smoke trail that emerges from the wreck and
// fireball and follows it into the ground as it burns ... its shape changed by calculating the way the falling airframe
// interacts with it. Performance is important." - and: "our initial flash comes from the warhead, not from the wreck").
// Pure math, no Windows/D3D: tested natively (addon/tests/test_wake.cpp).
//
// DCS takes a killed aircraft out of the mission and the export within a fraction of a second and lists no wreck (the
// probe mission, 2026-12-17: the crew came out 6-12 m from a straight extension of its track). So the hook sends one
// kill packet (MFXK1: the aircraft's last state, size, wind, and the ground along its track) and the wreck's fall is
// simulated here, deterministic per seed:
//  - the airframe: a tumbling bluff body. Gravity; drag that brings it to a terminal speed (vt, at sea level; faster
//    in thinner air); the lift it was flying on, gone over lift_decay_s; a tumble of random rate about a random axis.
//    A big aircraft breaks into 1..pieces_max more burning pieces that drift apart slowly. Each stops at the ground.
//  - the fuel fireball (no flash: the warhead's burst has it): lobes that light one after another over the first
//    ignite_s, swell fast, ride the tumbling airframe, are swept aft by the relative wind (stretched along it), boil
//    (each lobe a few churning puffs) and cool from white-yellow through orange to sooty smoke over 1..3 s, letting go of
//    the airframe as they cool. Sized by the span.
//  - the burning trail: a damage trail (damage_trail.hpp) fed from each piece every frame, from its burning wing root
//    (which tumbles with it: the smoke corkscrews), dragged along behind the airframe for carry_s (the bluff body's
//    wake) and growing as a kill's smoke grows. It stops at the ground; the column stays and fades.
#pragma once
#include "damage_trail.hpp"
#include <cstring>
#include <memory>
namespace mfx {

struct WreckCfg {
	bool on = false;
	int max_wrecks = 4;
	// a kill more than this long after the aircraft was first damaged is not drawn (the project lead 2026-12-18: a
	// damaged jet that loses control and falls out of the sky much later threw a huge column of smoke; only a hit that
	// kills it within 10 s gets our fire and break-up smoke)
	double lethal_within_s = 10.0;
	double vt_lo = 70, vt_hi = 130, lift_decay_s = 0.8, tumble_lo = 0.3, tumble_hi = 1.6;
	double piece_span = 30, piece_dv = 6, carry_s = 0.4, root = 0.22;
	int pieces_max = 2;
	// the fireball
	double fb_life_lo = 1.0, fb_life_hi = 3.0, ignite_s = 0.35, lobes = 10, r_span = 0.32, r_min = 4.0, rise_s = 0.12;
	double spread = 0.45, lag_s = 0.10, stretch_max = 3.0, glow = 6.0, density = 0.5, burn = 0.55, attach = 0.6, boil_hz = 1.2;
	// the wreck burning as it falls (after the fireball): ragged pockets of fire clinging to the airframe, each torn off
	// by the air and swept back, cooling to soot, and a new one lit in its place
	int fire_pockets = 7;
	double fire_r_span = 0.07, fire_r_min = 1.6, fire_cycle_lo = 0.8, fire_cycle_hi = 1.6, fire_swept_s = 0.12;
	double fire_glow = 2.5, fire_density = 0.6, fire_over_len = 0.45, fire_from_s = 0.6;
	double fb_sweep_len = 1.5;   // the fireball swept at most this many airframe lengths behind it
	double fire_slow_ms = 20, fire_fast_ms = 90;
	double fire_light_k = 0.25;   // how much of the fire's light the smoke round it picks up (fire_light; 0 = none)   // through the air: below slow its flames engulf it, above fast they stream aft
	// falling debris (the project lead 2026-12-17): pieces' smoke lighter than the main wreck's, their fire trail gone
	// within piece_fire_s; streamers and sparks (debris_primitives)
	double piece_smoke = 0.4, piece_fire_s = 4.5, piece_fire_tau = 0.6;
	// a broken-off piece's smoke never spreads like the main column (the project lead 2026-12-18: "thinner and more
	// transparent, and limited to how wide it can spread"): at most this radius
	double piece_smoke_max_m = 10.0;
	// a broken-off piece burns burn_lo .. hi s from the ignition, then burns out over burnout_s: shimmering, flashing,
	// reddening and shrinking (the project lead 2026-12-17: "burn for only a few seconds and then burn out. The burn
	// out should shimmer and flash and turn more red over the course of a second or 2")
	double piece_burn_lo = 3.0, piece_burn_hi = 6.0, piece_burnout_s = 1.5;
	// a broken-off piece's fire catches on its own (the project lead 2026-12-18: "the debris fires flame up simultaneously
	// as the main fire. This should be decoupled"): its own time in ignition.onset_s, at least ignite_gap_s from the main
	// wreck's
	double piece_ign_gap = 0.8;
	// streamers and sparks start shedding after_s (random per piece, lo .. hi) once its fire has caught, not with it
	double debris_after_lo = 0.8, debris_after_hi = 2.0;
	// a fireball lobe that has let go of the airframe is a parcel of burning air: it keeps the airframe's speed, slowed to
	// the wind's over drag_s (larger: carried along further)
	double fb_drag_s = 0.6;
	// fuel: below fuel_none of its tanks nothing burns; fuel_ref_kg = a full load when the tanks' size is not known
	double fuel_none = 0.03, fuel_ref_kg = 3000;
	// the crash-site fire (the project lead 2026-12-17: "Replace the post crash fire with our own effect"): where the main
	// wreck comes down with fuel to burn - a pool of fire and a column of black smoke, flaring up, burning longer the
	// more fuel it had, dying down to smoulder (config wreck.crash)
	bool crash_on = true;
	double crash_burn_lo = 60, crash_burn_hi = 240, crash_flare_s = 4, crash_decline = 0.35, crash_smoulder_s = 90;
	double crash_pool_span = 0.35, crash_pool_min = 3.0, crash_flames = 12, crash_cycle_lo = 1.0, crash_cycle_hi = 2.2;
	double crash_flame_h = 2.2, crash_glow = 7.0, crash_fire_dens = 0.6;
	double crash_emit_s = 0.5, crash_rise_ms = 7.0, crash_rise_tau = 25.0, crash_grow_ms = 0.9, crash_max_m = 120.0;
	double crash_smoke_life = 80.0, crash_smoke_dens = 1.6, crash_smoke_alb = 0.035, crash_smoulder_alb = 0.12;
	// the impact path (the project lead 2026-12-18: "make the smoke generate from the ground where the plane impacts for a
	// variable amount of time, affected by the wind ... spread along the impact path. fire on impact, and along the
	// impact path as it extends" - "it should look like fuel being spread across the impact area and igniting. mushroom
	// cloud and all that"): from where it hits, along its way over the ground, path_s of its ground speed long
	// (path_min_m .. path_max_m); a fire front runs along it, slowing (front_tau_s), lighting a fire every path_step_m
	// (at most path_points), each burning path_burn_s (the impact point: burn_s), with its own smoke from the ground.
	// The fuel's splash ignites as it goes: a rolling fireball along the path that rises into a mushroom (splash_*).
	double path_s = 1.0, path_min_m = 15, path_max_m = 300, front_tau_s = 1.2, path_step_m = 25;
	int path_points = 10;
	double path_burn_lo = 20, path_burn_hi = 90, path_smoke_x = 1.0;
	double splash_s = 6.0, splash_r_span = 0.5, splash_rise_ms = 14.0, splash_glow = 9.0, splash_density = 0.7;
	bool splash_burst = false;
	bool splash_mushroom = false;
	// the smoke as one sheet off the whole burning slick (a line plume) instead of a trail per fire; it rises until it
	// runs out of lift at a ceiling (ceiling_m + ceiling_per_m x the fire's size) and spreads out there - the mushroom
	bool line_smoke = true;
	double line_every_s = 0.6, line_ceiling_m = 120, line_ceiling_per_m = 25, line_spread_ms = 2.5;
	double day_glow = 0.3;   // the fires' glow by day (x; full at night, through twilight like the scene light)   // the hand-built mushroom (big round puffs: "a giant gumdrop" - off)   // the impact's mushroom drawn as a burst ("Crash fuel"), not by crash_primitives
	double splash_burst_kg = 60;   // its size: for a 12 m span full of fuel (x (span/12)^3 x fuel)
	// the fire catches onset_lo .. hi s after the kill, starts small and flares up over flare_s; its smoke builds up over
	// smoke_build_s (the project lead 2026-12-17: "appear anywhere from 1 to 5 seconds from the detonation ... a flare up
	// period so it appears the fire is starting and not just burning at full blast ... smoke generation needs to build up")
	double onset_lo = 1.0, onset_hi = 5.0, flare_s = 2.5, smoke_build_s = 4.0;
	bool debris_on = true;
	double st_rate = 1.2, st_tau = 6.0, st_burn_lo = 2.0, st_burn_hi = 5.0, st_dv = 14.0, st_vt_lo = 35, st_vt_hi = 60;
	double st_glow = 2.0, st_smoke = 1.2, st_smoke_s = 4.0;
	double st_head_m = 0.12, st_flame_m = 2.5, st_wisp_m = 0.08, st_wisp_grow = 0.35;
	double sp_rate = 20.0, sp_tau = 4.0, sp_st_rate = 15.0, sp_life_lo = 0.6, sp_life_hi = 1.8, sp_dv = 6.0;
	double sp_vt_lo = 8, sp_vt_hi = 18, sp_glow = 1.5, sp_shutter_s = 0.05;
	static constexpr int CFG_SLOT = 4;
	explicit WreckCfg(const Json& cfg)
	{
		const Json& w = cfg["wreck"];
		if (w.type != Json::Obj) return;
		on = w["enabled"].type == Json::Null ? true : w["enabled"].b;
		max_wrecks = std::clamp(int(w["max_wrecks"].d(max_wrecks)), 0, 32);
		lethal_within_s = std::clamp(w["lethal_within_s"].d(lethal_within_s), 0.0, 1e6);
		vt_lo = std::clamp(w["terminal_speed_ms"].lo(vt_lo), 10.0, 400.0); vt_hi = std::clamp(w["terminal_speed_ms"].hi(vt_hi), vt_lo, 400.0);
		lift_decay_s = std::clamp(w["lift_decay_s"].d(lift_decay_s), 0.01, 20.0);
		tumble_lo = std::clamp(w["tumble_rad_s"].lo(tumble_lo), 0.0, 20.0); tumble_hi = std::clamp(w["tumble_rad_s"].hi(tumble_hi), tumble_lo, 20.0);
		piece_span = std::clamp(w["pieces"]["from_span_m"].d(piece_span), 1.0, 200.0);
		pieces_max = std::clamp(int(w["pieces"]["max"].d(pieces_max)), 0, 4);
		piece_dv = std::clamp(w["pieces"]["apart_ms"].d(piece_dv), 0.0, 100.0);
		carry_s = std::clamp(w["smoke_carry_s"].d(carry_s), 0.0, 5.0);
		root = std::clamp(w["smoke_from_span"].d(root), 0.0, 1.0);
		const Json& bf = w["burning"];
		fire_pockets = std::clamp(int(bf["pockets"].d(fire_pockets)), 0, 16);
		fire_r_span = std::clamp(bf["radius_span"].d(fire_r_span), 0.0, 1.0);
		fire_r_min = std::clamp(bf["radius_min_m"].d(fire_r_min), 0.1, 50.0);
		fire_cycle_lo = std::clamp(bf["cycle_s"].lo(fire_cycle_lo), 0.05, 5.0); fire_cycle_hi = std::clamp(bf["cycle_s"].hi(fire_cycle_hi), fire_cycle_lo, 5.0);
		fire_swept_s = std::clamp(bf["swept_s"].d(fire_swept_s), 0.0, 2.0);
		fire_glow = std::clamp(bf["glow"].d(fire_glow), 0.0, 100.0);
		fire_density = std::clamp(bf["density"].d(fire_density), 0.0, 20.0);
		fire_over_len = std::clamp(bf["over_length"].d(fire_over_len), 0.0, 1.0);
		fire_from_s = std::clamp(bf["from_s"].d(fire_from_s), 0.0, 10.0);
		fb_sweep_len = std::clamp(w["fireball"]["sweep_max_lengths"].d(fb_sweep_len), 0.0, 50.0);
		fire_slow_ms = std::clamp(bf["engulf_below_ms"].d(fire_slow_ms), 0.0, 500.0);
		fire_light_k = std::clamp(bf["lights_smoke"].d(fire_light_k), 0.0, 10.0);
		fire_fast_ms = std::clamp(bf["stream_above_ms"].d(fire_fast_ms), fire_slow_ms + 1.0, 600.0);
		const Json& ig = w["ignition"];
		onset_lo = std::clamp(ig["onset_s"].lo(onset_lo), 0.0, 60.0); onset_hi = std::clamp(ig["onset_s"].hi(onset_hi), onset_lo, 60.0);
		flare_s = std::clamp(ig["flare_s"].d(flare_s), 0.05, 30.0);
		smoke_build_s = std::clamp(ig["smoke_build_s"].d(smoke_build_s), 0.0, 60.0);
		const Json& pc = w["pieces"];
		piece_smoke = std::clamp(pc["smoke_x"].d(piece_smoke), 0.0, 1.0);
		piece_smoke_max_m = std::clamp(pc["smoke_max_m"].d(piece_smoke_max_m), 0.0, 1000.0);
		piece_fire_s = std::clamp(pc["fire_s"].d(piece_fire_s), 0.0, 60.0);
		piece_fire_tau = std::clamp(pc["fire_tau_s"].d(piece_fire_tau), 0.01, 60.0);
		piece_burn_lo = std::clamp(pc["burn_s"].lo(piece_burn_lo), 0.1, 120.0); piece_burn_hi = std::clamp(pc["burn_s"].hi(piece_burn_hi), piece_burn_lo, 120.0);
		piece_burnout_s = std::clamp(pc["burnout_s"].d(piece_burnout_s), 0.05, 20.0);
		piece_ign_gap = std::clamp(pc["ignite_gap_s"].d(piece_ign_gap), 0.0, 30.0);
		fuel_none = std::clamp(w["fuel"]["none_below"].d(fuel_none), 0.0, 1.0);
		fuel_ref_kg = std::clamp(w["fuel"]["ref_kg"].d(fuel_ref_kg), 1.0, 1e6);
		if (w["crash"].type == Json::Obj) {
			const Json& c = w["crash"];
			crash_on = c["enabled"].type == Json::Null ? true : c["enabled"].b;
			crash_burn_lo = std::clamp(c["burn_s"].lo(crash_burn_lo), 1.0, 3600.0); crash_burn_hi = std::clamp(c["burn_s"].hi(crash_burn_hi), crash_burn_lo, 3600.0);
			crash_flare_s = std::clamp(c["flare_s"].d(crash_flare_s), 0.1, 60.0);
			crash_decline = std::clamp(c["decline_last"].d(crash_decline), 0.01, 1.0);
			crash_smoulder_s = std::clamp(c["smoulder_s"].d(crash_smoulder_s), 0.0, 3600.0);
			crash_pool_span = std::clamp(c["pool_span"].d(crash_pool_span), 0.01, 3.0);
			crash_pool_min = std::clamp(c["pool_min_m"].d(crash_pool_min), 0.5, 100.0);
			crash_flames = std::clamp(c["flames"].d(crash_flames), 0.0, 64.0);
			crash_cycle_lo = std::clamp(c["cycle_s"].lo(crash_cycle_lo), 0.1, 10.0); crash_cycle_hi = std::clamp(c["cycle_s"].hi(crash_cycle_hi), crash_cycle_lo, 10.0);
			crash_flame_h = std::clamp(c["flame_height_x"].d(crash_flame_h), 0.2, 10.0);
			crash_glow = std::clamp(c["glow"].d(crash_glow), 0.0, 100.0);
			crash_fire_dens = std::clamp(c["fire_density"].d(crash_fire_dens), 0.0, 10.0);
			const Json& m = c["smoke"];
			crash_emit_s = std::clamp(m["emit_s"].d(crash_emit_s), 0.1, 10.0);
			crash_rise_ms = std::clamp(m["rise_ms"].d(crash_rise_ms), 0.0, 50.0);
			const Json& pa = c["path"];
			path_s = std::clamp(pa["s"].d(path_s), 0.0, 10.0);
			path_min_m = std::clamp(pa["min_m"].d(path_min_m), 0.0, 2000.0); path_max_m = std::clamp(pa["max_m"].d(path_max_m), path_min_m, 3000.0);
			front_tau_s = std::clamp(pa["front_tau_s"].d(front_tau_s), 0.05, 30.0);
			path_step_m = std::clamp(pa["step_m"].d(path_step_m), 3.0, 500.0);
			path_points = std::clamp(int(pa["points"].d(path_points)), 1, 32);
			path_burn_lo = std::clamp(pa["burn_s"].lo(path_burn_lo), 1.0, 3600.0); path_burn_hi = std::clamp(pa["burn_s"].hi(path_burn_hi), path_burn_lo, 3600.0);
			path_smoke_x = std::clamp(pa["smoke_x"].d(path_smoke_x), 0.0, 10.0);
			const Json& sp = c["splash"];
			splash_s = std::clamp(sp["s"].d(splash_s), 0.0, 60.0);
			splash_burst = sp["burst"].b;
			splash_mushroom = sp["mushroom"].b;
			const Json& ls = c["smoke"];
			line_smoke = ls["line"].type == Json::Null ? true : ls["line"].b;
			line_every_s = std::clamp(ls["line_every_s"].d(line_every_s), 0.1, 5.0);
			line_ceiling_m = std::clamp(ls["ceiling_m"].d(line_ceiling_m), 10.0, 5000.0);
			line_ceiling_per_m = std::clamp(ls["ceiling_per_m"].d(line_ceiling_per_m), 0.0, 500.0);
			line_spread_ms = std::clamp(ls["spread_ms"].d(line_spread_ms), 0.0, 50.0);
			day_glow = std::clamp(c["day_glow"].d(day_glow), 0.0, 1.0);
			splash_burst_kg = std::clamp(sp["burst_kg"].d(splash_burst_kg), 1.0, 5000.0);
			splash_r_span = std::clamp(sp["radius_span"].d(splash_r_span), 0.0, 10.0);
			splash_rise_ms = std::clamp(sp["rise_ms"].d(splash_rise_ms), 0.0, 100.0);
			splash_glow = std::clamp(sp["glow"].d(splash_glow), 0.0, 100.0);
			splash_density = std::clamp(sp["density"].d(splash_density), 0.0, 20.0);
			crash_rise_tau = std::clamp(m["rise_tau_s"].d(crash_rise_tau), 1.0, 600.0);
			crash_grow_ms = std::clamp(m["grow_ms"].d(crash_grow_ms), 0.0, 20.0);
			crash_max_m = std::clamp(m["max_m"].d(crash_max_m), 1.0, 2000.0);
			crash_smoke_life = std::clamp(m["life_s"].d(crash_smoke_life), 1.0, 1200.0);
			crash_smoke_dens = std::clamp(m["density"].d(crash_smoke_dens), 0.0, 50.0);
			crash_smoke_alb = std::clamp(m["albedo"].d(crash_smoke_alb), 0.0, 1.0);
			crash_smoulder_alb = std::clamp(m["smoulder_albedo"].d(crash_smoulder_alb), 0.0, 1.0);
		}
		const Json& db = w["debris"];
		if (db.type == Json::Obj) {
			debris_on = db["enabled"].type == Json::Null ? true : db["enabled"].b;
			const Json& st = db["streamers"];
			st_rate = std::clamp(st["per_s"].d(st_rate), 0.0, 50.0); st_tau = std::clamp(st["tail_s"].d(st_tau), 0.1, 600.0);
			st_burn_lo = std::clamp(st["burn_s"].lo(st_burn_lo), 0.1, 30.0); st_burn_hi = std::clamp(st["burn_s"].hi(st_burn_hi), st_burn_lo, 30.0);
			st_dv = std::clamp(st["thrown_ms"].d(st_dv), 0.0, 200.0);
			st_vt_lo = std::clamp(st["terminal_ms"].lo(st_vt_lo), 1.0, 300.0); st_vt_hi = std::clamp(st["terminal_ms"].hi(st_vt_hi), st_vt_lo, 300.0);
			st_glow = std::clamp(st["glow"].d(st_glow), 0.0, 100.0); st_smoke = std::clamp(st["smoke"].d(st_smoke), 0.0, 50.0);
			st_smoke_s = std::clamp(st["smoke_s"].d(st_smoke_s), 0.1, 30.0);
			st_head_m = std::clamp(st["drop_m"].d(st_head_m), 0.01, 2.0); st_flame_m = std::clamp(st["flame_m"].d(st_flame_m), 0.0, 20.0);
			st_wisp_m = std::clamp(st["wisp_m"].lo(st_wisp_m), 0.01, 3.0); st_wisp_grow = std::clamp(st["wisp_m"].hi(st_wisp_grow), 0.0, 5.0);
			debris_after_lo = std::clamp(db["after_s"].lo(debris_after_lo), 0.0, 30.0);
			debris_after_hi = std::clamp(db["after_s"].hi(debris_after_hi), debris_after_lo, 30.0);
			const Json& sp = db["sparks"];
			sp_rate = std::clamp(sp["per_s"].d(sp_rate), 0.0, 500.0); sp_tau = std::clamp(sp["tail_s"].d(sp_tau), 0.1, 600.0);
			sp_st_rate = std::clamp(sp["per_streamer_s"].d(sp_st_rate), 0.0, 500.0);
			sp_life_lo = std::clamp(sp["life_s"].lo(sp_life_lo), 0.05, 10.0); sp_life_hi = std::clamp(sp["life_s"].hi(sp_life_hi), sp_life_lo, 10.0);
			sp_dv = std::clamp(sp["thrown_ms"].d(sp_dv), 0.0, 200.0);
			sp_vt_lo = std::clamp(sp["terminal_ms"].lo(sp_vt_lo), 1.0, 300.0); sp_vt_hi = std::clamp(sp["terminal_ms"].hi(sp_vt_hi), sp_vt_lo, 300.0);
			sp_glow = std::clamp(sp["glow"].d(sp_glow), 0.0, 100.0); sp_shutter_s = std::clamp(sp["streak_s"].d(sp_shutter_s), 0.0, 0.5);
		}
		const Json& f = w["fireball"];
		fb_life_lo = std::clamp(f["life_s"].lo(fb_life_lo), 0.1, 20.0); fb_life_hi = std::clamp(f["life_s"].hi(fb_life_hi), fb_life_lo, 20.0);
		ignite_s = std::clamp(f["ignite_s"].d(ignite_s), 0.0, 5.0);
		lobes = std::clamp(f["lobes"].d(lobes), 1.0, 21.0);   // 3 puffs each, within the 64 lighting slots
		r_span = std::clamp(f["radius_span"].d(r_span), 0.01, 5.0);
		r_min = std::clamp(f["radius_min_m"].d(r_min), 0.1, 100.0);
		rise_s = std::clamp(f["swell_s"].d(rise_s), 0.01, 5.0);
		spread = std::clamp(f["spread_span"].d(spread), 0.0, 5.0);
		lag_s = std::clamp(f["swept_s"].d(lag_s), 0.0, 2.0);
		stretch_max = std::clamp(f["stretch_max"].d(stretch_max), 1.0, 20.0);
		glow = std::clamp(f["glow"].d(glow), 0.0, 200.0);
		density = std::clamp(f["density"].d(density), 0.0, 50.0);
		burn = std::clamp(f["burn"].d(burn), 0.05, 1.0);
		attach = std::clamp(f["attached"].d(attach), 0.0, 1.0);
		boil_hz = std::clamp(f["boil_hz"].d(boil_hz), 0.0, 20.0);
		fb_drag_s = std::clamp(f["drag_s"].d(fb_drag_s), 0.02, 20.0);
	}
};

// the MFXK1 kill packet: the MFXA1 aircraft fields, then " G step h0 .. hN": the ground's height every step metres
// along the aircraft's horizontal heading from where it was killed
struct KillIn {
	AirIn a;
	double g_step = 0;
	std::vector<double> ground;
	double fuel_kg = -1, fuel_max = -1;   // its fuel when it died and its tanks' size (kg); -1 = not known (burns as full)
};
inline bool parse_kill_packet(const char* s, KillIn& k, unsigned long long& seq)
{
	if (std::strncmp(s, "MFXK1 ", 6) != 0) return false;
	std::string line(s);
	const size_t g = line.find(" G ");
	std::string head = "MFXA1 " + line.substr(6, g == std::string::npos ? std::string::npos : g - 6);
	if (!parse_air_packet(head.c_str(), k.a, seq)) return false;
	k.ground.clear(); k.g_step = 0;
	if (g != std::string::npos) {
		const char* p = s + g + 3;
		char* e = nullptr;
		const double st = std::strtod(p, &e);
		if (e != p && std::isfinite(st) && st > 1 && st < 1e5) {
			k.g_step = st;
			p = e;
			for (int i = 0; i < 64; i++) {
				const double h = std::strtod(p, &e);
				if (e == p) break;
				if (!std::isfinite(h) || std::fabs(h) > 2e4) { k.ground.clear(); break; }
				k.ground.push_back(h);
				p = e;
			}
		}
	}
	// its fuel: " F <kg> <tanks kg>" after the ground (an older hook sends none)
	const size_t f = line.find(" F ", g == std::string::npos ? 0 : g);
	if (f != std::string::npos) {
		double kg = -1, mx = -1;
		if (std::sscanf(line.c_str() + f + 3, "%lf %lf", &kg, &mx) >= 1 && std::isfinite(kg) && kg >= 0 && kg < 1e6) {
			k.fuel_kg = kg;
			k.fuel_max = (std::isfinite(mx) && mx > 0) ? mx : -1;
		}
	}
	return true;
}

// DCS's own wreck (MFXW1, ~10 a second): the killed aircraft's mission handle still reports where it falls, how fast,
// and whether it is still in the air (measured 2026-12-17: isExist false, getPoint/getVelocity following it down)
struct WreckTrack { uint64_t id = 0; double t = 0; V3 p, v; bool air = true; bool lies = false; V3 nose, top; };   // lies: nose/top known
inline bool parse_wreck_packet(const char* s, WreckTrack& w, unsigned long long& seq)
{
	unsigned long long id = 0;
	double v[7];
	int air = 1;
	double o[6];
	const int nf = std::sscanf(s, "MFXW1 %llu %lf %llu %lf %lf %lf %lf %lf %lf %d %lf %lf %lf %lf %lf %lf", &seq, &v[0], &id, &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &air,
	                           &o[0], &o[1], &o[2], &o[3], &o[4], &o[5]);
	if (nf != 10 && nf != 16) return false;
	for (double x : v) if (!std::isfinite(x)) return false;
	w.id = id; w.t = v[0]; w.p = V3(v[1], v[2], v[3]); w.v = V3(v[4], v[5], v[6]); w.air = air != 0;
	w.lies = false;
	if (nf == 16) {
		bool fin = true;
		for (double x : o) fin &= std::isfinite(x);
		const V3 n(o[0], o[1], o[2]), t(o[3], o[4], o[5]);
		if (fin && len(n) > 0.5 && len(t) > 0.5 && len(n) < 2 && len(t) < 2) { w.lies = true; w.nose = norm(n); w.top = norm(t - w.nose * dot(t, w.nose)); }
	}
	if (len(w.v) > 2000 || std::fabs(w.p.x) > 1e7 || std::fabs(w.p.y) > 1e5 || std::fabs(w.p.z) > 1e7) return false;
	return true;
}

struct WreckBody {
	V3 p, v, ax[3], w;   // where, how fast, its axes (nose, right wing, up), its tumble (rad/s, world)
	double vt = 100, share = 1, landed_t = -1;
	// the main piece follows DCS's wreck while it reports: its last report (meas_t < 0: none yet)
	double meas_t = -1;
	V3 meas_p, meas_v;
	bool meas_air = true;
	// how DCS's wreck lies (its last two reports: the turn between them is its tumble)
	double lie_t = -1;
	V3 lie_nose, lie_top;
	std::shared_ptr<LiveTrail> trail;
	double burn_end = -1;   // a broken-off piece: when its fire starts burning out (model time); -1 = burns until down
	double t_ign = 0;      // when its own fire catches (model time): the main wreck's is Wreck::t_ign, each piece its own
	double fallen = 0;     // how far through the air it has come (m)
	double drag_a = 0;     // what the air holds it back with, per kg (m/s2; smoothed over ~0.5 s): its smoke's wake
	double debris_t = 0;   // when it starts shedding streamers and sparks (model time)
};

struct Wreck {
	uint64_t id = 0, seed = 1;
	int kind = 1;
	double mass = 15000;   // (kg)
	double t_kill = 0, t_sim = 0, span = 12, length = 15;
	double t_ign = 0;   // when its fire catches: 1 .. 5 s after the kill (WreckCfg onset)
	V3 wind, p0, gdir = V3(1, 0, 0), lift_dir = V3(0, 1, 0);
	V3 crash_dir = V3(1, 0, 0);   // its way over the ground when it hit, and its ground speed then (the impact path)
	double crash_vh = 0, crash_vy = 0;   // (and how fast it was coming down)
	double sp0 = 0;   // its airspeed at the kill (the fireball's lobes are left behind by it, never pulled back as it slows)
	double g_step = 0, g_flat = 0;
	std::vector<double> ground;
	std::vector<WreckBody> bodies;
	std::string type;
	// the fireball's lobes (fixed at the kill)
	struct Lobe {
		V3 o, axis; double delay, life, R, lag, ratio, spin, phase; uint32_t body;
		// set by advance() as it passes them (the zip, the project lead 2026-12-18: lobes "start at a different position
		// around the wreck and then zip around trailing smoke"): where on the airframe it lit, fixed in the world then - a
		// fireball never turns rigidly with the tumbling airframe - and the way the air went past; then where and how
		// fast it was when it let go, from where it drifts on as a parcel of air
		int st = 0;   // 0 not lit yet, 1 lit (o_w, dir0, sp_b), 2 let go (rel_p, rel_v)
		V3 o_w, dir0 = V3(0, -1, 0), rel_p, rel_v;
		double sp_b = 0, rel_age = 0;   // (rel_age: its age when advance() let it go)
	};
	std::vector<Lobe> lobes;
	double fb_end = 0;   // model time when the last lobe has gone
	// how much fuel it had (the project lead 2026-12-17: "Burn by the amount of fuel on board the target aircraft. No
	// fuel, no fireball, no burning"): 0..1 of its tanks (1 when not known); burns = enough to burn at all
	double fuel = 1.0;
	bool burns = true;

	double ground_at(const V3& p) const
	{
		if (ground.empty() || g_step <= 0) return g_flat;
		const double d = std::max(dot(p - p0, gdir), 0.0) / g_step;
		const size_t i = std::min(size_t(d), ground.size() - 1), j = std::min(i + 1, ground.size() - 1);
		const double f = std::clamp(d - double(i), 0.0, 1.0);
		return ground[i] * (1.0 - f) + ground[j] * f;
	}
	bool falling() const { for (auto& b : bodies) if (b.landed_t < 0) return true; return false; }
	// the crash-site fire: burns crash_burn(wc) s from the main wreck's landing, then smoulders (none: no fuel, not down)
	bool crashed() const { return burns && !bodies.empty() && bodies[0].landed_t > 0; }
	double crash_burn(const WreckCfg& wc) const { return wc.crash_burn_lo + (wc.crash_burn_hi - wc.crash_burn_lo) * fuel; }
	// model time when the last of its smoke has gone
	double crash_end(const WreckCfg& wc) const
	{
		if (!wc.crash_on || !crashed()) return -1e30;
		return bodies[0].landed_t + crash_burn(wc) + wc.crash_smoulder_s + wc.crash_smoke_life;
	}
};

// one fire on the impact path: where, when the front reaches it, how long it burns, how big
struct CrashPoint { V3 p; double s = 0, t_ign = 0, burn = 0, size = 1; };
inline std::vector<CrashPoint> crash_points(const Wreck& W, const WreckCfg& wc)
{
	std::vector<CrashPoint> out;
	if (!W.crashed()) return out;
	const WreckBody& b = W.bodies[0];
	const double fk = std::sqrt(std::max(W.fuel, 0.05));
	const double pool = std::max(wc.crash_pool_min, wc.crash_pool_span * W.span * fk);
	const double L = W.crash_vh > 2.0 ? std::clamp(W.crash_vh * wc.path_s * (0.6 + 0.4 * fk), wc.path_min_m, wc.path_max_m) : 0.0;
	const int n = L > 0 ? std::clamp(1 + int(L / wc.path_step_m), 1, wc.path_points) : 1;
	const V3 side = norm(cross(W.crash_dir, V3(0, 1, 0)));
	Rng R(W.seed ^ 0xC2A5Bull);
	for (int k = 0; k < n; k++) {
		CrashPoint c;
		c.s = n > 1 ? L * (double(k) + (k ? R.uni(-0.3, 0.3) : 0.0)) / double(n - 1) : 0.0;
		c.s = std::clamp(c.s, 0.0, L);
		V3 p = b.p + W.crash_dir * c.s + side * (k ? R.uni(-0.12, 0.12) * std::max(W.span, 8.0) : 0.0);
		p.y = k ? W.ground_at(p) : b.p.y;
		c.p = p;
		// the fire front: fast at the impact, slowing as the wreckage slides to a stop (s = L (1 - e^-t/tau))
		c.t_ign = b.landed_t + (L > 0 ? -wc.front_tau_s * std::log(std::max(1.0 - 0.97 * c.s / L, 1e-3)) : 0.0);
		c.burn = k == 0 ? W.crash_burn(wc) : R.uni(wc.path_burn_lo, wc.path_burn_hi) * (0.4 + 0.6 * W.fuel);
		c.size = k == 0 ? pool : pool * R.uni(0.35, 0.7);
		out.push_back(c);
	}
	return out;
}

inline V3 rotate(const V3& x, const V3& axis_angle)
{
	const double th = len(axis_angle);
	if (th < 1e-12) return x;
	const V3 k = axis_angle / th;
	return x * std::cos(th) + cross(k, x) * std::sin(th) + k * (dot(k, x) * (1.0 - std::cos(th)));
}

// a new wreck from the kill packet; `trail0`, when the aircraft was already trailing smoke, becomes its main body's
inline Wreck make_wreck(const KillIn& k, const WreckCfg& wc, const DamageCfg& dc, std::shared_ptr<LiveTrail> trail0)
{
	const AirIn& a = k.a;
	Wreck W;
	W.id = a.id; W.kind = a.kind; W.type = a.type;
	W.seed = a.id * 0x9E3779B97F4A7C15ull ^ uint64_t(std::llround(a.t * 1000.0));
	W.t_kill = W.t_sim = a.t;
	if (k.fuel_kg >= 0) W.fuel = std::clamp(k.fuel_kg / (k.fuel_max > 0 ? k.fuel_max : wc.fuel_ref_kg), 0.0, 1.0);
	W.burns = W.fuel > wc.fuel_none;
	{
		uint64_t h = W.seed ^ 0x1D8E4E27C47D124Full; h ^= h >> 31; h *= 0xBF58476D1CE4E5B9ull; h ^= h >> 29;
		W.t_ign = a.t + wc.onset_lo + (wc.onset_hi - wc.onset_lo) * double(h & 0xFFFF) / 65535.0;
	}
	W.span = a.span > 0 ? a.span : (a.kind == 2 ? 14.0 : 12.0);
	W.length = a.length > 0 ? a.length : W.span * 1.2;
	// (no mass sent: by its span - a fighter 15 t, a B-52 230 t)
	W.mass = a.mass > 0 ? a.mass : (a.kind == 2 ? 5000.0 * std::pow(W.span / 14.0, 2.0) : 15000.0 * std::pow(W.span / 11.4, 1.7));
	W.wind = a.wind; W.p0 = a.p; W.sp0 = len(a.v - a.wind);
	const V3 vh(a.v.x, 0, a.v.z);
	// the way the hook sampled the ground (mfx_logic.lua kill_packet: the same tests)
	W.gdir = len(vh) >= 1 ? norm(vh) : (len(V3(a.f.x, 0, a.f.z)) >= 1e-3 ? norm(V3(a.f.x, 0, a.f.z)) : V3(1, 0, 0));
	W.g_step = k.g_step; W.ground = k.ground;
	W.g_flat = a.agl < 1e8 ? a.p.y - a.agl : 0.0;
	Rng R(W.seed);
	const V3 nose = len(a.f) > 0.5 ? norm(a.f) : norm(a.v);
	V3 right = cross(nose, V3(0, 1, 0));
	right = len(right) > 1e-3 ? norm(right) : V3(0, 0, 1);
	const V3 up = cross(right, nose);
	W.lift_dir = up.y >= 0 ? up : up * -1.0;
	const int n = 1 + ((a.kind == 1 && W.span >= wc.piece_span && wc.pieces_max > 0) ? int(R.u01() * (wc.pieces_max + 1)) % (wc.pieces_max + 1) : 0);
	for (int i = 0; i < n; i++) {
		WreckBody b;
		b.p = a.p; b.v = a.v;
		b.share = i == 0 ? (n == 1 ? 1.0 : 0.6) : 0.4 / (n - 1);
		if (i > 0) b.v = b.v + norm(R.normal3()) * (wc.piece_dv * R.uni(0.5, 1.0));   // pieces drift apart
		b.ax[0] = nose; b.ax[1] = right; b.ax[2] = up;
		b.w = norm(R.normal3()) * R.uni(wc.tumble_lo, wc.tumble_hi) * (i == 0 ? 1.0 : 1.6);
		b.vt = R.uni(wc.vt_lo, wc.vt_hi) * (i == 0 ? 1.0 : 1.15);
		b.drag_a = std::min(9.81 * dot(a.v - a.wind, a.v - a.wind) / (b.vt * b.vt) * std::exp(-std::max(a.p.y, 0.0) / 8500.0), 50.0);
		if (i == 0 && trail0) b.trail = trail0;
		else { b.trail = std::make_shared<LiveTrail>(); b.trail->seed = W.seed + 7919ull * uint64_t(i + 1); }
		b.trail->carry = wc.carry_s;
		b.trail->slot_base = 64;   // 0..63: the fireball's puffs
		if (i > 0) { b.trail->dens_x = wc.piece_smoke; b.trail->r_cap = wc.piece_smoke_max_m; b.trail->fire_end_s = wc.piece_fire_s; b.trail->fire_tau_s = wc.piece_fire_tau; }
		b.t_ign = W.t_ign;
		if (i > 0) {   // a broken-off piece catches on its own, never with the main wreck
			uint64_t hi = W.seed ^ (0xC2B2AE3D27D4EB4Full * uint64_t(i + 3)); hi ^= hi >> 31; hi *= 0xBF58476D1CE4E5B9ull; hi ^= hi >> 29;
			double t = a.t + wc.onset_lo + (wc.onset_hi - wc.onset_lo) * double(hi & 0xFFFF) / 65535.0;
			if (std::fabs(t - W.t_ign) < wc.piece_ign_gap) {   // too close to the main fire: before it if there is room, else after
				const bool before = ((hi >> 20) & 1) && W.t_ign - wc.piece_ign_gap >= a.t + wc.onset_lo;
				t = before ? W.t_ign - wc.piece_ign_gap : W.t_ign + wc.piece_ign_gap;
			}
			b.t_ign = t;
		}
		{
			uint64_t hd = W.seed ^ (0x94D049BB133111EBull * uint64_t(i + 5)); hd ^= hd >> 31; hd *= 0xBF58476D1CE4E5B9ull; hd ^= hd >> 29;
			b.debris_t = b.t_ign + wc.debris_after_lo + (wc.debris_after_hi - wc.debris_after_lo) * double(hd & 0xFFFF) / 65535.0;
		}
		b.trail->ign_t = b.t_ign; b.trail->build_s = wc.smoke_build_s; b.trail->flare_s = wc.flare_s;
		if (i > 0) {   // a broken-off piece: a few seconds of fire, then out (its fire trail and smoke with it)
			uint64_t hb = W.seed ^ (0x9E3779B97F4A7C15ull * uint64_t(i + 11)); hb ^= hb >> 31; hb *= 0xBF58476D1CE4E5B9ull; hb ^= hb >> 29;
			const double burn = wc.piece_burn_lo + (wc.piece_burn_hi - wc.piece_burn_lo) * double(hb & 0xFFFF) / 65535.0;
			b.burn_end = b.t_ign + burn;
			b.trail->fire_end_s = burn + 0.5 * wc.piece_burnout_s;
			b.trail->smoke_end_t = b.burn_end; b.trail->smoke_out_s = wc.piece_burnout_s;
		}
		// its burning smoke by its fuel; none at all without fuel to burn
		b.trail->dens_x *= W.burns ? 0.35 + 0.65 * W.fuel : 0.0;
		if (!W.burns) b.trail->fire_end_s = 0.0;
		W.bodies.push_back(b);
	}
	// the lobes: lit one after another, spread over the airframe, sized by the span - and by its fuel (the fireball's
	// volume with it); no fuel, no fireball
	const int nl = W.burns ? int(std::lround(wc.lobes)) : 0;
	const double R0 = std::max(wc.r_span * W.span, wc.r_min) * (0.45 + 0.55 * std::cbrt(W.fuel));
	for (int i = 0; i < nl; i++) {
		Wreck::Lobe L;
		L.body = uint32_t(R.u01() * n) % uint32_t(n);
		L.o = norm(R.normal3()) * (wc.spread * W.span * std::sqrt(R.u01()));
		L.o = L.o + nose * (dot(L.o, nose) * 0.6);   // the fuel is in the wings and fuselage: longer than deep
		L.axis = norm(R.normal3());
		L.delay = std::max(wc.ignite_s, wc.flare_s) * std::pow(R.u01(), 0.8) * (i == 0 ? 0.0 : 1.0);   // one catches, the rest flare up after it
		L.life = R.uni(wc.fb_life_lo, wc.fb_life_hi);
		L.R = R0 * R.uni(0.6, 1.25) * std::pow(W.bodies[L.body].share, 1.0 / 3.0);
		L.lag = wc.lag_s * R.uni(0.5, 1.6);
		L.ratio = R.uni(0.7, 1.3);
		L.spin = R.uni(2.0, 6.0) * (R.u01() < 0.5 ? -1.0 : 1.0);
		L.phase = R.uni(0.0, 6.2832);
		W.lobes.push_back(L);
		W.fb_end = std::max(W.fb_end, W.bodies[L.body].t_ign + L.delay + L.life);
	}
	return W;
}
inline void feed_body(const Wreck& W, WreckBody& b, const WreckCfg& wc, const DamageCfg& dc);
// a kill too long after the aircraft was first damaged (first_hurt_t < 0: never seen damaged) - not drawn
inline bool late_kill(double first_hurt_t, double kill_t, const WreckCfg& wc)
{
	return first_hurt_t >= 0 && kill_t >= first_hurt_t && kill_t - first_hurt_t > wc.lethal_within_s;
}
// every piece's trail starts where it was killed (never an empty trail: its box and life come from its samples)
inline void start_trails(Wreck& W, const WreckCfg& wc, const DamageCfg& dc) { for (auto& b : W.bodies) feed_body(W, b, wc, dc); }

// one piece's burning wing root (tumbling with it, so the smoke corkscrews) into its trail
inline void feed_body(const Wreck& W, WreckBody& b, const WreckCfg& wc, const DamageCfg& dc)
{
	AirIn a;
	a.id = W.id; a.kind = 1; a.t = W.t_sim; a.type = W.type;
	a.p = b.p + b.ax[1] * (wc.root * W.span * std::sqrt(b.share));
	a.v = b.v; a.f = b.ax[0]; a.wind = W.wind;
	a.length = 1e-6;   // the emitter is a.p itself
	a.span = W.span * std::sqrt(b.share);
	a.damage = dc.on ? 1.0 : 0.0;   // damage smoke switched off: no wreck smoke either
	LiveTrail& T = *b.trail;
	T.emit_s = dc.fire.on && W.burns ? dc.fire.every_s : -1;   // (switched live: at once)
	trail_feed(T, a, dc);
	// by its physics (plume.hpp fire_lay): the soot and heat of its burning fuel, the air its fall drags along
	if (!dc.fire.on || !W.burns) return;
	const bool piece = &b != &W.bodies[0];
	// (a big aircraft burns over less of itself: a wing root, an engine or two - by the 0.7th power of its size, a fighter's as is)
	const double S = W.span * W.length, A = dc.fire.area * S * std::pow(std::max(S, 200.0) / 200.0, -0.3) * std::sqrt(W.fuel) * (piece ? b.share : 1.0);
	const double agl = a.p.y - W.ground_at(a.p), drag = W.mass * b.share * b.drag_a;
	auto lay = [&](const V3& p, double t, const V3& v) { return fire_lay(dc.fire, A, drag, p, t, v, W.wind, agl, piece ? wc.piece_smoke : 1.0, b.fallen, double(T.seed % 251)); };
	trail_lay(T, dc.fire.p, [&](const TrailSample& q) { return q.kill ? lay(q.p, q.t, q.v) : PlumeLaid(); });
	T.pl_now = lay(a.p, a.t, a.v);
}

// a report of DCS's wreck: the main piece follows it from now on (pulled onto it smoothly in advance())
inline void track(Wreck& W, const WreckTrack& m)
{
	if (W.bodies.empty()) return;
	WreckBody& b = W.bodies[0];
	if (m.t < b.meas_t) return;   // out of order
	if (!b.meas_air) return;   // down already: it stays where DCS put it
	b.meas_t = m.t; b.meas_p = m.p; b.meas_v = m.air ? m.v : V3(); b.meas_air = m.air;   // down: no slide on from it
	if (m.lies) {
		if (b.lie_t >= 0 && m.t - b.lie_t > 1e-3 && m.t - b.lie_t < 1.0) {   // its tumble: the turn from the last report to this one
			const double dt = m.t - b.lie_t;
			const V3 w1 = cross(b.lie_nose, m.nose), w2 = cross(b.lie_top, m.top);
			V3 w = (w1 + w2) * (0.5 / dt);
			if (len(w) > 12.0) w = w * (12.0 / len(w));
			b.w = w;
		}
		b.lie_t = m.t; b.lie_nose = m.nose; b.lie_top = m.top;
	}
}
constexpr double TRACK_FRESH_S = 1.5, TRACK_PULL_S = 0.15;

// a fireball lobe at `age` s after it lit: its centre (without its rise), the way the air goes past it and how fast,
// and how far it is swept. Riding the airframe while it burns hard (its place on the airframe fixed in the world when it
// lit, swept aft along the air's way then); after that a parcel of burning air let go at rel_p with rel_v, slowed to the
// wind's speed over drag_s - left behind, never swung round the wreck by its tumble or a turn of its fall
inline double lobe_let_go(const Wreck::Lobe& Lb, const WreckCfg& wc) { return wc.attach * wc.burn * Lb.life; }
inline double lobe_sweep(const Wreck& W, const Wreck::Lobe& Lb, double sp, double age, const WreckCfg& wc)
{
	return std::min(sp * Lb.lag * std::min(age / 0.3, 1.0), wc.fb_sweep_len * std::max(W.length, 5.0));
}
inline V3 lobe_centre(const Wreck& W, const Wreck::Lobe& Lb, double age, const WreckCfg& wc, V3& dir, double& sp, double& sweep)
{
	const WreckBody& b = W.bodies[std::min<size_t>(Lb.body, W.bodies.size() - 1)];
	if (Lb.st == 2) {   // let go: drifting, slowing to the wind
		// (at the wreck's own time, like everything riding it: never ahead of the airframe it was let go by)
		const double age_sim = std::min(age, W.t_sim - b.t_ign - Lb.delay);
		const double dt = std::max(age_sim - Lb.rel_age, 0.0), tau = wc.fb_drag_s, k = std::exp(-dt / tau);
		const V3 vr = Lb.rel_v - W.wind;
		dir = Lb.dir0; sp = len(vr) * k;
		sweep = lobe_sweep(W, Lb, Lb.sp_b, lobe_let_go(Lb, wc), wc) * k;
		return Lb.rel_p + W.wind * dt + vr * (tau * (1.0 - k));
	}
	V3 o_w = Lb.o_w;
	if (Lb.st == 0) {   // (not seen by advance() yet: as it lies now)
		const V3 vrel = b.v - W.wind;
		const double s = len(vrel);
		dir = s > 1 ? vrel / s : V3(0, -1, 0); sp = s;
		o_w = b.ax[0] * Lb.o.x + b.ax[1] * Lb.o.y + b.ax[2] * Lb.o.z;
	}
	else { dir = Lb.dir0; sp = Lb.sp_b; }
	sweep = lobe_sweep(W, Lb, sp, age, wc);
	return b.p + o_w - dir * sweep;
}

// fly the wreck on to `now` (fixed steps; never backwards), feeding each piece's burning trail as it goes
inline void advance(Wreck& W, double now, const WreckCfg& wc, const DamageCfg& dc)
{
	if (!(now > W.t_sim)) return;
	if (now - W.t_sim > 120.0) W.t_sim = now - 120.0;   // a long pause: catch up at most two minutes...
	const double H = std::max(1.0 / 60.0, (now - W.t_sim) / 600.0);   // ...in at most ~600 steps (no long hitch)
	while (W.t_sim < now - 1e-9) {
		const double dt = std::min(H, now - W.t_sim);
		W.t_sim += dt;
		const double since = W.t_sim - W.t_kill;
		const double lift_g = std::exp(-since / wc.lift_decay_s);
		for (auto& b : W.bodies) {
			if (b.landed_t >= 0) continue;
			const double rho_k = std::exp(-std::max(b.p.y, 0.0) / 8500.0);   // thinner air: less drag
			const double k = 9.81 / (b.vt * b.vt) * rho_k;
			const V3 vrel = b.v - W.wind;
			const V3 acc = V3(0, -9.81, 0) + W.lift_dir * (9.81 * lift_g) - vrel * (k * len(vrel));
			b.v = b.v + acc * dt;
			const V3 v0 = b.v - acc * dt;
			b.p = b.p + b.v * dt;
			for (auto& x : b.ax) x = rotate(x, b.w * dt);
			// following DCS's wreck: pulled onto where its last report puts it now (never a jump), at its speed
			const bool down_reported = b.meas_t >= 0 && !b.meas_air && W.t_sim >= b.meas_t;   // (never goes stale)
			const bool tracked = down_reported || (b.meas_t >= 0 && W.t_sim - b.meas_t < TRACK_FRESH_S);
			if (tracked) {
				const double ahead = std::max(W.t_sim - b.meas_t, 0.0);
				const V3 target = b.meas_p + b.meas_v * ahead;   // (its velocity already has the fall in it; reports come ~0.1 s apart)
				const double k_pull = 1.0 - std::exp(-dt / TRACK_PULL_S);
				b.p = b.p + (target - b.p) * k_pull;
				b.v = b.v + (b.meas_v - b.v) * k_pull;
				if (b.lie_t >= 0 && W.t_sim - b.lie_t < TRACK_FRESH_S) {   // and turned to lie as DCS's does
					const double la = std::max(W.t_sim - b.lie_t, 0.0);
					const V3 tn = rotate(b.lie_nose, b.w * la), tt = rotate(b.lie_top, b.w * la);
					const double kr = 1.0 - std::exp(-dt / 0.08);
					const V3 n = norm(b.ax[0] + (tn - b.ax[0]) * kr);
					V3 t = b.ax[2] + (tt - b.ax[2]) * kr;
					t = norm(t - n * dot(t, n));
					b.ax[0] = n; b.ax[2] = t; b.ax[1] = cross(n, t);
				}
			}
			{   // the air's hold on it, from how it really moves: whatever of its acceleration is not gravity, against its way
				// through the air (pulled onto DCS's wreck: that one's; a jump as its reports start is not a drag)
				const V3 vr = b.v - W.wind;
				b.fallen += len(vr) * dt;
				const double s = len(vr), d = s > 1 ? std::clamp(-dot((b.v - v0) * (1.0 / dt) + V3(0, 9.81, 0), vr) / s, 0.0, 50.0) : 0.0;
				b.drag_a += (d - b.drag_a) * (1.0 - std::exp(-dt / 0.5));
			}
			// the ground: DCS says when its wreck is down (it stops where DCS's did: pulled there, never a jump); without
			// reports, the ground along the track
			// (while DCS reports it in the air, the hook's ground profile - only along its heading - is a floor 30 m low,
			// so reports stopping in the air never leave it under the ground)
			const double g = down_reported ? b.meas_p.y : (tracked ? W.ground_at(b.p) - 30.0 : W.ground_at(b.p));
			if (b.p.y <= g) b.p.y = g;
			feed_body(W, b, wc, dc);   // (it sheds a sample only every emit_s)
			if (down_reported ? len(b.p - b.meas_p) < 2.0 : b.p.y <= g) {   // down: the trail stops; its column stays
				if (&b == &W.bodies[0]) {   // the impact: its way over the ground (the path its fuel spreads along)
					const V3 vh(b.v.x, 0.0, b.v.z), mh(b.meas_v.x, 0.0, b.meas_v.z);
					const V3 h = len(vh) > 1.0 ? vh : mh;
					W.crash_vh = len(h);
					W.crash_vy = std::fabs(len(vh) > 1.0 ? b.v.y : b.meas_v.y);
					if (W.crash_vh > 0.5) W.crash_dir = h / W.crash_vh;
				}
				b.landed_t = W.t_sim;
				b.trail->ended = true; b.trail->head_t = -1e9;
			}
		}
		for (auto& Lb : W.lobes) {   // the fireball's lobes: where each lit, where each let go
			if (Lb.st == 2) continue;
			const WreckBody& b = W.bodies[std::min<size_t>(Lb.body, W.bodies.size() - 1)];
			const double age = W.t_sim - b.t_ign - Lb.delay;
			if (age < 0) continue;
			if (Lb.st == 0) {
				const V3 vrel = b.v - W.wind;
				const double s = len(vrel);
				Lb.dir0 = s > 1 ? vrel / s : V3(0, -1, 0); Lb.sp_b = s;
				Lb.o_w = b.ax[0] * Lb.o.x + b.ax[1] * Lb.o.y + b.ax[2] * Lb.o.z;
				Lb.st = 1;
			}
			if (Lb.st == 1 && age >= lobe_let_go(Lb, wc)) {
				V3 d; double sp, sw;
				Lb.rel_p = lobe_centre(W, Lb, age, wc, d, sp, sw);
				Lb.rel_v = b.v; Lb.rel_age = age;
				Lb.st = 2;
			}
		}
	}
}

// the fuel fireball at `now`: lumpy emissive puffs riding the airframe, swept aft and cooling to soot
inline void fireball_primitives(const Wreck& W, double now, const WreckCfg& wc, const Light& L, Prims& P, bool noise)
{
	if (now > W.fb_end || W.lobes.empty()) return;
	const double boil = wc.boil_hz * 6.2832;
	for (size_t i = 0; i < W.lobes.size(); i++) {
		const Wreck::Lobe& Lb = W.lobes[i];
		const WreckBody& b = W.bodies[std::min<size_t>(Lb.body, W.bodies.size() - 1)];
		const double age = now - b.t_ign - Lb.delay;
		if (age < 0 || age > Lb.life) continue;
		const double u = age / Lb.life;
		const double r = Lb.R * (0.25 + 0.75 * (1.0 - std::exp(-age / wc.rise_s))) * (1.0 + 0.35 * u);
		// riding the airframe while it burns hard, then let go: left behind, slowing to the wind (lobe_centre)
		V3 dir; double sp, sweep;
		const V3 c = lobe_centre(W, Lb, age, wc, dir, sp, sweep) + V3(0, 2.0 * age * age, 0);
		const double hot = std::clamp(1.0 - u / wc.burn, 0.0, 1.0);
		const double fade = (1.0 - smooth01(0.7, 1.0, u)) * smooth01(0.0, 0.1, age);   // in as it lights, out as it goes
		const double along = std::min(r * Lb.ratio + 0.5 * sweep, wc.stretch_max * r);
		const V3 a2 = dir, a0 = norm(std::fabs(a2.y) < 0.9 ? cross(a2, V3(0, 1, 0)) : cross(a2, V3(1, 0, 0))), a1 = cross(a2, a0);
		// a core of flame that flickers and pulses, and smoke that develops behind it (the project lead 2026-12-18: "the
		// fireball on aircraft leaves a core of smoke AROUND which the fire dances. this looks odd. should have a core of
		// flame that flickers and pulses and develops smoke behind"). k 0: the flame - little soot while it is hot, all of
		// the glow; k 1, 2: smoke shed behind it (aft on a fast wreck, rising on a slow one), thickening as it cools.
		const double sp_k = smooth01(5.0, 40.0, sp);
		const V3 shed = norm(dir * (-sp_k) + V3(0, 1, 0) * (1.0 - sp_k) + V3(0, 0.25, 0));
		const V3 axes[3] = {a0, a1, a2};
		for (int k = 0; k < 3; k++) {
			Blob B;
			const double ph = Lb.phase + 2.0944 * k + Lb.spin * age + 0.6 * std::sin(boil * age + Lb.phase * (k + 1));
			const V3 jit = rotate(a0 * std::cos(ph) + a1 * std::sin(ph), Lb.axis * (0.7 * age));
			if (k == 0) {
				// flicker and pulse: two waves out of step, never twice the same
				const double fl = 0.72 + 0.18 * std::sin(boil * 2.3 * age + Lb.phase) + 0.10 * std::sin(boil * 5.1 * age + 2.0 * Lb.phase);
				const double pulse = 1.0 + 0.14 * std::sin(boil * 1.3 * age + 3.0 * Lb.phase);
				const double rc = r * 0.45 * pulse;   // (small and bright, not a big soft glow: "too vague")
				const V3 sig(rc, rc, std::min(along * 0.6, wc.stretch_max * rc));
				B.c = c + jit * (0.12 * r);
				make_M(axes, sig, B.M);
				const double cool = 1.0 - hot;
				B.rho = wc.density * (0.04 + 0.7 * cool * cool) * fade / std::max(rc, 0.5);   // (soot only as it cools)
				const double hue = std::clamp(0.1 + 0.85 * cool, 0.0, 1.0);
				B.em = glow_color(hue) * (wc.glow * std::pow(hot, 1.2) * fl * fade * 0.9 / std::max(rc / 5.0, 0.5));
			}
			else {
				// the smoke behind it: it builds up after the flame lights, further back and bigger as it ages
				const double grow = std::min(age / 0.8, 1.0);
				const double rs = r * (0.55 + 0.35 * k) * (0.6 + 0.6 * grow);
				const V3 sig(rs, rs * (0.85 + 0.15 * k), std::min(along * 0.7, wc.stretch_max * rs));
				B.c = c + shed * (r * (0.5 + 0.7 * k) * (0.4 + 0.8 * grow)) + jit * (0.3 * r);
				make_M(axes, sig, B.M);
				const double build = smooth01(0.0, 0.5, age);
				B.rho = wc.density * (0.3 + 0.7 * (1.0 - hot)) * build * fade / std::max(rs, 0.5);
				const double hue = std::clamp(0.45 + 0.55 * (1.0 - hot), 0.0, 1.0);
				B.em = glow_color(hue) * (wc.glow * std::pow(hot, 2.0) * 0.12 * fade / std::max(rs / 5.0, 0.5));   // (lit from the flame)
			}
			const V3 soot = V3(0.05, 0.045, 0.045) * (1.0 - 0.5 * u) + V3(0.3, 0.3, 0.31) * (0.5 * u);
			B.alb = soot;
			B.col = L.lit(soot);
			if (noise) { B.seed = double((W.seed + i * 31 + k) % 4096); B.churn = 0.6 * age; }
			B.key = uint32_t(W.seed) + uint32_t(i * 3 + k);
			B.slot = uint32_t(i * 3 + k);
			P.blobs.push_back(B);
		}
	}
}

// the wreck burning as it falls: fire pockets on body `bi` (from fire_from_s after the kill until it is down). Each
// pocket lights somewhere on the airframe (a new place every cycle), swells, is swept back by the air, and cools from
// orange to a black soot puff as it goes; no two cycles alike. Slots 64 + ... are the trail's: these use no lighting
// slot (lit every frame: they change shape every cycle).
inline void burning_primitives(const Wreck& W, size_t bi, double now, const WreckCfg& wc, const Light& L, Prims& P, bool noise)
{
	if (bi >= W.bodies.size() || wc.fire_pockets <= 0 || !W.burns) return;
	const WreckBody& b = W.bodies[bi];
	const double since_kill = now - b.t_ign;   // (from when its own fire caught)
	if (since_kill < wc.fire_from_s) return;
	const double flare = smooth01(0.0, wc.flare_s, since_kill - wc.fire_from_s);   // starting small, flaring up
	double land_k = 1.0;   // down: the fire dies down over 2 s (DCS's own crater fire takes over)
	if (b.landed_t > 0) { land_k = 1.0 - std::clamp((now - b.landed_t) / 2.0, 0.0, 1.0); if (land_k <= 0) return; }
	const double in_k = std::max(flare, 0.15 * smooth01(0.0, 0.3, since_kill - wc.fire_from_s)) * land_k;
	// a broken-off piece burning out: dimming, shrinking, reddening, shimmering and flashing as it goes
	double out_k = 1.0, out_red = 0.0, out_r = 1.0, out_on = 0.0;
	if (b.burn_end > 0) {
		const double bo = (now - b.burn_end) / wc.piece_burnout_s;
		if (bo >= 1.0) return;
		if (bo > 0) { out_on = 1.0; out_k = 1.0 - std::pow(bo, 1.5); out_red = smooth01(0.0, 0.7, bo); out_r = 1.0 - 0.45 * bo; }
	}
	const V3 vrel = b.v - W.wind;
	const double sp = len(vrel);
	const V3 dir = sp > 1 ? vrel / sp : V3(0, -1, 0);
	const double share = std::sqrt(std::max(b.share, 0.05));
	const double r0 = std::max(wc.fire_r_span * W.span, wc.fire_r_min) * share * (0.6 + 0.4 * std::cbrt(W.fuel));   // (less fuel, smaller flames)
	const double Lx = std::max(W.length, 0.3 * W.span) * wc.fire_over_len * share, Ly = W.span * 0.18 * share;
	// how fast it goes through the air decides the flames' shape (the project lead 2026-12-17: "faster wrecks get longer,
	// thinner trails. slow tumbling wrecks need flames that don't jet out, but instead engulf and lick the airframe"):
	// jet = 1 streams them aft; 0 lets them rise on their own heat and wrap round the airframe, shorter and fuller
	const double jet = smooth01(wc.fire_slow_ms, wc.fire_fast_ms, sp);
	const int n = bi == 0 ? wc.fire_pockets : std::max(2, wc.fire_pockets / 2);
	for (int i = 0; i < n; i++) {
		if ((i + 0.5) / n > 0.25 + 0.75 * flare) continue;   // one pocket catches first, the others as it flares up
		const uint64_t hp = trail_hash(W.seed * 0x9E3779B97F4A7C15ull ^ (uint64_t(bi) << 40) ^ uint64_t(i * 7919 + 13));
		const double cyc = wc.fire_cycle_lo + (wc.fire_cycle_hi - wc.fire_cycle_lo) * ((hp & 0xFFFF) / 65535.0);
		// staggered evenly (with a little jitter): never every pocket burnt out at once - an unlit airframe far off is a
		// dark line turning ahead of the fire (the project lead 2026-12-17: "the leading tangential lines at a distance")
		const double tt = since_kill / cyc + (i + 0.4 * (((hp >> 16) & 0xFFFF) / 65535.0)) / n;
		const uint64_t c_i = uint64_t(tt);
		const double a = tt - double(c_i);   // this pocket's age in its cycle, 0..1
		const uint64_t h = trail_hash(hp ^ (c_i * 0xD1B54A32D192ED03ull));
		const uint64_t h2 = trail_hash(h ^ 0xA0761D6478BD642Full);
		auto u = [&](int k) { return k < 6 ? ((h >> (k * 10)) & 0x3FF) / 1023.0 : ((h2 >> ((k - 6) * 10)) & 0x3FF) / 1023.0; };
		// a lick of flame, rooted on the skin: mostly along the fuselage, some at the wing roots (fixed to the airframe:
		// it turns with it), torn off downstream by the air, tapering and wavering; it grows out, then lets go
		const bool wing = u(1) < 0.3;
		const double lat = wing ? (u(2) < 0.5 ? -1.0 : 1.0) * Ly * (0.25 + 0.75 * u(7)) : Ly * 0.12 * (2.0 * u(2) - 1.0);
		const V3 o = b.ax[0] * (Lx * (u(0) - 0.6)) + b.ax[1] * lat + b.ax[2] * (Ly * 0.06 * (2.0 * u(8) - 1.0));
		const double big = 0.6 + 0.9 * u(3) * u(3);
		const double age_s = a * cyc;
		const double r = r0 * big * (1.0 + 0.7 * (1.0 - jet)) * (0.45 + 0.55 * flare) * out_r;
		// burning in and out of view, never switched (the project lead 2026-12-17: the licks "flash on and off, instead of
		// burning in and out of view"): it swells in over the first third of its life, is hottest once grown, and
		// reddens and dies back over the last 40%
		const double hot = std::clamp(0.55 + 0.45 * smooth01(0.0, 0.3, a) - 0.9 * smooth01(0.35, 1.0, a), 0.0, 1.0);
		const double fade = smooth01(0.0, 0.33, a) * (1.0 - smooth01(0.6, 1.0, a)) * in_k;
		if (fade <= 0) continue;
		// downstream of the airframe, leaning off at a random angle (and more so as it lets go)
		const V3 bb0 = norm(std::fabs(dir.y) < 0.9 ? cross(dir, V3(0, 1, 0)) : cross(dir, V3(1, 0, 0))), bb1 = cross(dir, bb0);
		const double roll = 6.2832 * u(4);
		const V3 side = bb0 * std::cos(roll) + bb1 * std::sin(roll), side2 = cross(dir, side);
		const double lean = 0.1 + 0.3 * u(9) + 0.25 * smooth01(0.5, 1.0, a);
		// slow: rising off the skin (its own heat) and leaning hard round the airframe, not streaming back
		const V3 down = norm((-dir + side * lean) * jet + (V3(0, 1, 0) * 0.8 + side * (0.6 + 0.6 * u(9))) * (1.0 - jet));
		const double Lk = r * (2.5 + 3.0 * u(5)) * (0.35 + 0.65 * smooth01(0.0, 0.45, a)) * (1.0 + std::min(sp / 300.0, 0.6)) *
		                  (0.45 + 0.55 * jet);
		const double letgo = std::min(sp * wc.fire_swept_s * smooth01(0.55, 1.0, a) * a * cyc / 0.3, 0.5 * Lk);   // the root torn off (fading)
		const V3 root = b.p + o + down * letgo;
		const double wav = 6.2832 * u(10), wf = 5.0 + 4.0 * u(11);
		if (noise && P.nz.s_fire > 0 && P.nz.b_nk > 0) {   // a tongue: one tapering, wavering flame with a torn edge (tube_billow, Tube::fire)
			const int K = 5;
			auto at_s = [&](double s) { return root + down * (Lk * 1.15 * s) + (side * std::sin(wav + wf * s - 9.0 * age_s) + side2 * std::cos(wav * 1.7 + wf * 0.8 * s - 7.0 * age_s)) * (0.55 * r * s); };
			double shim = 1.0;
			if (out_on > 0) {   // (burning out: shimmer and brief flashes, as below)
				shim = 0.55 + 0.45 * std::sin(41.0 * now + 6.2832 * u(6)) * std::sin(17.0 * now + 3.1 * u(10));
				if ((trail_hash(h2 ^ (uint64_t(std::floor(now / 0.07)) * 0x9E3779B97F4A7C15ull)) & 0xFF) < 32) shim *= 2.2;
			}
			for (int j = 0; j < K; j++) {
				const double s0 = double(j) / K, s1 = double(j + 1) / K, sm = 0.5 * (s0 + s1);
				Tube F{};
				F.a = at_s(s0); F.b = at_s(s1);
				F.s = BILLOW_S * r * (0.75 * std::pow(1.0 - sm, 0.7) + 0.1) * (0.55 + 0.45 * smooth01(0.0, 0.3, a));
				const double hj = std::clamp(hot * (1.0 - 0.6 * sm), 0.0, 1.0);
				double hue = std::clamp(0.25 + 0.75 * (1.0 - hj), 0.0, 1.0); hue += (1.0 - hue) * out_red;
				F.em = glow_color(hue) * (wc.fire_glow * 0.5 * std::pow(hj, 1.2) * fade * (0.7 + 0.6 * u(6)) * out_k * shim / (1.7725 * F.s) * 1.6);
				F.fire = true; F.lit = 0; F.nk = P.nz.b_nk; F.lvl = 0;
				F.rho = 0.28 * wc.fire_glow * std::pow(hj, 1.2) * fade * out_k / (1.7725 * F.s); F.col = V3(0.95, 0.46, 0.12) * hj;   // (it hides what is behind it)
				const double so = double(h2 % 4096), st = 0.7 * F.nk * Lk / std::max(r, 1e-3) / K;   // (streaming: the tongue runs on past its root)
				F.no = V3(so + st * j - std::fmod(60.0 * age_s, 4096.0), so + st * (j + 1) - std::fmod(60.0 * age_s, 4096.0), 20.0 * age_s);
				F.ja = F.jb = std::min(0.5 * len(F.b - F.a), F.s);
				P.tubes.push_back(F);
			}
			continue;
		}
		const int K = 4;
		const V3 a2 = down;
		for (int j = 0; j < K; j++) {
			const double sj = double(j) / (K - 1);
			const double wv = std::sin(wav + wf * sj - 9.0 * age_s);
			const V3 c = root + down * (Lk * (0.12 + 0.85 * sj)) + (side * wv + side2 * std::cos(wav * 1.7 + wf * 0.8 * sj - 7.0 * age_s)) * (0.45 * r * sj);
			const double rj = r * (1.0 - 0.6 * sj) * (0.55 + 0.45 * smooth01(0.0, 0.3, a)) * (1.0 + 0.4 * sj * a);
			const V3 a0 = norm(side * std::cos(wv) + side2 * std::sin(wv)), a1 = cross(a2, a0);
			const V3 axes[3] = {a0, a1, a2};
			const V3 sig(rj, rj * (0.55 + 0.35 * u(6)), std::max(rj, Lk / K * 0.75));
			const double hj = std::clamp(hot * (1.0 - 0.45 * sj), 0.0, 1.0);   // hottest at the root, redder at the tip
			Blob B;
			B.c = c;
			make_M(axes, sig, B.M);
			B.rho = wc.fire_density * (0.15 + 0.85 * (1.0 - hj)) * fade / std::max(rj, 0.5);
			const V3 soot(0.03, 0.028, 0.027);
			B.alb = soot;
			B.col = L.lit(soot);
			double hue = std::clamp(0.3 + 0.7 * (1.0 - hj), 0.0, 1.0);
			double shim = 1.0;
			if (out_on > 0) {   // shimmer (two beating flickers, its own phase) and brief flashes (~1 in 8 of 70 ms windows)
				shim = 0.55 + 0.45 * std::sin(41.0 * now + 6.2832 * u(6)) * std::sin(17.0 * now + 3.1 * u(10));
				uint64_t hf = h2 ^ (uint64_t(std::floor(now / 0.07)) * 0x9E3779B97F4A7C15ull) ^ uint64_t(j);
				hf ^= hf >> 31; hf *= 0xBF58476D1CE4E5B9ull; hf ^= hf >> 29;
				if ((hf & 0xFF) < 32) shim *= 2.2;
				hue = hue + (1.0 - hue) * out_red;
			}
			B.em = glow_color(hue) * (wc.fire_glow * std::pow(hj, 1.4) * fade * (0.7 + 0.6 * u(6)) * out_k * shim / std::max(rj / 3.0, 0.5));
			if (noise) { B.seed = double(((h2 >> 40) + uint64_t(j) * 97) % 4096); B.churn = 1.2 * age_s; }   // under CRISP_SEED: ordinary detail
			B.key = uint32_t(W.seed) + 1000u + uint32_t(bi * 256 + i * K + j);
			P.blobs.push_back(B);
		}
	}
}

// a box round the fireball now
inline void fireball_bounds(const Wreck& W, double now, const WreckCfg& wc, V3& lo, V3& hi)
{
	for (auto& Lb : W.lobes) {   // a lobe let go drifts behind its wreck: its own place
		const WreckBody& b = W.bodies[std::min<size_t>(Lb.body, W.bodies.size() - 1)];
		const double age = now - b.t_ign - Lb.delay;
		if (age < 0 || age > Lb.life) continue;
		V3 d; double sp, sw;
		const V3 c = lobe_centre(W, Lb, age, wc, d, sp, sw) + V3(0, 2.0 * age * age, 0);
		const double m = 3.0 * Lb.R * 1.35 * wc.stretch_max + 10.0;
		lo = V3(std::min(lo.x, c.x - m), std::min(lo.y, c.y - m), std::min(lo.z, c.z - m));
		hi = V3(std::max(hi.x, c.x + m), std::max(hi.y, c.y + m), std::max(hi.z, c.z + m));
	}
	for (auto& b : W.bodies) {   // (the burning pockets fit in it too)
		const double sp = len(b.v - W.wind);
		const double m = wc.spread * W.span * 1.6 + 2.5 * std::max(wc.r_span * W.span, wc.r_min) * 1.35 + sp * (wc.lag_s * 1.6 + 0.9) + 10.0;
		lo = V3(std::min(lo.x, b.p.x - m), std::min(lo.y, b.p.y - m), std::min(lo.z, b.p.z - m));
		hi = V3(std::max(hi.x, b.p.x + m), std::max(hi.y, b.p.y + m), std::max(hi.z, b.p.z + m));
	}
}

// ---------------------------------------------------------------------------------------------------------------- debris
// Streamers and showers of sparks falling off a burning wreck and its pieces (the project lead 2026-12-17). Each is
// thrown off with what shed it, then falls with drag towards its own (low) terminal speed in air moving with the wind:
// the closed form below, so a frame draws everything from the time alone - no state, the same at any frame rate.
// Shedding tails off logarithmically over the fall: n(t) = rate x tail x ln(1 + t / tail) shed by t.
// A spark is a short hot streak, never a flash: it comes in dim-yellow over 40 ms, cools to orange and dull red and
// goes dark as it falls behind (hot debris, not a squib). A streamer is a burning fragment: a glowing head with a thin
// smoke trail, shedding sparks of its own (more than the wreck sheds) as it burns down.
inline V3 debris_fall(const V3& p0, const V3& v0, const V3& wind, double vt, double t)
{
	const double td = vt / 9.81;
	const V3 vinf = wind + V3(0, -vt, 0);
	return p0 + vinf * t + (v0 - vinf) * (td * (1.0 - std::exp(-t / td)));
}
// where a body's smoke emitter was at time t, and how fast it went (from its trail's samples); false = not known
inline bool debris_src(const LiveTrail& T, double t, V3& p, V3& v)
{
	if (T.s.empty() || t < T.s.front().t) return false;
	size_t lo = 0, hi = T.s.size() - 1;
	if (t >= T.s[hi].t) { p = T.s[hi].p + T.s[hi].v * std::min(t - T.s[hi].t, 0.25); v = T.s[hi].v; return t - T.s[hi].t < 0.5; }
	while (hi - lo > 1) { const size_t m = (lo + hi) / 2; if (T.s[m].t <= t) lo = m; else hi = m; }
	const double f = std::clamp((t - T.s[lo].t) / std::max(T.s[hi].t - T.s[lo].t, 1e-6), 0.0, 1.0);
	p = T.s[lo].p + (T.s[hi].p - T.s[lo].p) * f; v = T.s[lo].v + (T.s[hi].v - T.s[lo].v) * f;
	return true;
}
// L == nullptr: the shapes' places only (bounds)
inline void debris_primitives(const Wreck& W, size_t bi, double now, const WreckCfg& wc, const Light* L, Prims& P)
{
	if (!wc.debris_on || bi >= W.bodies.size() || !W.burns) return;
	const WreckBody& b = W.bodies[bi];
	if (!b.trail) return;
	const LiveTrail& T = *b.trail;
	const double t0 = b.debris_t;   // its shedding starts a while after its own fire caught (WreckCfg debris_after)
	const double age = now - t0;
	if (age <= 0) return;
	double shed_end = b.landed_t >= 0 ? b.landed_t - t0 : 1e30;   // down: nothing more shed
	if (b.burn_end > 0) shed_end = std::min(shed_end, b.burn_end - t0);   // a piece burnt out: nothing more shed
	const double sz = std::clamp(std::sqrt(W.span * std::sqrt(std::max(b.share, 0.05)) / 12.0), 0.5, 2.5);
	const uint64_t seed = W.seed ^ (uint64_t(bi + 1) * 0xD1B54A32D192ED03ull);
	auto uh = [](uint64_t h, int j) { return double((h >> (j * 16)) & 0xFFFF) / 65535.0; };
	// events of a log-tailing schedule alive at `age` (born within `keep` s): fn(k, born)
	auto schedule = [&](double rate, double tail, double keep, uint64_t salt, auto&& fn) {
		if (rate <= 0) return;
		const double Rt = rate * tail;
		auto N = [&](double t) { return Rt * std::log1p(std::max(t, 0.0) / tail); };
		const long k0 = long(std::floor(N(age - keep))), k1 = long(std::floor(N(std::min(age, shed_end))));
		for (long k = std::max(k0, 0L); k <= k1 && k - k0 < 4000; k++) {
			const uint64_t h = trail_hash(uint64_t(k) * 0x9E3779B97F4A7C15ull ^ seed ^ salt);
			const double born = tail * std::expm1((double(k) + uh(h, 3)) / Rt);
			if (born > age || born < age - keep || born > shed_end) continue;
			fn(h, born);
		}
	};
	auto tube = [&](const V3& a, const V3& c, double r, double rho, const V3& col, const V3& em) {
		Tube t{a, c, r, rho, col, em};
		P.tubes.push_back(t);
	};
	// one spark: a bit of hot debris shed at `born` (s after the fire caught) from p0, moving with vsrc. It keeps the
	// source's speed for an instant and is slowed by the air towards its own small falling speed - so it drops away
	// behind and below, slowing, never thrown outwards; it glows for a few seconds, cooling to dull red (the project
	// lead 2026-12-17: "like the detonation pieces, but falling away and slowing, glowing only for a few seconds
	// instead of expanding radially")
	auto spark = [&](uint64_t h, double born, const V3& p0, const V3& vsrc) {
		const double life = wc.sp_life_lo + (wc.sp_life_hi - wc.sp_life_lo) * uh(h, 0);
		const double e = age - born;
		if (e < 0 || e > life) return;
		const uint64_t h2 = trail_hash(h ^ 0x5851F42D4C957F2Dull);
		const V3 jit = norm(V3(uh(h2, 0) - 0.5, uh(h2, 1) - 0.8, uh(h2, 2) - 0.5));   // a nudge, mostly down
		const V3 v0 = vsrc + jit * (wc.sp_dv * (0.3 + 0.7 * uh(h, 1)));
		const double vt = wc.sp_vt_lo + (wc.sp_vt_hi - wc.sp_vt_lo) * uh(h, 2);
		const V3 pa = debris_fall(p0, v0, W.wind, vt, e);
		// its streak: where it was a shutter ago (moving with the air it streaks; slowed, it is a dot)
		V3 pb = debris_fall(p0, v0, W.wind, vt, std::max(e - wc.sp_shutter_s, 0.0));
		if (len(pb - pa) > 3.0) pb = pa + norm(pb - pa) * 3.0;
		if (len(pb - pa) < 0.04) pb = pa + V3(0, 0.04, 0);
		const double k = e / life;
		const double hue = std::clamp(0.35 + 0.5 * k + 0.2 * (uh(h2, 3) - 0.5), 0.0, 1.0);   // orange -> deep red
		const double I = wc.sp_glow * smooth01(0.0, 0.05, e) * std::pow(1.0 - k, 1.3) * (0.6 + 0.8 * uh(h2, 2));
		tube(pb, pa, 0.05 * (0.6 + 0.8 * uh(h2, 1)), 0.0, V3(), L ? glow_color(hue) * I : V3());
	};
	// streamers: molten pieces of the burning aircraft dropping off (the project lead 2026-12-17: "thin, whispy smoke
	// trails that eminate from what looks like molten pieces of burning aircraft falling off. They only initiate AFTER
	// the light up"). Each is a small white-hot drop with a short tongue of flame behind it, cooling as it burns down,
	// trailing a thin broken wisp of smoke that drifts off with the wind - its own, not a burst's blast-thrown trail.
	const V3 st_alb(0.16, 0.15, 0.14);
	const double st_keep = wc.st_burn_hi + wc.st_smoke_s;
	schedule(wc.st_rate * sz, wc.st_tau, st_keep, 0x57AE, [&](uint64_t h, double born) {
		V3 p0, vs;
		if (!debris_src(T, t0 + born, p0, vs)) return;
		const double burn = wc.st_burn_lo + (wc.st_burn_hi - wc.st_burn_lo) * uh(h, 0);
		const double e = age - born;
		if (e > burn + wc.st_smoke_s) return;
		const uint64_t h2 = trail_hash(h ^ 0x2545F4914F6CDD1Dull);
		const V3 dir = norm(V3(uh(h2, 0) - 0.5, uh(h2, 1) - 0.7, uh(h2, 2) - 0.5));   // let go of, mostly falling
		const V3 v0 = vs + dir * (wc.st_dv * (0.4 + 0.6 * uh(h, 1)));
		const double vt = wc.st_vt_lo + (wc.st_vt_hi - wc.st_vt_lo) * uh(h, 2);
		const double sz_p = 0.6 + 0.8 * uh(h2, 2);   // this drop's size
		// its wisp: laid behind the drop while it burns, then drifting, spreading and thinning; broken into strands
		const double dt = 0.12;
		const double t_hi = std::min(e, burn), t_lo = std::max(0.0, e - wc.st_smoke_s);
		V3 prev;
		bool have = false;
		for (double tj = std::floor(t_hi / dt) * dt; tj >= t_lo - 1e-9; tj -= dt) {
			const double since = e - tj;
			const V3 q = debris_fall(p0, v0, W.wind, vt, tj) + W.wind * since + V3(0, -0.2 * since, 0);
			if (have) {
				const uint64_t hj = trail_hash(h2 ^ uint64_t(std::llround(tj / dt)) * 0x9E3779B97F4A7C15ull);
				const double strand = uh(hj, 0) < 0.22 ? 0.0 : (0.35 + 0.65 * uh(hj, 1));   // gaps and thinner strands
				const double r = (wc.st_wisp_m + wc.st_wisp_grow * std::sqrt(since)) * sz_p;
				const double life_k = 1.0 - since / wc.st_smoke_s;
				const double rho = wc.st_smoke * strand * life_k * life_k * (1.0 - 0.6 * tj / burn) / std::max(r, 0.1);
				if (rho > 1e-4) {
					Tube t{q, prev, r, rho, L ? L->lit(st_alb) : V3(), V3()};
					t.nk = 16.0 / std::max(2.0 * r, 0.25);   // ragged, wispy edges (the trails' bulges)
					// tube_erosion's coordinates (as damage_trail.hpp bulges): along = each end's distance from where the
					// piece started, in noise units (adjacent segments share their ends), roll = one angle per piece. (Was a
					// 3-D offset from the older lookup: up to ~60 texels in one segment - "tiger striping" on the streamers)
					const double k_al = t.nk / 8.0, off = double(h % 997) * 3.1;   // (8: damage_smoke.bulge_along_stretch as shipped)
					const double ua = len(q - p0) * k_al + off, ub = len(prev - p0) * k_al + off, base = 8192.0 * std::floor(std::min(ua, ub) / 8192.0);
					t.no = V3(ua - base, ub - base, std::fmod(double(h % 6283) * 0.001, 6.283185));
					P.tubes.push_back(t);
				}
			}
			prev = q; have = true;
		}
		if (e >= burn) return;
		// the molten drop: small, white-hot, flickering, cooling to orange as it burns down; a short tongue of flame
		// behind it in the air flowing past
		const double k = e / burn;
		const V3 pa = debris_fall(p0, v0, W.wind, vt, e);
		const V3 va = W.wind + V3(0, -vt, 0) + (v0 - W.wind - V3(0, -vt, 0)) * std::exp(-e * 9.81 / vt);
		const V3 rel = va - W.wind;
		const V3 back = len(rel) > 0.5 ? -norm(rel) : V3(0, 1, 0);
		const double flick = 0.75 + 0.25 * std::sin(31.0 * e + 6.28 * uh(h2, 3)) * std::sin(17.0 * e + 3.1 * uh(h2, 1));
		const double I = wc.st_glow * smooth01(0.0, 0.08, e) * std::pow(1.0 - k, 0.6) * flick;
		const double rd = wc.st_head_m * sz_p;
		const V3 pb = pa + back * std::max(rd, std::min(len(rel) * 0.03, 1.0));   // its streak
		tube(pb, pa, rd, 0.0, V3(), L ? glow_color(0.1 + 0.5 * k) * I : V3());
		const double Lf = wc.st_flame_m * sz_p * (1.0 - k) * std::clamp(len(rel) / 30.0, 0.3, 1.0);
		if (Lf > 0.1) tube(pa + back * (0.3 * rd), pa + back * (Lf + rd), rd * 2.2, 0.0, V3(), L ? glow_color(0.5 + 0.3 * k) * (0.35 * I) : V3());
		// its sparks: shed behind it, fewer as it burns down
		const double rate = wc.sp_st_rate;
		if (rate > 0) {
			const long n0 = long(std::floor(std::max(e - wc.sp_life_hi, 0.0) * rate)), n1 = long(std::floor(e * rate));
			for (long n = n0; n <= n1; n++) {
				const uint64_t hs = trail_hash(uint64_t(n) * 0xBF58476D1CE4E5B9ull ^ h);
				const double bs = (double(n) + uh(hs, 3)) / rate;
				if (bs > e || bs > burn || uh(hs, 2) * 0.999 < bs / burn * 0.85) continue;
				const double f = std::exp(-bs * 9.81 / vt);
				spark(hs, born + bs, debris_fall(p0, v0, W.wind, vt, bs), v0 * f + (W.wind + V3(0, -vt, 0)) * (1.0 - f));
			}
		}
	});
	// sparks straight off the airframe
	schedule(wc.sp_rate * sz, wc.sp_tau, wc.sp_life_hi, 0x5A4C, [&](uint64_t h, double born) {
		V3 p0, vs;
		if (!debris_src(T, t0 + born, p0, vs)) return;
		spark(h, born, p0, vs);
	});
}
inline void debris_bounds(const Wreck& W, size_t bi, double now, const WreckCfg& wc, V3& lo, V3& hi)
{
	Prims P;
	debris_primitives(W, bi, now, wc, nullptr, P);
	for (auto& t : P.tubes) {
		for (const V3& p : {t.a, t.b}) {
			lo = V3(std::min(lo.x, p.x - t.s), std::min(lo.y, p.y - t.s), std::min(lo.z, p.z - t.s));
			hi = V3(std::max(hi.x, p.x + t.s), std::max(hi.y, p.y + t.s), std::max(hi.z, p.z + t.s));
		}
	}
}

// the fire lights the smoke round it (the project lead 2026-12-17: "our smoke needs to follow illumination of the fire
// layer"): each glowing shape is a light, its strength its glow x its size, falling off past ~2 radii; every smoke
// shape of the shot picks up k x the light where it sits (as its own glow, per unit of its depth like any glow). The
// brightest 32 lights only. Smoke away from the fire stays dark; when the fire dies, so does its light.
inline void fire_light(Prims& P, double k)
{
	if (k <= 0) return;
	struct Lt { V3 c, col; double R2; };
	std::vector<Lt> ls;
	auto mx = [](const V3& v) { return std::max({v.x, v.y, v.z}); };
	for (auto& b : P.blobs) {
		if (mx(b.em) <= 1e-3) continue;
		const double r = std::cbrt(1.0 / std::sqrt(std::max(b.M[0][0] * b.M[1][1] * b.M[2][2], 1e-18)));   // ~ its radius
		ls.push_back({b.c, b.em * std::max(r / 3.0, 0.5), 4.0 * r * r});
	}
	for (auto& t : P.tubes)
		if (mx(t.em) > 1e-3) ls.push_back({(t.a + t.b) * 0.5, t.em * std::max(t.s / 3.0, 0.5) * std::min(len(t.b - t.a) / std::max(2.0 * t.s, 1e-3), 4.0) * (t.fire ? 2.0 : 1.0), (t.fire ? 36.0 : 4.0) * std::max(t.s * t.s, 0.25)});   // (a flame's core and sleeve are thinner than the fire they stand for: it shines as far as that)
	if (ls.empty()) return;
	if (ls.size() > 32) {
		std::nth_element(ls.begin(), ls.begin() + 32, ls.end(), [&](const Lt& a, const Lt& b) { return mx(a.col) * a.R2 > mx(b.col) * b.R2; });
		ls.resize(32);
	}
	auto at = [&](const V3& x) {
		V3 s;
		for (auto& l : ls) { const V3 dd = x - l.c; s += l.col * (l.R2 / (dot(dd, dd) + l.R2)); }
		return s;
	};
	for (auto& b : P.blobs) {
		if (b.rho <= 0 || mx(b.em) > 1e-3) continue;
		const double r = std::cbrt(1.0 / std::sqrt(std::max(b.M[0][0] * b.M[1][1] * b.M[2][2], 1e-18)));
		b.em += at(b.c) * (k / std::max(r / 3.0, 0.5));
	}
	for (auto& t : P.tubes) {
		if (t.rho <= 0 || mx(t.em) > 1e-3) continue;
		// (a plume by its physics is as wide as the air has made it already in the flames: it shines by the soot in it, not
		// by its width - thin, it let a bright furry sleeve stand round the fire)
		if (t.fire) continue;
		const double th = t.soot && t.lit >= 0 ? 0.35 * (1.0 - std::exp(-t.rho * t.s)) : 1.0;
		t.em += at((t.a + t.b) * 0.5) * (k * th / std::max(t.s / 3.0, 0.5));
	}
}

// ---------------------------------------------------------------- the crash-site fire
// Where the main wreck came down with fuel to burn (the project lead 2026-12-17: "Replace the post crash fire with our own
// effect"): a pool of burning fuel spread over the impact - flame tongues that swell up, lean with the wind and die back,
// staggered so the pool never goes dark - and a column of black smoke that rises fast off the heat, slows as it cools,
// leans downwind, spreads and thins. It flares up over flare_s, burns crash_burn(wc) (longer with more fuel), dies down
// over the last decline_last of it, then smoulders: greyer, thinner smoke for smoulder_s, no flames. Every puff and tongue
// is placed from its own birth time (no state), so the plume is the same whenever it is drawn.
inline double splash_rho(const WreckCfg& wc, double k) { return wc.splash_density * k; }
// the smoke off the burning slick as one sheet (wreck.crash.smoke.line; the project lead 2026-12-18: "make the fire
// along the impact path one continuous area, along with the smoke instead of multiple samples", "the smoke still isn't
// mushrooming enough"). Every line_every_s a parcel of smoke as long as the slick has burnt leaves the ground and rides
// the fire's plume up; the plume slows toward its ceiling (where the hot air runs out of lift) and the smoke spreads
// out there: the mushroom. Each parcel is a few tube pieces along the slick, wandering, with billow noise.
inline void crash_smoke_primitives(const Wreck& W, double now, const WreckCfg& wc, const DamageCfg& dc, const Light& L, Prims& P, bool noise)
{
	if (!wc.crash_on || !wc.line_smoke || !W.crashed()) return;
	const WreckBody& b = W.bodies[0];
	const std::vector<CrashPoint> pts = crash_points(W, wc);
	if (pts.empty()) return;
	const double Lp = pts.back().s, t0 = b.landed_t, burn0 = W.crash_burn(wc), life = wc.crash_smoke_life;
	const double fk = std::sqrt(std::max(W.fuel, 0.05));
	const double z0 = std::max(pts[0].size, 4.0);   // (the plume's source: the fire's size)
	const double H = wc.line_ceiling_m + wc.line_ceiling_per_m * z0 * fk;   // its ceiling
	const V3 wind(W.wind.x, 0.0, W.wind.z);
	const V3 fwd = W.crash_dir, side = norm(cross(W.crash_dir, V3(0, 1, 0)));
	auto hsh = [&](uint64_t k) { k ^= W.seed * 0xD6E8FEB86659FD93ull; k += 0x632BE59BD9B4E019ull; k = (k ^ (k >> 30)) * 0xBF58476D1CE4E5B9ull; k = (k ^ (k >> 27)) * 0x94D049BB133111EBull; return k ^ (k >> 31); };
	auto u = [&](uint64_t h, int k) { return double((h >> ((k % 6) * 10)) & 0x3FF) / 1023.0; };
	const double es = wc.line_every_s;
	const int64_t j_new = int64_t(std::floor((now - t0) / es)), j_old = std::max<int64_t>(0, int64_t(std::floor((now - life - t0) / es)));
	const double w0 = wc.crash_rise_ms * (0.7 + 0.3 * fk);
	for (int64_t j = j_old; j <= j_new; j++) {
		const double tj = t0 + double(j) * es, a = now - tj;
		if (a < 0 || a > life) continue;
		// (older smoke in pairs and fours: every 2nd parcel past 20 s, every 4th past 45 s, each standing for the ones
		// left out - the same smoke, half and a quarter the pieces to draw)
		const int lod = a > 45.0 ? 4 : a > 20.0 ? 2 : 1;
		if (j % lod != 0) continue;
		// how hard the slick burnt when this parcel left it, and how much of it was alight
		const double ab = tj - t0;
		const double fire = ab > burn0 + wc.crash_smoulder_s ? 0.0 : ab > burn0 ? 0.3 * (1.0 - smooth01(burn0, burn0 + wc.crash_smoulder_s, ab))
		                  : smooth01(0.0, wc.crash_flare_s, ab) * (1.0 - smooth01(burn0 * (1.0 - wc.crash_decline), burn0, ab)) * 0.8 + 0.2;
		if (fire <= 0.01) continue;
		const double Lb = Lp > 1.0 ? Lp * (1.0 - std::exp(-ab / wc.front_tau_s)) : 0.0;
		// up the plume to its ceiling: fast off the fire (plume_z), slowing toward H and stopping there
		const double zf = plume_z(w0 * (0.5 + 0.5 * fire), z0, a);
		const double z = H * std::tanh(zf / H);
		const double stall = std::max(0.0, zf - z);   // (how far it "would" have risen: the lift it has run out of)
		// wider as it rises (entrainment), and spreading out fast once it stalls at the ceiling - the mushroom's cap
		const double r = 0.7 * z0 + PLUME_SPREAD * z + wc.line_spread_ms * stall / std::max(w0, 1.0) * 1.5 + 0.02 * a * a;
		const V3 drift = wind * (a - 3.0 * (1.0 - std::exp(-a / 3.0)));
		const double r0 = 0.7 * z0;
		const double fin = smooth01(0.0, 1.0, a), fout = 1.0 - smooth01(0.65 * life, life, a);
		const double rho = wc.crash_smoke_dens * fire * fin * fout * std::pow(r0 / r, 1.5) / std::max(r0, 0.5) * (0.6 + 0.4 * fk) * std::sqrt(double(lod));
		if (rho * r < 5e-4) continue;
		const uint64_t hj = hsh(uint64_t(j) * 7919u + 13u);
		const double g = wc.crash_smoke_alb + (wc.crash_smoulder_alb - wc.crash_smoke_alb) * (ab > burn0 ? 1.0 : 0.3 * smooth01(10.0, life, a));
		const V3 col = L.lit(V3(g * 1.02, g, g * 0.97));
		// along the burnt length (at least a short piece over the impact), in pieces that wander on their own
		const int NS = Lb > 2.0 * r ? std::clamp(int(Lb / std::max(r, 5.0)) + 1, 2, 5) : 1;
		V3 prev;
		for (int q = 0; q <= NS; q++) {
			const double sq = NS > 0 ? Lb * q / NS : 0.0;
			const uint64_t hq = hsh(hj ^ (uint64_t(q) * 0x9E3779B97F4A7C15ull));
			V3 p = b.p + fwd * sq + side * ((u(hq, 0) - 0.5) * 0.6 * r) + V3(0, z + r * 0.3 * (u(hq, 1) - 0.5), 0) + drift;
			p = p + fwd * ((u(hq, 2) - 0.5) * 0.4 * r);
			if (q > 0 || NS == 1) {
				Tube Tb{};
				Tb.a = q > 0 ? prev : p; Tb.b = NS == 1 ? p + side * (0.3 * r) : p;
				Tb.s = r; Tb.rho = rho; Tb.col = col; Tb.em = V3();
				if (noise && dc.bulge_radii > 0) {
					Tb.nk = 16.0 / dc.bulge_radii;
					const double seed_off = double(W.seed % 997) * 3.1 + double(j % 64) * 11.0;
					const double ua = seed_off, ub = seed_off + len(Tb.b - Tb.a) / std::max(r, 1.0) * Tb.nk / std::max(dc.bulge_along_stretch, 1.0);
					// the billows roll up the plume's sides: turning round the sheet's long axis at the plume's own rate,
					// its rise over its radius - fast low down, slowing as it reaches the ceiling (the project lead
					// 2026-12-18: "i need to see the billows rising and rolling too")
					const double roll = 1.6 * (z + 0.5 * stall) / std::max(r, 2.0);
					Tb.no = V3(ua, ub, std::fmod(6.2832 * u(hj, 3) + roll, 6283.0));
				}
				P.tubes.push_back(Tb);
				if (NS == 1) break;
			}
			prev = p;
		}
	}
}
// the impact's burst (when wreck.crash.splash.burst): the fuel thrown off the ground and igniting - where, how fast
// (on along its way with its ground speed, up with its sink rate reflected: off the ground, never into it), how big
inline bool crash_burst(const Wreck& W, const WreckCfg& wc, V3& pos, V3& vel, double& kg)
{
	if (!wc.crash_on || !wc.splash_burst || !W.crashed()) return false;
	pos = W.bodies[0].p + V3(0, 2.0, 0);
	vel = W.crash_dir * (std::min(W.crash_vh, 150.0) * 0.5) + V3(0, std::min(W.crash_vy, 80.0) * 0.4 + 5.0, 0);
	const double sk = std::max(W.span, 6.0) / 12.0;
	kg = std::clamp(wc.splash_burst_kg * sk * sk * sk * std::max(W.fuel, 0.1), 10.0, 3000.0);
	return true;
}
// the smoke off the fires on the impact path: one damage-smoke trail per fire, laid from the ground while it burns and
// smoulders, rising off the heat and carried by the wind. Trails it starts are named in `born` (the core draws them).
inline void crash_smoke_feed(const Wreck& W, const WreckCfg& wc, const DamageCfg& dc, double now, std::vector<std::shared_ptr<LiveTrail>>& trails, std::vector<size_t>* born = nullptr)
{
	if (!wc.crash_on || !W.crashed() || !dc.on || wc.line_smoke) return;
	const std::vector<CrashPoint> pts = crash_points(W, wc);
	if (trails.size() < pts.size()) trails.resize(pts.size());
	const double fk = std::sqrt(std::max(W.fuel, 0.05));
	for (size_t k = 0; k < pts.size(); k++) {
		const CrashPoint& cp = pts[k];
		const double a = now - cp.t_ign;
		if (a < 0) continue;
		const double end = cp.burn + wc.crash_smoulder_s * (k == 0 ? 1.0 : 0.5);
		auto& T = trails[k];
		if (a > end) { if (T && !T->ended) T->ended = true; continue; }
		if (!T) {
			T = std::make_shared<LiveTrail>();
			T->seed = W.seed * 31ull + 0xC5A5ull + uint64_t(k) * 7919ull;
			T->emit_s = 0.5;   // (a parcel every half second: each rides the plume up on its own - the billows)
			T->dens_x = wc.path_smoke_x * (0.35 + 0.65 * W.fuel) * (k == 0 ? 1.0 : 0.6);
			if (born) born->push_back(k);
		}
		if (T->ended) continue;
		const double fire = a > cp.burn ? 0.0 : smooth01(0.0, wc.crash_flare_s, a) * (1.0 - smooth01(cp.burn * (1.0 - wc.crash_decline), cp.burn, a));
		const bool smoulder = fire < 0.3 && a > 0.5 * cp.burn;
		T->rise_ms = wc.crash_rise_ms * (smoulder ? 0.35 : 0.4 + 0.6 * std::max(fire, 0.3)) * (0.7 + 0.3 * fk);   // (the plume's updraft at the fire)
		T->rise_tau = std::max(cp.size, 4.0);   // (the plume's source: the fire's own size)
		AirIn A;
		A.id = (W.id << 6) + uint64_t(k) + (1ull << 60);
		A.kind = 1; A.t = now; A.type = W.type;
		A.p = cp.p + V3(0, 1.0, 0); A.v = V3(); A.f = V3(1, 0, 0); A.wind = W.wind;
		A.length = 1e-6;
		// the falling wreck's own smoke (the project lead 2026-12-18: "just reuse the smoke we have from the falling wreck"),
		// rising off the fire instead of settling; each source as wide as its stretch of the slick, so they merge
		A.span = std::max(wc.path_step_m * 1.2, std::max(cp.size * 2.0, 6.0));
		A.damage = 1.0;
		T->dens_x = wc.path_smoke_x * (0.35 + 0.65 * W.fuel) * (k == 0 ? 1.0 : 0.6) * (smoulder ? 0.35 : 0.4 + 0.6 * std::max(fire, 0.3));
		trail_feed(*T, A, dc);
	}
}
inline void crash_primitives(const Wreck& W, double now, const WreckCfg& wc, const Light& L, Prims& P, bool noise)
{
	if (!wc.crash_on || !W.crashed()) return;
	const WreckBody& b = W.bodies[0];
	if (now < b.landed_t || now > W.crash_end(wc)) return;
	const V3 wind(W.wind.x, 0.0, W.wind.z);
	const double ws = len(wind);
	const V3 wdir = ws > 0.1 ? wind / ws : V3(1, 0, 0);
	const double fk = std::sqrt(std::max(W.fuel, 0.05));
	auto hsh = [&](uint64_t k) { k ^= W.seed * 0x9E3779B97F4A7C15ull; k += 0x632BE59BD9B4E019ull; k = (k ^ (k >> 30)) * 0xBF58476D1CE4E5B9ull; k = (k ^ (k >> 27)) * 0x94D049BB133111EBull; return k ^ (k >> 31); };
	// (six 10-bit draws per hash; past those, a fresh hash: a shift of 64 bits or more is undefined)
	auto u01 = [&](uint64_t h, int k) { const uint64_t x = k < 6 ? h : hsh(h + uint64_t(k)); return double((x >> ((k % 6) * 10)) & 0x3FF) / 1023.0; };
	const std::vector<CrashPoint> pts = crash_points(W, wc);
	const V3 fwd = W.crash_dir, side = norm(cross(W.crash_dir, V3(0, 1, 0)));
	uint32_t slot = 0;
	for (size_t k = 0; k < pts.size(); k++) {
		const CrashPoint& cp = pts[k];
		const double a = now - cp.t_ign;
		if (a < 0) continue;
		// ---- the splash: the fuel thrown along the ground, igniting - a burning sheet, then a mushroom rising off it
		const double life = wc.splash_s * (k == 0 ? 1.0 : 0.25);   // (along the path: the burning sheet only, as the front passes)
		const double R0 = std::max(wc.splash_r_span * std::max(W.span, 8.0) * fk * (k == 0 ? 1.0 : 0.55), 4.0);
		if (a < life && wc.splash_s > 0) {
			const double hot = 1.0 - smooth01(0.25, 2.6, a);
			const double fin = smooth01(0.0, 0.12, a), fout = 1.0 - smooth01(0.6 * life, life, a);
			const double drift = ws * 0.6 * a;
			// thrown off the ground, not into it (the project lead 2026-12-18: "the vector for the impact needs to 'bounce' off
			// the ground"): on along its way with its ground speed and up with its sink rate reflected, both damped fast
			const double thr_f = std::min(W.crash_vh, 120.0) * 0.45 * 0.8 * (1.0 - std::exp(-a / 0.8)) * (k == 0 ? 1.0 : 0.5);
			const double thr_u = std::min(W.crash_vy, 80.0) * 0.35 * 0.6 * (1.0 - std::exp(-a / 0.6)) * (k == 0 ? 1.0 : 0.5);
			const V3 thrown = fwd * thr_f + V3(0, thr_u, 0);
			auto put = [&](const V3& c, const V3 axes[3], const V3& sig, double rho, double em_k, double hue_add, uint32_t salt) {
				Blob B;
				B.c = c;
				make_M(axes, sig, B.M);
				const double rr = std::max(std::min({sig.x, sig.y, sig.z}), 0.5);
				B.rho = rho / rr;
				const double g = 0.035 + 0.05 * smooth01(1.5, life, a);
				B.alb = V3(g * 1.02, g, g * 0.97);
				B.col = L.lit(B.alb);
				B.em = glow_color(std::clamp(0.15 + 0.8 * (1.0 - hot) + hue_add, 0.0, 1.0)) * (wc.splash_glow * em_k / std::max(rr / 4.0, 0.5));
				if (noise) { B.seed = double((W.seed + salt) % 4096); B.churn = 0.9 * a; }
				B.key = uint32_t(W.seed) + 60000u + salt;
				B.slot = 200u + (slot++ % 200u);
				P.blobs.push_back(B);
			};
			// the burning sheet: flat along the ground, stretched along the path, for its first moments
			if (a < 1.6) {
				const double sh = 1.0 - smooth01(0.5, 1.6, a);
				const double Ls = std::max(wc.path_step_m * 0.7, R0) * (0.6 + 0.6 * smooth01(0.0, 0.4, a));
				const V3 axes[3] = {fwd, side, V3(0, 1, 0)};
				put(cp.p + fwd * (0.3 * Ls + 0.5 * thr_f) + V3(0, 1.5 + 0.3 * thr_u, 0), axes, V3(Ls, R0 * 0.9, 2.0 + 2.0 * a), splash_rho(wc, 0.05) * sh * fin, std::pow(hot, 1.2) * sh * fin, 0.0, uint32_t(k) * 64u + 1u);
			}
			// the mushroom (at the impact only - the project lead 2026-12-18: "one long slick that burns", not a row of fires):
			// a stem off the ground into a rising cap that rolls outward, flame cooling to black smoke
			if (k == 0 && wc.splash_mushroom && !wc.splash_burst) {
			const double tr = 2.5;
			const double h = wc.splash_rise_ms * (k == 0 ? 1.0 : 0.7) * tr * (1.0 - std::exp(-a / tr)) + 1.0 * a;
			const double Rc = R0 * (0.5 + 1.1 * (1.0 - std::exp(-a / 1.6)));
			const V3 top = cp.p + V3(0, h + 0.4 * R0, 0) + wdir * drift + thrown;
			const double soot = 0.06 + 0.94 * std::pow(1.0 - hot, 1.5);
			const V3 up(0, 1, 0);
			const V3 ax_up[3] = {fwd, side, up};
			// the cap: a centre and a ring curling down at its rim
			put(top, ax_up, V3(Rc * 0.7, Rc * 0.7, Rc * 0.5), wc.splash_density * soot * fin * fout, std::pow(hot, 1.3) * fin * fout, 0.0, uint32_t(k) * 64u + 2u);
			const int M = k == 0 ? 7 : 4;
			for (int m = 0; m < M; m++) {
				const uint64_t hm = hsh(uint64_t(k) * 977u + uint64_t(m) * 31u + 5u);
				const double ang = 6.2832 * (double(m) + 0.5 * u01(hm, 0)) / M + 0.4 * a;
				const double curl = smooth01(0.3, 3.0, a);
				const V3 radial = fwd * std::cos(ang) + side * std::sin(ang);
				const V3 c = top + radial * (Rc * (0.55 + 0.35 * curl)) + V3(0, -Rc * (0.1 + 0.45 * curl), 0);
				const V3 sig(Rc * (0.42 + 0.15 * u01(hm, 1)), Rc * 0.4, Rc * (0.38 + 0.1 * u01(hm, 2)));
				put(c, ax_up, sig, wc.splash_density * soot * fin * fout * 0.9, std::pow(hot, 1.5) * fin * fout * 0.8, 0.05, uint32_t(k) * 64u + 3u + uint32_t(m));
			}
			// the stem: from the fire on the ground up into the cap, narrower, glowing low down while it burns
			const int S = 3;
			for (int j = 0; j < S; j++) {
				const double sj = (double(j) + 0.5) / S;
				const V3 c = cp.p + V3(0, std::max(h * sj, 1.0), 0) + wdir * (drift * sj) + thrown * sj;
				const double rs = R0 * (0.32 - 0.1 * sj) * (0.7 + 0.3 * smooth01(0.0, 1.0, a));
				put(c, ax_up, V3(rs, rs, std::max(h / S * 0.7, rs)), wc.splash_density * soot * fin * fout * 0.7, std::pow(hot, 1.1) * (1.0 - 0.5 * sj) * fin * fout, 0.1, uint32_t(k) * 64u + 20u + uint32_t(j));
			}
			}
		}
	}
	// ---- the burning slick: one band of fire along the path (the project lead 2026-12-18: "it shouldn't be multiple
	// independent fires, instead it should be one long 'slick' that burns") - flame tongues spread over its length and
	// width, each lit as the fire front reaches it and burning out on its own clock (longest at the impact), so the
	// slick dies back patchily; each swells up and dies back on its own cycle
	if (pts.empty()) return;
	const double Lp = pts.back().s;
	const double pool0 = pts[0].size;
	const double t_land = b.landed_t;
	// (by day a fire's glow is lost in the sunlight: day_glow of it with the sun up - "during the day the glow looks ridiculous")
	const double dayk = 1.0 - (1.0 - wc.day_glow) * smooth01(-0.1, 0.1, L.sun_dir.y);
	// the band of fire: one glowing sheet low over the burning length, in a few pieces that burn out on their own clocks
	if (Lp > 1.0) {
		const int NB = std::clamp(int(Lp / 20.0) + 1, 2, 8);
		for (int g = 0; g < NB; g++) {
			const double sa = Lp * g / NB, sb = Lp * (g + 1) / NB, sm = 0.5 * (sa + sb);
			const double t_g = t_land - wc.front_tau_s * std::log(std::max(1.0 - 0.97 * sb / Lp, 1e-3));
			const double ag = now - t_g;
			const uint64_t hg = hsh(uint64_t(g) * 2654435761u + 91u);
			const double at_imp = 1.0 - sm / Lp;
			const double burn_g = (wc.path_burn_lo + (wc.path_burn_hi - wc.path_burn_lo) * u01(hg, 0)) * (0.4 + 0.6 * W.fuel) * (1.0 - at_imp) + W.crash_burn(wc) * at_imp;
			if (ag < 0 || ag > burn_g) continue;
			const double fg = smooth01(0.0, 1.5, ag) * (1.0 - smooth01(burn_g * (1.0 - wc.crash_decline), burn_g, ag));
			const double flick = 0.75 + 0.15 * std::sin(7.1 * now + 6.2832 * u01(hg, 1)) + 0.1 * std::sin(17.3 * now + 6.2832 * u01(hg, 2));
			const double rb = pool0 * (0.3 + 0.25 * at_imp);
			V3 pa = b.p + fwd * sa, pb = b.p + fwd * sb;
			pa.y = sa > 1.0 ? W.ground_at(pa) : b.p.y; pb.y = W.ground_at(pb);
			pa = pa + V3(0, 0.6 * rb, 0); pb = pb + V3(0, 0.6 * rb, 0);
			Tube Tb{};
			Tb.a = pa; Tb.b = pb; Tb.s = rb;
			Tb.rho = wc.crash_fire_dens * 0.2 * fg / std::max(rb, 0.5);
			Tb.col = L.lit(V3(0.03, 0.028, 0.027));
			Tb.em = glow_color(0.45) * (wc.crash_glow * dayk * 0.5 * fg * flick / std::max(rb / 3.0, 0.5));
			P.tubes.push_back(Tb);
		}
	}
	const int nf = std::clamp(int(std::lround((Lp / 8.0 + 0.5 * wc.crash_flames) * (0.5 + 0.5 * fk))), 4, 24);
	for (int i = 0; i < nf; i++) {
		const uint64_t hp = hsh(uint64_t(i) * 104729u + 3u);
		const double sf = i == 0 ? 0.0 : Lp * std::pow(u01(hp, 2), 0.8);   // (a little denser at_impact the impact)
		const double t_i = t_land + (Lp > 0 ? -wc.front_tau_s * std::log(std::max(1.0 - 0.97 * sf / std::max(Lp, 1e-3), 1e-3)) : 0.0);
		const double at_impact = Lp > 0 ? 1.0 - sf / Lp : 1.0;
		const double burn = (wc.path_burn_lo + (wc.path_burn_hi - wc.path_burn_lo) * u01(hp, 3)) * (0.4 + 0.6 * W.fuel) * (1.0 - at_impact) + W.crash_burn(wc) * at_impact * (0.6 + 0.4 * u01(hp, 4));
		const double a = now - t_i;
		if (a < 0 || a > burn) continue;
		const double fnow = smooth01(0.0, wc.crash_flare_s * (0.3 + 0.7 * at_impact), a) * (1.0 - smooth01(burn * (1.0 - wc.crash_decline), burn, a));
		if (fnow <= 0) continue;
		const double pool = pool0 * (0.45 + 0.55 * at_impact);
		const double cyc = wc.crash_cycle_lo + (wc.crash_cycle_hi - wc.crash_cycle_lo) * u01(hp, 0);
		const double tt = a / cyc + 0.37 * double(i % 7) + u01(hp, 1);
		const uint64_t ci = uint64_t(tt);
		const double fa = tt - double(ci);
		const uint64_t h = hsh(hp ^ (ci * 0xD1B54A32D192ED03ull));
		const double fade = smooth01(0.0, 0.33, fa) * (1.0 - smooth01(0.6, 1.0, fa)) * fnow;
		if (fade <= 0) continue;
		const double hot = std::clamp(0.55 + 0.45 * smooth01(0.0, 0.3, fa) - 0.9 * smooth01(0.35, 1.0, fa), 0.0, 1.0);
		V3 root = b.p + fwd * sf + side * ((u01(h, 0) - 0.5) * 1.2 * pool);
		root.y = sf > 1.0 ? W.ground_at(root) : b.p.y;
		const double rt = pool * (0.22 + 0.22 * u01(h, 2)) * (0.6 + 0.4 * fnow);
		const double Hh = rt * wc.crash_flame_h * (1.5 + u01(h, 3)) * (0.4 + 0.6 * smooth01(0.0, 0.45, fa));
		const V3 upd = norm(V3(0, 1, 0) + wdir * (0.06 * ws + 0.15 * (u01(h, 4) - 0.5)) + V3(0.2 * (u01(h, 5) - 0.5), 0, 0.2 * (u01(h, 6) - 0.5)));
		const V3 s0 = norm(cross(upd, V3(0, 0, 1)) + V3(0, 0, 1e-3)), s1 = cross(upd, s0);
		const int K = 4;
		for (int j = 0; j < K; j++) {
			const double sj = double(j) / (K - 1);
			const double wv = std::sin(6.2832 * u01(h, 7) + 4.0 * sj - 6.0 * fa * cyc);
			const V3 c = root + upd * (Hh * (0.1 + 0.85 * sj) + fa * cyc * 1.5 * sj) + (s0 * wv + s1 * std::cos(wv * 1.3)) * (0.35 * rt * sj);
			const double rj = rt * (1.0 - 0.55 * sj) * (0.6 + 0.4 * smooth01(0.0, 0.3, fa));
			const V3 axes[3] = {s0, s1, upd};
			const V3 sig(rj, rj, std::max(rj, Hh / K * 0.8));
			const double hj = std::clamp(hot * (1.0 - 0.5 * sj), 0.0, 1.0);
			Blob B;
			B.c = c;
			make_M(axes, sig, B.M);
			B.rho = wc.crash_fire_dens * (0.15 + 0.85 * (1.0 - hj)) * fade / std::max(rj, 0.5);
			const V3 soot(0.03, 0.028, 0.027);
			B.alb = soot;
			B.col = L.lit(soot);
			B.em = glow_color(std::clamp(0.3 + 0.7 * (1.0 - hj), 0.0, 1.0)) * (wc.crash_glow * dayk * std::pow(hj, 1.4) * fade * (0.7 + 0.6 * u01(h, 8)) / std::max(rj / 3.0, 0.5));
			if (noise) { B.seed = double((h >> 40) % 4096); B.churn = 1.2 * fa * cyc; }
			B.key = uint32_t(W.seed) + 50000u + uint32_t(i * K + j);
			P.blobs.push_back(B);
		}
	}
}

}  // namespace mfx
