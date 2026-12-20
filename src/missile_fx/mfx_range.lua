-- BRSD test range: a looping live-fire range at an airfield, so the kill effects can be watched without flying.
-- A SAM battery a few km from the field, always on the same spot, the types taking turns (batteries); aircraft of the other coalition fly over it one after another (random types,
-- heights and headings, not evading); when its launchers have no missiles left (or it has had battery_max_s) it is removed and the next one put down.
-- Aircraft that get through are removed once well past the field.
--
-- Loaded into the running mission by the BRSD hook while Scripts\MissileFX\mfx_range.lua exists (addon/deploy.sh
-- range / range-off); removing the file stops it (mfx_range.stop: its groups are removed). Mission scripting only.
-- Everything logs to dcs.log as "MISSILE_FX range: ...".

if mfx_range and mfx_range.stop then pcall(mfx_range.stop, "reloaded") end

local R = {
	airfield = "Mozdok",
	-- each battery: DCS's unit names (Scripts\Database\db_countries.lua; an unknown type comes out a Leopard 2), offsets in
	-- metres from its spot (x north, z east)
	-- (the project lead 2026-12-18: "a fresh range test with different batteries to watch"): the batteries take turns -
	-- the next one each time the last is out of missiles or has had battery_max_s; km: its own distance from the field
	-- (the short-range ones nearer the aircraft's track)
	batteries = {
		{kind = "SA-6", units = {{"Kub 1S91 str", 0, 0}, {"Kub 2P25 ln", 100, -80}, {"Kub 2P25 ln", 100, 80}}},
		{kind = "SA-8", units = {{"Osa 9A33 ln", 0, 0}, {"Osa 9A33 ln", 80, 60}}},
		{kind = "SA-18", km = 1.5, units = {{"SA-18 Igla manpad", 0, 0}, {"SA-18 Igla manpad", 15, 10}, {"SA-18 Igla manpad", -15, 10}}},
		{kind = "SA-15", units = {{"Tor 9A331", 0, 0}, {"Tor 9A331", 80, 60}}},
		{kind = "SA-3", units = {{"p-19 s-125 sr", 0, 0}, {"snr s-125 tr", -60, 40}, {"5p73 s-125 ln", 120, -80}, {"5p73 s-125 ln", 120, 80}}},
		{kind = "SA-13", km = 2.0, units = {{"Strela-10M3", 0, 0}, {"Strela-10M3", 60, 50}}},
		{kind = "SA-10", units = {{"S-300PS 64H6E sr", 0, 0}, {"S-300PS 40B6M tr", -60, 40}, {"S-300PS 54K6 cp", -80, -40},
		                          {"S-300PS 5P85C ln", 120, -80}, {"S-300PS 5P85C ln", 120, 80}}},
		{kind = "SA-19", km = 3.0, units = {{"2S6 Tunguska", 0, 0}, {"2S6 Tunguska", 80, 60}}},
		{kind = "SA-2", units = {{"p-19 s-125 sr", 0, 0}, {"SNR_75V", -60, 40}, {"S_75M_Volhov", 120, -80}, {"S_75M_Volhov", 120, 80}, {"S_75M_Volhov", 160, 0}}},
		-- (one launcher a battery: the project lead 2026-12-18, "half the amount of launchers")
		{kind = "SA-11", units = {{"SA-11 Buk SR 9S18M1", 0, 0}, {"SA-11 Buk CC 9S470M1", -60, 40},
		                          {"SA-11 Buk LN 9A310M1", 120, 0}}},
	},
	battery_max_s = 150,
	-- one battery kind only, no time limit, a fresh one when it is empty (the project lead 2026-12-18: "pause the range on
	-- the sa-10 so we can dial this in"; then "change the launcher to SA-6", "replace the sa-6 with sa-2", "replace the sa-2 with buk";
	-- then "do the sa-10 now so i can check the turns"); nil = they take turns
	hold = "SA-10",
	sam_side = coalition.side.RED,  -- the aircraft are the other side
	sam_km = 5.0,                   -- from the field ...
	sam_bearing_deg = 180,          -- ... this way (true): always the same spot (the project lead 2026-12-17)
	-- four batteries at once, each on its own spot round the field, each replaced on its own when empty (the project lead
	-- 2026-12-18: "add 3 more buk batteries, all with the same respawn on empty logic"); bearings from the field (true)
	sam_bearings = {180, 0, 90, 270},
	respawn_s = 8,                  -- an empty SA-8 is replaced this long after its last missile is gone
	-- (the project lead 2026-12-18: "double the amount of aircraft on the range, coming from different locations")
	max_air = 4,                    -- aircraft in the air at once
	gap_s = {6, 15},                -- between two aircraft
	start_km = 18,                  -- they appear this far from the field ...
	past_km = 18,                   -- ... and are removed once this far past it
	alt_m = {1200, 1200},           -- above the ground (one height: every target on the same track) ...
	same_track = true,              -- every target from the same end of the runway, over its line (the project lead: "the
	                                -- targets need to come from the same location"); false = either way, beside it too
	runway_way = 1,                 -- which way along the runway (1 or -1)
	any_heading = true,             -- each from its own heading across the field (runway, same_track unused); false = the runway
	cross_m = {-3000, 3000},        -- (any_heading) passing this far beside the field
	ceiling_m = 2100,               -- ... and never above this (sea level): under the cloud deck (the project lead: 7500 ft)
	-- every target at this height above sea level instead (alt_m / ceiling_m unused); and low_share of
	-- them, in turn, at low_msl_m (the project lead 2026-12-20: "the cloud deck is at 8500 feet, spawn some planes
	-- above and some below (50/50)"); msl_m nil = alt_m
	-- (the project lead later that day: "move all targets below cloud deck <9500ft": 7500 ft and 6000 ft, in turn)
	msl_m = 7500 * 0.3048,
	low_share = 0.5, low_msl_m = 6000 * 0.3048,
	planes = {
		{"F-16C_50", 230}, {"F-15C", 240}, {"FA-18C_hornet", 230}, {"F-4E-45MC", 240}, {"F-5E-3", 220},
		{"A-10C", 170}, {"AV8BNA", 200}, {"Tornado IDS", 240}, {"F-14B", 240}, {"B-1B", 250},
		{"B-52H", 220}, {"C-130", 150}, {"C-17A", 200}, {"KC-135", 200}, {"E-3A", 190}, {"MQ-9 Reaper", 80},
		-- (the project lead 2026-12-18: "spawn more b-52's and b-1" - the big bombers' break-ups, picked 4x as often)
		{"B-52H", 220}, {"B-52H", 220}, {"B-52H", 220}, {"B-1B", 250}, {"B-1B", 250}, {"B-1B", 250},
	},
	helos = {{"UH-1H", 50}, {"AH-64D_BLK_II", 60}, {"CH-47D", 60}, {"SH-60B", 55}},
	helo_share = 0,                 -- helicopters (the SA-11 left two slow Chinooks alone for minutes and the loop stalled)
	stale_s = 180,                  -- an aircraft up this long is removed, shot at or not (nothing stalls the loop)
	helo_alt_m = {80, 400},
	-- a clean sky (the project lead 2026-12-17: "the smoke over the field is getting really thick, make sure to reset
	-- (reload) every 4 or 5 missiles"): after this many SA-11 launches, and reload_wait_s for the last of them to play
	-- out, the range asks for the mission to be reloaded (want_reload; the mod's hook does it, presses FLY and puts the
	-- F11 camera back). 0 = never
	reload_after = 5,
	reload_wait_s = 25,
	fired = 0,
}
mfx_range = R

local function log(s) env.info("MISSILE_FX range: " .. s) end

local function country_of(side)
	for _, k in ipairs({"RUSSIA", "USA", "UKRAINE", "GERMANY"}) do   -- the usual ones first (their units are all there)
		if country.id[k] and coalition.getCountryCoalition(country.id[k]) == side then return country.id[k] end
	end
	for _, id in pairs(country.id) do
		if coalition.getCountryCoalition(id) == side then return id end
	end
end

local function pick(t) return t[math.random(#t)] end
local function uni(a, b) return a + (b - a) * math.random() end

R.seq, R.sams, R.air, R.on = 0, {}, {}, true

local function field()
	local ab = Airbase.getByName(R.airfield)
	if not ab then return nil end
	return ab:getPoint()
end

-- its spot: sam_km from the field on sam_bearing_deg, always the same (on water or a road, the next 15 degrees round,
-- the same way every time)
local function sam_spot(c, km, bearing_deg)
	local a0 = math.rad(bearing_deg)
	for i = 0, 23 do
		local a = a0 + i * math.pi / 12
		local p = {x = c.x + math.cos(a) * km * 1000, y = c.z + math.sin(a) * km * 1000}
		if land.getSurfaceType(p) == land.SurfaceType.LAND then return p, a end
	end
	return {x = c.x + math.cos(a0) * km * 1000, y = c.z + math.sin(a0) * km * 1000}, a0
end

local function spawn_sam(slot)
	local c = field()
	if not c then log("no airfield '" .. R.airfield .. "' in this map"); return end
	local cid = country_of(R.sam_side)
	if not cid then log("no country on the batteries' side in this mission"); return end
	R.seq = R.seq + 1
	R.bi = (R.bi or 0) % #R.batteries + 1   -- the next battery's turn
	if R.hold then for i, x in ipairs(R.batteries) do if x.kind == R.hold then R.bi = i end end end
	local b = R.batteries[R.bi]
	local km = b.km or R.sam_km
	local p, a = sam_spot(c, km, R.sam_bearings[slot] or R.sam_bearing_deg)
	local name = "MFX range " .. b.kind .. " " .. R.seq
	local units = {}
	for i, su in ipairs(b.units) do
		units[i] = {name = name .. "-" .. i, type = su[1], x = p.x + su[2], y = p.y + su[3], heading = a + math.pi, skill = "Excellent", playerCanDrive = false}
	end
	coalition.addGroup(cid, Group.Category.GROUND, {name = name, task = "Ground Nothing", visible = false, units = units, route = {points = {}}})
	R.sams[slot] = {name = name, empty_t = nil, t0 = timer.getTime()}
	local g = Group.getByName(name)
	if g then
		local ctl = g:getController()
		ctl:setOption(AI.Option.Ground.id.ROE, AI.Option.Ground.val.ROE.OPEN_FIRE)
		ctl:setOption(AI.Option.Ground.id.ALARM_STATE, AI.Option.Ground.val.ALARM_STATE.RED)
	end
	log(string.format("%s put down %.1f km from %s, bearing %.0f, at %.0f %.0f", name, km, R.airfield, (math.deg(a) + 360) % 360, p.x, p.y))
end

local function missiles_left(g)   -- the whole battery's
	local n = 0
	for _, u in ipairs(g:getUnits() or {}) do
		if u:isExist() then
			for _, a in ipairs(u:getAmmo() or {}) do
				if a.desc and a.desc.category == Weapon.Category.MISSILE then n = n + (a.count or 0) end
			end
		end
	end
	return n
end

-- the runway's axis (x, z unit vector) and centre: from DCS's runway list, the sign of its course checked on the ground
-- (points along the true axis are runway); nil when the field has none
local function runway()
	if R.rw ~= nil then return R.rw or nil end
	R.rw = false
	local ab = Airbase.getByName(R.airfield)
	local ok, rws = pcall(function() return ab and ab:getRunways() end)
	local rw = ok and type(rws) == "table" and rws[1]
	if not rw or not rw.course then log("no runway known at " .. R.airfield .. ": aircraft from any heading"); return nil end
	local c = rw.position or ab:getPoint()
	local L = math.max((rw.length or 2000) * 0.35, 300)
	local best, score = nil, -1
	for _, h in ipairs({-rw.course, rw.course}) do
		local dx, dz, n = math.cos(h), math.sin(h), 0
		for _, f in ipairs({-1, -0.5, 0.5, 1}) do
			if land.getSurfaceType({x = c.x + dx * L * f, y = c.z + dz * L * f}) == land.SurfaceType.RUNWAY then n = n + 1 end
		end
		if n > score then best, score = {dx = dx, dz = dz, x = c.x, z = c.z, h = h}, n end
	end
	R.rw = best
	log(string.format("runway at %s: heading %.0f deg (%d of 4 points on it)", R.airfield, (math.deg(best.h) + 360) % 360, score))
	return best
end

local function spawn_air()
	local c = field()
	if not c then return end
	local side = R.sam_side == coalition.side.RED and coalition.side.BLUE or coalition.side.RED
	local cid = country_of(side)
	if not cid then log("no country on the aircraft's side in this mission"); return end
	local helo = math.random() < R.helo_share
	local t = helo and pick(R.helos) or pick(R.planes)
	local alt = helo and uni(R.helo_alt_m[1], R.helo_alt_m[2]) or uni(R.alt_m[1], R.alt_m[2])
	local spd = t[2] * uni(0.9, 1.1)
	-- along the runway (the project lead: not across it), either way, just beside it or over it
	local rw = not R.any_heading and runway()
	local dx, dz, off, ox, oz
	if R.any_heading then
		local a = math.random() * 2 * math.pi
		dx, dz, off = math.cos(a), math.sin(a), uni(R.cross_m[1], R.cross_m[2])
		ox, oz = c.x - dz * off, c.z + dx * off
	elseif rw then
		local sgn = R.same_track and R.runway_way or (math.random() < 0.5 and -1 or 1)
		dx, dz, off = rw.dx * sgn, rw.dz * sgn, R.same_track and 0 or uni(-400, 400)
		ox, oz = rw.x - dz * off, rw.z + dx * off
	else
		local a = math.random() * 2 * math.pi
		dx, dz, off = math.cos(a), math.sin(a), uni(-2500, 2500)
		ox, oz = c.x - dz * off, c.z + dx * off
	end
	local d0 = (helo and 0.5 or 1.0) * R.start_km * 1000
	local p0 = {x = ox - dx * d0, y = oz - dz * d0}
	local p1 = {x = ox, y = oz}
	local p2 = {x = ox + dx * R.past_km * 1500, y = oz + dz * R.past_km * 1500}
	local gnd = land.getHeight(p0)
	local galt = math.min(math.max(land.getHeight(p1), gnd) + alt, R.ceiling_m)
	if R.msl_m and not helo then   -- (in turn, not by chance: the share is exact)
		R.low_due = (R.low_due or 0) + (R.low_share or 0)
		local low = R.low_due >= 1 - 1e-9
		if low then R.low_due = R.low_due - 1 end
		galt = low and R.low_msl_m or R.msl_m
	end
	R.seq = R.seq + 1
	local name = string.format("MFX range %s %d", t[1], R.seq)
	local wp = function(p) return {x = p.x, y = p.y, alt = galt, alt_type = "BARO", speed = spd, type = "Turning Point", action = "Turning Point", task = {id = "ComboTask", params = {tasks = {}}}} end
	local ok, err = pcall(coalition.addGroup, cid, helo and Group.Category.HELICOPTER or Group.Category.AIRPLANE, {
		name = name, task = helo and "Transport" or "CAP",
		units = {{name = name .. "-1", type = t[1], x = p0.x, y = p0.y, alt = galt, alt_type = "BARO", speed = spd,
		          heading = math.atan2(dz, dx), skill = "Average", payload = {pylons = {}, fuel = 100000, flare = 0, chaff = 0, gun = 0}}},
		route = {points = {wp(p0), wp(p1), wp(p2)}},
	})
	if not ok then log("could not spawn " .. t[1] .. ": " .. tostring(err)); return end
	local g = Group.getByName(name)
	if not g then log("could not spawn " .. t[1]); return end
	local ctl = g:getController()
	pcall(ctl.setOption, ctl, AI.Option.Air.id.ROE, AI.Option.Air.val.ROE.WEAPON_HOLD)
	pcall(ctl.setOption, ctl, AI.Option.Air.id.REACTION_ON_THREAT, AI.Option.Air.val.REACTION_ON_THREAT.NO_REACTION)
	pcall(ctl.setOption, ctl, AI.Option.Air.id.ECM_USING, AI.Option.Air.val.ECM_USING.NEVER_USE)
	pcall(ctl.setOption, ctl, AI.Option.Air.id.FLARE_USING, AI.Option.Air.val.FLARE_USING.NEVER)
	R.air[#R.air + 1] = {name = name, t0 = timer.getTime()}
	log(string.format("%s in at %.0f m (sea level), %.0f m/s, %.1f km beside %s", name, galt, spd, off / 1000, R.airfield))
end

local function remove(name)
	local g = Group.getByName(name)
	if g and g:isExist() then g:destroy() end
end

local function tick(_, t)
	if not R.on then return nil end
	R.beat = t   -- the hook reinstalls a range whose beat has stopped (a mission reload keeps this table, not its timer)
	local ok, err = pcall(function()
		local c = field()
		-- the battery: replace it once its launchers have no missiles left (and their last ones have had time to fly), or
		-- once it is gone (destroyed: the range keeps no wrecks)
		for slot = 1, #R.sam_bearings do
			local S = R.sams[slot]
			local g = S and Group.getByName(S.name)
			if not g or not g:isExist() or #(g:getUnits() or {}) == 0 then
				if S then log(S.name .. " is gone: a new one"); remove(S.name) end
				spawn_sam(slot)
			else
				local n = missiles_left(g)
				if S.left and n < S.left then   -- launched since the last look
					R.fired = R.fired + (S.left - n)
					if R.reload_after > 0 and R.fired >= R.reload_after and not R.fired_t then
						R.fired_t = t
						log(string.format("%d missiles fired: the sky is cleared in %d s (our effects only; the mission runs on)", R.fired, R.reload_wait_s))
					end
				end
				S.left = n
				if R.fired_t and not R.want_reload and t - R.fired_t >= R.reload_wait_s then R.want_reload = true; log("asking for a clear sky") end
				S.most = math.max(S.most or 0, n)
				if not S.said and t - (S.t0 or t) > 5 then   -- what DCS says it carries (once)
					S.said = true
					log(string.format("%s carries %d missiles", S.name, n))
				end
				if R.battery_max_s > 0 and not R.hold and t - (S.t0 or t) > R.battery_max_s then
					log(S.name .. " has had its turn: removed, the next battery put down")
					remove(S.name)
					spawn_sam(slot)
				elseif n > 0 or S.most == 0 then S.empty_t = nil   -- empty only once it has had missiles
				else
					S.empty_t = S.empty_t or t
					if t - S.empty_t > R.respawn_s then
						log(S.name .. " is out of missiles: removed, the next battery put down")
						remove(S.name)
						spawn_sam(slot)
					end
				end
			end
		end
		-- the aircraft: drop the dead and those well past the field, then send the next
		local keep = {}
		for _, a in ipairs(R.air) do
			local ag = Group.getByName(a.name)
			local au = ag and ag:isExist() and ag:getUnit(1)
			if au and au:isExist() then
				local p = au:getPoint()
				local far = c and math.sqrt((p.x - c.x) ^ 2 + (p.z - c.z) ^ 2) > R.past_km * 1000 and t - a.t0 > 60
				if far or t - a.t0 > R.stale_s then log(a.name .. (far and " got through" or " not shot down in time") .. ": removed"); remove(a.name)
				else keep[#keep + 1] = a end
			end
		end
		R.air = keep
		if #R.air < R.max_air and t >= (R.next_t or 0) then
			spawn_air()
			R.next_t = t + uni(R.gap_s[1], R.gap_s[2])
		end
	end)
	if not ok then log("error: " .. tostring(err)) end
	return t + 2
end

function R.stop(why)
	R.on = false
	for _, S in pairs(R.sams) do remove(S.name) end
	for _, a in ipairs(R.air) do remove(a.name) end
	R.air = {}
	log("stopped (" .. tostring(why) .. ")")
end

R.on = true
timer.scheduleFunction(tick, nil, timer.getTime() + 1)
log("started at " .. R.airfield)
return "true"
