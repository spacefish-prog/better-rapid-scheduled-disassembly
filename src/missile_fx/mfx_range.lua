-- BRSD test range: a looping live-fire range at an airfield, so the kill effects can be watched without flying.
-- An SA-11 battery a few km from the field, always on the same spot; aircraft of the other coalition fly over it one after another (random types,
-- heights and headings, not evading); when its launchers have no missiles left it is removed and a fresh one put down in the same place.
-- Aircraft that get through are removed once well past the field.
--
-- Loaded into the running mission by the BRSD hook while Scripts\MissileFX\mfx_range.lua exists (addon/deploy.sh
-- range / range-off); removing the file stops it (mfx_range.stop: its groups are removed). Mission scripting only.
-- Everything logs to dcs.log as "MISSILE_FX range: ...".

if mfx_range and mfx_range.stop then pcall(mfx_range.stop, "reloaded") end

local R = {
	airfield = "Mozdok",
	-- an SA-11 battery (DCS's names: Scripts\Database\db_countries.lua; an unknown type comes out a Leopard 2): search
	-- radar, command post, two launchers; offsets in metres from its spot (x north, z east)
	sam_units = {
		{"SA-11 Buk SR 9S18M1", 0, 0}, {"SA-11 Buk CC 9S470M1", -60, 40},
		{"SA-11 Buk LN 9A310M1", 120, -80}, {"SA-11 Buk LN 9A310M1", 120, 80},
	},
	sam_side = coalition.side.RED,  -- the aircraft are the other side
	sam_km = 5.0,                   -- from the field ...
	sam_bearing_deg = 180,          -- ... this way (true): always the same spot (the project lead 2026-12-17)
	respawn_s = 8,                  -- an empty SA-8 is replaced this long after its last missile is gone
	max_air = 2,                    -- aircraft in the air at once
	gap_s = {12, 30},               -- between two aircraft
	start_km = 18,                  -- they appear this far from the field ...
	past_km = 18,                   -- ... and are removed once this far past it
	alt_m = {1200, 1200},           -- above the ground (one height: every target on the same track) ...
	same_track = true,              -- every target from the same end of the runway, over its line (the project lead: "the
	                                -- targets need to come from the same location"); false = either way, beside it too
	runway_way = 1,                 -- which way along the runway (1 or -1)
	ceiling_m = 2100,               -- ... and never above this (sea level): under the cloud deck (the project lead: 7500 ft)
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

R.seq, R.sam, R.air, R.on = 0, nil, {}, true

local function field()
	local ab = Airbase.getByName(R.airfield)
	if not ab then return nil end
	return ab:getPoint()
end

-- its spot: sam_km from the field on sam_bearing_deg, always the same (on water or a road, the next 15 degrees round,
-- the same way every time)
local function sam_spot(c)
	local a0 = math.rad(R.sam_bearing_deg)
	for i = 0, 23 do
		local a = a0 + i * math.pi / 12
		local p = {x = c.x + math.cos(a) * R.sam_km * 1000, y = c.z + math.sin(a) * R.sam_km * 1000}
		if land.getSurfaceType(p) == land.SurfaceType.LAND then return p, a end
	end
	return {x = c.x + math.cos(a0) * R.sam_km * 1000, y = c.z + math.sin(a0) * R.sam_km * 1000}, a0
end

local function spawn_sam()
	local c = field()
	if not c then log("no airfield '" .. R.airfield .. "' in this map"); return end
	local cid = country_of(R.sam_side)
	if not cid then log("no country on the SA-8's side in this mission"); return end
	R.seq = R.seq + 1
	local p, a = sam_spot(c)
	local name = "MFX range SA-11 " .. R.seq
	local units = {}
	for i, su in ipairs(R.sam_units) do
		units[i] = {name = name .. "-" .. i, type = su[1], x = p.x + su[2], y = p.y + su[3], heading = a + math.pi, skill = "Excellent", playerCanDrive = false}
	end
	coalition.addGroup(cid, Group.Category.GROUND, {name = name, task = "Ground Nothing", visible = false, units = units, route = {points = {}}})
	R.sam = {name = name, empty_t = nil, t0 = timer.getTime()}
	local g = Group.getByName(name)
	if g then
		local ctl = g:getController()
		ctl:setOption(AI.Option.Ground.id.ROE, AI.Option.Ground.val.ROE.OPEN_FIRE)
		ctl:setOption(AI.Option.Ground.id.ALARM_STATE, AI.Option.Ground.val.ALARM_STATE.RED)
	end
	log(string.format("%s put down %.1f km from %s, bearing %.0f, at %.0f %.0f", name, R.sam_km, R.airfield, (math.deg(a) + 360) % 360, p.x, p.y))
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
	local rw = runway()
	local dx, dz, off, ox, oz
	if rw then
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
	log(string.format("%s in at %.0f m, %.0f m/s, %.1f km beside %s", name, alt, spd, off / 1000, R.airfield))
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
		-- the SA-11: replace it once its launchers have no missiles left (and their last ones have had time to fly), or
		-- once it is gone (destroyed: the range keeps no wrecks)
		local g = R.sam and Group.getByName(R.sam.name)
		if not g or not g:isExist() or #(g:getUnits() or {}) == 0 then
			if R.sam then log(R.sam.name .. " is gone: a new one"); remove(R.sam.name) end
			spawn_sam()
		else
			local n = missiles_left(g)
			if R.sam.left and n < R.sam.left then   -- launched since the last look
				R.fired = R.fired + (R.sam.left - n)
				if R.reload_after > 0 and R.fired >= R.reload_after and not R.fired_t then
					R.fired_t = t
					log(string.format("%d missiles fired: the sky is cleared in %d s (our effects only; the mission runs on)", R.fired, R.reload_wait_s))
				end
			end
			R.sam.left = n
			if R.fired_t and not R.want_reload and t - R.fired_t >= R.reload_wait_s then R.want_reload = true; log("asking for a clear sky") end
			R.sam.most = math.max(R.sam.most or 0, n)
			if not R.sam.said and t - (R.sam.t0 or t) > 5 then   -- what DCS says it carries (once)
				R.sam.said = true
				log(string.format("%s carries %d missiles", R.sam.name, n))
			end
			if n > 0 or R.sam.most == 0 then R.sam.empty_t = nil   -- empty only once it has had missiles
			else
				R.sam.empty_t = R.sam.empty_t or t
				if t - R.sam.empty_t > R.respawn_s then
					log(R.sam.name .. " is out of missiles: removed, a new one put down in the same place")
					remove(R.sam.name)
					spawn_sam()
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
	if R.sam then remove(R.sam.name) end
	for _, a in ipairs(R.air) do remove(a.name) end
	R.air = {}
	log("stopped (" .. tostring(why) .. ")")
end

R.on = true
timer.scheduleFunction(tick, nil, timer.getTime() + 1)
log("started at " .. R.airfield)
return "true"
