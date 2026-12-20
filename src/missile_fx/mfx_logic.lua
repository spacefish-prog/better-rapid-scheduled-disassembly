-- missile_fx hook LOGIC (Saved Games\DCS.openbeta\Scripts\MissileFX\mfx_logic.lua), loaded and live-reloaded by the
-- loader in Scripts\Hooks\missile_fx_hook.lua (edit + save: the next second uses it). Must end with `return cb`.
--
-- How the hook reaches the renderer (mfx_core, the ReShade add-on):
--   * every simulation frame: the camera and DCS model time, one UDP packet to 127.0.0.1:42071 (LuaSocket ships with
--     DCS). Format: "MFXC1 seq model_t px py pz fx fy fz ux uy uz rx ry rz ground" (addon/src/mfx_math.hpp parse_cam_packet)
--   * every ~2 s: where and when the mission is, for the real sun (lead 2026-11-28: at night our smoke was lit like
--     noon). Same port. "MFXG1 lat lon year month day seconds_of_day utc_offset_h" (mfx_math.hpp parse_geo_packet)
--   * every ~0.5 s: the terrain ahead of the camera, for the renderer's test bursts. Same port. "MFXT1 cx cz g step n
--     heights.. water m mask" (impacts_sim.hpp parse_terrain_packet; the g block as in an event line, centred on cx cz)
--   * every missile that bursts in the air: one line appended to mfx_events.txt beside this file,
--     "seq model_t x y z vx vy vz kg a2a weapon wind_x wind_z flight_s [g step n heights.. water m mask]" (addon/src/impacts_sim.hpp
--     parse_event_line; flight_s = seconds since launch, -1 unknown: a motor still burning can run away after the burst;
--     the g block = the terrain round the burst, where falling pieces strike the ground). A line starting "C " is a
--     POSSIBLE burst (a missile that left the export slow and high, or very low: it may have blown itself up): the
--     renderer draws it only where the game's own burst effect starts with it - only
--     while the renderer's heartbeat (mfx_core_alive.txt) is fresh; otherwise DCS's own explosion is all there is.
-- Bombs, rockets, shells and ground impacts are left to DCS's default effects (lead 2026-11-27: "default explosions
-- are fine for now").
local function L(msg) pcall(function() log.write("MISSILE_FX", log.INFO, msg) end) end

local MFX = {
	enabled = true,       -- false: send nothing (DCS's own explosions only). Live: edit + save
	min_speed = 100,      -- m/s: slower weapons that vanish are sent only as POSSIBLE bursts (see vanished)
	-- (the project lead 2026-12-18: "increase our draw range so it's visible out to 100km, but at much lower detail":
	-- 25 / 30 / 40 -> 100 km here; the renderer draws what is small on the screen with fewer, bigger puffs)
	max_m = 100000,       -- bursts farther than this from the camera are not sent (the renderer culls off-screen ones itself)
	anchor_lift_m = 0,    -- metres to lift every burst (to line up with DCS's own explosion sprite, if ever needed)
	cam_port = 42071,     -- must match mfx_math.hpp CAM_PORT
	a2a_level3 = {[7] = true, [100] = true},   -- Export type level3: air-to-air missile, air-to-air training round
	-- warhead kg when the mission script could not record it (multiplayer client): air-to-air 3 kg, others 50 kg
	-- (the renderer applies the air-to-air factor itself)
	fallback_kg_a2a = 3, fallback_kg = 50,
	-- the ground round each burst, for pieces that come down on it (a small impact where they strike): an n x n grid of
	-- terrain heights, step metres apart, centred on the burst (at most 9). 0 = send no ground (nothing strikes it).
	-- Most pieces land within ~300 m, a few out to ~1.2 km: 9 x 150 m follows hills and gullies over +-600 m (lead
	-- 2026-12-02: hills did not work); past the grid the edge height. 81 height lookups once per burst
	ground_grid_n = 9, ground_grid_m = 150,
	-- test bursts (Ctrl+Alt+Shift+F1..F11, 450..650 m ahead of the camera): the same grid, centred test_ground_ahead_m
	-- ahead of the camera (level), sent every test_ground_frames simulation frames ("MFXT1 cx cz g ..."). 0 = off
	-- (test bursts then take the height under the camera as flat)
	test_ground_ahead_m = 550, test_ground_frames = 30,
	-- diagnostics: every diag_every_s seconds a "diag" line in dcs.log - time this hook takes per frame, how much of it
	-- is the export's world-object list, how many objects it holds, and the memory that list allocates (0 = off)
	diag_every_s = 0,
	-- the mission clock's offset from UTC by map (hours), for the sun's position. The maps' real local standard time -
	-- not checked against DCS for every map (the renderer logs the sun it works out: "sun: elevation ..." in mfx.log).
	-- A map not listed uses its longitude / 15.
	utc_by_theatre = {Caucasus = 4, PersianGulf = 4, Syria = 3, Nevada = -8, MarianaIslands = 10, Normandy = 1,
		TheChannel = 1, SinaiMap = 2, Kola = 3, Afghanistan = 4.5, Falklands = -3, GermanyCW = 1, Iraq = 3},
	-- aircraft for the renderer (the project lead 2026-12-17): their wakes (wing-tip vortices, rotor downwash) move our
	-- smoke, and damaged ones trail our smoke. Every aircraft within air_range_m of the camera, nearest first, at most
	-- air_max, one "MFXA1 ..." packet each per simulation frame. air_max = 0: none (no wakes, no damage smoke)
	-- (the project lead 2026-12-18: "increase the distance we draw fire and smoke": 12 -> 30 km; kills, wrecks and damage
	-- smoke come only from aircraft on this list)
	air_range_m = 100000, air_max = 32,
	-- how often the damage of aircraft hit so far is read from the mission (seconds of model time)
	damage_poll_s = 0.1,   -- a hit kills within a fraction of a second: read it before the aircraft is gone
	kill_window_s = 1.5,
	-- missile motor smoke drawn by the renderer from each missile's own motor data in the game (the project lead
	-- 2026-12-17: "Replace the missile smoke based on their data stored in the game"): missiles within motor_range_m of the
	-- camera (the nearest motor_max), a packet every motor_every frames
	motor_smoke = true, motor_range_m = 100000,   -- (25 -> 40 -> 100 km, the project lead 2026-12-18)
	motor_max = 24, motor_every = 1,
	wreck_probe = false,   -- log every object near a kill for 15 s (how the wreck was found; diagnostic)   -- an aircraft gone from the export is a kill if the mission confirms it within this
	-- one dcs.log line when an aircraft is hit, destroyed, or leaves the export: what DCS reported (life, events)
	damage_log = true,
}

local DIR = lfs.writedir() .. "Scripts\\MissileFX\\"
pcall(lfs.mkdir, DIR)
local EVENTS_FILE = DIR .. "mfx_events.txt"
local ALIVE_FILE = DIR .. "mfx_core_alive.txt"
local AIRBURST_FILE = DIR .. "mfx_airburst.txt"   -- the desktop toggle: "off" = no missile effects from us

local cb = {}

-- ---------------------------------------------------------------- UDP (LuaSocket, shipped with DCS)
local socket
do
	local ok, s = pcall(function()
		local cwd = lfs.currentdir()
		if string.sub(cwd, -1) ~= "\\" and string.sub(cwd, -1) ~= "/" then cwd = cwd .. "\\" end
		if not string.find(package.cpath, "LuaSocket", 1, true) then
			package.path = package.path .. ";" .. cwd .. "LuaSocket\\?.lua"
			package.cpath = package.cpath .. ";" .. cwd .. "LuaSocket\\?.dll"
		end
		return require("socket")
	end)
	if ok and s then socket = s else L("LuaSocket not available: " .. tostring(s) .. " - the renderer gets no camera") end
end
local function udp()
	if not cb.udp and socket then
		local ok, u = pcall(socket.udp)
		if ok and u then pcall(u.settimeout, u, 0); cb.udp = u end
	end
	return cb.udp
end

-- ---------------------------------------------------------------- the world
-- terrain height under (x, z): the export API when it answers, else the terrain module, else sea level
-- the terrain module is loaded on first use with a map loaded, never at DCS start or the menu
local terrain, terrain_tried = nil, false
local function terrain_mod()
	if not terrain_tried and cb.ready then
		terrain_tried = true
		local ok, t = pcall(require, "terrain")
		terrain = ok and type(t) == "table" and t or nil
	end
	return terrain
end
-- Only with a mission's map loaded (2026-12-02: at the main menu the terrain module's height read crashed DCS itself,
-- an access violation no pcall can catch). cb.ready is worked out at the start of every frame (world_ready, below);
-- without a map: sea level, no surface types, no ground grid.
local function terrain_height(x, z)
	if not cb.ready then return 0 end
	local h = Export and Export.LoGetAltitude and Export.LoGetAltitude(x, z)
	local tm = h == nil and terrain_mod()
	if tm and tm.GetHeight then h = tm.GetHeight(x, z) end
	return h or 0
end
-- is (x, z) water? The terrain module's surface type when it answers, else "at sea level". Every new answer is logged
-- once (what DCS really returns, per map), so a shoreline that splashes wrong can be traced
local WATER_WORDS = {"water", "sea", "lake", "river", "ocean", "shallow"}
local function terrain_water(x, z)
	if not cb.ready then return false end
	local tm = terrain_mod()
	if tm and tm.GetSurfaceType then
		local ok, st = pcall(tm.GetSurfaceType, x, z)
		if ok and st ~= nil then
			cb.surfaces = cb.surfaces or {}
			local key = type(st) .. ":" .. tostring(st)
			if not cb.surfaces[key] and (cb.surfaces_n or 0) < 20 then
				cb.surfaces[key] = true; cb.surfaces_n = (cb.surfaces_n or 0) + 1
				L("terrain surface type seen: " .. key)
			end
			if type(st) == "string" then
				st = string.lower(st)
				for _, w in ipairs(WATER_WORDS) do if st:find(w, 1, true) then return true end end
				return false
			end
		end
	end
	return terrain_height(x, z) <= 0.5
end
-- the ground block of a burst line: "g step n h(0,0) h(0,1) .. h(n-1,n-1) water m mask" (x-major; impacts_sim.hpp
-- parse_ground): water = at the centre (what older renderers read), mask = n*n of 0/1, water at each grid point (lead
-- 2026-12-02: over a shoreline, splashes on the land were water)
local function ground_block(x, z)
	if not cb.ready then return "" end
	local n, step = math.floor(MFX.ground_grid_n or 0), MFX.ground_grid_m or 0
	if n < 1 then return "" end
	n = math.min(n, 9)
	local half, hs, wm = (n - 1) / 2, {}, {}
	for i = 0, n - 1 do
		for j = 0, n - 1 do
			local px, pz = x + (i - half) * step, z + (j - half) * step
			hs[#hs + 1] = string.format("%.1f", terrain_height(px, pz))
			wm[#wm + 1] = terrain_water(px, pz) and "1" or "0"
		end
	end
	return string.format(" g %.1f %d %s %d m %s", step, n, table.concat(hs, " "), terrain_water(x, z) and 1 or 0, table.concat(wm))
end

-- exported "weapons" that never make a missile air burst: decoys and ejected debris, and ballistic missiles (which
-- come down on the ground, where DCS's own effect stays). Matched anywhere in the upper-cased object name.
local NOT_BURSTS = {"FLARE", "CHAFF", "BULLET", "SHELL", "PARACHUTE", "SMOKE", "SEAT", "PILOT", "FUEL", "CANOPY",
	"SCUD", "8K14", "R-17", "R_17"}
local function never_bursts(name)
	local upper = string.upper(name or "")
	if upper == "" then return true end
	for i = 1, #NOT_BURSTS do
		if string.find(upper, NOT_BURSTS[i], 1, true) then return true end
	end
	return false
end

-- The mission side. Warhead masses are only readable inside the mission's own scripting state, so a small recorder
-- goes in there: at every shot it notes the weapon type's explosive mass in the global table mfx_wmass.
local RECORDER = [==[
if not mfx_installed then
	mfx_wmass = {}
	world.addEventHandler({onEvent = function(_, ev)
		if ev.id ~= world.event.S_EVENT_SHOT or not ev.weapon then return end
		pcall(function()
			local w = ev.weapon:getDesc().warhead
			if w then mfx_wmass[ev.weapon:getTypeName()] = w.explosiveMass or w.mass end
		end)
	end})
	mfx_installed = true
end
return tostring(mfx_installed)
]==]
local RECORDER_ALIVE = "return tostring(mfx_installed)"
local HAS_SCRIPTING = "return (world and timer) and 'yes' or 'no'"
local STATES = {"scripting", "mission"}   -- where the mission's scripting API may live, best first
local RECORDER_RETRY_FRAMES, RECORDER_MAX_TRIES, RECORDER_CHECK_FRAMES = 120, 30, 300

-- run code in a mission state; the result as a string, or nil when the call failed
local function in_mission(state, code)
	local ok, res = pcall(net.dostring_in, state, code)
	if ok then return res end
	return nil
end

local function install_recorder()
	if not cb.env then
		for i = 1, #STATES do
			if in_mission(STATES[i], HAS_SCRIPTING) == "yes" then cb.env = STATES[i]; break end
		end
	end
	if not cb.env then
		cb.recorder_tries = math.huge   -- give up until the next simulation start
		L("no mission scripting environment (multiplayer client?): warhead masses fall back to typical values")
		return
	end
	local res = in_mission(cb.env, RECORDER)
	cb.recorder_on = res == "true"
	L("warhead-mass recorder in the mission (" .. cb.env .. "): " .. tostring(res))
end

-- once per frame: install the recorder (a few tries), and put it back if the mission lost it
local function keep_recorder(frame)
	if cb.recorder_on then
		if frame % RECORDER_CHECK_FRAMES == 0 then
			local res = in_mission(cb.env, RECORDER_ALIVE)
			if res ~= "true" then
				L("mission script gone (" .. tostring(res) .. ") - injecting again")
				cb.recorder_on = false; cb.recorder_tries = 0
			end
		end
	elseif (cb.recorder_tries or 0) < RECORDER_MAX_TRIES and frame % RECORDER_RETRY_FRAMES == 1 then
		cb.recorder_tries = (cb.recorder_tries or 0) + 1
		install_recorder()
	end
end

-- Aircraft damage, also only readable in the mission: a second recorder notes every hit on an aeroplane or helicopter
-- (and its death / crash / loss) in mfx_hit, by unit name. The hook then reads those units' life every damage_poll_s.
-- A unit born again under the same name (a respawn, a multiplayer slot taken again) starts undamaged; a destroyed one is
-- forgotten two minutes after its end. Versioned: a newer recorder replaces an older one's handler.
local DMG_RECORDER = [==[
if (mfx_dmg_v or 0) < 5 then
	if mfx_dmg_handler then pcall(world.removeEventHandler, mfx_dmg_handler) end
	mfx_hit = mfx_hit or {}
	local E = world.event
	mfx_dmg_handler = {onEvent = function(_, ev)
		local id = ev.id
		if id ~= E.S_EVENT_HIT and id ~= E.S_EVENT_KILL and id ~= E.S_EVENT_DEAD and id ~= E.S_EVENT_CRASH and id ~= E.S_EVENT_BIRTH and
			id ~= E.S_EVENT_PILOT_DEAD and id ~= E.S_EVENT_EJECTION and id ~= E.S_EVENT_UNIT_LOST then return end
		pcall(function()
			local u = (id == E.S_EVENT_HIT or id == E.S_EVENT_KILL) and ev.target or ev.initiator
			if not u or not u.getDesc then return end
			-- an end event can come from what is left of the unit (no longer a Unit): counted when its name is known
			local is_unit = Object.getCategory(u) == Object.Category.UNIT
			if not is_unit then
				if id == E.S_EVENT_HIT or id == E.S_EVENT_BIRTH then return end
				local okn, nn = pcall(u.getName, u)
				local hh = okn and nn and mfx_hit[nn]
				if hh then
					hh.ev = (hh.ev or '') .. id .. 'o,'
					if not hh.dead then hh.dead = id; hh.dead_t = timer.getTime() end
				end
				return
			end
			local d = u:getDesc()
			if not d or (d.category ~= 0 and d.category ~= 1) then return end
			local n = u:getName()
			if id == E.S_EVENT_BIRTH then mfx_hit[n] = nil; return end
			local h = mfx_hit[n] or {hits = 0}
			h.oid = h.oid or u.id_
			h.obj = u   -- the handle (once dead, Unit.getByName finds nothing; perhaps this still knows where the wreck is)
			h.ev = (h.ev or '') .. id .. ','
			if id == E.S_EVENT_HIT then
				h.hits = h.hits + 1
				local okl, l = pcall(u.getLife, u)
				local okl0, l0 = pcall(u.getLife0, u)
				if okl and okl0 and l and l0 and l0 > 0 then h.life_hit = l; h.life0_hit = l0 end
				-- its fuel at the hit too: a kill that is gone before the next poll still burns by what it had
				if not h.dead then
					local okf, f = pcall(u.getFuel, u)
					if okf and f and (d.fuelMassMax or 0) > 0 then h.fuel_kg = f * d.fuelMassMax; h.fuel_max = d.fuelMassMax end
				end
			elseif not h.dead then h.dead = id; h.dead_t = timer.getTime() end
			mfx_hit[n] = h
		end)
	end}
	world.addEventHandler(mfx_dmg_handler)
	mfx_dmg_installed = true
	mfx_dmg_v = 5   -- (5: its fuel read at each hit)
end
return tostring(mfx_dmg_installed)
]==]
-- true only for this hook's recorder version: after a hook update an older recorder is replaced without a mission restart
local DMG_ALIVE = "return tostring(mfx_dmg_installed == true and (mfx_dmg_v or 0) >= 5)"
-- one line per recorded aircraft: name, hits, the event that ended it (0 = none), life, life0, still exists (1/0), and
-- its object id (the export's id for it, when DCS uses the same; -1 unknown)
local DMG_POLL = [==[
local o, now = {}, timer.getTime()
for n, h in pairs(mfx_hit or {}) do
	if h.dead_t and now - h.dead_t > 120 then mfx_hit[n] = nil else
		local l, l0, ex = -1, -1, 0
		pcall(function()
			local u = Unit.getByName(n)
			if u and u:isExist() then
				ex = 1; l = u:getLife() or -1; l0 = u:getLife0() or -1; h.oid = h.oid or u.id_
				-- its fuel (kg) and its tanks' size, while it still exists: what burns when it dies
				-- (only while alive: a destroyed airframe still listed keeps the last live reading)
				local d = u:getDesc() or {}
				local fm = d.fuelMassMax or 0
				if fm > 0 and not h.dead then h.fuel_kg = (u:getFuel() or 0) * fm; h.fuel_max = fm end
			end
		end)
		if ex == 0 and h.life_hit then l = h.life_hit; l0 = h.life0_hit end   -- gone before a poll: the life its last hit left
		-- destroyed: its handle still knows where the falling wreck is (measured 2026-12-17: isExist false, yet getPoint
		-- and getVelocity follow it down, inAir true until it is down)
		-- (also while a destroyed aircraft is still listed: a pilotless airframe stays a unit in the mission after it has
		-- left the export - 2026-12-17, an A-10C: dead 16 s before it vanished, and no wreck was sent)
		local ws = '-'
		if (ex == 0 or h.dead) and h.obj then
			pcall(function()
				local w = h.obj
				local p, v = w:getPoint(), w:getVelocity()
				ws = string.format('%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%d', p.x, p.y, p.z, v.x, v.y, v.z, w:inAir() and 1 or 0)
				local ok, o = pcall(w.getPosition, w)   -- how it lies: nose (x) and top (y), for the fire on its skin
				if ok and type(o) == 'table' and o.x and o.y then
					ws = ws .. string.format(',%.3f,%.3f,%.3f,%.3f,%.3f,%.3f', o.x.x, o.x.y, o.x.z, o.y.x, o.y.y, o.y.z)
				end
			end)
		end
		local fs = h.fuel_kg and string.format('%.0f,%.0f', h.fuel_kg, h.fuel_max or 0) or '-'
		o[#o + 1] = string.format('%s\t%d\t%d\t%.3f\t%.3f\t%d\t%s\t%s\t%s\t%s', n, h.hits or 0, h.dead or 0, l, l0, ex, tostring(h.oid or -1), h.ev or '-', ws, fs)
	end
end
return table.concat(o, '\n')
]==]
-- an aircraft's category (0 aeroplane, 1 helicopter), span and length (m, its bounding box), mass (kg, empty + fuel)
local AIR_INFO = [==[
local u = Unit.getByName(%q)
if not u then return '' end
local ok, r = pcall(function()
	local d = u:getDesc()
	local span, len = -1, -1
	if d.box and d.box.max and d.box.min then span = d.box.max.z - d.box.min.z; len = d.box.max.x - d.box.min.x end
	local m = (d.massEmpty or 0) + (u:getFuel() or 0.5) * (d.fuelMassMax or 0)
	return string.format('%%d %%.2f %%.2f %%.0f %%s', d.category or -1, span, len, m > 0 and m or -1, tostring(u.id_ or -1))
end)
return ok and r or ''
]==]

local function warhead_kg(name)
	if not cb.env then return nil end
	local res = in_mission(cb.env, string.format("return tostring(mfx_wmass and mfx_wmass[%q] or '')", tostring(name)))
	local kg = tonumber(res)
	if kg and kg > 0 then return kg end
	return nil
end

-- the mission wind 100 m above a point (x, z components, m/s); calm when it cannot be read
local function mission_wind(x, y, z)
	local res = in_mission(cb.env or "scripting", string.format(
		"local w = atmosphere.getWind({x = %.1f, y = %.1f, z = %.1f}) return string.format('%%.3f,%%.3f', w.x, w.z)", x, y + 100, z))
	local wx, wz = string.match(res or "", "^%s*(%S-),(%S+)%s*$")
	wx, wz = tonumber(wx), tonumber(wz)
	if wx and wz and math.abs(wx) < 1000 and math.abs(wz) < 1000 then return wx, wz end   -- (also refuses inf / nan)
	return 0, 0
end

-- ---------------------------------------------------------------- to the renderer
local function core_alive()   -- the renderer running and able to draw? (heartbeat rewritten ~1/s; checked at most 1/s)
	local now = os.time()
	if cb.alive_t and now - cb.alive_t < 1 then return cb.alive end
	cb.alive_t = now
	local a = lfs.attributes(ALIVE_FILE)
	local was = cb.alive
	cb.alive = a ~= nil and math.abs(now - a.modification) <= 10
	if was ~= cb.alive then
		L(cb.alive and "the missile_fx renderer is running - missile air bursts go to it"
			or "the missile_fx renderer is not running (no fresh heartbeat) - DCS's own explosions only")
	end
	return cb.alive
end
local function airburst_on()
	local f = io.open(AIRBURST_FILE, "r")
	if not f then return true end
	local v = string.lower(f:read("*l") or ""); f:close()
	return not string.find(v, "off", 1, true)
end
local function send_camera(c, t)
	local u = udp()
	if not u then return end
	cb.cam_seq = (cb.cam_seq or 0) + 1
	-- last field: the terrain height under the camera (test bursts strike it)
	pcall(u.sendto, u, string.format("MFXC1 %d %.4f %.3f %.3f %.3f %.7f %.7f %.7f %.7f %.7f %.7f %.7f %.7f %.7f %.1f", cb.cam_seq, t,
		c.p.x, c.p.y, c.p.z, c.x.x, c.x.y, c.x.z, c.y.x, c.y.y, c.y.z, c.z.x, c.z.y, c.z.z, terrain_height(c.p.x, c.p.z)), "127.0.0.1", MFX.cam_port)
end
-- the terrain where test bursts go off (the renderer makes those itself, the hook never sees them): the burst grid,
-- centred ahead of the camera, refreshed every test_ground_frames frames
local function send_test_ground(c)
	local ahead = MFX.test_ground_ahead_m or 0
	if ahead <= 0 then return end
	local fx, fz = c.x.x, c.x.z
	local fl = math.sqrt(fx * fx + fz * fz)
	if fl > 0.1 then fx, fz = fx / fl, fz / fl else fx, fz = 0, 0 end   -- looking straight down: under the camera
	local x, z = c.p.x + fx * ahead, c.p.z + fz * ahead
	local g = ground_block(x, z)
	if g == "" then return end
	local u = udp()
	if not u then return end
	pcall(u.sendto, u, string.format("MFXT1 %.1f %.1f%s", x, z, g), "127.0.0.1", MFX.cam_port)
end
-- the mission's date / start time / map, read once per mission (DCS.getCurrentMission copies the whole mission table)
local function mission_clock()
	if cb.mis == nil then
		cb.mis = false
		local ok, m = pcall(DCS.getCurrentMission)
		local mm = ok and type(m) == "table" and m.mission
		if type(mm) == "table" and type(mm.date) == "table" and tonumber(mm.start_time) then
			cb.mis = {y = tonumber(mm.date.Year), m = tonumber(mm.date.Month), d = tonumber(mm.date.Day), start = tonumber(mm.start_time),
				theatre = tostring(mm.theatre or "")}

			if not (cb.mis.y and cb.mis.m and cb.mis.d) then cb.mis = false end
		end
		if not cb.mis then L("no mission date / time (multiplayer client?): the renderer keeps its fixed sun") end
	end
	-- the cloud layer (the project lead 2026-12-18: "below cloud, we should cast our fireball onto the dcs clouds"): its
	-- base and thickness, m above sea level; none without clouds (no preset and no density). Read once per mission -
	-- also into a cache made before it was read (a live-reloaded hook keeps cb)
	if cb.mis and not cb.mis.clouds_read then
		cb.mis.clouds_read = true
		local ok, m = pcall(DCS.getCurrentMission)
		local w = ok and type(m) == "table" and type(m.mission) == "table" and m.mission.weather
		local cl = type(w) == "table" and type(w.clouds) == "table" and w.clouds
		if cl and tonumber(cl.base) and ((cl.preset and cl.preset ~= "") or (tonumber(cl.density) or 0) > 0) then
			cb.mis.cloud_base, cb.mis.cloud_thick = tonumber(cl.base), math.max(tonumber(cl.thickness) or 0, 1)
		end
		L(string.format("cloud layer: %s", cb.mis.cloud_base and string.format("base %.0f m, %.0f m thick (preset %s)", cb.mis.cloud_base, cb.mis.cloud_thick, tostring(cl.preset or "-")) or "none"))
	end
	return cb.mis or nil
end
local function send_geo(c, t)
	local mc = mission_clock()
	if not mc or not Export.LoLoCoordinatesToGeoCoordinates then return end
	local ok, g = pcall(Export.LoLoCoordinatesToGeoCoordinates, c.p.x, c.p.z)
	if not ok or type(g) ~= "table" or not tonumber(g.latitude) or not tonumber(g.longitude) then return end
	local u = udp()
	if not u then return end
	local utc = MFX.utc_by_theatre[mc.theatre] or math.floor(g.longitude / 15 + 0.5)
	local clouds = mc.cloud_base and string.format(" %.0f %.0f", mc.cloud_base, mc.cloud_thick) or ""
	pcall(u.sendto, u, string.format("MFXG1 %.5f %.5f %d %d %d %.1f %.2f", g.latitude, g.longitude, mc.y, mc.m, mc.d, mc.start + t, utc) .. clouds,
		"127.0.0.1", MFX.cam_port)
end
local function send_burst(t, x, y, z, v, kg, a2a, name, wx, wz, flight, ground, candidate)
	cb.ev_seq = (cb.ev_seq or 0) + 1
	local f = io.open(EVENTS_FILE, "a")
	if not f then return false end
	f:write(string.format((candidate and "C " or "") .. "%d %.3f %.2f %.2f %.2f %.2f %.2f %.2f %.2f %d %s %.2f %.2f %.2f%s\n", cb.ev_seq, t, x, y, z, v.x, v.y, v.z, kg, a2a,
		(string.gsub(name and name ~= "" and tostring(name) or "?", "%s", "_")), wx or 0, wz or 0, flight or -1, ground or ""))
	f:close()
	return true
end

-- ---------------------------------------------------------------- missiles in flight -> air bursts
-- Every missile in the export is followed while it flies: last position, the model time of that position, velocity,
-- and its launch time. When one leaves the export, where it was going decides what happened: into the ground within
-- the time since we last saw it = a ground impact (left to DCS); otherwise an air burst, sent to the renderer.
local GROUND_PROBE_STEP_S, GROUND_PROBE_MAX_S = 0.01, 3.0

local function copy_pos(p) return {x = p.x, y = p.y, z = p.z} end

-- a missile from the export: start following it, or update what we know
local function follow(id, obj, t, launched_now)
	local m = cb.flying[id]
	local pos = obj.Position
	if not m then
		cb.flying[id] = {pos = copy_pos(pos), t = t, launch_t = launched_now and t or nil, name = obj.Name, level3 = obj.Type.level3}
		return
	end
	local dt = t - m.t
	-- its body's axis (the project lead 2026-12-18: an SA-10 pitching over after its vertical launch - "our smoke is not
	-- drawn from the exhaust of the rocket, but from the center"): the nozzle is behind it and the exhaust goes out along
	-- it, not along the flight path
	local h, pt = tonumber(obj.Heading), tonumber(obj.Pitch)
	if h and pt then m.fwd = {x = math.cos(pt) * math.cos(h), y = math.sin(pt), z = math.cos(pt) * math.sin(h)} end
	if dt <= 1e-4 then return end
	-- slow motion repeats positions over several frames: measure velocity only on a real move
	if pos.x == m.pos.x and pos.y == m.pos.y and pos.z == m.pos.z then return end
	m.vel = {x = (pos.x - m.pos.x) / dt, y = (pos.y - m.pos.y) / dt, z = (pos.z - m.pos.z) / dt}
	m.pos = copy_pos(pos); m.t = t
end

-- along the missile's last velocity: does it meet the ground within `window` seconds?
local function reaches_ground(m, vel, window)
	if vel.y >= -2 then return false end   -- not descending
	local steps = math.floor(math.min(window, GROUND_PROBE_MAX_S) / GROUND_PROBE_STEP_S + 1e-9)
	for i = 0, steps do
		local s = i * GROUND_PROBE_STEP_S
		local x, z = m.pos.x + vel.x * s, m.pos.z + vel.z * s
		if m.pos.y + vel.y * s <= terrain_height(x, z) + 1 then return true end
	end
	return false
end

-- a missile that left the export at time t
local function vanished(m, t, cam)
	local vel = m.vel or {x = 0, y = 0, z = 0}
	local speed = math.sqrt(vel.x * vel.x + vel.y * vel.y + vel.z * vel.z)
	local unseen = t - m.t
	if reaches_ground(m, vel, unseen + 0.3) then return end   -- ground impact: DCS's own effect
	-- it burst somewhere in the gap since we last saw it: take the middle of at most the first 0.1 s of it
	local lead = math.min(unseen, 0.1) * 0.5
	local x, y, z = m.pos.x + vel.x * lead, m.pos.y + vel.y * lead, m.pos.z + vel.z * lead
	local agl = y - terrain_height(x, z)
	if not MFX.enabled then return end
	-- low, or still fast: an air burst. Otherwise (slow and high, or very low) it may have blown itself up, or merely
	-- dropped out of the export: sent as a CANDIDATE, drawn only where the game's own burst effect starts with it
	local candidate = agl <= 20 or speed < MFX.min_speed or not (agl < 60 or speed > 150)
	local cx, cy, cz = x - cam.p.x, y - cam.p.y, z - cam.p.z
	if math.sqrt(cx * cx + cy * cy + cz * cz) > MFX.max_m then return end
	if not airburst_on() or not core_alive() then return end
	local a2a = MFX.a2a_level3[m.level3 or -1] and 1 or 0
	local kg_dcs = warhead_kg(m.name)
	local kg = kg_dcs or (a2a == 1 and MFX.fallback_kg_a2a or MFX.fallback_kg)
	local wx, wz = mission_wind(x, y, z)
	local flight = m.launch_t and (t - m.launch_t) or -1
	if send_burst(t, x, y + MFX.anchor_lift_m, z, vel, kg, a2a, m.name, wx, wz, flight, ground_block(x, z), candidate) then
		L(string.format("%s %s -> renderer, %.0f m/s, %.0f m above the ground, %.1f s after launch, %s%s", tostring(m.name),
			candidate and "possible burst" or "burst", speed, agl, flight,
			kg_dcs and string.format("%.1f kg warhead", kg_dcs) or string.format("no mass from DCS: %.1f kg assumed", kg),
			a2a == 1 and ", air-to-air" or ""))
	else
		L("could not write " .. EVENTS_FILE .. " - burst lost")
	end
end

local function is_missile(obj)
	local ty = obj.Type
	return ty ~= nil and ty.level1 == 4 and ty.level2 == 4 and obj.Position ~= nil and not never_bursts(obj.Name)
end

-- diagnostics clock: DCS's real time (seconds), else the C clock
local function diag_clock()
	local ok, t = pcall(DCS.getRealTime)
	if ok and type(t) == "number" then return t end
	return os.clock()
end
-- ---------------------------------------------------------------- missile motors (their smoke is drawn by the renderer)
-- Each missile type's motor, as the game itself holds it (resource_by_unique_name["weapons.missiles.<name>"], read in
-- this state): when its motor burns after launch - an ignition delay, a boost and a sustain stage - and how much smoke
-- it makes then (0 smokeless .. 1 a full trail), its colour, whether cold air makes a trail even of a smokeless motor
-- (smoke_opacity_type 1: "exhaust contrail at -20 C and below") and where its nozzle is (X_back). Three layouts:
--   the flight-model stage table (ModelData 14..20 stage times, 28..34 thrust) with exhaust = {r, g, b, opacity};
--   booster / march tables (work_time, smoke_transparency, smoke_color; controller.boost_start / march_start);
--   neither: the old t_b / t_acc / t_marsh times with exhaust.
-- Returned as the packet's fields "d b0 b1 ob s0 s1 os r g b cold xback diameter" and each stage's propellant flow (kg/s)
-- and thrust (N) "mb tb ms ts" (0 = not known; the renderer's trail physics, plume.hpp) (times in s after launch), or nil: unknown.
local function motor_of(name)
	-- (its own name per layout of the answer: a reloaded hook keeps cb; older caches had no diameter, or read a built-in missile as smokeless)
	cb.motors_f = cb.motors_f or {}
	local c = cb.motors_f[name]
	if c ~= nil then return c or nil end
	local ok, res = pcall(function()
		local R = rawget(_G, "resource_by_unique_name")
		local w = type(R) == "table" and R["weapons.missiles." .. name]
		if type(w) ~= "table" then return false end
		-- (an entry with a server side: its fields, each falling back to the entry's own)
		if type(w.server) == "table" then local top = w; w = setmetatable({}, {__index = function(_, k) local v = top.server[k]; if v == nil then v = top[k] end; return v end}) end
		local ex = type(w.exhaust) == "table" and w.exhaust or {}
		local r, g, b, op = tonumber(ex[1]) or 0.8, tonumber(ex[2]) or 0.8, tonumber(ex[3]) or 0.8, tonumber(ex[4]) or 1
		local cold = w.smoke_opacity_type == 1
		local xb = math.max(math.abs(tonumber(w.X_back) or 1.5), 0.3)
		-- its body's diameter (Diam: mm in the game's data): the renderer sizes its smoke by it; 0 = not known
		local dm = tonumber(w.Diam) or 0
		if dm > 20 then dm = dm / 1000 end
		if dm < 0.02 or dm > 3 then dm = 0 end
		local b0, b1, ob, s0, s1, os_ = 0, 0, 0, 0, 0, 0
		-- (the first stage is "booster" on ground and ship missiles, "boost" on air-to-air ones: read by the first name only, an
		-- AIM-7 had no smoke till its sustainer and an R-27 counted as a missile with no motor at all)
		local md, bo, ma = w.ModelData, w.booster or w.boost, w.march
		local mb, tb, ms, ts = 0, 0, 0, 0   -- propellant flow (kg/s) and thrust (N), boost and sustain
		local function flow(g)   -- a stage table's: fuel over its time, specific impulse
			local f = (tonumber(g.fuel_mass) or 0) / g.work_time
			return f, f * (tonumber(g.impulse) or 0) * 9.81
		end
		if type(bo) == "table" or type(ma) == "table" then
			local ct = type(w.controller) == "table" and w.controller or {}
			if type(bo) == "table" and (tonumber(bo.work_time) or 0) > 0.01 then
				mb, tb = flow(bo)
				b0 = tonumber(ct.boost_start) or 0; b1 = b0 + bo.work_time; ob = tonumber(bo.smoke_transparency) or op
				if bo.smoke_opacity_type == 1 then cold = true end
			end
			if type(ma) == "table" and (tonumber(ma.work_time) or 0) > 0.01 then
				ms, ts = flow(ma)
				s0 = tonumber(ct.march_start) or b1; s1 = s0 + ma.work_time; os_ = tonumber(ma.smoke_transparency) or op
				if type(ma.smoke_color) == "table" then r, g, b = ma.smoke_color[1] or r, ma.smoke_color[2] or g, ma.smoke_color[3] or b end
				if ma.smoke_opacity_type == 1 then cold = true end
			end
			-- (a stage with time but no fuel burns nothing: an AIM-120's 0.1 s "boost")
			if mb <= 0 and ms > 0 then b0, b1, ob = 0, 0, 0 end
		elseif type(md) == "table" and tonumber(md[16]) then
			-- stages 14 and 15 before the accelerating one: a delay, unless the table gives them thrust (then they burn too)
			local t14, t15 = math.max(tonumber(md[14]) or 0, 0), math.max(tonumber(md[15]) or 0, 0)
			local d = t14 + t15
			local ta, tm = math.max(tonumber(md[16]) or 0, 0), math.max(tonumber(md[17]) or 0, 0)
			if ta > 0 and (tonumber(md[30]) or 1) > 0 then b0, b1, ob = d, d + ta, op end
			-- a burning first stage (thrust in 28 / 29): the boost starts with it
			local burn0 = (t14 > 0 and (tonumber(md[28]) or 0) > 0) and 0 or ((t15 > 0 and (tonumber(md[29]) or 0) > 0) and t14 or nil)
			if burn0 then b0 = burn0; b1 = math.max(b1, d); ob = op end
			if tm > 0 and (tonumber(md[31]) or 0) > 0 then s0, s1, os_ = d + ta, d + ta + tm, op end
			-- the stages' propellant flow (21 .. 27) and thrust (28 .. 34), each window's average over its stages
			local function avg(list)
				local tt, f, th = 0, 0, 0
				for _, i in ipairs(list) do
					local q, t = math.max(tonumber(md[i]) or 0, 0), math.max(tonumber(md[i + 14]) or 0, 0)
					if q < 1e6 and t > 0 then tt = tt + q; f = f + q * math.max(tonumber(md[i + 7]) or 0, 0); th = th + q * t end
				end
				if tt <= 0 then return 0, 0 end
				return f / tt, th / tt
			end
			if burn0 and ta > 0 and (tonumber(md[30]) or 0) > 0 then   -- booster, then the main motor: two very different smokes
				b1 = d; s0, s1, os_ = d, d + ta + ((tm > 0 and (tonumber(md[31]) or 0) > 0) and tm or 0), op
				mb, tb = avg({14, 15}); ms, ts = avg({16, 17})
			else
				mb, tb = avg({14, 15, 16}); ms, ts = avg({17})
			end
		else
			local d, ta, tm = tonumber(w.t_b) or 0, tonumber(w.t_acc) or 0, tonumber(w.t_marsh) or 0
			if ta > 0 then b0, b1, ob = d, d + ta, op end
			if tm > 0 then s0, s1, os_ = d + ta, d + ta + tm, op end
			-- no flow in the game's data (SA-2, SA-6, SA-13 ...): about 40 % of its mass is propellant, burnt 5 times as fast in
			-- boost as in sustain; a solid motor's exhaust speed. (A sustainer said to burn for minutes: a jet engine, no guess)
			local M = tonumber(w.M) or 0
			if M > 0 and tm < 60 and (ta > 0 or tm > 0) then
				ms = 0.4 * M / (5 * ta + tm); mb = 5 * ms
				ts, tb = ms * 2300, mb * 2300
				if tm <= 0 then ms, ts = 0, 0 end
				if ta <= 0 then mb, tb = 0, 0 end
			end
		end
		-- no burn time in any layout (the game's built-in missiles, e.g. P_27T: a diameter and an exhaust, no motor):
		-- not known, so the renderer's defaults - never read as a motor that makes no smoke
		if b1 <= b0 and s1 <= s0 then return false end
		return string.format("%.2f %.2f %.2f %.3f %.2f %.2f %.3f %.3f %.3f %.3f %d %.2f %.3f %.3f %.0f %.3f %.0f", b0, b0, b1, ob, s0, s1, os_, r, g, b, cold and 1 or 0, xb, dm, mb, tb, ms, ts)
	end)
	cb.motors_f[name] = (ok and res) or false
	L(string.format("missile motor %s: %s", tostring(name), ok and (res or "no motor in the game's data (drawn with the defaults)") or ("error " .. tostring(res))))
	return cb.motors_f[name] or nil
end
-- the wind by height round the camera (MFXP1; MFXW1 is the wreck), every 2 s (the project lead 2026-12-18: "the layers of wind shear should
-- be visible in the contrails"): the mission's wind from just above the ground up to 12 km; the renderer gives each bit
-- of smoke the wind at its own height, the launch clouds the surface wind
local WIND_AGL = {2, 10, 30, 60, 100, 200, 350, 500}
local WIND_MSL = {1000, 1500, 2000, 3000, 4000, 5000, 6500, 8000, 10000, 12000}
local function send_wind(t, cam)
	if not MFX.enabled or (cb.wind_sent_t and t - cb.wind_sent_t < 2 and t >= cb.wind_sent_t) or not core_alive() then return end
	cb.wind_sent_t = t
	local gy = terrain_height(cam.p.x, cam.p.z)
	local hs = {}
	for _, a in ipairs(WIND_AGL) do hs[#hs + 1] = gy + a end
	for _, h in ipairs(WIND_MSL) do if h > gy + 500 then hs[#hs + 1] = h end end
	local list = {}
	for _, h in ipairs(hs) do list[#list + 1] = string.format("%.0f", h) end
	local res = in_mission(cb.env or "scripting", string.format([[local o = {} for _, y in ipairs({%s}) do local w = atmosphere.getWind({x = %.1f, y = y, z = %.1f})
o[#o + 1] = string.format('%%.0f %%.2f %%.2f', y, w.x, w.z) end return table.concat(o, ' ')]], table.concat(list, ","), cam.p.x, cam.p.z))
	if type(res) ~= "string" or res == "" or not res:match("^[%d%.%-]") then
		if not cb.wind_warned then cb.wind_warned = true; L("wind by height: not read (" .. string.sub(tostring(res), 1, 160) .. ")") end
		return
	end
	if not cb.wind_said then cb.wind_said = true; L("wind by height: sending " .. #hs .. " levels") end
	local u = udp()
	if not u then return end
	pcall(u.sendto, u, string.format("MFXP1 %.3f %.1f %.1f %.1f %d %s", t, cam.p.x, cam.p.z, gy, #hs, res), "127.0.0.1", MFX.cam_port)
end
-- every motor_every frames: the flying missiles nearest the camera, with their motor (MFXM1)
local function send_missiles(t, cam)
	if not MFX.motor_smoke or not MFX.enabled or not cb.flying or cb.frame % math.max(1, MFX.motor_every or 2) ~= 0 or not core_alive() then return end
	local list, r2 = {}, (MFX.motor_range_m or 25000) ^ 2
	for id, m in pairs(cb.flying) do
		if m.vel and m.launch_t then
			local dx, dy, dz = m.pos.x - cam.p.x, m.pos.y - cam.p.y, m.pos.z - cam.p.z
			local d2 = dx * dx + dy * dy + dz * dz
			if d2 <= r2 then list[#list + 1] = {id = id, m = m, d2 = d2} end
		end
	end
	if #list == 0 then return end
	table.sort(list, function(a, b) return a.d2 < b.d2 end)
	local u = udp()
	if not u then return end
	for k = 1, math.min(#list, MFX.motor_max or 24) do
		local id, m = list[k].id, list[k].m
		if not m.wind_t or t - m.wind_t >= 1 then m.wind_t = t; m.wx, m.wz = mission_wind(m.pos.x, m.pos.y, m.pos.z) end
		local mo = motor_of(m.name or "?")
		cb.msl_seq = (cb.msl_seq or 0) + 1
		-- the ground under it where it was first seen (its launcher), for the first seconds: the renderer's launch cloud
		-- (the burst lines' ground block, centred on where it was first seen: " G cx cz g step n h.. water m mask")
		if m.gblk == nil then local g = ground_block(m.pos.x, m.pos.z); m.gblk = g ~= "" and string.format(" G %.1f %.1f%s", m.pos.x, m.pos.z, g) or false end
		local gs = (m.gblk and m.t - m.launch_t < 5) and m.gblk or ""
		local os_ = m.fwd and string.format(" O %.4f %.4f %.4f", m.fwd.x, m.fwd.y, m.fwd.z) or ""   -- its body's axis
		-- stamped with the time of its position (m.t), not this frame's: the game repeats a position over some frames, and
		-- a stale position sent as "now" put the renderer's newest smoke a frame's flight behind the missile, then jumped it
		-- ahead (the project lead 2026-12-18, F6 zoomed in: "the smoke trails are highly visible flashing in and out of the
		-- missile body"; not in slow motion) - with its own time the renderer carries it forward along its velocity
		pcall(u.sendto, u, string.format("MFXM1 %d %.4f %s %s %.2f %.2f %.2f %.3f %.3f %.3f %.3f %.2f %.2f %s%s%s", cb.msl_seq, m.t, tostring(id), (string.gsub(tostring(m.name or "?"), "%s", "_")),
			m.pos.x, m.pos.y, m.pos.z, m.vel.x, m.vel.y, m.vel.z, m.t - m.launch_t, m.wx or 0, m.wz or 0, mo or "-", os_, gs), "127.0.0.1", MFX.cam_port)
	end
end
local function track_missiles(t, cam)
	if not Export.LoGetWorldObjects then return end
	local d = cb.diag
	local c0, m0 = d and diag_clock(), d and collectgarbage("count")
	local objects = Export.LoGetWorldObjects()
	local c1, m1 = d and diag_clock(), d and collectgarbage("count")
	if not objects then
		if not cb.export_warned then cb.export_warned = true; L("the server does not export objects: no missile bursts") end
		return
	end
	cb.flying = cb.flying or {}
	-- time since launch = since we first saw it. Missiles already in the air on our very first pass (the hook started
	-- mid-flight) have no launch time, so the renderer never draws a runaway motor for them
	local launched_now = cb.tracked == true
	cb.tracked = true
	local present = {}
	local n_obj, n_msl = 0, 0
	-- aircraft near the camera (for their wakes and damage smoke): collected in the same pass
	local air, range = {}, (MFX.air_max or 0) > 0 and (MFX.air_range_m or 0) or 0
	local r2 = range * range
	for id, obj in pairs(objects) do
		n_obj = n_obj + 1
		if is_missile(obj) then present[id] = true; n_msl = n_msl + 1; follow(id, obj, t, launched_now)
		elseif range > 0 then
			local ty, p = obj.Type, obj.Position
			if ty and ty.level1 == 1 and (ty.level2 == 1 or ty.level2 == 2) and p then
				local dx, dy, dz = p.x - cam.p.x, p.y - cam.p.y, p.z - cam.p.z
				local d2 = dx * dx + dy * dy + dz * dz
				if d2 <= r2 then air[#air + 1] = {id = id, obj = obj, d2 = d2} end
			end
		end
	end
	cb.air_now = air
	if d then
		local c2 = diag_clock()
		d.get = d.get + (c1 - c0); d.loop = d.loop + (c2 - c1)
		d.get_worst = math.max(d.get_worst, c1 - c0)
		if m1 >= m0 then d.alloc_kb = d.alloc_kb + (m1 - m0) else d.gc_runs = d.gc_runs + 1 end   -- shrank: a collection ran inside
		d.obj = math.max(d.obj, n_obj); d.msl = math.max(d.msl, n_msl)
	end
	for id, m in pairs(cb.flying) do
		if not present[id] then cb.flying[id] = nil; vanished(m, t, cam) end
	end
end

-- ---------------------------------------------------------------- aircraft -> the renderer (wakes, damage smoke)
-- the damage recorder in the mission (once there is a mission scripting state), and put back if the mission lost it
local function keep_damage_recorder(frame)
	if not cb.env then return end
	if cb.dmg_on then
		if frame % RECORDER_CHECK_FRAMES == 0 and in_mission(cb.env, DMG_ALIVE) ~= "true" then cb.dmg_on = false; cb.dmg_tries = 0 end
	elseif (cb.dmg_tries or 0) < RECORDER_MAX_TRIES and frame % RECORDER_RETRY_FRAMES == 1 then
		cb.dmg_tries = (cb.dmg_tries or 0) + 1
		local res = in_mission(cb.env, DMG_RECORDER)
		cb.dmg_on = res == "true"
		L("aircraft damage recorder in the mission (" .. cb.env .. "): " .. tostring(res))
	end
end

-- ---------------------------------------------------------------- the test range (mfx_range.lua)
-- while Scripts\MissileFX\mfx_range.lua exists, it runs in the mission (once per mission, again when the file changes);
-- removed, the range stops and its groups are removed. See mfx_range.lua.
local RANGE_FILE = DIR .. "mfx_range.lua"
local function file_sig(s)
	local h = 0
	for i = 1, #s, 7 do h = (h * 31 + string.byte(s, i)) % 2147483647 end
	return #s .. ":" .. h
end
-- the test range asked for a clean sky (mfx_range.lua reload_after): reload the mission the player loaded with DCS's
-- own trigger action, press FLY when its briefing is up (DCS's own button handler) and put the F11 camera back where it
-- was. Only ever for the range's own request.
local function real_now()
	local ok, t = pcall(function() return DCS.getRealTime and DCS.getRealTime() end)
	return (ok and type(t) == "number") and t or os.clock()
end
local function range_reload()
	local okp, path = pcall(DCS.getMissionFilename)
	if not okp or type(path) ~= "string" or path == "" then L("range reload: no mission file name"); return end
	local okc, cam = pcall(Export.LoGetCameraPosition)
	cb.reload = {cam = okc and cam or nil, t = real_now(), path = path}
	-- asked once: until FLY is pressed the old mission's scripting still answers, and would ask again
	in_mission(cb.env, "if mfx_range then mfx_range.want_reload = false; mfx_range.fired = 0; mfx_range.fired_t = nil end return 'ok'")
	local ok, err = pcall(net.dostring_in, "mission", string.format("a_load_mission(%q)", path))
	L("range reload: " .. path .. (ok and "" or (" FAILED: " .. tostring(err))))
	if not ok then cb.reload.failed = true end   -- (tried again once finish_reload gives up on it, 2 min on)
end
-- after the reload: FLY once the briefing is up, then the F11 camera where it was
local function finish_reload(frame)
	local r = cb.reload
	if not r or frame % 30 ~= 3 then return end
	local now = real_now()
	if now - r.t > 120 then L(r.failed and "range reload: trying again" or "range reload: gave up waiting for the briefing"); cb.reload = nil; return end
	if r.failed then return end
	if not r.flown then
		if not cb.in_mission then return end
		-- in DCS's own GUI state, where its briefing window lives (as measured 2026-12-10: visible + paused -> FLY)
		local ok, res = pcall(net.dostring_in, "gui", [[
local B = package.loaded['BriefingDialog'] or require('BriefingDialog')
local vis = B and B.getVisible and B.getVisible()
if vis == true then B.Fly_onChange() return 'pressed' end
return 'not up']])
		r.tries = (r.tries or 0) + 1
		if ok and res == "pressed" then r.flown = now; L("range reload: FLY pressed")
		elseif r.tries % 20 == 1 then L("range reload: waiting for the briefing (" .. tostring(ok and res or ("error: " .. tostring(res))) .. ")") end
		return
	end
	if now - r.flown < 3 then return end
	local cmd = rawget(_G, "iCommandViewFree")
	local okc = cmd and Export.LoSetCommand and pcall(Export.LoSetCommand, cmd)
	local okp = r.cam and Export.LoSetCameraPosition and pcall(Export.LoSetCameraPosition, r.cam)
	L(string.format("range reload: F11 view %s, camera put back %s", okc and "on" or ("not switched (command id " .. tostring(cmd) .. ")"), okp and "yes" or "no"))
	cb.reload = nil
end

local function keep_range(frame)
	if not cb.env or frame % 240 ~= 7 then return end
	local f = io.open(RANGE_FILE, "rb")
	local src = f and f:read("*a")
	if f then f:close() end
	-- (a beat AHEAD of mission time is an old mission's: a restart keeps the range's table but starts the clock again -
	-- read as alive, the range was never put back, 2026-12-18)
	local live = in_mission(cb.env, "local d = mfx_range and mfx_range.beat and timer.getTime() - mfx_range.beat return tostring(mfx_range ~= nil and mfx_range.on == true and (d == nil or (d > -1 and d < 15)) and mfx_range.sig)")
	if frame % (240 * 15) == 7 then   -- what the range keeper sees, once in a while (diagnosis)
		L(string.format("test range keeper: file %s, live %s, reload pending %s", src and #src or "none", tostring(live), cb.reload and (cb.reload.flown and "flown" or (cb.reload.failed and "failed" or "waiting for the briefing")) or "no"))
	end
	if src and src ~= "" and not cb.reload and in_mission(cb.env, "return tostring(mfx_range ~= nil and mfx_range.want_reload == true)") == "true" then
		-- a clean sky without touching the mission (the project lead 2026-12-17: "i just want you to reload the shader,
		-- not the whole mission ... just reloading the hook and everything in place does this"): touch this file, and
		-- the loader reloads the hook exactly as a deploy does
		in_mission(cb.env, "if mfx_range then mfx_range.want_reload = false; mfx_range.fired = 0; mfx_range.fired_t = nil end return 'ok'")
		local path = lfs.writedir() .. "Scripts\\MissileFX\\mfx_logic.lua"
		local ok, e = pcall(lfs.touch, path)
		L("test range: hook reloaded for a clean sky (" .. (ok and e and "ok" or ("touch failed: " .. tostring(e))) .. "), the mission keeps running")
		return
	end
	if src and src ~= "" then
		local sig = file_sig(src)
		if live ~= sig then
			local res = in_mission(cb.env, src)
			if res == "true" then in_mission(cb.env, "mfx_range.sig = " .. string.format("%q", sig)) end
			L("test range in the mission: " .. tostring(res))
		end
	elseif live and live ~= "false" and live ~= "nil" then
		in_mission(cb.env, "if mfx_range and mfx_range.stop then mfx_range.stop('its file was removed') end return 'ok'")
		L("test range stopped (its file was removed)")
	end
end

-- an aircraft's damage 0..1 from what the mission reported: 1 - life / life0 while it exists; 1 once it is destroyed
-- (or no longer exists); without a usable life0, 0.3 per hit
-- destroyed by what the sim did to it - not merely gone or uncrewed (the project lead 2026-12-17: "an aircraft that the
-- pilot ejected from gets the full effect and fire damage. this isn't good. the damage should be based on the in sim
-- damage state and not from whether it's crewed or not"): hit and then gone or ended, or a kill DCS credits to someone.
-- An ejection, a dead pilot or a unit lost with no hit (and a unit the mission removed) is not.
local function has_ev(h, id) return h.evs ~= nil and string.find("," .. h.evs, "," .. id .. "[o,]") ~= nil end
local function destroyed(h)
	if has_ev(h, 28) then return true end                      -- a kill, credited
	if has_ev(h, 6) then return false end                      -- abandoned (hit or not): its damage decides, not the ejection
	return (h.hits or 0) > 0 and ((h.exists or 1) == 0 or (h.dead or 0) ~= 0)
end
local function damage_of(h)
	if destroyed(h) then return 1 end
	local life = h.exists == 1 and h.life or h.life_alive   -- gone without being destroyed: how it was last seen
	if h.life0 > 0 and life and life >= 0 then return math.max(0, math.min(1, 1 - life / h.life0)) end
	return math.min(0.9, 0.3 * (h.hits or 0))
end

-- every damage_poll_s: the life of every aircraft hit so far (one call into the mission for all of them)
local function poll_damage(t)
	if not cb.dmg_on then return end
	if cb.dmg_poll_t and t - cb.dmg_poll_t < (MFX.damage_poll_s or 0.5) and t >= cb.dmg_poll_t then return end
	cb.dmg_poll_t = t
	local res = in_mission(cb.env, DMG_POLL)
	if type(res) ~= "string" then return end
	cb.dmg = cb.dmg or {}
	local listed = {}
	for line in string.gmatch(res, "[^\n]+") do
		local n, hits, dead, life, life0, ex, oid, evs, ws, fs = string.match(line, "^(.-)\t(%-?%d+)\t(%-?%d+)\t(%S+)\t(%S+)\t(%d)\t?([^\t]*)\t?([^\t]*)\t?([^\t]*)\t?(%S*)$")
		if n then
			listed[n] = true
			local h = cb.dmg[n] or {}
			h.oid = tonumber(oid) and tonumber(oid) >= 0 and tostring(math.floor(tonumber(oid))) or h.oid
			h.evs = evs ~= "" and evs or h.evs
			local fk, fmx = string.match(fs or "", "^(%d+),(%d+)$")
			if fk then h.fuel_kg = tonumber(fk); h.fuel_max = tonumber(fmx) end
			local wx, wy, wz, wvx, wvy, wvz, wair, wor = string.match(ws or "", "^([^,]+),([^,]+),([^,]+),([^,]+),([^,]+),([^,]+),(%d)(.*)$")
			if wx and tonumber(wx) and tonumber(wy) and tonumber(wz) and tonumber(wvx) and tonumber(wvy) and tonumber(wvz) then
				h.wreck = {x = tonumber(wx), y = tonumber(wy), z = tonumber(wz), vx = tonumber(wvx), vy = tonumber(wvy), vz = tonumber(wvz), air = wair == "1", t = t}
				local o = {}
				for f in string.gmatch(wor or "", ",([^,]+)") do o[#o + 1] = tonumber(f) end
				if #o == 6 then h.wreck.o = o end
			end
			local was_dead = (h.dead or 0) ~= 0 or h.exists == 0
			local was_hits = h.hits or 0
			h.hits, h.dead, h.life, h.life0, h.exists = tonumber(hits) or 0, tonumber(dead) or 0, tonumber(life) or -1, tonumber(life0) or -1, tonumber(ex) or 0
			if h.exists == 1 and h.life >= 0 then h.life_alive = h.life end
			h.damage = damage_of(h)
			cb.dmg[n] = h
			if MFX.damage_log then
				if h.hits > was_hits and not was_dead then
					L(string.format("aircraft hit: %s, hit %d time(s), life %.3f of %.3f -> damage %.2f (object id %s: in the export by id %s, by name %s)",
						n, h.hits, h.life, h.life0, h.damage, tostring(h.oid), (h.oid and cb.air_ids and cb.air_ids[h.oid]) and "yes" or "no",
						(cb.air_names and cb.air_names[n]) and "yes" or "no"))
				end
				if not was_dead and (h.dead ~= 0 or h.exists == 0) then
					h.dead_t = t
					L(string.format("aircraft %s: %s (mission event %d, events %s, unit %s); still in the export: %s",
						destroyed(h) and "destroyed" or string.format("ended, not destroyed (damage %.2f)", h.damage), n, h.dead, tostring(h.evs),
						h.exists == 1 and "still exists" or "gone", ((cb.air_names and cb.air_names[n]) or (h.oid and cb.air_ids and cb.air_ids[h.oid])) and "yes" or "no"))
				end
			end
		end
	end
	-- forgotten by the mission (reborn, or long destroyed): forgotten here too
	cb.dmg_by_oid = {}
	for n, h in pairs(cb.dmg) do
		if not listed[n] then cb.dmg[n] = nil elseif h.oid then cb.dmg_by_oid[h.oid] = h end
	end
end

-- the unit's description, once per unit (span / length / mass; -1 = unknown: the renderer's defaults)
local function air_info(name, export_id)
	cb.air_info = cb.air_info or {}
	local i = cb.air_info[name]
	if i and (i.ok or (i.tries or 0) >= 3) then return i end
	i = i or {tries = 0}
	if cb.env and name and name ~= "" then
		i.tries = (i.tries or 0) + 1
		local res = in_mission(cb.env, string.format(AIR_INFO, name))
		local cat, span, len, mass, oid = string.match(res or "", "^(%-?%d+) (%S+) (%S+) (%S+) ?(%S*)$")
		if cat then
			i.ok = true; i.span = tonumber(span) or -1; i.len = tonumber(len) or -1; i.mass = tonumber(mass) or -1
			-- once per aircraft: does the export's id for it equal the mission's (damage is matched by id first)?
			L(string.format("aircraft seen: %s, export id %s, mission id %s (%s), span %.1f m, length %.1f m, mass %.0f kg",
				name, tostring(export_id), oid ~= "" and oid or "?", oid == tostring(export_id) and "same" or "different", i.span, i.len, i.mass))
		end
	end
	cb.air_info[name] = i
	return i
end

local function air_fields(tag, t, id, a, p, damage)
	local f, info = a.f, a.info or {}
	return string.format("%s %d %.4f %s %d %.2f %.2f %.2f %.3f %.3f %.3f %.4f %.4f %.4f %.1f %.3f %.2f %.2f %.0f %.2f %.2f %s",
		tag, (cb.air_seq or 0) + 1, t, tostring(id), a.kind, p.x, p.y, p.z, a.vel.x, a.vel.y, a.vel.z, f.x, f.y, f.z, a.agl or 1e5,
		damage, info.span or -1, info.len or -1, info.mass or -1, a.wx or 0, a.wz or 0, a.ty)
end
local function send_air_packet(u, t, id, a, p, damage)
	if not u then return end
	pcall(u.sendto, u, air_fields("MFXA1", t, id, a, p, damage), "127.0.0.1", MFX.cam_port)
	cb.air_seq = (cb.air_seq or 0) + 1
end

-- the kill packet (MFXK1): the aircraft as it was last seen, then the ground every KILL_G_STEP m along its heading
-- (the renderer flies the wreck down to it)
local KILL_G_STEP, KILL_G_N = 500, 12
local function kill_packet(t, id, a, dmg)
	local vx, vz = a.vel.x, a.vel.z
	local h = math.sqrt(vx * vx + vz * vz)
	if h < 1 then vx, vz, h = a.f.x, a.f.z, math.sqrt(a.f.x * a.f.x + a.f.z * a.f.z) end
	if h < 1e-3 then vx, vz, h = 1, 0, 1 end
	local g = {}
	for i = 0, KILL_G_N - 1 do
		local d = i * KILL_G_STEP
		g[#g + 1] = string.format("%.1f", terrain_height(a.pos.x + vx / h * d, a.pos.z + vz / h * d))
	end
	-- then its fuel (kg) and its tanks' size, when the mission told us (none = the renderer burns it as full)
	local fuel = (dmg and dmg.fuel_kg) and string.format(" F %.0f %.0f", dmg.fuel_kg, dmg.fuel_max or 0) or ""
	return air_fields("MFXK1", t, id, a, a.pos, 1) .. " G " .. KILL_G_STEP .. " " .. table.concat(g, " ") .. fuel
end

-- a killed aircraft leaves the export at once and DCS lists no wreck: once the mission confirms the unit destroyed, the
-- renderer gets one kill packet (sent on three frames, in case one is lost; it draws each kill once) and flies the
-- wreck itself. An aircraft that only left the export (range, a camera move) is let go after kill_window_s.
-- WRECK PROBE (the project lead 2026-12-17: the falling wreck "is visible on the F10 map as it descends and therefore
-- its position is serialized somewhere we can find"): for 15 s after a kill near the camera, every 0.5 s, every object
-- that was not there at the kill, within a sphere round it growing with time, from the export's unit and ballistic
-- lists and from the mission's own objects (units, weapons, statics, bases, cargo); the first few are followed, so the
-- log shows which one comes down. Diagnostic: dcs.log only.
-- the export's object lists tried (only "units" and "ballistic" are known to answer; the rest are guesses, logged once)
local PROBE_LAYERS = {"units", "ballistic", "debris", "wrecks", "wreck", "parts", "static", "statics", "shells", "fx", "effects", "objects", "airdromes"}
local WRECK_PROBE = [==[
local out, P = {}, {x = %.1f, y = %.1f, z = %.1f}
local vol = {id = world.VolumeType.SPHERE, params = {point = P, radius = %.0f}}
for _, cat in ipairs({Object.Category.UNIT, Object.Category.WEAPON, Object.Category.STATIC, Object.Category.BASE, Object.Category.CARGO}) do
	pcall(world.searchObjects, cat, vol, function(o)
		local ok, line = pcall(function()
			local nm = tostring(o:getName())
			if string.find(nm, 'parachute', 1, true) then return nil end   -- crew: known already
			local p = o:getPoint()
			local d = o.getDesc and o:getDesc() or {}
			return string.format('%%s|%%s|%%s|%%s|%%s|%%.0f|%%.0f|%%.0f', tostring(cat), tostring(o.id_), tostring(o:getTypeName()), nm, tostring(d.category), p.x, p.y, p.z)
		end)
		if ok and line then out[#out + 1] = line end
		return #out < 160
	end)
end
-- scenery (the project lead 2026-12-17: DCS's falling wings - are they objects?) round where the wreck is now, only
-- what is well above the ground (trees and buildings are not)
local hp = P
local h = mfx_hit and mfx_hit[%q]
if h and h.obj then local ok, p = pcall(h.obj.getPoint, h.obj); if ok and type(p) == 'table' then hp = p end end
pcall(world.searchObjects, Object.Category.SCENERY, {id = world.VolumeType.SPHERE, params = {point = hp, radius = 800}}, function(o)
	local ok, line = pcall(function()
		local p = o:getPoint()
		if p.y - land.getHeight({x = p.x, y = p.z}) < 20 then return nil end
		return string.format('scenery|%%s|%%s|%%s|-|%%.0f|%%.0f|%%.0f', tostring(o.id_), tostring(o:getTypeName()), tostring(o:getName()), p.x, p.y, p.z)
	end)
	if ok and line then out[#out + 1] = line end
	return #out < 240
end)
return table.concat(out, '\n')
]==]
local WRECK_HANDLE = [==[
local h = mfx_hit and mfx_hit[%q]
if not h or not h.obj then return 'no handle' end
local o = h.obj
local r = {}
for _, f in ipairs({'isExist', 'getPoint', 'getVelocity', 'getLife', 'getTypeName', 'inAir'}) do
	local ok, v = pcall(function() return o[f](o) end)
	if not ok then r[#r + 1] = f .. '=error'
	elseif type(v) == 'table' then r[#r + 1] = string.format('%%s=%%.0f,%%.0f,%%.0f', f, v.x or 0, v.y or 0, v.z or 0)
	else r[#r + 1] = f .. '=' .. tostring(v) end
end
return table.concat(r, ' ')
]==]
local function wreck_probe(t)
	if not cb.wprobes then return end
	local keep = {}
	for _, w in ipairs(cb.wprobes) do
		local dt = t - w.t0
		if dt <= 15 then keep[#keep + 1] = w end
		if dt <= 15 and t - (w.last or -1) >= 0.5 then
			w.last = t
			local R = 2500 + 250 * dt
			local function near(p) local dx, dy, dz = p.x - w.p.x, p.y - w.p.y, p.z - w.p.z; return dx * dx + dy * dy + dz * dz < R * R, math.sqrt(dx * dx + dy * dy + dz * dz) end
			for _, layer in ipairs(PROBE_LAYERS) do
				local ok, objs = pcall(Export.LoGetWorldObjects, layer)
				if w.first then   -- which lists the export answers at all
					local n = 0
					if ok and type(objs) == "table" then for _ in pairs(objs) do n = n + 1 end end
					L(string.format("wreck probe: export list '%s': %s", layer, ok and (type(objs) .. (type(objs) == "table" and (", " .. n .. " objects") or "")) or ("error " .. tostring(objs))))
				end
				if ok and type(objs) == "table" then
					w.snap[layer] = w.snap[layer] or {}
					local snap = w.snap[layer]
					for id, o in pairs(objs) do
						local p = type(o) == "table" and o.Position
						if p then
							if w.first then snap[id] = true
							elseif not snap[id] then
								local close, d = near(p)
								local key = layer .. ":" .. tostring(id)
								if close and not w.seen[key] and w.n < 60 and not (layer == "units" and o.Name == "Pilot") then
									w.seen[key] = true; w.n = w.n + 1
									local ty = o.Type or {}
									L(string.format("wreck probe %s +%.1f s: export %s object %s '%s' (%s) type %s.%s.%s.%s at %.0f %.0f %.0f, %.0f m from the kill",
										w.name, dt, layer, tostring(id), tostring(o.Name), tostring(o.UnitName), tostring(ty.level1), tostring(ty.level2), tostring(ty.level3), tostring(ty.level4), p.x, p.y, p.z, d))
									if #w.follow < 6 then w.follow[#w.follow + 1] = {layer = layer, id = id, key = key} end
								end
								for _, f in ipairs(w.follow) do
									if f.key == key and t - (f.said or -1) >= 1 then
										f.said = t
										L(string.format("wreck probe %s +%.1f s: export %s %s now at %.0f %.0f %.0f", w.name, dt, layer, tostring(id), p.x, p.y, p.z))
									end
								end
							end
						end
					end
				end
			end
			if cb.env then
				local res = in_mission(cb.env, string.format(WRECK_PROBE, w.p.x, w.p.y, w.p.z, R, w.name))
				for line in string.gmatch(type(res) == "string" and res or "", "[^\n]+") do
					local cat, oid, tn, nm, dcat, x, y, z = string.match(line, "^([^|]*)|([^|]*)|([^|]*)|([^|]*)|([^|]*)|([^|]*)|([^|]*)|([^|]*)$")
					if oid then
						local key = "mission:" .. oid
						if w.first then w.msnap[oid] = true
						elseif not w.msnap[oid] then
							if not w.seen[key] and w.n < 60 then
								w.seen[key] = true; w.n = w.n + 1
								L(string.format("wreck probe %s +%.1f s: mission object %s category %s type '%s' name '%s' desc.category %s at %s %s %s", w.name, dt, oid, cat, tn, nm, dcat, x, y, z))
								if #w.mfollow < 6 then w.mfollow[#w.mfollow + 1] = {oid = oid} end
							end
							for _, f in ipairs(w.mfollow) do
								if f.oid == oid and t - (f.said or -1) >= 1 then
									f.said = t
									L(string.format("wreck probe %s +%.1f s: mission %s now at %s %s %s", w.name, dt, oid, x, y, z))
								end
							end
						end
					end
				end
				if w.first then L(string.format("wreck probe %s: started at %.0f %.0f %.0f (mission search: %s)", w.name, w.p.x, w.p.y, w.p.z, type(res) == "string" and "ok" or tostring(res))) end
			end
			-- the killed aircraft itself, by its id in the export and by its handle in the mission, once a second
			if t - (w.self_t or -1) >= 1 then
				w.self_t = t
				local ok, o = pcall(Export.LoGetObjectById, w.id)
				local es = "nothing"
				if not ok then es = "error " .. tostring(o)
				elseif type(o) == "table" then
					local p = o.Position or (o.LatLongAlt and {x = 0, y = o.LatLongAlt.Alt or 0, z = 0}) or {}
					es = string.format("'%s' at %.0f %.0f %.0f", tostring(o.Name), p.x or 0, p.y or 0, p.z or 0)
				elseif o ~= nil then es = tostring(o) end
				local ms = cb.env and in_mission(cb.env, string.format(WRECK_HANDLE, w.name)) or "no mission state"
				L(string.format("wreck probe %s +%.1f s: export by id %s: %s; mission handle: %s", w.name, dt, tostring(w.id), es, tostring(ms)))
			end
			w.first = false
		end
	end
	cb.wprobes = #keep > 0 and keep or nil
end

local function send_kill_tails(u, t)
	if not cb.vanished then return end
	local keep = {}
	for _, v in ipairs(cb.vanished) do
		local dt = t - v.t
		local h = (cb.dmg_by_oid and cb.dmg_by_oid[tostring(v.id)]) or (cb.dmg and cb.dmg[v.a.name])
		-- destroyed: gone after hits, or any end event (a crash or the crew killed comes with no hit at all)
		local killed = h and destroyed(h)
		if killed then
			local a = v.a
			v.sent = (v.sent or 0) + 1
			if v.sent == 1 then
				v.pkt = kill_packet(a.t, v.id, a, h)
				if MFX.wreck_probe then
					cb.wprobes = cb.wprobes or {}
					cb.wprobes[#cb.wprobes + 1] = {name = a.name or "?", id = v.id, t0 = t, p = {x = a.pos.x, y = a.pos.y, z = a.pos.z}, first = true,
						snap = {units = {}, ballistic = {}}, msnap = {}, seen = {}, n = 0, follow = {}, mfollow = {}}
				end
				if MFX.damage_log then L(string.format("aircraft killed near the camera: %s, %.1f s after it left the export; its wreck goes to the renderer", a.name or "?", dt)) end
			end
			if v.sent <= 3 and u then pcall(u.sendto, u, v.pkt, "127.0.0.1", MFX.cam_port) end
			-- then DCS's own wreck, each time the mission is read (MFXW1), until it is down or no longer known
			local w = h.wreck
			if w and w.t ~= v.wt and u then
				v.wt = w.t
				local ot = w.o and string.format(" %.3f %.3f %.3f %.3f %.3f %.3f", w.o[1], w.o[2], w.o[3], w.o[4], w.o[5], w.o[6]) or ""
				pcall(u.sendto, u, string.format("MFXW1 %d %.4f %s %.1f %.1f %.1f %.2f %.2f %.2f %d", (cb.air_seq or 0) + 1, w.t, tostring(v.id),
					w.x, w.y, w.z, w.vx, w.vy, w.vz, w.air and 1 or 0) .. ot, "127.0.0.1", MFX.cam_port)
				cb.air_seq = (cb.air_seq or 0) + 1
				if not w.air and not v.down_said then
					v.down_said = true
					if MFX.damage_log then L(string.format("wreck of %s down at %.0f %.0f %.0f, %.1f s after the kill", a.name or "?", w.x, w.y, w.z, t - v.t)) end
				end
			end
			local fresh = w and t - (w.t or -1e9) < 2.0 and w.air
			-- (the first report can take a mission read or two: wait up to 3 s for it, then say if none came)
			local waiting = not v.wt and t - v.t < 3.0
			if not v.wt and not waiting and not v.none_said then
				v.none_said = true
				if MFX.damage_log then L(string.format("no wreck reported for %s: the renderer flies its wreck by itself", a.name or "?")) end
			end
			if v.sent < 3 or waiting or (fresh and t - v.t < 300) then keep[#keep + 1] = v end
		elseif dt >= 0 and dt <= (MFX.kill_window_s or 0) then
			keep[#keep + 1] = v
		end
	end
	cb.vanished = #keep > 0 and keep or nil
end

local function send_aircraft(t)
	local air = cb.air_now
	cb.air_now = nil
	if not air then return end
	cb.air = cb.air or {}
	local names = {}
	if (MFX.air_max or 0) <= 0 or not MFX.enabled or not core_alive() then cb.air_names = nil; cb.air_ids = nil; return end
	if cb.frame % 60 == 1 or cb.air_toggle == nil then cb.air_toggle = airburst_on() end
	if not cb.air_toggle then cb.air_names = nil; cb.air_ids = nil; return end
	table.sort(air, function(a, b) return a.d2 < b.d2 end)
	local u = udp()
	local seen, ids = {}, {}
	for k = 1, #air do
		local id, obj = air[k].id, air[k].obj
		local name = obj.UnitName or ""
		names[name] = true
		ids[tostring(id)] = true
		seen[id] = true
		if k <= MFX.air_max then
			local p = obj.Position
			local a = cb.air[id]
			if not a then a = {pos = copy_pos(p), t = t, vel = {x = 0, y = 0, z = 0}, agl_f = -1e9, wind_f = -1e9}; cb.air[id] = a
			else
				local dt = t - a.t
				if dt > 1e-4 and not (p.x == a.pos.x and p.y == a.pos.y and p.z == a.pos.z) then   -- slow motion repeats positions
					a.vel = {x = (p.x - a.pos.x) / dt, y = (p.y - a.pos.y) / dt, z = (p.z - a.pos.z) / dt}
					a.pos = copy_pos(p); a.t = t
				end
			end
			if cb.frame - a.agl_f >= 15 then a.agl_f = cb.frame; a.agl = p.y - terrain_height(p.x, p.z) end
			if cb.frame - a.wind_f >= 120 then a.wind_f = cb.frame; a.wx, a.wz = mission_wind(p.x, p.y - 100, p.z) end
			a.name = name
			local info = air_info(name, id)
			local h, pt = tonumber(obj.Heading) or 0, tonumber(obj.Pitch) or 0
			local fx, fy, fz = math.cos(pt) * math.cos(h), math.sin(pt), math.cos(pt) * math.sin(h)
			local dmg = (cb.dmg_by_oid and cb.dmg_by_oid[tostring(id)]) or (cb.dmg and cb.dmg[name])
			local kind = obj.Type.level2 == 2 and 2 or 1
			local ty = string.gsub(tostring(obj.Name or "?"), "%s", "_")
			a.kind, a.f, a.ty, a.info = kind, {x = fx, y = fy, z = fz}, ty, info
			send_air_packet(u, t, id, a, p, dmg and dmg.damage or 0)
		end
	end
	-- damaged aircraft that left the export (a wreck DCS no longer lists): said once, for tuning
	if MFX.damage_log and cb.dmg then
		for n, h in pairs(cb.dmg) do
			if (h.damage or 0) > 0 and cb.air_names and (cb.air_names[n] or (h.oid and cb.air_ids and cb.air_ids[h.oid])) and not names[n] and not (h.oid and ids[h.oid]) and not h.left_logged then
				h.left_logged = true
				L(string.format("damaged aircraft no longer in the export near the camera: %s (damage %.2f, %s)", n, h.damage or 0,
					h.dead_t and string.format("%.1f s after it was destroyed", t - h.dead_t) or "not destroyed"))
			end
		end
	end
	cb.air_names = names; cb.air_ids = ids
	for id, a in pairs(cb.air) do
		if not seen[id] then
			if a.kind and (MFX.kill_window_s or 0) > 0 then   -- gone: perhaps killed (send_kill_tails decides)
				cb.vanished = cb.vanished or {}
				local again = false   -- left before (a camera move) and is still being watched: one entry per aircraft
				for _, v in ipairs(cb.vanished) do if v.id == id then again = true; if not v.sent then v.a = a; v.t = a.t end end end
				if not again then cb.vanished[#cb.vanished + 1] = {id = id, a = a, t = a.t} end
			end
			cb.air[id] = nil
		end
	end
	send_kill_tails(u, t)
	pcall(wreck_probe, t)
end

-- ---------------------------------------------------------------- callbacks
-- is a mission's world loaded? cb.in_mission: true from onMissionLoadEnd to onSimulationStop, false from DCS start
-- (frames also run at the main menu); nil = not known (handed over by an older logic version mid-flight): then the
-- mission file name alone decides. A mission is always loaded from a file, so an empty name = no mission (also covers
-- a menu background scene, should DCS ever report its load as a mission load).
local function world_ready()
	if cb.in_mission == false then return false end
	if not (DCS and DCS.getMissionFilename) then return cb.in_mission == true end
	local ok, fn = pcall(DCS.getMissionFilename)
	return ok and type(fn) == "string" and fn ~= ""
end
local function diag_begin()
	local every = tonumber(MFX.diag_every_s) or 0
	if every <= 0 then cb.diag = nil; return nil end
	local now = diag_clock()
	if not cb.diag then cb.diag = {t0 = now, frames = 0, total = 0, worst = 0, get = 0, loop = 0, get_worst = 0, alloc_kb = 0, gc_runs = 0, obj = 0, msl = 0} end
	return now
end
local function diag_end(f0)
	local d = cb.diag
	if not d or not f0 then return end
	local now = diag_clock()
	d.frames = d.frames + 1; d.total = d.total + (now - f0); d.worst = math.max(d.worst, now - f0)
	local win = now - d.t0
	if win >= (tonumber(MFX.diag_every_s) or 0) and d.frames > 0 then
		local n = d.frames
		L(string.format("diag %.1f s: %d frames; this hook %.2f ms/frame avg, worst %.2f ms; world-object list %.2f ms/frame avg (DCS building it %.2f, our pass %.2f), worst %.2f ms; up to %d objects, %d missiles; the list allocates %.1f MB/s; Lua memory %.0f MB; collections seen during the list %d",
			win, n, 1000 * d.total / n, 1000 * d.worst, 1000 * (d.get + d.loop) / n, 1000 * d.get / n, 1000 * d.loop / n, 1000 * d.get_worst,
			d.obj, d.msl, d.alloc_kb / 1024 / math.max(win, 1e-3), collectgarbage("count") / 1024, d.gc_runs))
		cb.diag = nil
	end
end
function cb.onSimulationFrame()
	cb.ready = world_ready()
	if not cb.ready then return end   -- at the menu: nothing at all (no terrain, no mission scripting, no export reads)
	local f0 = diag_begin()
	local ok, err = pcall(function()
		cb.frame = (cb.frame or 0) + 1
		keep_recorder(cb.frame)
		finish_reload(cb.frame)
		local cam = Export.LoGetCameraPosition()
		if not cam then return end
		local t = DCS.getModelTime()
		send_camera(cam, t)
		if cb.frame % 120 == 2 then send_geo(cam, t) end
		local tg = math.floor(MFX.test_ground_frames or 0)
		if tg > 0 and cb.frame % tg == 1 then send_test_ground(cam) end
		track_missiles(t, cam)
		send_missiles(t, cam)
		send_wind(t, cam)
		keep_damage_recorder(cb.frame)
		keep_range(cb.frame)
		poll_damage(t)
		send_aircraft(t)
	end)
	if not ok and not cb.err_logged then cb.err_logged = true; L("frame error: " .. tostring(err)) end
	diag_end(f0)
end
local function forget_mission()
	cb.recorder_on = false; cb.env = nil; cb.flying = {}; cb.mis = nil
	cb.dmg_on = false; cb.dmg_tries = 0; cb.dmg = nil; cb.dmg_poll_t = nil
	cb.air = nil; cb.air_info = nil; cb.air_names = nil; cb.air_ids = nil; cb.air_now = nil; cb.dmg_by_oid = nil; cb.vanished = nil; cb.wprobes = nil
end
function cb.onSimulationStart() cb.recorder_on = false; cb.recorder_tries = 0 end
function cb.onMissionLoadEnd() forget_mission(); cb.recorder_tries = 0; cb.in_mission = true end
function cb.onSimulationStop() forget_mission(); cb.in_mission = false; cb.ready = false end

-- handover between logic versions (live reload): missiles in flight and the sequence numbers carry on
function cb.mfx_export()
	return {flying = cb.flying, ev_seq = cb.ev_seq, cam_seq = cb.cam_seq, env = cb.env, recorder_on = cb.recorder_on,
		in_mission = cb.in_mission, dmg_on = cb.dmg_on, dmg = cb.dmg, air = cb.air, air_info = cb.air_info, air_names = cb.air_names,
		air_ids = cb.air_ids, dmg_by_oid = cb.dmg_by_oid, air_seq = cb.air_seq,
		reload = cb.reload}   -- (a range reload: the loader starts this logic afresh on the mission load it caused)
end
-- pre-release logic versions hand over their missiles as `bal` = {p, t, t0, v, name, lvl3}
local function from_old(bal)
	local flying = {}
	for id, e in pairs(bal or {}) do
		if type(e) == "table" and type(e.p) == "table" then
			flying[id] = {pos = e.p, t = e.t, launch_t = e.t0, vel = e.v, name = e.name, level3 = e.lvl3}
		end
	end
	return flying
end
function cb.mfx_import(s)
	s = s or {}
	cb.flying = s.flying or from_old(s.bal)
	cb.ev_seq = s.ev_seq; cb.cam_seq = s.cam_seq
	cb.env = s.env or s.state
	cb.dmg_on = s.dmg_on; cb.dmg = s.dmg; cb.air = s.air; cb.air_info = s.air_info; cb.air_names = s.air_names; cb.air_ids = s.air_ids; cb.dmg_by_oid = s.dmg_by_oid; cb.air_seq = s.air_seq
	cb.reload = s.reload
	cb.in_mission = s.in_mission   -- nil from an older version: the mission file name decides (world_ready)
	if s.recorder_on ~= nil then cb.recorder_on = s.recorder_on else cb.recorder_on = s.injected end
	-- the loader copies the old version's plain fields across first: an older version's frame count and recorder tries
	-- carry on under the new names, its other old-name fields go, and each version logs its warnings once
	cb.frame = cb.frame or cb.f; cb.recorder_tries = cb.recorder_tries or cb.inj_try
	cb.bal = nil; cb.state = nil; cb.injected = nil; cb.inj_try = nil; cb.f = nil
	cb.err_logged = nil; cb.export_warned = nil
end
function cb.mfx_shutdown() if cb.udp then pcall(cb.udp.close, cb.udp); cb.udp = nil end end

if cb.in_mission == nil then cb.in_mission = false end   -- a fresh start: no mission until onMissionLoadEnd (an import, which
-- runs after this, carries the old version's state over)
L("missile_fx logic ready (camera -> UDP " .. MFX.cam_port .. ", bursts -> " .. EVENTS_FILE .. ")")
return cb
