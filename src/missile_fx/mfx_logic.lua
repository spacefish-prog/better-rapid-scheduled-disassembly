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
	max_m = 25000,        -- bursts farther than this from the camera are not sent (the renderer culls off-screen ones itself)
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
	pcall(u.sendto, u, string.format("MFXG1 %.5f %.5f %d %d %d %.1f %.2f", g.latitude, g.longitude, mc.y, mc.m, mc.d, mc.start + t, utc),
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
	for id, obj in pairs(objects) do
		n_obj = n_obj + 1
		if is_missile(obj) then present[id] = true; n_msl = n_msl + 1; follow(id, obj, t, launched_now) end
	end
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
		local cam = Export.LoGetCameraPosition()
		if not cam then return end
		local t = DCS.getModelTime()
		send_camera(cam, t)
		if cb.frame % 120 == 2 then send_geo(cam, t) end
		local tg = math.floor(MFX.test_ground_frames or 0)
		if tg > 0 and cb.frame % tg == 1 then send_test_ground(cam) end
		track_missiles(t, cam)
	end)
	if not ok and not cb.err_logged then cb.err_logged = true; L("frame error: " .. tostring(err)) end
	diag_end(f0)
end
local function forget_mission()
	cb.recorder_on = false; cb.env = nil; cb.flying = {}; cb.mis = nil
end
function cb.onSimulationStart() cb.recorder_on = false; cb.recorder_tries = 0 end
function cb.onMissionLoadEnd() forget_mission(); cb.recorder_tries = 0; cb.in_mission = true end
function cb.onSimulationStop() forget_mission(); cb.in_mission = false; cb.ready = false end

-- handover between logic versions (live reload): missiles in flight and the sequence numbers carry on
function cb.mfx_export()
	return {flying = cb.flying, ev_seq = cb.ev_seq, cam_seq = cb.cam_seq, env = cb.env, recorder_on = cb.recorder_on,
		in_mission = cb.in_mission}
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
