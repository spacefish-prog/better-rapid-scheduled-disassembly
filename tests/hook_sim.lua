-- Offline harness for the missile_fx hook: runs the REAL loader (src/missile_fx_hook.lua) and logic
-- (src/missile_fx/mfx_logic.lua) against a stubbed DCS and a fake LuaSocket, flies missiles and a bomb through it, and
-- prints, one JSON object per line, every UDP packet and log line the hook produced. tests/check.py reads it.
-- Run: luajit tests/hook_sim.lua src/missile_fx_hook.lua src/missile_fx/mfx_logic.lua   (LuaJIT = Lua 5.1, as DCS)
-- Env: MFX_TMP (scratch prefix), MFX_CORE_ALIVE / MFX_CORE_STALE (renderer heartbeat), MFX_CAM_FAR (player 200 km
-- away), MFX_AIRBURST_OFF (desktop toggle off), MFX_SECOND_LOADER (a second loader copy is also installed)
local hook_path = arg[1] or "src/missile_fx_hook.lua"
local logic_path = arg[2] or "src/missile_fx/mfx_logic.lua"
local WIND = {x = 3.0, z = -4.0}

local out = {}
local function rec(kind, a) out[#out + 1] = {kind = kind, a = a} end

-- fake LuaSocket: records every datagram
package.preload["socket"] = function()
	return {_VERSION = "LuaSocket fake", udp = function()
		return {settimeout = function() end, close = function() end,
			sendto = function(_, data, host, port) rec("udp", string.format("%s|%s|%s", host, tostring(port), data)); return #data end}
	end}
end
-- PHASE: "menu" (DCS started, no mission: no map; the real terrain module crashes DCS here) or "mission". Any terrain or
-- export read outside a mission is recorded as "menu" (tests/check.py: there must be none)
PHASE = "menu"
local function world(what) if PHASE ~= "mission" then rec("menu", what) end end
-- MFX_SHORE: a coastline along x = 300 - DCS's surface type says sea below it and land above (heights 0 / 5)
package.preload["terrain"] = function()
	world("require terrain")
	if os.getenv("MFX_SHORE") then
		return {GetHeight = function(x) world("GetHeight"); return x < 300 and 0 or 5 end,
			GetSurfaceType = function(x) world("GetSurfaceType"); return x < 300 and "sea" or "land" end}
	end
	return {GetHeight = function() world("GetHeight"); return 0 end}
end

-- the logic file lives where the loader looks: <writedir>Scripts\MissileFX\mfx_logic.lua (a flat file name here)
local WD = os.getenv("MFX_TMP") or "/tmp/mfx_"
local DIR = WD .. "Scripts\\MissileFX\\"
local LOGIC_AT = DIR .. "mfx_logic.lua"
local MT = {}
local function put(path, text) local f = assert(io.open(path, "w")); f:write(text); f:close(); MT[path] = (MT[path] or 0) + 1 end
local lf = assert(io.open(logic_path)); local LOGIC_SRC = lf:read("*a"); lf:close()
if os.getenv("MFX_DIAG") then   -- diagnostics on, every 2 s of real time
	local n
	LOGIC_SRC, n = LOGIC_SRC:gsub("\tdiag_every_s = 0,", "\tdiag_every_s = 2,")
	assert(n == 1, "diag_every_s default not found")
end
put(LOGIC_AT, LOGIC_SRC)
os.remove(DIR .. "mfx_events.txt")
if os.getenv("MFX_AIRBURST_OFF") then put(DIR .. "mfx_airburst.txt", "off\n") else os.remove(DIR .. "mfx_airburst.txt") end
if os.getenv("MFX_CORE_ALIVE") then put(DIR .. "mfx_core_alive.txt", "mfx_core test\n") else os.remove(DIR .. "mfx_core_alive.txt") end

lfs = {writedir = function() return WD end, currentdir = function() return "C:\\DCS\\" end, mkdir = function() return true end,
	attributes = function(path)
		local f = io.open(path); if not f then return nil end; f:close()
		if path:find("mfx_core_alive", 1, true) then return {modification = os.time() - (os.getenv("MFX_CORE_STALE") and 60 or 0)} end
		return {modification = MT[path] or 0}
	end}
log = {INFO = 0, write = function(_, _, msg) rec("log", msg); if os.getenv("MFX_VERBOSE") then io.stderr:write(msg, "\n") end end}
local T = 0
local cb
DCS = {setUserCallbacks = function(c) cb = c end, getModelTime = function() return T end, getRealTime = function() return T end,
	getMissionFilename = function() return PHASE == "mission" and "C:\\Missions\\test.miz" or "" end,
	getCurrentMission = function()
		if os.getenv("MFX_NO_MISSION") then return nil end
		return {mission = {date = {Day = 21, Year = 2026, Month = 6}, start_time = 43200, theatre = "Caucasus"}}
	end}
local mission_installed = false
local dmg_installed = false
net = {dostring_in = function(_, code)
	-- aircraft damage (the recorder, its alive check, the poll) and unit descriptions
	if code:find("mfx_dmg_installed = true", 1, true) then dmg_installed = true; return "true" end
	if code:find("return tostring(mfx_dmg_installed == true and (mfx_dmg_v or 0) >= 5)", 1, true) then return tostring(dmg_installed) end
	if code:find("for n, h in pairs(mfx_hit", 1, true) then   -- Red-1 is hit at 4 s (life 40 of 100), destroyed at 8 s
		-- Red-3 is hit once (life 70 of 100) and its pilot ejects at 6 s: hit, unit lost, ejection - abandoned, not destroyed
		local r3 = T >= 6 and "\nRed-3\t1\t6\t-1.000\t-1.000\t0\t405\t2,30,6," or (T >= 3 and "\nRed-3\t1\t0\t70.000\t100.000\t1\t405\t2," or "")
		-- Red-4 (an A-10C, 2026-12-17): its pilot killed at 5 s, the airframe still listed and flying on; it leaves the
		-- export at 9 s, and its handle's first wreck report comes only at 9.4 s (a few mission reads later)
		if T >= 5 then
			r3 = r3 .. "\nRed-4\t1\t28\t-1.000\t-1.000\t" .. (T < 9 and "1" or "0") .. "\t407\t2,28,\t" ..
				(T >= 9.4 and string.format("%.1f,%.1f,%.1f,120.00,-20.00,0.00,1", 1000 + 120 * T, 1500 - 20 * (T - 9), -1500) or "-")
		end
		-- (alive, it reports its fuel: 1240 kg of 3376 kg tanks; destroyed, the hook keeps what it last read)
		if T < 4 then return r3 elseif T < 8 then return "Red-1\t1\t0\t40.000\t100.000\t1\t401\t2,\t-\t1240,3376" .. r3 end
		-- destroyed: its handle still knows the falling wreck: on along its track, sinking at 50 m/s once it is gone from
		-- the export (12 s), on the ground from 14 s
		local wt = math.max(T - 12, 0)
		local ws = T < 14 and string.format("%.1f,%.1f,%.1f,200.00,%.2f,0.00,1,0.000,-0.600,0.800,0.000,0.800,0.600", -2000 + 200 * T, 3000 - 25 * wt * wt, 500, -50 * wt)
			or string.format("%.1f,%.1f,%.1f,0.00,0.00,0.00,0", -2000 + 200 * 14, 3000 - 100, 500)
		return "Red-1\t2\t28\t-1.000\t-1.000\t0\t401\t2,28,\t" .. ws .. r3
	end
	if code:find("getDesc()", 1, true) and code:find("Unit.getByName", 1, true) then
		if code:find('"Red-1"', 1, true) then return "0 11.36 17.32 14000 401" end
		if code:find('"Red-H"', 1, true) then return "1 21.30 25.20 11000 16781825" end
		return ""
	end
	if code:find("(world and timer)", 1, true) then return "yes" end   -- the probe for a mission scripting state
	if code:find("mfx_installed = true", 1, true) then mission_installed = true; return "true" end
	if code:find("return tostring(mfx_installed)", 1, true) then return tostring(mission_installed) end
	if code:find("getWind", 1, true) then return string.format("%.3f,%.3f", WIND.x, WIND.z) end
	if code:find("mfx_wmass", 1, true) then   -- warhead masses the mission script recorded at the shots
		if code:find("SA-6 3M9", 1, true) then return "59" end
		if code:find("SA5B55", 1, true) then return "133" end
		return ""   -- unknown (the AIM-120): the hook must fall back
	end
	return ""
end}

-- world: a SAM climbing at 30 deg, 700 m/s, bursting at 2 s; an SA-10 bursting at 2.5 s; an AIM-120 at 1000 m/s
-- bursting at 8 s; a bomb hitting the ground; a slow AAM high up that only leaves the export at 5 s
-- the game's missile data as DCS's GUI state holds it (resource_by_unique_name, flat keys): one per layout the hook reads
resource_by_unique_name = {
	["weapons.missiles.AIM_120C"] = {name = "AIM_120C", Diam = 178, exhaust = {0.8, 0.8, 0.8, 0.05}, smoke_opacity_type = 1, X_back = -1.8,
		ModelData = {[14] = -1, [15] = -1, [16] = 8, [17] = 0, [23] = 6.41, [30] = 16325, [31] = 0}},   -- the flight model's stage table
	["weapons.missiles.SA5B55"] = {name = "SA5B55", Diam = 860, exhaust = {1, 1, 1, 1}, X_back = -4.1,
		ModelData = {[14] = 0.9, [15] = 0, [16] = 10.6, [17] = 0, [23] = 87.74, [30] = 210000, [31] = 0}},
	["weapons.missiles.AIM_9X"] = {name = "AIM_9X", Diam = 127, exhaust = {1, 1, 1, 1}, X_back = -1.5, controller = {boost_start = 0, march_start = 0},
		booster = {work_time = 0.001, smoke_transparency = 0.5},
		march = {work_time = 5.2, fuel_mass = 27.2, impulse = 235, smoke_transparency = 0.5, smoke_color = {0.7, 0.7, 0.7}, smoke_opacity_type = 1}},
	-- a built-in missile (the game's P_27T): a diameter, an exhaust and a nozzle, but no motor in any layout
	["weapons.missiles.SA-6_3M9"] = {name = "SA-6_3M9", Diam = 330, exhaust = {1, 1, 1, 1}, X_back = -2.0},
}
local sam_v = {x = 700 * math.cos(math.rad(30)) * math.cos(math.rad(60)), y = 700 * math.sin(math.rad(30)),
	z = 700 * math.cos(math.rad(30)) * math.sin(math.rad(60))}
local sam_p = {x = 1000, y = 3000, z = 2000}
local aam_p, aam_v = {x = 5000, y = 6000, z = 0}, {x = 0, y = 0, z = 1000}
local bomb_p, bomb_v = {x = -500, y = 400, z = 0}, {x = 200, y = -150, z = 0}
local OBJ = {}
local CAM = {p = {x = os.getenv("MFX_CAM_FAR") and 200000 or 0, y = 2000, z = 0},
	x = {x = 0.6, y = 0.0, z = 0.8}, y = {x = 0, y = 1, z = 0}, z = {x = -0.8, y = 0, z = 0.6}}
Export = {
	-- MFX_HILLY: a sloped plane, different along x and z (a transposed grid shows), well above sea level
	-- (no map at the menu: the export's altitude answers nothing, so the hook would fall back to the terrain module)
	LoGetAltitude = function(x, z)
		world("LoGetAltitude")
		if PHASE ~= "mission" then return nil end
		if os.getenv("MFX_HILLY") then return 200 + 0.1 * x + 0.05 * z end
		if os.getenv("MFX_SHORE") then return x < 300 and 0 or 5 end
		return 0
	end,
	LoGetCameraPosition = function() return CAM end,
	LoGetWorldObjects = function() world("LoGetWorldObjects"); return OBJ end,
	LoLoCoordinatesToGeoCoordinates = function(x, z) return {latitude = 42.25, longitude = 41.75} end,
}

dofile(hook_path)
if os.getenv("MFX_SECOND_LOADER") then   -- a second loader copy must stay idle
	local first = cb; cb = nil
	dofile(hook_path)
	rec("meta2", tostring(cb == nil))
	cb = first
end
assert(cb, "hook did not register callbacks")
-- the main menu after DCS start: frames run, no map (2026-12-02: a terrain read here crashed DCS)
for f = 1, 120 do T = f * 0.01; cb.onSimulationFrame() end
T = 0
PHASE = "mission"
cb.onMissionLoadEnd(); cb.onSimulationStart()

local dt = 1 / 60
for f = 1, 900 do   -- 15 s
	T = f * dt
	OBJ = {}
	if T < 2.0 then
		local Ts = (f == 119) and (118 * dt) or T   -- the frame before the burst repeats the last position (slow-mo, VR)
		OBJ["101"] = {Name = "SA-6 3M9", Type = {level1 = 4, level2 = 4, level3 = 34, level4 = 1},
			Position = {x = sam_p.x + sam_v.x * Ts, y = sam_p.y + sam_v.y * Ts, z = sam_p.z + sam_v.z * Ts}}
	end
	if T < 2.5 then
		OBJ["808"] = {Name = "SA5B55", Type = {level1 = 4, level2 = 4, level3 = 34, level4 = 80}, Position = {x = 1200 + 1400 * T, y = 3500 + 400 * T, z = 2300}}
	end
	if T < 8.0 then
		OBJ["303"] = {Name = "AIM_120C", Type = {level1 = 4, level2 = 4, level3 = 7, level4 = 106},
			Position = {x = aam_p.x + aam_v.x * T, y = aam_p.y + aam_v.y * T, z = aam_p.z + aam_v.z * T}}
	end
	if T >= 6.0 and T < 9.0 then   -- an SA-2 launched after the hook started: its time since launch is known (3 s at the
		-- burst), and it flies across the live logic reload at 7.5 s (the handover keeps its launch time)
		OBJ["505"] = {Name = "SA2V755", Type = {level1 = 4, level2 = 4, level3 = 34, level4 = 9}, Position = {x = 800, y = 2500 + 300 * (T - 6), z = 600 * (T - 6)}}
	end
	-- launched after the hook started (their motors' smoke is sent, MFXM1), flying on to the end of the run
	if T >= 1.0 then
		local L = T - 1.0
		OBJ["313"] = {Name = "AIM_120C", Type = {level1 = 4, level2 = 4, level3 = 7, level4 = 106}, Position = {x = 500 * L, y = 9000, z = -3000}}
		OBJ["919"] = {Name = "AIM_9X", Type = {level1 = 4, level2 = 4, level3 = 7, level4 = 107}, Position = {x = -2000, y = 2000, z = 400 * L}}
		OBJ["121"] = {Name = "SA-6 3M9", Type = {level1 = 4, level2 = 4, level3 = 34, level4 = 1}, Position = {x = 2500, y = 800 + 500 * L, z = -2500}}   -- (a name with a space)
		OBJ["818"] = {Name = "SA5B55", Type = {level1 = 4, level2 = 4, level3 = 34, level4 = 80}, Position = {x = 3000, y = 1000 + 600 * L, z = 3000}}
		-- the game repeating a fast missile's position over frames (here every third frame moves it): its packets must carry
		-- the time of the position they hold, not the frame's
		local Lq = math.floor(L / (3 * dt) + 1e-6) * 3 * dt
		OBJ["717"] = {Name = "SA5B55", Type = {level1 = 4, level2 = 4, level3 = 34, level4 = 80}, Position = {x = -3000, y = 1000 + 1000 * Lq, z = 3000}}
	end
	if T < 5.0 then
		OBJ["909"] = {Name = "AIM_9X", Type = {level1 = 4, level2 = 4, level3 = 7, level4 = 107}, Position = {x = -9000, y = 7000, z = 120 * T}}
	end
	local by = bomb_p.y + bomb_v.y * T
	if by > 2 then OBJ["202"] = {Name = "MK_82", Type = {level1 = 4, level2 = 5, level3 = 9, level4 = 1}, Position = {x = bomb_p.x + bomb_v.x * T, y = by, z = 0}} end
	-- aircraft: a jet at 200 m/s 1 km above the camera (hit at 4 s, destroyed at 8 s, its wreck gone from the export at
	-- 12 s), a hovering helicopter, and a jet 150 km away (too far to send: air_range_m, 100 km since 2026-12-18)
	if T < 12.0 then
		OBJ["401"] = {Name = "MiG-29S", UnitName = "Red-1", Type = {level1 = 1, level2 = 1, level3 = 1, level4 = 1}, Heading = 0.0, Pitch = 0.0,
			Position = {x = -2000 + 200 * T, y = 3000, z = 500}}
	end
	-- a jet that leaves (out of range, a camera move) at 6 s without a hit: no kill smoke
	if T < 6.0 then
		OBJ["404"] = {Name = "Su-27", UnitName = "Red-2", Type = {level1 = 1, level2 = 1, level3 = 1, level4 = 3}, Heading = 0.0, Pitch = 0.0,
			Position = {x = 3000, y = 2500, z = 0}}
	else OBJ["404"] = nil end
	if T >= 12.0 then OBJ["401"] = nil end
	if T < 9.0 then
		OBJ["407"] = {Name = "A-10C", UnitName = "Red-4", Type = {level1 = 1, level2 = 1, level3 = 1, level4 = 6}, Heading = 0.0, Pitch = 0.0,
			Position = {x = 1000 + 120 * T, y = 1500, z = -1500}}
	else OBJ["407"] = nil end
	if T < 6.0 then
		OBJ["405"] = {Name = "Su-25T", UnitName = "Red-3", Type = {level1 = 1, level2 = 1, level3 = 1, level4 = 4}, Heading = 0.0, Pitch = 0.0,
			Position = {x = -1000 + 150 * T, y = 800, z = 2000}}
	else OBJ["405"] = nil end
	OBJ["402"] = {Name = "Mi-8MT", UnitName = "Red-H", Type = {level1 = 1, level2 = 2, level3 = 1, level4 = 1}, Heading = 1.0, Pitch = 0.0,
		Position = {x = 1000, y = 300, z = -800}}
	OBJ["403"] = {Name = "F-15C", UnitName = "Blue-far", Type = {level1 = 1, level2 = 1, level3 = 1, level4 = 2}, Heading = 0, Pitch = 0,
		Position = {x = 150000, y = 8000, z = 0}}
	if f == 450 then put(LOGIC_AT, LOGIC_SRC .. "\n-- edited mid-flight\n") end   -- live edit: picked up
	if f == 560 then put(LOGIC_AT, "this is not lua (((") end                   -- broken save: refused
	cb.onSimulationFrame()
end

-- back to the menu after the mission: frames run again with no map
cb.onSimulationStop(); PHASE = "menu"
for f = 1, 120 do cb.onSimulationFrame() end

local function q(s) return string.format("%q", s) end
print(string.format('{"meta": {"sam_v": [%.17g, %.17g, %.17g], "aam_v": [%.17g, %.17g, %.17g], "wind": [%g, %g], "cam": [%g, %g, %g], "frames": 900}}',
	sam_v.x, sam_v.y, sam_v.z, aam_v.x, aam_v.y, aam_v.z, WIND.x, WIND.z, CAM.p.x, CAM.p.y, CAM.p.z))
for _, r in ipairs(out) do print(string.format('{"%s": %s}', r.kind, q(r.a))) end
