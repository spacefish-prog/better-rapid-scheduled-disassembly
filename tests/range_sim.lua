-- Offline check of the test range (src/missile_fx/mfx_range.lua) in a stub mission: 10 minutes of it, the SA-8 running
-- out of missiles at 100 s. Run: luajit tests/range_sim.lua src/missile_fx/mfx_range.lua (tests/check.py runs it).
local T, sched, groups, logs = 0, {}, {}, {}
env = {info = function(s) logs[#logs + 1] = s end}
coalition = {side = {RED = 1, BLUE = 2}, getCountryCoalition = function(id) return id == 0 and 1 or 2 end}
country = {id = {RUSSIA = 0, USA = 2}}
Group = {Category = {AIRPLANE = 0, HELICOPTER = 1, GROUND = 2}, getByName = function(n) return groups[n] end}
Weapon = {Category = {MISSILE = 1}}
-- a runway along 82 deg through the field: course is DCS's (minus the heading)
local RW_H = math.rad(82)
land = {SurfaceType = {LAND = 1, RUNWAY = 4}, getHeight = function() return 150 end,
	getSurfaceType = function(p)
		local ex, ez = p.x + 83000, p.y - 835000
		local along = ex * math.cos(RW_H) + ez * math.sin(RW_H)
		local across = -ex * math.sin(RW_H) + ez * math.cos(RW_H)
		return (math.abs(across) < 30 and math.abs(along) < 1500) and 4 or 1
	end}
AI = {Option = {Ground = {id = {ROE = 0, ALARM_STATE = 9}, val = {ROE = {OPEN_FIRE = 2}, ALARM_STATE = {RED = 2}}},
	Air = {id = {ROE = 0, REACTION_ON_THREAT = 1, ECM_USING = 13, FLARE_USING = 4},
	       val = {ROE = {WEAPON_HOLD = 4}, REACTION_ON_THREAT = {NO_REACTION = 0}, ECM_USING = {NEVER_USE = 0}, FLARE_USING = {NEVER = 0}}}}}
Airbase = {getByName = function(n) return n == "Mozdok" and {getPoint = function() return {x = -83000, y = 150, z = 835000} end,
	getRunways = function() return {{course = -RW_H, length = 3000, position = {x = -83000, y = 150, z = 835000}}} end} or nil end}
timer = {getTime = function() return T end, scheduleFunction = function(f, a, t) sched[#sched + 1] = {f, a, t} end}
local ammo, bad = 6, 0
coalition.addGroup = function(cid, cat, g)
	if not (g.name and g.units[1].type and g.units[1].x and g.units[1].y) then bad = bad + 1 end
	if cat == 2 then   -- a battery from the range's list (its units as listed), each kind always in its own place
		local kind = g.name:match("^MFX range (%S+) %d+$")
		local b
		for _, x in ipairs(mfx_range.batteries) do if x.kind == kind then b = x end end
		if not b or #g.units ~= #b.units then bad = bad + 1
		else for i, u in ipairs(g.units) do if u.type ~= b.units[i][1] then bad = bad + 1 end end end
		local here = string.format("%.1f %.1f", g.units[1].x, g.units[1].y)
		SAM_AT = SAM_AT or {}
		-- (as many places as sam_bearings gives, never more)
		if not SAM_AT[here] then SAM_AT[here] = true; N_AT = (N_AT or 0) + 1 end
		if N_AT > #(mfx_range.sam_bearings or {0}) then bad = bad + 1 end
		KINDS = KINDS or {}
		KINDS[#KINDS + 1] = kind
	end
	if cat ~= 2 and not (#g.route.points == 3 and g.units[1].alt and g.units[1].speed) then bad = bad + 1 end
	-- every target at msl_m or low_msl_m when set (above the cloud deck and below it), else under the deck
	if cat ~= 2 then
		local alt, R = g.units[1].alt, mfx_range
		local hi, lo = R.msl_m and math.abs(alt - R.msl_m) < 0.5, R.msl_m and (R.low_share or 0) > 0 and math.abs(alt - R.low_msl_m) < 0.5
		if R.msl_m and not (hi or lo) or not R.msl_m and alt > 2100 then bad = bad + 1 end
		N_HI = (N_HI or 0) + (hi and 1 or 0); N_LO = (N_LO or 0) + (lo and 1 or 0)
	end
	if cat ~= 2 and not mfx_range.any_heading then   -- along the runway, either way
		local p0, p2 = g.route.points[1], g.route.points[3]
		local h = math.deg(math.atan2(p2.y - p0.y, p2.x - p0.x)) % 180
		if math.abs(h - 82) > 1 then bad = bad + 1 end
		local at = string.format("%.0f %.0f %.0f", p0.x, p0.y, g.units[1].alt)   -- every one from the same place
		AIR_AT = AIR_AT or at
		if at ~= AIR_AT then bad = bad + 1 end
	end
	if (cat == 2) ~= (cid == 0) then bad = bad + 1 end   -- the SA-8 red, the aircraft blue
	local alive = true
	local p = {x = g.units[1].x, y = 150, z = g.units[1].y}
	local u = {isExist = function() return alive end, getPoint = function() return p end,
		getAmmo = function() return cat == 2 and {{count = ammo, desc = {category = 1}}} or {} end}
	groups[g.name] = {isExist = function() return alive end, getUnit = function() return u end, getUnits = function() return alive and {u} or {} end,
		destroy = function() alive = false; groups[g.name] = nil end, getController = function() return {setOption = function() end} end}
	if cat == 2 then ammo = 6 end
end
assert(dofile(arg[1]) == "true", "the range did not start")
for _ = 1, 300 do
	T = T + 2
	if T >= 40 and T <= 80 and T % 10 == 0 then ammo = ammo - 1 end   -- five launches, one every 10 s
	if T == 100 then ammo = 0 end
	if mfx_range.want_reload and not RELOAD_AT then RELOAD_AT = T end
	local now = sched; sched = {}
	for _, s in ipairs(now) do local nt = s[1](s[2], T); if nt then sched[#sched + 1] = {s[1], s[2], nt} end end
end
mfx_range.stop("test")
local n_sam, n_air, n_out, errs, left = 0, 0, 0, 0, 0
for _, l in ipairs(logs) do
	if l:find("MFX range %S+ %d+ put down") then n_sam = n_sam + 1 end
	if l:find(" in at ") then n_air = n_air + 1 end
	if l:find("out of missiles") then n_out = n_out + 1 end
	if l:find("error") or l:find("could not") then errs = errs + 1 end
end
for _ in pairs(groups) do left = left + 1 end
if mfx_range.hold then   -- held on one kind: every battery that kind
	for _, k in ipairs(KINDS or {}) do if k ~= mfx_range.hold then bad = bad + 1 end end
elseif KINDS and #KINDS >= 2 and KINDS[1] == KINDS[2] then bad = bad + 1 end   -- the next battery is another kind
if mfx_range.msl_m and math.abs(N_LO - (mfx_range.low_share or 0) * (N_HI + N_LO)) > 1 then bad = bad + 1 end   -- low_share of them low, exactly
print("RANGE kinds " .. table.concat(KINDS or {}, " "))
print(string.format("RANGE sams %d aircraft %d emptied %d errors %d bad %d left %d", n_sam, n_air, n_out, errs, bad, left))
-- the reload: asked once, after the fifth launch (four batteries sharing this stub's count: T 50) and its 25 s to play out
print(string.format("RELOAD at %s", tostring(RELOAD_AT)))
