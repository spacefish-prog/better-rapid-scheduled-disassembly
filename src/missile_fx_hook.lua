-- missile_fx LOADER (Saved Games\DCS\Scripts\Hooks\missile_fx_hook.lua).
-- DCS reads Scripts\Hooks once, at startup. This loader registers the callbacks once and hands each one to the effect
-- logic in Scripts\MissileFX\mfx_logic.lua, which it (re)loads:
--   * at DCS start, * on every mission load, * whenever the file's modification time changes (checked ~1/s).
-- A logic file that fails to compile or load is refused: the last good one keeps running and the error is logged.
-- (the project lead, 2026-11-23: "is there a way to reload hooks without restarting dcs all the way from scratch?")
local LOGIC = lfs.writedir() .. "Scripts\\MissileFX\\mfx_logic.lua"
local function L(msg) pcall(function() log.write("MISSILE_FX", log.INFO, msg) end) end
-- one loader per DCS session: a second copy stays idle, so bursts are never sent twice
if __MFX_LOADER then L("missile_fx loader: another copy is already running - this one stays idle"); return end
__MFX_LOADER = true

local cur, cur_mtime = nil, nil
local function now()
	local ok, t = pcall(function() return DCS.getRealTime() end)
	return ok and t or os.clock()
end

local function load_logic(reason)
	local attr = lfs.attributes(LOGIC)
	if not attr then L("missile_fx loader: " .. LOGIC .. " not found"); return end
	cur_mtime = attr.modification	-- also on failure: don't retry a broken file every second
	local chunk, err = loadfile(LOGIC)
	if not chunk then
		L("missile_fx loader: " .. reason .. ": compile error, keeping the previous logic: " .. tostring(err)); return
	end
	local ok, res = pcall(chunk)
	if not ok or type(res) ~= "table" then
		L("missile_fx loader: " .. reason .. ": load error, keeping the previous logic: " .. tostring(res)); return
	end
	if cur then	-- hand the running state over, so weapons in flight and live fragments carry on
		for k, v in pairs(cur) do if type(v) ~= "function" and res[k] == nil then res[k] = v end end
		if cur.mfx_export and res.mfx_import then pcall(res.mfx_import, cur.mfx_export())
		elseif cur.mfx_shutdown then pcall(cur.mfx_shutdown) end
	end
	cur = res
	L("missile_fx loader: logic loaded (" .. reason .. ")")
end

load_logic("DCS start")

local last_check = 0
local proxy = {}
function proxy.onMissionLoadEnd(...)
	load_logic("mission load")
	if cur and cur.onMissionLoadEnd then return cur.onMissionLoadEnd(...) end
end
function proxy.onSimulationFrame(...)
	local t = now()
	if t - last_check >= 1.0 then
		last_check = t
		local a = lfs.attributes(LOGIC)
		if a and a.modification ~= cur_mtime then load_logic("file changed") end
	end
	if cur and cur.onSimulationFrame then return cur.onSimulationFrame(...) end
end
function proxy.onSimulationStart(...) if cur and cur.onSimulationStart then return cur.onSimulationStart(...) end end
function proxy.onSimulationStop(...) if cur and cur.onSimulationStop then return cur.onSimulationStop(...) end end

DCS.setUserCallbacks(proxy)
L("missile_fx loader active")
