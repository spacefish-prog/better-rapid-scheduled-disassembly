-- Runs the hook's REAL mission-side chunks (DMG_RECORDER, DMG_POLL, pulled out of mfx_logic.lua) against stub DCS
-- objects: a hit records the aircraft's fuel at once, so a one-hit kill gone before the next poll still says what it
-- had; a live poll updates it; a destroyed airframe still listed does not overwrite it. Prints one result line.
local src = io.open(arg[1]):read("*a")
local function chunk(name) return assert(src:match("local " .. name .. " = %[==%[\n(.-)%]==%]"), name) end
local fuel, exists = 0.5, true
local desc = {category = 0, fuelMassMax = 4000}
local u = {id_ = 7}
function u:getDesc() return desc end
function u:getName() return "Red-1" end
function u:getFuel() return fuel end
function u:getLife() return 20 end
function u:getLife0() return 40 end
function u:isExist() return exists end
function u:getPoint() return {x = 0, y = 1000, z = 0} end
function u:getVelocity() return {x = 100, y = 0, z = 0} end
function u:inAir() return true end
function u:getPosition() return {x = {x = 1, y = 0, z = 0}, y = {x = 0, y = 1, z = 0}} end
local handler
Object = {Category = {UNIT = 1}, getCategory = function() return 1 end}
world = {event = {S_EVENT_HIT = 2, S_EVENT_KILL = 28, S_EVENT_DEAD = 8, S_EVENT_CRASH = 5, S_EVENT_BIRTH = 15, S_EVENT_EJECTION = 6, S_EVENT_PILOT_DEAD = 9, S_EVENT_UNIT_LOST = 30},
	addEventHandler = function(h) handler = h end, removeEventHandler = function() end}
timer = {getTime = function() return 10 end}
Unit = {getByName = function() return exists and u or nil end}
assert(loadstring(chunk("DMG_RECORDER")))()
handler:onEvent({id = 2, target = u})        -- hit: fuel 0.5 of 4000 kg
fuel = 0.3
exists = false
handler:onEvent({id = 28, target = u})       -- killed, gone before any poll
local poll = assert(loadstring(chunk("DMG_POLL")))
local p1 = poll():match("\t([%d,%-]+)$")
-- a second aircraft: polled alive (fuel 0.25), then dead but still listed with drained tanks
exists, fuel = true, 0.25
mfx_hit = {}
handler:onEvent({id = 2, target = u})
fuel = 0.2
local p2 = poll():match("\t([%d,%-]+)$")
mfx_hit["Red-1"].dead = 28
fuel = 0
local p3 = poll():match("\t([%d,%-]+)$")
print(string.format("RECORDER hit-kill %s live %s dead-listed %s", tostring(p1), tostring(p2), tostring(p3)))
