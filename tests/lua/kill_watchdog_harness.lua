--[[
Runs dirtlathe/kill_watchdog.lua against stand-ins for the ArduPilot bindings it uses (millis, gcs, param,
relay) and checks what it does. Usage: lua5.4 kill_watchdog_harness.lua PATH/TO/kill_watchdog.lua VERSION
Prints "all ok" and exits 0, or stops at the first failed assert. Driven by tests/test_safety.py.
]]

local script = assert(arg[1], "give the script's path")

-- uint32_t_ud: an unsigned 32-bit number, as ArduPilot's (libraries/AP_Scripting/lua_boxed_numerics.cpp). Its
-- subtraction wraps; it compares with another one, or with a plain number that is not negative, as unsigned;
-- :tofloat() gives its size; and :toint() gives what ArduPilot's Lua, whose integers are 32-bit and signed, makes of
-- it: from 2^31 up, a negative number. (Desktop Lua has 64-bit integers, so that has to be acted out here. Without
-- it this harness could not see a script go wrong on a silence of more than 24.9 days.)
local U = {}
U.__index = U
local function u32(v) return setmetatable({ v = math.floor(v) % 4294967296 }, U) end
-- The value of either kind of operand, refusing what ArduPilot's coercion refuses.
local function val(a)
  if type(a) == "table" then return a.v end
  assert(type(a) == "number" and a >= 0 and a <= 4294967295, "Unable to coerce to uint32_t")
  return math.floor(a)
end
U.__sub = function(a, b) return u32(val(a) - val(b)) end
U.__lt = function(a, b) return val(a) < val(b) end
U.__le = function(a, b) return val(a) <= val(b) end
U.__eq = function(a, b) return val(a) == val(b) end
function U:toint() return self.v >= 2147483648 and self.v - 4294967296 or self.v end
function U:tofloat() return self.v + 0.0 end
function uint32_t(v) return u32(val(v or 0)) end   -- the constructor ArduPilot gives scripts

-- The world the script sees: the clock, when the bridge was last heard, parameters, relays, and messages sent.
local now, seen = 0, 0
local params, relays, texts = {}, {}, {}
local broken = false             -- relay:get raises, as a binding error would
local mute, stuck = false, false -- sending anything raises (out of memory); so does relay:off
local between = nil              -- what the autopilot does right after the script's next look at a clock, once

-- The autopilot's other threads run between any two calls a script makes. So whichever clock the script reads first,
-- what happens in `between` happens after that reading and before the next one.
local function after(reading)
  local f = between
  between = nil
  if f then f() end
  return reading
end

function millis() return after(u32(now)) end
gcs = {}
function gcs:last_seen() return after(u32(seen)) end
function gcs:send_text(severity, text)
  if mute then error("not enough memory") end
  texts[#texts + 1] = { severity, text }
end
local alive = {}                 -- the values it sent as DLK_WDOG
function gcs:send_named_float(name, value)
  if mute then error("not enough memory") end
  assert(name == "DLK_WDOG", "the name the bridge listens for")
  alive[#alive + 1] = value
end
param = {}
function param:add_table(key, prefix, n) return key >= 0 and key <= 200 and prefix == "DLK_" and n == 1 end
function param:add_param(key, i, name, default)
  if params["DLK_" .. name] == nil then params["DLK_" .. name] = default end
  return true
end
function param:get(name) return params[name] end
relay = {}
function relay:enabled(i) return relays[i] ~= nil end
function relay:get(i)
  if broken then error("binding failed") end
  return relays[i]
end
function relay:off(i)
  if stuck then error("binding failed") end
  relays[i] = 0
end
function relay:on(i) relays[i] = 1 end

local loop, delay = dofile(script)
assert(type(loop) == "function" and delay == 100, "the script returns its loop and a 100 ms period")
assert(params.DLK_RELAY == -1, "DLK_RELAY is added, watching nothing")
assert(texts[1] and texts[1][2]:find("running"), "it says it is running")

-- One call of the loop at time t (ms) with the bridge last heard at s; returns the next delay.
local function step(t, s)
  now, seen = t, s
  local f, d = loop()
  loop = f
  return d
end

local function reset(timeout)
  params = { DLK_RELAY = 0, FS_GCS_TIMEOUT = timeout }
  relays, texts, broken, between = { [0] = 1, [1] = 0 }, {}, false, nil
  mute, stuck = false, false
end

-- It says that it is alive, twice a second and no more, with its version and its relay, and with 0
-- while it watches none or one that is not set up. A binding that fails silences it.
local version = tonumber(arg[2]) * 100   -- plus the relay it watches, which is 0
reset(0.5)
params.FS_TIMEOUT = 0.3
alive = {}
for t = 0, 1900, 100 do step(200000 + t, 200000 + t) end
assert(#alive == 4 and alive[1] == version and alive[4] == version, "alive twice a second, with its version")
params.DLK_RELAY = -1
step(202500, 202500)
assert(alive[#alive] == 0, "watching none: 0")
params.DLK_RELAY = 5
step(203100, 203100)
assert(alive[#alive] == 0, "watching a relay that is not set up: 0")
params.DLK_RELAY = 1
step(203700, 203700)
assert(alive[#alive] == version + 1, "it says which relay it watches")
reset(0.5)
broken = true
local before = #alive
step(204400, 204400)
assert(#alive == before and relays[0] == 0, "an error: the relay is off and it says nothing")

-- Watching nothing: a silent bridge changes nothing.
reset(3)
params.DLK_RELAY = -1
step(60000, 0)
assert(relays[0] == 1 and #texts == 0, "DLK_RELAY -1 watches nothing")

-- Heard within the timeout: the relay stays on. Silent for longer: off, said once. The times are whole milliseconds,
-- and the two parameters need not add up exactly.
reset(0.5)
params.FS_TIMEOUT = 0.3
assert(step(10000, 9400) == 100 and relays[0] == 1, "heard 0.6 s ago: still on")
step(10190, 9400)
assert(relays[0] == 1, "silent just under 0.8 s: still on")
step(10201, 9400)
assert(relays[0] == 0, "silent over 0.8 s: off")
assert(#texts == 1 and texts[1][1] == 2 and texts[1][2]:find("relay 0 off"), "one critical message")
step(10600, 10590)
assert(relays[0] == 0 and #texts == 1, "never switched back on; nothing more said")

-- Never heard at all (last_seen 0): the silence is the uptime.
reset(0.5)
params.FS_TIMEOUT = 0.3
step(700, 0)
assert(relays[0] == 1, "0.7 s after boot: not yet")
step(3500, 0)
assert(relays[0] == 0, "never heard, 3.5 s after boot: off")

-- A relay already off is left alone and nothing is said.
reset(0.5)
relays[0] = 0
step(60000, 0)
assert(relays[0] == 0 and #texts == 0, "already off: nothing said")

-- The timeout is the two failsafe parameters added up, but never over 0.8 s (a vehicle that was not set up, or whose
-- parameters were changed, must not let the engine run on) and never under half a second.
reset(5)
params.FS_TIMEOUT = 1.5
step(10800, 10000)
assert(relays[0] == 1, "at most 0.8 s: not yet")
step(10801, 10000)
assert(relays[0] == 0, "FS_GCS_TIMEOUT 5 and FS_TIMEOUT 1.5 still count as 0.8 s")
reset(0.5)
params.FS_TIMEOUT = 0.125
step(10626, 10000)
assert(relays[0] == 0, "0.5 s and 0.125 s: off after 0.625 s")
reset(nil)
step(10800, 10000)
assert(relays[0] == 1, "no timeout parameter at all: 0.8 s")
step(10801, 10000)
assert(relays[0] == 0, "no timeout parameter at all: off after 0.8 s")
reset(0)
step(10450, 10000)
assert(relays[0] == 1, "FS_GCS_TIMEOUT 0 counts as half a second")

-- The clock wraps after 49 days: heard just before, looked at just after, 1 s apart.
reset(3)
step(300, 4294967296 - 300)
assert(relays[0] == 1, "across the wrap: 0.6 s silent, still on")

-- A heartbeat that lands while the script is looking, between its two readings of the clocks: the bridge is alive and
-- the relay stays on. With the time read first, the bridge was last heard "after now", and the silence came out as
-- 49.7 days. The same as the clock wraps, and with the script held up for a while between the two readings.
local function beat_at(t)
  return function() now, seen = t, t end
end
for _, at in ipairs({ 10000, 3000000000, 4294967295 }) do
  reset(0.5)
  params.FS_TIMEOUT = 0.3
  between = beat_at(at + 1)                          -- past 2^32 - 1 the stand-in's clock wraps, as the real one
  step(at, at - 200)
  assert(relays[0] == 1 and #texts == 0, "a heartbeat between the two readings: still on, at " .. at)
end

-- Never heard, as the clock wraps to 0: last_seen 0 reads as "just now" for a moment, so a relay switched on in that
-- moment is dropped as after a start: once 0.8 s have passed, and not 49.7 days later.
reset(0.5)
params.FS_TIMEOUT = 0.3
step(4294967296 + 700, 0)
assert(relays[0] == 1, "never heard, 0.7 s after the wrap: not yet")
step(4294967296 + 801, 0)
assert(relays[0] == 0, "never heard, 0.8 s after the wrap: off")

-- Heard last just before the wrap, and never again: off 0.8 s later, not kept on because "now" is the smaller number.
reset(0.5)
params.FS_TIMEOUT = 0.3
step(4294967296 + 600, 4294967296 - 300)
assert(relays[0] == 0, "silent 0.9 s across the wrap: off")

-- Silent for more than 2^31 ms (24.9 days), where a signed 32-bit integer goes negative. An autopilot left switched
-- on that has never heard the bridge (last_seen 0), and a relay that someone switches on then: off at the next look,
-- and the message gives the silence as it is, not as a negative number. The same just under the wrap at 2^32 ms.
reset(0.5)
params.FS_TIMEOUT = 0.3
assert((u32(2147483648 + 5000) - u32(0)):toint() < 0, "the stand-in's :toint() goes negative as ArduPilot's does")
step(2147483648 + 5000, 0)
assert(relays[0] == 0, "never heard, 24.9 days after boot: off")
assert(#texts == 1 and texts[1][1] == 2 and texts[1][2]:find("silent 2147488.6 s, relay 0 off", 1, true),
       "the silence is said as it is: " .. tostring(texts[1] and texts[1][2]))
reset(0.5)
params.FS_TIMEOUT = 0.3
step(4294967295, 0)
assert(relays[0] == 0, "never heard, 49.7 days after boot: off")
-- Heard 3 s ago at that age: off as at any other. Heard 0.6 s ago: still on.
reset(0.5)
params.FS_TIMEOUT = 0.3
step(3000000000, 3000000000 - 3000)
assert(relays[0] == 0, "heard 3 s ago, 34.7 days after boot: off")
reset(0.5)
params.FS_TIMEOUT = 0.3
step(3000000000, 3000000000 - 600)
assert(relays[0] == 1 and #texts == 0, "heard 0.6 s ago, 34.7 days after boot: still on")

-- A relay that is not set up on the autopilot: one warning, however often it looks.
reset(3)
params.DLK_RELAY = 1
relays[1] = nil
step(60000, 0)
step(60100, 0)
assert(#texts == 1 and texts[1][1] == 4 and texts[1][2]:find("relay 1 is not set up"), "warned once")

-- An error inside a look: the relay goes off, it is said once a second and not at every look, and it looks again as soon
-- as ever. (It used to wait a second, in which a relay that could not be switched off stayed on.)
reset(3)
broken = true
for t = 10000, 10900, 100 do
  assert(step(t, t - 100) == 100, "after an error the next look is as soon as ever")
end
assert(relays[0] == 0 and texts[1][1] == 2 and texts[1][2]:find("error, relay off"), "error: relay off")
assert(#texts == 1, "said once in ten looks")
step(11000, 10900)
assert(#texts == 2, "and again after a second")
broken = false
assert(step(11100, 11000) == 100 and #texts == 2, "and it goes on")

-- Nothing can be sent any more: not that it is alive, nor that this failed. The relay goes off and the script goes on.
-- The second error used to leave the loop, and ArduPilot ends a script that lets one out.
reset(0.5)
params.FS_TIMEOUT = 0.3
mute = true
assert(step(20000, 19900) == 100 and relays[0] == 0, "nothing can be sent: relay off, and it looks again")
mute = false

-- The relay cannot be switched off at first: tried again at the next look, a tenth of a second later.
reset(0.5)
params.FS_TIMEOUT = 0.3
stuck = true
assert(step(30000, 29000) == 100 and relays[0] == 1, "it could not be switched off")
stuck = false
step(30100, 29000)
assert(relays[0] == 0, "off at the next look")

print("all ok")
