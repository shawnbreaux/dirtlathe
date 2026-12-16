--[[
Runs dirtlathe/kill_watchdog.lua against stand-ins for the ArduPilot bindings it uses (millis, gcs, param,
relay) and checks what it does. Usage: lua5.4 kill_watchdog_harness.lua PATH/TO/kill_watchdog.lua
Prints "all ok" and exits 0, or stops at the first failed assert. Driven by tests/test_safety.py.
]]

local script = assert(arg[1], "give the script's path")

-- uint32_t_ud: an unsigned 32-bit number whose subtraction wraps, as ArduPilot's does.
local U = {}
U.__index = U
local function u32(v) return setmetatable({ v = v % 4294967296 }, U) end
U.__sub = function(a, b)
  return u32((type(a) == "table" and a.v or a) - (type(b) == "table" and b.v or b))
end
function U:toint() return self.v end

-- The world the script sees: the clock, when the bridge was last heard, parameters, relays, and messages sent.
local now, seen = 0, 0
local params, relays, texts = {}, {}, {}
local broken = false             -- relay:get raises, as a binding error would

function millis() return u32(now) end
gcs = {}
function gcs:last_seen() return u32(seen) end
function gcs:send_text(severity, text) texts[#texts + 1] = { severity, text } end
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
function relay:off(i) relays[i] = 0 end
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
  relays, texts, broken = { [0] = 1, [1] = 0 }, {}, false
end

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

-- A relay that is not set up on the autopilot: one warning, however often it looks.
reset(3)
params.DLK_RELAY = 1
relays[1] = nil
step(60000, 0)
step(60100, 0)
assert(#texts == 1 and texts[1][1] == 4 and texts[1][2]:find("relay 1 is not set up"), "warned once")

-- An error inside a look: the relay goes off, it is said, and it looks again a second later.
reset(3)
broken = true
assert(step(10000, 9900) == 1000, "after an error the next look is in 1 s")
assert(relays[0] == 0 and texts[1][1] == 2 and texts[1][2]:find("error, relay off"), "error: relay off")
broken = false
assert(step(11000, 10900) == 100, "back to ten times a second")

print("all ok")
