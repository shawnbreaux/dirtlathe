--[[
Runs dirtlathe/drive_controls.lua against stand-ins for the ArduPilot bindings it uses and checks what it does.
Usage: lua5.4 drive_controls_harness.lua PATH/TO/drive_controls.lua VERSION
Prints "all ok" and exits 0, or stops at the first failed assert. Driven by tests/test_controls.py.
]]

local script, version = assert(arg[1], "give the script's path"), tonumber(arg[2])

-- An unsigned 32-bit number, as far as the script uses it: its difference wraps, and only two of them compare.
local U = {}
U.__index = U
local function u32(v) return setmetatable({ v = v % 4294967296 }, U) end
U.__sub = function(a, b) return u32(a.v - b.v) end
U.__lt = function(a, b) return a.v < b.v end
U.__le = function(a, b) return a.v <= b.v end
function uint32_t(v) return u32(v) end

-- The world the script sees. `func`: SERVOn_FUNCTION by output. `scaled`: ArduPilot's value for each function.
local now, armed, estop, mode, speed = 0, true, false, 10, 0
local func, scaled, params, texts, broken = {}, {}, {}, {}, false
local pulse, untold = {}, {}          -- pulse and time limit by output; whether a fall-back value was never set
function millis() return u32(now) end
arming = {}
function arming:is_armed() return armed end
vehicle = {}
function vehicle:get_mode() return mode end
ahrs = {}
function ahrs:get_velocity_NED()
  if speed == nil then return nil end
  return { x = function() return speed end, y = function() return 0 end }
end
gcs = {}
function gcs:send_text(severity, text) texts[#texts + 1] = { severity, text } end
param = {}
function param:add_table(key, prefix, n) return key ~= 74 and prefix == "DLC_" and n == 1 end
function param:add_param(key, i, name, default) params["DLC_" .. name] = 0 return true end   -- an old copy's, stored
function param:set_and_save(name, v) params[name] = v return true end
function param:get(name) return params[name] end
SRV_Channels = {}
function SRV_Channels:get_emergency_stop() return estop end
function SRV_Channels:find_channel(f)
  for n, g in pairs(func) do if g == f then return n - 1 end end
  return nil
end
function SRV_Channels:get_output_scaled(f)
  if broken then error("binding failed") end
  return scaled[f] or 0
end
function SRV_Channels:set_output_scaled(f, v) assert(v == 0, "it falls back to trim") untold[f] = false end
function SRV_Channels:set_output_pwm_chan_timeout(chan, pwm, ms)
  assert(math.type(pwm) == "integer" and ms == 200, "a whole pulse, for 0.2 s")
  assert(untold[func[chan + 1]] == false, "ArduPilot has been told what to fall back to")
  pulse[chan + 1] = pwm
end

local loop, delay = dofile(script)
assert(type(loop) == "function" and delay == 20 and params.DLC_VERSION == version, "its version, over an old copy's")

local function setup(functions, one_ended)
  func, scaled, pulse, texts, broken, speed = functions, {}, {}, {}, false, 0
  armed, estop, mode = true, false, 10
  for n in pairs(func) do
    local s = "SERVO" .. n .. "_"
    params[s .. "MIN"], params[s .. "TRIM"], params[s .. "MAX"] = 1100, one_ended[n] and 1100 or 1500, 1900
    params[s .. "REVERSED"] = 0
  end
  loop()                                                      -- armed and standing, asked for nothing
end
-- Run for `ms` with the machine at `v` m/s (nil: its speed is not known).
local function run(ms, v)
  speed = v
  for _ = 1, ms / 20 do
    now = now + 20
    pulse = {}
    local f, d = loop()
    assert(f == loop and d == 20, "it always goes on")
  end
end
local function is(text, a, b, c, d)
  local got = { pulse[1], pulse[3], pulse[4], pulse[5] }
  for i, want in ipairs({ a, b, c, d }) do
    assert(got[i] == want, text .. ": output " .. i .. " is " .. tostring(got[i]) .. ", not " .. want)
  end
end

-- Two levers, or a steering wheel and a travel lever: not its business.
setup({ [1] = 73, [3] = 74 }, {})
run(100, 0)
assert(next(pulse) == nil and #texts == 0, "it leaves other machines alone")

-- One control.
setup({ [1] = 94, [3] = 95, [7] = 73, [8] = 74 }, {})
local function asks(left, right) scaled[73], scaled[74] = left, right end
asks(1000, 1000) run(20, 0) is("full forward", 1900, 1500)
asks(-500, -500) run(20, 0) is("half back", 1300, 1500)
asks(500, -500) run(20, 0) is("to the right on the spot", 1500, 1700)
asks(-250, 250) run(20, 0) is("to the left", 1500, 1400)
asks(750, 250) run(20, 0) is("forward and to the right", 1700, 1600)
params.SERVO3_REVERSED = 1
run(20, 0) is("an actuator the other way round", 1700, 1400)
for _, stop in ipairs({ function() armed = false end, function() estop = true end, function() mode = 4 end }) do
  armed, estop, mode = true, false, 10
  stop()
  run(20, 1) is("not to drive: neutral, whatever is asked", 1500, 1500)
end
armed, estop, mode = true, false, 10
broken = true
run(1000, 0)
assert(pulse[1] == 1500 and pulse[3] == nil, "an error: neutral, and no pulse for the turn, so trim")
assert(#texts == 1 and texts[1][1] == 2, "said once")
broken = false
run(20, 0) is("and it goes on", 1700, 1400)
asks(0 / 0, 0) run(20, 0)
assert(pulse[1] == 1500 and pulse[3] == nil, "not a number: neutral")
asks(750, 250) params.SERVO3_MAX = nil run(20, 1)
assert(pulse[1] == 1500, "the turn cannot be worked: it does not drive on without")
params.SERVO3_MAX = 1900
func[8] = 96 run(20, 0)
assert(pulse[1] == 1500 and pulse[3] == nil and pulse[8] == nil, "two kinds at once: neither, and neutral")

-- A pedal, a selector and a brake. is(): steering (ArduPilot's own: nil), pedal, selector, brake.
local function box(functions) setup(functions, { [3] = true, [5] = true }) end
local function sees(text, pedal, selector, brake) is(text, pulse[1], pedal, selector, brake) end
box({ [1] = 26, [3] = 96, [4] = 97, [5] = 98, [7] = 70 })
run(1000, 0) sees("standing: brake on", 1100, 1500, 1100)
scaled[70] = 50
run(20, 0) sees("into forward, brake still on", 1100, 1900, 1100)
run(480, 0) sees("while the selector moves", 1100, 1900, 1100)
run(20, 0) sees("and off", 1500, 1900, 1900)
scaled[70] = 1
run(1000, 1) sees("nothing asked: it rolls", 1100, 1900, 1900)
scaled[70] = -25
run(1000, 1) sees("too fast: it brakes, and does not shift", 1100, 1900, 1700)
run(600, 0)
run(20, 0) sees("standing: the other way, by neutral", 1100, 1100, 1100)
run(600, 0) sees("backwards", 1300, 1100, 1900)
mode = 4
run(20, -1) sees("a hold: all of it at once", 1100, 1500, 1100)
mode = 10
run(2000, -1) sees("asked to drive while it still rolls: it waits", 1100, 1500, 1100)
run(1200, 0) sees("and goes once it stands", 1300, 1100, 1900)
run(20, nil) sees("its speed not known", 1100, 1500, 1100)
run(1200, 0)
scaled[70] = 0
run(1200, 0) sees("stands with nothing asked: the brake is on", 1100, 1100, 1100)
scaled[70] = 50
run(600, 0) run(600, 0) sees("forward again", 1500, 1900, 1900)
scaled[70] = 0
run(20, 1) sees("nothing asked in AUTO: its speed is ArduPilot's to hold", 1100, 1900, 1900)
params.WP_SPEED = 1.0
run(20, 1.04) sees("as fast as it may", 1100, 1900, 1900)
scaled[70] = 50
run(20, 1.3) sees("faster than it may: brake, whatever is asked", 1100, 1900, 1500)
run(20, -3) sees("much faster, and backwards", 1100, 1900, 1100)
run(20, 0.9) sees("and off again", 1500, 1900, 1900)
scaled[70] = 0
mode = 0
run(20, 1) sees("the stick let go of in MANUAL: brake fully on", 1100, 1900, 1100)
run(1200, 0) sees("and it stays on", 1100, 1900, 1100)
scaled[70] = -3
run(20, 1) sees("the stick a hair the other way in MANUAL: brake fully on too", 1100, 1900, 1100)
mode, scaled[70] = 10, 0
run(1200, 0)
run(20, 0.16) sees("stands, and one speed is a hair too high: the brake stays on", 1100, 1900, 1100)
run(600, 0.16) sees("nor does it let go later", 1100, 1900, 1100)
scaled[70] = 50 run(20, 0) scaled[70] = 0
run(20, 0.1) sees("a touch of throttle, and it stands: brake on", 1100, 1900, 1100)
mode = 0
scaled[70] = 50
run(20, 3) sees("a person may drive faster", 1500, 1900, 1900)
run(20, 0) sees("the stick pushed again", 1500, 1900, 1900)
mode, params.WP_SPEED = 10, nil
now = 4294967296 - 100                                       -- the clock wraps in the middle of a shift
mode = 4 run(20, 0) mode = 10
scaled[70] = 50
run(1200, 0) sees("across the clock's wrap", 1500, 1900, 1900)
broken = true run(20, 1) broken = false
run(20, 1) sees("after an error it starts from neutral", 1100, 1500, 1100)
params.SERVO5_MAX = nil
run(20, 1)
assert(next(pulse) == nil, "the brake cannot be worked: nothing else is")

-- A dozer.
box({ [1] = 95, [3] = 96, [4] = 97, [5] = 98, [7] = 73, [8] = 74 })
asks(600, 200)
run(1200, 0) is("forward and to the right", 1580, 1420, 1900, 1900)
asks(500, -500)
run(20, 1) is("a turn on the spot asked for as it rolls: it slows first", 1700, 1100, 1900, 1900)
run(1200, 0) is("then on the spot, in neutral", 1700, 1500, 1500, 1900)
asks(500, 500)
run(20, 0) is("and forward again: a gear, brake on", 1500, 1100, 1900, 1100)
mode = 4
run(20, 1) is("a hold", 1500, 1100, 1500, 1100)
mode = 0
asks(100, -100)
run(2000, 0.5) is("a turn touched as it rolls in neutral: the brake stays on", 1500, 1100, 1500, 1100)
run(480, 0) is("not before it has stood still for a moment", 1500, 1100, 1500, 1100)
run(100, 0) is("now it turns", 1540, 1180, 1500, 1900)
run(100, 0.6) is("its middle moves a little as it does", 1540, 1180, 1500, 1900)
params.SERVO4_MAX = nil
run(20, 0) assert(pulse[5] == 1100, "an output fails as it turns on the spot: brake on")
params.SERVO4_MAX = 1900
run(20, 0.5) is("and after it, not before it stands", 1500, 1100, 1500, 1100)
run(600, 0) is("then it turns again", 1540, 1180, 1500, 1900)
run(20, 0.9) is("rolling away: brake on", 1500, 1100, 1500, 1100)
run(400, 0.5) is("and on until it stands", 1500, 1100, 1500, 1100)

print("all ok")
