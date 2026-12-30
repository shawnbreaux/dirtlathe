--[[
dirtlathe drive controls, for ArduPilot Rover 4.7 or later: works the controls of machines that ArduPilot cannot
drive by itself. Which kind of machine it is, it sees from the outputs that are set up (SERVOn_FUNCTION), and those come
from one of the kit's files. With none of the three kinds set up it does nothing, so it may be on every SD card.

1. ONE CONTROL (controls_one.param). A machine on tracks or skid-steer wheels with one lever or joystick: pushed or
   pulled it drives, turned or moved aside it turns the machine, on the spot too. ArduPilot steers such a machine by its
   two sides (73 "throttle left", 74 "throttle right"). This reads the two and works the control's two actuators:
       94 (Scripting1)  forward and back = (left + right) / 2
       95 (Scripting2)  turn             = (left - right) / 2, positive to the right
   Why not ArduPilot's own throttle (70) and steering (26): backwards it turns the steering round, as a car needs and
   this control does not, and a machine that turns on the spot measures a hair forwards or backwards.

2. PEDAL, SELECTOR AND BRAKE (controls_pedals.param). A machine with a steering wheel, a pedal for speed, a selector for
   forward, neutral and reverse, and a brake. ArduPilot steers (26). This reads its throttle (70) and works:
       96 (Scripting3)  pedal     SERVOn_TRIM released, SERVOn_MAX pressed
       97 (Scripting4)  selector  SERVOn_MIN reverse, SERVOn_TRIM neutral, SERVOn_MAX forward
       98 (Scripting5)  brake     SERVOn_TRIM APPLIED, SERVOn_MAX released
   A released pedal does not stop such a machine, so the brake is part of the drive. It is on, with the pedal
   released and the selector in neutral, whenever the machine is not to drive: not armed, in HOLD, with ArduPilot's
   emergency stop on, or its speed not known. In MANUAL it is also on when the stick is let go of or moved the other way, and
   in any mode once the machine stands, until it is asked to drive. In AUTO, ArduPilot asks
   for less than no throttle when the machine is too fast, downhill too, and that is how hard it brakes; harder if it is
   faster than WP_SPEED, the most it may do. The selector goes to neutral at once with the rest, moving or not; into
   forward or reverse it goes only with the brake on and the machine standing.

3. A DOZER'S CONTROLS (controls_dozer.param). The same pedal, selector and brake on tracks: the selector is the joystick
   pushed and pulled, and 95 (Scripting2) moves it aside to turn. The pedal is a dozer's decelerator, so its SERVOn_TRIM is
   PRESSED (slow) and its SERVOn_MAX released (fast). ArduPilot drives it by its two sides (73 and 74), as in 1. To turn on
   the spot the selector stays in neutral, the brake is let go and the joystick is moved aside: only by a machine that
   stands, and the brake comes on again if it rolls meanwhile.

Outputs 73 and 74, and 70, are only read here: NOTHING may be wired to them.

WHAT FAILS SAFE. A position is given for HOLD_MS only. If this script stops, for whatever reason, ArduPilot itself puts
its outputs back to their SERVOn_TRIM: neutral, pedal released, brake applied. It knows nothing of the engine:
kill_watchdog.lua and the kill's wiring stop that, and they are what is left when the autopilot itself is dead.

Install: copy this file to APM/scripts/ on the autopilot's SD card, beside kill_watchdog.lua, load the machine's
controls_*.param after the board's file, and restart. `dirtlathe preflight` says what it finds.

Parameter it adds: DLC_VERSION, this copy's version, for `dirtlathe preflight` to read. Do not set it.
]]

local VERSION = 4               -- the same number as CONTROLS_VERSION in runtime/preflight.py: raise both with every change
local PARAM_KEY = 75            -- this script's parameter table (kill_watchdog.lua has 74)
local PERIOD_MS = 20            -- 50 times a second, as often as Rover works its outputs
local HOLD_MS = 200             -- how long a position stands without a new one: ten periods, so a hiccup is no jerk
local LEFT, RIGHT, THROTTLE = 73, 74, 70              -- SERVOn_FUNCTION of the outputs that are read
local DRIVE, TURN = 94, 95                            -- and of those worked for one control
local PEDAL, SELECTOR, BRAKE = 96, 97, 98             -- and for a pedal, a selector and a brake
local FULL_SIDE, FULL_THROTTLE = 1000, 100            -- the size ArduPilot gives a full "throttle left", and "throttle"
local MODE_MANUAL, MODE_HOLD = 0, 4                   -- Rover's numbers for its modes
local STANDING_M_S = 0.15       -- slower than this it stands
local SETTLE_MS = 500           -- it must stand this long before the selector moves, and the selector has this long to move
local IDLE = 0.02               -- a throttle nearer to zero than this asks for nothing
local SPIN = 0.05               -- a turn smaller than this, with no throttle, is not worth letting the brake go for
-- Turning on the spot the brake is off. A machine that goes faster than this meanwhile is rolling away. Not less: its
-- speed is measured where the autopilot sits, and half a metre off the middle, at 60 degrees a second, that is 0.5 m/s.
local SPIN_M_S = 0.8
-- Faster than WP_SPEED (the program's max_speed, which the bridge sets) by OVER_M_S, the brake comes on whatever ArduPilot
-- asks, and fully at OVER_FULL_M_S more. ArduPilot's own speed loop needs some 10 s to find out how hard a slope pulls:
-- down 12 % the simulated machine reached 2.15 m/s for the 1.34 it was allowed, and then took over 2 s to stop.
local OVER_M_S, OVER_FULL_M_S = 0.05, 0.5
local CRITICAL, INFO = 2, 6     -- MAV_SEVERITY
local SAY_EVERY = 250           -- a fault is told of once in 5 s while it lasts

assert(param:add_table(PARAM_KEY, "DLC_", 1), "dirtlathe controls: could not add the DLC_ parameter")
assert(param:add_param(PARAM_KEY, 1, "VERSION", VERSION), "dirtlathe controls: could not add DLC_VERSION")
-- A number stored on the autopilot by an older copy would stay: this copy's own is written over it.
assert(param:set_and_save("DLC_VERSION", VERSION), "dirtlathe controls: could not set DLC_VERSION")

-- Give the output that has `func` the position `part` (-1 to 1; 0 is its trim) for HOLD_MS. Its settings are read each
-- time, so that a changed one counts at once. Raises an error if there is no such output, or it cannot go that way.
local function put(func, part)
  assert(part == part, "a position is not a number")
  local chan = assert(SRV_Channels:find_channel(func), "no output with SERVOn_FUNCTION " .. func)
  local name = "SERVO" .. (chan + 1) .. "_"
  local low, mid, high = param:get(name .. "MIN"), param:get(name .. "TRIM"), param:get(name .. "MAX")
  assert(low and mid and high and low <= mid and mid <= high, name .. "MIN, TRIM and MAX are not in order")
  if param:get(name .. "REVERSED") == 1 then
    part = -part
  end
  part = math.max(-1, math.min(1, part))
  local pwm = part >= 0 and mid + part * (high - mid) or mid + part * (mid - low)
  -- What the output falls back to when the time is up: its own value of 0, which is its trim. NOT SUPERFLUOUS: until a
  -- value has once been set, ArduPilot leaves an output at its last pulse for good, and a script that died in mid-drive
  -- left the machine driving (seen in the simulator, tests/test_sitl_controls.py).
  SRV_Channels:set_output_scaled(func, 0)
  SRV_Channels:set_output_pwm_chan_timeout(chan, math.floor(pwm + 0.5), HOLD_MS)
end

-- May the machine drive at all? After a disarm ArduPilot's outputs keep the last numbers they had: hence this question,
-- and not those numbers alone.
local function may_drive()
  return arming:is_armed() and not SRV_Channels:get_emergency_stop() and vehicle:get_mode() ~= MODE_HOLD
end

-- What ArduPilot asks of a machine it drives by its two sides: forward (-1 to 1), and to the right (-1 to 1).
local function sides()
  local left, right = SRV_Channels:get_output_scaled(LEFT), SRV_Channels:get_output_scaled(RIGHT)
  return (left + right) / (2 * FULL_SIDE), (left - right) / (2 * FULL_SIDE)
end

-- One step for one control: the two sides into it.
local function one_control()
  local drive, turn = 0, 0
  if may_drive() then
    drive, turn = sides()
  end
  put(DRIVE, drive)
  put(TURN, turn)
end

local gear = 0                  -- where the selector is: 1 forward, -1 reverse, 0 neutral
local geared_at = nil           -- when it was last moved out of neutral
local still_since = nil         -- since when the machine stands; nil while it moves
local parked = false            -- it stood in gear, and has not been asked to drive on since
local spinning = false          -- it is turning on the spot, with the brake off

-- One step for a pedal, a selector and a brake. `tracks`: a dozer, which turns by its joystick and not by wheels.
local function pedals(tracks)
  local now, v = millis(), ahrs:get_velocity_NED()
  local turn, pedal, released = 0, 0, 0                        -- the brake is on unless something below lets it go
  local speed2 = v and v:x() * v:x() + v:y() * v:y()
  local spun = spinning
  spinning = false                                    -- unless it still does, below
  if v == nil or speed2 >= STANDING_M_S * STANDING_M_S then
    still_since = nil                                 -- moving, or nobody knows
  elseif still_since == nil then
    still_since = now
  end
  local stands = still_since ~= nil and now - still_since >= uint32_t(SETTLE_MS)
  if v == nil or not may_drive() then
    gear = 0
  else
    local ask
    if tracks then
      ask, turn = sides()
    else
      ask = SRV_Channels:get_output_scaled(THROTTLE) / FULL_THROTTLE
    end
    local way = ask > IDLE and 1 or ask < -IDLE and -1 or 0
    if gear == 0 then
      if way ~= 0 then
        if stands then
          gear, geared_at, parked = way, now, true
        end
      elseif math.abs(turn) > SPIN and (stands or spun and speed2 < SPIN_M_S * SPIN_M_S) then
        -- On the spot (never without tracks: `turn` is 0 then). Begun only by a machine that stands: one that rolled,
        -- on a slope say, was let go by a touch of the control.
        spinning = true
        pedal, released = math.abs(turn), 1
      end
    elseif now - geared_at < uint32_t(SETTLE_MS) then
      still_since = nil                               -- the selector is on its way: brake on, and count afresh after
    elseif way == gear then
      pedal, released, parked = math.abs(ask), 1, false
    elseif stands then
      parked = true
      if way ~= 0 or math.abs(turn) > SPIN then gear = 0 end    -- the other way, or a turn on the spot
    elseif parked or speed2 < STANDING_M_S * STANDING_M_S then
      released = 0                                    -- it stood, and nobody asked it to go on: one speed that is a hair
                                                      -- too high let the brake go for half a second
    elseif vehicle:get_mode() == MODE_MANUAL then
      released = 0                                    -- the stick let go of, or moved the other way: no speed loop is
                                                      -- there to brake, and on a slope it would roll on
    else
      released = 1 - math.min(1, math.abs(ask))       -- too fast: brake as hard as ArduPilot asks
    end
    local most = param:get("WP_SPEED")
    if gear ~= 0 and released > 0 and most and most > 0 and vehicle:get_mode() ~= MODE_MANUAL then
      local over = math.sqrt(speed2) - most - OVER_M_S
      if over > 0 then
        pedal, released = 0, math.min(released, math.max(0, 1 - over / OVER_FULL_M_S))
      end
    end
  end
  put(BRAKE, released)                                -- first: if one of the others fails, this has been done
  put(PEDAL, pedal)
  put(SELECTOR, gear)
  if tracks then
    put(TURN, released > 0 and turn or 0)
  end
end

-- One step, for the kind of machine that is set up.
local function step()
  local one, turn = SRV_Channels:find_channel(DRIVE), SRV_Channels:find_channel(TURN)
  local three = SRV_Channels:find_channel(PEDAL) or SRV_Channels:find_channel(SELECTOR) or
    SRV_Channels:find_channel(BRAKE)
  assert(not (one and three), "outputs for two kinds of control are set up")
  if three then
    pedals(turn ~= nil)
  elseif one or turn then
    one_control()
  end
end

-- Say what went wrong.
local function complain(err)
  gcs:send_text(CRITICAL, "dirtlathe controls: " .. tostring(err))
end

local failures = 0              -- steps that have failed in a row

-- The loop ArduPilot calls. A step that fails gives no new position: the outputs go to their trim by themselves within
-- HOLD_MS, unless a later step succeeds. Nothing may raise an error here, or ArduPilot would end the script for good.
local function loop()
  local ok, err = pcall(step)
  if ok then
    failures = 0
  else
    gear, spinning = 0, false   -- the selector goes to neutral with the rest: start again from there
    pcall(put, DRIVE, 0)        -- one control: neutral at once. With only the turn's output broken it drove on, unsteered
    pcall(put, BRAKE, 0)        -- a step that let the brake go before it failed had it let go for as long as it failed
    if failures % SAY_EVERY == 0 then
      pcall(complain, err)
    end
    failures = failures + 1
  end
  return loop, PERIOD_MS
end

gcs:send_text(INFO, "dirtlathe drive controls running")
return loop, PERIOD_MS
