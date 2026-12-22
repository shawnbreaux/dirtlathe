--[[
dirtlathe engine kill watchdog, for ArduPilot Rover 4.5 or later.

The engine runs only while the kill relay is on, and the dirtlathe bridge on the companion computer switches it
on. If the bridge then falls silent (it crashed or was killed, the companion computer lost power, its cable came
out), nothing on the companion computer is left to switch the relay off. This script runs on the autopilot itself:
when no heartbeat has come from the bridge for FS_GCS_TIMEOUT + FS_TIMEOUT seconds, and never more than 0.8 s, it
switches the kill relay off, and the engine stops. The autopilot's own ground-station failsafe, which waits for the
sum of the two, holds the machine at the same moment.

It never switches the relay on. Once it has let go, the engine stays stopped until a person restarts the bridge
and the engine.

Install, once per autopilot:
  1. Copy this file to APM/scripts/ on the autopilot's SD card.
  2. Set SCR_ENABLE to 1 and restart the autopilot.
`dirtlathe mavlink --kill-relay N` checks that this script is running (it reads DLK_RELAY) and sets DLK_RELAY to N.
It will not start without it.

Twice a second it tells every ground station that it is alive: the message NAMED_VALUE_FLOAT "DLK_WDOG", whose value is
this copy's VERSION times 100 plus the number of the relay it watches, or 0 while it watches none that is set up. The
bridge will not start without hearing its own version and its own relay, and stops the machine when it has not heard
that for 3 s.

Parameters it adds:
  DLK_RELAY  the relay to watch (0 is RELAY1); -1, the default, watches none. Set by the bridge.

The silence is measured from the last message of the system named by MAV_GCS_SYSID, which the bridge sets to its
own id (254), the same clock the ground-station failsafe uses.
]]

local VERSION = 3               -- the same number as WATCHDOG_VERSION in runtime/mavlink.py: raise both with every change
local ALIVE_MS = 500            -- how often it says that it is alive
local PARAM_KEY = 74            -- this script's parameter table: any number from 0 to 200 no other script uses
local PERIOD_MS = 100           -- how often it looks: ten times a second
local SAY_EVERY = 10            -- while looks go on failing, only every tenth is told of: once a second
local MAX_TIMEOUT_S = 0.8       -- whatever the parameters say: the machine must have stopped within 2 s
local MIN_TIMEOUT_S = 0.5       -- a timeout of 0 would cut the engine between two heartbeats (they come 0.2 s apart)
local CRITICAL, WARNING, INFO = 2, 4, 6   -- MAV_SEVERITY

assert(param:add_table(PARAM_KEY, "DLK_", 1), "dirtlathe kill: could not add the DLK_ parameters")
assert(param:add_param(PARAM_KEY, 1, "RELAY", -1), "dirtlathe kill: could not add DLK_RELAY")

local alive_at = nil            -- when it last said so
local warned = nil              -- the relay last warned about as not set up, so the warning is sent once

-- The relay to watch, as an integer, or nil for none.
local function watched()
  local r = param:get("DLK_RELAY")
  if r == nil or r < 0 then
    return nil
  end
  return math.floor(r)
end

-- How long the bridge may be silent, in whole milliseconds: as long as the ground-station failsafe allows, which is
-- its two timeouts added up, but between 0.5 and 0.8 s.
local function timeout_ms()
  local s = (param:get("FS_GCS_TIMEOUT") or MAX_TIMEOUT_S) + (param:get("FS_TIMEOUT") or 0)
  return math.floor(math.min(math.max(s, MIN_TIMEOUT_S), MAX_TIMEOUT_S) * 1000)
end

-- Say that this script is alive, which copy it is and which relay it watches, or 0 if it watches nothing. Not from the
-- error path: a script that fails falls silent, and the bridge stops the machine.
local function say_alive()
  local now = millis()
  if alive_at ~= nil and now - alive_at < uint32_t(ALIVE_MS) then
    return
  end
  alive_at = now
  local r = watched()
  gcs:send_named_float("DLK_WDOG", (r ~= nil and relay:enabled(r)) and VERSION * 100 + r or 0)
end

-- One look: if the watched relay is on and the bridge has been silent too long, switch it off.
local function check()
  local r = watched()
  if r == nil then
    return
  end
  if not relay:enabled(r) then
    if warned ~= r then         -- RELAYn_FUNCTION or RELAYn_PIN not set: nothing to switch, say so once
      warned = r
      gcs:send_text(WARNING, string.format("dirtlathe kill: relay %d is not set up", r))
    end
    return
  end
  warned = nil
  if relay:get(r) == 0 then
    return                      -- already off: nothing to do
  end
  -- Both are milliseconds since boot as unsigned 32-bit numbers (uint32_t), so the difference stays right when they
  -- wrap (after 49 days). Never seen at all, last_seen is 0 and the silence is the whole uptime (after a wrap, the
  -- time since the wrap: as after a start, the relay is dropped once the timeout has passed).
  -- last_seen is read FIRST. The autopilot goes on working between the two calls, so a heartbeat can land there: with
  -- the time read first it would be "after now", the difference would wrap to 49.7 days, and the engine would be cut
  -- with the bridge alive. This way round the silence can only come out too long, by the moment between the calls.
  -- Do not "guard" it with a test for last_seen > now: that is also what a silence across the wrap looks like.
  -- The silence is compared as the unsigned number it is. ArduPilot's Lua has 32-bit signed integers, so :toint()
  -- turns a silence of more than 2^31 ms (24.9 days: an autopilot left switched on that has never heard the bridge)
  -- into a negative number, which is not "longer than the timeout": the relay would have stayed on. The timeout is
  -- made a uint32_t too, so both sides of the comparison are the same kind and none of it goes through an integer.
  local seen = gcs:last_seen()
  local silent = millis() - seen
  if silent > uint32_t(timeout_ms()) then
    relay:off(r)
    -- :tofloat() for the message only: a float holds any uint32_t's size, if not its last digits.
    gcs:send_text(CRITICAL, string.format("dirtlathe kill: bridge silent %.1f s, relay %d off",
                                          silent:tofloat() / 1000, r))
  end
end

-- Switch the watched relay off, whatever state it is in.
local function let_go()
  local r = watched()
  if r ~= nil then
    relay:off(r)
  end
end

-- Say what went wrong.
local function complain(err)
  gcs:send_text(CRITICAL, "dirtlathe kill: error, relay off: " .. tostring(err))
end

local failures = 0              -- looks that have failed in a row

-- The loop ArduPilot calls. An error is caught, so the script keeps watching, and it switches the relay off first:
-- a watchdog that has failed must not leave the engine running. ArduPilot ends a script whose loop raises an error, so
-- nothing here may: whatever can fail (sending the message about the failure too, when memory has run out) is a function
-- of its own that is called protected. And it looks again as soon as ever: switching the relay off may have failed.
local function loop()
  local ok, err = pcall(check)
  if ok then
    ok, err = pcall(say_alive)    -- after the look: saying so must never come before doing it
  end
  if ok then
    failures = 0
  else
    pcall(let_go)
    if failures % SAY_EVERY == 0 then
      pcall(complain, err)
    end
    failures = failures + 1
  end
  return loop, PERIOD_MS
end

gcs:send_text(INFO, "dirtlathe kill watchdog running")
return loop, PERIOD_MS
