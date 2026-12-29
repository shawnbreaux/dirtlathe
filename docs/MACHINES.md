# Machines for a site with nobody aboard

Which machine to put dirtlathe on: one built without a cab, or an old one changed so that a computer moves its
controls. Checked in December 2026. Prices move; the field-test buy list (kept outside this repository, because
listings expire) has the current ones.

[FIELD.md](FIELD.md) says how dirtlathe connects to each kind of machine. This page is about choosing one.

## Built without a cab

| Machine | What it is | Can it grade? | Open to dirtlathe? | Price |
|---|---|---|---|---|
| **Bobcat RogueX, RogueX2, RogueX3** | Electric, autonomous concept loaders; the first two have no cab | Built for it | No: concepts, not for sale | – |
| **AgXeed AgBot** (T2 5, T2 7, W3) | Autonomous tractors with no cab; three-point hitch | Pulls a box blade or land plane | No: its own planning portal | About €190,000–320,000 new |
| **Agrointelli Robotti** (150D, LR) | Autonomous implement carriers; three-point hitch | Light: soil preparation, not dozing | No | About €180,000 |
| **Green Climber** LV300–LV800, MP100+ | Radio-remote tracked carriers and a mini loader | Mowing heads; the MP100+ takes a bucket | No: closed radio | A used LV600 about $80,000 |
| **Cat CS12 compactor** with Command for Compaction | Cat's semi-autonomous roller | Compacts; does not cut | No | Dealer quote |
| Radio-remote tracked slope mowers (Future LM1000Q, FT800 and similar) | Small tracked carriers with a petrol engine and electric track drives | Not built to push dirt; light dragging only | Yes, once the radio is swapped for an ArduPilot (the community has done it) | About $1,300–4,000 new |
| **AgileX Bunker Pro**, **Amiga** | Robot chassis with open drivers | Light towing | Yes: see FIELD.md | Quote |
| Stand-on mini skid steers (AGT, Landhero, ZJG and others) | No cab; the operator stands at the back | Yes, with a bucket or a small blade | Yes, once levers are actuated (below) | About $2,900–3,200 at no-reserve auction, $3,500–8,000 new; see [Renting one](#renting-one) |

**The finding.** Nothing for sale today is both cab-less, built to move earth, and open. The machines built for
autonomy are concepts (Bobcat), farm tractors with closed planning (AgXeed, Robotti), or closed radio carriers
(Green Climber). The open choices are a robot chassis too light to grade, or a small machine you make open
yourself: a stand-on mini skid steer, which already has no cab, is the cheapest of those.

## Changing an old machine

What it takes depends on how the operator's controls reach the hydraulics. Look before buying.

| Controls | How they reach the hydraulics | How a computer takes over | Effort | Fits dirtlathe as |
|---|---|---|---|---|
| **Mechanical** (old Bobcat 743, 753 and similar with hand and foot controls; stand-on minis; zero-turn mowers) | Rods and cables to the drive pumps and the loader valve's spools | A linear actuator with position feedback on each rod: left drive, right drive, lift, tilt | Low: bolt-on, reversible | `dirtlathe mavlink` (drive) with `--blade-servo` (lift) |
| **Hydraulic pilot** (most excavators; many loaders from the 2000s) | The joystick is a small valve sending pilot pressure to the main valve | Proportional pressure-reducing valves in parallel with the joysticks, driven over CAN (the method of ETH Zurich's HEAP excavator) | Medium: hydraulic plumbing, a CAN controller | A controller that speaks dirtlathe Wire |
| **Electro-hydraulic** (newer loaders: Bobcat SJC, Cat D3 series) | The joystick sends a signal on the machine's own network | The maker's remote-control kit, or messages injected into the machine's network | High, and closed: the network is not documented | The maker's API, if it ever has one |

**Mechanical is the way in.** The ArduPilot community already drives hydrostatic machines by linear actuators on
the levers; that is how its zero-turn mower conversions work, and dirtlathe's `mavlink` bridge drives them. A skid
steer with mechanical controls is the same machine, larger: two actuators steer and drive, a third works the lift
spool (the blade or bucket height), a fourth the tilt.

**What to check on a used machine.**

- The control type: "hand and foot controls" or "T-bar" on an old Bobcat usually means mechanical; "pilot
  controls", "joystick" or "SJC" does not. Look under the seat for rods to the pumps.
- The force each lever needs, with a spring scale, at full engine speed. A light-duty actuator gives about 55 lb;
  a lever that needs more wants a lever arm or an industrial-duty actuator.
- That the drive returns to neutral when its lever is let go, and the parking brake works. The actuators will
  hold their place without power, so a fail-safe must cut the engine (the kill relay on the main buy list), not
  rely on the levers.
- Hydraulic leaks, and play in the linkages: play in a rod is error in the blade.

**Commercial kits** exist for machines that are not open, and they stay closed. Built Robotics' Exosystem and
Bedrock Robotics' Operator turn large excavators autonomous as a subscription service. RCT's ControlMaster fits
radio remote control to any skid steer. Teleo and Bluelight are in FIELD.md. None gives a third party control,
so dirtlathe can only feed them files.

**Two levers or one control.** Look at how the machine steers before choosing it. The field kit's board settings are for
two drive levers, one for each side. Some stand-ons have a single control instead: the Toro Dingo TX 700 is pushed or
pulled to move and rotated to turn ([operator's manual](https://www.toro.com/getpub/250681), form 3469-915, pages 12
and 13). For those the kit has a second settings file, `controls_one.param`, with the script `drive_controls.lua`. Both
kinds have been tried in the simulator only, on no machine. [DRIVE_CONTROLS.md](DRIVE_CONTROLS.md) has every kind and
how to set it up.

## What to buy for a first test

In order of cost, for a farm field:

1. The zero-turn mower conversion on the main buy list (about $3,000 all in): proves the loop with a towed
   box scraper.
2. A stand-on mini skid steer with mechanical levers, bought at a no-reserve auction, with four actuators and
   their controllers and a blade: about $4,300–6,700, freight included if it is not picked up, on top of the positioning and safety parts the zero-turn
   test already bought. A real loader, with a bucket or blade, and no cab to remove.
3. An old mechanical-control skid steer (Bobcat 743 or 753 era): about $5,000–10,000 for the machine. It pushes
   far more, and every part of its control is a rod you can see.

## Renting one

A rental avoids buying a loader for one test. The machine planned for the first field test is a **Ditch Witch SK900**
stand-on. This is a plan made on paper, and it may change: nothing has been ordered, rented or reserved, and nobody has
seen the machine for this project.

**Cost, an estimate.** About $1,200 a week, which is the price one store publishes for this model (read in December
2026), and about $3,600 for four weeks, which is our own estimate from it. Tax, delivery and damage cover come on top.

**Why this one.** It steers with two levers, one for each track, which is what the kit's board settings are for. A joystick
is an option on it, which needs the settings for one control instead (above), so look at the machine itself first.

**What its [manual][sk900] says that matters here:**

- Two track drive controls, or a joystick if equipped: push to go forward, pull to go back, and further from neutral
  is faster (page 39). In what we read it does not say that the levers go back to neutral when let go. Check that.
- It says to start and operate only from the platform (pages 50 and 52). We found nothing about a switch that senses the
  operator, which does not mean that there is none. Ask, because one would stop the machine with nobody aboard.
- A changed machine may no longer meet regulations, and only competent people should change it (page 4). The owner has
  to agree to outside controls **in writing**, and say what that does to the damage cover.
- It gives no single safe slope (page 44). Its 20 degrees is a limit for the engine's oil, not for tipping. Ask the
  maker or the owner for a figure for `max_slope`. The 25 % dirtlathe uses when a program states none is its own guess,
  not a rating of this machine.
- It is a diesel, and has a remote engine stop only if equipped (page 42). How to stop it electrically is not settled.
  The engine kill depends on it ([FIELD.md](FIELD.md#the-engine-kill-for-a-machine-with-nobody-aboard)), so find out
  before anything is wired.

**Until those are answered it is not a machine for a test with nobody aboard.** With no written consent, dirtlathe
measures and plans, and a person drives.

**Looked at and not planned:**

| Machine | Drive | Why not first |
|---|---|---|
| Toro e-Dingo 500: electric, on wheels | Two levers; letting go stops it ([manual](https://www.toro.com/getpub/186278), pages 9 and 16) | Lifts about 515 lb, light for grading; how to cut its drive off is not settled |
| Toro Dingo TX 700: diesel, on tracks | One control ([manual](https://www.toro.com/getpub/250681), pages 12 and 13) | Needs the kit's second settings file and script; "Do not modify the machine or attachments" (page 3) |

[sk900]: https://www.ditchwitchmidwest.com/fckimages/pdfs/manuals/Standon%20Skid%20Steers/SK900%20operator_s%20manual%20(ID0719276_01_SVC).pdf

## Which class to declare

A program gives each machine a `class`, and the class says what tasks it may be given. The check refuses a task
that no machine of the program can do. What each class can do, unless the program says otherwise with `caps [...]`:

| Class | Can | For |
|---|---|---|
| `dozer` | cut, push, spread, finish | A machine with a blade that grades |
| `ctl` | cut, push, spread, finish, load | A compact track loader or a skid steer, the stand-on minis included: what a dozer can, and it loads |
| `loader` | load, push, haul | A wheel loader that carries and loads: **it is given no cut, fill or finish task** |
| `grader` | finish, spread | A motor grader |
| `excavator` | dig, load, trench, cut, place | An excavator: trenches, and sets riprap |
| `scraper` | cut, haul, spread | A scraper |
| `roller` | compact | A roller |
| `truck` | haul | A dump truck |
| `mixer` | pour, haul | A ready-mix truck, for flowable fill |

A stand-on mini skid steer or a mini track loader is a `ctl`, as in
[`examples/field/first_drive.dirt`](../examples/field/first_drive.dirt). Declared as a `loader` it can only load,
push and haul, and a program that has it cut or finish does not pass the check. A machine that can do something its
class does not say is given it with `caps`, for example `caps [cut, push, spread, finish, load, compact]`.
