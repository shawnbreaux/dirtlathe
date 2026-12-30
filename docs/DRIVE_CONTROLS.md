# How each kind of machine is driven, and what the kit has for it

> **None of this has moved a machine.** Every kind below was tried in one place only: ArduPilot Rover 4.7.3's real firmware
> in its simulator, driving a simple simulated machine on flat ground, and `pedals` and `dozer` down a 12 % slope too (`tests/machine_model.py`). No board, actuator or
> machine has been tried, and nothing here says that a named machine works.

The same list is in the program: `dirtlathe controls`, `dirtlathe controls --class dozer`, `dirtlathe controls --brand toro`.

## The five kinds

| Kind | What the operator has | Settings, loaded after the board's file | Script | Status |
| --- | --- | --- | --- | --- |
| `levers` | Two levers, one for each side | none: the board's file is for these | none | simulated only |
| `one` | One lever or joystick: push and pull to drive, turn it or move it aside to turn | `controls_one.param` | `drive_controls.lua` | simulated only |
| `wheel` | A steering wheel, and one travel lever that also stops the machine | `controls_wheel.param` | none | simulated only, one way only |
| `pedals` | A steering wheel, a pedal for speed, a selector for the direction, a brake | `controls_pedals.param` | `drive_controls.lua` | simulated only, one way only |
| `dozer` | One joystick (forward, neutral, reverse; aside to turn), a decelerator, a brake | `controls_dozer.param` | `drive_controls.lua` | simulated only |

`dirtlathe fieldkit` writes all of these files. The kind is a matter of the machine in front of you, not of its class: the
same loader is sold with levers and with a joystick. **Look at the machine before anything is bought for it.**

**What decides the kind.** Does one control stop the machine by itself when it is put in the middle? Then the drive is
hydrostatic, and `levers`, `one` or `wheel` fits: actuators on the machine's own controls and nothing on the brake. Does it
roll on with the pedal released? Then the brake is part of the drive, and `pedals` or `dozer` is what fits.

## Setting it up

1. Load the board's file (`loader_pixhawk6c.param` or another), **then** the file for the controls, write, and restart. The
   board's file loaded again afterwards undoes it: load both again, in that order. The engine's kill, the watchdog, the
   failsafes and the receiver are the board's file's, and the second file does not touch them.
2. Copy `drive_controls.lua` **and** `kill_watchdog.lua` to `APM/scripts/` on the SD card.
3. `dirtlathe preflight ... --controls one` (or `levers`, `wheel`, `pedals`, `dozer`). It refuses outputs of another kind, one
   that is missing or doubled, one with no travel the way it has to go, and a script that is not running or is another
   version. Without `--controls` it cannot know which machine it is on, and leaves the line to a person.
4. Then the [checklist](FIELD_CHECKLIST.md), all of it, wheels or tracks off the ground first.

## Wiring

Output numbers are ArduPilot's (`SERVOn`). On the Pixhawk 6C outputs 1 to 8 are the `I/O PWM OUT` connector: pulses only, at
3.3 V, no relay. The engine's kill relay stays on output 9 and is the same for every kind.

| Output | `levers` | `one` | `wheel` | `pedals` | `dozer` |
| --- | --- | --- | --- | --- | --- |
| 1 | left lever | push and pull | steering | steering | joystick aside |
| 3 | right lever | turn | travel lever | pedal: 1100 released, 1900 pressed | decelerator: **1100 pressed**, 1900 released |
| 4 | | | | selector: 1100 reverse, 1500 neutral, 1900 forward | the same, on the joystick |
| 5 | | | | brake: **1100 applied**, 1900 released | the same |
| 7, 8 | | **wire nothing** | off | 7: **wire nothing** | **wire nothing** |

What the actuators have to do. These are requirements, not products: none has been picked, bought or tried.

- **Every actuator goes to its trim when its pulse stops**: neutral, pedal released, brake applied. Many controllers hold the
  last position instead. Test it with the engine off: pull the signal wire and watch.
- **Steering needs a sensor of the angle.** ArduPilot asks for an angle of the wheels or of the joint. A steering wheel sets how
  *fast* the angle changes, so a motor on the wheel with no sensor at the axle or the joint will not do.
- **The brake is applied by a spring and held off by power.** That power goes through the engine's kill, so that whatever cuts
  the engine applies the brake. The simulated brake is fully on 0.5 s after it is told: one that takes 1 s stopped the
  machine 1.95 s after the bridge was killed, against a limit of 2 s. **For `pedals` and `dozer` the engine's kill alone is not
  a stop**: a machine with a dead engine rolls.
- **In MANUAL the machine's key takes the power off everything that moves the controls**, valves as well as actuators, through a
  relay that is on only in AUTO. A person who takes over must not fight a motor.
- Actuators beat tapping into a machine's electronics: they work on mechanical and electronic controls alike, come off a
  rented machine, and leave the maker's own neutral and interlocks working. Whether a hirer allows even that is to be asked.

## What the script does

`drive_controls.lua` sees from the outputs which kind it has, and with none of its three kinds it does nothing. It never
touches the engine's relay.

- It gives each position for 0.2 s only. If it dies, the outputs go back to their trims by themselves.
- Not armed, in HOLD, ArduPilot's emergency stop on, or (for `pedals` and `dozer`) speed not known: neutral, pedal released or
  decelerator pressed, brake on. In MANUAL the brake is on too while the stick is let go of or moved the other way, and in any mode once the machine stands, until it is asked to drive. Neutral is chosen at once, moving or not, because it takes the drive off.
- Forward or reverse is engaged only with the brake on and the machine standing for half a second.

**If the autopilot itself dies, the script dies with it.** The watchdog and the kill's wiring are what is left
([SAFETY.md](SAFETY.md)).

## Limits

- **`wheel` and `pedals` drive one way only, so they cannot work a site back and forth yet.** They cannot turn on the spot, and
  dirtlathe plans no room for a turn. Sent straight back the way they came, both simulated machines drove 4 to 5 m past the end
  and were stopped by the bridge as off their path (`vehicleOffPath`, tried once each). For now a person turns them round.
  `TURN_RADIUS` in their files is a guess: measure the tightest circle.
- A `dozer` that turns on the spot has its brake off and its selector in neutral. In the simulator it moved up to 1.1 m off its
  line while it turned round. It begins such a turn only standing, and the brake comes on if it rolls faster than 0.8 m/s
  meanwhile. Down a 12 % slope it rolled at up to 0.94 m/s that way. Give it room, and do not turn it on a slope.
- A dozer's gear is chosen by a person, low, before the run. The script does not change gears.
- Some dozers' joysticks stay where they are put, and go straight on when let go (Komatsu D65). There the actuator, not the
  machine's spring, has to bring it to neutral.
- **Excavators: the tracks only.** The travel levers are `levers`. Digging needs the arm, which dirtlathe works only on OPERA
  machines ([INTEGRATIONS.md](INTEGRATIONS.md)).
- **The blade, the bowl, the bucket, the drum and the tipping body** are not part of this. A blade is `--blade-servo` or
  `dirtlathe blade`; otherwise a person or the maker's grade control works it ([FIELD.md](FIELD.md)).
- **Trucks, scrapers and mixers**: with a person at the wheel is the better plan. They are heavy, fast and carry a load that
  moves, and the settings know nothing of a retarder or of air brakes. The `pedals` settings were tried
  at 3 mph, empty, on the flat and down a slope of 12 %.
- **Down a slope, `pedals` and `dozer` set off a little too fast**: up to 1.6 m/s for some 5 s where 1.3 was asked for, on
  12 %, until the autopilot has found how hard to brake. The script brakes a machine that passes `WP_SPEED`, the program's
  `max_speed`, whatever the autopilot asks (since version 3; it was 2.15 m/s before). `ATC_SPEED_P` and `ATC_SPEED_I` are to be tuned on the machine.
- **In MANUAL the brake comes on when the stick is let go of** (version 2 of `drive_controls.lua`; with version 1 the machine
  rolled on, and away down a slope). Copy the new script to the SD card: `dirtlathe preflight` names an old one.

## Seat switches, foot plates and other interlocks

Many machines do not drive unless a person is in place. **dirtlathe gives no way round that, and none is to be built**: a weight
on a seat or a jumper in a plug also takes away what protects the next operator. Such a machine is driven with a person in
place, or its maker says how it may run without one. Known from the manuals read:

| Machine | What the manual or brochure says | Question for the maker |
| --- | --- | --- |
| Vermeer S450TX, S650TX, S925TX | S450TX: the drive works only with a person on the foot plate. S925TX: both feet on the platform. S650TX: an operator presence system | Is there an approved way to run it by remote control, nobody aboard? |
| Cat 239D3 to 299D3 | Leaving the seat or raising the armrest switches off the drive and sets the parking brake | The same. Cat sells its own remote control for some machines: [MACHINES.md](MACHINES.md) |
| Case Alpha series | Seat belt, lap bar and seat interlock | The same |
| Dynapac CA2500 | The engine stops 7 s after the operator leaves the seat while it drives | The same |
| Kubota and Komatsu excavators, Cat 303.5 | A lock lever at the seat cuts the hydraulics | May it stand unlocked with nobody in the seat? |
| Toro Dingo TX 700 | The drive is off after each start until a switch is pressed; the manual says not to modify the machine | Do actuators clamped to the control count as a modification? |
| Every machine marked "not found" | Nothing was found, which does **not** mean that there is none | Is there an interlock, and what does it cut? |

Nobody has been asked any of this yet.

## The machines read about

Read in December 2026 in the makers' manuals and brochures. Page numbers were taken from the text of the files, so one may be
off by a page or so. It is a list of what was read, not of all that is sold, and "not found" means just that.

| Class | Machine | Kind | Driven by | Controls are | Person aboard | Read in |
| --- | --- | --- | --- | --- | --- | --- |
| ctl | Toro Dingo 220 | `levers` | Two traction levers | not found | not found | [manual 3352-365](https://www.toro.com/getpub/28820), section on the controls; page not noted |
| ctl | Toro Dingo 320-D | `levers` | Two traction levers | not found | not found | [manual 3323-908 Rev A](https://www.toro.com/getpub/20936), pp. 16, 17, 19 |
| ctl | Toro e-Dingo 500 | `levers` | Two traction levers; released, they stop it | not found | not found | [manual 3438-380 Rev B](https://www.toro.com/getpub/186278), pp. 9, 16 |
| ctl | Toro Dingo TX 700 | `one` | One control: push or pull to drive, rotate to turn. Off after each start until a switch is pressed | not found | not found | [manual 3469-915](https://www.toro.com/getpub/250681), pp. 12, 13 |
| ctl | Toro Dingo TX 1000 | `one` | One control: push or pull to drive, rotate to turn | not found | not found | [manual 3413-874 Rev A](https://www.manualslib.com/manual/1857885/Toro-Tx-1000.html), p. 14 |
| ctl | Ditch Witch SK900 | `levers` | Two track levers; one joystick is an option (then: one) | not found | not found | [operator's manual](https://www.ditchwitchmidwest.com/fckimages/pdfs/manuals/Standon%20Skid%20Steers/SK900%20operator_s%20manual%20(ID0719276_01_SVC).pdf), p. 39 |
| ctl | Ditch Witch SK1050 | `levers` | Two track levers; one joystick is an option (then: one) | not found | not found | [operator's manual (listed under Kubota)](https://www.manualslib.com/manual/2114620/Kubota-Sk1050.html), web pages 35, 36 |
| ctl | Vermeer S450TX | `one` | Left joystick: forward and back drive, aside turns on the spot; it springs back to neutral | not found | The drive works only with a person on the foot plate | [manual 105400EX3](https://irp.cdn-website.com/6502643b/files/uploaded/s450tx+operators+manual+%281%29.pdf), pp. i, 20-4, 20-8 |
| ctl | Vermeer S650TX | `one` | One ground drive joystick that springs back to neutral | not found | It has an operator presence system | [manual 105400BV8](https://manualmachine.com/vermeer/s650tx/20039128-operators-manual), p. i |
| ctl | Vermeer S925TX | `one` | One ground drive joystick | not found | Both feet on the platform to engage operator presence | [rental guide](https://www.vermeer.com/getmedia/cd24b681-9114-4593-9cc5-cb70b3d058d0/s925-rental-center-guide-english.pdf), steps 1b, 4b, 4c |
| ctl | Bobcat S70, and others with hand and foot controls | `levers` | Two hand levers drive and steer; pedals work the lift arm and bucket | mechanical, straight to the pump and valve | not found | [maker's web page](https://www.bobcat.com/na/en/equipment/loaders/compact-track-skid-steer-loaders/operator-controls), Standard Hand & Foot Controls |
| ctl | Bobcat Loaders with Selectable Joystick Controls | `one` | Joysticks, switched between the ISO pattern (one joystick drives) and the H pattern (two do, as levers) | electronic | not found | [maker's web page](https://www.bobcat.com/na/en/equipment/loaders/compact-track-skid-steer-loaders/operator-controls), Selectable Joystick Controls |
| ctl | Case Alpha series skid steers and track loaders, mechanical controls | `unknown` | Hand controls and foot pedals; what each hand control does was not in the part read | mechanical | Seat belt, lap bar and seat interlock (p. 7-32) | [manual 84571609](https://www.slideshare.net/slideshow/case-sr220-skid-steer-loader-operation-manual-241821084/241821084), contents: pp. 3-8, 3-9 |
| ctl | Case Alpha series skid steers and track loaders, electro-hydraulic | `one` | Joysticks, ISO pattern (one drives) or H pattern (two do, as levers) | electronic | Seat belt, lap bar and seat interlock (p. 7-32) | [manual 84571609](https://www.slideshare.net/slideshow/case-sr220-skid-steer-loader-operation-manual-241821084/241821084), contents: pp. 3-10, 3-11 |
| ctl | Cat 239D3 to 299D3 | `one` | Joysticks, ISO pattern (one drives) or H pattern (two do, as levers); hand and foot controls are listed too | not found | Leaving the seat or raising the armrest switches off the drive and sets the parking brake (p. 20) | [brochure AEHQ8269-03](https://www.zeppelin.cz/fileadmin/helios_files/JPG/ToM/SSL/239D3_249D3_259D3_279D3_289D3_299D3_299D3_XE_AEHQ8269-03_Large_Specalog_EN.pdf), pp. 3, 5, 19, 20 |
| ctl | John Deere 325G, 331G, 333G | `one` | Joysticks, ISO pattern (one drives); H pattern (two do, as levers) and foot controls are options | electronic | not found | [brochure DKAGCTLL](https://www.deere.com/assets/pdfs/common/products/compact-track-loaders/Compact-Track-Loaders-G-Series-DKAGCTLL.pdf), p. 9 |
| ctl | Kubota SSV65 | `one` | Left lever: forward and back drive, tilted aside it turns | not found | not found | [operator's manual](https://www.manualslib.com/manual/2987488/Kubota-Ssv65.html), pp. 57, 58 |
| dozer | Komatsu D65EX, D65PX | `dozer` | One joystick: forward, neutral, reverse; aside it steers, and in neutral turns on the spot; two switches change gear. Let go of, it goes on straight. Decelerator pedal, brake pedal | not found | Not found; it has a parking lever | [manual SEAM049901T](https://manualmachine.com/komatsu/d65ex/28648464-operation-manual), pp. 3-38 to 3-40 |
| dozer | Cat D3K | `dozer` | One joystick for speed, direction and steering, with catches at forward, neutral and reverse; one pedal slows the engine and at its end brakes | not found | not found | [brochure AEHQ5888](https://manualmachine.com/miltoncat/d3k/1637303-user-manual), pp. 3, 4 |
| dozer | John Deere 550K, 650K | `dozer` | One lever: steering, forward and reverse, ground speed; a decelerator that slows it to a stop | not found | not found | [brochure DKAKUDZR](https://www.deere.com/assets/pdfs/common/products/dozers/dozers-crawler-dozers-550k-650k-it4-dkakudzr.pdf), pp. 6, 7, 12, 13 |
| excavator | Kubota U35-4 | `levers` | Two drive levers, with pedals; two joysticks work the arm | not found | A lock lever at the seat | [manual RC788-8121-5](https://cdn.intelligencebank.com/us/share/2GKy/aokbZ/ZzDMD/original/U35-4-Operator-Manual-English), pp. 5, 22, 28, 30, 33 to 35 |
| excavator | Kubota KX91-3S2, U35-3S2 | `levers` | Two drive levers, moved opposite ways to spin; two levers work the arm | not found | A lock lever; the engine does not start with it down (p. 18) | [manual RC468-8131-4](https://www.hireexpress.com.au/files/operation_manuals/200015_O.pdf), pp. 18 to 26 |
| excavator | Cat 303.5 | `levers` | Travel levers or foot controls; joysticks work the arm | not found | A hydraulic lockout lever | [manual SEBU8021-09, extract](https://www.tractorbynet.com/forums/attachments/303_5-operator-controls-pdf.259332/), 16-page extract |
| excavator | Komatsu PC138US-8 | `levers` | Travel levers and pedals; two levers work the arm | not found | A lock lever at the seat | [manual TEN00548-03](https://www.hirepool.co.nz/media/uitl4hik/10-20181031095031_pts_184.pdf), pp. 2-19, 3-3 |
| loader | Komatsu WA20, WA30, WA40, WA50 | `pedals` | Steering wheel, lever for the direction, accelerator and brake pedals | not found | not found | [manual SEAM010700](https://www.hirepool.co.nz/media/hqsc1iug/15-20191106111208_pts_392.pdf), pp. 2-10 to 2-12, 2-36 |
| loader | Komatsu WA320-6 | `pedals` | Steering wheel, electric direction lever | electronic (the direction lever) | not found | [brochure CEN00270-01](https://manualmachine.com/komatsu/wa3206/9979553-user-manual), standard equipment |
| loader | Cat 926, 930, 938 with the joystick option | `unknown` | A joystick steers in place of the wheel; how it sets the angle was not found | not found | not found | [maker's web page](https://www.cat.com/en_US/articles/for-owners/small-wheel-loaders/joystick-steering-use.html), whole page |
| grader | John Deere G and GP series | `pedals` | Steering wheel on every model; blade by levers, two joysticks or fingertip controls | not found | not found | [brochure, 2021](https://www.deere.com/assets/pdfs/region-1/campaigns/620-670-770-870-g-gp-motor-graders-2021.pdf), Choice of Controls. The pedals were not in the part read |
| grader | Komatsu GD655-7 | `pedals` | Steering wheel, inching pedal; a steering lever or joystick is listed too | electronic (the blade levers) | not found | [brochure EN-GD655-7-BR01](https://www.komatsu.com/content/dam/komatsu/sales-and-marketing-documents/brochures/motor-graders/gd655-7/EN-GD655-7-BR01-1226-V5.pdf), pp. 6, 8, 17 |
| grader | Cat 140M | `pedals` | No wheel: a joystick steers, and how far it leans sets the angle of the wheels | not found | not found | [brochure](https://www.manualsdir.com/manuals/268497/milton-cat-140m.html?page=6), web page 6. The pedals were not in the part read |
| roller | Dynapac CA2500 | `wheel` | Steering wheel; one lever for direction and speed, which brakes in neutral | not found | The engine stops 7 s after the operator leaves the seat while it drives (p. 59) | [manual 4812160001](https://dynadocweb.dynapac.com/idc/groups/product_doc/documents/product_documentation/4812160001~4.pdf), pp. 23, 33, 34, 57, 59, 67 |
| roller | BOMAG BW 211 D-4, PD-4 | `wheel` | Steering wheel and a travel lever with a neutral position | not found | not found | [manual 008 119 31](https://www.slideshare.net/slideshow/bomag-bw-211-d-4-single-drum-roller-service-repair-manual-250457290/250457290), pp. 13 to 17 |
| scraper | Cat 621G | `pedals` | Steering wheel and one gear lever; one joystick for bowl, apron and ejector | not found | not found | [brochure AEHQ5412](https://www.kellytractor.com/eng/images/pdf/earthmoving/scrapers/621g.pdf), pp. 7, 15, 17. The pedals were not in the part read |
| truck | Volvo A25G, A30G | `pedals` | Hydro-mechanical steering, gear selector, accelerator, hydraulic brakes; an electric lever tips the body | electronic (the tipping lever) | not found | [manual PUB 20050173-N](https://www.gawest.com/assets/uploads/VOLVO-A30G-Operators-manual.pdf), pp. 17, 21, 34 |
| truck | Cat 730 | `pedals` | Load-sensing steering, gear lever, retarder; a lever tips the body | not found | not found | [brochure AEHQ5647-03](https://manualmachine.com/cat/articulatedtruck730/1061239-user-manual), pp. 5, 6, 8. The pedals were not in the part read |
| mixer | Terex Front-discharge mixer | `pedals` | A road truck: steering column, automatic gearbox, service brakes. Push buttons for the drum's direction and speed | electronic (gearbox and drum) | not found | [mixer operator manual](https://cdn.mpparts.com/pdfs/Terex%20Front%20Discharge%20Operator%20Manual.pdf), pp. 3-13, 3-25 to 3-29, 4-3, 4-4 |

`ctl` is a skid steer or compact track loader, ride-on or stand-on. `unknown` has no settings: find out first.

How the kinds stopped in the simulator is in [SAFETY.md](SAFETY.md#the-other-kinds-of-control).
