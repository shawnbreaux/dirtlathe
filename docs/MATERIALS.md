# Materials: soil, topsoil, stone and riprap

A dirtlathe program names what a site moves and builds with: the site's soil, the topsoil, the stone in each
stockpile and each layer of a zone. This page is the catalogue those names resolve to (`dirtlathe/materials.py`)
and the rules that keep each material where it belongs. Names are matched without case, punctuation or the words
"AASHTO", "No." and "size": `"#57"`, `"No. 57 stone"` and `"AASHTO 57"` are the same stone.

```dirtlathe
site pad_north {
  ...
  soil     "lean clay"           # the planner's starting swell and compaction; the controller measures the real ones
  topsoil  6 in                  # stripped first and kept apart
}

stockpile top  { area rect (-40, 0) (-10, 40);  material topsoil }
stockpile sel  { area rect (170, 0) (200, 40);  material "select fill"; available 900 yd3 }
stockpile st57 { area rect (170, 50) (190, 70); material "#57";         available 400 ton }
stockpile gab  { area rect (170, 75) (190, 95); material GAB;           available 600 ton; density 1.45 ton/yd3 }
stockpile rr   { area rect (-40, 60) (-10, 90); material "NCDOT Class B"; available 80 ton }

zone pad   { role fill; area rect (0, 20) (160, 100); structural; fill_with "select fill"; lift 6 in
             layer "No. 57" 4 in; layer "crusher run" 6 in; layer asphalt 3 in }
zone apron { role finish; area rect (0, 0) (20, 20); layer geotextile; layer "NCDOT Class B" 18 in }
```

## The order the ground is built in

The design surface is the finished ground: on a pad, the top of its paving or stone; at an outfall, the top of
its riprap. So each zone with layers is built in stages, and every condition of the program (`residual(zone)`,
`in_tolerance(zone)`) is measured against the current stage:

1. **Topsoil off.** With `topsoil <depth>` on the site and a stockpile of topsoil, each zone first loses that
   depth of ground to the pile (`strip_<zone>`, added by dirtlathe). All other work waits for it.
2. **Earthwork to subgrade:** the design less every layer. The program's own cut, fill, compact and finish tasks
   run here, so a cut `until residual(pad).high < 0.15 ft` stops at the subgrade, where it should.
3. **Each layer, bottom to top** (`layer_<zone>_<n>`, added by dirtlathe), once every task touching the zone is
   done, from the stockpiles holding that material, nearest first. Riprap is set by a machine that can `place`
   (an excavator: its class can by default); anything else is spread by one that can `spread`. Fabric is laid by
   hand and gets no task; it is noted on the layer above it, and in the schedule files.
4. **Paving and slabs** (asphalt, concrete, pavers, landscaping, walls), as the top layers, are work by others:
   the stone finishes under them, and the job is measured against that surface.
5. **A stabilized subgrade** (lime or cement mixed in place, `layer "lime stabilized subgrade" 8 in`) is the
   bottom layer. It adds no height: the subgrade is the design less the layers above it. A reclaimer mixes it, not
   the fleet, so it gets no task and is noted on the layer above, as fabric is.

## Where each material may go

The checker refuses, or warns about, every misuse:

| Rule | |
| --- | --- |
| A fill task takes soil, or what its zone's `fill_with` names | error |
| Stone and riprap are never earth fill; spoil never goes into a stone pile | error |
| Under a structure (`structural`): no topsoil, no fat clay, no unsuitable `fill_with` | error |
| Under a structure: silt | warning (loses strength when wet) |
| A lift thicker than the fill compacts through (clays and silts 6 in) | warning |
| Riprap thinner than 1.5 x D50, its largest stone, or 6 in (FHWA HEC-23; NC DEQ 6.15) | error |
| Riprap of no stated class | warning |
| Paving or slabs anywhere but on top | error |
| A layer whose material no stockpile holds, or no machine can place | warning |
| Topsoil stripped with nowhere to keep it | warning |
| Organic soil (muck, peat) as fill anywhere | error |
| Elastic silt (MH) under a structure | error |
| A stabilized subgrade anywhere but the bottom | error |
| Soil by the ton without its density | error |

## Counting what a stockpile holds

Soil is counted in bank volume (the room it takes in the ground), stone in placed volume (once laid and rolled).
`available` may be a volume or a weight; deliveries likewise (`dirtlathe deliver job.dirt st57 22 --unit ton`).
A stone pile's volume is as it lies, loose, and compacts by its factor (0.85 for dense-graded base, 0.95 for
open-graded stone). Weight becomes volume through the catalogue's density, or the stockpile's own `density` as
delivered (a supplier's ticket figure); soil by weight needs a `density` (bank).

## Pipes

```dirtlathe
machine ex1 { class excavator; bucket 1.5 yd3; bucket_width 4 ft }      # digs, beds, lays, embeds, backfills
machine mx1 { class mixer }                                              # pours flowable fill
stockpile st57 { area rect (170, 50) (190, 70); material "#57"; available 200 ton }
stockpile dirt { area rect (-40, 0) (-10, 30) }                          # the trench's spoil, for its backfill

pipe p1 { along [(20, 50), (140, 50)]; invert 94.0 ft 93.0 ft; diameter 15 in; material RCP; spoil -> dirt }
pipe p2 { along [(20, 70), (140, 70)]; invert 96 ft; diameter 12 in; material HDPE; backfill "flowable fill" }
```

A pipe is laid in five steps, each after the one before: the trench dug along its line to the bottom of the
bedding (its spoil to a stockpile, not the trench edge), the bedding, the pipe set by the excavator, the
embedment, and the backfill to the ground the rest of the work aims at there. The trench waits for the earthwork
over it, and the layers of a zone over it wait for its backfill. What is not stated follows national practice:

| | Default | Source |
| --- | --- | --- |
| Trench width | the larger of OD + 16 in and 1.25 x OD + 12 in | ASTM D2321 |
| Bedding | 6 in of No. 57 | ASTM D2321 (4 in at least, 6 in in rock); ASTM C1479 (3 to 6 in) |
| Embedment, rigid pipe (RCP, VCP, DIP) | No. 57 to the springline | ASTM C1479 haunch |
| Embedment, flexible pipe (PVC, HDPE, PP, CMP, steel) | No. 57 to 12 in over the crown | ASTM D2321 (6 in at least; 12 in common in state codes) |
| Backfill | the site's soil, from the trench's spoil, in lifts | |
| Outside diameter | concrete and clay D + 2 (D/12 + 1 in); corrugated plastic 1.18 D; CMP D + 1 in; others D + 0.6 in | |

A trench 5 ft deep or deeper is reported as needing a protective system (sloping, shoring or a trench box) before
anyone enters it (29 CFR 1926.652). **Flowable fill** (CLSM) is poured by a `mixer` (a ready-mix truck, capability
`pour`) straight from the plant: no stockpile, no compaction.

The height grid cannot hold a round pipe: the pipe is counted as an equal volume spread over the trench's width as
the grid draws it, so the stone, pipe and backfill volumes are right for that width and the finished trench is
surveyed as the real one would be. On a grid much coarser than the trench, the drawn trench is wider than the real
one and the simulator lays more stone than the order (which is for the real trench); a finer grid, or a delivery,
covers it.

## Areas marked only by their material

A LandXML 2.0 surface may mark areas by material (asphalt, concrete, pavers, gravel, grass) with no thickness.
`dirtlathe plan` gives each a zone with a typical section, marked CHECK:

| Material | Typical section, bottom to top |
| --- | --- |
| asphalt | 6 in dense-graded aggregate, 2 in asphalt |
| concrete | 4 in No. 57, 4 in concrete |
| pavers | 6 in dense-graded aggregate, 1 in sand, 3 in pavers |
| dense-graded aggregate (gravel) | 6 in |
| topsoil (grass), landscaping | 4 in topsoil |

Where the file also has a subgrade surface under the area, the bottom layer is made up to the thickness between
it and the design. The stone for every area is added to the order.

## The simulator

Soil swells, shrinks and is cut with error, and the controller learns its true factors from surveys. Stone is a
manufactured product of known density: the simulator lays each lift at the thickness it stays, with a 5 % error
in thickness, and does not apply the soil's uncertainty to it. Fabric is not simulated.

## The catalogue

Soil factors are the U.S. Army's (FM 5-434, Table 1-2): swell is loose volume per bank volume, shrink compacted
volume per bank volume. Densities are short tons per cubic yard, typical figures for ordering (as delivered, and
placed); declare a supplier's figure on the stockpile. Rollers by soil group follow Rogers (Missouri S&T, GE 441).
Open-graded stone sizes are those of AASHTO M 43. Riprap classes are those of ALDOT (Section 814, Classes 1 to 5,
sized from the weight of the largest stone: the sphere of that weight at 165 lb/ft3, and a median of a quarter of
the weight), GDOT (Section 805, Types 1 and 3), the Georgia Soil and Water Conservation Commission's graded stone
(R-2 to R-7), NCDOT and VDOT. A class is always named with its agency: "Class 1" and "Type 1" are different stones
in each state, so `"Class 1 riprap"` alone is an error that lists the classes it could be.

| Name | Kind | USCS | Swell / shrink | t/yd3 delivered | t/yd3 placed | Thickest lift | Under a structure | Roller | Notes | Also called |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| site soil | soil | - | 1.25 / 0.9 | - | - | 8 in | yes | padfoot or smooth drum | the site's own soil, as the program states it | common earth, earth, loam, native, native soil, on site soil, borrow, fill |
| topsoil | topsoil | OL | 1.25 / 0.9 | - | - | - | no | none | stripped first, kept apart, spread back on ground that will grow | top soil, loam topsoil, strippings |
| lean clay | soil | CL | 1.43 / 0.9 | - | - | 6 in | yes | padfoot |  | clay, cl, low plasticity clay, sandy clay |
| fat clay | soil | CH | 1.43 / 0.9 | - | - | 6 in | no | padfoot | shrinks and swells with its water: not fill under a structure | ch, high plasticity clay, expansive clay, gumbo |
| silt | soil | ML | 1.25 / 0.9 | - | - | 6 in | yes | padfoot | loses strength when wet; compact near optimum water | ml, silty soil, sandy silt |
| elastic silt | soil | MH | 1.25 / 0.9 | - | - | 6 in | no | padfoot | compressible: not fill under a structure | mh, micaceous silt, high plasticity silt |
| organic soil | soil | OH | 1.25 / 0.9 | - | - | - | no | none | dug out and wasted: never fill | ol, oh, pt, muck, peat, organic silt, organic clay, unsuitable |
| sand | soil | SP | 1.11 / 0.95 | - | - | 12 in | yes | smooth drum vibratory |  | sw, sp, fill sand, clean sand, concrete sand, masonry sand, bedding sand |
| silty sand | soil | SM | 1.15 / 0.92 | - | - | 8 in | yes | smooth drum vibratory |  | sm, clayey sand, sc |
| gravel | soil | GW | 1.11 / 0.95 | - | - | 12 in | yes | smooth drum vibratory |  | gw, gp, pit run, bank run gravel, pit run gravel, river gravel |
| rock | soil | - | 1.5 / 1.3 | - | - | 24 in | yes | vibratory, heavy |  | blasted rock, shot rock, rock fill, rockfill, ledge, shale, weathered rock, rippable rock |
| select fill | soil | SM | 1.15 / 0.92 | - | - | 8 in | yes | smooth drum vibratory | an engineer's fill specification, bought or approved; behaves as a silty sand | structural fill, engineered fill, select borrow, imported fill |
| dense graded aggregate | aggregate | - | - | 1.40 | 1.65 | 6 in | yes | smooth drum vibratory | compacts into a structural base in lifts of about 6 in | dga, crusher run, gab, graded aggregate base, abc, aggregate base course, aggregate base, road base |
| recycled concrete aggregate | aggregate | - | - | 1.30 | 1.53 | 6 in | yes | smooth drum vibratory | crushed concrete graded as a base; check it is free of steel and dirt | rca, recycled concrete, crushed concrete, recycled base |
| reclaimed asphalt pavement | aggregate | - | - | 1.25 | 1.47 | 6 in | yes | smooth drum vibratory |  | rap, asphalt millings, millings, recycled asphalt, ground asphalt |
| chert | aggregate | - | - | 1.35 | 1.59 | 6 in | yes | smooth drum vibratory | natural chert gravel dug from pits, used as road base and fill across the Southeast | pit chert, chert gravel, red rock, slate chert |
| surge stone | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | heavy vibratory drum | 3 to 8 in stone bridged over soft subgrade | surge rock, surge, shot rock 3 to 8 |
| screenings | aggregate | - | - | 1.35 | 1.59 | 4 in | yes | smooth drum vibratory |  | 10, stone dust, rock dust, quarry dust, manufactured sand |
| No. 1 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 3 1/2 to 1 1/2 in | 1, 1 stone, #1 |
| No. 2 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 2 1/2 to 1 1/2 in | 2, 2 stone, #2 |
| No. 3 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 2 to 1 in | 3, 3 stone, #3 |
| No. 357 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 2 in to No. 4 | 357, 357 stone, #357 |
| No. 4 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 1 1/2 to 3/4 in | 4, 4 stone, #4 |
| No. 467 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 1 1/2 in to No. 4 | 467, 467 stone, #467 |
| No. 5 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 1 to 1/2 in | 5, 5 stone, #5 |
| No. 56 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 1 to 3/8 in | 56, 56 stone, #56 |
| No. 57 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 1 in to No. 4 | 57, 57 stone, #57 |
| No. 6 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 3/4 to 3/8 in | 6, 6 stone, #6 |
| No. 67 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 3/4 in to No. 4 | 67, 67 stone, #67 |
| No. 68 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 3/4 in to No. 8 | 68, 68 stone, #68 |
| No. 7 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 1/2 in to No. 4 | 7, 7 stone, #7 |
| No. 78 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 1/2 in to No. 8 | 78, 78 stone, #78 |
| No. 8 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 3/8 in to No. 8 | 8, 8 stone, #8 |
| No. 89 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, 3/8 in to No. 16 | 89, 89 stone, #89 |
| No. 9 | aggregate | - | - | 1.40 | 1.47 | 12 in | yes | vibratory plate or light drum | AASHTO M 43 open-graded stone, No. 4 to No. 16 | 9, 9 stone, #9 |
| pea gravel | aggregate | - | - | 1.35 | 1.42 | 12 in | no | none |  |  |
| NCDOT Class A riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 4.0 in, largest 6.0 in, layer at least 6 in | erosion control stone a, erosion control stone class a |
| NCDOT Class B riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 8.0 in, largest 12.0 in, layer at least 12 in | erosion control stone b, erosion control stone class b |
| NCDOT Class 1 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 10.0 in, largest 17.0 in, layer at least 17 in |  |
| NCDOT Class 2 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 14.0 in, largest 23.0 in, layer at least 23 in |  |
| VDOT Class AI riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 10.8 in, largest 16.0 in, layer at least 16 in |  |
| VDOT Class I riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 13.2 in, largest 20.0 in, layer at least 20 in |  |
| VDOT Class II riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 19.2 in, largest 29.0 in, layer at least 29 in |  |
| VDOT Class III riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 26.4 in, largest 40.0 in, layer at least 40 in |  |
| VDOT Type I riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 33.6 in, largest 50.0 in, layer at least 50 in |  |
| VDOT Type II riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 54.0 in, largest 81.0 in, layer at least 81 in |  |
| ALDOT Class 1 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 7.9 in, largest 12.6 in, layer at least 13 in |  |
| ALDOT Class 2 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 10.0 in, largest 15.9 in, layer at least 16 in |  |
| ALDOT Class 3 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 13.6 in, largest 21.5 in, layer at least 22 in |  |
| ALDOT Class 4 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 17.1 in, largest 27.1 in, layer at least 27 in |  |
| ALDOT Class 5 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 21.5 in, largest 34.2 in, layer at least 34 in |  |
| GDOT Type 3 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 9.0 in, largest 12.0 in, layer at least 14 in; general use, normal drainage: creek banks, pipe outlets |  |
| GDOT Type 1 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 12.0 in, largest 24.0 in, layer at least 24 in; lakes, shorelines, rivers |  |
| GSWCC R-2 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 1.5 in, largest 3.0 in, layer at least 6 in |  |
| GSWCC R-3 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 3.0 in, largest 6.0 in, layer at least 6 in |  |
| GSWCC R-4 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 6.0 in, largest 12.0 in, layer at least 12 in |  |
| GSWCC R-5 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 9.0 in, largest 18.0 in, layer at least 18 in |  |
| GSWCC R-6 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 12.0 in, largest 24.0 in, layer at least 24 in |  |
| GSWCC R-7 riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | D50 15.0 in, largest 30.0 in, layer at least 30 in |  |
| riprap | riprap | - | - | 1.40 | 1.40 | - | no | none | a class with no stated size: name the class with its agency (ALDOT Class 2, GDOT Type 3, NCDOT Class B ...) so its thickness can be checked | rip rap, rip-rap, rock riprap |
| asphalt | others | - | - | - | - | - | no | none |  | pavement, paving, hma, hot mix asphalt, blacktop, bituminous, pavement high type, pavement intermediate type |
| concrete | others | - | - | - | - | - | no | none |  | slab, concrete slab, pcc, portland cement concrete, sidewalk, curb, footing, gutter |
| pavers | others | - | - | - | - | - | no | none |  | paver, brick pavers, concrete pavers, unit pavers, permeable pavers |
| structure by others | others | - | - | - | - | - | no | none | a wall, deck or other built work on top of the ground | metal, metal grate, timber, retaining wall, wall, bridge deck, structure |
| landscaping | others | - | - | - | - | - | no | none | laid by the landscaper on the topsoil | sod, seed, seeding, hydroseed, mulch, planting, landscape |
| lime stabilized subgrade | treatment | - | - | - | - | - | yes | padfoot | lime mixed into the top of a clay subgrade in place | lime treated subgrade, lime stabilization, lime treatment, lime modified subgrade |
| cement stabilized subgrade | treatment | - | - | - | - | - | yes | padfoot | cement mixed into the top of the subgrade in place | cement treated subgrade, cement stabilization, soil cement, cement modified subgrade, full depth reclamation, fdr |
| flowable fill | poured | - | - | 1.55 | 1.55 | - | yes | none | poured from a ready-mix truck; self-levelling and self-compacting (about 115 lb/ft3) | clsm, controlled low strength material, controlled density fill, cdf, lean concrete slurry, unshrinkable fill, flowable, lean mix backfill |
| RCP | pipe | - | - | - | - | - | no | none | rigid: bedded, haunched to its springline (ASTM C1479) | reinforced concrete pipe, concrete pipe, concrete, cp, class iii rcp |
| VCP | pipe | - | - | - | - | - | no | none | rigid | vitrified clay pipe, clay pipe, clay |
| DIP | pipe | - | - | - | - | - | no | none | rigid | ductile iron pipe, ductile iron, di, dip class 52, cast iron |
| PVC | pipe | - | - | - | - | - | no | none | flexible: embedded to 12 in over its crown (ASTM D2321) | pvc pipe, polyvinyl chloride, c900, c905, sdr 35, sdr35, sdr 26 |
| HDPE | pipe | - | - | - | - | - | no | none | flexible | hdpe pipe, corrugated polyethylene, cpp, n-12, n12, polyethylene, pe, dual wall hdpe |
| PP | pipe | - | - | - | - | - | no | none | flexible | polypropylene, polypropylene pipe, sanitite, hp storm |
| CMP | pipe | - | - | - | - | - | no | none | flexible | corrugated metal pipe, corrugated steel pipe, csp, cmp pipe, aluminum pipe |
| steel pipe | pipe | - | - | - | - | - | no | none | flexible | steel, welded steel pipe |
| geogrid | fabric | - | - | - | - | - | no | none |  | biaxial geogrid, triaxial geogrid, grid, reinforcement grid |
| geotextile | fabric | - | - | - | - | - | no | none |  | filter fabric, fabric, geofabric, nonwoven geotextile, woven geotextile, separation fabric |

## From LandXML

`dirtlathe inspect job.xml` lists everything a LandXML file holds, part by part, and what `dirtlathe plan` does
with each (see `dirtlathe/landxml_data.py`). For materials:

- A **subgrade surface** under the design (named Datum, Subgrade, SG, Formation, Bottom; or marked `subgrade` by a
  grade model) gives the layers' extent and thickness. `--subgrade NAME` picks it when the name does not say.
- The **corridor's layers** (`DesignCrossSectSurf`: name, material, typical thickness; Civil 3D's Pave1, Base,
  SubBase) or a **grade model's** `ZoneMaterial` give the materials. LandXML's own material words map to the
  catalogue: pavement and paved to asphalt, concrete to concrete, stone and gravel to dense-graded aggregate,
  riprap to riprap, turf to topsoil, soil to site soil, metal, metal grate and timber to a structure by others.
  "composite" and "other" name no one material: they are reported for a person to name. Civil 3D's six standard
  shape codes map as Pave1 and Pave2 to asphalt, Base and SubBase to dense-graded aggregate, Curb and Sidewalk to
  concrete. Only the pavement structure is stacked over the subgrade; curbs, walks, medians and ditches stand
  beside it and are listed to confirm.
- A design-software **property** that names a material (a Civil 3D quantity takeoff, say) is read and mapped.
- The **cross sections' swell and shrink** factors (as factors or percent) become the site's `swell` and `shrink`.
- LandXML 2.0 **material tables** mark areas of a surface by material (by name or by texture); each becomes a zone
  with a typical section (above), marked CHECK.
- **Pipe networks** become `pipe` declarations: line from structure to structure, inverts, diameter (in the file's
  diameter unit) and material (RCP, PVC, HDPE, CMP ...; marked CHECK when the file gives none), and the No. 57 for
  their bedding and embedment is added to the order. A pipe without inverts is listed to declare by hand.

Layers come from the file where it gives their thickness (a subgrade surface, or the corridor's typical
thicknesses); elsewhere from a typical section marked `# CHECK` for a person to confirm.
