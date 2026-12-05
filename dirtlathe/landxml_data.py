"""Everything a LandXML file holds, read into plain data, and what dirtlathe makes of each part.

LandXML 1.2 (and 1.0, 1.1: tags are read without their namespace) has sixteen kinds of top-level content. `read`
gathers all of them, and `report` says, part by part, what the file holds and what `dirtlathe plan` does with it,
so that a project manager sees at once whether anything in the engineer's file was left out:

* **Surfaces** (TIN or grid) with their state (existing, proposed), breaklines, boundaries, contours and
  watersheds; **SurfVolumes**, the cut and fill the design software computed between two surfaces. A surface is
  classed as existing ground, design, or subgrade (the bottom of the stone and paving under the design) from its
  `state`, from the role a `GradeSurface` gives it, and from its name.
* **Alignments** with their profiles and cross sections. A corridor's design cross sections carry its layers
  (`DesignCrossSectSurf`: name, material and typical thickness), and `CrossSects` its swell and shrink factors.
* **GradeModel** surfaces and zones, with the material of each zone (`ZoneMaterial`).
* **Parcels**, **PlanFeatures** (feature lines), **PipeNetworks** (pipes with diameter, material and inverts;
  structures with rims, sumps and inverts), **CgPoints** and **Monuments** (control), **Survey** records,
  **Roadways**, **Units**, **CoordinateSystem**, **Project**, **Application**, and every `Feature`/`Property`
  pair design software adds of its own.

Anything else in the file is counted by tag, so nothing goes unmentioned.
"""
from __future__ import annotations

import re
from typing import Any

from .landxml import UNIT_OF_LINEAR, _local, _parse
from .materials import find

TOP = ("Units", "CoordinateSystem", "Project", "Application", "Alignments", "CgPoints", "Amendment", "GradeModel",
       "Monuments", "Parcels", "PlanFeatures", "PipeNetworks", "Roadways", "Surfaces", "Survey", "FeatureDictionary",
       "MaterialTable", "TextureImageTable", "SymbolTable", "ObjectTable")       # the last four: LandXML 2.0
# Words designers use in the names of surfaces under the design: the bottom of the stone and paving.
SUBGRADE_NAMES = re.compile(r"(^|[^a-z])(sub-?grade|datum|sg|subbase|formation|bottom|bot)([^a-z]|$)", re.I)
# Words in the names of corridor layers, top to bottom, and the material each stands for when it states none.
LAYER_WORDS = (("pave|asph|ashph|hma|wearing|surface course|binder|blacktop", "asphalt"),
               ("conc|pcc|slab|curb|gutter|sidewalk|walk", "concrete"), ("subbase|sub-base", "dense graded aggregate"),
               ("base|abc|gab|dga|aggregate|gravel|crush", "dense graded aggregate"),
               ("riprap|rip rap|rock", "riprap"), ("topsoil|turf|seed|sod|grass|lawn|landscap", "topsoil"))
# LandXML's own material words (zoneMaterialType, shoulderMaterialType) and what each is in dirtlathe's catalogue.
ZONE_MATERIALS = {"pavement-high-type": "asphalt", "pavement-intermediate-type": "asphalt",
                  "pavement-low-type": "asphalt", "paved": "asphalt", "concrete": "concrete", "soil": "site soil",
                  "stone": "dense graded aggregate", "gravel": "dense graded aggregate", "riprap": "riprap",
                  "turf": "topsoil", "metal": "structure by others", "metal grate": "structure by others",
                  "timber": "structure by others"}
# LandXML material words that name no one material: a mix of several, or anything else. Reported, not guessed.
UNNAMED = ("composite", "other")
MAX_LIST = 200          # items kept of any one list, so a huge file gives a readable report


def _f(v: str | None) -> float | None:
    """An attribute as a number, or None."""
    try:
        return float(v) if v not in (None, "") else None
    except ValueError:
        return None


def _kids(el, tag: str) -> list:
    """The direct and nested children of `el` with tag `tag` (namespace ignored)."""
    return [c for c in el.iter() if _local(c.tag) == tag]


def _pts(text: str | None, dims: int) -> list[tuple[float, ...]]:
    """A LandXML point list ("N E [Z] N E [Z] ...") as (x, y[, z]) tuples: LandXML writes northing first."""
    v = [float(t) for t in (text or "").replace(",", " ").split()]
    out = []
    for k in range(0, len(v) - dims + 1, dims):
        n, e = v[k], v[k + 1]
        out.append((e, n, *v[k + 2:k + dims]))
    return out


def _ring(el) -> list[tuple[float, ...]]:
    """The (x, y) points of a boundary or other element holding a 2D or 3D point list."""
    for p in el:
        if _local(p.tag) == "PntList2D":
            return _pts(p.text, 2)
        if _local(p.tag) == "PntList3D":
            return [q[:2] for q in _pts(p.text, 3)]
    return []


def _point(el) -> tuple[float, ...] | None:
    """A single point element (Start, End, Center, PI) as (x, y[, z])."""
    p = _pts(el.text, 3 if len((el.text or "").split()) >= 3 else 2)
    return p[0] if p else None


def material_of(*words: str | None) -> str | None:
    """The catalogue material a layer's or a zone's words stand for: the words themselves if the catalogue knows
    them, LandXML's own material words, or the usual words in a corridor layer's name (Pave1, Base, SubBase)."""
    if any(w and w.lower() in UNNAMED for w in words):
        return None
    for w in words:
        if not w:
            continue
        if w.lower() in ZONE_MATERIALS:
            return ZONE_MATERIALS[w.lower()]
        if (m := find(w)) is not None:
            return m.key
    for w in words:
        for pat, key in LAYER_WORDS:
            if w and re.search(pat, w, re.I):
                return key
    return None


def read(path: str) -> dict[str, Any]:
    """Read every part of a LandXML file into plain data (see the module's description). Lists are cut at
    `MAX_LIST` items; their full counts are kept."""
    root = _parse(path).getroot()
    ns = root.tag[1:].split("}")[0] if root.tag.startswith("{") else ""
    out: dict[str, Any] = {"file": path, "version": root.get("version") or ns.rsplit("-", 1)[-1] or None,
                           "date": root.get("date"), "units": {}, "crs": {}, "project": {}, "application": {},
                           "materials": {},
                           "surfaces": [], "volumes": [], "alignments": [], "grade_models": [], "parcels": [],
                           "plan_features": [], "pipe_networks": [], "points": 0, "monuments": 0, "surveys": [],
                           "roadways": [], "properties": {}, "other": {}, "counts": {}}
    for child in root:
        tag = _local(child.tag)
        out["counts"][tag] = out["counts"].get(tag, 0) + 1
        if tag not in TOP:
            out["other"][tag] = out["other"].get(tag, 0) + 1
    for el in _kids(root, "Metric") + _kids(root, "Imperial"):
        out["units"] = {"system": _local(el.tag), **el.attrib, "length": UNIT_OF_LINEAR.get(el.get("linearUnit", ""))}
        break
    for el in _kids(root, "CoordinateSystem")[:1]:
        out["crs"] = dict(el.attrib)
    for el in _kids(root, "Project")[:1]:
        out["project"] = dict(el.attrib)
    for el in _kids(root, "Application")[:1]:
        out["application"] = dict(el.attrib)
        if (a := _kids(el, "Author")):
            out["application"]["author"] = a[0].get("createdBy") or a[0].get("company")
    # LandXML 2.0: a table of materials (named, or known by their texture), which boundaries and faces refer to.
    for m in _kids(root, "Material"):
        words = (m.get("name"), m.get("layerName"), m.get("textureImageRef"))
        out["materials"][m.get("index") or str(len(out["materials"]) + 1)] = {
            "name": next((w for w in words if w), None), "dirtlathe": material_of(*words)}
    # A grade model (LandXML 2.0) says outright which surface is the subgrade and which the finished grade; that is
    # the surest source of a surface's role, so it is read first and wins below.
    grade_roles: dict[str, str] = {}
    for gm in _kids(root, "GradeModel"):
        g = {"name": gm.get("name"), "surfaces": []}
        for gs in _kids(gm, "GradeSurface"):
            zones = []
            for z in _kids(gs, "Zone"):
                mats = [{"material": zm.get("material"), "dirtlathe": material_of(zm.get("material")),
                         "from": _f(zm.get("staStart")), "to": _f(zm.get("staEnd"))} for zm in _kids(z, "ZoneMaterial")]
                zones.append({"name": z.get("name"), "category": z.get("category"), "width": _f(z.get("startWidth")),
                              "materials": mats})
            for ref in (gs.get("surfaceRefs") or gs.get("surfaceRef") or "").split():
                if gs.get("surfaceType"):
                    grade_roles[ref] = "subgrade" if gs.get("surfaceType") == "subgrade" else "design"
            g["surfaces"].append({"name": gs.get("name"), "type": gs.get("surfaceType"),
                                  "alignment": gs.get("alignmentRef"), "zones": zones})
        out["grade_models"].append(g)
    for s in _kids(root, "Surface"):
        d = (_kids(s, "Definition") or [None])[0]
        name = s.get("name") or ""
        state = s.get("state")
        # A surface's role, from the surest evidence to the weakest: the grade model; then its name (Civil 3D users
        # name a subgrade "Datum" or "Subgrade", and no `state` value says so); then LandXML's own `state`.
        role = grade_roles.get(name) or ("subgrade" if SUBGRADE_NAMES.search(name) else "existing"
                                         if state == "existing" else "design" if state == "proposed" else None)
        out["surfaces"].append({
            "name": name, "desc": s.get("desc"), "state": state, "role": role,
            "type": d.get("surfType") if d is not None else None,
            "points": len(_kids(d, "P")) if d is not None else 0, "faces": len(_kids(d, "F")) if d is not None else 0,
            "area": _f(d.get("area2DSurf")) if d is not None else None,
            "elev": [_f(d.get("elevMin")), _f(d.get("elevMax"))] if d is not None else [None, None],
            "breaklines": len(_kids(s, "Breakline")), "contours": len(_kids(s, "Contour")),
            "watersheds": len(_kids(s, "Watershed")),
            "boundaries": [{"name": b.get("name"), "type": b.get("bndType"),
                            "material": out["materials"].get(b.get("m") or "", {}).get("dirtlathe"),
                            "points": _ring(b)} for b in _kids(s, "Boundary")]})
    for v in _kids(root, "SurfVolume"):
        out["volumes"].append({"name": v.get("name"), "base": v.get("surfBase"), "compare": v.get("surfCompare"),
                               "cut": _f(v.get("volCut")), "fill": _f(v.get("volFill")),
                               "total": _f(v.get("volTotal"))})
    for a in _kids(root, "Alignment"):
        al: dict[str, Any] = {"name": a.get("name"), "length": _f(a.get("length")), "start": _f(a.get("staStart")),
                              "profiles": [p.get("name") for p in _kids(a, "Profile")], "sections": 0,
                              "swell": None, "shrink": None, "layers": [], "line": []}
        for g in _kids(a, "CoordGeom")[:1]:
            for seg in g:
                for p in seg:
                    if _local(p.tag) in ("Start", "End", "PI") and (pt := _point(p)) and pt[:2] not in al["line"]:
                        al["line"].append(pt[:2])
        for cs in _kids(a, "CrossSects"):
            al["swell"] = al["swell"] or _f(cs.get("swellFactor"))
            al["shrink"] = al["shrink"] or _f(cs.get("shrinkFactor"))
            al["sections"] += len(_kids(cs, "CrossSect"))
        seen: set[tuple] = set()
        for ds in _kids(a, "DesignCrossSectSurf"):
            key = (ds.get("name"), ds.get("material"), ds.get("typicalThickness"))
            if key in seen:
                continue
            seen.add(key)
            al["layers"].append({"name": ds.get("name"), "material": ds.get("material"),
                                 "thickness": _f(ds.get("typicalThickness")), "closed": ds.get("closedArea"),
                                 "dirtlathe": material_of(ds.get("material"), ds.get("name"), ds.get("desc"))})
        out["alignments"].append(al)
    for p in _kids(root, "Parcel")[:MAX_LIST]:
        ring = []
        for g in _kids(p, "CoordGeom")[:1]:
            for seg in g:
                for q in seg:
                    if _local(q.tag) in ("Start", "End") and (pt := _point(q)) and pt[:2] not in ring:
                        ring.append(pt[:2])
        out["parcels"].append({"name": p.get("name"), "area": _f(p.get("area")), "class": p.get("class"),
                               "use": p.get("useOfParcel") or p.get("parcelType"), "state": p.get("state"),
                               "desc": p.get("desc"), "ring": ring})
    out["parcel_count"] = len(_kids(root, "Parcel"))
    for f in _kids(root, "PlanFeature")[:MAX_LIST]:
        out["plan_features"].append({"name": f.get("name"), "desc": f.get("desc")})
    out["plan_feature_count"] = len(_kids(root, "PlanFeature"))
    for net in _kids(root, "PipeNetwork"):
        structs: dict[str, Any] = {}
        for s in _kids(net, "Struct"):
            c = next((_point(q) for q in s if _local(q.tag) == "Center"), None)
            structs[s.get("name") or ""] = {"name": s.get("name"), "rim": _f(s.get("elevRim")),
                                            "sump": _f(s.get("elevSump")), "at": c,
                                            "inverts": {i.get("refPipe"): _f(i.get("elev"))
                                                        for i in _kids(s, "Invert")}}
        pipes = []
        for p in _kids(net, "Pipe"):
            shape = next((q for q in p if _local(q.tag) in ("CircPipe", "RectPipe", "EggPipe", "ElliPipe",
                                                            "Channel")), None)
            s0, s1 = structs.get(p.get("refStart") or ""), structs.get(p.get("refEnd") or "")
            pipes.append({"name": p.get("name"), "from": p.get("refStart"), "to": p.get("refEnd"),
                          "length": _f(p.get("length")), "slope": _f(p.get("slope")),
                          "shape": _local(shape.tag) if shape is not None else None,
                          "diameter": _f(shape.get("diameter")) if shape is not None else None,
                          "width": _f(shape.get("width")) if shape is not None else None,
                          "material": shape.get("material") if shape is not None else None,
                          "invert_start": s0["inverts"].get(p.get("name")) if s0 else None,
                          "invert_end": s1["inverts"].get(p.get("name")) if s1 else None,
                          "line": [x["at"][:2] for x in (s0, s1) if x and x["at"]]})
        out["pipe_networks"].append({"name": net.get("name"), "type": net.get("pipeNetType"),
                                     "pipes": pipes[:MAX_LIST], "pipe_count": len(pipes),
                                     "structs": list(structs.values())[:MAX_LIST], "struct_count": len(structs)})
    out["points"] = len(_kids(root, "CgPoint"))
    out["monuments"] = len(_kids(root, "Monument"))
    out["surveys"] = [{"date": s.get("date"), "desc": s.get("desc")} for s in _kids(root, "Survey")]
    out["roadways"] = [{"name": r.get("name"), "alignments": r.get("alignmentRefs"), "surfaces": r.get("surfaceRefs")}
                       for r in _kids(root, "Roadway")]
    for p in _kids(root, "Property"):
        if len(out["properties"]) >= MAX_LIST:
            break
        if p.get("label"):
            out["properties"].setdefault(p.get("label"), p.get("value"))
    # Design software's own properties that name a material (Civil 3D quantity takeoff, OpenRoads features).
    out["property_materials"] = {v: material_of(v) for k, v in out["properties"].items()
                                 if v and re.search(r"material", k, re.I)}
    return out


# Corridor shapes that are not part of the pavement over the subgrade but stand beside it (Civil 3D's Curb and
# Sidewalk shape codes): listed, not stacked.
BESIDE = re.compile(r"curb|gutter|sidewalk|walk|barrier|median|ditch|daylight|shoulder", re.I)


# Where each kind of material lies in a pavement, top first, whatever order the file lists its shapes in.
_DEPTH = {"others": 0, "riprap": 1, "aggregate": 2, "topsoil": 3, "soil": 4, "treatment": 5}


def _depth(ly: dict[str, Any]) -> tuple:
    """A corridor layer's place from the top: by its material's kind, then a sub-base under a base, then by name
    (Pave1 over Pave2)."""
    m = find(ly["dirtlathe"] or "")
    name = (ly["name"] or "").lower()
    return (_DEPTH.get(m.kind if m else "", 9), "sub" in name, name)


def layers(info: dict[str, Any]) -> list[dict[str, Any]]:
    """The layers the file states for its design, top to bottom, with the catalogue material and thickness of
    each (thickness in the file's length unit, or None): from corridor cross sections (the pavement structure:
    Pave1, Pave2, Base, SubBase; not the curbs and walks beside it), else from grade model zones. Layers the file
    names more than once (one per side of a road) are given once."""
    out: list[dict[str, Any]] = []
    seen: set[tuple] = set()
    for al in info["alignments"]:
        for ly in sorted(al["layers"], key=_depth):
            if BESIDE.search(ly["name"] or ""):
                continue
            key = (ly["name"], ly["dirtlathe"], ly["thickness"])
            if ly["dirtlathe"] and key not in seen:
                seen.add(key)
                out.append({"name": ly["name"], "material": ly["dirtlathe"], "thickness": ly["thickness"],
                            "from": f"alignment {al['name']}"})
    if out:
        return out
    for gm in info["grade_models"]:
        for gs in gm["surfaces"]:
            for z in gs["zones"]:
                for m in z["materials"]:
                    key = (None, m["dirtlathe"], None)
                    if m["dirtlathe"] and key not in seen:
                        seen.add(key)
                        out.append({"name": z["name"], "material": m["dirtlathe"], "thickness": None,
                                    "from": f"grade model {gm['name']}"})
    return out


def _tally(items) -> dict[str, int]:
    """How many times each item occurs, in order of first appearance."""
    out: dict[str, int] = {}
    for i in items:
        out[i] = out.get(i, 0) + 1
    return out


def report(info: dict[str, Any]) -> list[str]:
    """The file's contents in plain lines, part by part, each with what `dirtlathe plan` does with it."""
    u = info["units"].get("length") or "?"
    lines = [f"{info['file']}: LandXML {info['version'] or '?'}"
             + (f", from {info['application'].get('manufacturer', '')} {info['application'].get('name', '')} "
                f"{info['application'].get('version', '')}".rstrip() if info["application"] else ""),
             f"  units: {info['units'].get('linearUnit', '?')} ({u}); area {info['units'].get('areaUnit', '?')}, "
             f"volume {info['units'].get('volumeUnit', '?')}  -> the site's units",
             "  coordinate system: " + (f"EPSG:{info['crs']['epsgCode']}" if info["crs"].get("epsgCode") else
                                        info["crs"].get("name") or info["crs"].get("desc") or "none stated")
             + "  -> the site's crs"]
    if info["project"]:
        lines.append(f"  project: {info['project'].get('name')}" + (f" ({info['project']['desc']})"
                                                                     if info["project"].get("desc") else ""))
    use = {"existing": "the existing ground", "design": "the design", "subgrade": "the subgrade under the layers"}
    lines.append(f"  surfaces: {len(info['surfaces'])}")
    for s in info["surfaces"]:
        lines.append(f"    {s['name']!r}: {s['type'] or '?'}, {s['points']} points, {s['faces']} faces"
                     + (f", state {s['state']}" if s["state"] else "")
                     + (f", {s['breaklines']} breaklines" if s["breaklines"] else "")
                     + (", boundaries " + ", ".join(f"{k} ({v})" for k, v in _tally(
                         f"{b['type'] or '?'}" + (f" of {b['material']}" if b["material"] else "")
                         for b in s["boundaries"]).items()) if s["boundaries"] else "")
                     + f"  -> {use.get(s['role'] or '', 'chosen by name, or with --design/--existing')}")
    if info["materials"]:
        lines.append("  materials: " + ", ".join(f"{m['name']} -> {m['dirtlathe'] or '?'}"
                                                  for m in info["materials"].values())
                     + "  -> areas of a known material are listed in the program as zones to confirm")
    for v in info["volumes"]:
        lines.append(f"  volume {v['name']!r}: cut {v['cut']}, fill {v['fill']} ({v['base']} to {v['compare']})"
                     "  -> compared with dirtlathe's own count")
    for al in info["alignments"]:
        lines.append(f"  alignment {al['name']!r}: {al['length']} {u}, profiles {al['profiles'] or 'none'}, "
                     f"{al['sections']} cross sections"
                     + (f", swell {al['swell']}" if al["swell"] else "") + (f", shrink {al['shrink']}" if al["shrink"]
                                                                            else "")
                     + "  -> swell and shrink set the site's soil factors" * bool(al["swell"] or al["shrink"]))
        for ly in al["layers"]:
            lines.append(f"    layer {ly['name']!r}: material {ly['material'] or '-'}, thickness {ly['thickness']}"
                         f"  -> {ly['dirtlathe'] or 'not recognised: name it in the program'}")
    for gm in info["grade_models"]:
        for gs in gm["surfaces"]:
            for z in gs["zones"]:
                mats = ", ".join(f"{m['material']} -> {m['dirtlathe'] or '?'}" for m in z["materials"])
                lines.append(f"  grade zone {z['name']!r} ({z['category'] or '?'}): {mats or 'no material'}")
    if info["parcels"]:
        lines.append(f"  parcels: {info['parcel_count']}  -> listed in the program as candidate zones")
        lines += [f"    {p['name']!r}: area {p['area']}" + (f", {p['use']}" if p["use"] else "")
                  for p in info["parcels"][:20]]
    for net in info["pipe_networks"]:
        lines.append(f"  pipe network {net['name']!r} ({net['type'] or '?'}): {net['pipe_count']} pipes, "
                     f"{net['struct_count']} structures  -> each pipe's trench listed in the program to confirm")
    if info["plan_feature_count"]:
        lines.append(f"  feature lines: {info['plan_feature_count']}  -> not used (the surfaces already hold them)")
    if info["points"] or info["monuments"]:
        lines.append(f"  points: {info['points']} COGO points, {info['monuments']} monuments  -> not used (control "
                     "for the surveyors' and the probes' set-up)")
    for r in info["roadways"]:
        lines.append(f"  roadway {r['name']!r}: alignments {r['alignments']}, surfaces {r['surfaces']}")
    if info["surveys"]:
        lines.append(f"  survey records: {len(info['surveys'])}  -> not used")
    if info["properties"]:
        lines.append(f"  design software properties: {len(info['properties'])} (e.g. "
                     + ", ".join(f"{k}={v}" for k, v in list(info["properties"].items())[:4]) + ")")
    for v, key in info.get("property_materials", {}).items():
        lines.append(f"  material property {v!r} -> {key or 'not recognised: name it in the program'}")
    if info["other"]:
        lines.append("  other elements: " + ", ".join(f"{k} ({v})" for k, v in info["other"].items()))
    return lines
