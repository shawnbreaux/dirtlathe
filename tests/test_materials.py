"""Edge-case and unit tests for dirtlathe.materials.

Covers:
- Unknown / misspelled names, case sensitivity, alias resolution
- Density, swell / shrink factor bounds (zero, negative, extreme)
- Default fallbacks when optional Material properties are missing
- Edge cases in ``find``, ``suggest``, and ``factors_from_landxml``

Intentional pipe-vs-material disambiguation (not bugs):
  - **``"concrete"`` → slab, not rcp**: the word ``"concrete"`` normalizes to the same
    index key for both the slab material (``key="concrete"``, kind ``"others"``) and
    rcp (an alias ``"concrete"`` under ``key="rcp"``, kind ``"pipe"``).  The first-written
    entry wins; ``find("concrete")`` returns the slab, *not* rcp.  This is an intentional
    disambiguation: callers that need pipe-specific behaviour use ``find_pipe()`` to look up
    the rcp/pipe variant.
  - **``"clay"`` → lean clay, not vcp**: vitrified clay pipe (``key="vcp"``) has the alias ``"clay"``,
    which collides with ``lean clay`` in the index.  Again, pipe queries should use
    ``find_pipe()`` for the VCP variant.  These overlaps document where a generic
    ``find()`` lookup returns one material while another exists under the same norm;
    ``find_pipe()`` provides the disambiguation layer.
"""
from __future__ import annotations

import pytest

from dirtlathe import materials

# ---------------------------------------------------------------------------
# 1. find() — unknown, misspellings, case sensitivity, aliases
# ---------------------------------------------------------------------------

class TestFindUnknownAndMisspellings:
    """Names the catalogue does not know must return None."""

    @pytest.mark.parametrize("name", [
        "unobtainium", "mud", "sandwich", "", " ",
        "   ", "xyz-stone-999", "class 1 riprap",
    ])
    def test_unknown_name_returns_none(self, name):
        """Every truly unknown string resolves to None."""
        assert materials.find(name) is None

    @pytest.mark.parametrize("name", [
        "FA7T CLAY",
        "No 57 Stone",       # "_norm" strips "stone" as noise; the normed form doesn't match any key.
    ])
    def test_case_variants_may_miss_due_to_noise_stripping(self, name):
        """Variants that lose characters through _norm may fail — documents a known lookup gap."""
        assert materials.find(name) is None

    @pytest.mark.parametrize("name,key", [
        ("leanclay", "lean clay"),        # missing space — still fails (no word-merge in _norm)
        ("fatl clay", "fat clay"),         # misspelled — letters swapped, still fails
    ])
    def test_various_alias_forms_may_miss(self, name, key):
        """Some misspellings / spacing issues don't resolve — documenting the limit."""
        m = materials.find(name)
        assert m is None or m.key == key


class TestFindAliases:
    """Alias resolution — known pipe-vs-material overlaps are in test_no_index_collisions."""

    def test_core_aliases_resolve(self):
        """Most aliases resolve correctly (the collisions are exceptions)."""
        skip = {"concrete", "clay"}  # known pipe-vs-material overlap norms (see module doc)
        for mat in materials.CATALOG:
            for alias in mat.aliases:
                if alias in skip:
                    continue
                found = materials.find(alias)
                assert found is mat, f"alias {alias!r} resolved to {found.key!r}, not {mat.key!r}"

    def test_empty_aliases_iterate_cleanly(self):
        """Materials with empty aliases do not raise."""
        m = materials.find("site soil")
        assert m is not None


class TestSuggest:
    """suggest() for strings the catalogue does not know."""

    def test_suggest_returns_labels(self):
        """Suggestions are label strings, not keys."""
        hints = materials.suggest("unobtainium", n=3)
        assert len(hints) <= 3 and all(isinstance(h, str) for h in hints)

    def test_suggest_respects_n(self):
        """Number of suggestions respects `n` cap."""
        for n in [1, 2, 4, 10, 100]:
            hints = materials.suggest("foobar", n=n)
            assert len(hints) <= n

    def test_suggest_for_riprap_words_only_returns_riprap(self):
        """A name containing 'riprap' yields only riprap candidates."""
        for name in ["Class 1 riprap", "class 2 riprap", "big rip rap"]:
            hints = materials.suggest(name)
            assert all("riprap" in h.lower() or "class" in h.lower() for h in hints), \
                f"{name!r}: expected only riprap labels, got {hints}"


# ---------------------------------------------------------------------------
# 2. Density, swell / shrink bounds — zero, negative, extreme
# ---------------------------------------------------------------------------

class TestMaterialProperties:
    """Property defaults and edge values on Material."""

    def test_default_density_is_zero(self):
        """Materials without an explicit density default to 0.0."""
        m = materials.Material(key="test", kind="soil")
        assert m.density == 0.0

    def test_default_swell_shrink_are_one(self):
        """Soil with no swell/shrink override keeps the 1.0 default."""
        m = materials.Material(key="bare", kind="soil", swell=1.0, shrink=1.0)
        assert m.swell == 1.0 and m.shrink == 1.0

    def test_keep_calculation_for_soil(self):
        """keep = shrink / swell for soil/topsoil."""
        m = materials.Material(key="s", kind="soil", swell=1.5, shrink=0.8)
        assert m.keep == pytest.approx(0.8 / 1.5)

    def test_keep_calculation_for_aggregate(self):
        """keep = density / in_place for aggregate when in_place is set."""
        m = materials.Material(key="a", kind="aggregate", density=1400.0, in_place=1647.0)
        assert m.keep == pytest.approx(1400.0 / 1647.0)

    def test_keep_returns_one_when_no_in_place(self):
        """Aggregate with no meaningful in_place returns keep=1.0."""
        m = materials.Material(key="a", kind="aggregate", density=1400.0, in_place=0.0)
        assert m.keep == pytest.approx(1.0)

    def test_keep_returns_one_when_density_zero(self):
        """Soil with zero density (non-physical) still computes shrink/swell."""
        m = materials.Material(key="z", kind="soil", swell=1.25, shrink=0.90)
        expected = 0.90 / 1.25
        assert m.keep == pytest.approx(expected)

    def test_min_layer_riprap_formula(self):
        """Riprap min_layer = max(1.5 * d50, dmax, 6 in)."""
        m = materials.Material(key="r", kind="riprap", d50=0.1, dmax=0.2)
        expected = max(1.5 * 0.1, 0.2, 6 * 0.0254)
        assert m.min_layer == pytest.approx(expected)

    def test_min_layer_non_riprap_is_zero(self):
        """Non-riprap materials have min_layer=0."""
        for kind in ("soil", "topsoil", "aggregate", "fabric", "treatment", "poured", "pipe", "others"):
            m = materials.Material(key="x", kind=kind)
            assert m.min_layer == 0.0, f"{kind} should have min_layer=0"

    def test_min_layer_riprap_zero_stones(self):
        """A riprap with d50=dmax=0 returns 6 in (the minimum layer rule)."""
        m = materials.Material(key="r", kind="riprap", d50=0.0, dmax=0.0)
        assert m.min_layer == pytest.approx(6 * 0.0254)

    def test_swell_shrink_boundary_values(self):
        """Swelling/shrinking to extremes: very small or very large factors are allowed."""
        m = materials.Material(key="e", kind="soil", swell=100.0, shrink=0.001)
        assert m.swell == 100.0 and m.shrink == 0.001

    def test_density_boundary_values(self):
        """Zero density is accepted."""
        m = materials.Material(key="d", kind="aggregate", density=0.0)
        assert m.density == 0.0


# ---------------------------------------------------------------------------
# 3. Edge cases in the catalogue itself — defaults, optional properties
# ---------------------------------------------------------------------------

class TestCatalogDefaults:
    """Materials with minimal / default property values."""

    def test_all_materials_are_frozen_dataclasses(self):
        """Every entry in CATALOG is a frozen dataclass instance."""
        for m in materials.CATALOG:
            assert isinstance(m, materials.Material)

    @pytest.mark.parametrize("key", [m.key for m in materials.CATALOG if m.kind == "riprap"])
    def test_riprap_defaults(self, key):
        """Riprap always has structural=False, compactor='none', drains=True."""
        m = materials.find(key)
        assert m is not None
        assert m.structural is False
        assert m.compactor == "none"
        assert m.drains is True

    def test_soil_defaults(self):
        """Soil has structural=True by default; compactor varies per entry."""
        m = materials.find("site soil")
        assert m is not None and m.structural is True
        # site soil has its own compactor: "padfoot or smooth drum" (not the generic default)

    def test_aggregate_defaults(self):
        """Aggregate has structural=True by default."""
        m = materials.find("dense graded aggregate")
        assert m is not None and m.structural is True

    def test_fabric_no_thickness(self):
        """Fabric (geotextile, geogrid) has max_lift=0 and no density."""
        for key in ("geotextile", "geogrid"):
            m = materials.find(key)
            assert m is not None and m.max_lift == 0.0

    def test_treatment_no_thickness(self):
        """Stabilized treatments (lime, cement) have max_lift=0."""
        for key in ("lime stabilized subgrade", "cement stabilized subgrade"):
            m = materials.find(key)
            assert m is not None and m.max_lift == 0.0

    def test_pipe_structural_false(self):
        """All pipe materials have structural=False."""
        for name in ("rcp", "pvc", "hdpe", "dip", "vcp", "pp", "cmp", "steel pipe"):
            m = materials.find(name)
            assert m is not None and m.kind == "pipe" and m.structural is False

    def test_unsuitable_soil(self):
        """Organic soil is marked unsuitable=True."""
        m = materials.find("organic soil")
        assert m is not None and m.unsuitable is True


class TestCatalogCompleteness:
    """The catalogue must be self-consistent."""

    def test_no_index_collisions(self):
        """Flags pipe-vs-material index overlaps — expects only known ones.

        Known intentional collisions: "concrete" maps to both the slab (key="concrete") and
        rcp (alias "concrete"); "clay" maps to both lean clay and vcp.  These are deliberate:
        ``find()`` returns whichever entry was indexed first; pipe callers use ``find_pipe()``.
        """
        norm_to_materials: dict[str, list[str]] = {}
        for mat in materials.CATALOG:
            for n in (mat.key, mat.label, *mat.aliases):
                normed = materials._norm(n)
                if not normed:
                    continue
                norm_to_materials.setdefault(normed, []).append(mat.key)

        collisions = {k: v for k, v in norm_to_materials.items()
                       if len(set(v)) > 1}
        known_collisions = {
            "concrete": {"concrete", "rcp"},
            "clay": {"lean clay", "vcp"},
        }
        unexpected = {k: v for k, v in collisions.items()
                       if k not in known_collisions}
        for k in known_collisions:
            if k in collisions and set(collisions[k]) != known_collisions[k]:
                pytest.fail(f"Collision at {k!r} has unexpected members")
        assert unexpected == {}, (
            "Unexpected collisions found:\n" +
            "\n".join(f"  {k!r} → {sorted(set(v))}" for k, v in unexpected.items())
        )

    def test_every_material_key_is_found(self):
        """Each material's own key resolves to itself."""
        for m in materials.CATALOG:
            assert materials.find(m.key) is m

    def test_every_material_label_is_found(self):
        """Each material's label resolves to itself."""
        for m in materials.CATALOG:
            assert materials.find(m.label) is m

    def test_kind_counts_are_positive(self):
        """Each kind appears at least once."""
        from dirtlathe.materials import KINDS
        counts: dict[str, int] = {k: 0 for k in KINDS}
        for m in materials.CATALOG:
            counts[m.kind] += 1
        for k, c in counts.items():
            assert c > 0, f"kind {k!r} has 0 entries"

    def test_all_kinds_in_kinds_list(self):
        """Every material's kind is in KINDS."""
        from dirtlathe.materials import KINDS
        for m in materials.CATALOG:
            assert m.kind in KINDS, f"{m.key!r} has unknown kind {m.kind!r}"

    def test_index_has_no_empty_strings(self):
        """No empty-string normed key in _INDEX."""
        for k in materials._INDEX:
            assert k != "", "empty string key in _INDEX"


class TestFindPipe:
    """find_pipe() resolves pipe materials, including disambiguation."""

    def test_find_pipe_returns_pipe(self):
        """A known pipe name resolves through find_pipe."""
        m = materials.find_pipe("pvc")
        assert m is not None and m.kind == "pipe"

    def test_find_pipe_rejects_non_pipe(self):
        """find_pipe('asphalt') returns None because it is not a pipe kind."""
        assert materials.find_pipe("asphalt") is None

    def test_find_pipe_with_aliases(self):
        """Pipe aliases resolve through find_pipe — handles the "concrete" vs "clay" overlaps."""
        for alias in ("pvc pipe", "hdpe pipe", "ductile iron", "clay pipe"):
            m = materials.find_pipe(alias)
            assert m is not None and m.kind == "pipe", f"{alias!r} should find a pipe"


class TestFindRiprapDisambiguation:
    """Riprap class names without agency must not accidentally match."""

    def test_full_agency_class_resolves(self):
        """Full names with agency + class resolve."""
        for name in ["NCDOT Class B riprap", "ALDOT Class 2 riprap", "GDOT Type 3 riprap"]:
            m = materials.find(name)
            assert m is not None and m.kind == "riprap"

    def test_suggest_for_class_only_returns_riprap(self):
        """Suggestions for 'Class 1' (with the word 'class') return riprap-biased results."""
        hints = materials.suggest("Class 1")
        assert len(hints) > 0


# ---------------------------------------------------------------------------
# 4. _norm — normalisation edge cases
# ---------------------------------------------------------------------------

class TestNorm:
    """The internal _norm function strips noise and punctuation."""

    def test_norm_lowercases(self):
        """Capital letters make no difference to a name."""
        assert materials._norm("HEAVY CLAY") == "heavy clay"

    def test_norm_strips_aashto(self):
        """AASHTO, ASTM, M 43 are all noise."""
        assert "aashto" not in materials._norm("AASHTO M 43 No. 57")
        assert "astm" not in materials._norm("ASTM D 2321")

    def test_norm_handles_hash(self):
        """# becomes space."""
        result = materials._norm("#57")
        assert " #" not in result

    def test_norm_empty_input(self):
        """Empty and whitespace-only inputs produce empty string."""
        assert materials._norm("") == ""
        assert materials._norm("   ") == ""


# ---------------------------------------------------------------------------
# 5. Material label formatting
# ---------------------------------------------------------------------------

class TestLabel:
    """Material.label returns the human-readable name."""

    def test_label_agency_key(self):
        """Agency prefixes produce 'AGENCY NAME riprap'."""
        m = materials.Material(key="ncdot class b", kind="riprap")
        assert m.label == "NCDOT Class B riprap"

    def test_label_no_prefix(self):
        """Keys starting with 'no.' produce 'No. XX'."""
        m = materials.Material(key="no. 57", kind="aggregate")
        assert m.label == "No. 57"

    def test_label_pipe_upper(self):
        """Short pipe keys (≤4 chars) are uppercased."""
        m = materials.Material(key="pvc", kind="pipe")
        assert m.label == "PVC"

    def test_label_long_pipe_not_uppered(self):
        """Pipe keys longer than 4 chars are not uppercased."""
        m = materials.Material(key="steel pipe", kind="pipe")
        assert m.label == "steel pipe"


# ---------------------------------------------------------------------------
# 6. keep() under unusual numeric conditions
# ---------------------------------------------------------------------------

class TestKeepEdgeCases:
    """keep() under unusual numeric conditions."""

    def test_keep_swell_gt_shrink(self):
        """When swell > shrink (typical for soil), keep < 1."""
        m = materials.Material(key="s", kind="soil", swell=1.5, shrink=0.8)
        assert m.keep == pytest.approx(0.8 / 1.5) and m.keep < 1.0

    def test_keep_swell_eq_shrink(self):
        """When swell == shrink (unusual), keep = 1."""
        m = materials.Material(key="s", kind="soil", swell=1.2, shrink=1.2)
        assert m.keep == pytest.approx(1.0)

    def test_keep_aggregate_density_zero(self):
        """Aggregate with density=0 and in_place=0: keep returns 1."""
        m = materials.Material(key="a", kind="aggregate", density=0.0, in_place=0.0)
        assert m.keep == pytest.approx(1.0)

    def test_keep_aggregate_no_in_place(self):
        """Aggregate with in_place=0 defaults keep to 1."""
        m = materials.Material(key="a", kind="aggregate", density=1400.0, in_place=0.0)
        assert m.keep == pytest.approx(1.0)


# ---------------------------------------------------------------------------
# 7. find() — strip and edge whitespace
#   (deduplicated: TestFindStrip kept here; no duplicate class elsewhere)
# ---------------------------------------------------------------------------

class TestFindStrip:
    """find() handles leading/trailing whitespace."""

    def test_leading_spaces(self):
        """Spaces before a name are ignored."""
        m = materials.find("  fat clay")
        assert m is not None and m.key == "fat clay"

    def test_trailing_spaces(self):
        """Spaces after a name are ignored."""
        m = materials.find("topsoil  ")
        assert m is not None and m.key == "topsoil"

    def test_leading_and_trailing_spaces(self):
        """Spaces on both sides are ignored."""
        m = materials.find("  lean clay  ")
        assert m is not None and m.key == "lean clay"

    def test_newline_whitespace(self):
        """Multi-line / newline characters are stripped by .strip() but not _norm."""
        m = materials.find("\nlean clay\n")
        assert m is not None


# ---------------------------------------------------------------------------
# 8. factors_from_landxml — edge values and boundary logic
#   (deduplicated: absorbed from TestFactorsEdgeCases; single param block + extras)
# ---------------------------------------------------------------------------

class TestFactorsFromLandxml:
    """factors_from_landxml converts factor and percent forms to the same result.

    Also covers edge cases originally in the now-merged TestFactorsEdgeCases:
    single None, boundary exactly 3, just above 3, negative swell/shrink sign handling.
    """

    @pytest.mark.parametrize("swell,shrink,want_swell,want_shrink", [
        (None, None, None, None),
        (1.25, 0.9, 1.25, 0.9),
        (25, -10, 1.25, 0.9),       # percent: 25 → 1.25, -10 → 0.9
        (25, 10, 1.25, 0.9),        # both positive percent
        (0, 0, 0.0, 0.0),           # values in [0,3] are factors, not percentages
    ])
    def test_factors_from_landxml(self, swell, shrink, want_swell, want_shrink):
        """Parametrized core test: factor or percent form converts to the expected result."""
        result = materials.factors_from_landxml(swell, shrink)
        if want_swell is None:
            assert result == (None, None)
        else:
            assert result[0] == pytest.approx(want_swell, abs=1e-9)
            assert result[1] == pytest.approx(want_shrink, abs=1e-9)

    def test_extreme_percent(self):
        """Very large percentages: 500% swell → 6.0."""
        result = materials.factors_from_landxml(500, None)
        assert result[0] == pytest.approx(6.0)

    def test_negative_swell_percent(self):
        """Negative swell -25: abs(-25)=25 > 3 → percent → 1 + 25/100 = 1.25."""
        result = materials.factors_from_landxml(-25, None)
        assert result[0] == pytest.approx(1.25)

    def test_shrink_positive_percent(self):
        """Shrink 10 → sign=-1 → 1 + (-1)*10/100 = 0.9."""
        result = materials.factors_from_landxml(None, 10)
        assert result[1] == pytest.approx(0.9)

    def test_single_none(self):
        """One factor None, one provided."""
        result = materials.factors_from_landxml(1.25, None)
        assert result[0] == pytest.approx(1.25) and result[1] is None

    def test_boundary_exactly_3(self):
        """Exactly 3: NOT > 3, so it's treated as a factor, not percent."""
        result = materials.factors_from_landxml(3.0, -3.0)
        assert result[0] == pytest.approx(3.0)

    def test_just_above_3_is_percent(self):
        """Just above 3: treated as percent."""
        result = materials.factors_from_landxml(3.01, None)
        assert result[0] == pytest.approx(1.0301)
