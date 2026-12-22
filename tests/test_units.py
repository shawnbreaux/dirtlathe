"""Edge cases for dirtlathe.units: conversion, dimensions, errors, formatting."""
from __future__ import annotations

import pytest

from dirtlathe.units import COMPOUND_DIMS, FT, Quantity, UnitError, length_unit_si, lookup

# ---------------------------------------------------------------------------
# lookup: known units, compound units, unknown, whitespace
# ---------------------------------------------------------------------------

class TestLookupKnownUnits:
    """All built-in units return their expected dimension and SI factor."""

    # Length — every one.
    @pytest.mark.parametrize("unit,dim,si", [
        ("mm", "length", 0.001),
        ("cm", "length", 0.01),
        ("m", "length", 1.0),
        ("in", "length", FT / 12),
        ("ft", "length", FT),
        ("usft", "length", 1200 / 3937),
        ("yd", "length", 3 * FT),
    ])
    def test_length_units(self, unit, dim, si):
        d, f = lookup(unit)
        assert d == dim
        assert f == pytest.approx(si)

    # Compound units — dimension and factor.
    @pytest.mark.parametrize("unit,dim,si", [
        ("in/h", "rate", (FT / 12) / 3600),
        ("yd3/h", "flow", ((3 * FT) ** 3) / 3600),
        ("kg/m3", "density", 1.0),
    ])
    def test_compound_units(self, unit, dim, si):
        d, f = lookup(unit)
        assert d == dim
        assert f == pytest.approx(si)

    # Case sensitivity: only lowercase works; mixed-case is an error.
    @pytest.mark.parametrize("bad", ["FT", "Ft", "Mm", "In", "YD3", "H"])
    def test_case_sensitivity(self, bad):
        with pytest.raises(UnitError):
            lookup(bad)

    # Whitespace: a leading or trailing space is not stripped; raises UnitError.
    @pytest.mark.parametrize("bad", [" ft", "ft ", " m ", " in/h"])
    def test_whitespace_is_not_stripped(self, bad):
        with pytest.raises(UnitError):
            lookup(bad)

    # Compound: split on "/" is greedy but only checks the first part;
    # a component that is itself compound (e.g. "in/yd3") falls through to
    # COMPOUND_DIMS which does not have ("length", "volume").
    def test_compound_unknown_dimension(self):
        # in / yd3 → length / volume = not in COMPOUND_DIMS → error
        with pytest.raises(UnitError):
            lookup("in/yd3")

    # Empty string is an unknown unit, not caught by UNITS.
    def test_empty_string_raises(self):
        with pytest.raises(UnitError):
            lookup("")


# ---------------------------------------------------------------------------
# Quantity.si: all dimensions, zero, negative, large values
# ---------------------------------------------------------------------------

class TestQuantitySi:
    """The .si property returns the correct SI value for every dimension."""

    @pytest.mark.parametrize("value,unit,expected", [
        (1, "mm", 0.001),
        (12, "in", 12 * FT / 12),
        (48, "ft", 48 * FT),
        (1, "usft", 1200 / 3937),
        (100, "%", 1.0),
        (50, "%", 0.5),
        (1, "kg", 1.0),
        (1, "tonne", 1000.0),
    ])
    def test_si_values(self, value, unit, expected):
        assert Quantity(value, unit).si == pytest.approx(expected)

    # Zero converts cleanly to 0.0 in SI.
    def test_zero_si(self):
        assert Quantity(0, "ft").si == 0.0

    # Negative values pass through the factor without sign change.
    def test_negative_si(self):
        assert Quantity(-10, "ft").si == pytest.approx(-3.048)


# ---------------------------------------------------------------------------
# Quantity.to: valid conversions, dimension mismatch, precision edges
# ---------------------------------------------------------------------------

class TestQuantityTo:
    """Convert between units of the same dimension; reject different ones."""

    # Valid round-trips.
    def test_length_roundtrip(self):
        q = Quantity(12, "in")
        assert q.to("ft") == pytest.approx(1)
        assert q.to("mm") == pytest.approx(304.8)

    def test_volume_roundtrip(self):
        q = Quantity(27, "ft3")
        assert q.to("yd3") == pytest.approx(1)
        assert q.to("m3") == pytest.approx((FT ** 3) * 27 / (1.0))

    def test_compound_conversion(self):
        q = Quantity(1, "in/h")   # rate ≈ 7.056e-3 m/s → to mm/s = (7.056e-6)/(0.001) = 0.007056
        assert q.to("mm/s") == pytest.approx(0.007056, rel=1e-4)

    # Dimension mismatch errors: length vs time, mass vs volume, etc.
    @pytest.mark.parametrize("from_unit,to_unit", [
        ("ft", "min"),        # length → time
        ("kg", "m3"),         # mass → volume (different dim)
        ("%", "mm"),          # ratio → length
        ("mph", "%"),         # speed → ratio
    ])
    def test_dimension_mismatch(self, from_unit, to_unit):
        with pytest.raises(UnitError):
            Quantity(1, from_unit).to(to_unit)

    # Case-sensitive dimension check: "FT" does not match "ft".
    def test_to_case_sensitivity(self):
        # "IN" (uppercase) is not a known unit — lookup fails inside .to().
        with pytest.raises(UnitError):
            Quantity(1, "ft").to("IN")
        # Valid case but dimension mismatch is caught.
        assert Quantity(10, "ft").to("in") == pytest.approx(120)


# ---------------------------------------------------------------------------
# Quantity.__str__: formatted output with and without tolerance
# ---------------------------------------------------------------------------

class TestQuantityStr:
    """__str__ returns the magnitude and unit as written."""

    def test_length(self):
        assert str(Quantity(8, "in")) == "8 in"

    def test_toleranced(self):
        q = Quantity(0.1, "ft", tol=True)
        assert str(q).startswith("±")

    def test_integer_magnitude(self):
        assert str(Quantity(100, "lb")) == "100 lb"

    def test_zero_magnitude(self):
        assert str(Quantity(0, "m")) == "0 m"


# ---------------------------------------------------------------------------
# Quantity.dim: all dimensions reachable
# ---------------------------------------------------------------------------

class TestQuantityDim:
    """The .dim property returns the correct physical dimension."""

    @pytest.mark.parametrize("unit,dim", [
        ("mm", "length"),
        ("ft2", "area"),
        ("yd3", "volume"),
        ("min", "time"),
        ("mph", "speed"),
        ("%", "ratio"),
        ("deg", "angle"),
        ("kg", "mass"),
    ])
    def test_dim(self, unit, dim):
        assert Quantity(1, unit).dim == dim

    # Compound dimensions.
    @pytest.mark.parametrize("unit,dim", [
        ("in/h", "rate"),
        ("yd3/h", "flow"),
        ("kg/m3", "density"),
    ])
    def test_compound_dim(self, unit, dim):
        assert Quantity(1, unit).dim == dim


# ---------------------------------------------------------------------------
# length_unit_si: dimension validation at runtime
# ---------------------------------------------------------------------------

class TestLengthUnitSi:
    """Reject non-length units; accept all length units."""

    @pytest.mark.parametrize("good_unit", ["mm", "cm", "m", "in", "ft", "usft", "yd"])
    def test_accepts_length_units(self, good_unit):
        f = length_unit_si(good_unit)
        assert isinstance(f, float)
        assert f > 0

    # Non-length units raise UnitError.
    @pytest.mark.parametrize("bad_unit", ["min", "mph", "kg", "yd3", "%", "deg", "ft2"])
    def test_rejects_non_length(self, bad_unit):
        with pytest.raises(UnitError):
            length_unit_si(bad_unit)


# ---------------------------------------------------------------------------
# COMPOUND_DIMS: completeness check
# ---------------------------------------------------------------------------

class TestCompoundDims:
    """Verify COMPOUND_DIMS matches the meaningful combinations."""

    def test_all_compound_dims_have_keys(self):
        for key in COMPOUND_DIMS:
            assert isinstance(key, tuple)
            assert len(key) == 2
            assert all(isinstance(k, str) for k in key)

    # The compound dimension lookup matches its key.
    def test_dimension_lookup_matches_key(self):
        expected = {"rate": ("length", "time"), "flow": ("volume", "time"),
                     "density": ("mass", "volume")}
        for dim, expected_keys in expected.items():
            assert COMPOUND_DIMS.get(expected_keys) == dim


# ---------------------------------------------------------------------------
# Edge cases: extreme values, special floats, zero-division risk
# ---------------------------------------------------------------------------

class TestEdgeCases:
    """Extreme and pathological inputs."""

    # Very large quantities (e.g. a massive earthwork volume in mm).
    def test_large_quantity_si(self):
        q = Quantity(1e12, "mm")
        assert q.si == pytest.approx(1e9)

    # Very small positive (sub-millimetre precision).
    def test_small_positive(self):
        q = Quantity(0.001, "mm")
        assert q.si == pytest.approx(1e-6)

    # Zero-to-zero round-trip in to(): 0 / factor is always 0.
    def test_zero_conversion(self):
        assert Quantity(0, "ft").to("in") == pytest.approx(0)

    # Negative quantities: the factor still applies with correct sign.
    def test_negative_quantity_si(self):
        q = Quantity(-100, "%")
        assert q.si == pytest.approx(-1.0)
