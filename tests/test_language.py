"""Lexer, parser, checker and evaluator."""
import numpy as np
import pytest
from conftest import EXAMPLE, MINI, errors
from hypothesis import given, settings
from hypothesis import strategies as st

from dirtlathe import ast as A
from dirtlathe.checker import check
from dirtlathe.compiler import explain, manifest
from dirtlathe.evaluate import Stat
from dirtlathe.lexer import DirtlatheSyntaxError, tokenize
from dirtlathe.parser import parse
from dirtlathe.units import Quantity, UnitError, lookup


def test_example_checks_clean(example_model):
    """The example program checks without errors; tasks come out in dependency order and topics follow the Wire
    layout.
    """
    assert example_model.order == ["strip_A", "top_up_C", "compact_C", "finish_pad"]
    assert "strip_A" in explain(example_model)
    topics = manifest(example_model)["topics"]["machines"]["dz1"]
    assert topics["order"] == "dirtlathe/v0/pad_north/dz1/order"


def test_minimal_program_is_clean():
    """The minimal program has no errors, so every error in the tests below comes from the one change made."""
    assert errors(MINI) == []


def test_version_header():
    """A program must start with `dirtlathe <version>`, and the version must be one this implementation supports."""
    assert parse(MINI).version == "0.0.1"
    assert any("unsupported dirtlathe version" in e for e in errors(MINI.replace("dirtlathe 0.0.1", "dirtlathe 0.1")))
    with pytest.raises(DirtlatheSyntaxError, match="must start with"):
        parse("site s { }")


@pytest.mark.parametrize("src, line, col", [
    ('dirtlathe 0.0.1\nsite s {\n  crs "x\n}', 3, 7),             # unterminated string
    ("dirtlathe 0.0.1\nsite s { crs @ }", 2, 14),                  # bad character
    ("dirtlathe 0.0.1\nsite s { crs \"x\"", 2, 17),                # missing }
    ("dirtlathe 0.0.1\nwidget w { }", 2, 1),                       # unknown kind
    ("dirtlathe 0.0.1\ntask t { until a < b < c }", 2, 22),        # chained comparison
])
def test_syntax_error_positions(src, line, col):
    """A syntax error reports the line and column where the problem is, so an editor can jump to it."""
    with pytest.raises(DirtlatheSyntaxError) as e:
        parse(src)
    assert (e.value.line, e.value.col) == (line, col)


def test_lists_span_lines_and_allow_trailing_comma():
    """A list may run over several lines and end with a comma."""
    prog = parse('dirtlathe 0.0.1\nzone z { role cut; area polygon [\n (0, 0),\n (1, 0),\n (1, 1),\n] }')
    assert len(prog.decls[0].get("area").args[1].items) == 3


@pytest.mark.parametrize("change, message", [
    (("accuracy 0.1 ft", "accuracy 0.1"), "needs a unit"),
    (("rate 10 min", "rate 10 ft"), "must be a time"),
    (("residual(A) < 0.2 ft", "residual(A) < 5 min"), "cannot compare"),
    (("residual(A) < 0.2 ft", "residual(A) < 0.2"), "bare number"),
    (("zone A;", "zone B;"), "no zone named 'B'"),
    (("by class dozer", "by class roller"), "needs a roller"),
    (("class dozer;", "class bulldozer;"), "unknown machine class"),
    (("role cut;", "role cut; colour red;"), "unknown field 'colour'"),
    (("kind uav;", ""), "missing required field 'kind'"),
    (("machine d1", "machine A"), "already declared"),
    (("until residual(A) < 0.2 ft", "until residual(A)"), "true/false"),
    (("residual(A) < 0.2 ft", "slope(A) < 0.2 ft"), "unknown function"),
    (("residual(A) < 0.2 ft", "residual(A).p50 < 0.2 ft"), "unknown statistic"),
    (("area rect (0, 0) (10, 10)", "area circle (0, 0)"), "unknown area form"),
    (("area rect (0, 0) (10, 10)", "area polygon [(0, 0), (1, 1)]"), "at least 3 points"),
    (("area rect (0, 0) (10, 10)", "area rect (0, 0)"), "two corner points"),
    (("area rect (0, 0) (10, 10)", "area file 3"), "needs a path"),
    (("area rect (0, 0) (10, 10)", "area where residual"), "true/false"),
    (("spoil -> A;", "spoil A;"), "spoil reads"),
    (("by class dozer", "by dozers please"), "by reads"),
    (("by class dozer", "by cap fly"), "unknown capability"),
    (("spoil -> A;", "spoil -> A; passes 2.5;"), "whole number"),
    (("spoil -> A;", "spoil -> A; priority high;"), "must be a number"),
    (("spoil -> A;", "spoil -> A; after t;"), "cannot run after itself"),
    (("spoil -> A;", "spoil -> A; after nothing soon;"), "after reads"),
    (("spoil -> A;", "spoil -> A; max_cut 0.5 ft per lane;"), "per pass"),
    (("op cut;", "op trench;"), "needs 'along"),
    (("op cut;", "op dig;"), "unknown task op"),
    (("units ft;", "units furlongs;"), "unknown site units"),
    (("crs \"LOCAL:ft\";", "crs 5;"), "quoted string"),
    (("design \"d.xml\"", "design \"d.xml\" format dwg"), "unknown surface format"),
    (("design \"d.xml\"", "design \"d.xml\" colour red"), "expected 'format"),
    (("blade 10 ft", "blade ±10 ft"), "only allowed on tolerances"),
    (("blade 10 ft", "blade 10 ft; caps cut"), "caps needs a list"),
    (("kind uav;", "kind kite;"), "unknown probe kind"),
])
def test_checker_errors(change, message):
    """One broken thing at a time: each `change` to the minimal program must produce an error containing `message`."""
    errs = errors(MINI.replace(*change))
    assert any(message in e for e in errs), errs


RULE = "rule r {{ when {cond}; do {act} }}\n"


@pytest.mark.parametrize("cond, act, message", [
    ("age(p) > 15 min", "explode all", "unknown action"),
    ("age(p) > 15 min", "alert 5", "needs a message"),
    ("age(p) > 15 min", "slow all", "needs a speed"),
    ("age(p) > 15 min", "stop", "needs a target"),
    ("age(p) > 15 min", "stop task nope", "no task named"),
    ("age(p) > 15 min", "stop d1 d1", "could not read"),
    ("proximity(person, ghost) < 5 ft", "stop all", "proximity() arguments"),
    ("weather(rain) > 5 ft", "stop all", "rate (in/h) or a speed"),
    ("age(p) > 15 min and 3 ft", "stop all", "joins true/false"),
    ("not 3 ft", "stop all", "'not' needs"),
    ("age(p) + 3 ft > 1 min", "stop all", "cannot add"),
    ("age(p) * age(p) > 1 min", "stop all", "plain number"),
    ("\"x\" > 1 min", "stop all", "strings cannot"),
    ("age(t) > 1 min", "stop all", "is a task, expected a probe"),
    ("residual(A) > 1 ft or done(t)", "pause [t, d1]", None),
    ("weather(wind) > 30 mph", "slow class dozer 3 mph", None),
    ("weather(rain) > 30 mph", "stop all", "is a rate"),
    ("weather(wind) > 1 in/h", "stop all", "is a speed"),
    ("proximity(machine, machine) < 40 ft", "stop all", None),
    ("proximity(person, d1) < 40 ft", "stop all", None),
    ("proximity(person, A) < 40 ft", "stop all", "'A' is a zone"),
    ("proximity(d1, d1) < 40 ft", "stop all", "distance to itself"),
    ("proximity(person, person) < 40 ft", "stop all", "not measured"),
])
def test_rule_checks(cond, act, message):
    """Rule conditions and actions are checked: units must match what is compared, names must exist, actions need
    their arguments. `message=None` means the rule is valid.
    """
    errs = errors(MINI + RULE.format(cond=cond, act=act))
    if message is None:
        assert errs == []
    else:
        assert any(message in e for e in errs), errs


def test_warnings_are_reported():
    """Things that are legal but probably wrong (a cut with nowhere for the spoil, a machine without the capability)
    are warnings, not errors.
    """
    from dirtlathe.checker import check
    _, diags = check(parse(MINI.replace("spoil -> A; ", "").replace("blade 10 ft", "blade 10 ft; caps [haul]")
                           .replace("by class dozer", "by d1")))
    warns = [d.msg for d in diags if d.level == "warning"]
    assert any("no spoil destination" in w for w in warns) and any("no 'cut' capability" in w for w in warns)


def test_dependency_cycle():
    """Two tasks that each wait for the other are reported as a cycle."""
    src = MINI.replace("spoil -> A;", "spoil -> A; after u;") + \
        "task u { op cut; zone A; by class dozer; after t; until residual(A) < 0.1 ft }\n"
    assert any("cycle" in e for e in errors(src))


def test_diagnostics_are_in_source_order():
    """Diagnostics come out top to bottom, left to right."""
    _, diags = check(parse(MINI.replace("blade 10 ft", "blade 10").replace("rate 10 min", "rate 10")))
    assert [(d.line, d.col) for d in diags] == sorted((d.line, d.col) for d in diags)


def test_units():
    """Unit conversion, dimensions, and errors for unknown units and impossible conversions."""
    assert Quantity(8, "in").to("ft") == pytest.approx(2 / 3)
    assert Quantity(1, "yd3").to("ft3") == pytest.approx(27)
    assert Quantity(0.25, "in/h").dim == "rate"
    assert Quantity(95, "%").si == pytest.approx(0.95)
    with pytest.raises(UnitError):
        lookup("furlong")
    with pytest.raises(UnitError):
        Quantity(1, "ft").to("min")


def test_stat_attributes():
    """The statistics a condition can ask of a field of values: max, min, mean, low, high and p95 (of absolute
    values).
    """
    s = Stat(np.array([-0.3, -0.1, 0.0, 0.1, 0.2]))
    assert (s.get("max"), s.get("min")) == (0.2, -0.3)
    assert s.get("mean") == pytest.approx(-0.02)
    assert s.get("low") < 0 < s.get("high")
    assert s.get("p95") == pytest.approx(np.percentile([0.3, 0.1, 0, 0.1, 0.2], 95))


def test_comparisons_absorb_unit_rounding():
    """0.95 compared with `95 %` is equal, despite floating-point rounding in the unit conversion."""
    from dirtlathe.evaluate import Context, evaluate

    class Ctx(Context):
        """A site where every zone is compacted to exactly 95 %."""
        def compaction(self, zone):
            """Always 0.95."""
            return 0.95
    cond = parse(MINI.replace("until residual(A) < 0.2 ft", "until compaction(A) >= 95 %")).decls[-1].get("until")
    assert evaluate(cond.args[0], Ctx()) is True


# Property test (Hypothesis): random sequences of these pieces are thrown at the parser and checker.
TOKENS = st.sampled_from(["dirtlathe", "0.0.1", "site", "task", "zone", "s", "{", "}", "(", ")", "[", "]", ",", ";",
                          "\n", "->", "<", ">=", "±", "0.5", "ft", "min", "%", '"x"', "until", "when", "and", "#c",
                          "residual", ".", "rect", "where", "area"])


@settings(max_examples=400, deadline=None)
@given(st.lists(TOKENS, max_size=40))
def test_parser_and_checker_never_crash(tokens):
    """Any input either parses or raises DirtlatheSyntaxError; the checker never raises."""
    src = "dirtlathe 0.0.1\n" + " ".join(tokens)
    try:
        prog = parse(src)
    except DirtlatheSyntaxError:
        return
    check(prog)


def test_tokenizer_scientific_notation():
    """Numbers may be written as 1.5e3 or 2E-2."""
    assert [t.text for t in tokenize("1.5e3 2E-2")][:2] == ["1.5e3", "2E-2"]


def _strip_pos(node):
    """An expression tree with every source position removed, for comparing two parses of different text."""
    from dataclasses import fields, is_dataclass
    if isinstance(node, list):
        return [_strip_pos(x) for x in node]
    if is_dataclass(node):
        return (type(node).__name__, *(_strip_pos(getattr(node, f.name)) for f in fields(node) if f.name != "pos"))
    return node


def test_a_condition_written_back_as_text_parses_to_the_same_tree():
    """`render` puts back every parenthesis the grouping needs: for random conditions of and, or, not, comparisons
    and arithmetic, parsing the rendered text gives the same tree. (Without the parentheses, `(a or b) and c` came
    back as `a or b and c`, which means something else.)"""
    from dirtlathe import ast as A
    pos = A.Pos(1, 1)
    atoms = st.one_of(st.integers(0, 99).map(lambda n: A.Num(float(n), pos)),
                      st.sampled_from(["done(t)", "in_tolerance(A)", "x"]).map(
                          lambda s: A.Call(s[:-3], [A.Ident(s[-2], pos)], pos) if "(" in s else A.Ident(s, pos)))

    def grow(children):
        """One more operator over smaller trees."""
        ops = ["or", "and", "<", ">=", "==", "+", "-", "*", "/"]
        return st.one_of(st.builds(lambda o, a, b: A.BinOp(o, a, b, pos), st.sampled_from(ops), children, children),
                         st.builds(lambda a: A.Not(a, pos), children))

    head = 'dirtlathe 0.0.2\ntask t { until %s }\n'

    @settings(max_examples=3000, deadline=None)
    @given(st.recursive(atoms, grow, max_leaves=10))
    def check(tree):
        """Render, parse back, compare."""
        text = A.render(tree)
        back = next(s for s in parse(head % text).decls[0].stmts if s.key == "until").args[0]
        assert _strip_pos(back) == _strip_pos(tree), text

    check()
    t = A.BinOp("and", A.BinOp("or", A.Ident("a", pos), A.Ident("b", pos), pos), A.Not(A.Ident("c", pos), pos), pos)
    assert A.render(t) == "(a or b) and not c"
    assert A.render(A.BinOp("-", A.Num(1, pos), A.BinOp("-", A.Num(2, pos), A.Num(3, pos), pos), pos)) == "1 - (2 - 3)"


# -- Property tests (Hypothesis) for the lexer, the parser, units and the evaluator ----------------------------------
#
# The strategies are built from the bottom up (names, numbers, units, quantities, points, expressions, statements,
# declarations, programs), so that a failing example shrinks to a small program. Numbers are ones that `render`
# writes back exactly (it uses six significant digits), and names are never a keyword of the expression grammar or
# a unit: `5 ft` is one quantity, so a name `ft` after a number would not come back as a name.
_POS = None                                   # positions are left out of every comparison (see `_strip_pos`)
_RESERVED = {"and", "or", "not", "where", "when", "until", "dirtlathe"}


def _units() -> list[str]:
    """Every unit the language knows, the compound ones it builds on demand included."""
    from dirtlathe.units import COMPOUND_DIMS, UNITS
    simple = sorted(UNITS)
    return simple + [f"{a}/{b}" for a in simple for b in simple
                     if (UNITS[a][0], UNITS[b][0]) in COMPOUND_DIMS]


UNIT_NAMES = _units()
idents = st.from_regex(r"[a-z_][a-z0-9_]{0,6}", fullmatch=True).filter(
    lambda s: s not in _RESERVED and s not in UNIT_NAMES)
# Up to five significant digits, so that `f"{v:g}"` gives the number back.
nums = st.builds(lambda n, d: n / d, st.integers(0, 99999), st.sampled_from([1, 10, 100]))
signed = st.builds(lambda v, neg: -v if neg and v else v, nums, st.booleans())
units = st.sampled_from(UNIT_NAMES)
strings = st.text(alphabet="abcXYZ019 _./-", max_size=8)


def _nodes():
    """The strategies for the tree's leaves: a number, a quantity, a name, a string."""
    num = signed.map(lambda v: A.Num(v, _POS))
    qty = st.builds(lambda v, u: A.Qty(Quantity(v, u), _POS), signed, units)
    ident = idents.map(lambda s: A.Ident(s, _POS))
    string = strings.map(lambda s: A.Str(s, _POS))
    return num, qty, ident, string


def expr_strat():
    """Any expression the grammar can write: values, calls, `.attribute`, arithmetic, one comparison, and, or, not."""
    num, qty, ident, string = _nodes()

    def grow(children):
        """One more layer over smaller expressions."""
        ops = ["or", "and", "<", "<=", ">", ">=", "==", "!=", "+", "-", "*", "/"]
        call = st.builds(lambda f, args: A.Call(f, args, _POS), idents, st.lists(children, max_size=3))
        return st.one_of(
            st.builds(lambda o, a, b: A.BinOp(o, a, b, _POS), st.sampled_from(ops), children, children),
            st.builds(lambda a: A.Not(a, _POS), children),
            st.builds(lambda a: A.BinOp("-", A.Num(0, _POS), a, _POS), children),       # what `-x` parses to
            call,
            st.builds(lambda c, name: A.Attr(c, name, _POS), st.one_of(call, ident), idents),
            st.builds(lambda items: A.ListLit(items, _POS), st.lists(children, max_size=3)))

    return st.recursive(st.one_of(num, qty, ident, string), grow, max_leaves=12)


def atom_strat():
    """Any value a plain statement can carry: numbers, quantities (± too), strings, names, points, lists, `->`."""
    num, qty, ident, string = _nodes()
    tol = st.builds(lambda v, u: A.Qty(Quantity(v, u, tol=True), _POS), nums, units)
    point = st.builds(lambda x, y: A.Point(x, y, _POS), signed, signed)
    return st.recursive(
        st.one_of(num, qty, tol, ident, string, point),
        lambda children: st.one_of(st.builds(lambda items: A.ListLit(items, _POS), st.lists(children, max_size=4)),
                                   st.builds(lambda a: A.Arrow(a, _POS), children)),
        max_leaves=6)


def stmt_strat():
    """A statement of each of the three shapes: a condition, `area where` a condition, a keyword and its values."""
    return st.one_of(
        st.builds(lambda k, e: A.Stmt(k, [e], _POS), st.sampled_from(["when", "until"]), expr_strat()),
        st.builds(lambda e: A.Stmt("area", [A.Ident("where", _POS), e], _POS), expr_strat()),
        st.builds(lambda k, args: A.Stmt(k, args, _POS), idents, st.lists(atom_strat(), max_size=4)))


def program_strat():
    """A whole program: the header and up to four declarations of any of the nine kinds."""
    from dirtlathe.parser import KINDS
    decl = st.builds(lambda kind, name, stmts: A.Decl(kind, name, stmts, _POS), st.sampled_from(sorted(KINDS)),
                     idents, st.lists(stmt_strat(), max_size=4))
    return st.builds(lambda decls: A.Program("0.0.1", decls), st.lists(decl, max_size=4))


def write(prog, sep: str = "\n") -> str:
    """A program as source text. `sep` ends each statement: a line end or a semicolon."""
    out = [f"dirtlathe {prog.version}"]
    for d in prog.decls:
        lines = []
        for s in d.stmts:
            if s.key == "area" and s.args and isinstance(s.args[0], A.Ident) and s.args[0].name == "where":
                lines.append("area where " + A.render(s.args[1]))
            else:
                lines.append(" ".join([s.key, *(A.render(a) for a in s.args)]))
        out.append(f"{d.kind} {d.name} {{{sep}" + "".join(f"  {ln}{sep}" for ln in lines) + "}")
    return "\n".join(out) + "\n"


def _well_placed(e: DirtlatheSyntaxError, src: str) -> bool:
    """Whether a syntax error points into the text: at a line that exists, and at a column on it or just past it."""
    lines = src.split("\n")
    return 1 <= e.line <= len(lines) and 1 <= e.col <= len(lines[e.line - 1]) + 1


# Text made of the characters programs are written in, and a few that they are not.
SOUP = st.lists(st.sampled_from([*"abdeinorstuw_ 019.\n\n\t\r\"\\#{}[](),;<>=!+-*/%±", "->", "and ", "not ", "é", "٣",
                                 "\x00"]), max_size=120).map("".join)


@settings(max_examples=600, deadline=None)
@given(SOUP)
def test_tokens_say_where_they_start(text):
    """Every token of any text carries the line and column at which it starts, whatever came before it: a string
    with a backslash in it, a comment, tabs, a number in scientific notation. A text that cannot be split into
    tokens fails with an error that points into it."""
    try:
        toks = tokenize(text)
    except DirtlatheSyntaxError as e:
        assert _well_placed(e, text), (e.line, e.col)
        return
    lines = text.split("\n")
    assert [t.kind for t in toks[-2:]] == ["NL", "EOF"]
    for t in toks[:-2]:
        rest = lines[t.line - 1][t.col - 1:]
        if t.kind == "NL":
            assert rest == ""
        elif t.kind == "STR":
            assert rest.startswith('"')
        else:
            assert rest.startswith(t.text), (t, rest)


@settings(max_examples=600, deadline=None)
@given(st.one_of(SOUP, SOUP.map(lambda s: "dirtlathe 0.0.1\ntask t { until " + s + " }\n")))
def test_any_text_parses_or_fails_with_a_place(text):
    """`parse` gives a Program or raises DirtlatheSyntaxError, never anything else, and the error's line and column
    lie inside the text. The checker takes whatever parses without raising, its findings in source order."""
    try:
        prog = parse(text)
    except DirtlatheSyntaxError as e:
        assert _well_placed(e, text), (e.line, e.col, text)
        assert str(e).startswith(f"<input>:{e.line}:{e.col}: ")
        return
    _, diags = check(prog)
    assert [(d.line, d.col) for d in diags] == sorted((d.line, d.col) for d in diags)


@settings(max_examples=400, deadline=None)
@given(st.data())
def test_one_wrong_character_never_crashes(example_src, data):
    """The example program and the smallest one with a single character taken out, put in or changed, anywhere:
    still a Program or a syntax error with a place, and the checker never raises."""
    src = data.draw(st.sampled_from([MINI, example_src]))
    at = data.draw(st.integers(0, len(src) - 1))
    ch = data.draw(st.sampled_from([*'"\\{}()[];,.<=±-\n #%x0', "->", "é"]))
    how = data.draw(st.sampled_from(["cut", "add", "swap"]))
    bad = src[:at] + ("" if how == "cut" else ch) + src[at + (how != "add"):]
    try:
        prog = parse(bad)
    except DirtlatheSyntaxError as e:
        assert _well_placed(e, bad), (e.line, e.col)
        return
    _, diags = check(prog)
    assert [(d.line, d.col) for d in diags] == sorted((d.line, d.col) for d in diags)


@pytest.mark.parametrize("opener, closer", [("(", ")"), ("[", "]"), ("not ", ""), ("-", ""), ("f(", ")")])
def test_deep_nesting_is_a_syntax_error_not_a_crash(opener, closer):
    """A condition nested thousands deep is refused with a place, as any other mistake; it once ran the parser out
    of stack (RecursionError). A statement's values too: `-> -> -> ...` and `[[[[...`."""
    for n in (20, 5000):
        src = f"dirtlathe 0.0.1\ntask t {{ until {opener * n}x{closer * n} }}\n"
        if n == 20:
            parse(src)
            continue
        with pytest.raises(DirtlatheSyntaxError, match="nested too deeply") as e:
            parse(src)
        assert _well_placed(e.value, src)
    for src in ("dirtlathe 0.0.1\ntask t { spoil " + "-> " * 5000 + "x }\n",
                "dirtlathe 0.0.1\ntask t { by " + "[" * 5000 + "]" * 5000 + " }\n"):
        with pytest.raises(DirtlatheSyntaxError, match="nested too deeply"):
            parse(src)
    for chain in (" + ".join(["1"] * 5000) + " < 2", "a" + ".b" * 5000, " and ".join(["done(t)"] * 5000)):
        with pytest.raises(DirtlatheSyntaxError, match="expression too long"):    # the checker walks the same tree
            parse(f"dirtlathe 0.0.1\ntask t {{ until {chain} }}\n")
    check(parse("dirtlathe 0.0.1\ntask t { until " + " + ".join(["1"] * 200) + " < 2 }\n"))


@settings(max_examples=500, deadline=None)
@given(program_strat(), st.sampled_from(["\n", "; ", ";\n"]))
def test_a_program_written_out_parses_to_the_same_program(prog, sep):
    """Any program, of every kind of declaration, statement and value (quantities, ± tolerances, negative numbers,
    points, lists, `->`, calls, `.attributes`, `area where`), written out as text parses back to the same tree."""
    src = write(prog, sep)
    back = parse(src)
    assert _strip_pos(back) == _strip_pos(prog), src
    assert _strip_pos(parse(write(back))) == _strip_pos(back)                # and written out once more
    check(back)                                                             # whatever it says, it does not raise


def test_the_parsers_edge_cases():
    """What the grammar does at its edges, pinned down: a list may end in a comma and a call may not; the header
    takes any run of dotted numbers; a minus before a number is that number, before anything else `0 - x`."""

    def until(text: str):
        """The condition of `until <text>`, positions removed."""
        return _strip_pos(parse(f"dirtlathe 0.0.1\ntask t {{ until {text} }}\n").decls[0].get("until").args[0])
    assert _strip_pos(parse("dirtlathe 0.0.1\ntask t { by [a, b,] }\n")) == \
        _strip_pos(parse("dirtlathe 0.0.1\ntask t { by [a, b] }\n"))
    with pytest.raises(DirtlatheSyntaxError):
        until("f(a, b,)")
    assert parse("dirtlathe 0.0.1.2.3\n").version == "0.0.1.2.3"
    assert until("-5 ft") == _strip_pos(A.Qty(Quantity(-5.0, "ft"), _POS))
    assert until("-(5 ft)") == _strip_pos(A.BinOp("-", A.Num(0, _POS), A.Qty(Quantity(5.0, "ft"), _POS), _POS))
    assert until("-x") == _strip_pos(A.BinOp("-", A.Num(0, _POS), A.Ident("x", _POS), _POS))
    assert until("5 in/h") == _strip_pos(A.Qty(Quantity(5.0, "in/h"), _POS))  # one quantity, not a division


# -- units ------------------------------------------------------------------------------------------------------------
@settings(max_examples=400, deadline=None)
@given(signed, units, units, st.booleans())
def test_quantities_keep_their_unit_and_dimension(v, unit, other, tol):
    """A quantity read from a program is the number and unit as written, its SI value is that number times the
    unit's factor, and its dimension is the unit's. Converted to another unit of the same dimension and back it is
    the same amount; to a unit of another dimension is an error, never a number."""
    tol = tol and v >= 0                                                     # a ± band is not written negative
    q = Quantity(v, unit, tol=tol)
    stmt = parse(f"dirtlathe 0.0.1\nzone z {{ depth {q} }}\n").decls[0].stmts[0]
    assert stmt.args[0].q == q                                               # value, unit and ± as written
    dim, factor = lookup(unit)
    assert q.dim == dim and q.si == v * factor
    if lookup(other)[0] == dim:
        there = Quantity(q.to(other), other)
        assert there.dim == dim
        assert there.si == pytest.approx(q.si, rel=1e-12, abs=1e-300)
        assert there.to(unit) == pytest.approx(v, rel=1e-12, abs=1e-300)
    else:
        with pytest.raises(UnitError):
            q.to(other)


# -- the evaluator ----------------------------------------------------------------------------------------------------
class Site:
    """A site whose every reading is a fixed finite number, and which counts what it is asked."""

    def __init__(self, readings: dict[str, float], done: bool, cells: list[float]):
        """`readings`: what each function answers, in SI units. `cells`: the zone's residuals, metres."""
        self.readings, self.is_done, self.cells = readings, done, np.array(cells)
        self.asked: list[str] = []

    def residual(self, zone):
        """The zone's cells."""
        self.asked.append("residual")
        return self.cells

    def done(self, task):
        """Whether the task is done."""
        self.asked.append("done")
        return self.is_done

    def __getattr__(self, name):
        """Every other reading: a fixed number, whatever the arguments."""
        if name not in self.readings:
            raise AttributeError(name)

        def answer(*args):
            """The reading."""
            self.asked.append(name)
            return self.readings[name]
        return answer


READINGS = {"tolerance": "length", "volume_remaining": "volume", "compaction": "ratio", "age": "time",
            "proximity": "length", "weather": "rate", "progress": "ratio", "deviation": "length", "elapsed": "time"}
# Zero is among the readings on purpose: `x / elapsed()` at the start of a job divides by it.
finite = st.one_of(st.just(0.0), st.floats(-1e6, 1e6, allow_nan=False, allow_infinity=False))
sites = st.builds(Site, st.fixed_dictionaries({k: finite for k in READINGS}), st.booleans(),
                  st.lists(st.one_of(finite, st.just(float("nan"))), min_size=1, max_size=30))


def condition_strat():
    """A condition the checker accepts in the smallest program (zone A, probe p, task t): comparisons of like with
    like, arithmetic within a dimension and by bare numbers (zero too), joined by and, or and not."""
    by_dim = {d: [u for u in UNIT_NAMES if lookup(u)[0] == d] for d in ("length", "volume", "ratio", "time", "rate")}

    def call(f: str, *args: str):
        """`f(args)`."""
        return A.Call(f, [A.Ident(a, _POS) for a in args], _POS)
    bare = st.one_of(st.just(0.0), signed).map(lambda v: A.Num(v, _POS))
    sources = {"length": [call("residual", "A"), call("deviation"), call("proximity", "person", "machine"),
                          *(A.Attr(call("residual", "A"), a, _POS)
                            for a in ("p95", "high", "low", "max", "min", "mean"))],
               "volume": [call("volume_remaining", "A")], "ratio": [call("compaction", "A"), call("progress", "t")],
               "time": [call("age", "p"), call("elapsed")], "rate": []}

    def value(dim: str):
        """An expression of one dimension."""
        leaf = st.one_of(st.builds(lambda v, u: A.Qty(Quantity(v, u), _POS), signed, st.sampled_from(by_dim[dim])),
                         *([st.sampled_from(sources[dim])] if sources[dim] else []))
        return st.recursive(leaf, lambda c: st.one_of(
            st.builds(lambda o, a, b: A.BinOp(o, a, b, _POS), st.sampled_from(["+", "-"]), c, c),
            st.builds(lambda o, a, n: A.BinOp(o, a, n, _POS), st.sampled_from(["*", "/"]), c, bare)), max_leaves=4)
    cmp_ops = st.sampled_from(["<", "<=", ">", ">=", "==", "!="])
    compare = st.one_of(
        *(st.builds(lambda o, a, b: A.BinOp(o, a, b, _POS), cmp_ops, value(d), value(d))
          for d in ("length", "volume", "ratio", "time")),
        st.builds(lambda o, b: A.BinOp(o, call("weather", "rain"), b, _POS), cmp_ops, value("rate")),
        st.builds(lambda o, a, b: A.BinOp(o, a, b, _POS), cmp_ops, bare, bare),
        st.just(call("done", "t")), st.just(call("in_tolerance", "A")))
    return st.recursive(compare, lambda c: st.one_of(
        st.builds(lambda o, a, b: A.BinOp(o, a, b, _POS), st.sampled_from(["and", "or"]), c, c),
        st.builds(lambda a: A.Not(a, _POS), c)), max_leaves=6)


@settings(max_examples=600, deadline=None)
@given(condition_strat(), sites, st.sampled_from(["until", "when"]))
def test_a_condition_the_checker_accepts_evaluates_to_yes_or_no(cond, site, key):
    """Any `until` or `when` condition the checker finds no fault with gives True or False on a site of finite
    readings: no UnitError, no KeyError, no ZeroDivisionError (a reading of zero under a division is an ordinary
    moment: `elapsed()` when the job starts). Asked twice it answers the same, and its written form means the same."""
    from dirtlathe.evaluate import evaluate
    text = A.render(cond)
    src = MINI.replace("until residual(A) < 0.2 ft", f"until {text}") if key == "until" else \
        MINI + f"rule r {{ when {text}; do stop all }}\n"
    prog = parse(src)
    # The strategy writes only what the checker accepts, but for comparisons with a value the function never has: those
    # have to give an answer all the same, as any program read before that was looked at.
    assert [e for e in errors(src) if "always, or never, true" not in e and "would never act" not in e] == [], text
    parsed = (prog.find("t") if key == "until" else prog.find("r")).get(key).args[0]
    first = evaluate(parsed, site)
    assert isinstance(first, bool)
    assert evaluate(parsed, site) is first               # the same site, the same answer
    assert evaluate(cond, site) is first                 # and the tree it was written from means the same
    # Read as a rule that stops work, it differs only where it cannot be told (a 0 / 0 in it), and then it holds.
    cautious = evaluate(parsed, site, unknown=True)
    assert cautious is first or (cautious is True and first is False)
    assert evaluate(A.Not(parsed, _POS), site, unknown=True) is (not first if cautious is first else True)


@settings(max_examples=300, deadline=None)
@given(condition_strat(), sites)
def test_and_and_or_stop_as_soon_as_the_answer_is_known(rest, site):
    """`done(t) and <rest>` does not look at the rest while the task is not done, and `done(t) or <rest>` does not
    once it is: the site is asked for nothing but `done`. (Conditions are evaluated every planning step, and the
    residual of a big zone is the costly part.)"""
    from dirtlathe.evaluate import evaluate
    done = A.Call("done", [A.Ident("t", _POS)], _POS)
    op = "or" if site.is_done else "and"
    assert evaluate(A.BinOp(op, done, rest, _POS), site) is site.is_done
    assert site.asked == ["done"]
    other = "and" if site.is_done else "or"                                   # the other way round it must look
    site.asked.clear()
    assert evaluate(A.BinOp(other, done, rest, _POS), site) is evaluate(rest, site)


@settings(max_examples=400, deadline=None)
@given(finite, finite)
def test_comparisons_are_exact_opposites(a, b):
    """For any two finite numbers, `<` and `>=` never both hold nor both fail, nor `<=` and `>`, nor `==` and `!=`;
    and `a < b` says what `b > a` says."""
    from dirtlathe.evaluate import Context, evaluate

    def says(op: str, x: float = a, y: float = b) -> bool:
        """`x op y`."""
        return evaluate(A.BinOp(op, A.Num(x, _POS), A.Num(y, _POS), _POS), Context())
    assert says("<") is not says(">=")
    assert says("<=") is not says(">")
    assert says("==") is not says("!=")
    assert says("<") is says(">", b, a) and says("<=") is says(">=", b, a)


def test_a_comparison_and_its_mirror_agree_at_the_edge_of_the_allowance():
    """The case the test above found once in many runs: two numbers one allowance apart, where `a <= b` was false
    and `b >= a` true, because each took a sum of its own and a sum is rounded."""
    from dirtlathe.evaluate import Context, evaluate

    def says(op: str, x: float, y: float) -> bool:
        """`x op y`."""
        return evaluate(A.BinOp(op, A.Num(x, _POS), A.Num(y, _POS), _POS), Context())
    for a, b in ((7.679816833058235e-136, -1e-09), (-1e-09, 7.679816833058235e-136), (1.0, 1.0 + 1e-9),
                 (5e-324, -1e-9), (1e9, 1e9 + 1.0)):
        assert says("<", a, b) is says(">", b, a) and says("<=", a, b) is says(">=", b, a), (a, b)
        assert says("<", a, b) is not says(">=", a, b) and says("<=", a, b) is not says(">", a, b), (a, b)
        assert says("==", a, b) is not says("!=", a, b), (a, b)


@settings(max_examples=300, deadline=None)
@given(finite, st.one_of(st.just(0.0), st.just(-0.0)))
def test_dividing_by_zero_is_not_a_crash(a, zero):
    """A division by zero gives an infinity of the right sign (or not-a-number for 0 / 0), as arithmetic on
    measurements does everywhere else. It used to raise ZeroDivisionError, which ended the controller. A comparison
    with an infinity is true or false; one with not-a-number cannot be told, and falls the way the caller says:
    under `not` as well, with `and false` false and `or true` true whatever it is."""
    import math

    from dirtlathe.evaluate import Context, evaluate
    q = evaluate(A.BinOp("/", A.Num(a, _POS), A.Num(zero, _POS), _POS), Context())
    if a == 0:
        assert math.isnan(q)
    else:
        assert math.isinf(q) and (q > 0) == ((a > 0) == (math.copysign(1.0, zero) > 0))
    yes, no = (A.BinOp("==", A.Num(n, _POS), A.Num(1.0, _POS), _POS) for n in (1.0, 2.0))
    for op in ("<", "<=", ">", ">=", "==", "!="):
        cmp = A.BinOp(op, A.BinOp("/", A.Num(a, _POS), A.Num(zero, _POS), _POS), A.Num(1.0, _POS), _POS)
        for way in (False, True):
            got = evaluate(cmp, Context(), unknown=way)
            assert isinstance(got, bool)
            if a != 0:                                                        # an infinity: it can be told
                assert got is evaluate(cmp, Context(), unknown=not way)
                continue
            assert got is way
            assert evaluate(A.Not(cmp, _POS), Context(), unknown=way) is way  # `not` does not turn it round
            assert evaluate(A.BinOp("and", cmp, no, _POS), Context(), unknown=way) is False
            assert evaluate(A.BinOp("and", no, cmp, _POS), Context(), unknown=way) is False
            assert evaluate(A.BinOp("or", cmp, yes, _POS), Context(), unknown=way) is True
            assert evaluate(A.BinOp("and", cmp, yes, _POS), Context(), unknown=way) is way
            assert evaluate(A.BinOp("or", no, cmp, _POS), Context(), unknown=way) is way


@settings(max_examples=400, deadline=None)
@given(st.lists(st.floats(-1e6, 1e6, allow_nan=False), min_size=1, max_size=60), st.floats(0, 100))
def test_percentile_is_numpys(values, q):
    """`percentile` gives what `np.percentile` gives, for any values and any q."""
    from dirtlathe.evaluate import percentile
    r = np.array(values)
    assert percentile(r, q) == pytest.approx(float(np.percentile(r, q)), rel=1e-12, abs=1e-12)


@settings(max_examples=200, deadline=None)
@given(st.lists(st.one_of(finite, st.just(float("nan")), st.just(float("inf"))), max_size=40))
def test_statistics_leave_out_what_was_not_measured(cells):
    """A zone's statistics are those of its measured cells: cells with no measurement (NaN) do not count, a zone
    with none at all is on grade (every statistic 0), and the statistics are in order: min <= low <= high <= max."""
    r = np.array(cells, dtype=float)
    s = Stat(r)
    got = {a: s.get(a) for a in ("p95", "high", "low", "max", "min", "mean")}
    assert all(np.isfinite(v) for v in got.values())
    real = r[np.isfinite(r)]
    if real.size == 0:
        assert set(got.values()) == {0.0}
        return
    assert got["max"] == real.max() and got["min"] == real.min()
    assert got["min"] <= got["low"] <= got["high"] <= got["max"]
    assert 0 <= got["p95"] <= np.abs(real).max()
    assert got == {a: Stat(real).get(a) for a in got}
    with pytest.raises(KeyError):
        s.get("median")


def test_the_machines_page_gives_each_class_what_the_checker_gives_it():
    """docs/MACHINES.md says which class to declare, with what each can do. It is the checker's own table: a class
    added or changed there has to be changed here."""
    import os

    from dirtlathe.checker import DEFAULT_CAPS
    with open(os.path.join(os.path.dirname(__file__), "..", "docs", "MACHINES.md"), encoding="utf-8") as f:
        doc = f.read()
    for name, caps in DEFAULT_CAPS.items():
        assert f"| `{name}` | {', '.join(caps)} |" in doc, name


@pytest.mark.parametrize("where", ["in_tolerance(A)", "residual(A).high > 0.1 ft", "residual > 0.1 ft and done(t)"])
def test_a_function_in_area_where_is_an_error(where):
    """`area where` is worked out cell by cell from that cell's own heights, and no function has a value for one cell.
    One in it passed the check, and the simulator then ended with "unsupported 'area where' expression"."""
    got = errors(MINI + f"zone B {{ role cut; area where {where} }}\n")
    assert len(got) == 1 and "'area where' is worked out for each cell" in got[0]


def test_a_task_no_passes_are_planned_for_is_warned_of():
    """`op haul` and `op load` are in the language, and the planner makes no passes for them: such a task got none,
    and no word of it. The check says so; a task the planner does work is not warned of."""
    from dirtlathe.checker import check
    haul = MINI.replace("task t {", 'task carry { op haul; by class dozer; until done(t) }\ntask t {')
    haul = haul.replace("blade 10 ft", "blade 10 ft; caps [cut, haul]")
    _, diags = check(parse(haul))
    assert not [d for d in diags if d.level == "error"], [d.msg for d in diags]
    assert [d.msg for d in diags if "no passes are planned" in d.msg and "'carry'" in d.msg]
    _, diags = check(parse(haul.replace("op haul", "op load").replace("caps [cut, haul]", "caps [cut, load]")))
    assert [d.msg for d in diags if "no passes are planned for `op load`" in d.msg]
    assert not [d for d in check(parse(MINI))[1] if "no passes are planned" in d.msg]


def test_a_bare_number_in_a_sum_is_an_error():
    """Every quantity carries its unit. `residual(A).high + 0.1 < 0.15 ft` passed: the 0.1 was taken for 0.1 of the SI
    unit, metres, on a site in feet. A sum of two quantities, and a quantity times a number, are as before."""
    def until(cond):
        return errors(MINI.replace("until residual(A) < 0.2 ft", f"until {cond}"))
    assert any("adding a bare number and a length: add a unit" in e for e in until("residual(A).high + 0.1 < 0.15 ft"))
    assert any("subtracting a bare number and a length" in e for e in until("0.5 - residual(A).high < 0.15 ft"))
    assert until("residual(A).high + 0.1 ft < 0.15 ft") == []
    assert until("residual(A).high * 2 < 0.15 ft") == []
    assert until("progress(t) + progress(t) < 150 %") == []


def test_a_class_that_cannot_do_the_task_is_warned_of():
    """`by class roller` on a cut passed without a word, where a machine named outright that cannot cut is warned
    of. No machine of the class has the capability: a warning. One that was given it with `caps` is enough."""
    from dirtlathe.checker import check
    src = MINI.replace("machine d1 { class dozer; blade 10 ft }",
                       "machine d1 { class dozer; blade 10 ft }\nmachine r1 { class roller; drum 7 ft }")
    _, diags = check(parse(src.replace("by class dozer", "by class roller")))
    assert not [d for d in diags if d.level == "error"], [d.msg for d in diags]
    assert [d.msg for d in diags if "no roller declared has the 'cut' capability for a cut task" in d.msg]
    for ok in (src, src.replace("by class dozer", "by class roller").replace("drum 7 ft", "drum 7 ft; caps [cut]")):
        assert not [d.msg for d in check(parse(ok))[1] if "capability for a" in d.msg]


@pytest.mark.parametrize("act", ['alert "look" all', 'alert "look" class dozer', 'alert "look" [t, d1]', 'alert "look"',
                                 "slow 2 mph all", "slow all 2 mph", "slow 2 mph class dozer", "slow d1 2 mph"])
def test_every_action_takes_a_target_as_the_spec_writes_it(act):
    """SPEC.md: each action takes a target, and `slow <speed>`. An alert with a target was refused, and a `slow` with
    its speed before the target, as the spec writes it."""
    assert errors(MINI + f"rule r {{ when age(p) > 1 min; do {act} }}\n") == []


def test_an_action_that_cannot_be_read_is_still_an_error():
    """What was refused for good reason still is: an alert with no message, a slow with no speed or no target."""
    for act, msg in (("alert all", "alert needs a message"), ("slow all", "slow needs a speed"),
                     ("slow 2 mph", "action needs a target")):
        assert any(msg in e for e in errors(MINI + f"rule r {{ when age(p) > 1 min; do {act} }}\n")), act


@pytest.mark.parametrize("field", ["priority 2", "depth 1 ft", "speed 2 mph"])
def test_a_task_field_nothing_acts_on_is_warned_of(field):
    """`priority`, `depth` and `speed` on a task are read, checked and used by nothing. The check says so."""
    from dirtlathe.checker import check
    _, diags = check(parse(MINI.replace("by class dozer;", f"by class dozer; {field};")))
    name = field.split()[0]
    assert not [d for d in diags if d.level == "error"], [d.msg for d in diags]
    assert [d.msg for d in diags if f"`{name}` is read and not yet acted on" in d.msg]


def test_programs_that_make_no_sense_are_refused():
    """Each of these passed the check before 0.0.23, and ran: with a survey every -5 minutes, a zone that enclosed
    nothing, or a task that could never be done."""
    def said(old, new):
        """The errors of the minimal program with one piece of it changed."""
        assert old in MINI, old
        return " ".join(errors(MINI.replace(old, new)))
    assert "cannot be" in said("rate 10 min", "rate -5 min") and "cannot be" in said("rate 10 min", "rate 0 min")
    area = MINI[MINI.index("area rect"):]
    area = area[:area.index(")", area.index(")") + 1) + 1]
    assert "enclose no area" in said(area, "area rect (0, 0) (0, 10)")
    assert "crosses itself" in said(area, "area polygon [(0, 0), (10, 10), (10, 0), (0, 5)]")
    assert "encloses no area" in said(area, "area polygon [(0, 0), (5, 5), (10, 10)]")
    assert said(area, "area polygon [(0, 0), (10, 0), (10, 10), (5, 5), (0, 10)]") == ""        # a notch is no crossing


def test_compaction_no_ground_can_reach_is_refused():
    """`until compaction(C) >= 98 %` in a zone rolled to 95 % would wait for ever; under an `or` it may."""
    with open(EXAMPLE, encoding="utf-8") as f:
        src = f.read()
    asks = "until  done(top_up_C) and compaction(C) >= 95 %"
    assert errors(src) == []
    errs = errors(src.replace(asks, asks.replace("95 %", "98 %")))
    assert len(errs) == 1 and "never be done" in errs[0] and "98 %" in errs[0]
    assert errors(src.replace(asks, asks.replace("95 %", "98 %")).replace("compaction 95 %", "compaction 98 %")) == []
    assert errors(src.replace(asks, "until  done(top_up_C) or compaction(C) >= 98 %")) == []
    assert "zone 'C' lies wholly outside" in " ".join(errors(src.replace("rect (85, 0) (160, 100)",
                                                                       "rect (850, 0) (1600, 100)")))
