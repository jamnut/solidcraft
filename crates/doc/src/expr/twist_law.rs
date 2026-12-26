//! A Twist Body's formula: how the angle grows along the twist, as an expression in `u`, which
//! runs from 0 where the twist starts to 1 where it ends. The formula's value is a share of the
//! twist's Angle: `u` is the even twist, `(2*u - 1)^3` a cuff that holds still in the middle and
//! turns its ends opposite ways.
//!
//! It is read with the expression language's own words and units, with three differences:
//! - `u` is the variable (it hides a parameter called `u`);
//! - the formula is built into a smooth law the kernel can bound, so only functions that are
//!   smooth where they are defined may take `u`: `sin`, `cos`, `tan`, `exp`, `ln`, `log`,
//!   `sqrt`, `sinh`, `cosh`, `tanh`, `atan`, `asinh` and `pow` (and `^`). Functions with a
//!   corner or a jump (`abs`, `min`, `floor`, `if`…) may still read parameters, not `u`;
//! - the value must come out unit-less.
//!
//! As everywhere, a bare number inside `sin`, `cos` and `tan` is in degrees: `sin(360*u)` is one
//! whole wave along the twist.

use super::*;
use crate::kernel::Continuity;
use crate::kernel::services::twist::{Continuity as LawContinuity, Law};

/// The variable.
pub const VARIABLE: &str = "u";

/// The functions that may take `u`.
const SMOOTH: &[&str] = &["sin", "cos", "tan", "exp", "ln", "log", "log10", "sqrt", "sinh", "cosh", "tanh", "atan", "asinh", "pow"];

/// A part of the formula: a value that does not depend on `u` (worked out as the expression
/// language does), or a law in `u` with its unit powers.
#[derive(Clone, Debug)]
enum Sym {
    Num(Value),
    Of(Law, Dims),
}

impl Sym {
    fn dims(&self) -> Dims {
        match self {
            Sym::Num(v) => v.dims(),
            Sym::Of(_, d) => *d,
        }
    }
    /// The law, a constant one for a value.
    fn law(self) -> Law {
        match self {
            Sym::Num(v) => Law::constant(v.v),
            Sym::Of(l, _) => l,
        }
    }
    fn describe(&self) -> String {
        Value::with_dims(0.0, self.dims()).describe()
    }
}

/// `s` as a law in `u`: `lookup` gives the parameters. Checked to be smooth from `u = 0` to 1:
/// an error names the first place it is not.
pub fn twist_law(s: &str, lookup: &dyn Fn(&str) -> Result<Value, DocError>) -> Result<Law, DocError> {
    law_sharing(s, lookup, "the twist's Angle", "the even twist")
}

/// [`twist_law`] for a formula whose value is a share of `share_of` (for its message), `u`
/// itself being `even`.
fn law_sharing(s: &str, lookup: &dyn Fn(&str) -> Result<Value, DocError>, share_of: &str, even: &str) -> Result<Law, DocError> {
    let toks: Vec<Tok> = lex_spans(s)?.into_iter().map(|(t, _, _)| t).collect();
    if toks.is_empty() {
        return Err(DocError::Expr("empty formula".into()));
    }
    let mut p = LawParser { toks, pos: 0, lookup, depth: 0, defaults: Defaults::default() };
    let v = p.expr()?;
    if p.pos < p.toks.len() {
        return Err(DocError::Expr(format!("unexpected input in `{s}`")));
    }
    if v.dims() != [0; 3] {
        return Err(DocError::Expr(format!(
            "the formula gives {}: it is a share of {share_of}, so it needs a unit-less value (`u` is {even})",
            v.describe()
        )));
    }
    let law = v.law();
    if !law.is_shallow() {
        return Err(DocError::Expr("the formula is nested too deeply".into()));
    }
    if let Some(u) = law.first_rough(0.0, 1.0) {
        return Err(DocError::Expr(format!(
            "the formula is not defined or not smooth near u = {}: from u = 0 to u = 1 it needs a value and three derivatives (so `u^1.5` is refused at 0)",
            round_place(u)
        )));
    }
    Ok(law)
}

/// A twist's profile: `formula`'s law with the design's parameters `vals`, or without one the
/// even twist eased at its ends as `continuity` says (G0 to G2).
pub fn twist_profile(vals: &BTreeMap<String, Value>, continuity: &[Continuity; 2], formula: Option<&str>) -> Result<Law, DocError> {
    profile_for("Twist", "the twist's Angle", "the even twist", vals, continuity, formula)
}

/// A taper's profile, as [`twist_profile`] for a twist: the formula's value is the share of the
/// change from 1 to the taper's Scale.
pub fn taper_profile(vals: &BTreeMap<String, Value>, continuity: &[Continuity; 2], formula: Option<&str>) -> Result<Law, DocError> {
    profile_for("Taper", "the change to the taper's Scale", "the even taper", vals, continuity, formula)
}

fn profile_for(
    feature: &str,
    share_of: &str,
    even: &str,
    vals: &BTreeMap<String, Value>,
    continuity: &[Continuity; 2],
    formula: Option<&str>,
) -> Result<Law, DocError> {
    if let Some(f) = formula.filter(|f| !f.trim().is_empty()) {
        let look = |n: &str| vals.get(n).copied().ok_or_else(|| DocError::Expr(format!("unknown parameter `{n}`")));
        return law_sharing(f, &look, share_of, even).map_err(|e| DocError::Invalid(format!("{feature}: the formula `{f}`: {}", message(e))));
    }
    let [start, end] = continuity.map(law_continuity);
    match (start, end) {
        (Some(s), Some(e)) => Ok(Law::eased(s, e)),
        _ => Err(DocError::Invalid(format!("{feature}: the ends can be position (G0), tangent (G1) or curvature (G2) continuous"))),
    }
}

/// What a twist with this profile and `angle` (radians) does at its ends, for its report: how
/// smoothly it starts and ends, and the angle each end turns by when it is not 0 and `angle`.
pub fn twist_report(profile: &Law, angle: f64) -> String {
    let word = |c: LawContinuity| match c {
        LawContinuity::Position => "position (G0)",
        LawContinuity::Tangent => "tangent (G1)",
        LawContinuity::Curvature => "curvature (G2)",
    };
    let ends = match profile.end_continuity() {
        Some((s, e)) => format!("The twist starts {} and ends {} continuous", word(s), word(e)),
        None => "The twist's ends could not be judged".to_string(),
    };
    let deg = |u: f64| profile.value(u).map(|f| round_reported((f * angle).to_degrees()));
    match (deg(0.0), deg(1.0)) {
        (Some(a), Some(b)) if a != 0.0 || b != round_reported(angle.to_degrees()) => {
            format!("{ends}; the start turns by {a} deg and the end by {b} deg.")
        }
        _ => format!("{ends}."),
    }
}

/// What a taper with this profile and end `scale` does at its ends, for its report: how
/// smoothly it starts and ends, and the scale at each end when it is not 1 and `scale`.
pub fn taper_report(profile: &Law, scale: f64) -> String {
    let word = |c: LawContinuity| match c {
        LawContinuity::Position => "position (G0)",
        LawContinuity::Tangent => "tangent (G1)",
        LawContinuity::Curvature => "curvature (G2)",
    };
    let ends = match profile.end_continuity() {
        Some((s, e)) => format!("The taper starts {} and ends {} continuous", word(s), word(e)),
        None => "The taper's ends could not be judged".to_string(),
    };
    let at = |u: f64| profile.value(u).map(|f| round_reported(1.0 + (scale - 1.0) * f));
    match (at(0.0), at(1.0)) {
        (Some(a), Some(b)) if a != 1.0 || b != round_reported(scale) => format!("{ends}; the start is scaled by {a} and the end by {b}."),
        _ => format!("{ends}."),
    }
}

/// An error's text without the expression error's own prefix.
fn message(e: DocError) -> String {
    match e {
        DocError::Expr(m) => m,
        other => other.to_string(),
    }
}

/// The kernel's word for an end's continuity, up to G2.
fn law_continuity(c: Continuity) -> Option<LawContinuity> {
    match c {
        Continuity::G0 => Some(LawContinuity::Position),
        Continuity::G1 => Some(LawContinuity::Tangent),
        Continuity::G2 => Some(LawContinuity::Curvature),
        Continuity::G3 | Continuity::G4 => None,
    }
}

/// A place in `[0, 1]` for a message: three decimals are plenty.
fn round_place(u: f64) -> f64 {
    (u * 1000.0).round() / 1000.0
}

struct LawParser<'a> {
    toks: Vec<Tok>,
    pos: usize,
    lookup: &'a dyn Fn(&str) -> Result<Value, DocError>,
    depth: usize,
    defaults: Defaults,
}

impl LawParser<'_> {
    fn peek(&self) -> Option<&Tok> {
        self.toks.get(self.pos)
    }
    fn next(&mut self) -> Option<Tok> {
        let t = self.toks.get(self.pos).cloned();
        self.pos += 1;
        t
    }
    fn enter(&mut self) -> Result<(), DocError> {
        self.depth += 1;
        if self.depth > MAX_DEPTH { Err(DocError::Expr("formula nested too deeply".into())) } else { Ok(()) }
    }
    fn expr(&mut self) -> Result<Sym, DocError> {
        self.enter()?;
        let mut a = self.term()?;
        while let Some(Tok::Op(c @ ('+' | '-'))) = self.peek().cloned() {
            self.pos += 1;
            let b = self.term()?;
            a = sum(a, b, c == '-', self.defaults)?;
        }
        self.depth -= 1;
        Ok(a)
    }
    fn term(&mut self) -> Result<Sym, DocError> {
        let mut a = self.signed(true)?;
        loop {
            match self.peek().cloned() {
                Some(Tok::Op(c @ ('*' | '/'))) => {
                    self.pos += 1;
                    let b = self.signed(true)?;
                    a = product(a, b, c == '/')?;
                }
                Some(Tok::Op('%')) => {
                    self.pos += 1;
                    let b = self.signed(true)?;
                    a = match (a, b) {
                        (Sym::Num(x), Sym::Num(y)) => Sym::Num(modulo(x, y, self.defaults)?),
                        _ => return Err(corner("%")),
                    };
                }
                // Juxtaposition: `2u`, `360 u`, `10 mm`.
                Some(Tok::Id(_) | Tok::Num(_)) | Some(Tok::Op('(')) => {
                    let b = self.signed(true)?;
                    a = product(a, b, false)?;
                }
                _ => return Ok(a),
            }
        }
    }
    fn signed(&mut self, glue: bool) -> Result<Sym, DocError> {
        match self.peek() {
            Some(Tok::Op(c @ ('-' | '+'))) => {
                let minus = *c == '-';
                self.pos += 1;
                self.enter()?;
                let v = self.signed(glue)?;
                self.depth -= 1;
                Ok(if minus { negate(v) } else { v })
            }
            _ => self.power(glue),
        }
    }
    fn power(&mut self, glue: bool) -> Result<Sym, DocError> {
        let number = matches!(self.peek(), Some(Tok::Num(_)));
        let mut base = self.atom()?;
        // A number and the unit after it are one quantity (`90 deg`), bound tighter than `*`.
        if glue && number && self.unit_at(self.pos) {
            let u = self.power(false)?;
            base = product(base, u, false)?;
            return Ok(base);
        }
        if let Some(Tok::Op('^')) = self.peek() {
            self.pos += 1;
            self.enter()?;
            let e = self.signed(false)?;
            self.depth -= 1;
            return raise(base, e);
        }
        Ok(base)
    }
    fn unit_at(&self, i: usize) -> bool {
        matches!(self.toks.get(i), Some(Tok::Id(id)) if id != VARIABLE && unit(id).is_some()) && !matches!(self.toks.get(i + 1), Some(Tok::Op('(')))
    }
    fn atom(&mut self) -> Result<Sym, DocError> {
        match self.next() {
            Some(Tok::Num(v)) => Ok(Sym::Num(Value::num(v))),
            Some(Tok::Op('(')) => {
                let v = self.expr()?;
                match self.next() {
                    Some(Tok::Op(')')) => Ok(v),
                    _ => Err(DocError::Expr("missing `)`".into())),
                }
            }
            Some(Tok::Id(id)) => {
                if let Some(Tok::Op('(')) = self.peek() {
                    self.pos += 1;
                    let mut args = Vec::new();
                    if matches!(self.peek(), Some(Tok::Op(')'))) {
                        self.pos += 1;
                    } else {
                        loop {
                            if args.len() >= MAX_ARGS {
                                return Err(DocError::Expr(format!("too many arguments to `{id}`")));
                            }
                            args.push(self.expr()?);
                            match self.next() {
                                Some(Tok::Op(',')) => continue,
                                Some(Tok::Op(')')) => break,
                                _ => return Err(DocError::Expr(format!("missing `)` after the arguments of `{id}`"))),
                            }
                        }
                    }
                    return apply(&id, args, self.defaults);
                }
                if matches!(self.peek(), Some(Tok::Op('.'))) {
                    return Err(DocError::Expr("a twist's formula can't read a point's coordinate".into()));
                }
                if id == VARIABLE {
                    return Ok(Sym::Of(Law::var(), [0; 3]));
                }
                if id == "pi" || id == "PI" {
                    return Ok(Sym::Num(Value::num(std::f64::consts::PI)));
                }
                if let Some(u) = unit(&id) {
                    return Ok(Sym::Num(u));
                }
                Ok(Sym::Num((self.lookup)(&id)?))
            }
            Some(Tok::Op(c)) => Err(DocError::Expr(format!("unexpected `{c}`"))),
            None => Err(DocError::Expr("unexpected end of formula".into())),
        }
    }
}

/// The refusal of a function with a corner or a jump that was given `u`.
fn corner(f: &str) -> DocError {
    DocError::Expr(format!(
        "`{f}` can't take u: a twist's formula must be smooth, so only {} take u (the others may read parameters)",
        SMOOTH.join(", ")
    ))
}

fn negate(v: Sym) -> Sym {
    match v {
        Sym::Num(x) => Sym::Num(Value { v: -x.v, ..x }),
        Sym::Of(l, d) => Sym::Of(l.negated(), d),
    }
}

/// A bare number next to a law with units, in that unit's default (as `a + b` reads it); refused
/// when that unit has no default.
fn bare_as(v: Value, dims: Dims, d: Defaults) -> Result<Law, DocError> {
    scale_bare(v, dims, d).map(Law::constant)
}

fn sum(a: Sym, b: Sym, minus: bool, d: Defaults) -> Result<Sym, DocError> {
    let dims = match (&a, &b) {
        (Sym::Num(x), Sym::Num(y)) => return Ok(Sym::Num(add(*x, *y, minus, d)?)),
        _ if a.dims() == b.dims() => a.dims(),
        (Sym::Num(x), Sym::Of(_, dims)) | (Sym::Of(_, dims), Sym::Num(x)) if x.unitless() => *dims,
        _ => {
            return Err(DocError::Expr(format!("cannot {} {} and {}", if minus { "subtract" } else { "add" }, a.describe(), b.describe())));
        }
    };
    let side = |s: Sym| match s {
        Sym::Num(x) => bare_as(x, dims, d),
        Sym::Of(l, _) => Ok(l),
    };
    let (x, y) = (side(a)?, side(b)?);
    Ok(Sym::Of(if minus { x.minus(y) } else { x.plus(y) }, dims))
}

fn product(a: Sym, b: Sym, div: bool) -> Result<Sym, DocError> {
    if let (Sym::Num(x), Sym::Num(y)) = (&a, &b) {
        return Ok(Sym::Num(mul(*x, *y, div)?));
    }
    if let (true, Sym::Num(y)) = (div, &b)
        && y.v == 0.0
    {
        return Err(DocError::Expr("division by zero".into()));
    }
    let dims = combine(a.dims(), b.dims(), |x, y| if div { x.checked_sub(y) } else { x.checked_add(y) })?;
    let (x, y) = (a.law(), b.law());
    Ok(Sym::Of(if div { x.over(y) } else { x.times(y) }, dims))
}

/// `base ^ e`. A law in `u` takes a constant exponent (a whole one keeps its units); a positive
/// number may take a unit-less law in `u` (`2^u`).
fn raise(base: Sym, e: Sym) -> Result<Sym, DocError> {
    match (base, e) {
        (Sym::Num(b), Sym::Num(e)) => Ok(Sym::Num(pow(b, e)?)),
        (Sym::Num(b), Sym::Of(e, dims)) => {
            if dims != [0; 3] {
                return Err(DocError::Expr("an exponent must be unit-less".into()));
            }
            if !(b.unitless() && b.v > 0.0) {
                return Err(DocError::Expr("a power of u needs a positive, unit-less base".into()));
            }
            Ok(Sym::Of(e.times(Law::constant(b.v.det_ln())).apply("exp").ok_or_else(|| corner("exp"))?, [0; 3]))
        }
        (Sym::Of(l, dims), Sym::Num(e)) => {
            if !e.unitless() {
                return Err(DocError::Expr(format!("an exponent must be a unit-less number, not {}", e.describe())));
            }
            let n = e.v;
            let whole = (n - n.round()).abs() < 1e-12 && n.abs() <= 64.0;
            if whole {
                let k = n.round() as i32;
                let dims = combine(dims, [k as i8; 3], i8::checked_mul)?;
                Ok(Sym::Of(l.powi(k), dims))
            } else if dims == [0; 3] {
                Ok(Sym::Of(l.powf(n), dims))
            } else {
                Err(DocError::Expr("a value with units needs a small whole-number exponent".into()))
            }
        }
        (Sym::Of(..), Sym::Of(..)) => Err(DocError::Expr("u can't be in both a power's base and its exponent: write it with exp and ln".into())),
    }
}

/// A function call. Given only values, it is the expression language's own; given `u`, it must be
/// one of [`SMOOTH`].
fn apply(f: &str, args: Vec<Sym>, d: Defaults) -> Result<Sym, DocError> {
    if args.iter().all(|a| matches!(a, Sym::Num(_))) {
        let vals: Vec<Value> = args.into_iter().filter_map(|a| if let Sym::Num(v) = a { Some(v) } else { None }).collect();
        return Ok(Sym::Num(call(f, &vals, d)?));
    }
    if !SMOOTH.contains(&f) {
        return Err(if FUNCTIONS.iter().any(|(name, _)| *name == f) { corner(f) } else { DocError::Expr(format!("unknown function `{f}`")) });
    }
    if f == "pow" {
        let mut it = args.into_iter();
        let (Some(a), Some(b), None) = (it.next(), it.next(), it.next()) else {
            return Err(DocError::Expr("`pow` takes two arguments".into()));
        };
        return raise(a, b);
    }
    let mut it = args.into_iter();
    let (Some(a), None) = (it.next(), it.next()) else {
        return Err(DocError::Expr(format!("`{f}` takes one argument")));
    };
    let unitless = |a: Sym| -> Result<Law, DocError> {
        if a.dims() == [0; 3] { Ok(a.law()) } else { Err(DocError::Expr(format!("`{f}` needs a unit-less number, not {}", a.describe()))) }
    };
    let made = |l: Option<Law>| l.ok_or_else(|| DocError::Expr(format!("unknown function `{f}`")));
    Ok(match f {
        "sin" | "cos" | "tan" => {
            let radians = match a.dims() {
                [0, 1, 0] => a.law(),
                [0, 0, 0] => a.law().times(Law::constant(d.ang)),
                _ => return Err(DocError::Expr(format!("`{f}` needs an angle, not {}", a.describe()))),
            };
            Sym::Of(made(radians.apply(f))?, [0; 3])
        }
        "sqrt" => {
            let dims = a.dims();
            if dims.iter().any(|p| p % 2 != 0) {
                return Err(DocError::Expr(format!("`sqrt` needs a value whose units have even powers, not {}", a.describe())));
            }
            Sym::Of(made(a.law().apply("sqrt"))?, dims.map(|p| p / 2))
        }
        "atan" => Sym::Of(made(unitless(a)?.apply("atan"))?, [0, 1, 0]),
        "log" | "log10" => Sym::Of(made(unitless(a)?.apply("ln"))?.over(Law::constant(std::f64::consts::LN_10)), [0; 3]),
        _ => Sym::Of(made(unitless(a)?.apply(f))?, [0; 3]),
    })
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::disallowed_methods)]
    use super::*;

    fn law(s: &str) -> Result<Law, DocError> {
        twist_law(s, &|name| match name {
            "Turns" => Ok(Value::num(2.0)),
            "Width" => Ok(Value::length(10.0)),
            "u" => Ok(Value::num(99.0)),
            _ => Err(DocError::Expr(format!("unknown parameter `{name}`"))),
        })
    }

    fn close(l: &Law, u: f64, want: f64) {
        let got = l.value(u).unwrap();
        assert!((got - want).abs() < 1e-12 * (1.0 + want.abs()), "at {u}: {got} vs {want}");
    }

    /// The formulas read as the expression language reads them, with `u` the variable: units,
    /// degrees in the trigonometric functions, juxtaposition, powers, parameters.
    #[test]
    fn formulas_read_as_expressions_do() {
        let cases: &[(&str, fn(f64) -> f64)] = &[
            ("u", |u| u),
            ("(2*u - 1)^3", |u| (2.0 * u - 1.0).powi(3)),
            ("(2u - 1)^3", |u| (2.0 * u - 1.0).powi(3)),
            ("sin(360*u)", |u| (u * std::f64::consts::TAU).sin()),
            ("sin(2 pi u rad) + u", |u| (u * std::f64::consts::TAU).sin() + u),
            ("u^Turns", |u| u * u),
            ("(Width/(5 mm)) * u", |u| 2.0 * u),
            ("u*Width/Width", |u| u),
            ("exp(u) - 1", |u| u.exp() - 1.0),
            ("log(1 + 9u)", |u| (1.0 + 9.0 * u).log10()),
            ("ln(1+u)/ln(2)", |u| (1.0 + u).ln() / 2f64.ln()),
            ("sqrt(1 + u)", |u| (1.0 + u).sqrt()),
            ("atan(u) / (45 deg)", |u| u.atan() / std::f64::consts::FRAC_PI_4),
            ("tanh(3*(2u-1))", |u| (3.0 * (2.0 * u - 1.0)).tanh()),
            ("2^u - 1", |u| 2f64.powf(u) - 1.0),
            ("pow(1 + u, 1.5)", |u| (1.0 + u).powf(1.5)),
            ("-u + abs(-2)", |u| 2.0 - u),
            ("u - max(Turns, 3)", |u| u - 3.0),
        ];
        for (s, f) in cases {
            let l = law(s).unwrap_or_else(|e| panic!("{s}: {e}"));
            for u in [0.0, 0.1, 0.37, 0.5, 0.9, 1.0] {
                close(&l, u, f(u));
            }
        }
    }

    /// Without a formula the ends are eased as asked; the report says how smooth they came out
    /// and where a formula turns its ends.
    #[test]
    fn profiles_and_their_reports() {
        let vals = BTreeMap::from([("Turns".to_string(), Value::num(2.0))]);
        let even = twist_profile(&vals, &[Continuity::G0, Continuity::G0], None).unwrap();
        close(&even, 0.25, 0.25);
        let eased = twist_profile(&vals, &[Continuity::G2, Continuity::G1], None).unwrap();
        assert_eq!(eased.end_continuity(), Some((LawContinuity::Curvature, LawContinuity::Tangent)));
        assert!(twist_profile(&vals, &[Continuity::G3, Continuity::G0], None).is_err());
        let r = twist_report(&eased, std::f64::consts::FRAC_PI_2);
        assert_eq!(r, "The twist starts curvature (G2) and ends tangent (G1) continuous.");
        // a formula sets the ends aside, and reads parameters
        let cuff = twist_profile(&vals, &[Continuity::G2, Continuity::G2], Some("(2u - 1)^(Turns + 1)")).unwrap();
        let r = twist_report(&cuff, std::f64::consts::FRAC_PI_2);
        assert_eq!(r, "The twist starts position (G0) and ends position (G0) continuous; the start turns by -90 deg and the end by 90 deg.");
        let e = twist_profile(&vals, &[Continuity::G0; 2], Some("abs(u - 0.5)")).unwrap_err().to_string();
        assert!(e.contains("Twist: the formula `abs(u - 0.5)`: `abs` can't take u"), "{e}");
        // a blank formula is no formula
        assert!(twist_profile(&vals, &[Continuity::G0; 2], Some("  ")).is_ok());
    }

    /// What isn't smooth, has units or doesn't read is refused, with a reason.
    #[test]
    fn rough_or_unit_formulas_are_refused() {
        let cases = [
            ("abs(2u - 1)", "can't take u"),
            ("min(u, 0.5)", "can't take u"),
            ("if(gt(u, 0.5), 1, u)", "can't take u"),
            ("floor(4u)", "can't take u"),
            ("u % 0.5", "can't take u"),
            ("sqrt(u - 0.5)", "not smooth near u = 0:"),
            ("u^1.5", "not smooth near u = 0:"),
            ("1/(u - 0.3)", "not smooth near u = 0.3:"),
            ("ln(u)", "not smooth near u = 0:"),
            ("Width * u", "unit-less"),
            ("90 deg * u", "unit-less"),
            ("u + Width", "cannot add"),
            ("u^u", "both"),
            ("sin(Width u)", "needs an angle"),
            ("asin(u)", "can't take u"),
            ("nope(u)", "unknown function"),
            ("u + Height", "unknown parameter"),
            ("", "empty"),
            ("(u", "missing"),
        ];
        for (s, why) in cases {
            match law(s) {
                Ok(_) => panic!("{s} was taken"),
                Err(e) => assert!(e.to_string().contains(why), "{s}: {e}"),
            }
        }
    }

    /// Hostile formulas give an error, never a panic.
    #[test]
    fn hostile_formulas_never_panic() {
        let deep = "(".repeat(500) + "u" + &")".repeat(500);
        let long = "u+".repeat(3000) + "u";
        let chain = "sin(".repeat(60) + "u" + &")".repeat(60);
        for s in
            [deep.as_str(), long.as_str(), chain.as_str(), "u^1e300", "u^-1", "exp(exp(exp(exp(1000 u))))", "1e308 * u * 1e308", "u/0", "tan(90 u)"]
        {
            let _ = law(s);
        }
    }
}
