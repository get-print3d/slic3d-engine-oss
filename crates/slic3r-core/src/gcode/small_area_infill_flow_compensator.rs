//! Port of libslic3r/GCode/SmallAreaInfillFlowCompensator.{hpp,cpp} (OrcaSlicer v2.3.2),
//! with the part of deps_src/spline/spline.h (`tk::spline`, Tino Kluge, GPLv2+) that it uses.
//!
//! "Modify the flow of extrusion lines inversely proportional to the length of
//! the extrusion line. When infill lines get shorter the flow rate will
//! automatically be reduced to mitigate the effect of small infill areas being
//! over-extruded." Upstream credits the original work to Alexander Þór
//! (GPLv3, `Alexander-T-Moss/Small-Area-Flow-Comp`).
//!
//! The model is `small_area_infill_flow_compensation_model`: one `length,factor`
//! pair per string, interpolated by a natural cubic spline. `GCode::_extrude`
//! asks [`SmallAreaInfillFlowCompensator::modify_flow`] for every extruding
//! move of a path that `GCode::_needSAFC` accepts; only solid, top and bottom
//! infill are ever changed.
//!
//! Of `tk::spline` only the default configuration is reachable from here --
//! `spline_type::cspline` with a zero second derivative at both ends -- so the
//! linear and Hermite types, the other boundary conditions, `make_monotonic`,
//! `deriv` and `solve` are not ported.

use crate::extrusion_role::ExtrusionRole;

/// `std::stod(str)`: skip leading whitespace, convert the longest decimal
/// prefix, ignore whatever follows. `None` stands for the two exceptions it
/// throws -- `std::invalid_argument` (nothing converts) and `std::out_of_range`
/// (the value overflows a `double`).
///
/// Hexadecimal floats and `inf` / `nan`, which `strtod` also accepts, are not.
pub(crate) fn stod(s: &str) -> Option<f64> {
    let b = s.as_bytes();
    let at = |k: usize| -> u8 { b.get(k).copied().unwrap_or(0) };
    let mut j = 0;
    while matches!(at(j), b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r') {
        j += 1;
    }
    let start = j;
    if matches!(at(j), b'+' | b'-') {
        j += 1;
    }
    let mut int_digits = 0usize;
    while at(j).is_ascii_digit() {
        j += 1;
        int_digits += 1;
    }
    let mut frac_digits = 0usize;
    if at(j) == b'.' {
        let mut m = j + 1;
        while at(m).is_ascii_digit() {
            m += 1;
            frac_digits += 1;
        }
        if int_digits > 0 || frac_digits > 0 {
            j = m;
        }
    }
    if int_digits == 0 && frac_digits == 0 {
        return None;
    }
    // An exponent is consumed only when it is complete ("1e" converts as "1").
    if matches!(at(j), b'e' | b'E') {
        let mut m = j + 1;
        if matches!(at(m), b'+' | b'-') {
            m += 1;
        }
        if at(m).is_ascii_digit() {
            while at(m).is_ascii_digit() {
                m += 1;
            }
            j = m;
        }
    }
    let v: f64 = s[start..j].parse().ok()?;
    v.is_finite().then_some(v)
}

/// `nearly_equal(a, b)`: `b` lies within one representable step of `a`.
fn nearly_equal(a: f64, b: f64) -> bool {
    next_after(a, f64::MIN) <= b && next_after(a, f64::MAX) >= b
}

/// `std::nextafter(from, to)` for finite `from`.
fn next_after(from: f64, to: f64) -> f64 {
    if from.is_nan() || to.is_nan() {
        return f64::NAN;
    }
    if from == to {
        return to;
    }
    if from == 0. {
        let tiny = f64::from_bits(1);
        return if to > 0. { tiny } else { -tiny };
    }
    let bits = from.to_bits();
    let away_from_zero = (to > from) == (from > 0.);
    f64::from_bits(if away_from_zero { bits + 1 } else { bits - 1 })
}

/// `tk::internal::band_matrix`: an LU-decomposable band matrix.
struct BandMatrix {
    upper: Vec<Vec<f64>>,
    lower: Vec<Vec<f64>>,
}

impl BandMatrix {
    fn new(dim: usize, n_u: usize, n_l: usize) -> Self {
        Self {
            upper: vec![vec![0.; dim]; n_u + 1],
            lower: vec![vec![0.; dim]; n_l + 1],
        }
    }

    fn dim(&self) -> i64 {
        self.upper.first().map_or(0, |u| u.len() as i64)
    }

    fn num_upper(&self) -> i64 {
        self.upper.len() as i64 - 1
    }

    fn num_lower(&self) -> i64 {
        self.lower.len() as i64 - 1
    }

    /// `operator()(i, j)`: `k = j - i` picks the band.
    fn at(&self, i: i64, j: i64) -> f64 {
        let k = j - i;
        debug_assert!(i >= 0 && i < self.dim() && j >= 0 && j < self.dim());
        debug_assert!(-self.num_lower() <= k && k <= self.num_upper());
        if k >= 0 {
            self.upper[k as usize][i as usize]
        } else {
            self.lower[(-k) as usize][i as usize]
        }
    }

    fn at_mut(&mut self, i: i64, j: i64) -> &mut f64 {
        let k = j - i;
        debug_assert!(i >= 0 && i < self.dim() && j >= 0 && j < self.dim());
        debug_assert!(-self.num_lower() <= k && k <= self.num_upper());
        if k >= 0 {
            &mut self.upper[k as usize][i as usize]
        } else {
            &mut self.lower[(-k) as usize][i as usize]
        }
    }

    /// The second diagonal LU decomposition keeps in `m_lower[0]`.
    fn saved_diag(&self, i: i64) -> f64 {
        self.lower[0][i as usize]
    }

    fn lu_decompose(&mut self) {
        let dim = self.dim();
        // Preconditioning: normalise row i so that a_ii = 1.
        for i in 0..dim {
            debug_assert!(self.at(i, i) != 0.);
            self.lower[0][i as usize] = 1.0 / self.at(i, i);
            let j_min = 0.max(i - self.num_lower());
            let j_max = (dim - 1).min(i + self.num_upper());
            for j in j_min..=j_max {
                let d = self.saved_diag(i);
                *self.at_mut(i, j) *= d;
            }
            *self.at_mut(i, i) = 1.0; // prevents rounding errors
        }
        // Gauss LR decomposition.
        for k in 0..dim {
            let i_max = (dim - 1).min(k + self.num_lower()); // num_lower not a mistake!
            for i in k + 1..=i_max {
                debug_assert!(self.at(k, k) != 0.);
                let x = -self.at(i, k) / self.at(k, k);
                *self.at_mut(i, k) = -x; // assembly part of L
                let j_max = (dim - 1).min(k + self.num_upper());
                for j in k + 1..=j_max {
                    // assembly part of R
                    *self.at_mut(i, j) = self.at(i, j) + x * self.at(k, j);
                }
            }
        }
    }

    /// Solves `Ly = b`.
    fn l_solve(&self, b: &[f64]) -> Vec<f64> {
        let dim = self.dim();
        let mut x = vec![0.; dim as usize];
        for i in 0..dim {
            let mut sum = 0.;
            let j_start = 0.max(i - self.num_lower());
            for j in j_start..i {
                sum += self.at(i, j) * x[j as usize];
            }
            x[i as usize] = (b[i as usize] * self.saved_diag(i)) - sum;
        }
        x
    }

    /// Solves `Rx = y`.
    fn r_solve(&self, b: &[f64]) -> Vec<f64> {
        let dim = self.dim();
        let mut x = vec![0.; dim as usize];
        for i in (0..dim).rev() {
            let mut sum = 0.;
            let j_stop = (dim - 1).min(i + self.num_upper());
            for j in i + 1..=j_stop {
                sum += self.at(i, j) * x[j as usize];
            }
            x[i as usize] = (b[i as usize] - sum) / self.at(i, i);
        }
        x
    }

    fn lu_solve(&mut self, b: &[f64]) -> Vec<f64> {
        self.lu_decompose();
        let y = self.l_solve(b);
        self.r_solve(&y)
    }
}

/// `tk::spline` in its default configuration: a classical C² cubic spline with
/// natural (`second_deriv`, value 0) boundary conditions at both ends.
#[derive(Debug, Clone)]
struct Spline {
    x: Vec<f64>,
    y: Vec<f64>,
    b: Vec<f64>,
    c: Vec<f64>,
    d: Vec<f64>,
    c0: f64,
}

impl Spline {
    /// `spline::set_points(x, y)` with `type = cspline`.
    ///
    /// Upstream asserts at least three points and dereferences `x[n-2]`
    /// unconditionally, so fewer than two is undefined behaviour there; the
    /// caller refuses those models instead (see
    /// [`SmallAreaInfillFlowCompensator::new`]).
    fn new(x: &[f64], y: &[f64]) -> Self {
        debug_assert_eq!(x.len(), y.len());
        let n = x.len() as i64;
        debug_assert!(n >= 2);
        let xi = |i: i64| x[i as usize];
        let yi = |i: i64| y[i as usize];
        let mut a = BandMatrix::new(n as usize, 1, 1);
        let mut rhs = vec![0.; n as usize];
        for i in 1..n - 1 {
            *a.at_mut(i, i - 1) = 1.0 / 3.0 * (xi(i) - xi(i - 1));
            *a.at_mut(i, i) = 2.0 / 3.0 * (xi(i + 1) - xi(i - 1));
            *a.at_mut(i, i + 1) = 1.0 / 3.0 * (xi(i + 1) - xi(i));
            rhs[i as usize] =
                (yi(i + 1) - yi(i)) / (xi(i + 1) - xi(i)) - (yi(i) - yi(i - 1)) / (xi(i) - xi(i - 1));
        }
        // Boundary conditions: `second_deriv`, value 0, at both ends.
        *a.at_mut(0, 0) = 2.0;
        *a.at_mut(0, 1) = 0.0;
        rhs[0] = 0.0;
        *a.at_mut(n - 1, n - 1) = 2.0;
        *a.at_mut(n - 1, n - 2) = 0.0;
        rhs[(n - 1) as usize] = 0.0;

        // Solve the equation system to obtain the parameters c[].
        let mut c = a.lu_solve(&rhs);

        // Calculate parameters b[] and d[] based on c[].
        let mut d = vec![0.; n as usize];
        let mut b = vec![0.; n as usize];
        for i in 0..(n - 1) as usize {
            d[i] = 1.0 / 3.0 * (c[i + 1] - c[i]) / (x[i + 1] - x[i]);
            b[i] = (y[i + 1] - y[i]) / (x[i + 1] - x[i])
                - 1.0 / 3.0 * (2.0 * c[i] + c[i + 1]) * (x[i + 1] - x[i]);
        }
        // For the right extrapolation coefficients (zero cubic term).
        let nu = n as usize;
        let h = x[nu - 1] - x[nu - 2];
        d[nu - 1] = 0.0;
        b[nu - 1] = 3.0 * d[nu - 2] * h * h + 2.0 * c[nu - 2] * h + b[nu - 2];
        // `m_right == first_deriv` is false: `c[n-1]` stays as solved.
        let c0 = c[0]; // `m_left == first_deriv ? 0.0 : m_c[0]`
        c.truncate(nu);
        Self {
            x: x.to_vec(),
            y: y.to_vec(),
            b,
            c,
            d,
            c0,
        }
    }

    /// `spline::find_closest(x)`: the largest `idx` with `m_x[idx] <= x`, or 0.
    fn find_closest(&self, x: f64) -> usize {
        // `std::upper_bound`: the first element strictly greater than `x`.
        let it = self.x.partition_point(|&v| v <= x);
        (it as i64 - 1).max(0) as usize
    }

    /// `spline::operator()(x)`, Horner's scheme.
    fn eval(&self, x: f64) -> f64 {
        let n = self.x.len();
        let idx = self.find_closest(x);
        let h = x - self.x[idx];
        if x < self.x[0] {
            // extrapolation to the left
            (self.c0 * h + self.b[0]) * h + self.y[0]
        } else if x > self.x[n - 1] {
            // extrapolation to the right
            (self.c[n - 1] * h + self.b[n - 1]) * h + self.y[n - 1]
        } else {
            // interpolation
            ((self.d[idx] * h + self.c[idx]) * h + self.b[idx]) * h + self.y[idx]
        }
    }
}

/// Why a model string was refused. Upstream throws `Slic3r::InvalidArgument`
/// with these messages, catches it inside its own constructor and logs it, so a
/// bad model silently disables the compensation; [`SmallAreaInfillFlowCompensator::new`]
/// does the same and keeps the reason for tests and callers that want it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelError(pub String);

/// `SmallAreaInfillFlowCompensator`.
#[derive(Debug, Clone)]
pub struct SmallAreaInfillFlowCompensator {
    e_lengths: Vec<f64>,
    flow_model: Option<Spline>,
    /// The error upstream would have logged, if any.
    pub error: Option<ModelError>,
}

impl SmallAreaInfillFlowCompensator {
    /// `SmallAreaInfillFlowCompensator(const GCodeConfig&)`, given
    /// `config.small_area_infill_flow_compensation_model.values`.
    pub fn new(model: &[String]) -> Self {
        let mut e_lengths = Vec::new();
        let mut flow_comps = Vec::new();
        match Self::parse(model, &mut e_lengths, &mut flow_comps) {
            Ok(()) => Self {
                flow_model: Some(Spline::new(&e_lengths, &flow_comps)),
                e_lengths,
                error: None,
            },
            Err(e) => Self {
                e_lengths,
                flow_model: None,
                error: Some(e),
            },
        }
    }

    fn parse(
        model: &[String],
        e_lengths: &mut Vec<f64>,
        flow_comps: &mut Vec<f64>,
    ) -> Result<(), ModelError> {
        for line in model {
            // `std::getline(iss, value_str, ',')`, twice. `getline` fails only
            // when it extracts nothing -- the delimiter counts as extracted -- so
            // an empty line yields no first field, and the second field exists
            // exactly when something, even another comma, follows the first
            // comma: "1," has none, "1,," has an empty one.
            if line.is_empty() {
                continue;
            }
            let (first, rest) = match line.split_once(',') {
                Some((first, rest)) => (first, Some(rest)),
                None => (line.as_str(), None),
            };
            let parse_error = || {
                ModelError(format!(
                    "Error parsing data point in small area infill compensation model:{line}\n"
                ))
            };
            // "Trim leading and trailing whitespace" -- `std::regex("^\\s+|\\s+$")`.
            let value_str =
                first.trim_matches(|c: char| matches!(c, ' ' | '\t' | '\n' | '\x0b' | '\x0c' | '\r'));
            if value_str.is_empty() {
                continue;
            }
            let e_length = stod(value_str).ok_or_else(parse_error)?;
            if let Some(rest) = rest.filter(|r| !r.is_empty()) {
                let second = rest.split(',').next().unwrap_or("");
                e_lengths.push(e_length);
                flow_comps.push(stod(second).ok_or_else(parse_error)?);
            }
        }

        for i in 0..e_lengths.len() {
            if i == 0 {
                if !nearly_equal(e_lengths[i], 0.0) {
                    return Err(ModelError(
                        "First extrusion length for small area infill compensation model must be 0".into(),
                    ));
                }
            } else {
                if nearly_equal(e_lengths[i], 0.0) {
                    return Err(ModelError(
                        "Only the first extrusion length for small area infill compensation model can be 0"
                            .into(),
                    ));
                }
                if e_lengths[i] <= e_lengths[i - 1] {
                    return Err(ModelError(
                        "Extrusion lengths for subsequent points must be increasing".into(),
                    ));
                }
            }
        }

        if let Some(&last) = flow_comps.last() {
            if !nearly_equal(last, 1.0) {
                return Err(ModelError(
                    "Final compensation factor for small area infill flow compensation model must be 1.0"
                        .into(),
                ));
            }
        }

        // Deviation: upstream goes on to `flowModel->set_points(...)` here, which
        // is undefined behaviour below two points (it reads `x[n-2]`). A model
        // that short is refused instead, leaving the flow unchanged.
        if e_lengths.len() < 2 {
            return Err(ModelError(
                "small area infill compensation model needs at least two points".into(),
            ));
        }
        Ok(())
    }

    /// `flow_comp_model(line_length)`.
    fn flow_comp_model(&self, line_length: f64) -> f64 {
        let Some(model) = &self.flow_model else {
            return 1.0;
        };
        // `max_modified_length()` is `eLengths.back()`.
        if line_length == 0. || line_length > *self.e_lengths.last().unwrap() {
            return 1.0;
        }
        model.eval(line_length)
    }

    /// `modify_flow(line_length, dE, role)`: scale `dE` by the model's factor at
    /// `line_length` for solid, top-solid and bottom infill; everything else,
    /// and every line longer than the model's last length, passes through.
    pub fn modify_flow(&self, line_length: f64, de: f64, role: ExtrusionRole) -> f64 {
        if self.flow_model.is_some()
            && matches!(
                role,
                ExtrusionRole::SolidInfill | ExtrusionRole::TopSolidInfill | ExtrusionRole::BottomSurface
            )
        {
            return de * self.flow_comp_model(line_length);
        }
        de
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn strings(v: &[&str]) -> Vec<String> {
        v.iter().map(|s| (*s).to_owned()).collect()
    }

    /// Orca's shipped default model, exactly as the option definition spells it
    /// -- each point after the first carries a leading newline.
    fn default_model() -> Vec<String> {
        strings(&[
            "0,0",
            "\n0.2,0.4444",
            "\n0.4,0.6145",
            "\n0.6,0.7059",
            "\n0.8,0.7619",
            "\n1.5,0.8571",
            "\n2,0.8889",
            "\n3,0.9231",
            "\n5,0.9520",
            "\n10,1",
        ])
    }

    #[test]
    fn the_spline_passes_through_every_model_point() {
        let c = SmallAreaInfillFlowCompensator::new(&default_model());
        assert_eq!(c.error, None);
        for (len, factor) in [
            (0.2, 0.4444),
            (0.4, 0.6145),
            (0.6, 0.7059),
            (0.8, 0.7619),
            (1.5, 0.8571),
            (2., 0.8889),
            (3., 0.9231),
            (5., 0.9520),
            (10., 1.),
        ] {
            let got = c.modify_flow(len, 1., ExtrusionRole::SolidInfill);
            assert!((got - factor).abs() < 1e-12, "at {len}: {got} vs {factor}");
        }
    }

    /// A natural cubic spline through three points, solved by hand: with
    /// `x = [0, 1, 2]`, `y = [0, 1, 0]` and `c0 = c2 = 0`, the one interior row
    /// is `4/3 c1 = -2`, so `c1 = -1.5`; then `b0 = 1.5`, `d0 = -0.5` and the
    /// value at 0.5 is `1.5*0.5 - 0.5*0.125 = 0.6875`.
    #[test]
    fn the_spline_matches_a_hand_solved_natural_cubic() {
        let s = Spline::new(&[0., 1., 2.], &[0., 1., 0.]);
        assert!((s.eval(0.5) - 0.6875).abs() < 1e-15, "{}", s.eval(0.5));
        assert!((s.eval(1.5) - 0.6875).abs() < 1e-15, "{}", s.eval(1.5));
        assert!((s.eval(1.) - 1.).abs() < 1e-15);
    }

    #[test]
    fn only_solid_top_and_bottom_infill_are_compensated() {
        let c = SmallAreaInfillFlowCompensator::new(&default_model());
        for role in [
            ExtrusionRole::SolidInfill,
            ExtrusionRole::TopSolidInfill,
            ExtrusionRole::BottomSurface,
        ] {
            assert!((c.modify_flow(0.2, 2., role) - 0.8888).abs() < 1e-12, "{role:?}");
        }
        for role in [
            ExtrusionRole::InternalInfill,
            ExtrusionRole::ExternalPerimeter,
            ExtrusionRole::GapFill,
            ExtrusionRole::BridgeInfill,
        ] {
            assert_eq!(c.modify_flow(0.2, 2., role), 2., "{role:?}");
        }
    }

    #[test]
    fn zero_length_and_lines_past_the_model_are_untouched() {
        let c = SmallAreaInfillFlowCompensator::new(&default_model());
        assert_eq!(c.modify_flow(0., 2., ExtrusionRole::SolidInfill), 2.);
        assert_eq!(c.modify_flow(10.0001, 2., ExtrusionRole::SolidInfill), 2.);
        assert_eq!(c.modify_flow(10., 2., ExtrusionRole::SolidInfill), 2.);
        let mid = c.modify_flow(7., 2., ExtrusionRole::SolidInfill);
        assert!(mid < 2. && mid > 1.8, "{mid}");
    }

    #[test]
    fn an_invalid_model_disables_the_compensation() {
        for (model, message) in [
            (vec!["0.1,0.5", "1,1"], "must be 0"),
            (vec!["0,0.5", "0,1"], "can be 0"),
            (vec!["0,0.5", "2,0.7", "1,1"], "must be increasing"),
            (vec!["0,0.5", "1,0.9"], "must be 1.0"),
            (vec!["0,0.5", "x,1"], "Error parsing"),
            (vec!["0,0.5", "1,,"], "Error parsing"),
            (vec!["0,1"], "at least two points"),
        ] {
            let c = SmallAreaInfillFlowCompensator::new(&strings(&model));
            let err = c.error.clone().unwrap_or_else(|| panic!("{model:?} accepted"));
            assert!(err.0.contains(message), "{model:?}: {err:?}");
            assert_eq!(c.modify_flow(0.5, 2., ExtrusionRole::SolidInfill), 2.);
        }
    }

    #[test]
    fn blank_lines_and_single_fields_are_skipped() {
        let c =
            SmallAreaInfillFlowCompensator::new(&strings(&["", "  ", ",", "0,0.5", "7", "5,", " 1 , 1 "]));
        assert_eq!(c.error, None);
        assert_eq!(c.e_lengths, vec![0., 1.]);
    }

    #[test]
    fn stod_converts_the_longest_decimal_prefix() {
        assert_eq!(stod(" 1.5abc"), Some(1.5));
        assert_eq!(stod("\n0.2"), Some(0.2));
        assert_eq!(stod("-3e2"), Some(-300.));
        assert_eq!(stod("1e"), Some(1.));
        assert_eq!(stod(".5"), Some(0.5));
        assert_eq!(stod(""), None);
        assert_eq!(stod("abc"), None);
        assert_eq!(stod("1e999"), None);
    }
}
