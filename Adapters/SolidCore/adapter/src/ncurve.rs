//! Step 6b-curves: curves with their native parameterisation (lines, conics, B-splines, Bezier
//! curves, offsets, helices; mfcad_kernel::curves6b documents the parameterisations) and their
//! evaluation, reversal, transformation, conversion to B-splines and to the trait's pieces.
//! The algorithms on them are in ncurve_ops.rs. Moved from build123d's `_curves1d.py`; the same
//! numbers come out (the Python ran the same formulas), the exceptions are noted where they
//! differ (exact offset second derivatives, a trimmed conic transformed non-uniformly).

use std::sync::Arc;

pub type V = [f64; 3];
/// 3x4 column-vector matrix (rows): p' = M[:, :3] p + M[:, 3].
pub type M = [[f64; 4]; 3];
pub type R<T> = Result<T, String>;

pub const TWO_PI: f64 = 2.0 * std::f64::consts::PI;
pub const INF: f64 = f64::INFINITY;

// ----------------------------------------------------------------------------- vectors

#[inline]
pub fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
pub fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
pub fn mul(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
#[inline]
pub fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
pub fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
#[inline]
pub fn norm(a: V) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}
pub fn unit(a: V) -> R<V> {
    let n = norm(a);
    if n == 0.0 {
        return Err("zero vector has no direction".into());
    }
    Ok([a[0] / n, a[1] / n, a[2] / n])
}
#[inline]
pub fn dist(a: V, b: V) -> f64 {
    norm(sub(a, b))
}
/// sum of s_i * v_i
pub fn lin(terms: &[(f64, V)]) -> V {
    let mut o = [0.0; 3];
    for (s, v) in terms {
        o[0] += s * v[0];
        o[1] += s * v[1];
        o[2] += s * v[2];
    }
    o
}

/// A direction perpendicular to n, chosen as a right-handed frame's default X is.
pub fn auto_x(n: V) -> R<V> {
    let (a, b, c) = (n[0], n[1], n[2]);
    let (aa, bb, cc) = (a.abs(), b.abs(), c.abs());
    let d = if bb <= aa && bb <= cc {
        if aa > cc { [-c, 0.0, a] } else { [c, 0.0, -a] }
    } else if aa <= bb && aa <= cc {
        if bb > cc { [0.0, -c, b] } else { [0.0, c, -b] }
    } else if aa > bb {
        [-b, a, 0.0]
    } else {
        [b, -a, 0.0]
    };
    unit(d)
}

/// Orthonormal (x, y, z) from a main direction and an approximate x.
pub fn frame(z: V, x: Option<V>) -> R<(V, V, V)> {
    let z = unit(z)?;
    let x = match x {
        None => auto_x(z)?,
        Some(x) => {
            let x = sub(x, mul(z, dot(x, z)));
            if norm(x) < 1e-12 { auto_x(z)? } else { unit(x)? }
        }
    };
    Ok((x, cross(z, x), z))
}

pub fn tpoint(m: &M, p: V) -> V {
    [
        m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2] + m[0][3],
        m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2] + m[1][3],
        m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2] + m[2][3],
    ]
}

pub fn tvec(m: &M, v: V) -> V {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// (scale, is_mirror) when m's linear part is a similarity.
pub fn similarity(m: &M) -> Option<(f64, bool)> {
    let cols: Vec<V> = (0..3).map(|j| [m[0][j], m[1][j], m[2][j]]).collect();
    let s: Vec<f64> = cols.iter().map(|c| norm(*c)).collect();
    let smax = s.iter().cloned().fold(0.0, f64::max);
    if smax < 1e-300 {
        return None;
    }
    if (s[0] - s[1]).abs().max((s[0] - s[2]).abs()) > 1e-9 * smax {
        return None;
    }
    let o = dot(cols[0], cols[1]).abs().max(dot(cols[0], cols[2]).abs()).max(dot(cols[1], cols[2]).abs());
    if o > 1e-9 * smax * smax {
        return None;
    }
    let det = dot(cols[0], cross(cols[1], cols[2]));
    Some((s[0], det < 0.0))
}

// ----------------------------------------------------------------------------- curves

#[derive(Clone, Debug)]
pub struct Frame {
    pub o: V,
    pub x: V,
    pub y: V,
    pub z: V,
}

impl Frame {
    pub fn new(o: V, z: V, x: Option<V>) -> R<Frame> {
        let (x, y, z) = frame(z, x)?;
        Ok(Frame { o, x, y, z })
    }
    /// The transformed frame and scale, or None if m is not a similarity (a mirror turns the
    /// frame over: z = x' x y').
    fn transformed(&self, m: &M) -> R<Option<(Frame, f64)>> {
        let Some((s, _)) = similarity(m) else { return Ok(None) };
        let o2 = tpoint(m, self.o);
        let x2 = unit(tvec(m, self.x))?;
        let y2 = unit(tvec(m, self.y))?;
        let z2 = cross(x2, y2);
        Ok(Some((Frame::new(o2, z2, Some(x2))?, s)))
    }
    pub fn angle_of(&self, p: V) -> f64 {
        let d = sub(p, self.o);
        dot(d, self.y).atan2(dot(d, self.x)).rem_euclid(TWO_PI)
    }
    fn flipped(&self) -> R<Frame> {
        Frame::new(self.o, mul(self.z, -1.0), Some(self.x))
    }
}

/// A B-spline: degree, poles, optional weights, distinct knots with multiplicities, evaluation
/// arrays prepared (flat knots and homogeneous poles, unrolled for a periodic curve).
#[derive(Clone, Debug)]
pub struct Bs {
    pub p: usize,
    pub poles: Vec<V>,
    pub weights: Option<Vec<f64>>,
    pub knots: Vec<f64>,
    pub mults: Vec<usize>,
    pub periodic: bool,
    pub bezier: bool,
    pub period: f64,
    flat: Vec<f64>,
    pidx: Vec<usize>,
    nloc: usize,
    hp: Vec<[f64; 4]>,
}

#[derive(Clone, Debug)]
pub enum NC {
    Line { o: V, d: V },
    Circle { f: Frame, r: f64 },
    Ellipse { f: Frame, a: f64, b: f64 },
    Hyperbola { f: Frame, a: f64, b: f64 },
    Parabola { f: Frame, fl: f64 },
    Bs(Bs),
    Offset { basis: Arc<NC>, d: f64, v: V },
    Helix { f: Frame, r: f64, a: f64, dx: f64, dy: f64, t1: f64 },
}

pub fn expand(knots: &[f64], mults: &[usize]) -> Vec<f64> {
    let mut out = Vec::new();
    for (k, m) in knots.iter().zip(mults) {
        for _ in 0..*m {
            out.push(*k);
        }
    }
    out
}

/// Index k with flat[k] <= u < flat[k + 1], p <= k <= n (n = number of poles - 1).
pub fn find_span(flat: &[f64], p: usize, n: usize, u: f64) -> usize {
    if u >= flat[n + 1] {
        return n;
    }
    if u <= flat[p] {
        return p;
    }
    // bisect_right on flat[p..n+1]
    let (mut lo, mut hi) = (p, n + 1);
    while lo < hi {
        let mid = (lo + hi) / 2;
        if u < flat[mid] { hi = mid } else { lo = mid + 1 }
    }
    lo - 1
}

/// Values and derivatives up to order n of the p + 1 basis functions nonzero on span k
/// (Piegl-Tiller A2.3).
pub fn basis_ders(flat: &[f64], k: usize, u: f64, p: usize, n: usize) -> Vec<Vec<f64>> {
    let mut ndu = vec![vec![0.0; p + 1]; p + 1];
    let mut left = vec![0.0; p + 1];
    let mut right = vec![0.0; p + 1];
    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = u - flat[k + 1 - j];
        right[j] = flat[k + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = if ndu[j][r] != 0.0 { ndu[r][j - 1] / ndu[j][r] } else { 0.0 };
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }
    let mut ders = vec![vec![0.0; p + 1]; n + 1];
    for j in 0..=p {
        ders[0][j] = ndu[j][p];
    }
    if n == 0 {
        return ders;
    }
    let mut a = vec![vec![0.0; p + 1]; 2];
    for r in 0..=p as i64 {
        let (mut s1, mut s2) = (0usize, 1usize);
        a[0][0] = 1.0;
        for kk in 1..=n as i64 {
            let mut d = 0.0;
            let (rk, pk) = (r - kk, p as i64 - kk);
            if r >= kk {
                let den = ndu[(pk + 1) as usize][rk as usize];
                a[s2][0] = if den != 0.0 { a[s1][0] / den } else { 0.0 };
                d = a[s2][0] * ndu[rk as usize][pk as usize];
            }
            let j1 = if rk >= -1 { 1 } else { -rk };
            let j2 = if r - 1 <= pk { kk - 1 } else { p as i64 - r };
            let mut j = j1;
            while j <= j2 {
                let den = ndu[(pk + 1) as usize][(rk + j) as usize];
                a[s2][j as usize] = if den != 0.0 { (a[s1][j as usize] - a[s1][(j - 1) as usize]) / den } else { 0.0 };
                d += a[s2][j as usize] * ndu[(rk + j) as usize][pk as usize];
                j += 1;
            }
            if r <= pk {
                let den = ndu[(pk + 1) as usize][r as usize];
                a[s2][kk as usize] = if den != 0.0 { -a[s1][(kk - 1) as usize] / den } else { 0.0 };
                d += a[s2][kk as usize] * ndu[r as usize][pk as usize];
            }
            ders[kk as usize][r as usize] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }
    let mut r = p as f64;
    for kk in 1..=n {
        for j in 0..=p {
            ders[kk][j] *= r;
        }
        r *= (p as f64) - (kk as f64);
    }
    ders
}

fn binom(n: usize, k: usize) -> f64 {
    let mut r = 1.0;
    for i in 0..k {
        r = r * (n - i) as f64 / (i + 1) as f64;
    }
    r
}

pub fn compress(flat: &[f64], tol: f64) -> (Vec<f64>, Vec<usize>) {
    let (mut knots, mut mults): (Vec<f64>, Vec<usize>) = (Vec::new(), Vec::new());
    for &k in flat {
        if !knots.is_empty() && (k - knots[knots.len() - 1]).abs() <= tol {
            *mults.last_mut().unwrap() += 1;
        } else {
            knots.push(k);
            mults.push(1);
        }
    }
    (knots, mults)
}

/// Boehm insertion of u once into (flat, homogeneous poles).
fn insert_knot(flat: &[f64], hp: &[[f64; 4]], p: usize, u: f64) -> (Vec<f64>, Vec<[f64; 4]>) {
    let n = hp.len() - 1;
    let mut k = find_span(flat, p, n, u);
    if u == flat[n + 1] {
        k = n;
        while k > p && flat[k] == u {
            k -= 1;
        }
    }
    let mut new = Vec::with_capacity(hp.len() + 1);
    for i in 0..=(k - p) {
        new.push(hp[i]);
    }
    for i in (k - p + 1)..=k {
        let den = flat[i + p] - flat[i];
        let a = if den != 0.0 { (u - flat[i]) / den } else { 0.0 };
        let mut q = [0.0; 4];
        for c in 0..4 {
            q[c] = a * hp[i][c] + (1.0 - a) * hp[i - 1][c];
        }
        new.push(q);
    }
    for i in k..=n {
        new.push(hp[i]);
    }
    let mut flat2 = flat[..=k].to_vec();
    flat2.push(u);
    flat2.extend_from_slice(&flat[k + 1..]);
    (flat2, new)
}

fn bezier_elevate(q: &[[f64; 4]]) -> Vec<[f64; 4]> {
    let n = q.len() - 1;
    let mut out = vec![q[0]];
    for i in 1..=n {
        let a = i as f64 / (n + 1) as f64;
        let mut r = [0.0; 4];
        for c in 0..4 {
            r[c] = a * q[i - 1][c] + (1.0 - a) * q[i][c];
        }
        out.push(r);
    }
    out.push(q[n]);
    out
}

fn dehom(h: &[f64; 4]) -> V {
    [h[0] / h[3], h[1] / h[3], h[2] / h[3]]
}

impl Bs {
    pub fn new(p: usize, poles: Vec<V>, weights: Option<Vec<f64>>, knots: Vec<f64>, mults: Vec<usize>, periodic: bool) -> R<Bs> {
        let weights = weights.filter(|w| !w.iter().all(|x| (x - 1.0).abs() < 1e-15));
        if let Some(w) = &weights {
            if w.len() != poles.len() {
                return Err("B-spline: one weight per pole".into());
            }
        }
        if knots.len() != mults.len() || knots.len() < 2 || p < 1 {
            return Err("B-spline: knots and multiplicities differ in number".into());
        }
        let mut b = Bs { p, poles, weights, knots, mults, periodic, bezier: false, period: 0.0, flat: vec![], pidx: vec![], nloc: 0, hp: vec![] };
        b.prep()?;
        Ok(b)
    }

    pub fn bezier(poles: Vec<V>, weights: Option<Vec<f64>>) -> R<Bs> {
        let n = poles.len();
        if n < 2 {
            return Err("Bezier: at least two poles".into());
        }
        let mut b = Bs::new(n - 1, poles, weights, vec![0.0, 1.0], vec![n, n], false)?;
        b.bezier = true;
        Ok(b)
    }

    fn prep(&mut self) -> R<()> {
        let p = self.p;
        let n = self.poles.len();
        if self.periodic {
            let t = self.knots[self.knots.len() - 1] - self.knots[0];
            self.period = t;
            let one = expand(&self.knots[..self.knots.len() - 1], &self.mults[..self.mults.len() - 1]);
            if one.len() != n {
                return Err("periodic B-spline: poles do not match the knots".into());
            }
            let s = p as i64 - self.mults[0] as i64 + 1;
            let (jmin, jmax) = (-s - p as i64 - 2, n as i64 + p as i64 + 2);
            let tj = |j: i64| {
                let q = j.div_euclid(n as i64);
                let r = j.rem_euclid(n as i64);
                one[r as usize] + q as f64 * t
            };
            self.flat = (jmin..=jmax).map(tj).collect();
            self.pidx = (jmin..=(jmax - p as i64 - 1)).map(|j| (j + s).rem_euclid(n as i64) as usize).collect();
            self.nloc = self.pidx.len() - 1;
        } else {
            self.flat = expand(&self.knots, &self.mults);
            if self.flat.len() != n + p + 1 {
                return Err(format!("B-spline: {n} poles, degree {p} and {} flat knots do not agree", self.flat.len()));
            }
            self.pidx = (0..n).collect();
            self.nloc = n - 1;
        }
        let w = &self.weights;
        self.hp = self
            .poles
            .iter()
            .enumerate()
            .map(|(i, q)| {
                let wi = w.as_ref().map(|w| w[i]).unwrap_or(1.0);
                [q[0] * wi, q[1] * wi, q[2] * wi, wi]
            })
            .collect();
        Ok(())
    }

    pub fn first(&self) -> f64 {
        self.knots[0]
    }
    pub fn last(&self) -> f64 {
        self.knots[self.knots.len() - 1]
    }
    pub fn flat_knots(&self) -> Vec<f64> {
        expand(&self.knots, &self.mults)
    }

    pub fn continuity(&self) -> i32 {
        let inner: &[usize] = if self.periodic { &self.mults } else { &self.mults[1..self.mults.len() - 1] };
        match inner.iter().max() {
            None => 99,
            Some(m) => self.p as i32 - *m as i32,
        }
    }

    pub fn breaks(&self, u0: f64, u1: f64) -> Vec<f64> {
        let (lo, hi) = (u0.min(u1), u0.max(u1));
        let mut out = Vec::new();
        if self.periodic {
            let t = self.period;
            let k0 = ((lo - self.knots[0]) / t).floor() as i64 - 1;
            let cnt = ((hi - lo) / t) as i64 + 3;
            for c in k0..k0 + cnt {
                for k in &self.knots[..self.knots.len() - 1] {
                    let v = k + c as f64 * t;
                    if lo < v && v < hi {
                        out.push(v);
                    }
                }
            }
        } else {
            out = self.knots.iter().cloned().filter(|k| lo < *k && *k < hi).collect();
        }
        out.sort_by(|a, b| a.total_cmp(b));
        out
    }

    fn wrap(&self, u: f64) -> f64 {
        if self.periodic {
            let t = self.period;
            let f = self.knots[0];
            let q = ((u - f) / t).floor();
            let mut u2 = u - q * t;
            if u2 >= f + t {
                u2 -= t;
            }
            return u2;
        }
        u
    }

    pub fn dn(&self, u: f64, n: usize) -> Vec<V> {
        let p = self.p;
        let u = self.wrap(u);
        let k = find_span(&self.flat, p, self.nloc, u);
        let nd = n.min(p);
        let ders = basis_ders(&self.flat, k, u, p, nd);
        let mut a: Vec<[f64; 4]> = Vec::with_capacity(n + 1);
        for row in ders.iter().take(nd + 1) {
            let mut s = [0.0; 4];
            for (j, c) in row.iter().enumerate() {
                if *c != 0.0 {
                    let q = self.hp[self.pidx[k - p + j]];
                    for t in 0..4 {
                        s[t] += c * q[t];
                    }
                }
            }
            a.push(s);
        }
        for _ in nd + 1..=n {
            a.push([0.0; 4]);
        }
        if self.weights.is_none() {
            return a.iter().map(|x| [x[0], x[1], x[2]]).collect();
        }
        let w0 = a[0][3];
        let mut out: Vec<V> = Vec::with_capacity(n + 1);
        for kk in 0..=n {
            let mut v = [a[kk][0], a[kk][1], a[kk][2]];
            for i in 1..=kk {
                v = sub(v, mul(out[kk - i], binom(kk, i) * a[i][3]));
            }
            out.push(mul(v, 1.0 / w0));
        }
        out
    }

    pub fn reversed(&self) -> R<Bs> {
        let (f, l) = (self.first(), self.last());
        let knots: Vec<f64> = self.knots.iter().rev().map(|k| f + l - k).collect();
        let mults: Vec<usize> = self.mults.iter().rev().cloned().collect();
        let poles: Vec<V> = self.poles.iter().rev().cloned().collect();
        let weights = self.weights.as_ref().map(|w| w.iter().rev().cloned().collect());
        if self.bezier {
            return Bs::bezier(poles, weights);
        }
        let b = Bs::new(self.p, poles, weights, knots, mults, self.periodic)?;
        if self.periodic {
            return realign_periodic(b, self);
        }
        Ok(b)
    }

    pub fn rev_param(&self, u: f64) -> f64 {
        self.first() + self.last() - u
    }

    pub fn transformed(&self, m: &M) -> R<Bs> {
        let poles = self.poles.iter().map(|q| tpoint(m, *q)).collect();
        if self.bezier {
            return Bs::bezier(poles, self.weights.clone());
        }
        Bs::new(self.p, poles, self.weights.clone(), self.knots.clone(), self.mults.clone(), self.periodic)
    }

    /// The same curve as a plain (not Bezier, not periodic) clamped B-spline.
    pub fn plain(&self) -> R<Bs> {
        let b = self.unperiodic()?;
        Bs::new(b.p, b.poles.clone(), b.weights.clone(), b.knots.clone(), b.mults.clone(), false)
    }

    pub fn unperiodic(&self) -> R<Bs> {
        if !self.periodic {
            return Ok(self.clone());
        }
        self.segment(self.first(), self.last())
    }

    fn clamped_local(&self, u0: f64, u1: f64) -> (Vec<f64>, Vec<[f64; 4]>) {
        let p = self.p;
        if !self.periodic {
            return (self.flat.clone(), self.hp.clone());
        }
        let t = self.period;
        let n = self.poles.len() as i64;
        let one = expand(&self.knots[..self.knots.len() - 1], &self.mults[..self.mults.len() - 1]);
        let s = p as i64 - self.mults[0] as i64 + 1;
        let f = self.knots[0];
        let c0 = ((u0.min(u1) - f) / t).floor() as i64 - 1;
        let c1 = ((u0.max(u1) - f) / t).floor() as i64 + 2;
        let (jmin, jmax) = (c0 * n - s - p as i64 - 1, c1 * n + p as i64 + 1);
        let tj = |j: i64| one[j.rem_euclid(n) as usize] + j.div_euclid(n) as f64 * t;
        let flat = (jmin..=jmax).map(tj).collect();
        let hp = (jmin..(jmax - p as i64)).map(|j| self.hp[(j + s).rem_euclid(n) as usize]).collect();
        (flat, hp)
    }

    /// The stretch [u0, u1] as a clamped B-spline with the same parameter.
    pub fn segment(&self, u0: f64, u1: f64) -> R<Bs> {
        let (u0, u1) = if u1 < u0 { (u1, u0) } else { (u0, u1) };
        let p = self.p;
        let (mut flat, mut hp) = self.clamped_local(u0, u1);
        let near = |k: f64, u: f64| (k - u).abs() <= 1e-14 * u.abs().max(1.0);
        for u in [u0, u1] {
            let have = flat.iter().filter(|k| near(**k, u)).count();
            for _ in 0..p.saturating_sub(have) {
                let (f2, h2) = insert_knot(&flat, &hp, p, u);
                flat = f2;
                hp = h2;
            }
        }
        let flat: Vec<f64> = flat.iter().map(|&k| if near(k, u0) { u0 } else if near(k, u1) { u1 } else { k }).collect();
        let i0 = flat.iter().position(|k| *k == u0).ok_or("segment: start outside the curve")?;
        let cnt0 = flat.iter().filter(|k| **k == u0).count();
        let first_u1 = flat.iter().position(|k| *k == u1).ok_or("segment: end outside the curve")?;
        let a = (i0 + cnt0) as i64 - 1 - p as i64;
        let b = first_u1 as i64 - 1;
        if a < 0 || b < a || b as usize >= hp.len() {
            return Err("segment: stretch outside the curve".into());
        }
        let poles_h = &hp[a as usize..=b as usize];
        let mut new_flat = vec![u0; p + 1];
        new_flat.extend_from_slice(&flat[i0 + cnt0..first_u1]);
        new_flat.extend(std::iter::repeat(u1).take(p + 1));
        let (knots, mults) = compress(&new_flat, 0.0);
        let poles = poles_h.iter().map(dehom).collect();
        let weights = self.weights.as_ref().map(|_| poles_h.iter().map(|q| q[3]).collect());
        Bs::new(p, poles, weights, knots, mults, false)
    }

    /// [(u0, u1, homogeneous control points)] of each knot span.
    pub fn bezier_segments(&self) -> R<Vec<(f64, f64, Vec<[f64; 4]>)>> {
        let b = self.unperiodic()?;
        let p = b.p;
        let (mut flat, mut hp) = (b.flat.clone(), b.hp.clone());
        for &k in &b.knots[1..b.knots.len() - 1] {
            let have = flat.iter().filter(|x| **x == k).count();
            for _ in 0..p.saturating_sub(have) {
                let (f2, h2) = insert_knot(&flat, &hp, p, k);
                flat = f2;
                hp = h2;
            }
        }
        let mut out = Vec::new();
        for i in 0..b.knots.len() - 1 {
            out.push((b.knots[i], b.knots[i + 1], hp[i * p..i * p + p + 1].to_vec()));
        }
        Ok(out)
    }

    /// Degree raised to `degree` (via Bezier segments).
    pub fn elevated(&self, degree: usize) -> R<Bs> {
        if degree <= self.p {
            return Ok(self.clone());
        }
        let b = self.unperiodic()?;
        let segs = b.bezier_segments()?;
        let (mut poles, mut ws) = (Vec::new(), Vec::new());
        let mut knots = vec![b.first()];
        let mut mults = vec![degree + 1];
        for (_, a1, h) in segs {
            let mut q = h;
            for _ in 0..degree - b.p {
                q = bezier_elevate(&q);
            }
            let skip = if poles.is_empty() { 0 } else { 1 };
            for x in &q[skip..] {
                poles.push(dehom(x));
                ws.push(x[3]);
            }
            knots.push(a1);
            mults.push(degree);
        }
        *mults.last_mut().unwrap() = degree + 1;
        Bs::new(degree, poles, b.weights.as_ref().map(|_| ws), knots, mults, false)
    }
}

/// b has the right poles, knots and multiplicities but maybe a shifted pole alignment: shift the
/// poles cyclically until b(u) == src(rev(u)).
fn realign_periodic(b: Bs, src: &Bs) -> R<Bs> {
    let n = b.poles.len();
    let u = b.first() + 0.37 * b.period;
    let target = src.dn(src.rev_param(u), 0)[0];
    for s in 0..n {
        let mut poles = b.poles[s..].to_vec();
        poles.extend_from_slice(&b.poles[..s]);
        let weights = b.weights.as_ref().map(|w| {
            let mut x = w[s..].to_vec();
            x.extend_from_slice(&w[..s]);
            x
        });
        let c = Bs::new(b.p, poles, weights, b.knots.clone(), b.mults.clone(), true)?;
        if dist(c.dn(u, 0)[0], target) < 1e-9 * norm(target).max(1.0) {
            return Ok(c);
        }
    }
    Err("reversed periodic B-spline: no pole alignment reproduces the curve".into())
}

/// One rational quadratic arc from p0 (tangent t0) to p2 (tangent t2) through pm.
fn conic_rational_quadratic(p0: V, t0: V, p2: V, t2: V, pm: V) -> R<Bs> {
    let n = cross(t0, t2);
    let nn = dot(n, n);
    let (p1, w) = if nn < 1e-30 {
        (mul(add(p0, p2), 0.5), 1.0)
    } else {
        let s = dot(cross(sub(p2, p0), t2), n) / nn;
        let p1 = add(p0, mul(t0, s));
        let m = mul(add(p0, p2), 0.5);
        let d1 = sub(p1, m);
        let dm = sub(pm, m);
        let den = dot(d1, d1);
        let ratio = if den > 0.0 { dot(dm, d1) / den } else { 0.0 };
        (p1, if ratio < 1.0 { ratio / (1.0 - ratio) } else { 1e6 })
    };
    Bs::new(2, vec![p0, p1, p2], Some(vec![1.0, w, 1.0]), vec![0.0, 1.0], vec![3, 3], false)
}

/// An elliptic arc (circle when a == b) as an exact rational quadratic B-spline, at most a
/// quarter turn per segment; the knots are the conic's angles at the segment ends.
fn conic_arc_bspline(f: &Frame, u0: f64, u1: f64, a: f64, b: f64) -> R<Bs> {
    let at = |t: f64| lin(&[(1.0, f.o), (a * t.cos(), f.x), (b * t.sin(), f.y)]);
    let span = u1 - u0;
    let nseg = ((span.abs() / (std::f64::consts::PI / 2.0) - 1e-9).ceil() as i64).max(1) as usize;
    let da = span / nseg as f64;
    let w1 = (da / 2.0).cos();
    let (mut poles, mut weights) = (Vec::new(), Vec::new());
    let (mut knots, mut mults) = (vec![u0], vec![3usize]);
    for i in 0..nseg {
        let t0 = u0 + i as f64 * da;
        let t2 = t0 + da;
        let tm = (t0 + t2) / 2.0;
        let pc = lin(&[(1.0, f.o), (a * tm.cos() / w1, f.x), (b * tm.sin() / w1, f.y)]);
        if i == 0 {
            poles.push(at(t0));
            weights.push(1.0);
        }
        poles.push(pc);
        weights.push(w1);
        poles.push(at(t2));
        weights.push(1.0);
        knots.push(t2);
        mults.push(2);
    }
    *mults.last_mut().unwrap() = 3;
    Bs::new(2, poles, Some(weights), knots, mults, false)
}

impl NC {
    pub fn periodic(&self) -> bool {
        match self {
            NC::Circle { .. } | NC::Ellipse { .. } => true,
            NC::Bs(b) => b.periodic,
            NC::Offset { basis, .. } => basis.periodic(),
            _ => false,
        }
    }

    pub fn period(&self) -> f64 {
        match self {
            NC::Circle { .. } | NC::Ellipse { .. } => TWO_PI,
            NC::Bs(b) => b.period,
            NC::Offset { basis, .. } => basis.period(),
            _ => 0.0,
        }
    }

    pub fn first(&self) -> f64 {
        match self {
            NC::Circle { .. } | NC::Ellipse { .. } => 0.0,
            NC::Bs(b) => b.first(),
            NC::Offset { basis, .. } => basis.first(),
            NC::Helix { .. } => 0.0,
            _ => -INF,
        }
    }

    pub fn last(&self) -> f64 {
        match self {
            NC::Circle { .. } | NC::Ellipse { .. } => TWO_PI,
            NC::Bs(b) => b.last(),
            NC::Offset { basis, .. } => basis.last(),
            NC::Helix { t1, .. } => *t1,
            _ => INF,
        }
    }

    pub fn continuity(&self) -> i32 {
        match self {
            NC::Bs(b) => b.continuity(),
            _ => 99,
        }
    }

    pub fn breaks(&self, u0: f64, u1: f64) -> Vec<f64> {
        match self {
            NC::Bs(b) => b.breaks(u0, u1),
            _ => vec![],
        }
    }

    pub fn d0(&self, u: f64) -> V {
        match self {
            NC::Line { o, d } => [o[0] + d[0] * u, o[1] + d[1] * u, o[2] + d[2] * u],
            NC::Circle { f, r } => {
                let (c, s) = (u.cos(), u.sin());
                lin(&[(1.0, f.o), (r * c, f.x), (r * s, f.y)])
            }
            _ => self.dn(u, 0)[0],
        }
    }

    /// The point and derivatives up to order n at u.
    pub fn dn(&self, u: f64, n: usize) -> Vec<V> {
        let cyc = |k: usize, c: f64, s: f64| -> (f64, f64) {
            match (k - 1) % 4 {
                0 => (-s, c),
                1 => (-c, -s),
                2 => (s, -c),
                _ => (c, s),
            }
        };
        match self {
            NC::Line { o, d } => {
                let mut out = vec![add(*o, mul(*d, u))];
                if n >= 1 {
                    out.push(*d);
                }
                for _ in 2..=n {
                    out.push([0.0; 3]);
                }
                out
            }
            NC::Circle { f, r } => {
                let (c, s) = (u.cos(), u.sin());
                let mut out = vec![lin(&[(1.0, f.o), (r * c, f.x), (r * s, f.y)])];
                for k in 1..=n {
                    let (a, b) = cyc(k, c, s);
                    out.push(lin(&[(r * a, f.x), (r * b, f.y)]));
                }
                out
            }
            NC::Ellipse { f, a, b } => {
                let (c, s) = (u.cos(), u.sin());
                let mut out = vec![lin(&[(1.0, f.o), (a * c, f.x), (b * s, f.y)])];
                for k in 1..=n {
                    let (p, q) = cyc(k, c, s);
                    out.push(lin(&[(a * p, f.x), (b * q, f.y)]));
                }
                out
            }
            NC::Hyperbola { f, a, b } => {
                let (ch, sh) = (u.cosh(), u.sinh());
                let mut out = vec![lin(&[(1.0, f.o), (a * ch, f.x), (b * sh, f.y)])];
                for k in 1..=n {
                    out.push(if k % 2 == 1 { lin(&[(a * sh, f.x), (b * ch, f.y)]) } else { lin(&[(a * ch, f.x), (b * sh, f.y)]) });
                }
                out
            }
            NC::Parabola { f, fl } => {
                let k = 1.0 / (4.0 * fl);
                let mut out = vec![lin(&[(1.0, f.o), (u * u * k, f.x), (u, f.y)])];
                if n >= 1 {
                    out.push(lin(&[(2.0 * u * k, f.x), (1.0, f.y)]));
                }
                if n >= 2 {
                    out.push(mul(f.x, 2.0 * k));
                }
                for _ in 3..=n {
                    out.push([0.0; 3]);
                }
                out
            }
            NC::Bs(b) => b.dn(u, n),
            NC::Offset { basis, d, v } => offset_dn(basis, *d, *v, u, n),
            NC::Helix { f, r, a, dx, dy, .. } => {
                let (sa, ca) = (a.sin(), a.cos());
                let (uu, vv) = (u * dx, u * dy);
                let rad = r + vv * sa;
                let (cu, su) = (uu.cos(), uu.sin());
                let mut out = vec![lin(&[(1.0, f.o), (rad * cu, f.x), (rad * su, f.y), (vv * ca, f.z)])];
                if n >= 1 {
                    out.push(lin(&[(dy * sa * cu - rad * dx * su, f.x), (dy * sa * su + rad * dx * cu, f.y), (dy * ca, f.z)]));
                }
                if n >= 2 {
                    out.push(lin(&[(-2.0 * dy * sa * dx * su - rad * dx * dx * cu, f.x), (2.0 * dy * sa * dx * cu - rad * dx * dx * su, f.y)]));
                }
                if n >= 3 {
                    let d3 = dx * dx * dx;
                    out.push(lin(&[(-3.0 * dy * sa * dx * dx * cu + rad * d3 * su, f.x), (-3.0 * dy * sa * dx * dx * su - rad * d3 * cu, f.y)]));
                }
                if n >= 4 {
                    // U'''' terms: rad dx^4 (cos, sin) and 4 dy sa dx^3 (sin, -cos)
                    let d4 = dx * dx * dx * dx;
                    out.push(lin(&[(4.0 * dy * sa * dx * dx * dx * su + rad * d4 * cu, f.x), (-4.0 * dy * sa * dx * dx * dx * cu + rad * d4 * su, f.y)]));
                }
                for _ in 5..=n {
                    out.push([0.0; 3]);
                }
                out
            }
        }
    }

    pub fn reversed(&self) -> R<NC> {
        Ok(match self {
            NC::Line { o, d } => NC::Line { o: *o, d: mul(*d, -1.0) },
            NC::Circle { f, r } => NC::Circle { f: f.flipped()?, r: *r },
            NC::Ellipse { f, a, b } => NC::Ellipse { f: f.flipped()?, a: *a, b: *b },
            NC::Hyperbola { f, a, b } => NC::Hyperbola { f: f.flipped()?, a: *a, b: *b },
            NC::Parabola { f, fl } => NC::Parabola { f: f.flipped()?, fl: *fl },
            NC::Bs(b) => NC::Bs(b.reversed()?),
            NC::Offset { basis, d, v } => NC::Offset { basis: Arc::new(basis.reversed()?), d: -d, v: *v },
            NC::Helix { t1, .. } => NC::Bs(crate::ncurve_ops::approximate_curve(self, 0.0, *t1, 1e-9)?.reversed()?),
        })
    }

    pub fn rev_param(&self, u: f64) -> f64 {
        match self {
            NC::Circle { .. } | NC::Ellipse { .. } => TWO_PI - u,
            NC::Bs(b) => b.rev_param(u),
            NC::Offset { basis, .. } => basis.rev_param(u),
            NC::Helix { t1, .. } => t1 - u,
            _ => -u,
        }
    }

    /// The parameter factor of a transform (the native parameter of a line is its length).
    pub fn param_scale(&self, m: &M) -> f64 {
        match self {
            NC::Line { d, .. } => norm(tvec(m, *d)),
            NC::Parabola { .. } => similarity(m).map(|s| s.0).unwrap_or(1.0),
            _ => 1.0,
        }
    }

    /// The stretch [u0, u1] transformed, with its range on the result. A transform that is not
    /// a similarity turns a conic's stretch into a B-spline over its own parameter (the stretch,
    /// not the whole conic) and a helix's into a cubic approximation with the same parameter.
    pub fn transformed(&self, m: &M, u0: f64, u1: f64) -> R<(NC, f64, f64)> {
        let conic = |f: &Frame, mk: &dyn Fn(Frame, f64) -> NC| -> R<(NC, f64, f64)> {
            match f.transformed(m)? {
                Some((f2, s)) => {
                    let c = mk(f2, s);
                    let k = c.param_scale_after(self, m);
                    Ok((c, u0 * k, u1 * k))
                }
                None => {
                    let b = self.to_bspline(u0, u1)?.transformed(m)?;
                    let (a, z) = (b.first(), b.last());
                    Ok((NC::Bs(b), a, z))
                }
            }
        };
        match self {
            NC::Line { o, d } => {
                let s = self.param_scale(m);
                Ok((NC::Line { o: tpoint(m, *o), d: unit(tvec(m, *d))? }, u0 * s, u1 * s))
            }
            NC::Circle { f, r } => conic(f, &|f2, s| NC::Circle { f: f2, r: r * s }),
            NC::Ellipse { f, a, b } => conic(f, &|f2, s| NC::Ellipse { f: f2, a: a * s, b: b * s }),
            NC::Hyperbola { f, a, b } => conic(f, &|f2, s| NC::Hyperbola { f: f2, a: a * s, b: b * s }),
            NC::Parabola { f, fl } => conic(f, &|f2, s| NC::Parabola { f: f2, fl: fl * s }),
            NC::Bs(b) => Ok((NC::Bs(b.transformed(m)?), u0, u1)),
            NC::Offset { basis, d, v } => {
                let (s, mirror) = similarity(m).ok_or("offset curve under a non-uniform transform")?;
                let (b2, _, _) = basis.transformed(m, u0, u1)?;
                Ok((NC::Offset { basis: Arc::new(b2), d: d * s * if mirror { -1.0 } else { 1.0 }, v: unit(tvec(m, *v))? }, u0, u1))
            }
            NC::Helix { f, r, a, dx, dy, t1 } => match similarity(m) {
                Some((s, _)) => {
                    let o2 = tpoint(m, f.o);
                    let (x2, y2, z2) = (unit(tvec(m, f.x))?, unit(tvec(m, f.y))?, unit(tvec(m, f.z))?);
                    Ok((NC::Helix { f: Frame { o: o2, x: x2, y: y2, z: z2 }, r: r * s, a: *a, dx: *dx, dy: dy * s, t1: *t1 }, u0, u1))
                }
                None => Ok((NC::Bs(crate::ncurve_ops::approximate_curve(self, u0, u1, 1e-9)?.transformed(m)?), u0, u1)),
            },
        }
    }

    /// Parameter factor of the conic `self` made from `src` by m (a parabola's u scales).
    fn param_scale_after(&self, src: &NC, m: &M) -> f64 {
        match src {
            NC::Parabola { .. } => src.param_scale(m),
            _ => 1.0,
        }
    }

    /// The stretch [u0, u1] as a (possibly rational) clamped B-spline, exact where possible.
    pub fn to_bspline(&self, u0: f64, u1: f64) -> R<Bs> {
        match self {
            NC::Line { .. } => Bs::new(1, vec![self.d0(u0), self.d0(u1)], None, vec![u0, u1], vec![2, 2], false),
            NC::Circle { f, r } => conic_arc_bspline(f, u0, u1, *r, *r),
            NC::Ellipse { f, a, b } => conic_arc_bspline(f, u0, u1, *a, *b),
            NC::Hyperbola { .. } => {
                let (p0, p2) = (self.d0(u0), self.d0(u1));
                let (t0, t2) = (self.dn(u0, 1)[1], self.dn(u1, 1)[1]);
                conic_rational_quadratic(p0, t0, p2, t2, self.d0((u0 + u1) / 2.0))
            }
            NC::Parabola { .. } => {
                let (p0, p2) = (self.d0(u0), self.d0(u1));
                let t0 = self.dn(u0, 1)[1];
                let p1 = add(p0, mul(t0, (u1 - u0) / 2.0));
                Bs::new(2, vec![p0, p1, p2], None, vec![u0, u1], vec![3, 3], false)
            }
            NC::Bs(b) => {
                if b.periodic || (u0 - b.first()).abs() > 1e-15 || (u1 - b.last()).abs() > 1e-15 {
                    b.segment(u0, u1)
                } else {
                    Ok(b.clone())
                }
            }
            NC::Offset { .. } => crate::ncurve_ops::approximate_curve(self, u0, u1, 1e-7),
            NC::Helix { .. } => crate::ncurve_ops::approximate_curve(self, u0, u1, 1e-9),
        }
    }

    /// Kernel pieces for the stretch [u0, u1] (u0 < u1), running with u.
    pub fn to_pieces(&self, u0: f64, u1: f64) -> R<Vec<(u8, Vec<f64>)>> {
        use mfcad_kernel::columns::piece_kind;
        Ok(match self {
            NC::Line { .. } => {
                let (a, b) = (self.d0(u0), self.d0(u1));
                vec![(piece_kind::LINE, vec![a[0], a[1], a[2], b[0], b[1], b[2]])]
            }
            NC::Circle { f, r } => vec![(piece_kind::ARC, vec![f.o[0], f.o[1], f.o[2], f.z[0], f.z[1], f.z[2], f.x[0], f.x[1], f.x[2], *r, u0, u1])],
            NC::Bs(b) => {
                let s = if b.periodic || (u0 - b.first()).abs() > 1e-15 || (u1 - b.last()).abs() > 1e-15 { b.segment(u0, u1)? } else { b.clone() };
                vec![nurbs_piece(&s)]
            }
            _ => vec![nurbs_piece(&self.to_bspline(u0, u1)?)],
        })
    }

    /// The conic angle of a point (circles and ellipses: the ellipse's eccentric angle).
    pub fn conic_param(&self, p: V) -> f64 {
        match self {
            NC::Ellipse { f, a, b } => {
                let d = sub(p, f.o);
                (dot(d, f.y) / b).atan2(dot(d, f.x) / a).rem_euclid(TWO_PI)
            }
            NC::Circle { f, .. } | NC::Hyperbola { f, .. } | NC::Parabola { f, .. } => f.angle_of(p),
            _ => 0.0,
        }
    }
}

/// Exact derivatives of the offset P = C + d n, n = w / |w|, w = C' x v.
fn offset_dn(basis: &NC, d: f64, v: V, u: f64, n: usize) -> Vec<V> {
    let b = basis.dn(u, n.max(2) + 1);
    let w = cross(b[1], v);
    let w1 = cross(b[2], v);
    let w2 = cross(b[3], v);
    let nw = norm(w);
    let nn = mul(w, 1.0 / nw);
    let mut out = vec![add(b[0], mul(nn, d))];
    if n >= 1 {
        let bb = dot(nn, w1);
        let n1 = mul(sub(w1, mul(nn, bb)), 1.0 / nw);
        out.push(add(b[1], mul(n1, d)));
        if n >= 2 {
            let nw1 = bb;
            let b1 = dot(n1, w1) + dot(nn, w2);
            let t = sub(sub(w2, mul(n1, bb)), mul(nn, b1));
            let n2 = sub(mul(t, 1.0 / nw), mul(sub(w1, mul(nn, bb)), nw1 / (nw * nw)));
            out.push(add(b[2], mul(n2, d)));
        }
        for _ in 3..=n {
            out.push([0.0; 3]);
        }
    }
    out
}

pub fn nurbs_piece(b: &Bs) -> (u8, Vec<f64>) {
    let mut data = vec![b.p as f64, b.poles.len() as f64];
    for (i, q) in b.poles.iter().enumerate() {
        data.extend_from_slice(&[q[0], q[1], q[2], b.weights.as_ref().map(|w| w[i]).unwrap_or(1.0)]);
    }
    data.extend(b.flat_knots());
    (mfcad_kernel::columns::piece_kind::NURBS, data)
}

/// (curve, u0, u1) for one kernel curve piece, running as the piece runs.
pub fn from_piece(kind: u8, v: &[f64]) -> R<(NC, f64, f64)> {
    use mfcad_kernel::columns::piece_kind;
    match kind {
        piece_kind::LINE => {
            let (a, b) = ([v[0], v[1], v[2]], [v[3], v[4], v[5]]);
            let ln = dist(a, b);
            if ln < 1e-300 {
                return Ok((NC::Line { o: a, d: [1.0, 0.0, 0.0] }, 0.0, 0.0));
            }
            Ok((NC::Line { o: a, d: unit(sub(b, a))? }, 0.0, ln))
        }
        piece_kind::ARC => {
            let (c, ax, xr, r, a0, a1) = ([v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]], v[9], v[10], v[11]);
            if a1 >= a0 {
                let s = (a0 / TWO_PI).floor() * TWO_PI;
                return Ok((NC::Circle { f: Frame::new(c, ax, Some(xr))?, r }, a0 - s, a1 - s));
            }
            let (b0, b1) = (-a0, -a1);
            let s = (b0 / TWO_PI).floor() * TWO_PI;
            Ok((NC::Circle { f: Frame::new(c, mul(unit(ax)?, -1.0), Some(xr))?, r }, b0 - s, b1 - s))
        }
        piece_kind::NURBS => {
            let (p, n) = (v[0] as usize, v[1] as usize);
            let pts = (0..n).map(|i| [v[2 + 4 * i], v[3 + 4 * i], v[4 + 4 * i]]).collect();
            let ws = (0..n).map(|i| v[5 + 4 * i]).collect();
            let (knots, mults) = compress(&v[2 + 4 * n..], 1e-15);
            let b = Bs::new(p, pts, Some(ws), knots, mults, false)?;
            let (f, l) = (b.first(), b.last());
            Ok((NC::Bs(b), f, l))
        }
        _ => Err(format!("unknown curve piece kind {kind}")),
    }
}

/// Concatenate clamped B-splines (end to start) into one, parameters laid end to end.
pub fn join_bsplines(parts: &[Bs]) -> R<Bs> {
    if parts.is_empty() {
        return Err("join: no curves".into());
    }
    let deg = parts.iter().map(|p| p.p).max().unwrap();
    let parts: Vec<Bs> = parts.iter().map(|p| if p.p < deg { p.elevated(deg) } else { Ok(p.clone()) }).collect::<R<_>>()?;
    let rational = parts.iter().any(|p| p.weights.is_some());
    let (mut poles, mut weights, mut knots, mut mults): (Vec<V>, Vec<f64>, Vec<f64>, Vec<usize>) = (vec![], vec![], vec![], vec![]);
    let mut cur = parts[0].first();
    for (i, b) in parts.iter().enumerate() {
        let b = b.unperiodic()?;
        let f = b.first();
        let ks: Vec<f64> = b.knots.iter().map(|k| cur + (k - f)).collect();
        let ws = b.weights.clone().unwrap_or_else(|| vec![1.0; b.poles.len()]);
        if i == 0 {
            poles.extend_from_slice(&b.poles);
            weights.extend_from_slice(&ws);
            knots.extend_from_slice(&ks);
            mults.extend_from_slice(&b.mults);
        } else {
            let sc = weights[weights.len() - 1] / ws[0];
            poles.extend_from_slice(&b.poles[1..]);
            weights.extend(ws[1..].iter().map(|w| w * sc));
            *mults.last_mut().unwrap() = deg;
            knots.extend_from_slice(&ks[1..]);
            mults.extend_from_slice(&b.mults[1..]);
        }
        cur = ks[ks.len() - 1];
    }
    Bs::new(deg, poles, if rational { Some(weights) } else { None }, knots, mults, false)
}

/// One curve for a chain of pieces: the B-spline through all of them (C0 at the joins).
pub fn compose(pieces: &[(u8, &[f64])]) -> R<Bs> {
    let mut parts = Vec::new();
    for (k, v) in pieces {
        let (c, a, b) = from_piece(*k, v)?;
        let bs = match c {
            NC::Bs(b) => b,
            _ => c.to_bspline(a, b)?,
        };
        parts.push(bs.unperiodic()?);
    }
    join_bsplines(&parts)
}
