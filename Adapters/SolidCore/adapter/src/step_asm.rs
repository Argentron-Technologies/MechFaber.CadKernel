//! STEP assemblies with names, colours, curves, points and units (step 6b-rest), moved from the
//! fork's `_exchange_step.py`: the writer of build123d's product tree around the kernel's B-rep
//! items, and the reader of a file's product tree (names, placements, colours, curve sets, unit)
//! around the kernel's solids.
//!
//! Writing follows the files build123d writes (AP242): one product per node, assemblies placing
//! their children by NEXT_ASSEMBLY_USAGE_OCCURRENCEs, a STYLED_ITEM per item with the node's colour
//! (DRAUGHTING_PRE_DEFINED_COLOUR for the predefined ones, else COLOUR_RGB, SURFACE_STYLE_TRANSPARENT
//! below full opacity), curves as GEOMETRIC_CURVE_SETs, points as a GEOMETRIC_SET, the length unit
//! (SI prefixes, inch and foot as CONVERSION_BASED_UNITs) and names written as UTF-8.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::PI;

use mfcad_kernel::{EdgePieces, ErrorCode, KResult, KernelError, Placement, Shape, StepNodeOut, StepProductRead, StepTreeRead};
use solidcore_record::step::p21::{self, Entity, Exchange, Param};

use crate::err::code;
use crate::pieces::{cross, Piece, V3};
use crate::SolidcoreKernel;

const ITEM_KINDS: [&str; 4] = ["MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS", "SHELL_BASED_SURFACE_MODEL", "FACETED_BREP"];
const PREDEFINED: [([f64; 3], &str); 8] = [
    ([1.0, 0.0, 0.0], "red"),
    ([0.0, 1.0, 0.0], "green"),
    ([0.0, 0.0, 1.0], "blue"),
    ([1.0, 1.0, 0.0], "yellow"),
    ([1.0, 0.0, 1.0], "magenta"),
    ([0.0, 1.0, 1.0], "cyan"),
    ([0.0, 0.0, 0.0], "black"),
    ([1.0, 1.0, 1.0], "white"),
];

/// Millimetres per file unit of a unit name (MM, MC, CM, M, IN, FT).
pub(crate) fn unit_scale(name: &str) -> Option<f64> {
    Some(match name {
        "MM" => 1.0,
        "MC" => 1e-3,
        "CM" => 10.0,
        "M" => 1000.0,
        "IN" => 25.4,
        "FT" => 304.8,
        _ => return None,
    })
}

fn failed(why: impl Into<String>) -> KernelError {
    code(ErrorCode::Failed, "StepExport", format!("write_step: {}", why.into()))
}

// ============================================================================ text

/// A STEP string literal; non-ASCII text written as UTF-8 (as OCCT does).
fn q(s: &str) -> String {
    format!("'{}'", s.replace('\\', "\\\\").replace('\'', "''"))
}

/// A STEP real as Python's repr gives it (`0.`, `25.4`, `1.E-7`).
fn f(x: f64) -> String {
    if x == 0.0 {
        return "0.".into();
    }
    let r = format!("{x:?}");
    if let Some((mant, exp)) = r.split_once(['e', 'E']) {
        let mant = if mant.contains('.') { mant.to_string() } else { format!("{mant}.") };
        return format!("{mant}E{}", exp.parse::<i32>().unwrap_or(0));
    }
    if r.contains('.') {
        r
    } else {
        format!("{r}.")
    }
}

fn pt(p: V3) -> String {
    format!("({},{},{})", f(p[0]), f(p[1]), f(p[2]))
}

/// `#n` references of a kernel-written entity text shifted by `base` (quoted text left alone).
fn shifted(line: &str, base: u64) -> String {
    let mut out = String::with_capacity(line.len() + 8);
    let mut chars = line.chars().peekable();
    let mut quote = false;
    while let Some(c) = chars.next() {
        if quote {
            out.push(c);
            if c == '\'' {
                if chars.peek() == Some(&'\'') {
                    out.push(chars.next().expect("a quote"));
                } else {
                    quote = false;
                }
            }
            continue;
        }
        if c == '\'' {
            quote = true;
            out.push(c);
            continue;
        }
        if c == '#' {
            let mut n = String::new();
            while let Some(d) = chars.peek().filter(|d| d.is_ascii_digit()) {
                n.push(*d);
                chars.next();
            }
            match n.parse::<u64>() {
                Ok(v) => out.push_str(&format!("#{}", v + base)),
                Err(_) => out.push('#'),
            }
            continue;
        }
        out.push(c);
    }
    out
}

// ============================================================================ writer

struct Writer {
    ents: Vec<String>,
    scale: f64,
    app: usize,
    pctx: usize,
    pdctx: usize,
    length: usize,
    ctx: usize,
    origin: usize,
    products: Vec<usize>,
    styled: Vec<usize>,
    colours: HashMap<[i64; 3], usize>,
    nauo: usize,
}

impl Writer {
    fn add(&mut self, text: String) -> usize {
        self.ents.push(text);
        self.ents.len()
    }

    fn new(unit: &str, scale: f64) -> Writer {
        let mut w = Writer {
            ents: Vec::new(),
            scale,
            app: 0,
            pctx: 0,
            pdctx: 0,
            length: 0,
            ctx: 0,
            origin: 0,
            products: Vec::new(),
            styled: Vec::new(),
            colours: HashMap::new(),
            nauo: 0,
        };
        w.app = w.add("APPLICATION_CONTEXT('managed model based 3d engineering')".into());
        w.add(format!("APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2014,#{})", w.app));
        w.pctx = w.add(format!("PRODUCT_CONTEXT('',#{},'mechanical')", w.app));
        w.pdctx = w.add(format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{},'design')", w.app));
        w.length = w.length_unit(unit);
        let angle = w.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))".into());
        let solid_angle = w.add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())".into());
        let unc = w.add(format!(
            "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{},'distance_accuracy_value','confusion accuracy')",
            f(1e-7 / scale),
            w.length
        ));
        w.ctx = w.add(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{},#{angle},#{solid_angle}))REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'))",
            w.length
        ));
        w.origin = w.axis([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        w
    }

    fn length_unit(&mut self, unit: &str) -> usize {
        let prefix = match unit {
            "MM" => Some(".MILLI."),
            "MC" => Some(".MICRO."),
            "CM" => Some(".CENTI."),
            "M" => Some("$"),
            _ => None,
        };
        if let Some(p) = prefix {
            return self.add(format!("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT({p},.METRE.))"));
        }
        let mm = self.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))".into());
        let dims = self.add("DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.)".into());
        let name = if unit == "IN" { "INCH" } else { "FOOT" };
        let lm = self.add(format!("LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{mm})", f(unit_scale(unit).unwrap_or(1.0))));
        self.add(format!("(CONVERSION_BASED_UNIT('{name}',#{lm})LENGTH_UNIT()NAMED_UNIT(#{dims}))"))
    }

    fn point(&mut self, p: V3) -> usize {
        self.add(format!("CARTESIAN_POINT('',{})", pt(p)))
    }

    fn dir(&mut self, d: V3) -> usize {
        self.add(format!("DIRECTION('',{})", pt(d)))
    }

    fn axis(&mut self, p: V3, z: V3, x: V3) -> usize {
        let (a, b, c) = (self.point(p), self.dir(z), self.dir(x));
        self.add(format!("AXIS2_PLACEMENT_3D('',#{a},#{b},#{c})"))
    }

    fn axis_of(&mut self, m: &Placement) -> usize {
        let r = |i: usize, j: usize| m.m[4 * i + j];
        let s = self.scale;
        self.axis([r(0, 3) / s, r(1, 3) / s, r(2, 3) / s], [r(0, 2), r(1, 2), r(2, 2)], [r(0, 0), r(1, 0), r(2, 0)])
    }

    /// (product definition, representation) of a new product.
    fn product(&mut self, name: &str, rep_kind: &str, items: &[usize]) -> (usize, usize) {
        let p = self.add(format!("PRODUCT({},{},'',(#{}))", q(name), q(name), self.pctx));
        self.products.push(p);
        let pdf = self.add(format!("PRODUCT_DEFINITION_FORMATION('','',#{p})"));
        let pd = self.add(format!("PRODUCT_DEFINITION('design','',#{pdf},#{})", self.pdctx));
        let pds = self.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{pd})"));
        let refs: Vec<String> = items.iter().chain(std::iter::once(&self.origin)).map(|i| format!("#{i}")).collect();
        let rep = self.add(format!("{rep_kind}({},({}),#{})", q(name), refs.join(","), self.ctx));
        self.add(format!("SHAPE_DEFINITION_REPRESENTATION(#{pds},#{rep})"));
        (pd, rep)
    }

    fn instance(&mut self, parent: (usize, usize), child: (usize, usize), place: usize, name: &str) {
        self.nauo += 1;
        let nauo = self.add(format!("NEXT_ASSEMBLY_USAGE_OCCURRENCE('{}',{},'',#{},#{},$)", self.nauo, q(name), parent.0, child.0));
        let pds = self.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{nauo})"));
        let idt = self.add(format!("ITEM_DEFINED_TRANSFORMATION('','',#{},#{place})", self.origin));
        let rr = self.add(format!(
            "(REPRESENTATION_RELATIONSHIP('','',#{},#{})REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{idt})SHAPE_REPRESENTATION_RELATIONSHIP())",
            child.1, parent.1
        ));
        self.add(format!("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{rr},#{pds})"));
    }

    fn colour(&mut self, rgb: [f64; 3]) -> usize {
        let key = rgb.map(|c| (c * 1e9).round() as i64);
        if let Some(c) = self.colours.get(&key) {
            return *c;
        }
        let id = match PREDEFINED.iter().find(|(p, _)| *p == rgb) {
            Some((_, name)) => self.add(format!("DRAUGHTING_PRE_DEFINED_COLOUR('{name}')")),
            None => self.add(format!("COLOUR_RGB('',{},{},{})", f(rgb[0]), f(rgb[1]), f(rgb[2]))),
        };
        self.colours.insert(key, id);
        id
    }

    fn style(&mut self, item: usize, colour: Option<[f64; 4]>, curve: bool) {
        let Some([r, g, b, a]) = colour else { return };
        let col = self.colour([r, g, b]);
        let fill = self.add(format!("FILL_AREA_STYLE_COLOUR('',#{col})"));
        let fa = self.add(format!("FILL_AREA_STYLE('',(#{fill}))"));
        let ssfa = self.add(format!("SURFACE_STYLE_FILL_AREA(#{fa})"));
        let mut side = vec![format!("#{ssfa}")];
        if a < 1.0 {
            side.push(format!("#{}", self.add(format!("SURFACE_STYLE_TRANSPARENT({})", f(1.0 - a)))));
        }
        let sss = self.add(format!("SURFACE_SIDE_STYLE('',({}))", side.join(",")));
        let ssu = self.add(format!("SURFACE_STYLE_USAGE(.BOTH.,#{sss})"));
        let mut styles = vec![format!("#{ssu}")];
        if curve {
            let font = self.add("DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous')".into());
            styles.push(format!("#{}", self.add(format!("CURVE_STYLE('',#{font},POSITIVE_LENGTH_MEASURE(0.1),#{col})"))));
        }
        let psa = self.add(format!("PRESENTATION_STYLE_ASSIGNMENT(({}))", styles.join(",")));
        let s = self.add(format!("STYLED_ITEM('color',(#{psa}),#{item})"));
        self.styled.push(s);
    }

    fn trim(&mut self, curve: usize, p0: V3, p1: V3, t0: f64, t1: f64) -> usize {
        let (a, b) = (self.point(p0), self.point(p1));
        self.add(format!("TRIMMED_CURVE('',#{curve},(#{a},PARAMETER_VALUE({})),(#{b},PARAMETER_VALUE({})),.T.,.PARAMETER.)", f(t0), f(t1)))
    }

    fn piece(&mut self, pc: &Piece) -> Option<usize> {
        let s = self.scale;
        let sc = |p: V3| [p[0] / s, p[1] / s, p[2] / s];
        match pc {
            Piece::Line { a, b } => {
                let (a, b) = (sc(*a), sc(*b));
                let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                if n == 0.0 {
                    return None;
                }
                let dr = self.dir([d[0] / n, d[1] / n, d[2] / n]);
                let vec = self.add(format!("VECTOR('',#{dr},1.)"));
                let o = self.point(a);
                let line = self.add(format!("LINE('',#{o},#{vec})"));
                Some(self.trim(line, a, b, 0.0, n))
            }
            Piece::Arc { c, ax, r, rad, a0, a1 } => {
                let (c, rad) = (sc(*c), rad / s);
                let ref_axis = self.axis(c, *ax, *r);
                let circ = self.add(format!("CIRCLE('',#{ref_axis},{})", f(rad)));
                let y = cross(*ax, *r);
                let at = |t: f64| [0, 1, 2].map(|i| c[i] + rad * (t.cos() * r[i] + t.sin() * y[i]));
                Some(self.trim(circ, at(*a0), at(*a1), *a0, *a1))
            }
            Piece::Nurbs { p, pts, knots } => {
                let mut uniq: Vec<f64> = Vec::new();
                let mut mult: Vec<usize> = Vec::new();
                for k in knots {
                    if uniq.last().is_some_and(|u| (k - u).abs() <= 1e-12) {
                        *mult.last_mut().expect("a multiplicity") += 1;
                    } else {
                        uniq.push(*k);
                        mult.push(1);
                    }
                }
                let cps: Vec<String> = pts.iter().map(|q| format!("#{}", self.point(sc([q[0], q[1], q[2]])))).collect();
                let rational = pts.iter().any(|q| (q[3] - 1.0).abs() > 1e-12);
                let ks = format!(
                    "({}),({})",
                    mult.iter().map(|m| m.to_string()).collect::<Vec<_>>().join(","),
                    uniq.iter().map(|k| f(*k)).collect::<Vec<_>>().join(",")
                );
                if !rational {
                    return Some(self.add(format!("B_SPLINE_CURVE_WITH_KNOTS('',{p},({}),.UNSPECIFIED.,.F.,.F.,{ks},.UNSPECIFIED.)", cps.join(","))));
                }
                let ws = pts.iter().map(|q| f(q[3])).collect::<Vec<_>>().join(",");
                Some(self.add(format!(
                    "(BOUNDED_CURVE()B_SPLINE_CURVE({p},({}),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS({ks},.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE(({ws}))REPRESENTATION_ITEM(''))",
                    cps.join(",")
                )))
            }
        }
    }

    fn curve_items(&mut self, curves: &EdgePieces) -> Vec<usize> {
        let mut out = Vec::new();
        for i in 0..curves.edges() {
            let refs: Vec<usize> = curves.pieces(i).into_iter().filter_map(|(k, v)| Piece::from_layout(k, v)).filter_map(|pc| self.piece(&pc)).collect();
            if !refs.is_empty() {
                let list = refs.iter().map(|r| format!("#{r}")).collect::<Vec<_>>().join(",");
                out.push(self.add(format!("GEOMETRIC_CURVE_SET('',({list}))")));
            }
        }
        out
    }

    fn points(&mut self, pts: &[f64]) -> Vec<usize> {
        if pts.is_empty() {
            return vec![];
        }
        let s = self.scale;
        let refs: Vec<String> = pts.chunks_exact(3).map(|p| format!("#{}", self.point([p[0] / s, p[1] / s, p[2] / s]))).collect();
        vec![self.add(format!("GEOMETRIC_SET('',({}))", refs.join(",")))]
    }

    fn finish(&mut self, name: &str, stamp: &str) -> String {
        if !self.products.is_empty() {
            let l = self.products.iter().map(|p| format!("#{p}")).collect::<Vec<_>>().join(",");
            self.add(format!("PRODUCT_RELATED_PRODUCT_CATEGORY('part','',({l}))"));
        }
        if !self.styled.is_empty() {
            let l = self.styled.iter().map(|p| format!("#{p}")).collect::<Vec<_>>().join(",");
            self.add(format!("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({l}),#{})", self.ctx));
        }
        let mut out = vec![
            "ISO-10303-21;".to_string(),
            "HEADER;".into(),
            "FILE_DESCRIPTION(('build123d model'),'2;1');".into(),
            format!("FILE_NAME({},{},(''),(''),'','build123d','');", q(name), q(stamp)),
            "FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }'));".into(),
            "ENDSEC;".into(),
            "DATA;".into(),
        ];
        out.extend(self.ents.iter().enumerate().map(|(i, e)| format!("#{}={e};", i + 1)));
        out.extend(["ENDSEC;".to_string(), "END-ISO-10303-21;".into(), String::new()]);
        out.join("\n")
    }
}

impl SolidcoreKernel {
    /// The kernel's STEP items of these bodies copied into the file (coordinates in file units):
    /// [(item id, item kind)].
    fn brep_items(&self, w: &mut Writer, bodies: &[Shape]) -> KResult<Vec<(usize, &'static str)>> {
        use solidcore_step::write::topology;
        use solidcore_step::write::{GeomWriter, Writer as KWriter};
        if bodies.is_empty() {
            return Ok(vec![]);
        }
        let s = 1.0 / w.scale;
        let mut kw = KWriter::new();
        let mut items = Vec::new();
        for b in bodies {
            let scaled = if s != 1.0 { b.moved(&Placement::scale(s)) } else { b.clone() };
            let body = self.body(&scaled)?.placed(scaled.placement())?;
            let (rec, _) = body.body.to_record().map_err(|e| failed(format!("{e}")))?;
            let written = {
                let mut g = GeomWriter::new(&mut kw);
                topology::brep(&mut g, &rec, "").map_err(failed)?
            };
            for sid in written.solids {
                items.push((sid, "solid"));
            }
            if let Some(sh) = written.sheets {
                items.push((sh, "SHELL_BASED_SURFACE_MODEL"));
            }
        }
        let base = w.ents.len() as u64;
        let data = kw.data();
        let mut kinds: HashMap<u64, &'static str> = HashMap::new();
        for line in data.lines() {
            let Some(rest) = line.strip_prefix('#') else { continue };
            let Some((id, body)) = rest.split_once('=') else { continue };
            let body = body.strip_suffix(';').unwrap_or(body);
            let n: u64 = id.parse().map_err(|_| failed("a kernel entity line"))?;
            if body.starts_with("BREP_WITH_VOIDS") {
                kinds.insert(n, "BREP_WITH_VOIDS");
            } else if body.starts_with("MANIFOLD_SOLID_BREP") {
                kinds.insert(n, "MANIFOLD_SOLID_BREP");
            }
            let at = w.add(shifted(body, base));
            debug_assert_eq!(at as u64, n + base);
        }
        Ok(items
            .into_iter()
            .map(|(i, k)| ((i + base) as usize, if k == "solid" { kinds.get(&i).copied().unwrap_or("MANIFOLD_SOLID_BREP") } else { k }))
            .collect())
    }

    fn emit(&self, w: &mut Writer, nodes: &[StepNodeOut], i: usize, depth: usize) -> KResult<(usize, usize)> {
        let node = &nodes[i];
        if depth > 256 {
            return Err(failed("the assembly tree is too deep"));
        }
        if !node.children.is_empty() {
            let mut kids = Vec::new();
            for &c in &node.children {
                let made = self.emit(w, nodes, c, depth + 1)?;
                let place = w.axis_of(&nodes[c].location);
                kids.push((made, place, c));
            }
            let places: Vec<usize> = kids.iter().map(|k| k.1).collect();
            let me = w.product(&node.name, "SHAPE_REPRESENTATION", &places);
            for (made, place, c) in kids {
                w.instance(me, made, place, &nodes[c].name);
            }
            return Ok(me);
        }
        let items = self.brep_items(w, &node.bodies)?;
        let curve_ids = w.curve_items(&node.curves);
        let point_ids = w.points(&node.points);
        let kinds: HashSet<&str> = items.iter().map(|(_, k)| *k).collect();
        let all: Vec<usize> = items.iter().map(|(i, _)| *i).chain(curve_ids.iter().copied()).chain(point_ids.iter().copied()).collect();
        let rep_kind = if !curve_ids.is_empty() || !point_ids.is_empty() || items.is_empty() {
            "SHAPE_REPRESENTATION"
        } else if kinds.iter().all(|k| *k == "MANIFOLD_SOLID_BREP" || *k == "BREP_WITH_VOIDS") {
            "ADVANCED_BREP_SHAPE_REPRESENTATION"
        } else if kinds.iter().all(|k| *k == "SHELL_BASED_SURFACE_MODEL") {
            "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
        } else {
            "SHAPE_REPRESENTATION"
        };
        for (it, _) in &items {
            w.style(*it, node.colour, false);
        }
        for it in &curve_ids {
            w.style(*it, node.colour, true);
        }
        Ok(w.product(&node.name, rep_kind, &all))
    }

    /// build123d's STEP file of a product tree (`nodes[root]` the top; a `Some` root placement:
    /// an assembly named `root_name` holding one placed instance of the root, as XDE writes a
    /// located shape).
    pub(crate) fn s6_write_step_tree(
        &self,
        nodes: &[StepNodeOut],
        root: usize,
        root_place: Option<(&str, &Placement)>,
        unit: &str,
        file_name: &str,
        time_stamp: &str,
    ) -> KResult<String> {
        let scale = unit_scale(unit).ok_or_else(|| KernelError::invalid("write_step", format!("unit {unit:?}: MM, MC, CM, M, IN or FT")))?;
        if root >= nodes.len() || nodes.iter().any(|n| n.children.iter().any(|c| *c >= nodes.len())) {
            return Err(KernelError::invalid("write_step", "a node index past the list"));
        }
        let mut w = Writer::new(unit, scale);
        match root_place {
            None => {
                self.emit(&mut w, nodes, root, 0)?;
            }
            Some((label, m)) => {
                let made = self.emit(&mut w, nodes, root, 0)?;
                let place = w.axis_of(m);
                let me = w.product(if label.is_empty() { "=>[0:1:1:2]" } else { label }, "SHAPE_REPRESENTATION", &[place]);
                let name = if label.is_empty() { nodes[root].name.clone() } else { label.to_string() };
                w.instance(me, made, place, &name);
            }
        }
        Ok(w.finish(file_name, time_stamp))
    }
}

// ============================================================================ reader

fn refs_of(p: &Param, out: &mut Vec<u64>) {
    match p {
        Param::Ref(r) => out.push(*r),
        Param::List(v) | Param::Typed(_, v) => v.iter().for_each(|x| refs_of(x, out)),
        _ => {}
    }
}

/// Every reference of an entity, in order.
fn refs(e: &Entity) -> Vec<u64> {
    let mut out = Vec::new();
    for r in &e.records {
        for p in &r.params {
            refs_of(p, &mut out);
        }
    }
    out
}

fn ref_at(e: &Entity, i: usize) -> Option<u64> {
    let mut v = Vec::new();
    refs_of(e.params().get(i)?, &mut v);
    v.first().copied()
}

fn num(p: &Param) -> Option<f64> {
    match p {
        Param::Typed(_, v) => v.first().and_then(num),
        p => p.as_f64(),
    }
}

/// The name of a simple entity ("" for a complex one).
fn kind(e: &Entity) -> &str {
    if e.is_complex() {
        ""
    } else {
        e.name()
    }
}

fn clean_name(name: &str) -> String {
    name.chars().filter(|c| !c.is_control()).collect::<String>().replace('/', "_")
}

type M4 = [[f64; 4]; 4];

fn ident() -> M4 {
    let mut m = [[0.0; 4]; 4];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

fn mul4(a: &M4, b: &M4) -> M4 {
    let mut m = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            m[i][j] = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    m
}

fn inv_rigid(m: &M4) -> M4 {
    let mut r = ident();
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = m[j][i];
        }
    }
    for i in 0..3 {
        r[i][3] = -(0..3).map(|k| r[i][k] * m[k][3]).sum::<f64>();
    }
    r
}

struct Structure<'e> {
    ex: &'e Exchange,
    unit: f64,
    pd_name: BTreeMap<u64, String>,
    rep_pd: HashMap<u64, u64>,
    item_rep: HashMap<u64, u64>,
    usages: HashSet<u64>,
    children_of: BTreeMap<u64, Vec<(u64, M4)>>,
    colour: HashMap<u64, [f64; 4]>,
}

fn vec_of(ex: &Exchange, id: Option<u64>) -> Option<V3> {
    let e = ex.get(id?)?;
    let l = e.params().last()?.as_list()?;
    let v: Vec<f64> = l.iter().filter_map(num).collect();
    (v.len() >= 3).then(|| [v[0], v[1], v[2]])
}

fn axis_matrix(ex: &Exchange, id: u64, unit: f64) -> Option<M4> {
    let e = ex.get(id)?;
    if kind(e) != "AXIS2_PLACEMENT_3D" {
        return None;
    }
    let o = vec_of(ex, ref_at(e, 1)).unwrap_or([0.0; 3]);
    let z = vec_of(ex, ref_at(e, 2)).unwrap_or([0.0, 0.0, 1.0]);
    let x = vec_of(ex, ref_at(e, 3)).unwrap_or(if z[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] });
    let un = |v: V3| {
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let n = if n > 0.0 { n } else { 1.0 };
        [v[0] / n, v[1] / n, v[2] / n]
    };
    let z = un(z);
    let d = x[0] * z[0] + x[1] * z[1] + x[2] * z[2];
    let x = un([x[0] - d * z[0], x[1] - d * z[1], x[2] - d * z[2]]);
    let y = cross(z, x);
    Some([[x[0], y[0], z[0], o[0] * unit], [x[1], y[1], z[1], o[1] * unit], [x[2], y[2], z[2], o[2] * unit], [0.0, 0.0, 0.0, 1.0]])
}

/// Millimetres per file length unit: the length unit the global unit context names, else the
/// file's first.
fn length_unit(ex: &Exchange) -> f64 {
    let assigned: Vec<u64> = ex
        .entities
        .values()
        .filter_map(|e| e.record("GLOBAL_UNIT_ASSIGNED_CONTEXT"))
        .flat_map(|r| {
            let mut v = Vec::new();
            r.iter().for_each(|p| refs_of(p, &mut v));
            v
        })
        .collect();
    let named = assigned.iter().filter_map(|i| ex.get(*i)).find(|e| e.has("LENGTH_UNIT") && e.has("NAMED_UNIT"));
    for e in named.into_iter().chain(ex.entities.values()) {
        if !(e.has("LENGTH_UNIT") && e.has("NAMED_UNIT")) {
            continue;
        }
        if let Some(c) = e.record("CONVERSION_BASED_UNIT") {
            let name = c.first().and_then(Param::as_str).unwrap_or("").to_uppercase();
            match name.as_str() {
                "INCH" => return 25.4,
                "FOOT" => return 304.8,
                "MILLIMETRE" => return 1.0,
                "METRE" => return 1000.0,
                _ => {}
            }
            if let Some(lm) = c.get(1).and_then(Param::as_ref_id).and_then(|i| ex.get(i)) {
                if let Some(v) = lm.params().first().and_then(num) {
                    return v;
                }
            }
            return 1.0;
        }
        if let Some(si) = e.record("SI_UNIT") {
            return match si.first().and_then(Param::as_enum) {
                Some("MILLI") => 1.0,
                Some("CENTI") => 10.0,
                Some("DECI") => 100.0,
                Some("KILO") => 1e6,
                Some("MICRO") => 1e-3,
                _ => 1000.0,
            };
        }
    }
    1.0
}

fn colour_of(ex: &Exchange, id: u64, depth: usize) -> Option<[f64; 3]> {
    let e = ex.get(id)?;
    match kind(e) {
        "COLOUR_RGB" => {
            let p = e.params();
            return Some([num(p.get(1)?)?, num(p.get(2)?)?, num(p.get(3)?)?]);
        }
        "DRAUGHTING_PRE_DEFINED_COLOUR" => {
            let name = e.params().first()?.as_str()?;
            return PREDEFINED.iter().find(|(_, n)| *n == name).map(|(c, _)| *c);
        }
        "CURVE_STYLE" => return None,
        _ => {}
    }
    if depth > 10 {
        return None;
    }
    refs(e).into_iter().find_map(|r| colour_of(ex, r, depth + 1))
}

fn transparency_of(ex: &Exchange, id: u64, depth: usize) -> Option<f64> {
    let e = ex.get(id)?;
    if kind(e) == "SURFACE_STYLE_TRANSPARENT" {
        return e.params().first().and_then(num);
    }
    if depth > 10 {
        return None;
    }
    refs(e).into_iter().find_map(|r| transparency_of(ex, r, depth + 1))
}

impl<'e> Structure<'e> {
    fn new(ex: &'e Exchange) -> Structure<'e> {
        let unit = length_unit(ex);
        let mut s = Structure {
            ex,
            unit,
            pd_name: BTreeMap::new(),
            rep_pd: HashMap::new(),
            item_rep: HashMap::new(),
            usages: HashSet::new(),
            children_of: BTreeMap::new(),
            colour: HashMap::new(),
        };
        let mut pds_pd: HashMap<u64, u64> = HashMap::new();
        for (&i, e) in &ex.entities {
            match kind(e) {
                "PRODUCT_DEFINITION" => {
                    let name = ref_at(e, 2)
                        .and_then(|pdf| ex.get(pdf))
                        .and_then(|pdf| ref_at(pdf, 2))
                        .and_then(|p| ex.get(p))
                        .filter(|p| kind(p) == "PRODUCT")
                        .map(|p| {
                            let a = p.params();
                            let n = a.get(1).and_then(Param::as_str).unwrap_or("");
                            let id = a.first().and_then(Param::as_str).unwrap_or("");
                            clean_name(if n.is_empty() { id } else { n })
                        })
                        .unwrap_or_default();
                    s.pd_name.insert(i, name);
                }
                "PRODUCT_DEFINITION_SHAPE" => {
                    if let Some(t) = ref_at(e, 2) {
                        pds_pd.insert(i, t);
                    }
                }
                _ => {}
            }
        }
        for e in ex.entities.values() {
            if kind(e) == "SHAPE_DEFINITION_REPRESENTATION" {
                let r = refs(e);
                if r.len() >= 2 {
                    if let Some(pd) = pds_pd.get(&r[0]).filter(|pd| s.pd_name.contains_key(pd)) {
                        s.rep_pd.insert(r[1], *pd);
                    }
                }
            }
        }
        let mut srr = Vec::new();
        for e in ex.entities.values() {
            let k = kind(e);
            let simple = k == "SHAPE_REPRESENTATION_RELATIONSHIP" || k == "REPRESENTATION_RELATIONSHIP";
            let complex = e.is_complex() && e.has("SHAPE_REPRESENTATION_RELATIONSHIP") && !e.has("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION");
            if simple || complex {
                let r = refs(e);
                if r.len() >= 2 {
                    srr.push((r[r.len() - 2], r[r.len() - 1]));
                }
            }
        }
        for _ in 0..4 {
            for &(a, b) in &srr {
                for (x, y) in [(a, b), (b, a)] {
                    if let Some(pd) = s.rep_pd.get(&x).copied() {
                        s.rep_pd.entry(y).or_insert(pd);
                    }
                }
            }
        }
        for (&i, e) in &ex.entities {
            let k = kind(e);
            if k.ends_with("REPRESENTATION") && k != "SHAPE_DEFINITION_REPRESENTATION" && k != "DEFINITIONAL_REPRESENTATION" {
                if let Some(items) = e.params().get(1) {
                    let mut v = Vec::new();
                    refs_of(items, &mut v);
                    for r in v {
                        s.item_rep.entry(r).or_insert(i);
                    }
                }
            }
        }
        for e in ex.entities.values() {
            if kind(e) != "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION" {
                continue;
            }
            let r = refs(e);
            if r.len() < 2 {
                continue;
            }
            let (Some(rr), Some(pds)) = (ex.get(r[0]), ex.get(r[1])) else { continue };
            let nauo = if kind(pds) == "PRODUCT_DEFINITION_SHAPE" { ref_at(pds, 2).and_then(|n| ex.get(n)) } else { None };
            let Some(nauo) = nauo.filter(|n| kind(n) == "NEXT_ASSEMBLY_USAGE_OCCURRENCE") else { continue };
            let (Some(parent), Some(child)) = (ref_at(nauo, 3), ref_at(nauo, 4)) else { continue };
            let mut t = ident();
            let rel = rr.record("REPRESENTATION_RELATIONSHIP");
            let tr = rr.record("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION");
            if let (Some(rel), Some(tr)) = (rel, tr) {
                let rep1 = rel.get(2).and_then(Param::as_ref_id);
                if let Some(idt) = tr.first().and_then(Param::as_ref_id).and_then(|i| ex.get(i)).filter(|i| kind(i) == "ITEM_DEFINED_TRANSFORMATION") {
                    let ia = refs(idt);
                    if ia.len() >= 2 {
                        if let (Some(a1), Some(a2)) = (axis_matrix(ex, ia[0], unit), axis_matrix(ex, ia[1], unit)) {
                            t = mul4(&a2, &inv_rigid(&a1));
                            if rep1.and_then(|r| s.rep_pd.get(&r)) == Some(&parent) {
                                t = inv_rigid(&t);
                            }
                        }
                    }
                }
            }
            s.children_of.entry(parent).or_default().push((child, t));
            s.usages.insert(child);
        }
        for e in ex.entities.values() {
            let k = kind(e);
            if k != "STYLED_ITEM" && k != "OVER_RIDING_STYLED_ITEM" {
                continue;
            }
            let p = e.params();
            let Some(target) = ref_at(e, 2) else { continue };
            let mut styles = Vec::new();
            if let Some(st) = p.get(1) {
                refs_of(st, &mut styles);
            }
            let found = styles.iter().find_map(|&r| {
                colour_of(ex, r, 0).map(|c| {
                    let a = transparency_of(ex, r, 0).map_or(1.0, |t| 1.0 - t);
                    [c[0], c[1], c[2], a]
                })
            });
            if let Some(c) = found {
                if k == "OVER_RIDING_STYLED_ITEM" || !s.colour.contains_key(&target) {
                    s.colour.insert(target, c);
                }
            }
        }
        s
    }

    fn item_colour(&self, item: u64) -> Option<[f64; 4]> {
        if let Some(c) = self.colour.get(&item) {
            return Some(*c);
        }
        let e = self.ex.get(item)?;
        if let Some(c) = refs(e).into_iter().find_map(|r| self.colour.get(&r)) {
            return Some(*c);
        }
        // the colour most faces of the solid carry
        let mut faces: Vec<([f64; 4], usize)> = Vec::new();
        let mut stack = vec![item];
        let mut seen = HashSet::new();
        while let Some(i) = stack.pop() {
            if !seen.insert(i) {
                continue;
            }
            let Some(e) = self.ex.get(i) else { continue };
            let k = kind(e);
            if k == "ADVANCED_FACE" || k == "FACE_SURFACE" {
                if let Some(c) = self.colour.get(&i) {
                    match faces.iter_mut().find(|(x, _)| x == c) {
                        Some(f) => f.1 += 1,
                        None => faces.push((*c, 1)),
                    }
                }
                continue;
            }
            if ITEM_KINDS.contains(&k) || matches!(k, "CLOSED_SHELL" | "OPEN_SHELL" | "ORIENTED_CLOSED_SHELL") {
                stack.extend(refs(e));
            }
        }
        faces.iter().max_by_key(|(_, n)| *n).map(|(c, _)| *c)
    }

    fn point(&self, id: u64) -> Option<V3> {
        let e = self.ex.get(id)?;
        if kind(e) != "CARTESIAN_POINT" {
            return None;
        }
        let v: Vec<f64> = e.params().get(1)?.as_list()?.iter().filter_map(num).collect();
        let g = |i: usize| v.get(i).copied().unwrap_or(0.0) * self.unit;
        Some([g(0), g(1), g(2)])
    }

    /// Exact pieces of a STEP curve entity (trimmed lines / circles, B-spline curves).
    fn curve_pieces(&self, id: u64, depth: usize) -> Vec<Piece> {
        let Some(e) = self.ex.get(id) else { return vec![] };
        if depth > 8 {
            return vec![];
        }
        let k = kind(e);
        if k == "TRIMMED_CURVE" {
            let p = e.params();
            let Some(basis) = ref_at(e, 1) else { return vec![] };
            let Some(be) = self.ex.get(basis) else { return vec![] };
            let trim = |i: usize| -> (Option<f64>, Option<V3>) {
                let mut par = None;
                let mut point = None;
                if let Some(l) = p.get(i).and_then(Param::as_list) {
                    for x in l {
                        match x {
                            Param::Typed(n, v) if n == "PARAMETER_VALUE" => par = v.first().and_then(num),
                            Param::Ref(r) => {
                                if let Some(q) = self.point(*r) {
                                    point = Some(q);
                                }
                            }
                            _ => {}
                        }
                    }
                }
                (par, point)
            };
            let ((t1, p1), (t2, p2)) = (trim(2), trim(3));
            let sense = p.get(4).and_then(Param::as_bool).unwrap_or(true);
            if kind(be) == "LINE" {
                let o = ref_at(be, 1).and_then(|r| self.point(r)).unwrap_or([0.0; 3]);
                let vec = ref_at(be, 2).and_then(|r| self.ex.get(r));
                let d = vec.and_then(|v| vec_of(self.ex, ref_at(v, 1))).unwrap_or([1.0, 0.0, 0.0]);
                let mag = vec.and_then(|v| v.params().get(2).and_then(num)).unwrap_or(1.0);
                let (mut s, mut t) = match (p1, p2, t1, t2) {
                    (Some(a), Some(b), _, _) => (a, b),
                    (_, _, Some(u0), Some(u1)) => (
                        [0, 1, 2].map(|j| o[j] + u0 * mag * d[j] * self.unit),
                        [0, 1, 2].map(|j| o[j] + u1 * mag * d[j] * self.unit),
                    ),
                    _ => return vec![],
                };
                if !sense {
                    std::mem::swap(&mut s, &mut t);
                }
                return vec![Piece::Line { a: s, b: t }];
            }
            if kind(be) == "CIRCLE" {
                if let (Some(mut u0), Some(mut u1)) = (t1, t2) {
                    let Some(m) = ref_at(be, 1).and_then(|r| axis_matrix(self.ex, r, self.unit)) else { return vec![] };
                    let r = be.params().get(2).and_then(num).unwrap_or(0.0) * self.unit;
                    let c = [m[0][3], m[1][3], m[2][3]];
                    let mut z = [m[0][2], m[1][2], m[2][2]];
                    let x = [m[0][0], m[1][0], m[2][0]];
                    if !sense {
                        z = z.map(|v| -v);
                        u0 = -u0;
                        u1 = -u1;
                    }
                    if u1 < u0 {
                        u1 += 2.0 * PI;
                    }
                    return vec![Piece::Arc { c, ax: z, r: x, rad: r, a0: u0, a1: u1 }];
                }
            }
            return self.curve_pieces(basis, depth + 1);
        }
        let bs = if k == "B_SPLINE_CURVE_WITH_KNOTS" {
            let p = e.params();
            Some((p.get(1).and_then(num), p.get(2), p.get(6), p.get(7), None))
        } else if e.is_complex() && e.has("B_SPLINE_CURVE_WITH_KNOTS") {
            let b = e.record("B_SPLINE_CURVE");
            let kk = e.record("B_SPLINE_CURVE_WITH_KNOTS");
            let w = e.record("RATIONAL_B_SPLINE_CURVE").and_then(|r| r.first());
            match (b, kk) {
                (Some(b), Some(kk)) => Some((b.first().and_then(num), b.get(1), kk.first(), kk.get(1), w)),
                _ => None,
            }
        } else {
            None
        };
        if let Some((Some(deg), Some(pts), Some(mults), Some(knots), w)) = bs {
            let mut ids = Vec::new();
            refs_of(pts, &mut ids);
            let pts: Vec<V3> = ids.iter().filter_map(|r| self.point(*r)).collect();
            let mults: Vec<usize> = mults.as_list().unwrap_or(&[]).iter().filter_map(num).map(|m| m as usize).collect();
            let knots: Vec<f64> = knots.as_list().unwrap_or(&[]).iter().filter_map(num).collect();
            let flat: Vec<f64> = knots.iter().zip(&mults).flat_map(|(k, m)| std::iter::repeat(*k).take(*m)).collect();
            let ws: Vec<f64> = w.and_then(Param::as_list).map(|l| l.iter().filter_map(num).collect()).unwrap_or_default();
            let cps: Vec<[f64; 4]> = pts.iter().enumerate().map(|(i, p)| [p[0], p[1], p[2], ws.get(i).copied().unwrap_or(1.0)]).collect();
            let p = deg as usize;
            if cps.len() > p && flat.len() == cps.len() + p + 1 {
                return vec![Piece::Nurbs { p, pts: cps, knots: flat }];
            }
            return vec![];
        }
        if k == "GEOMETRIC_CURVE_SET" || k == "GEOMETRIC_SET" {
            let mut ids = Vec::new();
            if let Some(l) = e.params().get(1) {
                refs_of(l, &mut ids);
            }
            return ids.into_iter().flat_map(|r| self.curve_pieces(r, depth + 1)).collect();
        }
        vec![]
    }
}

fn rows(m: &M4) -> Placement {
    Placement::from_rows([
        m[0][0], m[0][1], m[0][2], m[0][3], //
        m[1][0], m[1][1], m[1][2], m[1][3], //
        m[2][0], m[2][1], m[2][2], m[2][3], //
        0.0, 0.0, 0.0, 1.0,
    ])
}

impl SolidcoreKernel {
    /// A STEP file's product tree around the kernel's solids.
    pub(crate) fn s6_read_step_tree(&self, text: &str) -> KResult<StepTreeRead> {
        let read = self.step4_read_step_assembly(text)?;
        let ex = p21::parse(text).map_err(|e| code(ErrorCode::ImportFailed, "StepParse", format!("read_step: {e:?}")))?;
        let st = Structure::new(&ex);
        let mut by_item: BTreeMap<u64, Shape> = read.bodies.into_iter().map(|b| (b.item, b.shape)).collect();
        let mut products: BTreeMap<u64, StepProductRead> = BTreeMap::new();
        let mut loose = Vec::new();
        for (&it, e) in &ex.entities {
            if !ITEM_KINDS.contains(&kind(e)) {
                continue;
            }
            let Some(shape) = by_item.remove(&it) else { continue };
            let rep = st.item_rep.get(&it).copied();
            match rep.and_then(|r| st.rep_pd.get(&r)) {
                Some(pd) => products.entry(*pd).or_default().bodies.push((shape, st.item_colour(it), rep.unwrap_or(0))),
                None => loose.push((shape, st.item_colour(it))),
            }
        }
        loose.extend(by_item.into_values().map(|s| (s, None)));
        for (&i, e) in &ex.entities {
            if kind(e) != "GEOMETRIC_CURVE_SET" {
                continue;
            }
            let Some(pd) = st.item_rep.get(&i).and_then(|r| st.rep_pd.get(r)) else { continue };
            let col = st.item_colour(i);
            let mut ids = Vec::new();
            if let Some(l) = e.params().get(1) {
                refs_of(l, &mut ids);
            }
            for r in ids {
                let pieces = st.curve_pieces(r, 0);
                if !pieces.is_empty() {
                    let mut ep = crate::pieces::empty();
                    crate::pieces::push_edge(&mut ep, &pieces);
                    products.entry(*pd).or_default().curves.push((ep, col));
                }
            }
        }
        for (pd, kids) in &st.children_of {
            products.entry(*pd).or_default().children = kids.iter().map(|(c, t)| (*c, rows(t))).collect();
        }
        for (pd, name) in &st.pd_name {
            if let Some(p) = products.get_mut(pd) {
                p.name = name.clone();
            }
        }
        let roots = st
            .pd_name
            .keys()
            .filter(|pd| !st.usages.contains(pd) && products.get(pd).is_some_and(|p| !p.children.is_empty() || !p.bodies.is_empty() || !p.curves.is_empty()))
            .copied()
            .collect();
        // products only placed (no geometry of their own nor children) still carry their names
        for (pd, name) in &st.pd_name {
            products.entry(*pd).or_insert_with(|| StepProductRead { name: name.clone(), ..Default::default() });
        }
        Ok(StepTreeRead { products: products.into_iter().collect(), roots, loose, failures: read.failures })
    }
}
