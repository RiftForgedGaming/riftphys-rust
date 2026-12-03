//! P4 guard (docs/P4_PORTABLE_MATH_SPEC.md §3): simulation code must not call the platform's
//! maths library, whose results differ between Windows (MSVC) and Linux (glibc). Use `libm::`
//! instead. `sqrt` is allowed: IEEE 754 rounds it correctly everywhere.
//!
//! Scans `src/` of **every** crate under `crates/` (Reviewer M1: a step runs through gravity,
//! terrain, query, vehicles, ffi and more), minus the Tier C allow-list, for platform maths calls
//! outside comments and `#[cfg(test)]` modules. Also checks glam stays on its measured path (M2).

use std::fs;
use std::path::{Path, PathBuf};

/// Whole crates out of scope (§2 Tier C): offline fitting and analysis, rendering, benches.
const ALLOW_CRATES: &[(&str, &str)] = &[
    ("riftphys-reality", "Tier C: offline fits and analysis; scores reported, not hashed"),
    ("riftphys-render", "Tier C: not simulation"),
    ("riftphys-viz", "Tier C: not simulation"),
    ("riftphys-bench-helpers", "Tier C: benches"),
    ("riftphys-benchtests", "Tier C: benches"),
    // riftphys-uriel is in scope: Tier B, the Designer's call on 2026-12-03 (§2).
];

/// Single files out of scope.
const ALLOW_FILES: &[&str] = &[
    "riftphys-materials/src/vis.rs", // colour conversion for rendering
];

const METHODS: &[&str] = &[
    "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "sinh", "cosh", "tanh", "asinh",
    "acosh", "atanh", "sin_cos", "exp", "exp2", "exp_m1", "ln", "ln_1p", "log", "log2", "log10",
    "powf", "powi", "cbrt", "hypot",
    // Without the fma target feature this calls the CRT's / glibc's fmaf (Reviewer M1).
    "mul_add",
];

fn crates_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap().to_path_buf()
}

fn rs_files(dir: &Path, out: &mut Vec<PathBuf>) {
    for e in fs::read_dir(dir).unwrap() {
        let p = e.unwrap().path();
        if p.is_dir() {
            rs_files(&p, out);
        } else if p.extension().map_or(false, |x| x == "rs") {
            out.push(p);
        }
    }
}

/// The line with any `//` comment removed (a `//` inside a string is rare enough here to ignore).
fn code_part(line: &str) -> &str {
    match line.find("//") {
        Some(i) => &line[..i],
        None => line,
    }
}

fn is_ident(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_'
}

/// Platform maths calls on this line: `.name(` (method form) or `f32::name` / `f64::name`.
fn hits(code: &str) -> Vec<&'static str> {
    let mut found = Vec::new();
    for &m in METHODS {
        let method = format!(".{m}(");
        let path_hit = |pat: &str| {
            code.match_indices(pat).any(|(i, _)| {
                let before_ok = i == 0 || !is_ident(code[..i].chars().last().unwrap());
                let after = code[i + pat.len()..].chars().next();
                before_ok && !after.map_or(false, is_ident)
            })
        };
        if code.contains(&method) || path_hit(&format!("f32::{m}")) || path_hit(&format!("f64::{m}")) {
            found.push(m);
        }
    }
    found
}

/// Net `{` minus `}` on a line's code part (braces in strings or chars are rare enough to ignore).
fn brace_delta(code: &str) -> i64 {
    code.chars().fold(0, |d, c| match c { '{' => d + 1, '}' => d - 1, _ => d })
}

/// Line numbers (1-based) and hits in `text`, skipping comments and each `#[cfg(test)] mod`
/// up to its closing brace (Reviewer M1: code after a test module is still scanned).
fn scan(text: &str) -> Vec<(usize, &'static str)> {
    let lines: Vec<&str> = text.lines().collect();
    let mut out = Vec::new();
    let mut in_block_comment = false;
    let mut n = 0;
    while n < lines.len() {
        let line = lines[n];
        let t = line.trim_start();
        if in_block_comment {
            if t.contains("*/") { in_block_comment = false; }
            n += 1;
            continue;
        }
        if t.starts_with("/*") {
            in_block_comment = !t.contains("*/");
            n += 1;
            continue;
        }
        if t.starts_with("#[cfg(test)]") {
            // find the `mod` line (same line or the next), then skip to its closing brace
            let mod_line = if t.contains("mod ") { Some(n) } else if lines.get(n + 1).map_or(false, |l| l.trim_start().starts_with("mod ")) { Some(n + 1) } else { None };
            if let Some(m) = mod_line {
                let mut depth = 0i64;
                let mut opened = false;
                let mut k = m;
                while k < lines.len() {
                    let d = brace_delta(code_part(lines[k]));
                    if d > 0 || lines[k].contains('{') { opened = true; }
                    depth += d;
                    k += 1;
                    if opened && depth <= 0 { break; }
                }
                n = k;
                continue;
            }
            // a lone #[cfg(test)] item: scan it anyway (stricter, never laxer)
        }
        for m in hits(code_part(line)) {
            out.push((n + 1, m));
        }
        n += 1;
    }
    out
}

#[test]
fn simulation_code_uses_no_platform_maths() {
    let root = crates_dir();
    let mut failures = Vec::new();
    let mut scanned = 0usize;
    let mut crates: Vec<_> = fs::read_dir(&root).unwrap().map(|e| e.unwrap().path()).filter(|p| p.join("Cargo.toml").is_file()).collect();
    crates.sort();
    assert!(crates.len() >= 20, "found only {} crates under {}", crates.len(), root.display());
    for krate in crates {
        let name = krate.file_name().unwrap().to_string_lossy().to_string();
        if ALLOW_CRATES.iter().any(|(c, _)| *c == name) { continue; }
        let src = krate.join("src");
        if !src.is_dir() { continue; }
        let mut files = Vec::new();
        rs_files(&src, &mut files);
        files.sort();
        for f in files {
            let rel = f.strip_prefix(&root).unwrap().to_string_lossy().replace('\\', "/");
            if ALLOW_FILES.contains(&rel.as_str()) { continue; }
            scanned += 1;
            for (line, m) in scan(&fs::read_to_string(&f).unwrap()) {
                failures.push(format!("{rel}:{line}: platform `{m}` -> use libm (P4)"));
            }
        }
    }
    assert!(scanned > 50, "scanned only {scanned} files; is the crate walk right?");
    assert!(failures.is_empty(), "platform maths in simulation code:\n{}", failures.join("\n"));
}

#[test]
fn glam_stays_on_its_measured_path() {
    // The workspace glam keeps libm (its own trig portable).
    let ws = crates_dir().parent().unwrap().join("Cargo.toml");
    let toml = fs::read_to_string(ws).unwrap();
    let line = toml.lines().find(|l| l.trim_start().starts_with("glam")).expect("no glam line in the workspace Cargo.toml");
    assert!(line.contains("\"libm\""), "the workspace glam must keep features = [\"libm\"] (P4): {line}");
    for bad in ["scalar-math", "fast-math", "core-simd"] {
        assert!(!line.contains(bad), "the workspace glam must not enable {bad} (P4 M2): {line}");
    }
    // Every crate takes glam from the workspace, so the check above covers it (M2 minor).
    for e in fs::read_dir(crates_dir()).unwrap() {
        let m = e.unwrap().path().join("Cargo.toml");
        if !m.is_file() { continue; }
        for l in fs::read_to_string(&m).unwrap().lines() {
            let t = l.trim_start();
            if t.starts_with("glam") && !t.starts_with("glam-") && !t.contains("workspace = true") {
                panic!("{} takes glam directly ({t}); use glam = {{ workspace = true }} (P4 M2)", m.display());
            }
        }
    }
    // And the path this build actually compiled with is a measured one (§5).
    let path = riftphys_core::GLAM_PATH;
    assert!(path == "sse2" || path == "simd128", "glam path `{path}` is outside P4's measured claim (§5)");
}

#[test]
fn guard_catches_what_it_should() {
    assert_eq!(hits("let a = x.atan2(y);"), vec!["atan2"]);
    assert_eq!(hits("let a = f32::exp(t);"), vec!["exp"]);
    assert_eq!(hits("let a = x.mul_add(y, z);"), vec!["mul_add"]);
    assert_eq!(hits("let a = (r * r).sqrt();"), Vec::<&str>::new());
    assert_eq!(hits("let a = libm::expf(t);"), Vec::<&str>::new());
    assert_eq!(hits("let a = f32::EPSILON;"), Vec::<&str>::new());
    assert_eq!(hits("let a = f32::expected;"), Vec::<&str>::new());
    // code after a test module is still scanned
    let src = "fn a() {}\n#[cfg(test)]\nmod tests {\n    fn t() { let _ = 1.0f32.sin(); }\n}\nfn b() -> f32 { 2.0f32.cos() }\n";
    assert_eq!(scan(src), vec![(6, "cos")]);
}
