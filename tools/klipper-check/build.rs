// Compiles Klipper's step generation (klippy/chelper: itersolve, trapq and the
// kinematics) from a Klipper checkout named by KLIPPER_DIR, with a recorder in
// place of its step compressor (shim.c). Klipper's code is not copied here.
use std::path::PathBuf;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-env-changed=KLIPPER_DIR");
    println!("cargo:rerun-if-changed=shim.c");
    let klipper = PathBuf::from(std::env::var("KLIPPER_DIR").expect("KLIPPER_DIR: a Klipper checkout"));
    let chelper = klipper.join("klippy/chelper");
    let out = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    let cc = std::env::var("CC").unwrap_or_else(|_| "cc".into());
    let mut objs = Vec::new();
    let mut srcs: Vec<PathBuf> = [
        "itersolve.c",
        "trapq.c",
        "kin_cartesian.c",
        "kin_corexy.c",
        "kin_extruder.c",
        "kin_shaper.c",
    ]
    .iter()
    .map(|f| chelper.join(f))
    .collect();
    srcs.push(PathBuf::from("shim.c"));
    for s in &srcs {
        let o = out.join(s.file_name().unwrap()).with_extension("o");
        let st = Command::new(&cc)
            .args(["-O2", "-fPIC", "-c", "-I"])
            .arg(&chelper)
            .arg(s)
            .arg("-o")
            .arg(&o)
            .status()
            .expect("running the C compiler");
        assert!(st.success(), "compiling {}", s.display());
        objs.push(o);
    }
    let lib = out.join("libkchelper.a");
    let _ = std::fs::remove_file(&lib);
    assert!(Command::new("ar")
        .arg("crs")
        .arg(&lib)
        .args(&objs)
        .status()
        .unwrap()
        .success());
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=kchelper");
    println!("cargo:rustc-link-lib=m");
}
