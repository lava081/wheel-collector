pub fn image(slot: &str) {
    assert!(matches!(slot, "boot" | "app_a"));
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap();
    let source = root.join("linker").join(format!("{slot}.x"));
    let output = std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
    std::fs::copy(&source, output.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", output.display());
    println!("cargo:rerun-if-changed={}", source.display());
}
