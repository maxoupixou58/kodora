//! Lists the files of the parts library (`parts/` at the root of the
//! repository), so that they are built into the program with
//! `include_str!`. Cargo runs this again when a file of `parts/` changes.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::{env, fs, io};

fn main() -> io::Result<()> {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap_or_default());
    let root = manifest.join("../../parts");
    println!("cargo:rerun-if-changed={}", root.display());
    let mut files = Vec::new();
    collect(&root, &root, &mut files).map_err(|error| {
        io::Error::new(
            error.kind(),
            format!(
                "cannot read the parts library in {}: {error}. The folder `parts/` of \
                 the repository must be next to `crates/` (a source package must include it)",
                root.display()
            ),
        )
    })?;
    files.sort();
    let mut code = String::from(
        "/// The files of the parts library: their path under `parts/`, and their text.\n\
         pub const FILES: &[(&str, &str)] = &[\n",
    );
    for file in &files {
        // Forward slashes work in `include_str!` on Windows too.
        let _ = writeln!(
            code,
            "    ({file:?}, include_str!(concat!(env!(\"CARGO_MANIFEST_DIR\"), \"/../../parts/{file}\"))),"
        );
    }
    code.push_str("];\n");
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap_or_default());
    fs::write(out.join("library.rs"), code)
}

/// The `.yaml` files under `dir`, as paths relative to `root` with `/`.
fn collect(root: &Path, dir: &Path, files: &mut Vec<String>) -> io::Result<()> {
    for entry in fs::read_dir(dir)? {
        let path = entry?.path();
        if path.is_dir() {
            collect(root, &path, files)?;
        } else if path
            .extension()
            .is_some_and(|extension| extension == "yaml")
        {
            let relative = path.strip_prefix(root).unwrap_or(&path);
            let parts: Vec<String> = relative
                .components()
                .map(|part| part.as_os_str().to_string_lossy().into_owned())
                .collect();
            files.push(parts.join("/"));
        }
    }
    Ok(())
}
