//! Puts the git commit and the build time into `--version`.

use std::process::Command;

fn main() {
    let commit = match run("git", &["rev-parse", "--short", "HEAD"]) {
        Some(commit) => {
            let dirty = run("git", &["status", "--porcelain"]).is_some_and(|out| !out.is_empty());
            format!("{commit}{}", if dirty { "-dirty" } else { "" })
        }
        None => "unknown".to_owned(),
    };
    let time = run("date", &["+%-d %b %Y %H:%M"]).unwrap_or_else(|| "unknown".to_owned());
    println!(
        "cargo::rustc-env=HIL_HOST_VERSION={} ({commit}, built {time})",
        env!("CARGO_PKG_VERSION")
    );
    // git names the files, they are elsewhere in a worktree
    for file in ["HEAD", "index"] {
        if let Some(path) = run("git", &["rev-parse", "--git-path", file]) {
            println!("cargo::rerun-if-changed={path}");
        }
    }
    println!("cargo::rerun-if-changed=build.rs");
    println!("cargo::rerun-if-changed=src");
}

/// What a command prints, `None` when it fails or is not installed.
fn run(program: &str, args: &[&str]) -> Option<String> {
    let output = Command::new(program)
        .args(args)
        .env("LC_ALL", "C")
        .output()
        .ok()?;
    let text = String::from_utf8(output.stdout).ok()?;
    output.status.success().then(|| text.trim().to_owned())
}
