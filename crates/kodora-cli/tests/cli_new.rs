//! `kodora new`, run as a real command.

// Panicking on unexpected errors is the right behavior in tests.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use assert_cmd::Command;

fn kodora() -> Command {
    Command::cargo_bin("kodora").unwrap()
}

#[test]
fn new_creates_a_project_and_says_what_to_do_next() {
    let tmp = tempfile::tempdir().unwrap();
    let output = kodora()
        .current_dir(tmp.path())
        .args(["new", "hello"])
        .output()
        .unwrap();
    assert!(output.status.success());
    let stdout = String::from_utf8(output.stdout).unwrap();
    assert!(stdout.contains("Created robot project `hello`"), "{stdout}");
    assert!(stdout.contains("kd run"), "{stdout}");
    assert!(tmp.path().join("hello/robot.yaml").is_file());
    assert!(tmp.path().join("hello/nodes/talker.py").is_file());
}

#[test]
fn new_in_a_non_empty_folder_fails_with_a_code() {
    let tmp = tempfile::tempdir().unwrap();
    std::fs::create_dir(tmp.path().join("hello")).unwrap();
    std::fs::write(tmp.path().join("hello/file.txt"), "x").unwrap();
    let output = kodora()
        .current_dir(tmp.path())
        .args(["new", "hello"])
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(1));
    let stderr = String::from_utf8(output.stderr).unwrap();
    assert!(stderr.starts_with("error[KD0602]"), "{stderr}");
    assert!(stderr.contains("fix:"), "{stderr}");
}
