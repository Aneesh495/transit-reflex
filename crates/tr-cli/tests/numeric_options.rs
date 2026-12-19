use std::process::{Command, Output};

fn run(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_transit-reflex"))
        .args(args)
        .output()
        .expect("run transit-reflex")
}

fn out_dir(name: &str) -> String {
    let dir = std::env::temp_dir().join(format!("tr-numeric-{}-{}", name, std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir.to_string_lossy().into_owned()
}

#[test]
fn invalid_numeric_options_are_rejected() {
    let cases: [&[&str]; 5] = [
        &["demo", "--seed", "abc"],
        &["demo", "--chunks", "-1"],
        &["check-safe", "--samples", "many"],
        &["live", "--port", "70000"],
        &["arena", "--port", "-1"],
    ];
    for (i, case) in cases.iter().enumerate() {
        let dir = out_dir(&format!("bad{i}"));
        let mut args = case.to_vec();
        if case[0] != "live" && case[0] != "arena" {
            args.push("--out");
            args.push(&dir);
        }
        let result = run(&args);
        let stderr = String::from_utf8_lossy(&result.stderr);
        assert_eq!(result.status.code(), Some(1), "{args:?}: {stderr}");
        assert!(stderr.contains("invalid value for"), "{args:?}: {stderr}");
    }
}

#[test]
fn numeric_option_without_a_value_is_rejected() {
    for case in [&["demo", "--seed"][..], &["demo", "--chunks", "--out", "/tmp/tr-unused"][..]] {
        let result = run(case);
        let stderr = String::from_utf8_lossy(&result.stderr);
        assert_eq!(result.status.code(), Some(1), "{case:?}: {stderr}");
        assert!(stderr.contains("requires a value"), "{case:?}: {stderr}");
    }
}

#[test]
fn valid_and_default_numeric_options_still_run() {
    let dir = out_dir("ok");
    let result = run(&["demo", "--seed", "42", "--chunks", "2", "--out", &dir]);
    let stdout = String::from_utf8_lossy(&result.stdout);
    assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stderr));
    assert!(stdout.contains("seed=42 chunks=2"), "{stdout}");

    let dir = out_dir("default");
    let result = run(&["demo", "--out", &dir]);
    let stdout = String::from_utf8_lossy(&result.stdout);
    assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stderr));
    assert!(stdout.contains("seed=20261206 chunks=12"), "{stdout}");
}
