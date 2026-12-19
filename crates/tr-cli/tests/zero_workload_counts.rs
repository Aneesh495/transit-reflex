use std::process::{Command, Output};

fn run(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_transit-reflex"))
        .args(args)
        .output()
        .expect("run transit-reflex")
}

fn out_dir(name: &str) -> String {
    let dir = std::env::temp_dir().join(format!("tr-zero-{}-{}", name, std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir.to_string_lossy().into_owned()
}

// A zero count used to be replaced by a nonzero workload: bench --chunks 0
// evaluated 4 chunks, soak --ticks 0 ran 80 ticks, check-safe --samples 0
// audited 500 samples, and suite --seeds 0 compared 10 rows.
#[test]
fn zero_workload_counts_are_rejected() {
    let cases: [(&[&str], &str); 9] = [
        (&["bench", "--chunks", "0"], "--chunks"),
        (&["soak", "--ticks", "0", "--realtime-secs", "0"], "--ticks"),
        (&["check-safe", "--samples", "0"], "--samples"),
        (&["suite", "--seeds", "0"], "--seeds"),
        (&["suite", "--chunks", "0"], "--chunks"),
        (&["bench-matrix", "--seeds", "0"], "--seeds"),
        (&["bench-matrix", "--chunks", "0"], "--chunks"),
        (&["acceptance", "--chunks", "0"], "--chunks"),
        (&["acceptance", "--ticks", "0"], "--ticks"),
    ];
    for (i, (case, flag)) in cases.iter().enumerate() {
        let dir = out_dir(&format!("bad{i}"));
        let mut args = case.to_vec();
        args.push("--out");
        args.push(&dir);
        let result = run(&args);
        let stderr = String::from_utf8_lossy(&result.stderr);
        assert_eq!(result.status.code(), Some(1), "{args:?}: {stderr}");
        assert!(
            stderr.contains(&format!("{flag} must be at least 1, got 0")),
            "{args:?}: {stderr}"
        );
        assert!(!std::path::Path::new(&dir).exists(), "{args:?} wrote output");
    }
}

#[test]
fn positive_counts_and_zero_realtime_seconds_still_run() {
    let dir = out_dir("bench1");
    let result = run(&["bench", "--chunks", "4", "--out", &dir]);
    assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stderr));

    let dir = out_dir("soak");
    let result = run(&["soak", "--ticks", "80", "--realtime-secs", "0", "--out", &dir]);
    assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stderr));
}
