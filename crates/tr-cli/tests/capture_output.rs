use std::fs;
use std::process::Command;

#[test]
fn second_capture_does_not_mix_or_overwrite_previous_frames() {
    let root = std::env::temp_dir().join(format!("tr-capture-{}", std::process::id()));
    fs::create_dir(&root).unwrap();
    let capture = |seed, ticks| {
        Command::new(env!("CARGO_BIN_EXE_transit-reflex"))
            .args(["capture", "--seed", seed, "--ticks", ticks, "--out"])
            .arg(&root)
            .output().unwrap()
    };
    let first = capture("42", "3");
    assert!(first.status.success(), "{:?}", first);
    let frames = root.join("frames_ppm");
    let original = fs::read(frames.join("frame_00000.ppm")).unwrap();
    let second = capture("91", "1");
    let after = fs::read(frames.join("frame_00000.ppm")).unwrap();
    let count = fs::read_dir(frames).unwrap().count();
    fs::remove_dir_all(root).unwrap();

    assert!(!second.status.success(), "capture reused an earlier frame directory");
    assert!(String::from_utf8_lossy(&second.stderr).contains("frame directory already exists"));
    assert_eq!(count, 3);
    assert!(after == original, "the existing first frame was overwritten");
}
