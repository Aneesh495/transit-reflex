use tr_replay::{rle_decode_actions, rle_encode_actions, SessionLifecycleCounters};

#[test]
fn rle_action_codec_round_trips_exact_ticks() {
    let mut seq = Vec::new();
    for i in 0..600u32 {
        seq.push((i % 5) as u8);
    }
    seq.extend(std::iter::repeat_n(0u8, 300));
    let enc = rle_encode_actions(&seq);
    assert!(enc.len() < seq.len() * 2);
    let dec = rle_decode_actions(&enc).unwrap();
    assert_eq!(dec, seq);

    let counters = SessionLifecycleCounters::default();
    assert!(counters.is_strictly_uninterrupted());
}
