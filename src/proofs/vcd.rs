//! Kani proof for the weight of a value change: every pair of characters.
use super::*;

#[kani::proof]
fn change_weight_is_symmetric_and_zero_only_without_a_change() {
    let (a, b): (char, char) = (kani::any(), kani::any());
    let w = change_weight(a, b, SCALAR_X_WEIGHT);
    assert!(w == change_weight(b, a, SCALAR_X_WEIGHT));
    let same = a.to_ascii_uppercase() == b.to_ascii_uppercase();
    let xz = |c: char| matches!(c, 'x' | 'X' | 'z' | 'Z');
    assert!((w == 0.0) == (same || (xz(a) && xz(b))));
}
