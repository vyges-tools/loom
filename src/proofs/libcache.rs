//! Kani proofs for the Liberty cache's byte reader: whatever the bytes, a value or `None`, and never past the end.
use super::*;

#[kani::proof]
#[kani::unwind(11)]
fn the_reader_never_leaves_the_data() {
    let b: [u8; 10] = kani::any();
    let i: usize = kani::any();
    kani::assume(i <= b.len());
    let mut r = R { b: &b, i };
    match kani::any::<u8>() {
        0 => drop(r.u8()),
        1 => drop(r.u64()),
        _ => drop(r.f64()),
    }
    assert!(r.i >= i && r.i <= b.len());
}

/// A text with any length written before it.
#[kani::proof]
#[kani::unwind(11)]
fn a_text_of_any_length_never_leaves_the_data() {
    let b: [u8; 12] = kani::any();
    let mut r = R { b: &b, i: 0 };
    let t = r.bytes().map(|t| t.len());
    let n = u64::from_le_bytes(b[..8].try_into().unwrap());
    assert!(t == if n <= 4 { Some(n as usize) } else { None });
    assert!(r.i == 8 + t.unwrap_or(0));
}

/// Every number, NaN and infinities included, comes back with the same bits.
#[kani::proof]
#[kani::unwind(10)]
fn every_number_written_is_read_back() {
    let (x, n): (u64, u64) = (kani::any(), kani::any());
    let mut w = W { b: Vec::with_capacity(16) };
    w.f64(f64::from_bits(x));
    w.u64(n);
    let mut r = R { b: &w.b, i: 0 };
    assert!(r.f64().unwrap().to_bits() == x);
    assert!(r.u64() == Some(n));
    assert!(r.i == w.b.len());
}
