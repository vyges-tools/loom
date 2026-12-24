//! Kani proofs for the FST count reader. Run: `cargo kani` (see `.github/workflows/kani.yml`).
use super::*;
use crate::{fst_wave, fst_writer};

/// Any bytes, a varint longer than 64 bits included: no panic, and it stops after the first byte without the top bit.
#[kani::proof]
#[kani::unwind(13)]
fn a_varint_of_any_length_is_read_without_a_panic() {
    let b: [u8; 11] = kani::any();
    let last = b.iter().position(|x| x & 0x80 == 0);
    match uvarint(&b, 0) {
        Ok((_, n)) => assert!(last == Some(n - 1)),
        Err(_) => assert!(last.is_none()),
    }
    let mut p = 0;
    assert!(fst_wave::svarint(&b, &mut p).is_ok() == last.is_some());
}

/// Every `u64` written is read back, and no byte is left over.
#[kani::proof]
#[kani::unwind(12)]
fn every_uvarint_written_is_read_back() {
    let v: u64 = kani::any();
    let mut o = Vec::with_capacity(10);
    fst_writer::put_uvarint(&mut o, v);
    let (r, n) = uvarint(&o, 0).ok().unwrap();
    assert!(r == v && n == o.len());
}

/// Every `i64` written is read back by both ways of reading a signed varint.
#[kani::proof]
#[kani::unwind(12)]
fn every_svarint_written_is_read_back() {
    let v: i64 = kani::any();
    let mut o = Vec::with_capacity(10);
    fst_writer::put_svarint(&mut o, v);
    let mut p = 0;
    assert!(fst_wave::svarint(&o, &mut p).ok().unwrap() == v && p == o.len());
    let (raw, n) = uvarint(&o, 0).ok().unwrap();
    assert!(svalue_n(raw, n) == v);
}

/// Any offset, past the end of the file included.
#[kani::proof]
#[kani::unwind(10)]
fn be_u64_refuses_any_offset_outside_the_data() {
    let b: [u8; 12] = kani::any();
    let o: usize = kani::any();
    assert!(be_u64(&b, o).is_ok() == (o <= 4));
}
