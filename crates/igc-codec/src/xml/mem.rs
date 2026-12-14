//! Plain replacements for the three `memchr` functions roxmltree uses.

pub(crate) fn memchr(a: u8, hay: &[u8]) -> Option<usize> {
    hay.iter().position(|&b| b == a)
}

pub(crate) fn memchr2(a: u8, b: u8, hay: &[u8]) -> Option<usize> {
    hay.iter().position(|&c| c == a || c == b)
}

pub(crate) fn memchr_iter(a: u8, hay: &[u8]) -> impl Iterator<Item = usize> + '_ {
    hay.iter()
        .enumerate()
        .filter_map(move |(i, &b)| (b == a).then_some(i))
}
