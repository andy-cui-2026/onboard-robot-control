// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! USB CDC protocol V2, gimbal-firmware 9a5415e24ef420f09284945dbd5cdb670bce1730.

#[derive(Debug, PartialEq)]
pub(super) struct Frame {
    pub kind: u8,
    pub session: u64,
    pub seq: u32,
    pub payload: Vec<u8>,
}

fn crc32(bytes: &[u8]) -> u32 {
    let mut remainder = u32::MAX;
    for &byte in bytes {
        remainder ^= u32::from(byte);
        for _ in 0..8 {
            let low = remainder & 1;
            remainder = (remainder >> 1) ^ (0xedb8_8320 & 0u32.wrapping_sub(low));
        }
    }
    !remainder
}

impl Frame {
    pub fn encode(kind: u8, session: u64, seq: u32, payload: &[u8]) -> Vec<u8> {
        // All host packets have fixed, bounded payloads.
        assert!(payload.len() <= 492);
        let mut raw = vec![2, kind];
        raw.extend_from_slice(&(payload.len() as u16).to_le_bytes());
        raw.extend_from_slice(&session.to_le_bytes());
        raw.extend_from_slice(&seq.to_le_bytes());
        raw.extend_from_slice(payload);
        raw.extend_from_slice(&crc32(&raw).to_le_bytes());

        let mut out = vec![0];
        let mut start = 0;
        for value in raw {
            if value == 0 {
                out[start] = (out.len() - start) as u8;
                start = out.len();
                out.push(0);
            } else {
                out.push(value);
                if out.len() - start == 255 {
                    out[start] = 255;
                    start = out.len();
                    out.push(0);
                }
            }
        }
        out[start] = (out.len() - start) as u8;
        out.push(0);
        out
    }

    fn decode(mut encoded: &[u8]) -> Option<Self> {
        let mut raw = Vec::with_capacity(encoded.len());
        while let Some((&code, rest)) = encoded.split_first() {
            let (data, next) = rest.split_at_checked(usize::from(code.checked_sub(1)?))?;
            raw.extend_from_slice(data);
            if code < 255 && !next.is_empty() {
                raw.push(0);
            }
            encoded = next;
        }
        if !(20..=512).contains(&raw.len()) || raw[0] != 2 {
            return None;
        }
        let end = raw.len() - 4;
        let size = usize::from(u16::from_le_bytes(raw[2..4].try_into().ok()?));
        if 16 + size != end || raw[end..] != crc32(&raw[..end]).to_le_bytes() {
            return None;
        }
        Some(Self {
            kind: raw[1],
            session: u64::from_le_bytes(raw[4..12].try_into().ok()?),
            seq: u32::from_le_bytes(raw[12..16].try_into().ok()?),
            payload: raw[16..end].to_vec(),
        })
    }
}

#[derive(Default)]
pub(super) struct Decoder {
    encoded: Vec<u8>,
    overflow: bool,
}

impl Decoder {
    pub fn push(&mut self, byte: u8) -> Option<Frame> {
        if byte == 0 {
            let result = if self.overflow {
                None
            } else {
                Frame::decode(&self.encoded)
            };
            self.encoded.clear();
            self.overflow = false;
            result
        } else {
            if self.encoded.len() == 515 {
                self.overflow = true;
            } else {
                self.encoded.push(byte);
            }
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SESSION: u64 = 0x0123456789abcdef;
    // The protocol.md and DUAL_AXIS.md interoperability vectors include the delimiter.
    pub(super) const STOP: &[u8] = &[
        4, 2, 2, 10, 10, 239, 205, 171, 137, 103, 69, 35, 1, 1, 1, 1, 2, 1, 1, 1, 1, 1, 2, 100, 1,
        1, 5, 222, 238, 118, 119, 0,
    ];
    const RELATIVE: &[u8] = &[
        4, 2, 2, 14, 10, 239, 205, 171, 137, 103, 69, 35, 1, 42, 1, 1, 3, 13, 3, 1, 3, 242, 65, 1,
        4, 140, 193, 100, 1, 1, 5, 7, 132, 124, 66, 0,
    ];

    #[test]
    fn published_firmware_vectors_match_both_directions() {
        assert_eq!(crc32(b"123456789"), 0xcbf43926);
        let cases: &[(u32, &[u8], &[u8])] = &[
            (1, &[1, 0, 0, 0, 0, 0, 100, 0, 0, 0], STOP),
            (
                42,
                &[13, 3, 0, 0, 242, 65, 0, 0, 140, 193, 100, 0, 0, 0],
                RELATIVE,
            ),
        ];
        for &(seq, body, expected) in cases {
            assert_eq!(Frame::encode(2, SESSION, seq, body), expected);
            let mut decoder = Decoder::default();
            let frame = expected.iter().find_map(|&v| decoder.push(v)).unwrap();
            assert_eq!(
                (
                    frame.kind,
                    frame.session,
                    frame.seq,
                    frame.payload.as_slice()
                ),
                (2, SESSION, seq, body)
            );
        }
    }

    #[test]
    fn drops_corrupt_and_oversize_packets_through_their_delimiters() {
        let mut decoder = Decoder::default();
        let mut corrupt = STOP.to_vec();
        corrupt[25] ^= 0x10;
        let input = corrupt
            .into_iter()
            .chain([7; 600])
            .chain(STOP.iter().copied())
            .chain(RELATIVE.iter().copied());
        let packets: Vec<_> = input.filter_map(|b| decoder.push(b)).collect();
        assert_eq!(packets.len(), 1);
        assert_eq!(packets[0].seq, 42);
    }
}
