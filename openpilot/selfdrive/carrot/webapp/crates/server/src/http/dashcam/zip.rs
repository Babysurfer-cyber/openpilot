//! Stored ZIP members. Sizes and CRC go in front of the data, because some phone
//! apps cannot read a stored member that only gets them behind it.
const LIMIT32: u64 = u32::MAX as u64;
const LIMIT16: usize = u16::MAX as usize;

pub(super) struct Member {
    pub name: String,
    pub size: u32,
    pub crc: u32,
    /// DOS time and date in Korean time.
    pub stamp: (u16, u16),
    pub offset: u64,
}

/// Year, month, day, hour, minute and second in Korean time.
pub(super) fn korean(epoch: u64) -> [u64; 6] {
    let local = epoch + 9 * 3600;
    let (days, seconds) = (local / 86_400, local % 86_400);
    // Years that begin in March end with the leap day.
    let shifted = days + 719_468;
    let (era, day) = (shifted / 146_097, shifted % 146_097);
    let year = (day - day / 1460 + day / 36_524 - day / 146_096) / 365;
    let yearday = day - (365 * year + year / 4 - year / 100);
    let shifted_month = (5 * yearday + 2) / 153;
    let month = (shifted_month + 2) % 12 + 1;
    [
        era * 400 + year + u64::from(month <= 2),
        month,
        yearday - (153 * shifted_month + 2) / 5 + 1,
        seconds / 3600,
        seconds % 3600 / 60,
        seconds % 60,
    ]
}

/// ZIP dates start in 1980. The device clock can be wrong before it syncs.
pub(super) fn stamp(epoch: u64) -> (u16, u16) {
    let [year, month, day, hour, minute, second] = korean(epoch);
    if !(1980..2108).contains(&year) {
        return (0, 1 << 5 | 1);
    }
    (
        (hour << 11 | minute << 5 | (second / 2)) as u16,
        ((year - 1980) << 9 | month << 5 | day) as u16,
    )
}

fn common(out: &mut Vec<u8>, member: &Member, extra: usize) {
    for value in [0, 0, member.stamp.0, member.stamp.1] {
        out.extend(value.to_le_bytes());
    }
    for value in [member.crc, member.size, member.size] {
        out.extend(value.to_le_bytes());
    }
    out.extend((member.name.len() as u16).to_le_bytes());
    out.extend((extra as u16).to_le_bytes());
}

pub(super) fn header(member: &Member) -> Vec<u8> {
    let mut out = b"PK\x03\x04\x14\0".to_vec();
    common(&mut out, member, 0);
    out.extend(member.name.as_bytes());
    out
}

pub(super) fn directory(members: &[Member], start: u64) -> Vec<u8> {
    let mut out = Vec::new();
    for member in members {
        let large = member.offset >= LIMIT32;
        let version: u8 = if large { 45 } else { 20 };
        out.extend([b'P', b'K', 1, 2, version, 3, version, 0]);
        common(&mut out, member, if large { 12 } else { 0 });
        out.extend([0; 6]);
        out.extend((0o644_u32 << 16).to_le_bytes());
        out.extend((member.offset.min(LIMIT32) as u32).to_le_bytes());
        out.extend(member.name.as_bytes());
        if large {
            out.extend([1, 0, 8, 0]);
            out.extend(member.offset.to_le_bytes());
        }
    }
    let (count, size) = (members.len(), out.len() as u64);
    if start >= LIMIT32 || count >= LIMIT16 {
        out.extend(b"PK\x06\x06");
        out.extend(44_u64.to_le_bytes());
        out.extend([45, 0, 45, 0]);
        out.extend([0; 8]);
        for value in [count as u64, count as u64, size, start] {
            out.extend(value.to_le_bytes());
        }
        out.extend(b"PK\x06\x07\0\0\0\0");
        out.extend((start + size).to_le_bytes());
        out.extend(1_u32.to_le_bytes());
    }
    out.extend(b"PK\x05\x06\0\0\0\0");
    for _ in 0..2 {
        out.extend((count.min(LIMIT16) as u16).to_le_bytes());
    }
    out.extend((size as u32).to_le_bytes());
    out.extend((start.min(LIMIT32) as u32).to_le_bytes());
    out.extend([0, 0]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn korean_calendar_including_leap_days() {
        assert_eq!(korean(0), [1970, 1, 1, 9, 0, 0]);
        // 2024-02-29T00:00:00+09:00 and the second before it.
        assert_eq!(korean(1_709_132_400), [2024, 2, 29, 0, 0, 0]);
        assert_eq!(korean(1_709_132_399), [2024, 2, 28, 23, 59, 59]);
        assert_eq!(korean(1_709_218_800), [2024, 3, 1, 0, 0, 0]);
        // 2026-12-31T23:59:58+09:00
        assert_eq!(korean(1_798_729_198), [2026, 12, 31, 23, 59, 58]);
    }

    #[test]
    fn dates_outside_the_format_become_its_first_day() {
        assert_eq!(stamp(0), (0, 0x21));
        assert_eq!(stamp(u32::MAX as u64 * 2), (0, 0x21));
        assert_eq!(
            stamp(1_798_729_198),
            (23 << 11 | 59 << 5 | 29, 46 << 9 | 12 << 5 | 31)
        );
    }

    #[test]
    fn members_behind_four_gibibytes_use_the_large_format() {
        let member = |offset| Member {
            name: "a".into(),
            size: 3,
            crc: 7,
            stamp: (0, 0x21),
            offset,
        };
        let small = directory(&[member(0)], 34);
        assert_eq!(small.len(), 46 + 1 + 22);
        let large = directory(&[member(0), member(LIMIT32)], LIMIT32 + 34);
        assert_eq!(large.len(), 2 * 47 + 12 + 56 + 20 + 22);
        assert_eq!(&large[47 + 42..47 + 46], &[0xff; 4]);
        assert_eq!(&large[47 + 47..47 + 51], &[1, 0, 8, 0]);
        assert_eq!(large[47 + 51..47 + 59], LIMIT32.to_le_bytes());
    }
}
