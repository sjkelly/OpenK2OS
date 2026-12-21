use std::sync::Arc;

#[cfg(test)]
pub const NAL_SLICE: u8 = 1;
pub const NAL_IDR: u8 = 5;
pub const NAL_SPS: u8 = 7;
pub const NAL_PPS: u8 = 8;

const START_CODE: &[u8] = &[0x00, 0x00, 0x00, 0x01];

#[derive(Debug, Default, PartialEq, Eq)]
pub struct AccessUnitInfo {
    pub has_sps: bool,
    pub has_pps: bool,
    pub has_idr: bool,
    pub sps: Option<Vec<u8>>,
    pub pps: Option<Vec<u8>>,
}

/// Split an Annex-B byte stream (3- or 4-byte start codes) into raw NAL slices.
pub fn split_annexb(data: &[u8]) -> Vec<&[u8]> {
    let mut offsets: Vec<(usize, usize)> = Vec::new();
    let n = data.len();
    let mut i = 0;
    while i + 3 <= n {
        if i + 4 <= n && data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 0 && data[i + 3] == 1 {
            offsets.push((i, i + 4));
            i += 4;
        } else if data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1 {
            offsets.push((i, i + 3));
            i += 3;
        } else {
            i += 1;
        }
    }

    let mut out = Vec::with_capacity(offsets.len());
    for idx in 0..offsets.len() {
        let start = offsets[idx].1;
        let end = if idx + 1 < offsets.len() {
            offsets[idx + 1].0
        } else {
            n
        };
        if start < end {
            out.push(&data[start..end]);
        }
    }
    out
}

/// Inspect NAL units in one V4L2 H.264 access unit.
pub fn inspect_access_unit(au: &[u8]) -> AccessUnitInfo {
    let mut info = AccessUnitInfo::default();
    for nal in split_annexb(au) {
        if nal.is_empty() {
            continue;
        }
        match nal[0] & 0x1f {
            NAL_SPS => {
                info.has_sps = true;
                info.sps = Some(nal.to_vec());
            }
            NAL_PPS => {
                info.has_pps = true;
                info.pps = Some(nal.to_vec());
            }
            NAL_IDR => {
                info.has_idr = true;
            }
            _ => {}
        }
    }
    info
}

/// Ensure an IDR access unit carries SPS+PPS ahead of the slice so newly joined
/// WebRTC decoders initialize cleanly even if the camera omits repeated SPS/PPS.
pub fn prepare_frame(
    au: &[u8],
    info: &AccessUnitInfo,
    cached_sps: Option<&[u8]>,
    cached_pps: Option<&[u8]>,
) -> Arc<[u8]> {
    if info.has_idr && (!info.has_sps || !info.has_pps) {
        if let (Some(sps), Some(pps)) = (cached_sps, cached_pps) {
            let mut buf = Vec::with_capacity(
                START_CODE.len() + sps.len() + START_CODE.len() + pps.len() + au.len(),
            );
            if !info.has_sps {
                buf.extend_from_slice(START_CODE);
                buf.extend_from_slice(sps);
            }
            if !info.has_pps {
                buf.extend_from_slice(START_CODE);
                buf.extend_from_slice(pps);
            }
            buf.extend_from_slice(au);
            return Arc::from(buf);
        }
    }
    Arc::from(au)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_k2plus_sps_pps_idr_and_pframe() {
        // Real K2 Plus V4L2 H.264 NAL headers observed on /dev/v4l/by-id/main-video0
        let mut keyframe = Vec::new();
        keyframe.extend_from_slice(START_CODE);
        keyframe.extend_from_slice(&[0x67, 0x4d, 0x00, 0x1f, 0x8d, 0x8d, 0x40, 0x28]);
        keyframe.extend_from_slice(START_CODE);
        keyframe.extend_from_slice(&[0x68, 0xee, 0x38, 0x80]);
        keyframe.extend_from_slice(START_CODE);
        keyframe.extend_from_slice(&[0x65, 0x88, 0x80, 0x00, 0x30]);

        let info = inspect_access_unit(&keyframe);
        assert!(info.has_sps);
        assert!(info.has_pps);
        assert!(info.has_idr);
        assert_eq!(info.sps.as_deref(), Some(&[0x67, 0x4d, 0x00, 0x1f, 0x8d, 0x8d, 0x40, 0x28][..]));
        assert_eq!(info.pps.as_deref(), Some(&[0x68, 0xee, 0x38, 0x80][..]));

        let pframe = [0x00, 0x00, 0x00, 0x01, 0x41, 0x9a, 0x00, 0x02];
        let pinfo = inspect_access_unit(&pframe);
        assert!(!pinfo.has_idr);
        assert!(!pinfo.has_sps);
        assert_eq!(split_annexb(&pframe)[0][0] & 0x1f, NAL_SLICE);
    }

    #[test]
    fn prepends_cached_sps_pps_when_idr_lacks_them() {
        let sps = [0x67, 0x4d, 0x00, 0x1f];
        let pps = [0x68, 0xee, 0x38, 0x80];
        let bare_idr = [0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x80];
        let info = inspect_access_unit(&bare_idr);
        let fixed = prepare_frame(&bare_idr, &info, Some(&sps), Some(&pps));
        let fixed_info = inspect_access_unit(&fixed);
        assert!(fixed_info.has_sps);
        assert!(fixed_info.has_pps);
        assert!(fixed_info.has_idr);

        // 3-byte start code, empty NAL skipped, and no-cache passthrough
        let three_byte = [0x00, 0x00, 0x01, 0x65, 0x88, 0x00, 0x00, 0x01];
        let tb_info = inspect_access_unit(&three_byte);
        assert!(tb_info.has_idr);
        let passthrough = prepare_frame(&three_byte, &tb_info, None, None);
        assert_eq!(&passthrough[..], &three_byte);
    }
}
