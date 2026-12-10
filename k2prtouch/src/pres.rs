// SPDX-License-Identifier: GPL-3.0-or-later
//! Exact port of `k2-extras/prtouch_open/pres.py::PressureSampler.check_trigger`
//! across all 9 contact-detection rules.

use alloc::vec;

use crate::math::{m_atan, m_cos, m_fabs, m_sin};

pub const RULE_NORMALIZED_RISE: f64 = 0.8;
pub const RULE_SPIKE_NEIGHBOUR_FRAC: f64 = 0.5;
const STACK_CAP: usize = 256;

/// Trigger return codes:
/// - `0`: `(False, None)`
/// - `1`: `(True, 'out_max_hold')`
/// - `2`: `(True, 'fit_all_rules')`
/// - `-1`: degenerate configuration (`pi_count < 4`), delegate to Python fallback
pub fn check_trigger_slice(
    fit_vals: &[f64],
    pi_count: usize,
    lft_k1_oft: f64,
    min_hold: f64,
    max_hold: f64,
) -> i32 {
    if pi_count < 4 {
        return -1;
    }

    let n = fit_vals.len();

    // Rule 2: out-max-run at end of window
    if n >= (pi_count / 2) {
        if n < 3 {
            return -1;
        }
        if m_fabs(fit_vals[n - 1]) >= max_hold
            && m_fabs(fit_vals[n - 2]) >= max_hold
            && m_fabs(fit_vals[n - 3]) >= max_hold
        {
            return 1;
        }
    }

    // Rule 3: window must be full
    if n != pi_count {
        return 0;
    }

    if pi_count <= STACK_CAP {
        let mut vals_buf = [0.0f64; STACK_CAP];
        let mut vp_buf = [0.0f64; STACK_CAP];
        vals_buf[..pi_count].copy_from_slice(fit_vals);
        check_trigger_with_scratch(
            fit_vals,
            &mut vals_buf[..pi_count],
            &mut vp_buf[..pi_count],
            pi_count,
            lft_k1_oft,
            min_hold,
            max_hold,
        )
    } else {
        let mut vals_vec = vec![0.0f64; pi_count];
        let mut vp_vec = vec![0.0f64; pi_count];
        vals_vec.copy_from_slice(fit_vals);
        check_trigger_with_scratch(
            fit_vals,
            &mut vals_vec,
            &mut vp_vec,
            pi_count,
            lft_k1_oft,
            min_hold,
            max_hold,
        )
    }
}

fn check_trigger_with_scratch(
    fit_vals: &[f64],
    vals: &mut [f64],
    vp: &mut [f64],
    pi_count: usize,
    lft_k1_oft: f64,
    min_hold: f64,
    max_hold: f64,
) -> i32 {
    // Rule 4: lone-spike suppression (mutates `vals` in-place forward)
    let neighbour_limit = max_hold * RULE_SPIKE_NEIGHBOUR_FRAC;
    for i in 1..(pi_count - 1) {
        if vals[i] >= max_hold && vals[i - 1] < neighbour_limit && vals[i + 1] < neighbour_limit {
            vals[i] = vals[i - 1];
        }
    }

    // Rule 5: normalize to [0, 1], rotate endpoint trend flat, find first min, low-pass backfill
    vp.copy_from_slice(vals);
    let mut max_val = vp[0];
    let mut min_val = vp[0];
    for &v in &vp[1..pi_count] {
        if v > max_val {
            max_val = v;
        }
        if v < min_val {
            min_val = v;
        }
    }
    if (max_val - min_val) == 0.0 {
        max_val += 1.0;
    }
    let span = max_val - min_val;
    for slot in vp.iter_mut() {
        *slot = (*slot - min_val) / span;
    }

    let pi_f = pi_count as f64;
    let angle = m_atan((vp[pi_count - 1] - vp[0]) / pi_f);
    let sin_a = m_sin(-angle);
    let cos_a = m_cos(-angle);
    for (i, slot) in vp.iter_mut().enumerate() {
        *slot = (i as f64) * sin_a + (*slot) * cos_a;
    }

    // First occurrence of minimum value (matches `vp.index(min(vp))`)
    let mut min_vp = vp[0];
    let mut out_index = 0usize;
    for (i, &v) in vp.iter().enumerate().skip(1) {
        if v < min_vp {
            min_vp = v;
            out_index = i;
        }
    }

    let lft_coef = lft_k1_oft / 2.0;
    let one_minus_lft = 1.0 - lft_coef;
    if out_index > 0 {
        let prev_val = vals[out_index - 1];
        for _ in out_index..pi_count {
            vals[out_index] = vals[out_index] * lft_coef + prev_val * one_minus_lft;
        }
    }

    // Rule 6: final-three strictly increasing
    let v_last = vals[pi_count - 1];
    let v_prev1 = vals[pi_count - 2];
    let v_prev2 = vals[pi_count - 3];
    if !(v_last > v_prev1 && v_prev1 > v_prev2) {
        return 0;
    }

    // Rule 7: last-three exceed max of rest of window (`vals[0..(pi_count - 3)]`)
    let mut head_max = vals[0];
    for &v in &vals[1..(pi_count - 3)] {
        if v > head_max {
            head_max = v;
        }
    }
    if !(v_last > head_max && v_prev1 > head_max && v_prev2 > head_max) {
        return 0;
    }

    // Rule 8: normalized rise across `0..(pi_count - 1)`
    let mut max_val2 = vals[0];
    let mut min_val2 = vals[0];
    for &v in &vals[1..pi_count] {
        if v > max_val2 {
            max_val2 = v;
        }
        if v < min_val2 {
            min_val2 = v;
        }
    }
    let span2 = max_val2 - min_val2;
    if span2 == 0.0 {
        return 0;
    }
    let normed_last = (vals[pi_count - 1] - min_val2) / span2;
    for i in 0..(pi_count - 1) {
        let normed_i = (vals[i] - min_val2) / span2;
        let scale = ((pi_count - i) as f64) / pi_f;
        if (normed_last - normed_i) / scale < RULE_NORMALIZED_RISE {
            return 0;
        }
    }

    // Rule 9: absolute floor thresholds against ORIGINAL `fit_vals`
    if fit_vals[pi_count - 1] < min_hold
        || fit_vals[pi_count - 2] < (min_hold / 2.0)
        || fit_vals[pi_count - 3] < (min_hold / 3.0)
    {
        return 0;
    }

    2
}
