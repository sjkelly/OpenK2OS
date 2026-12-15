//! Exact `f64` port of Klipper `extras/bed_mesh.py`:
//! - `ZMesh._sample_lagrange`
//! - `ZMesh._sample_bicubic`
//! - `ZMesh.calc_z`
//! - `MoveSplitter.build_move` + `MoveSplitter.split`

use alloc::vec::Vec;
use core::slice;

use crate::math::{m_fabs, m_floor, m_max, m_sqrt};

#[inline(always)]
pub(crate) fn lerp(t: f64, v0: f64, v1: f64) -> f64 {
    (1.0 - t) * v0 + t * v1
}

#[inline(always)]
pub(crate) fn isclose_zero(d: f64) -> bool {
    let ad = m_fabs(d);
    ad <= m_max(1e-9 * ad, 1e-10)
}

#[inline(always)]
fn get_linear_index(coord: f64, mesh_min: f64, mesh_cnt: usize, mesh_dist: f64) -> (f64, usize) {
    let f_idx = m_floor((coord - mesh_min) / mesh_dist);
    let max_idx = mesh_cnt - 2;
    let max_f = max_idx as f64;
    let idx = if !(f_idx >= 0.0) {
        0usize
    } else if f_idx >= max_f {
        max_idx
    } else {
        f_idx as usize
    };
    let c_idx = mesh_min + mesh_dist * (idx as f64);
    let raw_t = (coord - c_idx) / mesh_dist;
    let t = if raw_t < 0.0 {
        0.0
    } else if raw_t > 1.0 {
        1.0
    } else {
        raw_t
    };
    (t, idx)
}

#[inline(always)]
pub fn mesh_calc_z_slice(
    tbl: &[f64],
    mesh_x_cnt: usize,
    mesh_y_cnt: usize,
    mesh_x_min: f64,
    mesh_x_dist: f64,
    mesh_y_min: f64,
    mesh_y_dist: f64,
    offset_x: f64,
    offset_y: f64,
    x: f64,
    y: f64,
) -> f64 {
    let (tx, xidx) = get_linear_index(x + offset_x, mesh_x_min, mesh_x_cnt, mesh_x_dist);
    let (ty, yidx) = get_linear_index(y + offset_y, mesh_y_min, mesh_y_cnt, mesh_y_dist);
    let row0 = yidx * mesh_x_cnt;
    let row1 = (yidx + 1) * mesh_x_cnt;
    let z0 = lerp(tx, tbl[row0 + xidx], tbl[row0 + xidx + 1]);
    let z1 = lerp(tx, tbl[row1 + xidx], tbl[row1 + xidx + 1]);
    lerp(ty, z0, z1)
}

fn checked_mesh_dims(
    px_cnt: usize,
    py_cnt: usize,
    x_mult: usize,
    y_mult: usize,
    min_probe: usize,
) -> Option<(usize, usize, usize)> {
    if px_cnt < min_probe || py_cnt < min_probe || x_mult < 1 || y_mult < 1 {
        return None;
    }
    let mx = (px_cnt - 1).checked_mul(x_mult)?.checked_add(1)?;
    let my = (py_cnt - 1).checked_mul(y_mult)?.checked_add(1)?;
    let total = mx.checked_mul(my)?;
    Some((mx, my, total))
}

#[inline(always)]
fn cardinal_spline(p0: f64, p1: f64, p2: f64, p3: f64, t: f64, tension: f64) -> f64 {
    let t2 = t * t;
    let t3 = t2 * t;
    let m1 = tension * (p2 - p0);
    let m2 = tension * (p3 - p1);
    let a = p1 * (2.0 * t3 - 3.0 * t2 + 1.0);
    let b = p2 * (-2.0 * t3 + 3.0 * t2);
    let c = m1 * (t3 - 2.0 * t2 + t);
    let d = m2 * (t3 - t2);
    a + b + c + d
}

/// Exact port of `ZMesh._sample_lagrange`.
///
/// `probed` has length `py_cnt * px_cnt` (row-major `[y * px_cnt + x]`).
/// `out_grid` has length `out_len >= mesh_y_count * mesh_x_count`, where
/// `mesh_x_count = (px_cnt - 1) * x_mult + 1` and `mesh_y_count = (py_cnt - 1) * y_mult + 1`.
/// Returns `0` on success, `< 0` on invalid arguments.
#[no_mangle]
pub extern "C" fn k2fast_mesh_interpolate_lagrange(
    probed: *const f64,
    px_cnt: usize,
    py_cnt: usize,
    x_mult: usize,
    y_mult: usize,
    mesh_x_min: f64,
    mesh_x_dist: f64,
    mesh_y_min: f64,
    mesh_y_dist: f64,
    out_grid: *mut f64,
    out_len: usize,
) -> i32 {
    if probed.is_null() || out_grid.is_null() {
        return -1;
    }
    let Some(probed_len) = px_cnt.checked_mul(py_cnt) else {
        return -1;
    };
    let Some((mesh_x_cnt, mesh_y_cnt, total)) = checked_mesh_dims(px_cnt, py_cnt, x_mult, y_mult, 2)
    else {
        return -1;
    };
    if out_len < total {
        return -2;
    }

    let z_matrix = unsafe { slice::from_raw_parts(probed, probed_len) };
    let grid = unsafe { slice::from_raw_parts_mut(out_grid, total) };

    // Seed probed points and zero everything else.
    for j in 0..mesh_y_cnt {
        let row_off = j * mesh_x_cnt;
        let y_is_probed = (j % y_mult) == 0;
        let py = j / y_mult;
        for i in 0..mesh_x_cnt {
            grid[row_off + i] = if y_is_probed && (i % x_mult) == 0 {
                z_matrix[py * px_cnt + (i / x_mult)]
            } else {
                0.0
            };
        }
    }

    // Interpolate X coordinates along probed Y-rows.
    // Precompute (n, d) pairs per (col, p) so (z * n) / d has the exact same
    // IEEE-754 rounding as bed_mesh.py while avoiding redundant O(py_cnt) work.
    if x_mult > 1 {
        let mut x_nd = Vec::with_capacity(mesh_x_cnt * px_cnt);
        x_nd.resize(mesh_x_cnt * px_cnt, (0.0f64, 1.0f64));
        for col in 0..mesh_x_cnt {
            if col % x_mult == 0 {
                continue;
            }
            let x = mesh_x_min + mesh_x_dist * (col as f64);
            for p in 0..px_cnt {
                let xp = mesh_x_min + mesh_x_dist * ((p * x_mult) as f64);
                let mut n = 1.0f64;
                let mut d = 1.0f64;
                for q in 0..px_cnt {
                    if q == p {
                        continue;
                    }
                    let xq = mesh_x_min + mesh_x_dist * ((q * x_mult) as f64);
                    n *= x - xq;
                    d *= xp - xq;
                }
                x_nd[col * px_cnt + p] = (n, d);
            }
        }

        for row in (0..mesh_y_cnt).step_by(y_mult) {
            let row_off = row * mesh_x_cnt;
            for col in 0..mesh_x_cnt {
                if col % x_mult == 0 {
                    continue;
                }
                let nd_base = col * px_cnt;
                let mut acc = 0.0f64;
                for p in 0..px_cnt {
                    let (n, d) = x_nd[nd_base + p];
                    let z = grid[row_off + p * x_mult];
                    acc += z * n / d;
                }
                grid[row_off + col] = acc;
            }
        }
    }

    // Interpolate Y coordinates across all X-columns.
    if y_mult > 1 {
        let mut y_nd = Vec::with_capacity(mesh_y_cnt * py_cnt);
        y_nd.resize(mesh_y_cnt * py_cnt, (0.0f64, 1.0f64));
        for row in 0..mesh_y_cnt {
            if row % y_mult == 0 {
                continue;
            }
            let y = mesh_y_min + mesh_y_dist * (row as f64);
            for p in 0..py_cnt {
                let yp = mesh_y_min + mesh_y_dist * ((p * y_mult) as f64);
                let mut n = 1.0f64;
                let mut d = 1.0f64;
                for q in 0..py_cnt {
                    if q == p {
                        continue;
                    }
                    let yq = mesh_y_min + mesh_y_dist * ((q * y_mult) as f64);
                    n *= y - yq;
                    d *= yp - yq;
                }
                y_nd[row * py_cnt + p] = (n, d);
            }
        }

        for col in 0..mesh_x_cnt {
            for row in 0..mesh_y_cnt {
                if row % y_mult == 0 {
                    continue;
                }
                let nd_base = row * py_cnt;
                let mut acc = 0.0f64;
                for p in 0..py_cnt {
                    let (n, d) = y_nd[nd_base + p];
                    let z = grid[(p * y_mult) * mesh_x_cnt + col];
                    acc += z * n / d;
                }
                grid[row * mesh_x_cnt + col] = acc;
            }
        }
    }

    0
}

/// Exact port of `ZMesh._sample_bicubic` (cardinal spline with tension).
///
/// Returns `0` on success, `< 0` on invalid arguments.
#[no_mangle]
pub extern "C" fn k2fast_mesh_interpolate_bicubic(
    probed: *const f64,
    px_cnt: usize,
    py_cnt: usize,
    x_mult: usize,
    y_mult: usize,
    _mesh_x_min: f64,
    _mesh_x_dist: f64,
    _mesh_y_min: f64,
    _mesh_y_dist: f64,
    tension: f64,
    out_grid: *mut f64,
    out_len: usize,
) -> i32 {
    if probed.is_null() || out_grid.is_null() {
        return -1;
    }
    let Some(probed_len) = px_cnt.checked_mul(py_cnt) else {
        return -1;
    };
    let Some((mesh_x_cnt, mesh_y_cnt, total)) = checked_mesh_dims(px_cnt, py_cnt, x_mult, y_mult, 3)
    else {
        return -1;
    };
    if out_len < total {
        return -2;
    }

    let z_matrix = unsafe { slice::from_raw_parts(probed, probed_len) };
    let grid = unsafe { slice::from_raw_parts_mut(out_grid, total) };

    for j in 0..mesh_y_cnt {
        let row_off = j * mesh_x_cnt;
        let y_is_probed = (j % y_mult) == 0;
        let py = j / y_mult;
        for i in 0..mesh_x_cnt {
            grid[row_off + i] = if y_is_probed && (i % x_mult) == 0 {
                z_matrix[py * px_cnt + (i / x_mult)]
            } else {
                0.0
            };
        }
    }

    // Interpolate X values on probed Y-rows.
    if x_mult > 1 {
        let last_pt = mesh_x_cnt - 1 - x_mult;
        let inv_xm = x_mult as f64;
        for y in (0..mesh_y_cnt).step_by(y_mult) {
            let row_off = y * mesh_x_cnt;
            for x in 0..mesh_x_cnt {
                if x % x_mult == 0 {
                    continue;
                }
                let (p0, p1, p2, p3, t) = if x < x_mult {
                    let v0 = grid[row_off];
                    (
                        v0,
                        v0,
                        grid[row_off + x_mult],
                        grid[row_off + 2 * x_mult],
                        (x as f64) / inv_xm,
                    )
                } else if x > last_pt {
                    let v_end = grid[row_off + last_pt + x_mult];
                    (
                        grid[row_off + last_pt - x_mult],
                        grid[row_off + last_pt],
                        v_end,
                        v_end,
                        ((x - last_pt) as f64) / inv_xm,
                    )
                } else {
                    let i = (x / x_mult) * x_mult;
                    (
                        grid[row_off + i - x_mult],
                        grid[row_off + i],
                        grid[row_off + i + x_mult],
                        grid[row_off + i + 2 * x_mult],
                        ((x - i) as f64) / inv_xm,
                    )
                };
                grid[row_off + x] = cardinal_spline(p0, p1, p2, p3, t, tension);
            }
        }
    }

    // Interpolate Y values across all X-columns.
    if y_mult > 1 {
        let last_pt = mesh_y_cnt - 1 - y_mult;
        let inv_ym = y_mult as f64;
        for x in 0..mesh_x_cnt {
            for y in 0..mesh_y_cnt {
                if y % y_mult == 0 {
                    continue;
                }
                let (p0, p1, p2, p3, t) = if y < y_mult {
                    let v0 = grid[x];
                    (
                        v0,
                        v0,
                        grid[y_mult * mesh_x_cnt + x],
                        grid[(2 * y_mult) * mesh_x_cnt + x],
                        (y as f64) / inv_ym,
                    )
                } else if y > last_pt {
                    let v_end = grid[(last_pt + y_mult) * mesh_x_cnt + x];
                    (
                        grid[(last_pt - y_mult) * mesh_x_cnt + x],
                        grid[last_pt * mesh_x_cnt + x],
                        v_end,
                        v_end,
                        ((y - last_pt) as f64) / inv_ym,
                    )
                } else {
                    let i = (y / y_mult) * y_mult;
                    (
                        grid[(i - y_mult) * mesh_x_cnt + x],
                        grid[i * mesh_x_cnt + x],
                        grid[(i + y_mult) * mesh_x_cnt + x],
                        grid[(i + 2 * y_mult) * mesh_x_cnt + x],
                        ((y - i) as f64) / inv_ym,
                    )
                };
                grid[y * mesh_x_cnt + x] = cardinal_spline(p0, p1, p2, p3, t, tension);
            }
        }
    }

    0
}

/// Bilinear mesh Z lookup matching `ZMesh.calc_z(x, y)`.
#[no_mangle]
pub extern "C" fn k2fast_mesh_calc_z(
    mesh_grid: *const f64,
    mesh_x_cnt: usize,
    mesh_y_cnt: usize,
    mesh_x_min: f64,
    mesh_x_dist: f64,
    mesh_y_min: f64,
    mesh_y_dist: f64,
    offset_x: f64,
    offset_y: f64,
    x: f64,
    y: f64,
) -> f64 {
    if mesh_grid.is_null() || mesh_x_cnt < 2 || mesh_y_cnt < 2 || mesh_x_dist <= 0.0 || mesh_y_dist <= 0.0 {
        return 0.0;
    }
    let Some(total) = mesh_x_cnt.checked_mul(mesh_y_cnt) else {
        return 0.0;
    };
    let tbl = unsafe { slice::from_raw_parts(mesh_grid, total) };
    mesh_calc_z_slice(
        tbl,
        mesh_x_cnt,
        mesh_y_cnt,
        mesh_x_min,
        mesh_x_dist,
        mesh_y_min,
        mesh_y_dist,
        offset_x,
        offset_y,
        x,
        y,
    )
}

/// Exact port of `MoveSplitter.build_move` + `while not traverse_complete: split()`.
///
/// Writes split `n_axes`-element waypoints sequentially into `out_pts` (up to `out_max_pts`).
/// Returns the total number of split waypoints (`>= 1`). If the returned count exceeds
/// `out_max_pts`, no buffer overflow occurs and the caller can reallocate `out_pts` to
/// `returned_count * n_axes` doubles and call again.
/// Returns `< 0` on invalid arguments.
#[no_mangle]
pub extern "C" fn k2fast_mesh_split_move(
    mesh_grid: *const f64,
    mesh_x_cnt: usize,
    mesh_y_cnt: usize,
    mesh_x_min: f64,
    mesh_x_dist: f64,
    mesh_y_min: f64,
    mesh_y_dist: f64,
    offset_x: f64,
    offset_y: f64,
    fade_target: f64,
    z_factor: f64,
    move_check_distance: f64,
    split_delta_z: f64,
    prev_pos: *const f64,
    next_pos: *const f64,
    n_axes: usize,
    out_pts: *mut f64,
    out_max_pts: usize,
) -> i32 {
    if mesh_grid.is_null()
        || prev_pos.is_null()
        || next_pos.is_null()
        || (out_max_pts > 0 && out_pts.is_null())
        || mesh_x_cnt < 2
        || mesh_y_cnt < 2
        || n_axes < 4
        || !(mesh_x_dist > 0.0)
        || !(mesh_y_dist > 0.0)
        || !(move_check_distance > 0.0)
        || !(split_delta_z > 0.0)
    {
        return -1;
    }
    let Some(total_grid) = mesh_x_cnt.checked_mul(mesh_y_cnt) else {
        return -1;
    };
    let Some(out_floats) = out_max_pts.checked_mul(n_axes) else {
        return -1;
    };

    let tbl = unsafe { slice::from_raw_parts(mesh_grid, total_grid) };
    let prev = unsafe { slice::from_raw_parts(prev_pos, n_axes) };
    let next = unsafe { slice::from_raw_parts(next_pos, n_axes) };
    let out = if out_max_pts > 0 {
        unsafe { slice::from_raw_parts_mut(out_pts, out_floats) }
    } else {
        &mut [][..]
    };

    let calc_z_off = |x: f64, y: f64| -> f64 {
        let z = mesh_calc_z_slice(
            tbl,
            mesh_x_cnt,
            mesh_y_cnt,
            mesh_x_min,
            mesh_x_dist,
            mesh_y_min,
            mesh_y_dist,
            offset_x,
            offset_y,
            x,
            y,
        );
        z_factor * (z - fade_target) + fade_target
    };

    // Fast zero-alloc stack path for up to 16 axes; Vec fallback if > 16.
    let mut stack_curr = [0.0f64; 16];
    let mut stack_move = [false; 16];
    let mut heap_curr: Vec<f64>;
    let mut heap_move: Vec<bool>;
    let (current_pos, axis_move): (&mut [f64], &mut [bool]) = if n_axes <= 16 {
        (&mut stack_curr[..n_axes], &mut stack_move[..n_axes])
    } else {
        heap_curr = Vec::with_capacity(n_axes);
        heap_curr.resize(n_axes, 0.0);
        heap_move = Vec::with_capacity(n_axes);
        heap_move.resize(n_axes, false);
        (&mut heap_curr[..], &mut heap_move[..])
    };

    let mut d2_xyz = 0.0f64;
    for k in 0..n_axes {
        current_pos[k] = prev[k];
        let d = next[k] - prev[k];
        if k < 3 {
            d2_xyz += d * d;
        }
        axis_move[k] = !isclose_zero(d);
    }
    let total_move_length = m_sqrt(d2_xyz);

    let mut z_offset = calc_z_off(prev[0], prev[1]);
    let mut distance_checked = 0.0f64;
    let mut count = 0usize;

    if axis_move[0] || axis_move[1] {
        while distance_checked + move_check_distance < total_move_length {
            distance_checked += move_check_distance;
            let t = distance_checked / total_move_length;
            if t > 1.0 || t < 0.0 {
                return -2;
            }
            for k in 0..n_axes {
                if axis_move[k] {
                    current_pos[k] = lerp(t, prev[k], next[k]);
                }
            }
            let next_z = calc_z_off(current_pos[0], current_pos[1]);
            if m_fabs(next_z - z_offset) >= split_delta_z {
                z_offset = next_z;
                if count < out_max_pts {
                    let base = count * n_axes;
                    for k in 0..n_axes {
                        out[base + k] = current_pos[k];
                    }
                    out[base + 2] += z_offset;
                }
                count += 1;
                if count > (i32::MAX as usize) {
                    return -2;
                }
            }
        }
    }

    // Final endpoint segment
    let end_z_offset = calc_z_off(next[0], next[1]);
    if count < out_max_pts {
        let base = count * n_axes;
        for k in 0..n_axes {
            out[base + k] = next[k];
        }
        out[base + 2] += end_z_offset;
    }
    count += 1;
    if count > (i32::MAX as usize) {
        return -2;
    }

    count as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_lagrange_and_bicubic_preserve_probed_nodes() {
        let px = 4usize;
        let py = 4usize;
        let x_mult = 4usize;
        let y_mult = 4usize;
        let mx = (px - 1) * x_mult + 1;
        let my = (py - 1) * y_mult + 1;
        let mut probed = [0.0f64; 16];
        for y in 0..py {
            for x in 0..px {
                probed[y * px + x] = 0.05 * (x as f64) - 0.03 * (y as f64) + 0.01 * ((x * y) as f64);
            }
        }
        let mut out_lag = vec![0.0f64; mx * my];
        let mut out_bic = vec![0.0f64; mx * my];
        assert_eq!(
            k2fast_mesh_interpolate_lagrange(
                probed.as_ptr(),
                px,
                py,
                x_mult,
                y_mult,
                10.0,
                5.0,
                10.0,
                5.0,
                out_lag.as_mut_ptr(),
                out_lag.len(),
            ),
            0
        );
        assert_eq!(
            k2fast_mesh_interpolate_bicubic(
                probed.as_ptr(),
                px,
                py,
                x_mult,
                y_mult,
                10.0,
                5.0,
                10.0,
                5.0,
                0.2,
                out_bic.as_mut_ptr(),
                out_bic.len(),
            ),
            0
        );
        for y in 0..py {
            for x in 0..px {
                let expected = probed[y * px + x];
                assert!((out_lag[(y * y_mult) * mx + (x * x_mult)] - expected).abs() < 1e-12);
                assert!((out_bic[(y * y_mult) * mx + (x * x_mult)] - expected).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn test_split_move_diagonal_and_capacity_probe() {
        // Simple 3x3 grid with steep Z gradient from 0.0 to 0.5 mm across X: 0..100
        let grid = [
            0.0, 0.25, 0.50, // y=0
            0.0, 0.25, 0.50, // y=50
            0.0, 0.25, 0.50, // y=100
        ];
        let prev = [0.0, 0.0, 0.2, 0.0];
        let next = [100.0, 100.0, 0.2, 5.0];
        let needed = k2fast_mesh_split_move(
            grid.as_ptr(),
            3,
            3,
            0.0,
            50.0,
            0.0,
            50.0,
            0.0,
            0.0,
            0.0,
            1.0,
            5.0,
            0.025,
            prev.as_ptr(),
            next.as_ptr(),
            4,
            core::ptr::null_mut(),
            0,
        );
        assert!(needed > 5);
        let mut pts = vec![0.0f64; (needed as usize) * 4];
        let got = k2fast_mesh_split_move(
            grid.as_ptr(),
            3,
            3,
            0.0,
            50.0,
            0.0,
            50.0,
            0.0,
            0.0,
            0.0,
            1.0,
            5.0,
            0.025,
            prev.as_ptr(),
            next.as_ptr(),
            4,
            pts.as_mut_ptr(),
            needed as usize,
        );
        assert_eq!(got, needed);
        let last = &pts[((got as usize) - 1) * 4..];
        assert!((last[0] - 100.0).abs() < 1e-12);
        assert!((last[1] - 100.0).abs() < 1e-12);
        assert!((last[2] - 0.7).abs() < 1e-12);
        assert!((last[3] - 5.0).abs() < 1e-12);
    }

    #[test]
    fn test_mesh_calc_z_clamping_offsets_and_error_guards() {
        let grid = [
            0.10, 0.20, 0.30, // y=10
            0.40, 0.50, 0.60, // y=60
        ];
        // Invalid args return 0.0 safely
        assert_eq!(k2fast_mesh_calc_z(core::ptr::null(), 3, 2, 10.0, 50.0, 10.0, 50.0, 0.0, 0.0, 35.0, 35.0), 0.0);
        assert_eq!(k2fast_mesh_calc_z(grid.as_ptr(), 1, 2, 10.0, 50.0, 10.0, 50.0, 0.0, 0.0, 35.0, 35.0), 0.0);
        assert_eq!(k2fast_mesh_calc_z(grid.as_ptr(), 3, 2, 10.0, 0.0, 10.0, 50.0, 0.0, 0.0, 35.0, 35.0), 0.0);

        // Bilinear center of cell (x=35 -> t=0.5 between 10 and 60, y=35 -> t=0.5 between 10 and 60)
        // avg(0.10, 0.20, 0.40, 0.50) = 0.30
        let z_mid = k2fast_mesh_calc_z(grid.as_ptr(), 3, 2, 10.0, 50.0, 10.0, 50.0, 0.0, 0.0, 35.0, 35.0);
        assert!((z_mid - 0.30).abs() < 1e-12, "z_mid={z_mid}");

        // With offset_x=5, offset_y=-5: query (30, 40) maps to (35, 35)
        let z_off = k2fast_mesh_calc_z(grid.as_ptr(), 3, 2, 10.0, 50.0, 10.0, 50.0, 5.0, -5.0, 30.0, 40.0);
        assert!((z_off - 0.30).abs() < 1e-12, "z_off={z_off}");

        // Out-of-bounds clamping to all 4 corners
        assert!((k2fast_mesh_calc_z(grid.as_ptr(), 3, 2, 10.0, 50.0, 10.0, 50.0, 0.0, 0.0, -50.0, -50.0) - 0.10).abs() < 1e-12);
        assert!((k2fast_mesh_calc_z(grid.as_ptr(), 3, 2, 10.0, 50.0, 10.0, 50.0, 0.0, 0.0, 999.0, -50.0) - 0.30).abs() < 1e-12);
        assert!((k2fast_mesh_calc_z(grid.as_ptr(), 3, 2, 10.0, 50.0, 10.0, 50.0, 0.0, 0.0, -50.0, 999.0) - 0.40).abs() < 1e-12);
        assert!((k2fast_mesh_calc_z(grid.as_ptr(), 3, 2, 10.0, 50.0, 10.0, 50.0, 0.0, 0.0, 999.0, 999.0) - 0.60).abs() < 1e-12);

        // Interpolation error guards (null, <2 pts, undersized output buffer, bicubic <3 pts)
        let probed = [0.0f64; 9];
        let mut small = [0.0f64; 4];
        assert_eq!(k2fast_mesh_interpolate_lagrange(core::ptr::null(), 3, 3, 2, 2, 0.0, 10.0, 0.0, 10.0, small.as_mut_ptr(), 4), -1);
        assert_eq!(k2fast_mesh_interpolate_lagrange(probed.as_ptr(), 1, 3, 2, 2, 0.0, 10.0, 0.0, 10.0, small.as_mut_ptr(), 4), -1);
        assert_eq!(k2fast_mesh_interpolate_lagrange(probed.as_ptr(), 3, 3, 2, 2, 0.0, 10.0, 0.0, 10.0, small.as_mut_ptr(), 4), -2);
        assert_eq!(k2fast_mesh_interpolate_bicubic(core::ptr::null(), 3, 3, 2, 2, 0.0, 10.0, 0.0, 10.0, 0.2, small.as_mut_ptr(), 4), -1);
        assert_eq!(k2fast_mesh_interpolate_bicubic(probed.as_ptr(), 2, 2, 2, 2, 0.0, 10.0, 0.0, 10.0, 0.2, small.as_mut_ptr(), 4), -1);
        assert_eq!(k2fast_mesh_interpolate_bicubic(probed.as_ptr(), 3, 3, 2, 2, 0.0, 10.0, 0.0, 10.0, 0.2, small.as_mut_ptr(), 4), -2);
    }

    #[test]
    fn test_mesh_split_move_fade_z_only_many_axes_and_guards() {
        let grid = [
            0.0, 0.40,
            0.0, 0.40,
        ];
        let prev4 = [0.0, 0.0, 1.0, 0.0];
        let next4 = [0.0, 0.0, 2.0, 1.0]; // Z+E only, no XY motion

        // Invalid args
        assert_eq!(k2fast_mesh_split_move(core::ptr::null(), 2, 2, 0.0, 50.0, 0.0, 50.0, 0.0, 0.0, 0.0, 1.0, 5.0, 0.025, prev4.as_ptr(), next4.as_ptr(), 4, core::ptr::null_mut(), 0), -1);
        assert_eq!(k2fast_mesh_split_move(grid.as_ptr(), 2, 2, 0.0, 50.0, 0.0, 50.0, 0.0, 0.0, 0.0, 1.0, 5.0, 0.025, prev4.as_ptr(), next4.as_ptr(), 3, core::ptr::null_mut(), 0), -1);
        assert_eq!(k2fast_mesh_split_move(grid.as_ptr(), 2, 2, 0.0, 50.0, 0.0, 50.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.025, prev4.as_ptr(), next4.as_ptr(), 4, core::ptr::null_mut(), 0), -1);

        // Z-only move returns single endpoint with fade_target + z_factor*(z - fade_target)
        let mut out4 = [0.0f64; 4];
        let cnt = k2fast_mesh_split_move(
            grid.as_ptr(), 2, 2, 0.0, 50.0, 0.0, 50.0, 0.0, 0.0,
            0.10, 0.5, 5.0, 0.025,
            prev4.as_ptr(), next4.as_ptr(), 4, out4.as_mut_ptr(), 1,
        );
        assert_eq!(cnt, 1);
        // mesh_z(0,0) = 0.0 -> z_off = 0.5*(0.0 - 0.10) + 0.10 = 0.05 -> Z = 2.05
        assert!((out4[2] - 2.05).abs() < 1e-12, "z={}", out4[2]);

        // >16 axes exercises the heap fallback path in `k2fast_mesh_split_move`
        let mut prev20 = [0.0f64; 20];
        let mut next20 = [0.0f64; 20];
        prev20[2] = 0.2;
        next20[0] = 50.0;
        next20[2] = 0.2;
        next20[19] = 10.0;
        let mut out20 = vec![0.0f64; 32 * 20];
        let cnt20 = k2fast_mesh_split_move(
            grid.as_ptr(), 2, 2, 0.0, 50.0, 0.0, 50.0, 0.0, 0.0,
            0.0, 1.0, 5.0, 0.05,
            prev20.as_ptr(), next20.as_ptr(), 20, out20.as_mut_ptr(), 32,
        );
        assert!(cnt20 >= 4);
        let last_base = ((cnt20 as usize) - 1) * 20;
        assert!((out20[last_base] - 50.0).abs() < 1e-12);
        assert!((out20[last_base + 2] - 0.6).abs() < 1e-12);
        assert!((out20[last_base + 19] - 10.0).abs() < 1e-12);
    }
}
