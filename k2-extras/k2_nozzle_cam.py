# Pure open-source K2 Plus nozzle-camera controller and optical calibration
# (PA chevrons, Flow Ratio lines/patches, 2-dot camera offset, focus sweep).
#
# Drives the static pure-Rust `k2vision` helper binary (zero OpenCV/NCNN or
# Creality binaries). Always powers off the nozzle camera GPIO (gpio162,
# active-low) on completion, error, or Klipper shutdown.
#
# Commands:
#   NOZZLE_CAM_POWER_OFF
#   NOZZLE_CAM_SNAPSHOT [X=] [Y=] [Z=] [NAME=latest] [WARMUP=5] [EXPOSURE=]
#   NOZZLE_CAM_FOCUS_SWEEP [X=175] [Y=175] [ZS=2,4,6,8,10,12,15] [EXPOSURE=]
#   NOZZLE_CAM_CALIBRATE_OFFSET [SLOT=E] [TEMP=] [BED=] [X=175] [Y=175]
#       [SPACING=6.0] [Z=] [NOZZLE=] [PRINT=1] [EXPOSURE=]
#   NOZZLE_CAM_PA_CAL [SLOT=E] [MODE=nested|chevron] [TEMP=] [BED=] [START=]
#       [STEP=] [COUNT=7] [SLOW_SPEED=] [SPEED=] [ACCEL=5000] [SCV=1.0]
#       [SMOOTH_TIME=0.02] [NOZZLE=] [USE_LOADCELL=0] [MEASURE_FLOW=0]
#       [X=] [Y=] [Z=] [PRINT=1] [SAVE=0] [EXPOSURE=]
#   NOZZLE_CAM_PA_FUSED [SLOT=E] [TEMP=] [BED=] [COUNT=7] [NOZZLE=]
#       [MEASURE_FLOW=1] [X=] [Y=] [Z=] [SAVE=0] [EXPOSURE=]
#   NOZZLE_CAM_FLOW_CAL [SLOT=E] [MODE=lines|patch] [TEMP=] [BED=] [BASE=]
#       [STEP=0.03] [COUNT=7] [NOZZLE=] [X=] [Y=] [Z=] [PRINT=1] [SAVE=0] [EXPOSURE=]
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import logging
import math
import os
import subprocess
import tempfile

K2VISION_FALLBACK = '/mnt/UDISK/k2vision/k2vision'
FIL_AREA = math.pi * (1.75 / 2.0) ** 2


def find_k2vision():
    """$K2VISION_BIN, then <build>/k2vision/k2vision (next to klippy/),
    then /mnt/UDISK/k2vision/k2vision; None when not found."""
    env = os.environ.get('K2VISION_BIN')
    if env is not None:
        if env and os.path.isfile(env) and os.access(env, os.X_OK):
            return os.path.normpath(env)
        return None
    here = os.path.dirname(os.path.realpath(__file__))
    for path in (os.path.join(here, '..', '..', 'k2vision', 'k2vision'),
                 K2VISION_FALLBACK):
        if os.path.isfile(path) and os.access(path, os.X_OK):
            return os.path.normpath(path)
    return None


def _extrusion_area(width, height):
    """OrcaSlicer stadium cross-section area for a line of width w, height h."""
    return (width - height) * height + math.pi * (height / 2.0) ** 2


def _line_e_per_mm(width, height, flow_ratio=1.0):
    return _extrusion_area(width, height) / FIL_AREA * float(flow_ratio)


def _clamp(val, lo, hi):
    return max(lo, min(hi, float(val)))


SMART_PRIME_STRIP_W = 42.0
SMART_PRIME_STRIP_H = 16.0
SMART_PRIME_CLEARANCE = 4.0
K2PA_FALLBACK = '/mnt/UDISK/k2pa/k2pa'


def find_k2pa():
    env = os.environ.get('K2PA_BIN')
    if env is not None:
        if env and os.path.isfile(env) and os.access(env, os.X_OK):
            return os.path.normpath(env)
        return None
    here = os.path.dirname(os.path.realpath(__file__))
    for path in (os.path.join(here, '..', '..', 'k2pa', 'k2pa'), K2PA_FALLBACK):
        if os.path.isfile(path) and os.access(path, os.X_OK):
            return os.path.normpath(path)
    return None


def plan_smart_prime_zone(object_polygons, prime_tower=None,
                          mesh_min=(5.0, 5.0), mesh_max=(345.0, 345.0),
                          probe_count=(9, 9), adaptive_margin=5.0,
                          purge_safe_y=337.0, soft_cap=0.0,
                          optical_requested=True, cam_cfg=None):
    """Plan an ExcludeObject-aware 42x16 mm Stage-2 optical strip on an unused
    bed margin (Y >= 26.5 mm so camera_nozzle_xy stays unclamped) and return the
    _MESH_ATTEMPT area argument covering objects U prime_tower U smart_prime_zone."""
    keepouts = []
    obj_pts = []
    for poly in (object_polygons or []):
        if not poly:
            continue
        xs = [float(p[0]) for p in poly]
        ys = [float(p[1]) for p in poly]
        for p in poly:
            obj_pts.append((float(p[0]), float(p[1])))
        keepouts.append((
            min(xs) - SMART_PRIME_CLEARANCE,
            min(ys) - SMART_PRIME_CLEARANCE,
            max(xs) + SMART_PRIME_CLEARANCE,
            max(ys) + SMART_PRIME_CLEARANCE,
        ))
    valid_tower = None
    if prime_tower is not None and len(prime_tower) == 3 and float(prime_tower[2]) > 0.0:
        tx, ty, tw = (float(prime_tower[0]), float(prime_tower[1]), float(prime_tower[2]))
        valid_tower = (tx, ty, tw)
        keepouts.append((
            tx - SMART_PRIME_CLEARANCE,
            ty - SMART_PRIME_CLEARANCE,
            tx + tw + SMART_PRIME_CLEARANCE,
            ty + tw + SMART_PRIME_CLEARANCE,
        ))

    optical = False
    reason = None
    zx0 = zy0 = zx1 = zy1 = 0.0

    if not optical_requested:
        reason = "mode=chute (Stage-2 optical strip disabled)"
    elif float(soft_cap or 0.0) > 0.0:
        reason = "soft filament flow cap (%.1f mm^3/s)" % float(soft_cap)
    elif cam_cfg is not None:
        bmin_x = float(cam_cfg.get('bed_min_x', 5.0))
        bmax_x = float(cam_cfg.get('bed_max_x', 345.0))
        bmin_y = float(cam_cfg.get('bed_min_y', 5.0))
        bmax_y = float(cam_cfg.get('bed_max_y', 345.0))
        ox = float(cam_cfg.get('offset_x', -0.25))
        oy = float(cam_cfg.get('offset_y', -20.80))

        x_min_s = max(bmin_x - min(ox, 0.0) + 1.0, float(mesh_min[0]) + 1.0, bmin_x + 1.0)
        x_max_s = min(bmax_x - max(ox, 0.0) - 1.0, float(mesh_max[0]) - 1.0, bmax_x - 1.0)
        y_min_s = max(bmin_y - oy + 0.7, 26.5, float(mesh_min[1]) + 1.0)
        y_max_s = min(float(purge_safe_y) - 6.0, bmax_y - max(oy, 0.0) - 2.0, float(mesh_max[1]) - 1.0)

        if (x_max_s - x_min_s) >= SMART_PRIME_STRIP_W and (y_max_s - y_min_s) >= SMART_PRIME_STRIP_H:
            max_x0 = x_max_s - SMART_PRIME_STRIP_W
            max_y0 = y_max_s - SMART_PRIME_STRIP_H

            def _collides(cx0, cy0):
                cx1 = cx0 + SMART_PRIME_STRIP_W
                cy1 = cy0 + SMART_PRIME_STRIP_H
                return any(cx0 < kx1 and cx1 > kx0 and cy0 < ky1 and cy1 > ky0
                           for (kx0, ky0, kx1, ky1) in keepouts)

            if obj_pts:
                obj_x_pref = _clamp(min(p[0] for p in obj_pts), x_min_s, max_x0)
            else:
                obj_x_pref = min(x_min_s + 1.5, max_x0)

            cands = [
                (obj_x_pref, y_min_s),
                (min(x_min_s + 1.5, max_x0), y_min_s),
                (0.5 * (x_min_s + max_x0), y_min_s),
                (max(max_x0 - 1.5, x_min_s), y_min_s),
            ]
            sx = x_min_s
            while sx <= max_x0 + 1e-6:
                cands.append((min(sx, max_x0), y_min_s))
                sx += 8.0
            sy = y_min_s + 8.0
            while sy <= max_y0 + 1e-6:
                yy = min(sy, max_y0)
                cands.append((min(x_min_s + 1.5, max_x0), yy))
                cands.append((max(max_x0 - 1.5, x_min_s), yy))
                sy += 10.0
            gy = y_min_s + 12.0
            while gy <= max_y0 + 1e-6:
                yy = min(gy, max_y0)
                gx = x_min_s
                while gx <= max_x0 + 1e-6:
                    cands.append((min(gx, max_x0), yy))
                    gx += 12.0
                gy += 12.0

            for cx0, cy0 in cands:
                if x_min_s - 1e-6 <= cx0 <= max_x0 + 1e-6 and not _collides(cx0, cy0):
                    optical = True
                    zx0 = round(_clamp(cx0, x_min_s, max_x0), 2)
                    zy0 = round(_clamp(cy0, y_min_s, max_y0), 2)
                    zx1 = round(zx0 + SMART_PRIME_STRIP_W, 2)
                    zy1 = round(zy0 + SMART_PRIME_STRIP_H, 2)
                    break
            if not optical:
                reason = "full bed plate: no collision-free 42x16 mm optical zone"
        else:
            reason = "bed/camera bounds too narrow for 42x16 mm optical zone"
    else:
        reason = "nozzle camera not configured (Stage-1 load-cell only)"

    zone_a = (round(zx0 + 10.5, 2), round(zy0 + 8.0, 2)) if optical else (0.0, 0.0)
    zone_b = (round(zx0 + 31.5, 2), round(zy0 + 8.0, 2)) if optical else (0.0, 0.0)

    if obj_pts and (valid_tower is not None or optical):
        ux0 = min(p[0] for p in obj_pts)
        uy0 = min(p[1] for p in obj_pts)
        ux1 = max(p[0] for p in obj_pts)
        uy1 = max(p[1] for p in obj_pts)
        if valid_tower is not None:
            tx, ty, tw = valid_tower
            ux0, uy0 = min(ux0, tx), min(uy0, ty)
            ux1, uy1 = max(ux1, tx + tw), max(uy1, ty + tw)
        if optical:
            ux0, uy0 = min(ux0, zx0), min(uy0, zy0)
            ux1, uy1 = max(ux1, zx1), max(uy1, zy1)
        m = max(0.0, float(adaptive_margin))
        x0 = _clamp(ux0 - m, mesh_min[0], mesh_max[0])
        y0 = _clamp(uy0 - m, mesh_min[1], mesh_max[1])
        x1 = _clamp(ux1 + m, x0, mesh_max[0])
        y1 = _clamp(uy1 + m, y0, mesh_max[1])
        px = max(3, int(probe_count[0]))
        py = max(3, int(probe_count[1]))
        sx_m = max(1.0, (float(mesh_max[0]) - float(mesh_min[0])) / float(px - 1))
        sy_m = max(1.0, (float(mesh_max[1]) - float(mesh_min[1])) / float(py - 1))
        cx = max(3, min(px, int(math.ceil((x1 - x0) / sx_m)) + 1))
        cy = max(3, min(py, int(math.ceil((y1 - y0) / sy_m)) + 1))
        mesh_area_arg = "MESH_MIN=%.1f,%.1f MESH_MAX=%.1f,%.1f PROBE_COUNT=%d,%d" % (
            x0, y0, x1, y1, cx, cy
        )
    else:
        mesh_area_arg = "ADAPTIVE=1"

    return {
        'active': True,
        'optical': optical,
        'reason': reason,
        'zone_x0': zx0,
        'zone_y0': zy0,
        'zone_x1': zx1,
        'zone_y1': zy1,
        'zone_a_center': zone_a,
        'zone_b_center': zone_b,
        'mesh_area_arg': mesh_area_arg,
    }


def plan_staircase_flush(total_length_mm=90.0, pre_extrude_mm=5.0,
                         nozzle_d=0.4, soft_flow_cap=0.0):
    """Zero-extra-waste Stage-1 staircase flush schedule summing strictly to
    `pre_extrude_mm + total_length_mm`."""
    total_flush = max(20.0, float(total_length_mm))
    pre = max(0.0, float(pre_extrude_mm))
    area_scale = _clamp((max(0.2, float(nozzle_d)) / 0.4) ** 2, 0.5, 2.25)
    max_q = float(soft_flow_cap) if float(soft_flow_cap) > 0.5 else min(24.0 * area_scale, 36.0)
    base_q = max(0.8, min(2.4 * math.sqrt(area_scale), 0.45 * max_q))
    pulse_qs = [
        max(base_q + 0.4, base_q + 0.22 * (max_q - base_q)),
        max(base_q + 0.8, base_q + 0.48 * (max_q - base_q)),
        max(base_q + 1.2, base_q + 0.74 * (max_q - base_q)),
        max(base_q + 1.6, max_q),
    ]
    pulse_fracs = (0.14, 0.20, 0.26, 0.30)
    dwell_len = 0.015 * total_flush
    segs = []

    def _push(label, length, q, is_pulse):
        spd = max(0.1, q / FIL_AREA)
        segs.append({
            'label': label,
            'length_mm': length,
            'flow_mm3_s': q,
            'speed_mm_s': spd,
            'duration_s': length / spd,
            'is_step_pulse': is_pulse,
        })

    _push('base_anchor', pre + 0.04 * total_flush, base_q, False)
    for idx, (qp, frac) in enumerate(zip(pulse_qs, pulse_fracs)):
        _push('pulse_%d' % (idx + 1), frac * total_flush, qp, True)
        _push('return_%d' % (idx + 1), dwell_len, base_q, False)
    diff = (pre + total_flush) - sum(s['length_mm'] for s in segs)
    if abs(diff) > 0.0 and len(segs) >= 2:
        segs[-2]['length_mm'] += diff
        segs[-2]['duration_s'] = segs[-2]['length_mm'] / segs[-2]['speed_mm_s']
    return {
        'total_extrude_mm': sum(s['length_mm'] for s in segs),
        'total_duration_s': sum(s['duration_s'] for s in segs),
        'base_flow_mm3_s': base_q,
        'segments': segs,
    }


class K2NozzleCam:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')

        self.gpio_value = config.get(
            'gpio_value', '/sys/class/gpio/gpio162/value')
        self.by_id_dir = config.get('by_id_dir', '/dev/v4l/by-id')
        self.offset_x = config.getfloat('offset_x', -0.25)
        self.offset_y = config.getfloat('offset_y', -20.80)
        self.capture_z = config.getfloat('capture_z', 12.0, above=0.5, maxval=50.0)
        self.px_per_mm = config.getfloat('px_per_mm', 48.5, above=5.0)
        self.flip_x = config.getboolean('flip_x', False)
        self.flip_y = config.getboolean('flip_y', False)
        self.width = config.getint('width', 1600, minval=160)
        self.height = config.getint('height', 1200, minval=120)
        self.warmup_frames = config.getint('warmup_frames', 10, minval=0)
        self.cmd_timeout = config.getfloat('command_timeout', 60.0, above=5.0)
        self.cal_origin_x = config.getfloat('cal_origin_x', 45.0)
        self.cal_origin_y = config.getfloat('cal_origin_y', 50.0)
        self.bed_min_x = config.getfloat('bed_min_x', 5.0)
        self.bed_max_x = config.getfloat('bed_max_x', 345.0)
        self.bed_min_y = config.getfloat('bed_min_y', 5.0)
        self.bed_max_y = config.getfloat('bed_max_y', 345.0)
        self.output_dir = config.get(
            'output_dir',
            '/mnt/UDISK/printer_data_mainline/config/nozzle_cam')

        self.last_snapshot = {}
        self.last_focus = {}
        self.last_offset = {}
        self.last_pa = {}
        self.last_flow = {}
        self.smart_prime_plan = {}
        self.last_smart_prime = {}
        self._clean_z_done = False

        self.printer.register_event_handler(
            'klippy:shutdown', self._handle_shutdown)
        self.printer.register_event_handler(
            'klippy:disconnect', self._handle_shutdown)

        self.gcode.register_command(
            'NOZZLE_CAM_POWER_OFF', self.cmd_POWER_OFF,
            desc="Power off the K2 Plus nozzle camera GPIO")
        self.gcode.register_command(
            'NOZZLE_CAM_SNAPSHOT', self.cmd_SNAPSHOT,
            desc="Capture a nozzle-camera MJPEG snapshot [X= Y= Z= NAME=]")
        self.gcode.register_command(
            'NOZZLE_CAM_FOCUS_SWEEP', self.cmd_FOCUS_SWEEP,
            desc="Sweep Z heights to find sharpest nozzle-camera focus [X= Y= ZS=]")
        self.gcode.register_command(
            'NOZZLE_CAM_CALIBRATE_OFFSET', self.cmd_CALIBRATE_OFFSET,
            desc="Print 2 alignment dots and calibrate nozzle-camera offset & scale")
        self.gcode.register_command(
            'NOZZLE_CAM_PA_CAL', self.cmd_PA_CAL,
            desc="Print nested speed-change hairpins (or chevrons) and optically calibrate PA")
        self.gcode.register_command(
            'NOZZLE_CAM_PA_FUSED', self.cmd_PA_FUSED,
            desc="Fused load-cell + nozzle-camera PA & flow-limit calibration")
        self.gcode.register_command(
            'NOZZLE_CAM_FLOW_CAL', self.cmd_FLOW_CAL,
            desc="Print flow test lines/patches and optically calibrate flow ratio")
        self.gcode.register_command(
            'SMART_PRIME_PLAN', self.cmd_SMART_PRIME_PLAN,
            desc="Plan ExcludeObject-aware Stage-2 Smart Prime strip and adaptive mesh area")
        self.gcode.register_command(
            'SMART_PRIME_CAL', self.cmd_SMART_PRIME_CAL,
            desc="2-stage pre-print load-cell staircase + 2-frame nozzle-camera calibration")

    def _power_off_gpio(self):
        try:
            if os.path.exists(self.gpio_value):
                with open(self.gpio_value, 'w') as f:
                    f.write('1\n')
        except OSError as e:
            logging.warning("k2_nozzle_cam: failed to power off %s: %s",
                            self.gpio_value, e)

    def _handle_shutdown(self):
        self._power_off_gpio()

    def _ensure_output_dir(self):
        try:
            os.makedirs(self.output_dir, exist_ok=True)
        except OSError as e:
            raise self.printer.command_error(
                "k2_nozzle_cam: cannot create output_dir %s: %s"
                % (self.output_dir, e))

    def _require_not_printing(self, cmd_name):
        ps = self.printer.lookup_object('print_stats', None)
        if ps is not None:
            st = ps.get_status(self.reactor.monotonic()).get('state', '')
            if st in ('printing', 'paused'):
                raise self.printer.command_error(
                    "%s cannot run while a print is %s" % (cmd_name, st))

    def _require_homed(self):
        th = self.printer.lookup_object('toolhead')
        homed = th.get_status(self.reactor.monotonic()).get('homed_axes', '')
        if 'x' not in homed or 'y' not in homed or 'z' not in homed:
            raise self.printer.command_error(
                "Home the printer first (G28)")
        return th

    def _ensure_homed_and_mesh(self, skip_z_tilt=False):
        th = self.printer.lookup_object('toolhead')
        homed = th.get_status(self.reactor.monotonic()).get('homed_axes', '')
        if 'x' not in homed or 'y' not in homed or 'z' not in homed:
            self.gcode.run_script_from_command("G28")
        if not skip_z_tilt:
            zt = self.printer.lookup_object('z_tilt', None)
            if zt is not None and not zt.get_status(
                    self.reactor.monotonic()).get('applied', False):
                self.gcode.run_script_from_command("BED_MESH_CLEAR\nZ_TILT_ADJUST\nG28 Z")
            bm = self.printer.lookup_object('bed_mesh', None)
            if bm is not None:
                st = bm.get_status(self.reactor.monotonic())
                if not st.get('profile_name') and 'default' in st.get('profiles', {}):
                    self.gcode.run_script_from_command(
                        "BED_MESH_PROFILE LOAD=default")
        return th

    def _resolve_slot(self, gcmd):
        slots_obj = self.printer.lookup_object('hark_cfs_slots', None)
        cfs = self.printer.lookup_object('k2_cfs', None)
        default_slot = 'E'
        if cfs is not None:
            cst = cfs.get_status(self.reactor.monotonic())
            default_slot = (cst.get('active_slot') or cst.get('feed_slot')
                            or ('' if cst.get('fitted') else 'E'))
        slot = gcmd.get('SLOT', default_slot or 'E').strip().upper()
        rec = {}
        if slots_obj is not None:
            slots = slots_obj.get_status(self.reactor.monotonic()).get('slots', {})
            rec = slots.get(slot, {}) or {}
        return slot, rec

    def _require_filament(self, cmd_name):
        fs = self.printer.lookup_object(
            'filament_switch_sensor filament_sensor', None)
        if fs is not None:
            st = fs.get_status(self.reactor.monotonic())
            if not st.get('filament_detected', False):
                raise self.printer.command_error(
                    "%s needs filament loaded in the toolhead" % cmd_name)

    def _get_nozzle_diameter(self, gcmd=None):
        """Resolve installed nozzle diameter from NOZZLE= param, [extruder], or configfile."""
        if gcmd is not None:
            override = gcmd.get_float('NOZZLE', None, minval=0.2, maxval=1.2)
            if override is not None:
                return float(override)
        ext = self.printer.lookup_object('extruder', None)
        if ext is not None:
            nd = getattr(ext, 'nozzle_diameter', None)
            if nd is not None:
                return _clamp(float(nd), 0.2, 1.2)
        cf = self.printer.lookup_object('configfile', None)
        if cf is not None:
            settings = cf.get_status(self.reactor.monotonic()).get('settings', {}) or {}
            nd = (settings.get('extruder') or {}).get('nozzle_diameter')
            if nd is not None:
                return _clamp(float(nd), 0.2, 1.2)
        return 0.4

    def _cached_flow_cap(self, temp):
        """Return a recent load-cell max-flow cap (mm^3/s) if measured near `temp`."""
        fc = self.printer.lookup_object('hark_flow_cal', None)
        if fc is None:
            return None, None
        last = fc.get_status(self.reactor.monotonic()).get('last', {}) or {}
        l_temp = last.get('temperature')
        if l_temp is not None and abs(float(l_temp) - float(temp)) > 15.0:
            return None, None
        cap = last.get('cap')
        if cap is None:
            cap = last.get('at_least')
        knee = last.get('knee')
        return (float(cap) if cap is not None and float(cap) > 4.0 else None,
                float(knee) if knee is not None else None)

    def _prior_pa_scale(self, material, nozzle_d):
        """Initial chute-to-bed PA scale prior before optical verification."""
        if nozzle_d <= 0.48:
            mac = self.printer.lookup_object('gcode_macro _PA_STATIC_SAVE', None)
            if mac is not None:
                v = mac.get_status(self.reactor.monotonic())
                mats = v.get('scale_material', {}) or {}
                m = (material or '').upper()
                if m in mats:
                    return float(mats[m])
                return float(v.get('scale', 1.0))
            return 1.34 if (material or '').upper() == 'PLA' else 1.13
        # Larger orifices (0.6-0.8+ mm) have much lower 1/d^4 hydraulic backpressure
        # difference between free-air chute extrusion and on-bed printing (~1.0x vs 1.34x).
        return 1.00

    def _run_loadcell_chute_phase(self, gcmd, slot, temp, nozzle_d,
                                  measure_flow=False, measure_pa=False):
        """Run optional load-cell max-flow ramp and/or static PA step-response over the
        rear purge chute while the hotend is already heated before the 140 C cool-wipe."""
        out = {
            'flow_cap': None,
            'flow_knee': None,
            'pa_raw': None,
            'pa_steps': [],
            'pa_spread': None,
            'pa_error': None,
            'flow_error': None,
        }
        if not measure_flow and not measure_pa:
            return out

        cfs = self.printer.lookup_object('k2_cfs', None)
        has_act = cfs is not None and getattr(cfs, 'allow_actuation', False)
        cfs_fitted = bool(
            cfs is not None
            and cfs.get_status(self.reactor.monotonic()).get('fitted', False))
        feed_armed = False
        try:
            if has_act:
                self.gcode.run_script_from_command("CFS_PURGE_POSITION CONFIRM=1")
                if cfs_fitted and slot and slot != 'E':
                    self.gcode.run_script_from_command(
                        "CFS_FEED_START SLOT=%s CONFIRM=1" % slot)
                    feed_armed = True

            if measure_flow:
                fc = self.printer.lookup_object('hark_flow_cal', None)
                if fc is None:
                    out['flow_error'] = 'hark_flow_cal not configured'
                else:
                    try:
                        self.gcode.run_script_from_command(
                            "M106 S0\nM83\nG1 E10.0 F300\nM400\nFLOW_CAL_RUN APPLY=0")
                        last = fc.get_status(self.reactor.monotonic()).get('last', {}) or {}
                        cap = last.get('cap')
                        if cap is None:
                            cap = last.get('at_least')
                        if cap is not None and float(cap) > 4.0:
                            out['flow_cap'] = float(cap)
                        if last.get('knee') is not None:
                            out['flow_knee'] = float(last['knee'])
                    except Exception as e:
                        out['flow_error'] = str(e)
                        gcmd.respond_info(
                            "Nozzle cam sensor fusion: load-cell flow test failed (%s); "
                            "using nozzle-scaled default flow budget" % e)

            if measure_pa:
                pt = self.printer.lookup_object('pa_tester', None)
                if pt is None:
                    out['pa_error'] = 'pa_tester not configured'
                else:
                    q_cap = out['flow_cap']
                    if q_cap is None:
                        q_cap, _ = self._cached_flow_cap(temp)
                    # Always keep SLOW_FLOW=2.0 so the gauge sees a >=5x pressure step
                    # (4->10 mm^3/s drops signal step 3x on a 0.8 mm nozzle).
                    lc_slow = gcmd.get_float('LC_SLOW_FLOW', 2.0, above=0.5, maxval=6.0)
                    default_lc_high = 10.0
                    if q_cap is not None:
                        default_lc_high = round(
                            _clamp(q_cap * 0.95, max(10.0, lc_slow * 4.0), 14.0), 1)
                    lc_high = gcmd.get_float(
                        'LC_HIGH_FLOW', default_lc_high, above=lc_slow + 2.0, maxval=30.0)
                    lc_reps = gcmd.get_int('LC_REPS', 0, minval=0, maxval=30)
                    try:
                        cmds = ["M106 S0", "M83", "G1 E10.0 F300", "M400"]
                        if self.printer.lookup_object('pa_pressure_log', None) is not None:
                            cmds.append("PA_GAUGE_SETUP SRC=0")
                        rep_arg = (" TEST_REPETITIONS=%d" % lc_reps) if lc_reps > 0 else ""
                        cmds.append(
                            "TEST_PRESSURE_ADVANCE METHOD=step_response "
                            "SLOW_FLOW=%.1f HIGH_FLOW=%.1f%s"
                            % (lc_slow, lc_high, rep_arg))
                        self.gcode.run_script_from_command('\n'.join(cmds))
                        pst = pt.get_status(self.reactor.monotonic()) or {}
                        pa_raw = pst.get('last_pressure_advance')
                        steps = list(pst.get('last_measured_pressure_advance') or [])
                        spread = (max(steps) - min(steps)) if len(steps) > 1 else 0.0
                        if pa_raw is not None:
                            pa_f = float(pa_raw)
                            if 0.004 <= pa_f <= 0.25 and spread <= 0.06:
                                out['pa_raw'] = pa_f
                                out['pa_steps'] = [round(float(s), 4) for s in steps]
                                out['pa_spread'] = round(float(spread), 4)
                            else:
                                out['pa_error'] = (
                                    "implausible load-cell PA %.4f (spread %.4f)"
                                    % (pa_f, spread))
                                gcmd.respond_info(
                                    "Nozzle cam sensor fusion: %s; ignoring prior"
                                    % out['pa_error'])
                        else:
                            out['pa_error'] = 'no PA result'
                    except Exception as e:
                        out['pa_error'] = str(e)
                        gcmd.respond_info(
                            "Nozzle cam sensor fusion: load-cell PA prior failed (%s); "
                            "continuing with optical sweep" % e)
        finally:
            try:
                self.gcode.run_script_from_command("M83\nG1 E-1.2 F1800\nM400")
            except Exception:
                pass
            if feed_armed:
                try:
                    self.gcode.run_script_from_command(
                        "CFS_FEED_STOP\nCFS_PRELOAD ENABLE=1")
                except Exception:
                    pass
            if has_act:
                try:
                    self.gcode.run_script_from_command("NOZZLE_WIPE CONFIRM=1")
                except Exception:
                    pass
        return out

    def _first_layer_z_comp(self, temp, material=''):
        """Match START_PRINT's first-layer thermal Z compensation."""
        sp = self.printer.lookup_object('gcode_macro START_PRINT', None)
        if sp is None:
            return 0.05
        v = sp.get_status(self.reactor.monotonic())
        hot_comp = float(v.get('hot_z_comp', 0.05))
        hot_rate = float(v.get('hot_z_rate', 0.0))
        hot_ref = float(v.get('hot_z_ref_temp', 220.0))
        hot_tap = float(v.get('hot_z_tap_temp', 140.0))
        hot_quad = float(v.get('hot_z_quad', 0.0))
        z_off = float(v.get('z_offset', 0.0))
        mats = v.get('hot_z_material', {}) or {}
        mat_comp = float(mats.get(material.upper(), 0.0)) if material else 0.0
        dt = max(float(temp) - hot_tap, 0.0)
        comp = (hot_comp + mat_comp - hot_rate * (float(temp) - hot_ref)
                + hot_quad * dt * dt - z_off)
        return _clamp(comp, -0.25, 0.25)

    def _run_k2vision(self, args, timeout=None):
        """Run `k2vision <args>` without blocking Klipper's reactor."""
        exe = find_k2vision()
        if exe is None:
            raise self.printer.command_error(
                "k2vision binary not found (expected %s)" % K2VISION_FALLBACK)
        th = self.printer.lookup_object('toolhead', None)
        if th is not None:
            th.wait_moves()

        limit = float(timeout or self.cmd_timeout)
        with tempfile.TemporaryFile() as fout, tempfile.TemporaryFile() as ferr:
            try:
                proc = subprocess.Popen(
                    [exe] + list(args),
                    stdout=fout, stderr=ferr, close_fds=True)
            except OSError as e:
                raise self.printer.command_error(
                    "k2_nozzle_cam: failed to launch k2vision: %s" % e)

            start = self.reactor.monotonic()
            eventtime = start
            delay = 0.01
            while proc.poll() is None:
                if eventtime - start > limit:
                    try:
                        proc.kill()
                        proc.wait(timeout=2.0)
                    except Exception:
                        pass
                    self._power_off_gpio()
                    raise self.printer.command_error(
                        "k2vision %s timed out after %.0fs" % (args[0], limit))
                eventtime = self.reactor.pause(eventtime + delay)
                delay = min(delay * 1.5, 0.1)

            fout.seek(0)
            ferr.seek(0)
            out = fout.read().decode(errors='replace').strip()
            err = ferr.read().decode(errors='replace').strip()

        if proc.returncode != 0:
            raise self.printer.command_error(
                "k2vision %s failed (rc=%d): %s"
                % (args[0], proc.returncode, err[-300:] or out[-300:]))
        try:
            return json.loads(out)
        except ValueError as e:
            raise self.printer.command_error(
                "k2vision %s returned invalid JSON: %s (%s)"
                % (args[0], e, out[-200:]))

    def _capture_args(self, out_path, warmup=None, exposure=None,
                      brightness=None, contrast=None, gain=None,
                      keep_power=False, no_power=False):
        args = [
            'capture',
            '--out', out_path,
            '--gpio', self.gpio_value,
            '--by-id', self.by_id_dir,
            '--width', str(self.width),
            '--height', str(self.height),
            '--warmup-frames', str(self.warmup_frames if warmup is None else warmup),
        ]
        if exposure is not None:
            args += ['--exposure', str(int(exposure))]
        if brightness is not None:
            args += ['--brightness', str(int(brightness))]
        if contrast is not None:
            args += ['--contrast', str(int(contrast))]
        if gain is not None:
            args += ['--gain', str(int(gain))]
        if keep_power:
            args.append('--keep-power')
        if no_power:
            args.append('--no-power')
        return args

    def _cam_move_over(self, bed_x, bed_y, z_mm, feed=9000):
        """Position the nozzle so the nozzle camera is centered over (bed_x, bed_y)."""
        nx = _clamp(bed_x + self.offset_x, self.bed_min_x, self.bed_max_x)
        ny = _clamp(bed_y + self.offset_y, self.bed_min_y, self.bed_max_y)
        nz = _clamp(z_mm, 1.5, 340.0)
        self.gcode.run_script_from_command(
            "G90\nG1 Z%.3f F600\nG1 X%.3f Y%.3f F%d\nM400"
            % (nz, nx, ny, int(feed)))
        return nx, ny

    def _capture_at(self, bed_x, bed_y, z_mm, out_path, keep_power=False,
                    no_power=False, warmup=None, exposure=None):
        self._cam_move_over(bed_x, bed_y, z_mm)
        # Brief settle so gantry vibration decays before frame grab
        self.reactor.pause(self.reactor.monotonic() + 0.25)
        args = self._capture_args(
            out_path, warmup=warmup, exposure=exposure,
            keep_power=keep_power, no_power=no_power)
        return self._run_k2vision(args)

    def _chute_purge(self, purge_mm=15.0):
        """Refill the hotend meltzone over the rear purge chute and wipe the nozzle."""
        cfs = self.printer.lookup_object('k2_cfs', None)
        if cfs is None or not getattr(cfs, 'allow_actuation', False):
            return
        self.gcode.run_script_from_command(
            "G90\nG1 Z15.0 F600\nM400\n"
            "CFS_PURGE_POSITION CONFIRM=1\n"
            "M83\nG1 E%.1f F240\nG1 E-0.8 F2400\nG4 P400\nM400\n"
            "NOZZLE_WIPE CONFIRM=1\n"
            % float(purge_mm))

    def _prepare_print_surface(self, bed, temp, force_z_tap=False, mesh_area=None,
                               chute_hook=None):
        """Heat, purge over chute, run optional hot-chute load-cell hook, run a clean
        140 C nozzle-tap Z home + Z_TILT, and probe a fast 3x3 local bed mesh over
        `mesh_area` so first-layer squish is exact (<0.01 mm) even if the PEI sheet
        was moved or `default` mesh is stale."""
        self.gcode.run_script_from_command(
            "SET_GCODE_OFFSET Z=0\nM107\nM140 S%.1f\nM104 S140\n" % float(bed))
        th = self._ensure_homed_and_mesh(skip_z_tilt=True)
        self.gcode.run_script_from_command("G90\nG1 Z15.0 F600\nM400")
        self.gcode.run_script_from_command(
            "TEMPERATURE_WAIT SENSOR=heater_bed MINIMUM=%.1f\nM109 S%.1f\n"
            % (max(float(bed) - 2.0, 20.0), float(temp)))
        self._chute_purge()
        if chute_hook is not None:
            chute_hook()

        if force_z_tap or not self._clean_z_done or mesh_area is not None:
            cfs = self.printer.lookup_object('k2_cfs', None)
            has_wipe = (cfs is not None
                        and getattr(cfs, 'allow_actuation', False))
            # Double cool-wipe down to 140 C (matching START_PRINT) so no soft
            # plastic speck can damp the strain-gauge Z tap.
            if has_wipe:
                self.gcode.run_script_from_command(
                    "M106 S255\nNOZZLE_WIPE CONFIRM=1 PARK=0\n")
            self.gcode.run_script_from_command(
                "M104 S138\nM106 S255\n"
                "TEMPERATURE_WAIT SENSOR=extruder MAXIMUM=140\nM106 S0\n")
            if has_wipe:
                self.gcode.run_script_from_command("NOZZLE_WIPE CONFIRM=1")
            self.gcode.run_script_from_command("BED_MESH_CLEAR\nG28 Z")
            zt = self.printer.lookup_object('z_tilt', None)
            if zt is not None and (force_z_tap or not self._clean_z_done):
                self.gcode.run_script_from_command("Z_TILT_ADJUST\nG28 Z")
            bm = self.printer.lookup_object('bed_mesh', None)
            if bm is not None:
                if mesh_area is not None:
                    x_lo = _clamp(mesh_area[0] - 5.0, self.bed_min_x + 5.0, self.bed_max_x - 35.0)
                    y_lo = _clamp(mesh_area[1] - 5.0, self.bed_min_y + 5.0, self.bed_max_y - 35.0)
                    x_hi = _clamp(mesh_area[2] + 5.0, x_lo + 30.0, self.bed_max_x - 5.0)
                    y_hi = _clamp(mesh_area[3] + 5.0, y_lo + 30.0, self.bed_max_y - 5.0)
                    self.gcode.run_script_from_command(
                        "BED_MESH_CALIBRATE MESH_MIN=%.1f,%.1f MESH_MAX=%.1f,%.1f "
                        "PROBE_COUNT=3,3 ALGORITHM=lagrange PROFILE=_nozzle_cam_tmp"
                        % (x_lo, y_lo, x_hi, y_hi))
                else:
                    st = bm.get_status(self.reactor.monotonic())
                    if 'default' in st.get('profiles', {}):
                        self.gcode.run_script_from_command(
                            "BED_MESH_PROFILE LOAD=default")
            self._clean_z_done = True
            self.gcode.run_script_from_command("G90\nG1 Z15.0 F600\nM400")
            if has_wipe:
                # Reheat over the rear chute with a 6 s thermal settle so PID reheat
                # overshoot decays before printing PA[0].
                self.gcode.run_script_from_command(
                    "CFS_PURGE_POSITION CONFIRM=1\n"
                    "M109 S%.1f\n"
                    "G4 P6000\n"
                    "M83\nG1 E10.0 F240\nG1 E-0.8 F2400\nG4 P300\nM400\n"
                    "NOZZLE_WIPE CONFIRM=1\n"
                    % float(temp))
            else:
                self.gcode.run_script_from_command(
                    "M109 S%.1f\nG4 P6000\n" % float(temp))
        return th

    def _restore_default_mesh(self):
        bm = self.printer.lookup_object('bed_mesh', None)
        if bm is None:
            return
        st = bm.get_status(self.reactor.monotonic())
        profs = st.get('profiles', {}) or {}
        if '_nozzle_cam_tmp' in profs:
            if 'default' in profs:
                self.gcode.run_script_from_command("BED_MESH_PROFILE LOAD=default")
            else:
                self.gcode.run_script_from_command("BED_MESH_CLEAR")
            self.gcode.run_script_from_command(
                "BED_MESH_PROFILE REMOVE=_nozzle_cam_tmp")

    def _post_print_park_clean(self):
        """Retract modestly (never above the direct-drive heatbreak) and wipe the
        nozzle tip so no molten strand crosses calibration marks during photography."""
        cfs = self.printer.lookup_object('k2_cfs', None)
        self.gcode.run_script_from_command(
            "M83\nG1 E-0.8 F2400\nG90\nG1 Z15.0 F1500\nM400")
        if cfs is not None and getattr(cfs, 'allow_actuation', False):
            self.gcode.run_script_from_command("NOZZLE_WIPE CONFIRM=1")

    def _prime_line(self, x0, y0, length=28.0, layer_h=0.22, width=0.55,
                    flow=1.0):
        e_mm = _line_e_per_mm(width, layer_h, flow)
        x0 = _clamp(x0, self.bed_min_x + 5.0, self.bed_max_x - 35.0)
        y0 = _clamp(y0, self.bed_min_y + 5.0, self.bed_max_y - 10.0)
        x1 = _clamp(x0 + length, self.bed_min_x + 5.0, self.bed_max_x - 5.0)
        self.gcode.run_script_from_command(
            "G90\nM83\n"
            "G1 Z2.5 F1500\n"
            "G1 X%.3f Y%.3f F12000\n"
            "G1 Z%.3f F900\n"
            "G1 E0.8 F2400\n"
            "G1 X%.3f Y%.3f E%.5f F1200\n"
            "G1 Y%.3f E%.5f F1200\n"
            "G1 X%.3f Y%.3f E%.5f F1200\n"
            "G1 E-0.6 F2400\n"
            "G1 Z2.5 F1500\n"
            % (x0, y0, layer_h,
               x1, y0, abs(x1 - x0) * e_mm,
               y0 + 0.65, 0.65 * e_mm,
               x0, y0 + 0.65, abs(x1 - x0) * e_mm))

    def cmd_POWER_OFF(self, gcmd):
        self._power_off_gpio()
        gcmd.respond_info("Nozzle camera powered off (%s)" % self.gpio_value)

    def cmd_SNAPSHOT(self, gcmd):
        self._require_not_printing('NOZZLE_CAM_SNAPSHOT')
        self._ensure_output_dir()
        name = gcmd.get('NAME', 'latest').strip()
        if not name or '/' in name or '..' in name:
            raise gcmd.error("Invalid NAME '%s'" % name)
        x = gcmd.get_float('X', None)
        y = gcmd.get_float('Y', None)
        z = gcmd.get_float('Z', None)
        warmup = gcmd.get_int('WARMUP', self.warmup_frames, minval=0)
        exposure = gcmd.get_int('EXPOSURE', None)
        brightness = gcmd.get_int('BRIGHTNESS', None)
        contrast = gcmd.get_int('CONTRAST', None)
        gain = gcmd.get_int('GAIN', None)
        keep_power = bool(gcmd.get_int('KEEP_POWER', 0))

        if x is not None or y is not None or z is not None:
            th = self._require_homed()
            pos = th.get_position()
            tx = pos[0] - self.offset_x if x is None else x
            ty = pos[1] - self.offset_y if y is None else y
            tz = pos[2] if z is None else z
            self._cam_move_over(tx, ty, tz)
            self.reactor.pause(self.reactor.monotonic() + 0.25)

        out_path = os.path.join(self.output_dir, '%s.jpg' % name)
        try:
            res = self._run_k2vision(self._capture_args(
                out_path, warmup=warmup, exposure=exposure,
                brightness=brightness, contrast=contrast, gain=gain,
                keep_power=keep_power))
        finally:
            if not keep_power:
                self._power_off_gpio()

        self.last_snapshot = res
        st = res.get('stats', {})
        gcmd.respond_info(
            "Nozzle cam snapshot saved to %s (%dx%d, %d bytes, "
            "focus=%.1f/%.1f, luma=%.1f, clip=%.1f%%/%.1f%%)"
            % (out_path, res.get('width', 0), res.get('height', 0),
               res.get('bytes', 0), st.get('focus_tenengrad', 0.0),
               st.get('focus_laplacian', 0.0), st.get('mean_luma', 0.0),
               st.get('clipped_dark_pct', 0.0),
               st.get('clipped_bright_pct', 0.0)))

    def cmd_FOCUS_SWEEP(self, gcmd):
        self._require_not_printing('NOZZLE_CAM_FOCUS_SWEEP')
        self._ensure_output_dir()
        self._require_homed()
        bed_x = gcmd.get_float('X', 175.0)
        bed_y = gcmd.get_float('Y', 175.0)
        zs_raw = gcmd.get('ZS', '2,4,6,8,10,12,15')
        zs = [float(v.strip()) for v in zs_raw.split(',') if v.strip()]
        if not zs:
            raise gcmd.error("ZS must list at least one Z height")
        exposure = gcmd.get_int('EXPOSURE', None)

        samples = []
        try:
            for idx, z_mm in enumerate(zs):
                out_p = os.path.join(
                    self.output_dir, 'focus_z%.1f.jpg' % z_mm)
                first = (idx == 0)
                last = (idx + 1 == len(zs))
                self._capture_at(
                    bed_x, bed_y, z_mm, out_p,
                    keep_power=not last,
                    no_power=not first,
                    warmup=self.warmup_frames if first else 3,
                    exposure=exposure)
                samples.append((z_mm, out_p))
        finally:
            self._power_off_gpio()

        args = ['focus']
        for z_mm, p in samples:
            args += ['--sample', '%.3f=%s' % (z_mm, p)]
        res = self._run_k2vision(args)
        self.last_focus = res
        lines = ["Nozzle cam focus sweep (best Z = %.2f mm):"
                 % res.get('best_z_mm', 0.0)]
        for s in res.get('samples', []):
            st = s.get('stats', {})
            lines.append(
                "  Z=%4.1f mm: tenengrad=%6.1f  laplacian=%7.1f  "
                "luma=%5.1f  clip=%.1f%%/%.1f%%"
                % (s.get('z_mm', 0.0), st.get('focus_tenengrad', 0.0),
                   st.get('focus_laplacian', 0.0), st.get('mean_luma', 0.0),
                   st.get('clipped_dark_pct', 0.0),
                   st.get('clipped_bright_pct', 0.0)))
        gcmd.respond_info('\n'.join(lines))

    def cmd_CALIBRATE_OFFSET(self, gcmd):
        self._require_not_printing('NOZZLE_CAM_CALIBRATE_OFFSET')
        self._ensure_output_dir()
        slot, rec = self._resolve_slot(gcmd)
        temp = gcmd.get_float('TEMP', rec.get('nozzle_temp') or 220.0)
        bed = gcmd.get_float('BED', rec.get('bed_temp') or 60.0)
        cx = gcmd.get_float('X', 175.0)
        cy = gcmd.get_float('Y', 175.0)
        spacing = gcmd.get_float('SPACING', 7.0, above=1.5, maxval=14.0)
        z_cap = gcmd.get_float('Z', self.capture_z, above=0.5)
        do_print = bool(gcmd.get_int('PRINT', 1))
        exposure = gcmd.get_int('EXPOSURE', None)
        keep_heat = bool(gcmd.get_int('KEEP_HEAT', 0))
        nozzle_d = self._get_nozzle_diameter(gcmd)
        dot_lh = round(_clamp(0.50 * nozzle_d if nozzle_d <= 0.45 else 0.45 * nozzle_d,
                              0.16, 0.44), 2)
        dot_w = round(max(0.46, 1.12 * nozzle_d), 2)
        r_outer = round(max(0.72, 1.35 * nozzle_d), 2)
        r_inner = round(0.47 * r_outer, 2)

        dot1 = (cx - 0.5 * spacing, cy)
        dot2 = (cx + 0.5 * spacing, cy)

        try:
            self._ensure_homed_and_mesh(skip_z_tilt=do_print)
            if do_print:
                self._require_filament('NOZZLE_CAM_CALIBRATE_OFFSET')
                comp = self._first_layer_z_comp(temp, rec.get('type', ''))
                self._prepare_print_surface(bed, temp)
                self.gcode.run_script_from_command(
                    "SET_GCODE_OFFSET Z=%.4f\nM106 S0\n" % (-comp))
                # Prime well outside the 32x24 mm Z=12 camera FOV
                prime_y = cy - 18.0 if cy >= 30.0 else cy + 18.0
                self._prime_line(cx - 14.0, prime_y, length=28.0,
                                 layer_h=dot_lh, width=max(0.55, dot_w),
                                 flow=rec.get('flow_ratio') or 1.0)
                # Print two opaque 2-layer solid alignment discs (outer + inner rings)
                flow_r = float(rec.get('flow_ratio') or 1.0)
                for layer, (lz, fan, f_dot) in enumerate(((dot_lh, 0, 500),
                                                          (round(2.0 * dot_lh, 2), 200, 600))):
                    e_mm = _line_e_per_mm(dot_w, dot_lh,
                                          flow_r * (1.05 if layer == 0 else 1.0))
                    if fan:
                        self.gcode.run_script_from_command("M106 S%d" % fan)
                    for (dx, dy) in (dot1, dot2):
                        cmds = [
                            "G90", "M83",
                            "G1 Z%.2f F1500" % (lz + 2.5),
                            "G1 X%.3f Y%.3f F12000" % (dx + r_outer, dy),
                            "G1 Z%.2f F900" % lz,
                            "G1 E0.6 F2400",
                        ]
                        prev = (dx + r_outer, dy)
                        for rad in (r_outer, r_inner):
                            for k in range(13):
                                ang = 2.0 * math.pi * k / 12.0
                                px = dx + rad * math.cos(ang)
                                py = dy + rad * math.sin(ang)
                                dist = math.hypot(px - prev[0], py - prev[1])
                                cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                            % (px, py, dist * e_mm, f_dot))
                                prev = (px, py)
                        cmds += [
                            "G1 E-0.6 F2400",
                            "G1 X%.3f Y%.3f F4800" % (dx, dy),
                            "G1 Z%.2f F1500" % (lz + 2.5),
                            "M400",
                        ]
                        self.gcode.run_script_from_command('\n'.join(cmds))
                self.gcode.run_script_from_command("M106 S0\nSET_GCODE_OFFSET Z=0")
                self._post_print_park_clean()
                if not keep_heat:
                    self.gcode.run_script_from_command("M104 S0\nM140 S0")

            # Position camera over midpoint (cx, cy) and capture
            img_p = os.path.join(self.output_dir, 'offset_dots.jpg')
            ov_p = os.path.join(self.output_dir, 'offset_overlay.png')
            nx, ny = self._cam_move_over(cx, cy, z_cap)
            self.reactor.pause(self.reactor.monotonic() + 0.25)
            self._run_k2vision(self._capture_args(
                img_p, warmup=self.warmup_frames, exposure=exposure))

            cal_args = [
                'calibrate-offset',
                '--image', img_p,
                '--dot1-mm', '%.3f,%.3f' % dot1,
                '--dot2-mm', '%.3f,%.3f' % dot2,
                '--cam-pos-mm', '%.3f,%.3f' % (nx, ny),
                '--overlay', ov_p,
            ]
            if self.flip_x:
                cal_args.append('--flip-x')
            if self.flip_y:
                cal_args.append('--flip-y')
            res = self._run_k2vision(cal_args)
            self.last_offset = res
        finally:
            self._power_off_gpio()
            self.gcode.run_script_from_command("SET_GCODE_OFFSET Z=0")
            self._restore_default_mesh()
            if do_print and not keep_heat:
                self.gcode.run_script_from_command("M104 S0\nM140 S0\nM107")

        if res.get('ok'):
            ox = float(res['offset_x_mm'])
            oy = float(res['offset_y_mm'])
            ppm = float(res['px_per_mm'])
            if abs(ox) <= 35.0 and abs(oy) <= 35.0 and 15.0 <= ppm <= 200.0:
                self.offset_x = ox
                self.offset_y = oy
                self.px_per_mm = ppm
                gcmd.respond_info(
                    "Nozzle cam offset calibrated (applied for this session):\n"
                    "  offset_x: %.3f\n"
                    "  offset_y: %.3f\n"
                    "  px_per_mm: %.2f\n"
                    "  cam_rotation_deg: %.2f\n"
                    "  overlay: %s"
                    % (self.offset_x, self.offset_y, self.px_per_mm,
                       res.get('cam_rotation_deg', 0.0), ov_p))
            else:
                gcmd.respond_info(
                    "Nozzle cam offset rejected (out of bounds: ox=%.2f oy=%.2f "
                    "px_per_mm=%.1f; check %s)"
                    % (ox, oy, ppm, ov_p))
        else:
            gcmd.respond_info(
                "Nozzle cam offset calibration failed: %s (photo: %s)"
                % (res.get('reason', 'unknown'), img_p))

    def cmd_PA_FUSED(self, gcmd):
        self._run_pa_cal(gcmd, default_loadcell=1, default_measure_flow=1)

    def cmd_PA_CAL(self, gcmd):
        self._run_pa_cal(gcmd, default_loadcell=0, default_measure_flow=0)

    def _run_pa_cal(self, gcmd, default_loadcell=0, default_measure_flow=0):
        self._require_not_printing('NOZZLE_CAM_PA_CAL')
        self._ensure_output_dir()
        slot, rec = self._resolve_slot(gcmd)
        mode = gcmd.get('MODE', 'nested').strip().lower()
        if mode not in ('nested', 'chevron'):
            raise gcmd.error("MODE must be 'nested' or 'chevron'")
        nozzle_d = self._get_nozzle_diameter(gcmd)
        temp = gcmd.get_float('TEMP', rec.get('nozzle_temp') or 220.0)
        bed = gcmd.get_float('BED', rec.get('bed_temp') or 60.0)
        flow = float(rec.get('flow_ratio') or 1.0)
        count = gcmd.get_int('COUNT', 7, minval=3, maxval=11)
        use_loadcell = bool(gcmd.get_int('USE_LOADCELL', default_loadcell))
        measure_flow = bool(gcmd.get_int('MEASURE_FLOW', default_measure_flow))

        raw_step = gcmd.get('STEP', None)
        raw_start = gcmd.get('START', None)
        raw_speed = gcmd.get('SPEED', None)
        raw_slow = gcmd.get('SLOW_SPEED', None)

        default_step = 0.008 if nozzle_d >= 0.6 else 0.015
        step = gcmd.get_float('STEP', default_step, above=0.001, maxval=0.05)
        centre_pa = float(rec.get('pressure_advance')
                          or (0.025 if nozzle_d >= 0.6 else 0.044))
        default_start = max(0.0, round(centre_pa - step * (count // 2), 4))
        start = gcmd.get_float('START', default_start, minval=0.0)

        # Nozzle-aware bead geometry (exact 0.4 mm defaults preserved when nozzle_d == 0.4)
        w_line = round(max(0.48, 1.15 * nozzle_d), 2)
        e_h = round(_clamp(0.50 * nozzle_d if nozzle_d <= 0.45 else 0.45 * nozzle_d,
                           0.16, 0.44), 2)
        # On 0.4 mm keep -0.01 mm squish (0.19 mm) for PEI grip; larger nozzles already
        # have wide flat tips and thermal Z-comp, so print at nominal layer height e_h.
        lz = round(max(0.14, e_h - (0.01 if nozzle_d <= 0.45 else 0.0)), 2)
        bead_area = _extrusion_area(w_line, e_h)

        cached_cap, cached_knee = self._cached_flow_cap(temp)
        default_slow = 20.0 if nozzle_d <= 0.5 else 15.0
        slow_speed = gcmd.get_float('SLOW_SPEED', default_slow, above=5.0, maxval=80.0)

        def _auto_speed(q_cap_val):
            if mode != 'nested':
                return 120.0
            q_budget = min(22.0, 0.85 * q_cap_val) if q_cap_val is not None else 18.0
            return round(_clamp(q_budget / bead_area, 45.0, 95.0), 1)

        speed = (gcmd.get_float('SPEED', _auto_speed(cached_cap), above=30.0, maxval=400.0)
                 if raw_speed is not None else _auto_speed(cached_cap))
        accel = gcmd.get_float('ACCEL', 5000.0, above=1000.0, maxval=25000.0)
        scv = gcmd.get_float('SCV', 1.0, above=0.2, maxval=20.0)
        smooth_time = gcmd.get_float('SMOOTH_TIME', 0.02, above=0.005, maxval=0.2)
        default_x = 95.0 if mode == 'nested' else 155.0
        x0 = gcmd.get_float('X', default_x)
        y0 = gcmd.get_float('Y', 70.0)
        z_cap = gcmd.get_float('Z', self.capture_z, above=0.5)
        apex_dir = gcmd.get('APEX_DIR', 'right').strip().lower()
        do_print = bool(gcmd.get_int('PRINT', 1))
        do_save = bool(gcmd.get_int('SAVE', 0))
        exposure = gcmd.get_int('EXPOSURE', None)
        keep_heat = bool(gcmd.get_int('KEEP_HEAT', 0))

        if mode == 'nested':
            # Single-layer closely nested zero-retract speed-change hairpin zigzag
            # (slow -> FAST -> slow along +X at y-dy/2 and return -X at y+dy/2 for each PA).
            # Matched counter-propagating pairs cancel LED illumination gradients, bed tilt,
            # and flow bias identically while scaling cleanly across 0.4-1.0 mm nozzles.
            pair_dy = max(2.6, round(4.0 * nozzle_d, 1))
            pitch_y = round(pair_dy + max(3.6, 5.2 * nozzle_d), 1)
            half_total = 17.0
            fast_len = 10.0
            half_fast = 0.5 * fast_len
            stations = [(x0, y0 + i * pitch_y) for i in range(count)]
            if x0 - half_total < self.bed_min_x + 5.0 or x0 + half_total > self.bed_max_x - 5.0:
                raise gcmd.error("Nested PA zigzag exceeds bed X range; adjust X")
            if y0 - 15.0 < self.bed_min_y + 5.0:
                raise gcmd.error("Nested PA zigzag starts too close to front bed edge; raise Y")
            if stations[-1][1] + 0.5 * pair_dy > self.bed_max_y - 5.0:
                raise gcmd.error("Nested PA zigzag exceeds bed Y range; lower Y or COUNT")
        else:
            # Single continuous unbroken 3-layer 90-deg zigzag ribbon (/\/\/\/\) pointing +X:
            # ZERO retractions or travel strings between PA steps! With dxy=13.0 mm (leg=18.38 mm,
            # pitch_y=26.0 mm), the left reversal turns sit at y = +/-13.0 mm, cleanly outside the
            # Z=12 mm vertical camera FOV (+/-12.37 mm), so every frame sees one spotless 90-deg apex.
            dxy = 13.0
            leg = dxy * math.sqrt(2.0)
            pitch_y = 2.0 * dxy
            apexes = [(x0 + dxy, y0 + i * pitch_y) for i in range(count)]
            if y0 - dxy < self.bed_min_y + 18.0:
                raise gcmd.error("PA zigzag strip starts too close to front bed edge; raise Y")
            if apexes[-1][1] + dxy > self.bed_max_y - 5.0:
                raise gcmd.error("PA zigzag strip exceeds bed Y range; lower Y or COUNT")

        pas = [round(start + i * step, 4) for i in range(count)]
        lc_data = {
            'flow_cap': cached_cap,
            'flow_knee': cached_knee,
            'pa_raw': None,
            'pa_steps': [],
            'pa_spread': None,
            'pa_error': None,
            'flow_error': None,
        }

        ov_dir = os.path.join(self.output_dir, 'pa_overlays')
        samples = []
        th = None
        orig_accel = None
        orig_scv = None
        orig_pa = None
        orig_smooth = None
        orig_shaper = None
        try:
            th = self._ensure_homed_and_mesh(skip_z_tilt=do_print)
            th_st = th.get_status(self.reactor.monotonic())
            orig_accel = th_st.get('max_accel', 20000.0)
            orig_scv = th_st.get('square_corner_velocity', 5.0)
            ext = self.printer.lookup_object('extruder', None)
            if ext is not None:
                ext_st = ext.get_status(self.reactor.monotonic())
                orig_pa = ext_st.get('pressure_advance')
                orig_smooth = ext_st.get('smooth_time')
            cf = self.printer.lookup_object('configfile', None)
            if cf is not None and self.printer.lookup_object('input_shaper', None) is not None:
                sh = (cf.get_status(self.reactor.monotonic())
                      .get('settings', {}).get('input_shaper'))
                if sh:
                    orig_shaper = dict(sh)
            if do_print:
                self._require_filament('NOZZLE_CAM_PA_CAL')
                comp = self._first_layer_z_comp(temp, rec.get('type', ''))
                if mode == 'nested':
                    mesh_box = (x0 - half_total, y0 - 13.0,
                                x0 + half_total, stations[-1][1] + 0.5 * pair_dy)
                else:
                    mesh_box = (x0 - 14.0, y0 - dxy,
                                x0 + dxy, apexes[-1][1] + dxy)

                def _chute_fusion_hook():
                    nonlocal start, step, pas, speed
                    res_lc = self._run_loadcell_chute_phase(
                        gcmd, slot, temp, nozzle_d,
                        measure_flow=measure_flow, measure_pa=use_loadcell)
                    if res_lc['flow_cap'] is not None:
                        lc_data['flow_cap'] = res_lc['flow_cap']
                        lc_data['flow_knee'] = res_lc['flow_knee']
                        if raw_speed is None:
                            speed = _auto_speed(lc_data['flow_cap'])
                    if res_lc['flow_error']:
                        lc_data['flow_error'] = res_lc['flow_error']
                    lc_data['pa_raw'] = res_lc['pa_raw']
                    lc_data['pa_steps'] = res_lc['pa_steps']
                    lc_data['pa_spread'] = res_lc['pa_spread']
                    lc_data['pa_error'] = res_lc['pa_error']
                    if res_lc['pa_raw'] is not None:
                        prior_scale = self._prior_pa_scale(rec.get('type', ''), nozzle_d)
                        prior_pa = _clamp(res_lc['pa_raw'] * prior_scale, 0.008, 0.16)
                        if raw_step is None:
                            step = _clamp(round(prior_pa * 0.25, 4), 0.006, 0.015)
                        if raw_start is None:
                            start = max(0.0, round(prior_pa - step * (count // 2), 4))
                        pas = [round(start + i * step, 4) for i in range(count)]
                        gcmd.respond_info(
                            "Sensor fusion prior: load-cell PA=%.4f (x%.2f -> %.4f); "
                            "optical sweep [%.4f .. %.4f] step=%.4f at %.0f mm/s (%.1f mm^3/s)"
                            % (res_lc['pa_raw'], prior_scale, prior_pa,
                               pas[0], pas[-1], step, speed, speed * bead_area))

                self._prepare_print_surface(
                    bed, temp, mesh_area=mesh_box,
                    chute_hook=_chute_fusion_hook if (use_loadcell or measure_flow) else None)
                self.gcode.run_script_from_command(
                    "SET_GCODE_OFFSET Z=%.4f\nM106 S0\n"
                    "SET_VELOCITY_LIMIT ACCEL=%.0f SQUARE_CORNER_VELOCITY=%.2f "
                    "MINIMUM_CRUISE_RATIO=0.0\n"
                    % (-comp, accel, scv))
                if orig_shaper is not None:
                    # Disable input shaper temporarily so shaper smoothing does not mask
                    # the PA pressure impulse (Klipper Pressure_Advance.md recommendation).
                    self.gcode.run_script_from_command(
                        "SET_INPUT_SHAPER SHAPER_FREQ_X=0 SHAPER_FREQ_Y=0")

                if mode == 'nested':
                    # Firm flat first-layer squish over fresh 3x3 local mesh avoids both
                    # under-squish stretching and excess 1/h^3 backpressure inflation.
                    nest_flow = max(flow, 1.00) if nozzle_d <= 0.45 else flow
                    e_mm = _line_e_per_mm(w_line, e_h, nest_flow)
                    f_slow = int(slow_speed * 60.0)
                    f_fast = int(speed * 60.0)
                    f_prime = int(_clamp(10.0 / bead_area, 12.0, 20.0) * 60.0)
                    x_l = x0 - half_total
                    x_fl = x0 - half_fast
                    x_fr = x0 + half_fast
                    x_r = x0 + half_total
                    l_slow = half_total - half_fast
                    l_fast = fast_len
                    y_p1 = y0 - 13.0
                    y_p2 = y0 - 11.0
                    y_p3 = y0 - 9.0
                    y_first = y0 - 0.5 * pair_dy
                    cmds = [
                        "G90", "M83",
                        "SET_PRESSURE_ADVANCE ADVANCE=%.4f SMOOTH_TIME=%.3f"
                        % (pas[0], smooth_time),
                        "G1 Z2.5 F1500",
                        "G1 X%.3f Y%.3f F12000" % (x_l, y_p1),
                        "G1 Z%.2f F900" % lz,
                        "G1 E1.6 F1200",
                        # 4-pass continuous prime fully pressurizes the hotend after wiping
                        # before entering PA[0] with zero retraction.
                        "G1 X%.3f Y%.3f E%.5f F%d"
                        % (x_r, y_p1, (2.0 * half_total) * e_mm * 1.25, f_prime),
                        "G1 X%.3f Y%.3f E%.5f F%d"
                        % (x_r, y_p2, 2.0 * e_mm * 1.15, f_prime),
                        "G1 X%.3f Y%.3f E%.5f F%d"
                        % (x_l, y_p2, (2.0 * half_total) * e_mm * 1.15, f_prime),
                        "G1 X%.3f Y%.3f E%.5f F%d"
                        % (x_l, y_p3, 2.0 * e_mm * 1.10, f_prime),
                        "G1 X%.3f Y%.3f E%.5f F%d"
                        % (x_r, y_p3, (2.0 * half_total) * e_mm * 1.10, f_prime),
                        "G1 X%.3f Y%.3f E%.5f F%d"
                        % (x_r, y_p3 + 2.0, 2.0 * e_mm * 1.05, f_prime),
                        "G1 X%.3f Y%.3f E%.5f F%d"
                        % (x_l, y_p3 + 2.0, (2.0 * half_total) * e_mm * 1.05, f_prime),
                        "G1 X%.3f Y%.3f E%.5f F%d"
                        % (x_l, y_first, abs(y_first - (y_p3 + 2.0)) * e_mm, f_slow),
                    ]
                    for i, (pa_val, (_, yc)) in enumerate(zip(pas, stations)):
                        y_lo = yc - 0.5 * pair_dy
                        y_hi = yc + 0.5 * pair_dy
                        if i > 0:
                            prev_hi = stations[i - 1][1] + 0.5 * pair_dy
                            cmds.append(
                                "G1 X%.3f Y%.3f E%.5f F%d"
                                % (x_l, y_lo, abs(y_lo - prev_hi) * e_mm, f_slow))
                        cmds += [
                            "SET_PRESSURE_ADVANCE ADVANCE=%.4f SMOOTH_TIME=%.3f"
                            % (pa_val, smooth_time),
                            # Forward (+X) at y_lo: slow -> FAST -> slow
                            "G1 X%.3f Y%.3f E%.5f F%d" % (x_fl, y_lo, l_slow * e_mm, f_slow),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (x_fr, y_lo, l_fast * e_mm, f_fast),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (x_r, y_lo, l_slow * e_mm, f_slow),
                            # Slow hairpin U-turn up by pair_dy
                            "G1 X%.3f Y%.3f E%.5f F%d" % (x_r, y_hi, pair_dy * e_mm, f_slow),
                            # Return (-X) at y_hi: slow -> FAST -> slow
                            "G1 X%.3f Y%.3f E%.5f F%d" % (x_fr, y_hi, l_slow * e_mm, f_slow),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (x_fl, y_hi, l_fast * e_mm, f_fast),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (x_l, y_hi, l_slow * e_mm, f_slow),
                        ]
                    cmds += [
                        "G1 E-0.6 F2400",
                        "G1 Z3.0 F1500",
                        "M400",
                        "M106 S0",
                        "SET_GCODE_OFFSET Z=0",
                        "SET_VELOCITY_LIMIT ACCEL=%.0f SQUARE_CORNER_VELOCITY=%.2f"
                        % (orig_accel, orig_scv),
                    ]
                    self.gcode.run_script_from_command('\n'.join(cmds))
                else:
                    prime_y = max(self.bed_min_y + 5.0, y0 - dxy - 12.0)
                    self._prime_line(x0 - 15.0, prime_y, length=28.0,
                                     layer_h=e_h, width=max(0.55, w_line), flow=flow)

                    # Print 3 continuous stacked layers in ONE unbroken boustrophedon path
                    # (UP on L1 & L3, DOWN on L2) with ZERO inter-chevron retractions.
                    y_bot = y0 - dxy
                    y_top = apexes[-1][1] + dxy
                    x_lead = max(self.bed_min_x + 5.0, x0 - 14.0)
                    lead_len = abs(x0 - x_lead)
                    l1_w = round(max(0.52, 1.25 * nozzle_d), 2)
                    l2_w = round(max(0.46, 1.12 * nozzle_d), 2)
                    e_l1 = _line_e_per_mm(l1_w, e_h, flow * 1.08)
                    cmds = [
                        "G90", "M83",
                        "SET_PRESSURE_ADVANCE ADVANCE=%.4f SMOOTH_TIME=%.3f"
                        % (pas[0], smooth_time),
                        "G1 Z2.5 F1500",
                        "G1 X%.3f Y%.3f F12000" % (x_lead, y_bot),
                        "G1 Z%.2f F900" % e_h,
                        "G1 E0.6 F2400",
                        "G1 X%.3f Y%.3f E%.5f F1500" % (x0, y_bot, lead_len * e_l1),
                    ]
                    self.gcode.run_script_from_command('\n'.join(cmds))

                    layers = (
                        (e_h, 0, min(speed, 45.0), l1_w, flow * 1.08, False),
                        (round(2.0 * e_h, 2), 200, speed, l2_w, flow, True),
                        (round(3.0 * e_h, 2), 220, speed, l2_w, flow, False),
                    )
                    for layer_idx, (l_z, fan, l_speed, l_w, l_flow, reverse) in enumerate(layers):
                        e_mm = _line_e_per_mm(l_w, e_h, l_flow)
                        f_print = int(l_speed * 60.0)
                        l_cmds = ["G90", "M83"]
                        if layer_idx > 0:
                            l_cmds.append("G1 Z%.2f F900" % l_z)
                        if fan:
                            l_cmds.append("M106 S%d" % fan)
                        order = list(range(count - 1, -1, -1)) if reverse else list(range(count))
                        for i in order:
                            pa_val = pas[i]
                            ax, ay = apexes[i]
                            y_exit = ay - dxy if reverse else ay + dxy
                            l_cmds += [
                                "SET_PRESSURE_ADVANCE ADVANCE=%.4f SMOOTH_TIME=%.3f"
                                % (pa_val, smooth_time),
                                "G1 X%.3f Y%.3f E%.5f F%d" % (ax, ay, leg * e_mm, f_print),
                                "G1 X%.3f Y%.3f E%.5f F%d" % (x0, y_exit, leg * e_mm, f_print),
                            ]
                        self.gcode.run_script_from_command('\n'.join(l_cmds))

                    # Run out 14 mm left off-frame before retracting so zero strand crosses any apex
                    e_exit = _line_e_per_mm(l2_w, e_h, flow)
                    self.gcode.run_script_from_command(
                        "G90\nM83\n"
                        "G1 X%.3f Y%.3f E%.5f F1500\n"
                        "G1 E-0.6 F2400\nG1 Z3.0 F1500\nM400\nM106 S0\nSET_GCODE_OFFSET Z=0\n"
                        "SET_VELOCITY_LIMIT ACCEL=%.0f SQUARE_CORNER_VELOCITY=%.2f"
                        % (x_lead, y_top, lead_len * e_exit, orig_accel, orig_scv))

                self._post_print_park_clean()
                if not keep_heat:
                    self.gcode.run_script_from_command("M104 S0\nM140 S0")

            # Capture each PA station centered inside the bright coaxial LED spotlight
            targets = stations if mode == 'nested' else [(ax - 2.8, ay) for (ax, ay) in apexes]
            for idx, (pa_val, (cx, cy)) in enumerate(zip(pas, targets)):
                img_p = os.path.join(
                    self.output_dir, 'pa_%.4f.jpg' % pa_val)
                first = (idx == 0)
                last = (idx + 1 == len(pas))
                self._capture_at(
                    cx, cy, z_cap, img_p,
                    keep_power=not last,
                    no_power=not first,
                    warmup=self.warmup_frames if first else 3,
                    exposure=exposure)
                samples.append((pa_val, img_p))
        finally:
            self._power_off_gpio()
            self.gcode.run_script_from_command("SET_GCODE_OFFSET Z=0")
            self._restore_default_mesh()
            if orig_shaper is not None:
                self.gcode.run_script_from_command(
                    "SET_INPUT_SHAPER SHAPER_TYPE_X=%s SHAPER_FREQ_X=%.3f "
                    "DAMPING_RATIO_X=%.3f SHAPER_TYPE_Y=%s SHAPER_FREQ_Y=%.3f "
                    "DAMPING_RATIO_Y=%.3f"
                    % (orig_shaper.get('shaper_type_x', 'mzv'),
                       float(orig_shaper.get('shaper_freq_x', 0.0)),
                       float(orig_shaper.get('damping_ratio_x', 0.1)),
                       orig_shaper.get('shaper_type_y', 'mzv'),
                       float(orig_shaper.get('shaper_freq_y', 0.0)),
                       float(orig_shaper.get('damping_ratio_y', 0.1))))
            if orig_accel is not None:
                self.gcode.run_script_from_command(
                    "SET_VELOCITY_LIMIT ACCEL=%.0f SQUARE_CORNER_VELOCITY=%.2f"
                    % (orig_accel, orig_scv if orig_scv is not None else 5.0))
            if orig_pa is not None:
                st_arg = (" SMOOTH_TIME=%.3f" % float(orig_smooth)
                          if orig_smooth is not None else "")
                self.gcode.run_script_from_command(
                    "SET_PRESSURE_ADVANCE ADVANCE=%.4f%s"
                    % (float(orig_pa), st_arg))
            if do_print and not keep_heat:
                self.gcode.run_script_from_command("M104 S0\nM140 S0\nM107")

        if mode == 'nested':
            args = [
                'analyze-pa', '--mode', 'nested',
                '--pair-spacing-mm', '%.3f' % pair_dy,
                '--fast-len-mm', '%.3f' % fast_len,
                '--overlay-dir', ov_dir,
            ]
            if self.flip_y:
                args.append('--flip-y')
        else:
            args = [
                'analyze-pa', '--mode', 'chevron',
                '--apex-dir', apex_dir,
                '--overlay-dir', ov_dir,
            ]
        for pa_val, p in samples:
            args += ['--sample', '%.4f=%s' % (pa_val, p)]
        res = self._run_k2vision(args, timeout=120.0)

        # Optical first-layer squish / thermal Z-comp check from self-calibrated bead width
        widths_mm = sorted(
            float(c['steady_width_px']) / float(c['px_per_mm'])
            for c in res.get('candidates', [])
            if c.get('valid') and c.get('px_per_mm') and float(c['px_per_mm']) > 5.0
            and float(c.get('steady_width_px') or 0.0) > 2.0)
        meas_w_mm = None
        squish_ratio = None
        est_z_err_mm = None
        if widths_mm:
            mid = len(widths_mm) // 2
            meas_w_mm = (widths_mm[mid] if len(widths_mm) % 2
                         else 0.5 * (widths_mm[mid - 1] + widths_mm[mid]))
            squish_ratio = meas_w_mm / w_line
            eff_flow = max(flow, 1.00) if nozzle_d <= 0.45 else flow
            est_z_actual = (e_h * eff_flow) * (w_line / meas_w_mm)
            est_z_err_mm = est_z_actual - lz

        # Sensor-fusion corroboration & empirical chute-to-bed scale calibration
        emp_scale = None
        agreement = None
        opt_pa = float(res['best_pa']) if res.get('ok') else None
        if lc_data['pa_raw'] is not None and opt_pa is not None:
            emp_scale = opt_pa / lc_data['pa_raw']
            if 0.65 <= emp_scale <= 1.65:
                agreement = 'strong'
            elif 0.45 <= emp_scale <= 2.25:
                agreement = 'moderate'
            else:
                agreement = 'divergent'

        res['nozzle_diameter'] = round(nozzle_d, 2)
        res['commanded_width_mm'] = w_line
        if meas_w_mm is not None:
            res['measured_width_mm'] = round(meas_w_mm, 3)
            res['squish_ratio'] = round(squish_ratio, 3)
            res['est_z_error_mm'] = round(est_z_err_mm, 3)
        res['fusion'] = {
            'use_loadcell': use_loadcell,
            'measure_flow': measure_flow,
            'flow_cap_mm3s': lc_data['flow_cap'],
            'flow_knee_mm3s': lc_data['flow_knee'],
            'print_speed_mm_s': round(speed, 1),
            'print_flow_mm3s': round(speed * bead_area, 1),
            'loadcell_pa_raw': lc_data['pa_raw'],
            'loadcell_pa_steps': lc_data['pa_steps'],
            'loadcell_pa_spread': lc_data['pa_spread'],
            'loadcell_pa_error': lc_data['pa_error'],
            'optical_pa': opt_pa,
            'empirical_scale': round(emp_scale, 3) if emp_scale is not None else None,
            'sensor_agreement': agreement,
        }
        self.last_pa = res

        lines = [
            "Nozzle cam PA calibration (%s, %.2fmm nozzle, mode=%s): ok=%s best_pa=%.4f "
            "(zero=%s min=%s conf=%.2f corr=%.2f)"
            % (slot, nozzle_d, mode, res.get('ok'), res.get('best_pa', 0.0),
               res.get('zero_crossing_pa'), res.get('min_score_pa'),
               res.get('confidence', 0.0), res.get('bulge_correlation', 0.0))
        ]
        for c in res.get('candidates', []):
            if c.get('valid'):
                extra = ""
                if c.get('decel_width_px') is not None and c.get('accel_width_px') is not None:
                    extra = " dec=%.1f acc=%.1f" % (c['decel_width_px'], c['accel_width_px'])
                lines.append(
                    "  PA=%.4f: bulge=%+.3f rmse=%.3f gap=%.2f w=%.1fpx%s "
                    "snr=%.1f score=%.3f"
                    % (c['pa'], c['bulge_index'], c['width_rmse'],
                       c['gap_penalty'], c['steady_width_px'], extra,
                       c['contrast_snr'], c['score']))
            else:
                lines.append("  PA=%.4f: INVALID (%s)"
                             % (c['pa'], c.get('reason')))
        if meas_w_mm is not None:
            lines.append(
                "  Optical Z-squish check: bead=%.2fmm vs cmd=%.2fmm (ratio=%.2f, est Z err=%+.3fmm)"
                % (meas_w_mm, w_line, squish_ratio, est_z_err_mm))
        if lc_data['flow_cap'] is not None:
            lines.append(
                "  Load-cell flow ceiling: cap=%.1f mm^3/s (knee=%s), optical speed=%.0f mm/s (%.1f mm^3/s)"
                % (lc_data['flow_cap'],
                   '%.1f' % lc_data['flow_knee'] if lc_data['flow_knee'] is not None else 'none',
                   speed, speed * bead_area))
        if lc_data['pa_raw'] is not None:
            if emp_scale is not None:
                lines.append(
                    "  Sensor fusion: loadcell_raw=%.4f optical=%.4f -> empirical_scale=%.2f (%s)"
                    % (lc_data['pa_raw'], opt_pa, emp_scale, agreement))
            else:
                lines.append(
                    "  Sensor fusion: loadcell_raw=%.4f (steps=%s); optical failed - "
                    "load-cell PA remains usable as fallback"
                    % (lc_data['pa_raw'], lc_data['pa_steps']))
        if res.get('reason'):
            lines.append("  Note: %s" % res['reason'])
        gcmd.respond_info('\n'.join(lines))

        if do_save and res.get('ok'):
            best = float(res['best_pa'])
            self.gcode.run_script_from_command(
                "SET_PRESSURE_ADVANCE ADVANCE=%.4f" % best)
            slots_obj = self.printer.lookup_object('hark_cfs_slots', None)
            if slots_obj is not None and rec.get('loaded'):
                self.gcode.run_script_from_command(
                    "CFS_SLOT_SET SLOT=%s PA=%.4f" % (slot, best))

    def cmd_FLOW_CAL(self, gcmd):
        self._require_not_printing('NOZZLE_CAM_FLOW_CAL')
        self._ensure_output_dir()
        slot, rec = self._resolve_slot(gcmd)
        mode = gcmd.get('MODE', 'patch').strip().lower()
        if mode not in ('lines', 'patch'):
            raise gcmd.error("MODE must be 'lines' or 'patch'")
        temp = gcmd.get_float('TEMP', rec.get('nozzle_temp') or 220.0)
        bed = gcmd.get_float('BED', rec.get('bed_temp') or 60.0)
        base = gcmd.get_float('BASE', rec.get('flow_ratio') or 0.96, above=0.5, maxval=1.5)
        step = gcmd.get_float('STEP', 0.03, above=0.005, maxval=0.1)
        count = gcmd.get_int('COUNT', 7, minval=3, maxval=11)
        x0 = gcmd.get_float('X', self.cal_origin_x + 40.0)
        y0 = gcmd.get_float('Y', self.cal_origin_y)
        z_cap = gcmd.get_float('Z', self.capture_z, above=0.5)
        do_print = bool(gcmd.get_int('PRINT', 1))
        do_save = bool(gcmd.get_int('SAVE', 0))
        exposure = gcmd.get_int('EXPOSURE', None)
        keep_heat = bool(gcmd.get_int('KEEP_HEAT', 0))
        nozzle_d = self._get_nozzle_diameter(gcmd)

        flows = [round(base + (i - count // 2) * step, 4) for i in range(count)]
        layer_h = round(_clamp(0.50 * nozzle_d if nozzle_d <= 0.45 else 0.45 * nozzle_d,
                               0.16, 0.44), 2)
        pitch_mm = max(2.0, round(4.5 * nozzle_d, 1))
        target_w = round(max(0.45, 1.12 * nozzle_d), 2)
        patch_w = round(max(0.42, 1.05 * nozzle_d), 2)
        line_spacing = round(max(0.40, 0.98 * nozzle_d), 2)
        size_x = max(15.0, round(20.0 * nozzle_d, 1))
        size_y = max(12.0, round(16.0 * nozzle_d, 1))
        station_pitch_y = max(22.0, round(size_y + 10.0, 1))
        stations = [(x0, y0 + i * station_pitch_y) for i in range(count)]
        if stations[-1][1] + 0.5 * size_y + 4.0 > self.bed_max_y - 5.0:
            raise gcmd.error("Flow test strip exceeds bed Y range; lower Y or COUNT")

        samples = []
        try:
            self._ensure_homed_and_mesh(skip_z_tilt=do_print)
            if do_print:
                self._require_filament('NOZZLE_CAM_FLOW_CAL')
                comp = self._first_layer_z_comp(temp, rec.get('type', ''))
                flow_box = (x0 - 0.5 * size_x - 3.0, y0 - 0.5 * size_y - 3.0,
                            x0 + 0.5 * size_x + 3.0, stations[-1][1] + 0.5 * size_y + 3.0)
                self._prepare_print_surface(bed, temp, mesh_area=flow_box)
                self.gcode.run_script_from_command(
                    "SET_GCODE_OFFSET Z=%.4f\nM106 S0\n" % (-comp))
                prime_y = max(self.bed_min_y + 5.0, y0 - 18.0)
                self._prime_line(x0 - 10.0, prime_y, length=28.0,
                                 layer_h=layer_h, width=max(0.55, target_w), flow=base)

                if mode == 'lines':
                    # 2-layer continuous serpentine of 4 isolated vertical lines (15 mm long)
                    # per station: ZERO retracts inside a station eliminates start blobs and
                    # heatbreak starvation, and U-turns sit outside flow.rs's central 50% ROI.
                    line_len = 15.0
                    f_l1 = int(_clamp(10.0 / _extrusion_area(target_w, layer_h), 15.0, 30.0) * 60.0)
                    f_l2 = int(_clamp(13.0 / _extrusion_area(target_w, layer_h), 18.0, 40.0) * 60.0)
                    for layer, (lz, fan, f_line) in enumerate((
                            (layer_h, 0, f_l1), (round(2.0 * layer_h, 2), 200, f_l2))):
                        if fan:
                            self.gcode.run_script_from_command("M106 S%d" % fan)
                        for flow_val, (sx, sy) in zip(flows, stations):
                            e_mm = _line_e_per_mm(target_w, layer_h, flow_val)
                            ya = sy - 0.5 * line_len
                            yb = sy + 0.5 * line_len
                            lx0 = sx - 1.5 * pitch_mm
                            cmds = [
                                "G90", "M83",
                                "G1 Z%.2f F1500" % (lz + 2.0),
                                "G1 X%.3f Y%.3f F12000" % (lx0, ya),
                                "G1 Z%.2f F900" % lz,
                                "G1 E0.6 F2400",
                            ]
                            for k in range(4):
                                lx = sx + (k - 1.5) * pitch_mm
                                if k % 2 == 0:
                                    if k > 0:
                                        cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                    % (lx, ya, pitch_mm * e_mm, f_line))
                                    cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                % (lx, yb, line_len * e_mm, f_line))
                                else:
                                    cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                % (lx, yb, pitch_mm * e_mm, f_line))
                                    cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                % (lx, ya, line_len * e_mm, f_line))
                            cmds += [
                                "G1 E-0.6 F2400",
                                "G1 Z%.2f F1500" % (lz + 2.0),
                            ]
                            self.gcode.run_script_from_command('\n'.join(cmds))
                    self.gcode.run_script_from_command("M106 S0")
                else:
                    # 3-layer cross-hatched solid raster patch per station:
                    #   L0 (vertical, 0.92*base): anchors to PEI without doming L1 squish upward
                    #   L1 (horizontal, flow_val): orthogonal bridge flattens any bed texture
                    #   L2 (vertical, flow_val): pure top surface decoupled from first-layer Z
                    # Sized to cover the central 40% ROI (~12.8x9.6 mm at Z=12 mm).
                    n_pass_x = int(size_x / line_spacing)
                    n_pass_y = int(size_y / line_spacing)
                    f_patch = int(_clamp(12.0 / _extrusion_area(patch_w, layer_h),
                                         15.0, 40.0) * 60.0)
                    for flow_val, (sx, sy) in zip(flows, stations):
                        x_lo = sx - 0.5 * size_x
                        x_hi = sx + 0.5 * size_x
                        y_lo = sy - 0.5 * size_y
                        y_hi = sy + 0.5 * size_y
                        for layer in (0, 1, 2):
                            lz = round((layer + 1) * layer_h, 2)
                            l_flow = base * 0.92 if layer == 0 else flow_val
                            e_mm = _line_e_per_mm(patch_w, layer_h, l_flow)
                            cmds = ["G90", "M83"]
                            if layer == 1:
                                cmds.append("M106 S200")
                            if layer == 1:
                                # Horizontal cross-layer (+X / -X)
                                cmds += [
                                    "G1 Z%.2f F1500" % (lz + 2.0),
                                    "G1 X%.3f Y%.3f F12000" % (x_lo, y_lo),
                                    "G1 Z%.2f F900" % lz,
                                    "G1 E0.6 F2400",
                                ]
                                for p_idx in range(n_pass_y):
                                    py = y_lo + p_idx * line_spacing
                                    if p_idx % 2 == 0:
                                        if p_idx > 0:
                                            cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                        % (x_lo, py, line_spacing * e_mm, f_patch))
                                        cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                    % (x_hi, py, size_x * e_mm, f_patch))
                                    else:
                                        cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                    % (x_hi, py, line_spacing * e_mm, f_patch))
                                        cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                    % (x_lo, py, size_x * e_mm, f_patch))
                            else:
                                # Vertical raster (+Y / -Y) for L0 base and L2 inspected top
                                cmds += [
                                    "G1 Z%.2f F1500" % (lz + 2.0),
                                    "G1 X%.3f Y%.3f F12000" % (x_lo, y_lo),
                                    "G1 Z%.2f F900" % lz,
                                    "G1 E0.6 F2400",
                                ]
                                for p_idx in range(n_pass_x):
                                    px = x_lo + p_idx * line_spacing
                                    if p_idx % 2 == 0:
                                        if p_idx > 0:
                                            cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                        % (px, y_lo, line_spacing * e_mm, f_patch))
                                        cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                    % (px, y_hi, size_y * e_mm, f_patch))
                                    else:
                                        cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                    % (px, y_hi, line_spacing * e_mm, f_patch))
                                        cmds.append("G1 X%.3f Y%.3f E%.5f F%d"
                                                    % (px, y_lo, size_y * e_mm, f_patch))
                            cmds += ["G1 E-0.6 F2400", "G1 Z%.2f F1500" % (lz + 2.0)]
                            self.gcode.run_script_from_command('\n'.join(cmds))
                        self.gcode.run_script_from_command("M106 S0")

                self.gcode.run_script_from_command("M400\nSET_GCODE_OFFSET Z=0")
                self._post_print_park_clean()
                if not keep_heat:
                    self.gcode.run_script_from_command("M104 S0\nM140 S0\nM107")

            for idx, (flow_val, (sx, sy)) in enumerate(zip(flows, stations)):
                img_p = os.path.join(
                    self.output_dir, 'flow_%s_%.3f.jpg' % (mode, flow_val))
                first = (idx == 0)
                last = (idx + 1 == len(flows))
                self._capture_at(
                    sx, sy, z_cap, img_p,
                    keep_power=not last,
                    no_power=not first,
                    warmup=self.warmup_frames if first else 3,
                    exposure=exposure)
                samples.append((flow_val, img_p))
        finally:
            self._power_off_gpio()
            self.gcode.run_script_from_command("SET_GCODE_OFFSET Z=0")
            self._restore_default_mesh()
            if do_print and not keep_heat:
                self.gcode.run_script_from_command("M104 S0\nM140 S0\nM107")

        args = [
            'analyze-flow',
            '--mode', mode,
            '--pitch-mm', '%.3f' % pitch_mm,
            '--target-width-mm', '%.3f' % target_w,
            '--line-spacing-mm', '%.3f' % line_spacing,
            '--px-per-mm', '%.2f' % self.px_per_mm,
        ]
        for flow_val, p in samples:
            args += ['--sample', '%.4f=%s' % (flow_val, p)]
        res = self._run_k2vision(args, timeout=120.0)
        res['nozzle_diameter'] = round(nozzle_d, 2)
        self.last_flow = res

        lines = [
            "Nozzle cam flow calibration (%s, %.2fmm nozzle, mode=%s): ok=%s best_flow=%.4f "
            "(conf=%.2f r2=%s)"
            % (slot, nozzle_d, mode, res.get('ok'), res.get('best_flow_ratio', 1.0),
               res.get('confidence', 0.0), res.get('r_squared'))
        ]
        for c in res.get('candidates', []):
            if c.get('valid'):
                lines.append(
                    "  flow=%.3f: width=%s ratio=%s px/mm=%.1f gap=%.3f "
                    "ridge=%.3f defect=%.3f"
                    % (c['flow_ratio'],
                       '%.3f' % c['measured_width_mm']
                       if c.get('measured_width_mm') is not None else '-',
                       '%.3f' % c['width_ratio']
                       if c.get('width_ratio') is not None else '-',
                       c['px_per_mm'], c['gap_score'], c['ridge_score'],
                       c['defect_score']))
            else:
                lines.append("  flow=%.3f: INVALID (%s)"
                             % (c['flow_ratio'], c.get('reason')))
        if res.get('reason'):
            lines.append("  Note: %s" % res['reason'])
        gcmd.respond_info('\n'.join(lines))

        if do_save and res.get('ok'):
            best = float(res['best_flow_ratio'])
            slots_obj = self.printer.lookup_object('hark_cfs_slots', None)
            if slots_obj is not None and rec.get('loaded'):
                self.gcode.run_script_from_command(
                    "CFS_SLOT_SET SLOT=%s FLOW=%.4f" % (slot, best))

    def _power_on_gpio_keep(self):
        try:
            if os.path.exists(self.gpio_value):
                with open(self.gpio_value, 'w') as f:
                    f.write('0\n')
                return True
        except OSError as e:
            logging.warning("k2_nozzle_cam: failed to pre-power %s: %s",
                            self.gpio_value, e)
        return False

    def _collect_smart_prime_context(self):
        polys = []
        eo = self.printer.lookup_object('exclude_object', None)
        if eo is not None:
            st = eo.get_status(self.reactor.monotonic())
            excluded = set(st.get('excluded_objects') or [])
            for obj in (st.get('objects') or []):
                if obj.get('name') in excluded:
                    continue
                if obj.get('polygon'):
                    polys.append(obj['polygon'])
                elif obj.get('center'):
                    polys.append([obj['center']])
        mesh_min, mesh_max = (5.0, 5.0), (self.bed_max_x, self.bed_max_y)
        probe_cnt = (9, 9) if self.bed_max_x > 300.0 else (7, 7)
        margin = 5.0
        cf = self.printer.lookup_object('configfile', None)
        if cf is not None:
            bm = ((cf.get_status(self.reactor.monotonic()).get('settings') or {})
                  .get('bed_mesh') or {})
            if bm.get('mesh_min'):
                mesh_min = tuple(float(v) for v in bm['mesh_min'][:2])
            if bm.get('mesh_max'):
                mesh_max = tuple(float(v) for v in bm['mesh_max'][:2])
            if bm.get('probe_count'):
                pc = list(bm['probe_count'])
                probe_cnt = (int(pc[0]), int(pc[1] if len(pc) > 1 else pc[0]))
            if bm.get('adaptive_margin') is not None:
                margin = float(bm['adaptive_margin'])
        purge_safe_y = 337.0 if self.bed_max_y > 300.0 else 252.0
        cfs = self.printer.lookup_object('k2_cfs', None)
        if cfs is not None and getattr(cfs, 'purge_safe_y', None) is not None:
            purge_safe_y = float(cfs.purge_safe_y)
        cam_cfg = {
            'bed_min_x': self.bed_min_x,
            'bed_max_x': self.bed_max_x,
            'bed_min_y': self.bed_min_y,
            'bed_max_y': self.bed_max_y,
            'offset_x': self.offset_x,
            'offset_y': self.offset_y,
        }
        return polys, mesh_min, mesh_max, probe_cnt, margin, purge_safe_y, cam_cfg

    def cmd_SMART_PRIME_PLAN(self, gcmd):
        tx = gcmd.get_float('TOWER_X', 0.0)
        ty = gcmd.get_float('TOWER_Y', 0.0)
        tw = gcmd.get_float('TOWER_W', 0.0)
        soft_cap = gcmd.get_float('SOFT_CAP', 0.0, minval=0.0)
        mode = gcmd.get('MODE', 'auto').strip().lower()
        opt_req = mode not in ('off', '0', 'false', 'chute')
        tower = (tx, ty, tw) if tw > 0.0 else None

        polys, mmin, mmax, pcnt, margin, psafe, cam_cfg = self._collect_smart_prime_context()
        plan = plan_smart_prime_zone(
            polys, prime_tower=tower, mesh_min=mmin, mesh_max=mmax,
            probe_count=pcnt, adaptive_margin=margin, purge_safe_y=psafe,
            soft_cap=soft_cap, optical_requested=opt_req, cam_cfg=cam_cfg)
        self.smart_prime_plan = plan
        if self.printer.lookup_object('gcode_macro _MESH_ATTEMPT', None) is not None:
            self.gcode.run_script_from_command(
                'SET_GCODE_VARIABLE MACRO=_MESH_ATTEMPT VARIABLE=area VALUE="\'%s\'"'
                % plan['mesh_area_arg'])
        if plan['optical']:
            gcmd.respond_info(
                "SmartPrime: planned Stage-2 optical zone [%.1f..%.1f, %.1f..%.1f] (mesh: %s)"
                % (plan['zone_x0'], plan['zone_x1'], plan['zone_y0'],
                   plan['zone_y1'], plan['mesh_area_arg']))
        else:
            gcmd.respond_info(
                "SmartPrime: Stage-1 chute calibration only (%s)"
                % (plan.get('reason') or 'optical disabled'))

    def cmd_SMART_PRIME_CAL(self, gcmd):
        slot = gcmd.get('SLOT', 'E').strip().upper()
        material = gcmd.get('MATERIAL', 'PLA').strip()
        length_mm = gcmd.get_float('LENGTH', 90.0, minval=20.0)
        pre_mm = gcmd.get_float('PRE', 5.0, minval=0.0)
        fan_pwm = gcmd.get_int('FAN', 180, minval=0, maxval=255)
        flow_cap = gcmd.get_float('FLOW_CAP', 0.0, minval=0.0)
        mode = gcmd.get('MODE', 'auto').strip().lower()
        do_save = bool(gcmd.get_int('SAVE', 1))
        exposure = gcmd.get_int('EXPOSURE', None)

        if flow_cap > 0.0:
            self.gcode.run_script_from_command(
                "_CREALITY_FLUSH LENGTH=%.1f PRE=%.1f FAN=%d FAN_AFTER=0 SPEED=%.3f\n"
                "_CREALITY_PRIME_LINE FLOW=%.1f"
                % (length_mm, pre_mm, fan_pwm, flow_cap / 2.405, flow_cap))
            return

        nozzle_d = self._get_nozzle_diameter(gcmd)
        rec = {}
        slots_obj = self.printer.lookup_object('hark_cfs_slots', None)
        if slots_obj is not None:
            rec = (slots_obj.get_status(self.reactor.monotonic())
                   .get('slots', {}).get(slot) or {})
        if rec.get('loaded'):
            material = rec.get('type') or material
        prior_flow = float(rec.get('flow_ratio') or 0.98)
        prior_pa = float(rec.get('pressure_advance') or 0.040)
        prior_exp = float(rec.get('pa_exponent') or 0.0)
        prior_vc = float(rec.get('pa_ref_velocity') or 2.0)
        prior_droop = float(rec.get('flow_droop') or 0.0)
        prior_scale = float(rec.get('pa_scale') or self._prior_pa_scale(material, nozzle_d))

        opt_req = mode not in ('off', '0', 'false', 'chute')
        plan = self.smart_prime_plan
        if not plan:
            polys, mmin, mmax, pcnt, margin, psafe, cam_cfg = self._collect_smart_prime_context()
            plan = plan_smart_prime_zone(
                polys, mesh_min=mmin, mesh_max=mmax, probe_count=pcnt,
                adaptive_margin=margin, purge_safe_y=psafe, soft_cap=flow_cap,
                optical_requested=opt_req, cam_cfg=cam_cfg)
        want_optical = bool(opt_req and plan.get('optical') and find_k2vision() is not None)

        stair = plan_staircase_flush(length_mm, pre_mm, nozzle_d, 0.0)
        self.gcode.run_script_from_command("CFS_PURGE_POSITION CONFIRM=1\nM83")
        if fan_pwm > 0:
            self.gcode.run_script_from_command("M106 S%d" % fan_pwm)

        for seg in stair['segments']:
            self.gcode.run_script_from_command(
                "G1 E%.5f F%d" % (seg['length_mm'], max(6, round(seg['speed_mm_s'] * 60.0))))
        self.gcode.run_script_from_command("M400")

        strip_printed = False
        s2_flow = None
        s2_pa = None
        try:
            if want_optical:
                self._power_on_gpio_keep()
            self.gcode.run_script_from_command(
                "M106 S255\nG4 P5000\nG1 E-2.0 F1800\nM400\nM106 S0\nNOZZLE_WIPE CONFIRM=1")
            if want_optical:
                self._ensure_output_dir()
                cx_a, cy_a = plan['zone_a_center']
                cx_b, cy_b = plan['zone_b_center']
                h1 = round(_clamp(0.50 * nozzle_d, 0.16, 0.32), 3)
                w1 = round(max(0.42, 1.12 * nozzle_d), 3)
                l2_sp = round(max(0.38, 0.98 * nozzle_d), 3)
                seed_exp = prior_exp if prior_exp >= 0.45 else 0.75
                seed_k0 = _clamp(prior_pa, 0.012, 0.160)
                dk = max(0.012, 0.40 * seed_k0)
                k_vals = (round(max(0.006, seed_k0 - dk), 4),
                          round(seed_k0, 4),
                          round(seed_k0 + dk, 4))
                pair_sp = round(_clamp(3.1 * nozzle_d, 2.20, 2.50), 2)
                pair_pitch = round(_clamp(6.3 * nozzle_d, 4.60, 5.05), 2)

                if bool(gcmd.get_int('PRINT', 1)):
                    e_l1 = _line_e_per_mm(w1, h1, prior_flow)
                    pitch_mm = round(_clamp(2.6 * nozzle_d, 1.80, 2.20), 2)
                    xp0 = min(cx_a - 9.2, cx_a - 5.0 - 2.0 * pitch_mm - 0.3)
                    alen = (cx_a + 8.8) - xp0
                    z_cmds = [
                        "G90", "M83", "M106 S0",
                        "SET_VELOCITY_LIMIT ACCEL=5000 SQUARE_CORNER_VELOCITY=2.0 MINIMUM_CRUISE_RATIO=0.0",
                        "G1 Z2.000 F1500",
                        "G1 X%.3f Y%.3f F15000" % (xp0, cy_a - 6.8),
                        "G1 Z%.3f F900" % h1,
                        "G1 E1.60000 F1200",
                        "G1 X%.3f Y%.3f E%.5f F1200" % (cx_a + 8.8, cy_a - 6.8, alen * e_l1 * 1.20),
                        "G1 X%.3f Y%.3f E%.5f F1500" % (xp0, cy_a - 6.25, alen * e_l1 * 1.05),
                    ]
                    for k in range(3):
                        xk = cx_a - 5.0 - (2 - k) * pitch_mm
                        ylo, yhi = cy_a - 4.5, cy_a + 4.5
                        if k % 2 == 0:
                            z_cmds += [
                                "G1 X%.3f Y%.3f E%.5f F1680" % (xk, ylo, pitch_mm * e_l1),
                                "G1 X%.3f Y%.3f E%.5f F1680" % (xk, yhi, 9.0 * e_l1),
                            ]
                        else:
                            z_cmds += [
                                "G1 X%.3f Y%.3f E%.5f F1680" % (xk, yhi, pitch_mm * e_l1),
                                "G1 X%.3f Y%.3f E%.5f F1680" % (xk, ylo, 9.0 * e_l1),
                            ]
                    for dx, mf in zip((-1.6, 2.8, 7.2), (0.94 * prior_flow, prior_flow, 1.06 * prior_flow)):
                        px0, px1 = cx_a + dx - 1.8, cx_a + dx + 1.8
                        py0, py1 = cy_a - 4.4, cy_a + 4.4
                        e_pad = _line_e_per_mm(w1, h1, 0.95 * prior_flow)
                        e_l2 = _line_e_per_mm(l2_sp, h1, mf)
                        z_cmds += [
                            "G1 E-0.30000 F2400", "G1 Z%.3f F1500" % (h1 + 0.45),
                            "G1 X%.3f Y%.3f F15000" % (px0, py0),
                            "G1 Z%.3f F900" % h1, "G1 E0.30000 F2400",
                        ]
                        yy, dpos = py0, True
                        while yy <= py1 + 1e-6:
                            xt = px1 if dpos else px0
                            z_cmds.append("G1 X%.3f Y%.3f E%.5f F2100" % (xt, yy, 3.6 * e_pad))
                            yy += max(0.44, w1)
                            dpos = not dpos
                        z_cmds += ["M106 S180", "G1 Z%.3f F900" % (2.0 * h1)]
                        xx, dup = px0, True
                        while xx <= px1 + 1e-6:
                            yt = py1 if dup else py0
                            z_cmds.append("G1 X%.3f Y%.3f E%.5f F2280" % (xx, yt, 8.8 * e_l2))
                            xx += l2_sp
                            dup = not dup
                        z_cmds.append("M106 S0")
                    # Zone B: 3 counter-propagating hairpin pairs (Bot -> Mid -> Top in bed Y)
                    w_b = round(max(0.48, 1.15 * nozzle_d), 3)
                    e_b = _line_e_per_mm(w_b, h1, prior_flow)
                    b_area = max(0.04, _extrusion_area(w_b, h1))
                    f_slow = int(round(_clamp(2.5 / b_area, 12.0, 45.0) * 60.0))
                    f_mid = int(round(_clamp(8.0 / b_area, 30.0, 200.0) * 60.0))
                    f_high = int(round(_clamp(16.0 / b_area, 50.0, 280.0) * 60.0))
                    xl, xfl, xfr, xr = cx_b - 8.8, cx_b - 4.5, cx_b + 4.5, cx_b + 8.8
                    z_cmds += [
                        "G1 E-0.30000 F2400", "G1 Z2.000 F1500",
                        "G1 X%.3f Y%.3f F15000" % (xl, cy_b - pair_pitch - 0.5 * pair_sp - 1.0),
                        "G1 Z%.3f F900" % h1, "G1 E0.45000 F1800",
                    ]
                    for yc, k_cmd, ff in (
                        (cy_b - pair_pitch, k_vals[2], f_high),
                        (cy_b, k_vals[1], f_mid),
                        (cy_b + pair_pitch, k_vals[0], f_high),
                    ):
                        ylo, yhi = yc - 0.5 * pair_sp, yc + 0.5 * pair_sp
                        z_cmds += [
                            "SET_PRESSURE_ADVANCE ADVANCE=%.4f EXPONENT=%.4f REF_VELOCITY=%.3f"
                            % (k_cmd, seed_exp, prior_vc),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (xl, ylo, 2.4 * e_b, f_slow),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (xfl, ylo, 4.3 * e_b, f_slow),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (xfr, ylo, 9.0 * e_b, ff),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (xr, ylo, 4.3 * e_b, f_slow),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (xr, yhi, pair_sp * e_b, f_slow),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (xfr, yhi, 4.3 * e_b, f_slow),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (xfl, yhi, 9.0 * e_b, ff),
                            "G1 X%.3f Y%.3f E%.5f F%d" % (xl, yhi, 4.3 * e_b, f_slow),
                        ]
                    z_cmds += ["G1 E-0.50000 F2400", "G1 Z3.000 F1500", "M400"]
                    self.gcode.run_script_from_command('\n'.join(z_cmds))
                    strip_printed = True

                flow_jpg = os.path.join(self.output_dir, 'smart_prime_flow.jpg')
                pa_jpg = os.path.join(self.output_dir, 'smart_prime_pa.jpg')
                self._capture_at(cx_a, cy_a, self.capture_z, flow_jpg,
                                 keep_power=True, no_power=True, warmup=2,
                                 exposure=exposure)
                self._capture_at(cx_b, cy_b, self.capture_z, pa_jpg,
                                 keep_power=False, no_power=True, warmup=2,
                                 exposure=exposure)
                s2_flow = self._run_k2vision([
                    'analyze-smart-flow', '--image', flow_jpg,
                    '--prior-flow', '%.4f' % prior_flow,
                    '--nozzle-d', '%.3f' % nozzle_d,
                    '--px-per-mm', '%.2f' % self.px_per_mm,
                ])
                s2_pa = self._run_k2vision([
                    'analyze-smart-pa', '--image', pa_jpg,
                    '--prior-k0', '%.4f' % seed_k0,
                    '--prior-exponent', '%.3f' % seed_exp,
                    '--ref-vel', '%.3f' % prior_vc,
                    '--nozzle-d', '%.3f' % nozzle_d,
                    '--px-per-mm', '%.2f' % float(s2_flow.get('px_per_mm') or self.px_per_mm),
                ] + (['--flip-y'] if self.flip_y else []))
        except Exception as exc:
            gcmd.respond_info("SmartPrime: optical stage fallback (%s)" % exc)
        finally:
            self._power_off_gpio()

        app_k0 = prior_pa
        app_exp = prior_exp if prior_exp >= 0.45 else 1.0
        app_vc = prior_vc
        app_droop = prior_droop
        rel_m221 = 100.0
        z_adj = 0.0
        learned_flow = prior_flow
        if s2_flow and s2_flow.get('ok') and float(s2_flow.get('confidence', 0.0)) >= 0.45:
            m0 = _clamp(s2_flow['best_flow_ratio'], 0.75, 1.25)
            rel_m221 = round(_clamp(100.0 * (m0 / max(0.5, prior_flow)), 90.0, 110.0), 1)
            learned_flow = round(0.65 * m0 + 0.35 * prior_flow, 4)
            if float(s2_flow.get('confidence', 0.0)) >= 0.50:
                z_adj = round(_clamp(s2_flow.get('recommended_z_adjust_mm', 0.0), -0.035, 0.035), 4)
        if s2_pa and s2_pa.get('ok') and float(s2_pa.get('confidence', 0.0)) >= 0.45:
            app_k0 = round(_clamp(s2_pa['best_pa_k0'], 0.008, 0.180), 4)
            app_exp = round(_clamp(s2_pa['best_pa_exponent'], 0.45, 1.0), 3)
            app_vc = round(_clamp(s2_pa.get('pa_ref_vel', prior_vc), 0.5, 10.0), 3)
            if float(s2_pa.get('confidence', 0.0)) >= 0.50:
                app_droop = round(_clamp(s2_pa.get('flow_droop_beta', 0.0), 0.0, 0.0012), 7)

        self.gcode.run_script_from_command(
            "SET_PRESSURE_ADVANCE ADVANCE=%.4f EXPONENT=%.3f REF_VELOCITY=%.3f"
            % (app_k0, app_exp, app_vc))
        if self.printer.lookup_object('k2_fastpath', None) is not None:
            self.gcode.run_script_from_command("SET_FLOW_DROOP BETA=%.7f" % app_droop)
        if abs(rel_m221 - 100.0) >= 0.4:
            self.gcode.run_script_from_command("M221 S%.1f" % rel_m221)
        if abs(z_adj) >= 0.003:
            self.gcode.run_script_from_command("SET_GCODE_OFFSET Z_ADJUST=%.4f MOVE=0" % z_adj)

        self.last_smart_prime = {
            'optical_used': bool((s2_flow and s2_flow.get('ok')) or (s2_pa and s2_pa.get('ok'))),
            'active_m221_pct': rel_m221,
            'learned_flow_ratio': learned_flow,
            'z_adjust_mm': z_adj,
            'applied_pa_k0': app_k0,
            'applied_pa_exponent': app_exp,
            'applied_pa_ref_vel': app_vc,
            'applied_flow_droop_beta': app_droop,
        }
        if (do_save and slots_obj is not None and rec.get('loaded')
                and self.last_smart_prime['optical_used'] and slot):
            self.gcode.run_script_from_command(
                "CFS_SLOT_SET SLOT=%s PA=%.4f FLOW=%.4f PA_EXP=%.3f PA_VC=%.3f FLOW_DROOP=%.7f PA_SCALE=%.3f"
                % (slot, round(0.65 * app_k0 + 0.35 * prior_pa, 4), learned_flow,
                   app_exp, app_vc, app_droop, prior_scale))
        if strip_printed:
            rx0 = max(plan['zone_x0'] + 1.0, plan['zone_x1'] - 9.5)
            rx1 = max(rx0 + 4.0, plan['zone_x1'] - 1.5)
            ry = plan['zone_y0'] + 0.6
            self.gcode.run_script_from_command(
                "G90\nM83\nG1 X%.2f Y%.2f F15000\nG1 Z0.24 F900\n"
                "G1 E0.55 F1800\nG1 X%.2f Y%.2f E0.45 F1800\n"
                "G92 E0\nG1 Z2.0 F3000" % (rx0, ry, rx1, ry))
        else:
            self.gcode.run_script_from_command("_CREALITY_PRIME_LINE")

    def get_status(self, eventtime):
        return {
            'offset_x': self.offset_x,
            'offset_y': self.offset_y,
            'capture_z': self.capture_z,
            'px_per_mm': self.px_per_mm,
            'last_snapshot': self.last_snapshot,
            'last_focus': self.last_focus,
            'last_offset': self.last_offset,
            'last_pa': self.last_pa,
            'last_flow': self.last_flow,
            'smart_prime_plan': self.smart_prime_plan,
            'last_smart_prime': self.last_smart_prime,
        }


def load_config(config):
    return K2NozzleCam(config)
