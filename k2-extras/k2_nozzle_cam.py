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
#       [SPACING=6.0] [Z=] [PRINT=1] [EXPOSURE=]
#   NOZZLE_CAM_PA_CAL [SLOT=E] [TEMP=] [BED=] [START=] [STEP=0.008] [COUNT=9]
#       [SPEED=150] [ACCEL=10000] [X=] [Y=] [Z=] [APEX_DIR=auto] [PRINT=1]
#       [SAVE=0] [EXPOSURE=]
#   NOZZLE_CAM_FLOW_CAL [SLOT=E] [MODE=lines|patch] [TEMP=] [BED=] [BASE=]
#       [STEP=0.03] [COUNT=7] [X=] [Y=] [Z=] [PRINT=1] [SAVE=0] [EXPOSURE=]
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


class K2NozzleCam:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')

        self.gpio_value = config.get(
            'gpio_value', '/sys/class/gpio/gpio162/value')
        self.by_id_dir = config.get('by_id_dir', '/dev/v4l/by-id')
        self.offset_x = config.getfloat('offset_x', 0.0)
        self.offset_y = config.getfloat('offset_y', 21.0)
        self.capture_z = config.getfloat('capture_z', 4.0, above=0.5, maxval=50.0)
        self.px_per_mm = config.getfloat('px_per_mm', 65.0, above=5.0)
        self.flip_x = config.getboolean('flip_x', False)
        self.flip_y = config.getboolean('flip_y', False)
        self.width = config.getint('width', 1600, minval=160)
        self.height = config.getint('height', 1200, minval=120)
        self.warmup_frames = config.getint('warmup_frames', 5, minval=0)
        self.cmd_timeout = config.getfloat('command_timeout', 60.0, above=5.0)
        self.cal_origin_x = config.getfloat('cal_origin_x', 35.0)
        self.cal_origin_y = config.getfloat('cal_origin_y', 45.0)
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
            desc="Print 90-deg chevrons and optically calibrate pressure advance")
        self.gcode.register_command(
            'NOZZLE_CAM_FLOW_CAL', self.cmd_FLOW_CAL,
            desc="Print flow test lines/patches and optically calibrate flow ratio")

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

    def _ensure_homed_and_mesh(self):
        th = self.printer.lookup_object('toolhead')
        homed = th.get_status(self.reactor.monotonic()).get('homed_axes', '')
        if 'x' not in homed or 'y' not in homed or 'z' not in homed:
            self.gcode.run_script_from_command("G28")
        zt = self.printer.lookup_object('z_tilt', None)
        if zt is not None and not zt.get_status(
                self.reactor.monotonic()).get('applied', False):
            self.gcode.run_script_from_command("Z_TILT_ADJUST")
            self.gcode.run_script_from_command("G28 Z")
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

    def _prime_line(self, x0, y0, length=25.0, layer_h=0.20, width=0.50,
                    flow=1.0):
        e_mm = _line_e_per_mm(width, layer_h, flow)
        x1 = _clamp(x0 + length, self.bed_min_x, self.bed_max_x)
        self.gcode.run_script_from_command(
            "G90\nM83\n"
            "G1 Z2.0 F600\n"
            "G1 X%.3f Y%.3f F9000\n"
            "G1 Z%.3f F600\n"
            "G1 E1.2 F1800\n"
            "G1 X%.3f Y%.3f E%.5f F1500\n"
            "G1 Y%.3f E%.5f F1500\n"
            "G1 X%.3f Y%.3f E%.5f F1500\n"
            "G1 E-0.8 F2400\n"
            "G1 Z2.0 F600\n"
            % (x0, y0, layer_h,
               x1, y0, abs(x1 - x0) * e_mm,
               y0 + 0.6, 0.6 * e_mm,
               x0, y0 + 0.6, abs(x1 - x0) * e_mm))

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
                    warmup=self.warmup_frames if first else 2,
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
        spacing = gcmd.get_float('SPACING', 6.0, above=1.5, maxval=14.0)
        z_cap = gcmd.get_float('Z', self.capture_z, above=0.5)
        do_print = bool(gcmd.get_int('PRINT', 1))
        exposure = gcmd.get_int('EXPOSURE', None)
        keep_heat = bool(gcmd.get_int('KEEP_HEAT', 0))

        dot1 = (cx - 0.5 * spacing, cy)
        dot2 = (cx + 0.5 * spacing, cy)

        try:
            self._ensure_homed_and_mesh()
            if do_print:
                self._require_filament('NOZZLE_CAM_CALIBRATE_OFFSET')
                comp = self._first_layer_z_comp(temp, rec.get('type', ''))
                self.gcode.run_script_from_command(
                    "M140 S%.1f\nM104 S%.1f\nM190 S%.1f\nM109 S%.1f\n"
                    "SET_GCODE_OFFSET Z=%.4f\nM106 S0\n"
                    % (bed, temp, bed, temp, -comp))
                # Small prime line well away from the dots
                self._prime_line(cx - 12.0, cy - 12.0, length=24.0)
                # Print two crisp 1.4 mm calibration dots (small circle + center fill)
                e_mm = _line_e_per_mm(0.50, 0.20, rec.get('flow_ratio') or 1.0)
                for (dx, dy) in (dot1, dot2):
                    pts = []
                    r = 0.50
                    for k in range(13):
                        ang = 2.0 * math.pi * k / 12.0
                        pts.append((dx + r * math.cos(ang),
                                    dy + r * math.sin(ang)))
                    cmds = [
                        "G90", "M83",
                        "G1 Z2.0 F600",
                        "G1 X%.3f Y%.3f F9000" % (dx, dy),
                        "G1 Z0.20 F600",
                        "G1 E0.85 F1800",
                        "G1 E0.35 F300",
                        "G1 X%.3f Y%.3f E%.5f F600" % (
                            pts[0][0], pts[0][1], r * e_mm),
                    ]
                    prev = pts[0]
                    for p in pts[1:]:
                        dist = math.hypot(p[0] - prev[0], p[1] - prev[1])
                        cmds.append("G1 X%.3f Y%.3f E%.5f F600"
                                    % (p[0], p[1], dist * e_mm))
                        prev = p
                    cmds += ["G1 E-1.0 F2400", "G1 Z3.0 F600", "M400"]
                    self.gcode.run_script_from_command('\n'.join(cmds))
                self.gcode.run_script_from_command("SET_GCODE_OFFSET Z=0")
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
            if do_print and not keep_heat:
                self.gcode.run_script_from_command("M104 S0\nM140 S0\nM107")

        if res.get('ok'):
            self.offset_x = float(res['offset_x_mm'])
            self.offset_y = float(res['offset_y_mm'])
            self.px_per_mm = float(res['px_per_mm'])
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
                "Nozzle cam offset calibration failed: %s (photo: %s)"
                % (res.get('reason', 'unknown'), img_p))

    def cmd_PA_CAL(self, gcmd):
        self._require_not_printing('NOZZLE_CAM_PA_CAL')
        self._ensure_output_dir()
        slot, rec = self._resolve_slot(gcmd)
        temp = gcmd.get_float('TEMP', rec.get('nozzle_temp') or 220.0)
        bed = gcmd.get_float('BED', rec.get('bed_temp') or 60.0)
        flow = float(rec.get('flow_ratio') or 1.0)
        count = gcmd.get_int('COUNT', 9, minval=3, maxval=15)
        step = gcmd.get_float('STEP', 0.008, above=0.001, maxval=0.05)
        centre_pa = float(rec.get('pressure_advance') or 0.044)
        default_start = max(0.0, round(centre_pa - step * (count // 2), 4))
        start = gcmd.get_float('START', default_start, minval=0.0)
        speed = gcmd.get_float('SPEED', 150.0, above=30.0, maxval=400.0)
        accel = gcmd.get_float('ACCEL', 10000.0, above=1000.0, maxval=25000.0)
        x0 = gcmd.get_float('X', self.cal_origin_x)
        y0 = gcmd.get_float('Y', self.cal_origin_y)
        z_cap = gcmd.get_float('Z', self.capture_z, above=0.5)
        apex_dir = gcmd.get('APEX_DIR', 'auto').strip().lower()
        do_print = bool(gcmd.get_int('PRINT', 1))
        do_save = bool(gcmd.get_int('SAVE', 0))
        exposure = gcmd.get_int('EXPOSURE', None)
        keep_heat = bool(gcmd.get_int('KEEP_HEAT', 0))

        # 90-deg chevrons pointing +X, leg length 9 mm (dx=dy=6.36 mm), pitched 16 mm in Y
        leg = 9.0
        dxy = leg * math.cos(math.radians(45.0))
        pitch_y = 16.0
        pas = [round(start + i * step, 4) for i in range(count)]
        # Each chevron's apex is at (x0 + dxy, y0 + i * pitch_y)
        apexes = [(x0 + dxy, y0 + i * pitch_y) for i in range(count)]
        if apexes[-1][1] + dxy > self.bed_max_y - 25.0:
            raise gcmd.error("PA chevron strip exceeds bed Y range; lower Y or COUNT")

        ov_dir = os.path.join(self.output_dir, 'pa_overlays')
        samples = []
        th = None
        orig_accel = None
        try:
            th = self._ensure_homed_and_mesh()
            orig_accel = th.get_status(self.reactor.monotonic()).get(
                'max_accel', 20000.0)
            if do_print:
                self._require_filament('NOZZLE_CAM_PA_CAL')
                comp = self._first_layer_z_comp(temp, rec.get('type', ''))
                self.gcode.run_script_from_command(
                    "M140 S%.1f\nM104 S%.1f\nM190 S%.1f\nM109 S%.1f\n"
                    "SET_GCODE_OFFSET Z=%.4f\nM106 S0\n"
                    "SET_VELOCITY_LIMIT ACCEL=%.0f MINIMUM_CRUISE_RATIO=0.0\n"
                    % (bed, temp, bed, temp, -comp, accel))
                self._prime_line(x0 - 5.0, max(self.bed_min_y + 5.0, y0 - 15.0),
                                 length=25.0, flow=flow)

                e_mm = _line_e_per_mm(0.45, 0.20, flow)
                f_print = int(speed * 60.0)
                for pa_val, (ax, ay) in zip(pas, apexes):
                    # Approach along top-left leg -> sharp 90-deg apex at (ax, ay) -> bottom-left leg
                    p_start = (ax - dxy, ay + dxy)
                    p_end = (ax - dxy, ay - dxy)
                    # Short slow anchor lead-in before speeding into the chevron leg
                    p_anchor = (p_start[0] - 2.0, p_start[1] + 2.0)
                    d_anchor = math.hypot(p_start[0] - p_anchor[0],
                                          p_start[1] - p_anchor[1])
                    cmds = [
                        "G90", "M83",
                        "SET_PRESSURE_ADVANCE ADVANCE=%.4f" % pa_val,
                        "G1 Z1.5 F600",
                        "G1 X%.3f Y%.3f F12000" % p_anchor,
                        "G1 Z0.20 F600",
                        "G1 E0.8 F2400",
                        "G1 X%.3f Y%.3f E%.5f F1500"
                        % (p_start[0], p_start[1], d_anchor * e_mm),
                        "G1 X%.3f Y%.3f E%.5f F%d"
                        % (ax, ay, leg * e_mm, f_print),
                        "G1 X%.3f Y%.3f E%.5f F%d"
                        % (p_end[0], p_end[1], leg * e_mm, f_print),
                        "G1 E-0.8 F2400",
                        "G1 Z2.0 F600",
                    ]
                    self.gcode.run_script_from_command('\n'.join(cmds))
                self.gcode.run_script_from_command(
                    "M400\nSET_GCODE_OFFSET Z=0\nSET_VELOCITY_LIMIT ACCEL=%.0f"
                    % orig_accel)
                if not keep_heat:
                    self.gcode.run_script_from_command("M104 S0\nM140 S0")

            # Scan each chevron centered slightly left of apex so both legs sit inside FOV
            for idx, (pa_val, (ax, ay)) in enumerate(zip(pas, apexes)):
                img_p = os.path.join(
                    self.output_dir, 'pa_%.4f.jpg' % pa_val)
                first = (idx == 0)
                last = (idx + 1 == len(pas))
                self._capture_at(
                    ax - 0.35 * dxy, ay, z_cap, img_p,
                    keep_power=not last,
                    no_power=not first,
                    warmup=self.warmup_frames if first else 2,
                    exposure=exposure)
                samples.append((pa_val, img_p))
        finally:
            self._power_off_gpio()
            self.gcode.run_script_from_command("SET_GCODE_OFFSET Z=0")
            if orig_accel is not None:
                self.gcode.run_script_from_command(
                    "SET_VELOCITY_LIMIT ACCEL=%.0f" % orig_accel)
            if do_print and not keep_heat:
                self.gcode.run_script_from_command("M104 S0\nM140 S0\nM107")

        args = ['analyze-pa', '--apex-dir', apex_dir, '--overlay-dir', ov_dir]
        for pa_val, p in samples:
            args += ['--sample', '%.4f=%s' % (pa_val, p)]
        res = self._run_k2vision(args, timeout=120.0)
        self.last_pa = res

        lines = [
            "Nozzle cam PA calibration (%s): ok=%s best_pa=%.4f "
            "(zero=%s min=%s conf=%.2f corr=%.2f)"
            % (slot, res.get('ok'), res.get('best_pa', 0.0),
               res.get('zero_crossing_pa'), res.get('min_score_pa'),
               res.get('confidence', 0.0), res.get('bulge_correlation', 0.0))
        ]
        for c in res.get('candidates', []):
            if c.get('valid'):
                lines.append(
                    "  PA=%.4f: bulge=%+.3f rmse=%.3f gap=%.2f w=%.1fpx "
                    "snr=%.1f score=%.3f"
                    % (c['pa'], c['bulge_index'], c['width_rmse'],
                       c['gap_penalty'], c['steady_width_px'],
                       c['contrast_snr'], c['score']))
            else:
                lines.append("  PA=%.4f: INVALID (%s)"
                             % (c['pa'], c.get('reason')))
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
        mode = gcmd.get('MODE', 'lines').strip().lower()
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

        flows = [round(base + (i - count // 2) * step, 4) for i in range(count)]
        pitch_mm = 2.0
        target_w = 0.45
        line_spacing = 0.40
        station_pitch_y = 18.0
        stations = [(x0, y0 + i * station_pitch_y) for i in range(count)]
        if stations[-1][1] + 15.0 > self.bed_max_y - 25.0:
            raise gcmd.error("Flow test strip exceeds bed Y range; lower Y or COUNT")

        samples = []
        try:
            self._ensure_homed_and_mesh()
            if do_print:
                self._require_filament('NOZZLE_CAM_FLOW_CAL')
                comp = self._first_layer_z_comp(temp, rec.get('type', ''))
                self.gcode.run_script_from_command(
                    "M140 S%.1f\nM104 S%.1f\nM190 S%.1f\nM109 S%.1f\n"
                    "SET_GCODE_OFFSET Z=%.4f\nM106 S0\n"
                    % (bed, temp, bed, temp, -comp))
                self._prime_line(x0 - 8.0, max(self.bed_min_y + 5.0, y0 - 15.0),
                                 length=25.0, flow=base)

                if mode == 'lines':
                    # 4 isolated vertical lines (10 mm long) at 2.0 mm pitch per station
                    line_len = 10.0
                    for flow_val, (sx, sy) in zip(flows, stations):
                        e_mm = _line_e_per_mm(target_w, 0.20, flow_val)
                        cmds = ["G90", "M83"]
                        for k in range(4):
                            lx = sx + (k - 1.5) * pitch_mm
                            ya = sy - 0.5 * line_len
                            yb = sy + 0.5 * line_len
                            cmds += [
                                "G1 Z1.5 F600",
                                "G1 X%.3f Y%.3f F9000" % (lx, ya),
                                "G1 Z0.20 F600",
                                "G1 E0.75 F2400",
                                "G1 X%.3f Y%.3f E%.5f F2400"
                                % (lx, yb, line_len * e_mm),
                                "G1 E-0.75 F2400",
                            ]
                        cmds.append("G1 Z2.0 F600")
                        self.gcode.run_script_from_command('\n'.join(cmds))
                else:
                    # 2-layer 10x10 mm solid raster patch per station (L1=base, L2=flow_val)
                    size = 10.0
                    n_pass = int(size / line_spacing)
                    for flow_val, (sx, sy) in zip(flows, stations):
                        for layer in (0, 1):
                            lz = 0.20 * (layer + 1)
                            e_mm = _line_e_per_mm(
                                0.42, 0.20, base if layer == 0 else flow_val)
                            cmds = ["G90", "M83"]
                            if layer == 1:
                                cmds.append("M106 S200")
                            x_start = sx - 0.5 * size
                            y_lo = sy - 0.5 * size
                            y_hi = sy + 0.5 * size
                            cmds += [
                                "G1 Z%.2f F600" % (lz + 1.0),
                                "G1 X%.3f Y%.3f F9000" % (x_start, y_lo),
                                "G1 Z%.2f F600" % lz,
                                "G1 E0.8 F2400",
                            ]
                            for p_idx in range(n_pass):
                                px = x_start + p_idx * line_spacing
                                if p_idx % 2 == 0:
                                    if p_idx > 0:
                                        cmds.append("G1 X%.3f Y%.3f E%.5f F2400"
                                                    % (px, y_lo, line_spacing * e_mm))
                                    cmds.append("G1 X%.3f Y%.3f E%.5f F2400"
                                                % (px, y_hi, size * e_mm))
                                else:
                                    cmds.append("G1 X%.3f Y%.3f E%.5f F2400"
                                                % (px, y_hi, line_spacing * e_mm))
                                    cmds.append("G1 X%.3f Y%.3f E%.5f F2400"
                                                % (px, y_lo, size * e_mm))
                            cmds += ["G1 E-0.8 F2400", "G1 Z%.2f F600" % (lz + 1.5)]
                            self.gcode.run_script_from_command('\n'.join(cmds))
                        self.gcode.run_script_from_command("M106 S0")

                self.gcode.run_script_from_command("M400\nSET_GCODE_OFFSET Z=0")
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
                    warmup=self.warmup_frames if first else 2,
                    exposure=exposure)
                samples.append((flow_val, img_p))
        finally:
            self._power_off_gpio()
            self.gcode.run_script_from_command("SET_GCODE_OFFSET Z=0")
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
        self.last_flow = res

        lines = [
            "Nozzle cam flow calibration (%s, mode=%s): ok=%s best_flow=%.4f "
            "(conf=%.2f r2=%s)"
            % (slot, mode, res.get('ok'), res.get('best_flow_ratio', 1.0),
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
        }


def load_config(config):
    return K2NozzleCam(config)
