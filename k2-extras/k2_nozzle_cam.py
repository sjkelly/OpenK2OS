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
#   NOZZLE_CAM_PA_CAL [SLOT=E] [MODE=nested|chevron] [TEMP=] [BED=] [START=]
#       [STEP=0.015] [COUNT=7] [SLOW_SPEED=20] [SPEED=95] [ACCEL=5000] [SCV=1.0]
#       [SMOOTH_TIME=0.02] [X=] [Y=] [Z=] [PRINT=1] [SAVE=0] [EXPOSURE=]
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

    def _prepare_print_surface(self, bed, temp, force_z_tap=False, mesh_area=None):
        """Heat, purge over chute, run a clean 140 C nozzle-tap Z home + Z_TILT,
        and probe a fast 3x3 local bed mesh over `mesh_area` so first-layer squish
        is exact (<0.01 mm) even if the PEI sheet was moved or `default` mesh is stale."""
        self.gcode.run_script_from_command(
            "SET_GCODE_OFFSET Z=0\nM107\nM140 S%.1f\nM104 S140\n" % float(bed))
        th = self._ensure_homed_and_mesh(skip_z_tilt=True)
        self.gcode.run_script_from_command("G90\nG1 Z15.0 F600\nM400")
        self.gcode.run_script_from_command(
            "TEMPERATURE_WAIT SENSOR=heater_bed MINIMUM=%.1f\nM109 S%.1f\n"
            % (max(float(bed) - 2.0, 20.0), float(temp)))
        self._chute_purge()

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
                # Reheat over the rear chute so zero ooze can drip onto the bed
                self.gcode.run_script_from_command(
                    "CFS_PURGE_POSITION CONFIRM=1\n"
                    "M109 S%.1f\n"
                    "M83\nG1 E10.0 F240\nG1 E-0.8 F2400\nG4 P300\nM400\n"
                    "NOZZLE_WIPE CONFIRM=1\n"
                    % float(temp))
            else:
                self.gcode.run_script_from_command("M109 S%.1f\n" % float(temp))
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
                                 flow=rec.get('flow_ratio') or 1.0)
                # Print two opaque 2-layer solid 2.0 mm alignment discs (outer + inner rings)
                flow_r = float(rec.get('flow_ratio') or 1.0)
                for layer, (lz, fan, f_dot) in enumerate(((0.20, 0, 500),
                                                          (0.40, 200, 600))):
                    e_mm = _line_e_per_mm(0.46, 0.20,
                                          flow_r * (1.05 if layer == 0 else 1.0))
                    if fan:
                        self.gcode.run_script_from_command("M106 S%d" % fan)
                    for (dx, dy) in (dot1, dot2):
                        cmds = [
                            "G90", "M83",
                            "G1 Z%.2f F1500" % (lz + 2.5),
                            "G1 X%.3f Y%.3f F12000" % (dx + 0.72, dy),
                            "G1 Z%.2f F900" % lz,
                            "G1 E0.6 F2400",
                        ]
                        prev = (dx + 0.72, dy)
                        for rad in (0.72, 0.34):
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

    def cmd_PA_CAL(self, gcmd):
        self._require_not_printing('NOZZLE_CAM_PA_CAL')
        self._ensure_output_dir()
        slot, rec = self._resolve_slot(gcmd)
        mode = gcmd.get('MODE', 'nested').strip().lower()
        if mode not in ('nested', 'chevron'):
            raise gcmd.error("MODE must be 'nested' or 'chevron'")
        temp = gcmd.get_float('TEMP', rec.get('nozzle_temp') or 220.0)
        bed = gcmd.get_float('BED', rec.get('bed_temp') or 60.0)
        flow = float(rec.get('flow_ratio') or 1.0)
        count = gcmd.get_int('COUNT', 7, minval=3, maxval=11)
        step = gcmd.get_float('STEP', 0.015, above=0.001, maxval=0.05)
        centre_pa = float(rec.get('pressure_advance') or 0.044)
        default_start = max(0.0, round(centre_pa - step * (count // 2), 4))
        start = gcmd.get_float('START', default_start, minval=0.0)
        slow_speed = gcmd.get_float('SLOW_SPEED', 20.0, above=5.0, maxval=80.0)
        default_speed = 95.0 if mode == 'nested' else 120.0
        speed = gcmd.get_float('SPEED', default_speed, above=30.0, maxval=400.0)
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

        pas = [round(start + i * step, 4) for i in range(count)]

        if mode == 'nested':
            # Single-layer closely nested zero-retract speed-change hairpin zigzag
            # (slow -> FAST -> slow along +X at y-dy/2 and return -X at y+dy/2 for each PA).
            # Matched counter-propagating pairs cancel LED illumination gradients, bed tilt,
            # and flow bias identically while printing all PA steps in ~18 s on a ~33x44 mm patch.
            pair_dy = 2.6
            pitch_y = 6.2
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
                self._prepare_print_surface(bed, temp, mesh_area=mesh_box)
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
                    # Firm flat first-layer squish (Z=0.19 mm with 0.48x0.20 mm bead over
                    # fresh 3x3 local mesh) avoids both under-squish stretching and excess
                    # 1/h^3 backpressure inflation.
                    lz = 0.19
                    e_mm = _line_e_per_mm(0.48, 0.20, max(flow, 1.00))
                    f_slow = int(slow_speed * 60.0)
                    f_fast = int(speed * 60.0)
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
                        # 3-pass continuous prime fully pressurizes the hotend after wiping
                        # before entering PA[0] with zero retraction.
                        "G1 X%.3f Y%.3f E%.5f F1200"
                        % (x_r, y_p1, (2.0 * half_total) * e_mm * 1.25),
                        "G1 X%.3f Y%.3f E%.5f F1200"
                        % (x_r, y_p2, 2.0 * e_mm * 1.15),
                        "G1 X%.3f Y%.3f E%.5f F1200"
                        % (x_l, y_p2, (2.0 * half_total) * e_mm * 1.15),
                        "G1 X%.3f Y%.3f E%.5f F1200"
                        % (x_l, y_p3, 2.0 * e_mm * 1.10),
                        "G1 X%.3f Y%.3f E%.5f F1200"
                        % (x_r, y_p3, (2.0 * half_total) * e_mm * 1.10),
                        "G1 X%.3f Y%.3f E%.5f F1200"
                        % (x_r, y_p3 + 2.0, 2.0 * e_mm * 1.05),
                        "G1 X%.3f Y%.3f E%.5f F1200"
                        % (x_l, y_p3 + 2.0, (2.0 * half_total) * e_mm * 1.05),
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
                    self._prime_line(x0 - 15.0, prime_y, length=28.0, flow=flow)

                    # Print 3 continuous stacked layers in ONE unbroken boustrophedon path
                    # (UP on L1 & L3, DOWN on L2) with ZERO inter-chevron retractions.
                    y_bot = y0 - dxy
                    y_top = apexes[-1][1] + dxy
                    x_lead = max(self.bed_min_x + 5.0, x0 - 14.0)
                    lead_len = abs(x0 - x_lead)
                    e_l1 = _line_e_per_mm(0.52, 0.20, flow * 1.08)
                    cmds = [
                        "G90", "M83",
                        "SET_PRESSURE_ADVANCE ADVANCE=%.4f SMOOTH_TIME=%.3f"
                        % (pas[0], smooth_time),
                        "G1 Z2.5 F1500",
                        "G1 X%.3f Y%.3f F12000" % (x_lead, y_bot),
                        "G1 Z0.20 F900",
                        "G1 E0.6 F2400",
                        "G1 X%.3f Y%.3f E%.5f F1500" % (x0, y_bot, lead_len * e_l1),
                    ]
                    self.gcode.run_script_from_command('\n'.join(cmds))

                    layers = (
                        (0.20, 0, min(speed, 45.0), 0.52, flow * 1.08, False),
                        (0.40, 200, speed, 0.46, flow, True),
                        (0.60, 220, speed, 0.46, flow, False),
                    )
                    for layer_idx, (lz, fan, l_speed, l_w, l_flow, reverse) in enumerate(layers):
                        e_mm = _line_e_per_mm(l_w, 0.20, l_flow)
                        f_print = int(l_speed * 60.0)
                        l_cmds = ["G90", "M83"]
                        if layer_idx > 0:
                            l_cmds.append("G1 Z%.2f F900" % lz)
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
                    e_exit = _line_e_per_mm(0.46, 0.20, flow)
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
        self.last_pa = res

        lines = [
            "Nozzle cam PA calibration (%s, mode=%s): ok=%s best_pa=%.4f "
            "(zero=%s min=%s conf=%.2f corr=%.2f)"
            % (slot, mode, res.get('ok'), res.get('best_pa', 0.0),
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

        flows = [round(base + (i - count // 2) * step, 4) for i in range(count)]
        pitch_mm = 2.0
        target_w = 0.45
        line_spacing = 0.40
        station_pitch_y = 22.0
        stations = [(x0, y0 + i * station_pitch_y) for i in range(count)]
        if stations[-1][1] + 10.0 > self.bed_max_y - 5.0:
            raise gcmd.error("Flow test strip exceeds bed Y range; lower Y or COUNT")

        samples = []
        try:
            self._ensure_homed_and_mesh(skip_z_tilt=do_print)
            if do_print:
                self._require_filament('NOZZLE_CAM_FLOW_CAL')
                comp = self._first_layer_z_comp(temp, rec.get('type', ''))
                flow_box = (x0 - 10.0, y0 - 10.0,
                            x0 + 10.0, stations[-1][1] + 10.0)
                self._prepare_print_surface(bed, temp, mesh_area=flow_box)
                self.gcode.run_script_from_command(
                    "SET_GCODE_OFFSET Z=%.4f\nM106 S0\n" % (-comp))
                prime_y = max(self.bed_min_y + 5.0, y0 - 18.0)
                self._prime_line(x0 - 10.0, prime_y, length=28.0, flow=base)

                if mode == 'lines':
                    # 2-layer continuous serpentine of 4 isolated vertical lines (15 mm long,
                    # 2.0 mm pitch) per station: ZERO retracts inside a station eliminates
                    # start blobs and heatbreak starvation, and the top/bottom U-turns at
                    # sy +/- 7.5 mm sit cleanly outside flow.rs's central 50% ROI (+/- 6 mm).
                    line_len = 15.0
                    for layer, (lz, fan, f_line) in enumerate((
                            (0.20, 0, 1800), (0.40, 200, 2400))):
                        if fan:
                            self.gcode.run_script_from_command("M106 S%d" % fan)
                        for flow_val, (sx, sy) in zip(flows, stations):
                            e_mm = _line_e_per_mm(target_w, 0.20, flow_val)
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
                    # 2-layer 15x12 mm solid raster patch per station (L1=base, L2=flow_val),
                    # sized to completely cover the central 40% ROI (~12.8x9.6 mm at Z=12 mm).
                    size_x = 15.0
                    size_y = 12.0
                    n_pass = int(size_x / line_spacing)
                    for flow_val, (sx, sy) in zip(flows, stations):
                        for layer in (0, 1):
                            lz = 0.20 if layer == 0 else 0.40
                            e_mm = _line_e_per_mm(
                                0.42, 0.20, base if layer == 0 else flow_val)
                            cmds = ["G90", "M83"]
                            if layer == 1:
                                cmds.append("M106 S200")
                            x_start = sx - 0.5 * size_x
                            y_lo = sy - 0.5 * size_y
                            y_hi = sy + 0.5 * size_y
                            cmds += [
                                "G1 Z%.2f F1500" % (lz + 2.0),
                                "G1 X%.3f Y%.3f F12000" % (x_start, y_lo),
                                "G1 Z%.2f F900" % lz,
                                "G1 E0.6 F2400",
                            ]
                            for p_idx in range(n_pass):
                                px = x_start + p_idx * line_spacing
                                if p_idx % 2 == 0:
                                    if p_idx > 0:
                                        cmds.append("G1 X%.3f Y%.3f E%.5f F2400"
                                                    % (px, y_lo, line_spacing * e_mm))
                                    cmds.append("G1 X%.3f Y%.3f E%.5f F2400"
                                                % (px, y_hi, size_y * e_mm))
                                else:
                                    cmds.append("G1 X%.3f Y%.3f E%.5f F2400"
                                                % (px, y_hi, line_spacing * e_mm))
                                    cmds.append("G1 X%.3f Y%.3f E%.5f F2400"
                                                % (px, y_lo, size_y * e_mm))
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
