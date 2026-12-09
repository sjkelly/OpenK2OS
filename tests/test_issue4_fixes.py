"""Regression tests for mesh retry at probing temperature, nozzle cool-wipe,
and K2OS nginx /webcam/ reverse-proxy routing to k2cam."""
import pathlib
import re
import unittest

ROOT = pathlib.Path(__file__).parents[1]


def macro(cfg, name):
    text = (ROOT / "config" / cfg).read_text()
    m = re.search(r"^\[gcode_macro %s\]\n(.*?)^\[" % name, text, re.S | re.M)
    return m.group(1)


class CoolWipe(unittest.TestCase):
    def test_retract_needs_a_hot_nozzle(self):
        for cfg in ("mainline_stage2.cfg", "mainline_stage2_k2plus.cfg"):
            body = macro(cfg, "_COOL_WIPE")
            self.assertRegex(
                body, r"if printer\.extruder\.can_extrude %\}\n\s+G1 E-3 ")


class MeshAttempt(unittest.TestCase):
    def test_waits_after_the_mesh_and_the_check(self):
        for cfg in ("mainline_stage2.cfg", "mainline_stage2_k2plus.cfg"):
            body = macro(cfg, "_MESH_ATTEMPT")
            for cmd in ("BED_MESH_CALIBRATE", "BED_MESH_CHECK"):
                self.assertRegex(
                    body, cmd + r" [^\n]*\n(\s*#[^\n]*\n)*\s+M400\n")


class NozzleScrub(unittest.TestCase):
    def test_stays_down_until_cool_then_lifts(self):
        for cfg in ("mainline_stage2.cfg", "mainline_stage2_k2plus.cfg"):
            body = macro(cfg, "_NOZZLE_CLEAR_SCRUB")
            self.assertRegex(
                body, r"M400\n\s+M109 S\{cool\}\n\s+M106 S0\n[^\n]*\n"
                      r"\s+G1 Z5 F300\n")

    def test_print_start_scrubs_hot_and_presses_deeper(self):
        for cfg in ("mainline_stage2.cfg", "mainline_stage2_k2plus.cfg"):
            text = (ROOT / "config" / cfg).read_text()
            self.assertNotIn("NOZZLE_CLEAR HOT=140", text)
            self.assertIn("PRESS={params.PRESS|default(0.32)}", text)
            self.assertNotIn("variable_scrub_strip: False", text)


class CamRoute(unittest.TestCase):
    def test_nginx_proxies_webcam_to_k2cam_and_drops_go2rtc(self):
        nginx_conf = ROOT / "os" / "etc" / "nginx.conf"
        if not nginx_conf.is_file():
            self.skipTest("os/etc/nginx.conf not present")
        text = nginx_conf.read_text()
        self.assertNotIn("location /cam/", text)
        self.assertNotIn("127.0.0.1:1984", text)
        self.assertIn("root /opt/k2-openklipper/mainsail;", text)
        self.assertIn("proxy_pass http://k2cam_whep/;", text)
        self.assertIn("server 127.0.0.1:8080;", text)


if __name__ == "__main__":
    unittest.main()
