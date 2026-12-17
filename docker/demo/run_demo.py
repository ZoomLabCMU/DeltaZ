"""DeltaZ headless demo: cross-checks every kinematics implementation in the repo.

1. Arduino firmware (Arduino/DeltaZ_communication, Arduino/setup_servos) is compiled
   for an Arduino Uno with arduino-cli.
2. The firmware's Delta class (DeltaRobot.cpp, float maths) is built for the host and
   runs an inverse -> forward kinematics round trip on a grid over the paper's
   cylindrical workspace (r <= 30 mm, -75 <= z <= -35 mm).
3. The MATLAB GUI kinematics (GUI/*.m) run in GNU Octave on the same grid.
4. Python/control_delta.py is imported with a loopback serial port and its
   inverse/forward kinematics and go_to() command path are run on the same grid.

Prints "[demo] RESULT: PASS" when the firmware and Octave kinematics are
self-consistent and agree. Output files go to $DELTAZ_OUT (default: a temp dir).
"""

import csv
import importlib.util
import math
import os
import subprocess
import sys
import tempfile

REPO = os.environ.get("DELTAZ_REPO", "/deltaz")
HOST_BIN = os.environ.get("DELTAZ_HOST_BIN", "/usr/local/bin/deltaz_kinematics_host")
FQBN = os.environ.get("DELTAZ_FQBN", "arduino:avr:uno")
TOL_MM = 0.05
TOL_DEG = 0.01


def log(msg):
    print(f"[demo] {msg}", flush=True)


def compile_firmware(out_dir):
    ok = True
    for sketch in ("DeltaZ_communication", "setup_servos"):
        build = os.path.join(out_dir, "build_" + sketch)
        res = subprocess.run(
            ["arduino-cli", "compile", "--fqbn", FQBN, "--build-path", build,
             os.path.join(REPO, "Arduino", sketch)],
            capture_output=True, text=True, check=False,
            env=dict(os.environ, ARDUINO_DIRECTORIES_DOWNLOADS=os.path.join(out_dir, "arduino_staging")))
        lines = [ln for ln in res.stdout.splitlines() if "bytes" in ln]
        log(f"arduino-cli {sketch}: exit {res.returncode}")
        for ln in lines:
            log("  " + ln.strip())
        if res.returncode != 0:
            print(res.stdout[-2000:], res.stderr[-2000:])
            ok = False
    return ok


def run_firmware_host(out_dir):
    res = subprocess.run([HOST_BIN], capture_output=True, text=True, check=True)
    path = os.path.join(out_dir, "firmware_kinematics.csv")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(res.stdout)
    comments = [ln for ln in res.stdout.splitlines() if not ln[:1].isdigit() and not ln.startswith(("-", "x,"))]
    for ln in comments:
        log("firmware> " + ln)
    rows = list(csv.DictReader(ln for ln in res.stdout.splitlines() if not ln.startswith("#")
                               and not ln.startswith("AT")))
    return rows, comments


def run_octave(out_dir):
    path = os.path.join(out_dir, "octave_kinematics.csv")
    subprocess.run(["octave", "--no-gui", "-q", os.path.join(os.path.dirname(__file__), "kinematics_octave.m"),
                    os.path.join(REPO, "GUI"), path], check=True)
    with open(path, encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def load_control_delta():
    sys.path.insert(0, os.environ.get("DELTAZ_FAKE_SERIAL", "/opt/deltaz/fake_serial"))
    import serial  # the loopback stand-in, not pyserial
    spec = importlib.util.spec_from_file_location("control_delta", os.path.join(REPO, "Python", "control_delta.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod, serial


def python_round_trip(mod, points):
    errs, angles = [], {}
    robot = mod.Delta()
    for (x, y, z) in points:
        robot.x0, robot.y0, robot.z0 = float(x), float(y), float(z)
        robot.delta_calc_inverse()
        t = (robot.t1, robot.t2, robot.t3)
        angles[(x, y, z)] = t
        if robot.delta_calc_forward(*t) == 0:
            errs.append(math.dist((robot.x0, robot.y0, robot.z0), (x, y, z)))
        else:
            errs.append(float("inf"))
    return errs, angles


def main():
    out_dir = os.environ.get("DELTAZ_OUT") or tempfile.mkdtemp(prefix="deltaz_demo_")
    os.makedirs(out_dir, exist_ok=True)
    log(f"outputs in {out_dir}")
    checks = {}

    # 1. firmware build
    checks["arduino firmware compiles (Uno)"] = compile_firmware(out_dir)

    # 2. firmware kinematics on host
    fw_rows, fw_comments = run_firmware_host(out_dir)
    home = [ln for ln in fw_comments if ln.startswith("ATPOS")]
    home_z = float(home[0].split()[3]) if home else float("nan")
    fw = {}
    for r in fw_rows:
        key = (int(r["x"]), int(r["y"]), int(r["z"]))
        fw[key] = r
    fw_err = [math.dist((float(r["fx"]), float(r["fy"]), float(r["fz"])), k) for k, r in fw.items()]
    t_all = [float(r[c]) for r in fw.values() for c in ("t1", "t2", "t3")]
    s_all = [int(r[c]) for r in fw.values() for c in ("s1", "s2", "s3")]
    log(f"firmware: {len(fw)} workspace grid points (5 mm grid, r<=30, z in [-75,-35])")
    log(f"firmware: IK->FK round-trip error max {max(fw_err):.4f} mm, mean {sum(fw_err)/len(fw_err):.4f} mm")
    log(f"firmware: joint angles {min(t_all):.2f}..{max(t_all):.2f} deg, servo commands {min(s_all)}..{max(s_all)}")
    log(f"firmware: goHome() FK z = {home_z:.2f} mm (source comment says -47.06)")
    checks["firmware IK->FK round trip < 0.05 mm"] = max(fw_err) < TOL_MM
    checks["firmware servo commands within 0..180"] = 0 <= min(s_all) and max(s_all) <= 180
    checks["firmware home z = -47.06 mm"] = abs(home_z + 47.06) < 0.01

    # 3. Octave (MATLAB GUI code)
    oc = run_octave(out_dir)
    oc_in = [r for r in oc if (int(r["x"]), int(r["y"]), int(r["z"])) in fw]
    d_ang = [max(abs(float(r[c]) - float(fw[(int(r["x"]), int(r["y"]), int(r["z"]))][c])) for c in ("t1", "t2", "t3"))
             for r in oc_in]
    inws_ok = sum(int(r["inws"]) for r in oc_in)
    interior = [r for r in oc_in if math.hypot(int(r["x"]), int(r["y"])) < 30 and -75 < int(r["z"]) < -35]
    inws_int = sum(int(r["inws"]) for r in interior)
    fk_in = sum(int(r["fk_ok"]) for r in oc_in)
    oc_out = [r for r in oc if (int(r["x"]), int(r["y"]), int(r["z"])) not in fw and int(r["fk_ok"])]
    out_err = [math.dist((float(r["fx"]), float(r["fy"]), float(r["fz"])), (int(r["x"]), int(r["y"]), int(r["z"])))
               for r in oc_out]
    log(f"octave: deltaIK vs firmware IK max |dtheta| = {max(d_ang):.5f} deg over {len(oc_in)} points")
    log(f"octave: forwardKinTest says in-workspace for {inws_ok}/{len(oc_in)} points "
        f"({inws_int}/{len(interior)} interior; the rest lie on the r=30 / z=-35 / z=-75 boundary "
        "and are rejected by floating-point round-off)")
    log(f"octave: delta_calcForward returned a position for {fk_in}/{len(oc_in)} in-workspace points "
        f"and {len(oc_out)} points with 30<r<=35 (round-trip max {max(out_err) if out_err else float('nan'):.5f} mm)")
    checks["octave IK matches firmware < 0.01 deg"] = max(d_ang) < TOL_DEG
    checks["octave forwardKinTest accepts all interior workspace points"] = inws_int == len(interior)

    # 4. Python/control_delta.py
    mod, fake = load_control_delta()
    pts = sorted(fw)
    up_err, up_ang = python_round_trip(mod, pts)
    up_dang = max(max(abs(a - float(fw[p][c])) for a, c in zip(up_ang[p], ("t1", "t2", "t3"))) for p in pts)
    log(f"python (upstream): module-level e = {mod.e!r} used in delta_calc_angle_yz instead of self.e = 25")
    log(f"python (upstream): IK->FK round-trip error max {max(up_err):.3f} mm; |dtheta| vs firmware max {up_dang:.3f} deg")
    mod.e = 25  # what the code intends (self.e); patched in the loaded module only
    fx_err, fx_ang = python_round_trip(mod, pts)
    fx_dang = max(max(abs(a - float(fw[p][c])) for a, c in zip(fx_ang[p], ("t1", "t2", "t3"))) for p in pts)
    log(f"python (e=25):     IK->FK round-trip error max {max(fx_err):.5f} mm; |dtheta| vs firmware max {fx_dang:.5f} deg")
    robot = mod.Delta()
    n0 = len(fake.SENT)
    replies = [robot.go_to(20 * math.cos(k * math.pi / 6), 20 * math.sin(k * math.pi / 6), -55) for k in range(12)]
    log(f"python go_to(): circle r=20 z=-55 sent {len(fake.SENT) - n0} serial commands, e.g. {fake.SENT[n0]!r} -> {replies[0]!r}")
    checks["python IK (with e=25) matches firmware < 0.01 deg"] = fx_dang < TOL_DEG
    checks["python go_to() emits 12 servo commands"] = len(fake.SENT) - n0 == 12

    with open(os.path.join(out_dir, "summary.txt"), "w", encoding="utf-8") as fh:
        for name, ok in checks.items():
            fh.write(f"{'PASS' if ok else 'FAIL'} {name}\n")
    for name, ok in checks.items():
        log(f"check {'PASS' if ok else 'FAIL'}: {name}")
    log("RESULT: " + ("PASS" if all(checks.values()) else "FAIL"))
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
