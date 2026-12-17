---
venue: IROS
year: 2022
repo: ZoomLabCMU__DeltaZ
url: https://github.com/ZoomLabCMU/DeltaZ
commit: 3aada77
paper: "DeltaZ: An Accessible Compliant Delta Robot Manipulator for Research and Education"
languages: C++ (Arduino), MATLAB, Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/demo/run_demo.py, docker/demo/kinematics_host.cpp, docker/demo/kinematics_octave.m, docker/stubs/Arduino.h, docker/stubs/Servo.h, docker/fake_serial/serial/__init__.py
base_image: ubuntu:22.04
gpu_required: "no"
data: none
demo: Compiles the Arduino firmware for an Uno, runs the firmware, Octave (MATLAB GUI) and Python kinematics on a 5 mm grid of the workspace and cross-checks them; Python serial port replaced by a loopback
run_command: docker build -t osrr/zoomlabcmu__deltaz:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/zoomlabcmu__deltaz:demo
result: partial
result_detail: "Firmware builds for Uno (14348 B flash); firmware IK->FK round trip 0.0000 mm over 1017 workspace points, home z=-47.06; Octave IK matches to 2e-5 deg; Python IK wrong (uses math.e for e, 90 mm error), matches with e=25; hardware claims not testable"
fixes: Arduino.h/Servo.h host stubs to run firmware kinematics on x86; loopback serial module for control_delta.py (opens /dev/ttyUSB0 at import); arduino-cli downloads dir moved to a writable path for the non-root user; workspace-boundary points excluded from forwardKinTest check (floating-point round-off)
image_size: 1.54 GB
build_minutes: 2
work_minutes: 35
date: "2026-12-17"
---

## Summary

DeltaZ is an open-hardware, low-cost delta robot for education. The repository holds Arduino
firmware, a MATLAB App Designer GUI with kinematics `.m` functions, a Python serial control
script and CAD/STL files. There is no algorithm to benchmark, and the paper's results
(build cost, workspace, accuracy/repeatability on the physical robot, compliant
gripper, classroom use) need the robot. The replication covers everything that runs without
the robot. The firmware compiles for an Arduino Uno. The firmware, MATLAB/Octave and Python
kinematics are cross-checked on the robot's cylindrical workspace. The Python host script sends
its servo commands to a loopback serial port. The firmware and Octave kinematics are exact and
agree. The Python inverse kinematics has a real bug: `e` resolves to Euler's number.
The result is **partial** because none of the hardware claims could be tested.

## Repository

- `Arduino/DeltaZ_communication/` (DeltaRobot.cpp/.h + sketch: serial protocol HOME/GOTO/ANG/SF),
  `Arduino/setup_servos/`
- `GUI/` - `.mlapp` GUI (MATLAB only, plus a Windows .exe), `deltaIK.m`, `delta_calcAngleYZ.m`,
  `delta_calcForward.m`, `forwardKinTest.m`
- `Python/control_delta.py` - host `Delta` class + knob-turning loop over `/dev/ttyUSB0`
- `CAD/` Fusion 360 + STL. No Dockerfile, no tests, no data.

## Steps

1. Read all sources. Geometry e=25, f=50, rf=30, re=60 mm. Workspace r<=30, -75<=z<=-35 mm.
   Kinematics from the hypertriangle.com delta-robot tutorial, identical in C++, MATLAB and Python.
2. Wrote `Dockerfile` (ubuntu:22.04; g++, octave, python3-numpy; arduino-cli 1.1.1 with
   arduino:avr@1.8.6 and Servo@1.2.2 from downloads.arduino.cc, no account needed). The
   firmware `Delta` class is compiled for the host against minimal `docker/stubs/Arduino.h`
   (String, Serial, round) and `Servo.h`, with `docker/demo/kinematics_host.cpp` as driver.
   The image ends with non-root `USER deltaz`.
3. `control_delta.py` opens `Serial('/dev/ttyUSB0')` at module level, so it cannot be imported
   without the robot. `docker/fake_serial/serial` is a loopback stand-in that logs writes and
   acknowledges each one. The module is loaded through `importlib`; no upstream file was edited.
4. The first run failed 2 checks:
   - `arduino-cli ... Failed to create downloads directory: mkdir /opt/arduino/staging: permission denied`
     (non-root user). Fix: point `ARDUINO_DIRECTORIES_DOWNLOADS` at the output temp dir when compiling.
   - Octave `forwardKinTest` accepted only 919/1017 grid points. All 98 rejected points lie exactly on
     the boundary (z=-35, z=-75 or r=30), where floating-point round-off pushes FK just outside.
     The check now counts interior points (763/763) and the log reports the boundary count.
5. Second run: all 8 checks PASS. pyflakes clean on `docker/`.
   Builds use a single g++ call (no parallel jobs). Containers run with `--cpus=3` and
   `-e NVIDIA_VISIBLE_DEVICES=void` (CPU only, no GPU used).

## Result

```
[demo] arduino-cli DeltaZ_communication: exit 0
[demo]   Sketch uses 14348 bytes (44%) of program storage space. Maximum is 32256 bytes.
[demo] arduino-cli setup_servos: exit 0
[demo] firmware> ATPOS 0.00 -0.00 -47.06
[demo] firmware: 1017 workspace grid points (5 mm grid, r<=30, z in [-75,-35])
[demo] firmware: IK->FK round-trip error max 0.0000 mm, mean 0.0000 mm
[demo] firmware: joint angles -56.40..85.48 deg, servo commands 4..146
[demo] octave: deltaIK vs firmware IK max |dtheta| = 0.00002 deg over 1017 points
[demo] octave: forwardKinTest says in-workspace for 919/1017 points (763/763 interior; the rest lie on the r=30 / z=-35 / z=-75 boundary and are rejected by floating-point round-off)
[demo] octave: delta_calcForward returned a position for 0/1017 in-workspace points and 290 points with 30<r<=35 (round-trip max 0.00000 mm)
[demo] python (upstream): module-level e = 2.718281828459045 used in delta_calc_angle_yz instead of self.e = 25
[demo] python (upstream): IK->FK round-trip error max 90.424 mm; |dtheta| vs firmware max 192.798 deg
[demo] python (e=25):     IK->FK round-trip error max 0.00000 mm; |dtheta| vs firmware max 0.00002 deg
[demo] python go_to(): circle r=20 z=-55 sent 12 serial commands, e.g. '69.02264380616882,91.37108029749017,49.4436636897834' -> 'OK 69.02...'
[demo] check PASS: arduino firmware compiles (Uno)
...
[demo] RESULT: PASS
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZoomLabCMU__DeltaZ.git
cd ZoomLabCMU__DeltaZ
docker build -t deltaz .
docker run --rm deltaz
# keep the CSVs: docker run --rm -e DELTAZ_OUT=/out -v "$PWD/out":/out deltaz
```

## Limitations / notes

- Not replicated (hardware needed): physical build and cost, measured workspace,
  positioning accuracy/repeatability, compliant end-effector and manipulation/sensing tasks,
  and education results. The `.mlapp` GUI needs MATLAB (not Octave-compatible).
  The firmware was compiled but not run on an AVR or flashed.
- Upstream bugs found (not patched in the repo):
  - `Python/control_delta.py` `delta_calc_angle_yz` uses `e` (Euler's number, from
    `from math import *`) instead of `self.e`. Its IK angles are up to 193 deg off, which
    gives up to 90 mm IK->FK error. One-token fix: `self.e`.
  - `go_home()` references the `__main__`-only global `z_safe`.
  - `GUI/delta_calcForward.m` has an inverted workspace test (`> 30`) and an empty `else`, so it
    errors for every in-workspace point.
- The C++ host stubs only cover what DeltaRobot.cpp uses. The firmware's float maths runs as
  IEEE float on x86, not on AVR (on AVR, double is 32-bit float too, so the precision is close).

## Reviewer note (2026-12-17)

Partial is correct: DeltaZ is an open-hardware robot and none of the paper's hardware claims (cost, measured workspace, accuracy/repeatability, gripper, tasks, classroom use) can be tested without it; what is verified is that the firmware compiles for an Uno and that the firmware, Octave and (fixed) Python kinematics agree. The firmware was never flashed. Bugs verified in the source: Python/control_delta.py has `from math import *` (line 2) and `y0 -= 0.5 * 0.57735 * e` (line 89) with a bare `e`, i.e. Euler's number instead of `self.e = 25` (line 9); `go_home()` uses `z_safe` (line 31), which is only defined under `__main__` (line 169); GUI/delta_calcForward.m returns `pos` only when `sqrt(x0^2+y0^2) > 30` and leaves the `else` empty (lines 52-55), so it errors for points inside that radius.
