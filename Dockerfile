# DeltaZ (IROS 2022) - headless check of the robot's software: Arduino firmware build,
# firmware kinematics on the host, MATLAB GUI kinematics in GNU Octave, and the Python
# control script driven through a loopback serial port (no robot needed).
#
# Build:   docker build -t deltaz .
# Run:     docker run --rm deltaz                 # prints "[demo] RESULT: PASS|FAIL"
#          docker run --rm -e DELTAZ_OUT=/out -v "$PWD/out":/out deltaz   # keep the CSV files
# Shell:   docker run --rm -it deltaz bash
#
# With a real DeltaZ on /dev/ttyUSB0 the firmware can be flashed from the image:
#          docker run --rm -it --device /dev/ttyUSB0 --group-add dialout deltaz \
#              arduino-cli upload -p /dev/ttyUSB0 --fqbn arduino:avr:uno --input-dir <build dir> ...
FROM ubuntu:22.04

ARG ARDUINO_CLI_VERSION=1.1.1
ARG AVR_CORE_VERSION=1.8.6
ARG SERVO_LIB_VERSION=1.2.2

ENV DEBIAN_FRONTEND=noninteractive \
    ARDUINO_DIRECTORIES_DATA=/opt/arduino/data \
    ARDUINO_DIRECTORIES_DOWNLOADS=/opt/arduino/staging \
    ARDUINO_DIRECTORIES_USER=/opt/arduino/user \
    PYTHONDONTWRITEBYTECODE=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates curl g++ octave python3 python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# arduino-cli + AVR core + Servo library (open-source toolchain, no account needed)
RUN curl -fsSL "https://downloads.arduino.cc/arduino-cli/arduino-cli_${ARDUINO_CLI_VERSION}_Linux_64bit.tar.gz" \
        | tar -xz -C /usr/local/bin arduino-cli \
    && arduino-cli core update-index \
    && arduino-cli core install "arduino:avr@${AVR_CORE_VERSION}" \
    && arduino-cli lib install "Servo@${SERVO_LIB_VERSION}" \
    && rm -rf /opt/arduino/staging \
    && chmod -R a+rX /opt/arduino

COPY . /deltaz
WORKDIR /deltaz

# Firmware Delta class compiled for the host against small Arduino/Servo stubs
RUN mkdir -p /opt/deltaz \
    && cp -r docker/fake_serial /opt/deltaz/ \
    && g++ -O2 -Wall -std=c++17 -I docker/stubs -I Arduino/DeltaZ_communication \
        Arduino/DeltaZ_communication/DeltaRobot.cpp docker/demo/kinematics_host.cpp \
        -o /usr/local/bin/deltaz_kinematics_host

RUN useradd -m -u 1000 deltaz
USER deltaz
CMD ["python3", "/deltaz/docker/demo/run_demo.py"]
