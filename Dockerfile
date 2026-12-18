# Stage 1: build ArduCopter SITL from the official ArduPilot source
FROM ubuntu:24.04 AS builder

# Tools needed to build ArduPilot
RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates git g++ make python3 python3-venv \
    && rm -rf /var/lib/apt/lists/*

# Python packages the ArduPilot build needs
RUN python3 -m venv /opt/venv \
    && /opt/venv/bin/pip install --no-cache-dir empy==3.3.4 pexpect
ENV PATH="/opt/venv/bin:$PATH"

# ArduPilot release to build
ARG ARDUPILOT_TAG=Copter-4.7.3

# Download the source code and only the submodules the SITL build needs
RUN git clone --depth 1 --branch ${ARDUPILOT_TAG} https://github.com/ArduPilot/ardupilot.git /ardupilot \
    && cd /ardupilot \
    && git submodule update --init --depth 1 \
        modules/waf modules/mavlink modules/littlefs modules/lwip \
        modules/DroneCAN/DSDL modules/DroneCAN/dronecan_dsdlc \
        modules/DroneCAN/libcanard modules/DroneCAN/pydronecan

# Build the Copter simulator
WORKDIR /ardupilot
RUN ./waf configure --board sitl && ./waf copter

# Stage 2: small final image with only the simulator
FROM ubuntu:24.04

# Copy the simulator and its default parameters from stage 1
COPY --from=builder /ardupilot/build/sitl/bin/arducopter /sitl/arducopter
COPY --from=builder /ardupilot/Tools/autotest/default_params/copter.parm /sitl/copter.parm

# Folder where the simulator keeps its files
WORKDIR /sitl

# MAVLink TCP port our tests connect to
EXPOSE 5760

# Start a quadcopter simulator in real time
CMD ["/sitl/arducopter", "--model", "+", "--speedup", "1", "--defaults", "/sitl/copter.parm", "-I0"]