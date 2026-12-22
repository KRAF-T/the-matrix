# syntax=docker/dockerfile:1.7
# Headless batch image for the Eurobot match simulator (SIMULATION-BATCH-SCALE-001).
#
#   CPU only (default): Xvfb + Mesa llvmpipe renders the camera SubViewports in software.
#   GPU:                see docs/SIMULATION-BATCH-SCALE.md ("GPU"): same image, RENDER_MODE=display with a
#                       GPU-backed X display. That path has not been exercised on real hardware yet.
#
# Build (the Godot archive is checked against a SHA-512 you supply; the build fails without it):
#   docker build -f docker/Dockerfile \
#     --build-arg GODOT_SHA512_AMD64=<sha512 of Godot_v4.7.1-stable_linux.x86_64.zip> \
#     --build-arg GODOT_SHA512_ARM64=<sha512 of Godot_v4.7.1-stable_linux.arm64.zip> \
#     -t eurobot-sim-batch .
# The hashes are listed in SHA512-SUMS.txt of the Godot release; pin them in docker/godot.sha512 once verified.
ARG BASE_IMAGE=ubuntu:24.04
FROM ${BASE_IMAGE}

ARG GODOT_VERSION=4.7.1
ARG GODOT_SHA512_AMD64=
ARG GODOT_SHA512_ARM64=
ARG TARGETARCH
ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates curl unzip python3 python3-venv python3-pip \
        xvfb xauth libgl1 libglx-mesa0 libgl1-mesa-dri libegl1 libegl-mesa0 mesa-utils \
        libx11-6 libxcursor1 libxinerama1 libxi6 libxrandr2 libxext6 libxkbcommon0 libfontconfig1 \
        libasound2t64 libpulse0 libdbus-1-3 libudev1 tini procps \
    && rm -rf /var/lib/apt/lists/*

RUN set -eux; \
    case "${TARGETARCH:-amd64}" in \
      amd64) arch=x86_64; sum="${GODOT_SHA512_AMD64}";; \
      arm64) arch=arm64;  sum="${GODOT_SHA512_ARM64}";; \
      *) echo "unsupported architecture ${TARGETARCH}" >&2; exit 1;; \
    esac; \
    test -n "$sum" || { echo "GODOT_SHA512_* build argument is required" >&2; exit 1; }; \
    file="Godot_v${GODOT_VERSION}-stable_linux.${arch}.zip"; \
    curl -fsSL -o "/tmp/${file}" "https://github.com/godotengine/godot/releases/download/${GODOT_VERSION}-stable/${file}"; \
    echo "${sum}  /tmp/${file}" | sha512sum -c -; \
    unzip -q "/tmp/${file}" -d /opt/godot; \
    ln -s "/opt/godot/Godot_v${GODOT_VERSION}-stable_linux.${arch}" /usr/local/bin/godot; \
    rm "/tmp/${file}"; \
    godot --version

WORKDIR /opt/eurobot-sim
COPY docker/requirements.lock /tmp/requirements.lock
RUN python3 -m venv .venv && .venv/bin/pip install --no-cache-dir -r /tmp/requirements.lock

COPY . /opt/eurobot-sim
# Import the project once so that no run ever has to (and every run starts from the same imported cache).
# Godot exits 0 even when a script does not parse (a file missing from the build context): check the log, then
# load the main scene's script for real.
RUN godot --headless --path . --editor --import --quit >/tmp/import.log 2>&1 || { cat /tmp/import.log; exit 1; }
RUN timeout 120 godot --headless --path . --quit-after 5 >>/tmp/import.log 2>&1; \
    ! grep -E "SCRIPT ERROR|Parse Error|Failed to load script" /tmp/import.log

COPY docker/entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh && useradd -m -u 10001 sim && mkdir -p /runs && chown -R sim /opt/eurobot-sim /runs
USER sim
# Results go to a volume: docker run -v "$PWD/runs:/runs" ...
VOLUME ["/runs"]
ENTRYPOINT ["/usr/bin/tini", "--", "/usr/local/bin/entrypoint.sh"]
CMD ["--help"]
