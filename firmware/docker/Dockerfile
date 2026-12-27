# ESP32 toolchain (PlatformIO), entirely in Docker.
# The PlatformIO packages (compiler, Arduino core) go to the Docker volume
# "ne356-pio", never on the host.
FROM python:3.12-slim
RUN apt-get update && apt-get install -y --no-install-recommends git g++ make \
    && rm -rf /var/lib/apt/lists/* \
    && pip install --no-cache-dir platformio==6.1.18
ENV PLATFORMIO_CORE_DIR=/pio
WORKDIR /work
