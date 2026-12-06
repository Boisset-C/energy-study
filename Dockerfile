# Build environment for MRCPP (Raxit et al. 2026, github.com/AiRLab-UNO/mrcpp_public)
# Intel (x86_64) Linux so his prebuilt lib/linux/liblkh.a links unchanged.
# On an M1 Mac: build and run with --platform linux/amd64 (Docker Desktop + Rosetta).
# The repo itself is NOT copied in; it is mounted from the Mac at run time,
# so build outputs and path CSVs land in ~/energy-study/mrcpp_public on the Mac.
FROM --platform=linux/amd64 ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git curl unzip ca-certificates \
        libzmq3-dev \
    && rm -rf /var/lib/apt/lists/*
# libzmq3-dev: BehaviorTree.CPP 4.7 (fetched by his CMakeLists) looks for ZeroMQ
# on Linux; installing it avoids editing his build file.

WORKDIR /mrcpp
CMD ["bash"]

