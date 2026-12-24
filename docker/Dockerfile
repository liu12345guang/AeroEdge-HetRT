FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    ninja-build \
    ccache \
    pkg-config \
    git \
    verilator \
    yosys \
    iverilog \
    zlib1g-dev \
    libeigen3-dev \
    libgtest-dev \
    libgmock-dev \
    python3 \
    python3-pip \
    python3-venv \
    && rm -rf /var/lib/apt/lists/*

RUN python3 -m venv /opt/venv
ENV PATH="/opt/venv/bin:${PATH}"
RUN pip install --no-cache-dir numpy scipy matplotlib pandas pytest

WORKDIR /workspace
COPY . /workspace

CMD ["./run_cosim_benchmark.sh"]
