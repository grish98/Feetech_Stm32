# Local stand-in for CI's ubuntu-24.04 runner; run_ci.py executes the workflow's jobs in it.
#   docker build -t feetech-ci-local tools/ci-local
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive PYTHONUNBUFFERED=1

# The packages the workflow's build and test jobs install, plus what run_ci.py and the downloads below need.
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential cmake cppcheck gcovr ninja-build \
      ca-certificates curl git pipx python3 python3-yaml xz-utils \
 && rm -rf /var/lib/apt/lists/*

# The archive and checksum the build-firmware job pins; run_ci.py compares the checksum with the workflow's.
ARG TOOLCHAIN_NAME=arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi
ARG TOOLCHAIN_URL=https://developer.arm.com/-/media/Files/downloads/gnu/14.3.rel1/binrel/arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi.tar.xz
ARG TOOLCHAIN_SHA256=8f6903f8ceb084d9227b9ef991490413014d991874a1e34074443c2a72b14dbd
RUN curl -fsSL -o /tmp/toolchain.tar.xz "$TOOLCHAIN_URL" \
 && echo "$TOOLCHAIN_SHA256  /tmp/toolchain.tar.xz" | sha256sum -c - \
 && tar -xJf /tmp/toolchain.tar.xz -C /opt \
 && rm /tmp/toolchain.tar.xz
ENV PATH=/opt/${TOOLCHAIN_NAME}/bin:${PATH} \
    CI_LOCAL_TOOLCHAIN_SHA256=${TOOLCHAIN_SHA256}

# Ruff and Pyright for the local-python-checks job. Pyright fetches its Node.js on first use, so use it once here.
ARG RUFF_VERSION=0.17.6
ARG PYRIGHT_VERSION=1.1.414
ENV PIPX_HOME=/opt/pipx PIPX_BIN_DIR=/usr/local/bin PYRIGHT_PYTHON_IGNORE_WARNINGS=1
RUN pipx install "ruff==$RUFF_VERSION" \
 && pipx install "pyright==$PYRIGHT_VERSION" \
 && pyright --version

# The mounted repository belongs to another user.
RUN git config --system --add safe.directory '*'

COPY run_ci.py /opt/ci-local/run_ci.py
WORKDIR /work
ENTRYPOINT ["python3", "/opt/ci-local/run_ci.py"]
