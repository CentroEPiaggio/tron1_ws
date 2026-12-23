# Isaac Lab training image for tron1-rl-isaaclab, kept separate from the runtime workspace.
# Needs an RTX-class NVIDIA GPU and the NVIDIA Container Toolkit. Untested on the dev laptop.
#
# Isaac Lab 2.1.0 = Isaac Sim 4.5, Python 3.10, which is what tron1-rl-isaaclab targets
# (it imports the 2.x `isaaclab` packages and declares Python 3.10).
FROM nvcr.io/nvidia/isaac-lab:2.1.0

# Pinned commit of tron1-rl-isaaclab (2026-11-05).
ARG TRON1_RL_COMMIT=a5645b1b4798c38a6076103ee6261b06865578e2

RUN apt-get update && apt-get install -y --no-install-recommends git && rm -rf /var/lib/apt/lists/*
# bipedal_locomotion's setup.py imports toml at build time: install it first and build without
# pip's isolated environment (where toml is missing).
RUN git clone https://github.com/limxdynamics/tron1-rl-isaaclab.git /workspace/tron1-rl-isaaclab \
    && cd /workspace/tron1-rl-isaaclab && git checkout ${TRON1_RL_COMMIT} \
    && ${ISAACLAB_PATH}/isaaclab.sh -p -m pip install toml \
    && ${ISAACLAB_PATH}/isaaclab.sh -p -m pip install --no-build-isolation -e exts/bipedal_locomotion \
    && ${ISAACLAB_PATH}/isaaclab.sh -p -m pip install --no-build-isolation -e rsl_rl

# The base image has PyTorch 2.5.1 + CUDA 12.4, which does not support Blackwell GPUs (sm_120).
RUN ${ISAACLAB_PATH}/isaaclab.sh -p -m pip install torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128

WORKDIR /workspace/tron1-rl-isaaclab
# The base image starts Isaac Sim's streaming app; here we want a shell.
ENTRYPOINT []
CMD ["bash"]
