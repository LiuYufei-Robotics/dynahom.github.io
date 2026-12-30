ARG BASE_IMAGE=dynamimic-isaaclab:20260708
FROM ${BASE_IMAGE}
# These are required by the repository's vendored rl_games at import time.
# Isaac Lab, Torch, CUDA, PIL and Hydra are supplied by the existing base image.
RUN /opt/lab/bin/python -m pip install --no-cache-dir gym==0.23.1 tensorboardX==2.6.5
