FROM ros:humble-ros-base

# ============================================================================
# Build-time arguments and global environment
# ============================================================================
ARG USER_UID=1001
ARG USER_GID=1001
ARG USERNAME=user

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=humble

# ============================================================================
# System packages
#
# Base utilities + GUI/vision libs + ROS 2 stack + Ignition (Fortress)
# dev libs + AprilTag + Pinocchio (robotpkg).
#
# Everything is installed in a single layer (with the robotpkg source
# registered in-between the two apt-get update calls) so that:
#   * Docker only caches/uploads one big system layer.
#   * The whole apt cache is dropped at the end.
#   * Source-code changes never invalidate this layer.
# ============================================================================
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        bash-completion \
        curl \
        freeglut3-dev \
        gdb \
        git \
        gnupg2 \
        libasound2-dev \
        libgl1 \
        libglib2.0-0 \
        libignition-gazebo6-dev \
        libignition-plugin-dev \
        libsm6 \
        libxext6 \
        libxrender-dev \
        lsb-release \
        nano \
        openssh-client \
        portaudio19-dev \
        python3-colcon-argcomplete \
        python3-colcon-common-extensions \
        python3-dev \
        python3-numpy \
        python3-opencv \
        python3-pip \
        ros-humble-ament-cmake-clang-format \
        ros-humble-ament-cmake-clang-tidy \
        ros-humble-apriltag-ros \
        ros-humble-backward-ros \
        ros-humble-control-msgs \
        ros-humble-controller-interface \
        ros-humble-controller-manager \
        ros-humble-generate-parameter-library \
        ros-humble-hardware-interface \
        ros-humble-hardware-interface-testing \
        ros-humble-joint-state-broadcaster \
        ros-humble-joint-state-publisher \
        ros-humble-joint-state-publisher-gui \
        ros-humble-joint-trajectory-controller \
        ros-humble-moveit-kinematics \
        ros-humble-moveit-planners-ompl \
        ros-humble-moveit-ros-move-group \
        ros-humble-moveit-ros-visualization \
        ros-humble-moveit-servo \
        ros-humble-moveit-simple-controller-manager \
        ros-humble-pymoveit2 \
        ros-humble-realsense2-camera \
        ros-humble-realsense2-description \
        ros-humble-realtime-tools \
        ros-humble-ros-gz \
        ros-humble-ros-gz-bridge \
        ros-humble-ros-gz-sim \
        ros-humble-ros-testing \
        ros-humble-ros2-control \
        ros-humble-ros2-control-test-assets \
        ros-humble-ros2controlcli \
        ros-humble-ros2test \
        ros-humble-rviz2 \
        ros-humble-sdformat-urdf \
        ros-humble-tf2-geometry-msgs \
        ros-humble-xacro \
        sudo \
        udev \
        usbutils \
        v4l-utils \
        vim \
 && curl -fsSL http://robotpkg.openrobots.org/packages/debian/robotpkg.asc \
        | gpg --dearmor -o /usr/share/keyrings/robotpkg.gpg \
 && echo "deb [arch=amd64 signed-by=/usr/share/keyrings/robotpkg.gpg] http://robotpkg.openrobots.org/packages/debian/pub $(lsb_release -cs) robotpkg" \
        > /etc/apt/sources.list.d/robotpkg.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
        robotpkg-py310-pinocchio \
 && apt-get clean \
 && rm -rf /var/lib/apt/lists/*

# ============================================================================
# Pinocchio environment (set BEFORE the smoke-test below)
# ============================================================================
ENV PYTHONPATH=/opt/openrobots/lib/python3.10/site-packages:$PYTHONPATH \
    PATH=/opt/openrobots/bin:$PATH \
    LD_LIBRARY_PATH=/opt/openrobots/lib:$LD_LIBRARY_PATH \
    PKG_CONFIG_PATH=/opt/openrobots/lib/pkgconfig:$PKG_CONFIG_PATH

RUN python3 -c "import pinocchio as pin; print('pinocchio', pin.__version__)"

# ============================================================================
# Gazebo / Ignition environment
# ============================================================================
ENV GZ_VERSION=fortress \
    IGN_GAZEBO_RESOURCE_PATH=/usr/share/gazebo_models:$IGN_GAZEBO_RESOURCE_PATH \
    GZ_SIM_RESOURCE_PATH=/usr/share/gazebo_models:$GZ_SIM_RESOURCE_PATH

# ============================================================================
# Non-root user (UID/GID configurable via build-args)
#
# Passwordless sudo is granted via a drop-in file in /etc/sudoers.d/, which
# is the recommended location (per-user file, mode 0440).
# ============================================================================
RUN groupadd --gid ${USER_GID} ${USERNAME} \
 && useradd  --uid ${USER_UID} --gid ${USER_GID} -m ${USERNAME} \
 && usermod -aG video,plugdev ${USERNAME} \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
 && chmod 0440 /etc/sudoers.d/${USERNAME} \
 && echo "source /opt/ros/${ROS_DISTRO}/setup.bash"                          >> /home/${USERNAME}/.bashrc \
 && echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> /home/${USERNAME}/.bashrc

# Make user-local pip binaries visible to every subsequent shell / RUN.
ENV PATH=/home/${USERNAME}/.local/bin:$PATH

# ============================================================================
# User-space Python packages (MediaPipe stack + qpsolvers).
#
# Installed as the non-root user with --user so everything lives in
# /home/${USERNAME}/.local and does not collide with system site-packages.
# Pinned versions reproduce the working MediaPipe stack.
# --no-cache-dir keeps the layer small.
#
# VERSION LOCK — qpsolvers 4.3.3 + osqp 0.6.x, do not float either:
#   * osqp must stay on 0.6.x because cbf_safety_filter.py and
#     franka_sim/envs/cbf_filter.py drive the RAW OSQP object
#     (`OSQP().setup()/.update()`, `res.info.status_val`); osqp 1.x rewrote
#     that API and would break the safety filter.
#   * qpsolvers ≥ 4.4 imports `from osqp import OSQP, SolverStatus`, which only
#     exists in osqp 1.x. With an unpinned qpsolvers the osqp backend silently
#     fails to load (`available_solvers == []`) and cbf_velocity_filter /
#     cbf_OSCBF_filter raise SolverNotFound at their first QP.
# 4.3.3 is the last release that speaks the osqp 0.6 API.
# ============================================================================
USER ${USERNAME}

RUN python3 -m pip install --user --no-cache-dir --upgrade \
        "pip" \
        "setuptools<80" \
        "wheel" \
 && python3 -m pip install --user --no-cache-dir \
        "protobuf>=4.25.3,<5" \
        absl-py \
        flatbuffers \
        sentencepiece \
        sounddevice \
        numpy==1.26.4 \
        opencv-contrib-python==4.11.0.86 \
        trimesh \
 && python3 -m pip install --user --no-cache-dir \
        mediapipe==0.10.20 \
 && python3 -m pip install --user --no-cache-dir \
        "qpsolvers[osqp]==4.3.3" \
        "osqp>=0.6.2,<1.0"

# ============================================================================
# Safe-RL + CBF Sim-to-Real training stack (franka_sim/).
#
# MuJoCo physics + Gymnasium + Stable-Baselines3 (SAC) on CUDA, plus the ONNX
# export/inference runtime used by the deployment node. Pinned to the versions
# validated for the RTX 4070 (torch bundles its own CUDA runtime → GPU comes
# from the container's `gpus: all` + NVIDIA driver, no system CUDA needed).
#
# IMPORTANT: onnx pulls a protobuf 7.x that BREAKS the mediapipe stack above
# (mediapipe needs protobuf <5). protobuf is therefore re-pinned to 4.25.x as
# the LAST step of this layer so both stacks coexist. The CBF QP uses raw osqp
# (already provided by qpsolvers[osqp]), exactly like cbf_safety_filter.py.
# ============================================================================
RUN python3 -m pip install --user --no-cache-dir \
        torch==2.13.0 \
        mujoco==3.4.0 \
        gymnasium==0.29.1 \
        stable-baselines3==2.9.0 \
        tensorboard==2.16.2 \
        onnx==1.22.0 \
        onnxruntime==1.23.2 \
        tqdm \
        rich \
 && python3 -m pip install --user --no-cache-dir \
        "protobuf>=4.25.3,<5"

# ============================================================================
# Python environment smoke test.
#
# Fails the build if any core import is broken. For OpenCV the loaded
# version and module path are printed so it is visible whether the pip
# wheel (~/.local, opencv-contrib 4.11) or the apt python3-opencv
# (/usr/lib/python3/dist-packages) is being picked up.
# ============================================================================
RUN python3 -c "\
import pinocchio, cv2, mediapipe, qpsolvers; \
print('pinocchio', pinocchio.__version__); \
print('cv2      ', cv2.__version__, '<-', cv2.__file__); \
print('mediapipe OK'); \
assert 'osqp' in qpsolvers.available_solvers, \
    'qpsolvers cannot load its osqp backend (version skew) — the velocity/OSCBF ' \
    'filters would raise SolverNotFound at runtime'; \
print('qpsolvers', qpsolvers.__version__, qpsolvers.available_solvers)" \
 && python3 -c "\
import torch, mujoco, gymnasium, stable_baselines3, onnx, onnxruntime, osqp; \
from torch.utils.tensorboard import SummaryWriter; \
import mediapipe, google.protobuf as pb; \
print('torch    ', torch.__version__, 'cuda-build', torch.version.cuda); \
print('mujoco   ', mujoco.__version__); \
print('gymnasium', gymnasium.__version__); \
print('sb3      ', stable_baselines3.__version__); \
print('onnxrt   ', onnxruntime.__version__); \
print('protobuf ', pb.__version__, '(tensorboard SummaryWriter + mediapipe coexist)'); \
print('osqp OK — franka_sim training stack ready')"

# ============================================================================
# Hands23 object detector for the grasp node (nodes/grasp.py).
#
# Own venv at the path grasp.py expects, so detectron2 and its deps never
# touch the ROS/mediapipe user site. --system-site-packages: torch 2.13,
# numpy 1.26.4, cv2 and rclpy come from the stack above (pinned by the
# constraints). detectron2 is built CPU-only (no nvcc): Hands23 inference
# uses torchvision's CUDA ops, tested on the RTX 5090 (~20 ms per crop).
#
# Weights are NOT baked in: the official host serves an expired TLS
# certificate. Put model_hands23.pth at
# franka_experiments/models/hands23/model_hands23.pth (gitignored, seen
# through the ./ -> /ros2_ws/src mount); the image links to it.
# ============================================================================
USER root
RUN mkdir -p /ros2_ws/offline_object_tests \
 && chown ${USERNAME}:${USERNAME} /ros2_ws/offline_object_tests
USER ${USERNAME}

RUN cd /ros2_ws/offline_object_tests \
 && python3 -m venv --without-pip --system-site-packages venv_hands23 \
 && printf '%s\n' numpy==1.26.4 torch==2.13.0 'protobuf>=4.25.3,<5' \
        antlr4-python3-runtime==4.9.3 black==26.10.0 click==8.5.0 \
        fvcore==0.1.5.post20221221 hydra-core==1.3.7 iopath==0.1.9 \
        mypy_extensions==1.1.0 omegaconf==2.3.1 pathspec==1.1.1 \
        platformdirs==4.12.3 portalocker==4.4.0 pycocotools==2.0.11 \
        pytokens==0.4.1 tabulate==0.10.0 termcolor==3.3.0 tomli==2.4.1 \
        yacs==0.1.8 > /tmp/h23_constraints.txt \
 && venv_hands23/bin/python -m pip install --no-cache-dir \
        -c /tmp/h23_constraints.txt torchvision==0.28.0 \
 && MAX_JOBS=8 venv_hands23/bin/python -m pip install --no-cache-dir \
        --no-build-isolation -c /tmp/h23_constraints.txt \
        "git+https://github.com/facebookresearch/detectron2.git@1e3e13bbf607b54f62205c4c33922521822fb298" \
 && rm /tmp/h23_constraints.txt \
 && git clone -q https://github.com/EvaCheng-cty/hands23_detector.git \
 && git -C hands23_detector checkout -q 1bc0f919ffa7a9f375e7e8042e1d26f3743d5819 \
 && mkdir -p hands23_detector/model_weights \
 && ln -s /ros2_ws/src/franka_experiments/models/hands23/model_hands23.pth \
        hands23_detector/model_weights/model_hands23.pth \
 && cd hands23_detector \
 && ../venv_hands23/bin/python -c "\
import numpy, torch, torchvision, detectron2; \
from hodetector.modeling import roi_heads; \
assert numpy.__version__ == '1.26.4' and torch.__version__.startswith('2.13.0'); \
print('hands23 OK: detectron2', detectron2.__version__, 'torchvision', torchvision.__version__)"

# ============================================================================
# RTMW + TensorRT FP16 dependencies.
#
# Keep CUDA 12 libraries alongside torch's CUDA 13 runtime. Explicit packages
# and --no-deps preserve the validated numpy/OpenCV/protobuf/MediaPipe stack.
# GPU inference is checked after the build; Docker build has no GPU access.
# ============================================================================
RUN python3 -m pip uninstall -y onnxruntime \
 && python3 -m pip install --user --no-cache-dir --no-deps \
        --extra-index-url https://pypi.nvidia.com \
        onnxruntime-gpu==1.23.2 \
        rtmlib==0.0.16 \
        nvidia-cublas-cu12==12.9.2.10 \
        nvidia-cuda-runtime-cu12==12.9.79 \
        nvidia-cufft-cu12==11.4.1.4 \
        nvidia-curand-cu12==10.3.10.19 \
        tensorrt-cu12==10.16.1.11 \
        tensorrt-cu12-libs==10.16.1.11 \
        tensorrt-cu12-bindings==10.16.1.11 \
 && python3 -c "\
import rtmlib, tensorrt, onnxruntime as ort; \
p = ort.get_available_providers(); \
assert 'TensorrtExecutionProvider' in p and 'CUDAExecutionProvider' in p, p; \
print('onnxruntime', ort.__version__, '| tensorrt', tensorrt.__version__, '| RTMW deps OK')"

# ============================================================================
# Entrypoint script (root-owned, executable)
# ============================================================================
# ============================================================================
# 25/11/2026: what the kuka-thales image has and this one lacked, so the KUKA
# perception and scripts (YOLO grasp/object nodes, CycloneDDS, the twin and
# replay tools) run here too: ultralytics (same pins as kuka-thales) with the
# torchvision of torch 2.13, CycloneDDS, scipy, pytest.
# ============================================================================
RUN python3 -m pip install --user --no-cache-dir \
        torchvision==0.28.0 numpy==1.26.4 \
 && python3 -m pip install --user --no-cache-dir --no-deps \
        ultralytics==8.4.192 \
        ultralytics-thop==2.2.3 \
 && python3 -m pip install --user --no-cache-dir \
        "protobuf>=4.25.3,<5" \
        numpy==1.26.4 \
        pandas \
        matplotlib \
        scipy \
        pillow \
        psutil \
        pyyaml \
        requests \
        ruckig==0.19.4 \
 && python3 -c "\
import torch, torchvision, ultralytics, mediapipe, rtmlib, ruckig, google.protobuf as pb; \
print('torch', torch.__version__, '| torchvision', torchvision.__version__, '| ultralytics', ultralytics.__version__, '| protobuf', pb.__version__)"

USER root
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-ros2-controllers \
        python3-scipy \
        python3-pytest \
 && apt-get clean \
 && rm -rf /var/lib/apt/lists/*

COPY ./franka_entrypoint.sh /franka_entrypoint.sh
RUN chmod +x /franka_entrypoint.sh

# ============================================================================
# Workspace bootstrap.
#
# Split in two stages for caching:
#   1. Only franka.repos is copied and the external repositories are
#      cloned. Edits to the project sources do not invalidate this layer,
#      so the GitHub downloads are not repeated on every code change.
#   2. The full sources are copied on top (local checkouts of the same
#      repos, if present in the context, simply overlay the clones) and
#      rosdep resolves the dependencies of the whole tree.
#
# vcs + rosdep run as root (no sudo gymnastics), then the embedded
# sources are wiped and ownership of /ros2_ws is handed to the runtime
# user.
# ============================================================================
WORKDIR /ros2_ws

COPY ./franka.repos /tmp/franka.repos
RUN mkdir -p src \
 && vcs import src < /tmp/franka.repos --recursive --skip-existing

COPY . /ros2_ws/src

RUN apt-get update \
 && rosdep update \
 && rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -y --skip-keys ament_python \
 && apt-get clean \
 && rm -rf /var/lib/apt/lists/* \
 && rm -rf /root/.ros \
 && rm -rf src \
 && mkdir -p src \
 && chown -R ${USERNAME}:${USERNAME} /ros2_ws

# ============================================================================
# Runtime
# ============================================================================
USER ${USERNAME}
SHELL ["/bin/bash", "-c"]
ENTRYPOINT [ "/franka_entrypoint.sh" ]
CMD [ "/bin/bash" ]
