FROM ros:jazzy-ros-base
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-venv python3-pip python3-colcon-common-extensions \
    python3-pyqt5 python3-pyqtgraph python3-numpy python3-matplotlib \
    python3-serial ros-jazzy-dynamixel-sdk ros-jazzy-sensor-msgs \
    libgl1 libegl1 libxcb-xinerama0 libxcb-cursor0 \
    build-essential cmake libboost-all-dev \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv --system-site-packages /opt/venv \
    && /opt/venv/bin/python -m pip install --no-cache-dir ur-rtde \
    && /opt/venv/bin/python -c 'import rtde_control, rtde_receive, PyQt5, numpy, serial'
ENV PATH=/opt/venv/bin:$PATH
ENV PYTHONPATH=/opt/venv/lib/python3.12/site-packages
WORKDIR /workspace
COPY src/ src/
RUN source /opt/ros/jazzy/setup.bash && \
    /opt/venv/bin/python /usr/bin/colcon build && \
    chmod -R a+rX /workspace
# ROB5: chmod above - the container runs as the normal user, not root. A
# source file that is only readable by its owner (mode 600) would otherwise
# be unreadable inside the image, e.g. "Error opening YAML file".
COPY docker-entrypoint.sh /docker-entrypoint.sh
RUN chmod +x /docker-entrypoint.sh
ENTRYPOINT ["/docker-entrypoint.sh"]
CMD ["ros2", "launch", "hand_bringup", "hand.launch.py"]
