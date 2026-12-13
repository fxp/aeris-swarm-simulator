FROM ros:jazzy-ros-base-noble

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates curl gnupg lsb-release git build-essential cmake pkg-config \
    python3-pip python3-venv wget \
    && wget -q https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y --no-install-recommends \
    libgz-sim8-dev rapidjson-dev libopencv-dev \
    libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
    ros-jazzy-mavros ros-jazzy-mavros-extras ros-jazzy-ros-gz \
    && rm -rf /var/lib/apt/lists/*

RUN git clone --depth 1 https://github.com/ArduPilot/ardupilot_gazebo.git /opt/ardupilot_gazebo \
    && cmake -S /opt/ardupilot_gazebo -B /opt/ardupilot_gazebo/build -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    && cmake --build /opt/ardupilot_gazebo/build -j2

RUN git clone --depth 1 --recurse-submodules --shallow-submodules https://github.com/ArduPilot/ardupilot.git /opt/ardupilot

ARG ARDUPILOT_REF=Copter-4.6.3
RUN git -C /opt/ardupilot fetch --depth 1 origin "refs/tags/${ARDUPILOT_REF}:refs/tags/${ARDUPILOT_REF}" \
    && git -C /opt/ardupilot checkout --detach "$ARDUPILOT_REF" \
    && git -C /opt/ardupilot submodule update --init --recursive --depth 1

RUN apt-get update && apt-get install -y --no-install-recommends sudo \
    && rm -rf /var/lib/apt/lists/* \
    && useradd --create-home --shell /bin/bash aeris \
    && usermod -aG sudo aeris \
    && echo "aeris ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/aeris \
    && chown -R aeris:aeris /opt/ardupilot

USER aeris
ENV USER=aeris LOGNAME=aeris HOME=/home/aeris \
    DO_AP_STM_ENV=0 SKIP_AP_GRAPHIC_ENV=1 SKIP_AP_EXT_ENV=1 SKIP_AP_COV_ENV=1
RUN sed -i 's/MAVProxy //' /opt/ardupilot/Tools/environment_install/install-prereqs-ubuntu.sh \
    && /opt/ardupilot/Tools/environment_install/install-prereqs-ubuntu.sh -y \
    && /home/aeris/venv-ardupilot/bin/python -m pip install future

RUN cd /opt/ardupilot \
    && /home/aeris/venv-ardupilot/bin/python waf configure --board sitl \
    && /home/aeris/venv-ardupilot/bin/python waf copter

USER root

RUN geographiclib-get-geoids egm96-5

RUN mkdir -p /opt/aeris_models \
    && cp -r /opt/ardupilot_gazebo/models/iris_with_gimbal /opt/aeris_models/aeris_sitl_0 \
    && cp -r /opt/ardupilot_gazebo/models/iris_with_gimbal /opt/aeris_models/aeris_sitl_1 \
    && sed -i 's/iris_with_gimbal/aeris_sitl_0/g' /opt/aeris_models/aeris_sitl_0/model.sdf \
    && sed -i 's/iris_with_gimbal/aeris_sitl_1/g; s/<fdm_port_in>9002/<fdm_port_in>9012/' /opt/aeris_models/aeris_sitl_1/model.sdf

WORKDIR /opt/aeris
COPY . /opt/aeris
RUN python3 -m pip install --break-system-packages . \
    && chmod +x /opt/aeris/scripts/*.sh \
    && chown -R aeris:aeris /opt/aeris /opt/ardupilot /opt/ardupilot_gazebo /opt/aeris_models

ENV AERIS_SIMULATION_ONLY=1 \
    GZ_VERSION=harmonic \
    GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ardupilot_gazebo/build \
    GZ_SIM_RESOURCE_PATH=/opt/aeris_models:/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds \
    ROS_HOME=/tmp/ros

USER aeris
ENTRYPOINT ["/opt/aeris/scripts/entrypoint.sh"]
CMD ["bash"]
