FROM ros:jazzy-ros-base@sha256:87607f86c5b50042f4f0c966554e0e0b8ebf31b95834b7fd37855a81995be363
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-jazzy-rmf-building-map-tools ros-jazzy-rmf-building-sim-gz-plugins \
    ros-jazzy-rmf-robot-sim-gz-plugins ros-jazzy-rmf-demos-assets \
    ros-jazzy-rmf-demos-fleet-adapter ros-jazzy-rmf-demos-tasks \
    ros-jazzy-rmf-task-ros2 ros-jazzy-rmf-traffic-ros2 ros-jazzy-rmf-visualization \
    ros-jazzy-ros-gz-bridge ros-jazzy-gz-sim-vendor python3-websockets \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/office
COPY prepare.py models.lock ./
RUN python3 prepare.py && cd /tmp/office && source /opt/ros/jazzy/setup.bash \
    && colcon build --base-paths src --merge-install --install-base /opt/office/install \
        --cmake-args -DNO_DOWNLOAD_MODELS=ON --event-handlers console_direct+ \
    && cd /opt/office && rm -rf /tmp/office \
    && dpkg-query -W > packages.tsv \
    && find install/share/rmf_demos_maps/maps/office models /opt/ros/jazzy/share/rmf_demos_assets/models \
        -type f -print0 | sort -z | xargs -0 sha256sum > assets.sha256

COPY packages.lock ./
# Allow distro rebuild suffixes, fail if an upstream interface version changes.
RUN awk 'NR==FNR {split($2,v,"-"); installed[$1]=v[1]; next} \
    installed[$1]!=$2 {print $1, "expected", $2, "found", installed[$1]; bad=1} \
    END {exit bad}' packages.tsv packages.lock

COPY fix_shutdown.py ./
RUN source install/setup.bash && python3 fix_shutdown.py

COPY office.py evidence.py ./
ENV HOME=/tmp GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
CMD ["bash", "-ec", "source install/setup.bash && export GZ_SIM_RESOURCE_PATH=/opt/office/models:$GZ_SIM_RESOURCE_PATH && exec python3 -u office.py"]
