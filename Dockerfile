# UWRange acoustic simulator (Steinmetz et al., "UWRange: An Open ROS Framework for Simulating Acoustic
# Ranging and Localization for Underwater Robots under Realistic Conditions", IROS 2022) - ROS 1 Noetic.
#
# Build:   docker build -t uwrange .
#
# Run the headless demo (both parts, about 2 minutes, CPU only):
#          docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=41 uwrange
#   1. offline: the paper's circle scenario (20 m radius, 0.2513 m/s, 4 anchors, broadcast TWR,
#      PRR 98.5 %, range noise 6.6 cm; config from src/acoustic_sim/Data/broadcast/) is run through the
#      acoustic simulator + UKF ("RosRun": false); range counts and range-error statistics are compared
#      with the authors' bundled output, and the UKF position error against ground truth is reported.
#   2. ROS: roscore + the upstream node nodes/simulation_class.py ("RosRun": true) fed by
#      docker/circle_feeder.py (ground_truth/state Odometry + depth at 100 Hz, 2 m circle as in
#      circle_radius2.yaml); the feeder records ModemOut0..3 and predict_state.
#   Ends with "[demo] RESULT: PASS" or "[demo] RESULT: FAIL".
#
# Options:  -e DEMO_PARTS=offline|ros|offline,ros   -e DEMO_ROS_SECONDS=40   -e DEMO_STEPS=50000
#           -e DEMO_OUT=/out -v $PWD/out:/out   (keeps CSV logs and PNG plots)
#
# The Gazebo/BlueROV path-following launch files (launch/*.launch) need the HippoCampus packages,
# PX4 and QGroundControl and are not part of this image.

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive \
    MPLBACKEND=Agg \
    PYTHONDONTWRITEBYTECODE=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-numpy python3-scipy python3-matplotlib python3-tqdm python3-pyproj \
        python3-catkin-tools \
    && rm -rf /var/lib/apt/lists/*

COPY . /ws/src/acoustic_sim
RUN rm -rf /ws/src/acoustic_sim/.git \
    && . /opt/ros/noetic/setup.sh \
    && cd /ws && catkin_make -DCMAKE_BUILD_TYPE=Release

RUN useradd -m -u 1000 sim
USER sim
WORKDIR /home/sim
CMD ["/bin/bash", "-c", ". /ws/devel/setup.bash && python3 /ws/src/acoustic_sim/docker/run_demo.py"]
