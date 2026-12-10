# InGVIO (RA-L 2023) -- invariant filter for mono/stereo camera + IMU + raw GNSS (pseudorange/Doppler)
# fusion, ROS 1 Noetic catkin workspace (camera_model, feature_tracker, gnss_comm, ingvio_estimator).
#
# Build:
#   docker build --progress=plain -t osrr/changwuliu__ingvio:demo .
#
# Sample data: the GVINS sports_field.bag is 22 GB; the demo uses only its first 1.9 GB
# (~130 s, HTTP range download from the Hugging Face mirror, then `rosbag reindex`):
#   docker/fetch_sample.sh /path/to/data          # host side (curl), or inside the container
#
# Run the headless demo (roscore + feature tracker + InGVIO + evaluator, bag played at 1x,
# estimator pose compared with the RTK ground truth in the GVIO world frame):
#   docker run --rm --name osrr_ingvio -e ROS_MASTER_URI=http://localhost:11393 \
#       -v /path/to/data:/data osrr/changwuliu__ingvio:demo
#   # options (env): MODE=mono|stereo (default mono), DURATION=<s> (default: whole bag),
#   #                RATE=<x> (default 1.0), BAG=/data/sports_field_head.bag
#
# Interactive / RViz (X11):
#   docker run --rm -it --net host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#       -v /path/to/data:/data osrr/changwuliu__ingvio:demo bash
#   roslaunch ingvio_estimator ingvio_mono_sf.launch & rosbag play /data/sports_field_head.bag

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git curl ca-certificates \
        libeigen3-dev libsuitesparse-dev libgoogle-glog-dev libboost-all-dev libopencv-dev \
        ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-tf ros-noetic-tf-conversions \
        ros-noetic-eigen-conversions ros-noetic-nav-msgs ros-noetic-message-filters \
        ros-noetic-cmake-modules ros-noetic-rosbag ros-noetic-nodelet ros-noetic-pluginlib \
        ros-noetic-roslaunch python3-numpy \
    && rm -rf /var/lib/apt/lists/*

COPY . /ws/src/InGVIO
# drop the copied top-level catkin symlink; catkin_make recreates /ws/src/CMakeLists.txt
RUN rm -f /ws/src/InGVIO/CMakeLists.txt
WORKDIR /ws
RUN . /opt/ros/noetic/setup.sh && catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)"

# the upstream config files hard-code the author's workspace path; map it instead of editing them
RUN mkdir -p /home/lcw/VIO/ws_ingvio && ln -s /ws/src/InGVIO /home/lcw/VIO/ws_ingvio/src

RUN chmod +x /ws/src/InGVIO/docker/*.bash /ws/src/InGVIO/docker/*.sh /ws/src/InGVIO/docker/*.py
CMD ["/ws/src/InGVIO/docker/run_demo.bash"]
