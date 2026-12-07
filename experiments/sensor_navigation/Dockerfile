FROM barn-jazzy:local
USER root
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends ros-jazzy-rtabmap-slam ros-jazzy-rtabmap-util python3-opencv python3-scipy && rm -rf /var/lib/apt/lists/*
