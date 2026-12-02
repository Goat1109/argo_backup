FROM argo_humble:base
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-rviz2 libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*
