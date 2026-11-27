FROM ros:jazzy-ros-base-noble

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions \
        python3-pygame \
        xvfb x11vnc x11-utils openbox novnc websockify \
        fonts-dejavu-core \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY src/ ./src/
COPY lobotomy_kaisen/ ./lobotomy_kaisen/
COPY tools/ ./tools/
COPY tests/ ./tests/
COPY docker/ ./docker/

# Normalize shell line endings even when the repository was checked out on Windows.
RUN sed -i 's/\r$//' /workspace/docker/with-ros.sh \
    && install -m 755 /workspace/docker/with-ros.sh /usr/local/bin/with-ros \
    && source /opt/ros/jazzy/setup.bash \
    && colcon build --event-handlers console_direct+ \
    && with-ros python3 -m unittest discover -s tests -v

ENV DISPLAY=:99 \
    SDL_AUDIODRIVER=dummy \
    SDL_VIDEO_WINDOW_POS=40,50 \
    PYTHONUNBUFFERED=1 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    ROS_DOMAIN_ID=42

EXPOSE 6080
ENTRYPOINT ["with-ros"]
CMD ["python3", "/workspace/docker/start_simulator.py"]
