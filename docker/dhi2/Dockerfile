FROM robotis/ai-worker:2.5.2
ARG DEV_UID=1000
ARG DEV_GID=1000
ENV COLCON_WS=/work/ai_worker \
    AI_WORKER_DHI2=true \
    RMW_IMPLEMENTATION=rmw_zenoh_cpp \
    ROS_DOMAIN_ID=30 \
    COLCON_DEFAULTS_FILE=/etc/ai-worker-colcon.yaml \
    PYTHONDONTWRITEBYTECODE=1 \
    HOME=/home/ai_worker
COPY --chmod=0644 colcon.yaml /etc/ai-worker-colcon.yaml
COPY --chmod=0644 environment.bash /opt/ai-worker-dhi2/environment.bash
COPY --chmod=0644 start.bash /opt/ai-worker-dhi2/start.bash
RUN chmod 0755 /opt/ai-worker-dhi2 && chmod o+x /root && \
    install -d -o "$DEV_UID" -g "$DEV_GID" "$HOME" "$COLCON_WS" && \
    mkdir -p /opt/ai-worker-dhi2/bin && \
    install -m 0644 -o "$DEV_UID" -g "$DEV_GID" /root/.bashrc "$HOME/.bashrc" && \
    printf '\nsource /opt/ai-worker-dhi2/environment.bash\nalias cb="colcon build"\n' >> "$HOME/.bashrc" && \
    printf '#!/bin/bash\nexec /opt/ros/jazzy/bin/ros2 "$@"\n' > /opt/ai-worker-dhi2/bin/ros2 && \
    printf '#!/bin/bash\nexec /usr/bin/colcon "$@"\n' > /opt/ai-worker-dhi2/bin/colcon && \
    chmod 755 /opt/ai-worker-dhi2/bin/*
# Compose exec starts a new process independently of the container entrypoint.
ENV BASH_ENV=/opt/ai-worker-dhi2/environment.bash \
    PATH=/opt/ai-worker-dhi2/bin:/work/ai_worker/install/bin:${PATH} \
    AMENT_PREFIX_PATH=/work/ai_worker/install:/opt/ros/jazzy \
    CMAKE_PREFIX_PATH=/work/ai_worker/install:/opt/ros/jazzy \
    LD_LIBRARY_PATH=/work/ai_worker/install/lib:/opt/ros/jazzy/lib:/opt/ros/jazzy/opt/zenoh_cpp_vendor/lib \
    PYTHONPATH=/work/ai_worker/install/lib/python3.12/site-packages:/opt/ros/jazzy/lib/python3.12/site-packages:${PYTHONPATH}
USER ${DEV_UID}:${DEV_GID}
WORKDIR /work/ai_worker
ENTRYPOINT ["/bin/bash", "/opt/ai-worker-dhi2/start.bash"]
CMD ["env", "ZENOH_CONFIG_OVERRIDE=listen/endpoints=[\"tcp/127.0.0.1:7447\"]", "/opt/ros/jazzy/lib/rmw_zenoh_cpp/rmw_zenohd"]
