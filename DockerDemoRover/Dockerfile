# Shoprover web demo: ROS 2 Jazzy node + web page (REST)
FROM ros:jazzy-ros-base

# zenoh-bridge-ros2dds: holt die Topics über eine TCP-Verbindung vom Rover, wenn der
# Container auf einem PC läuft (ROVER_HOST gesetzt). Gleiche Version wie auf dem Pi!
ARG ZENOH_VERSION=1.9.0
RUN echo "deb [trusted=yes] https://download.eclipse.org/zenoh/debian-repo/ /" \
      > /etc/apt/sources.list.d/zenoh.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends ros-jazzy-tf2-ros-py \
      zenoh-bridge-ros2dds=${ZENOH_VERSION} \
 && rm -rf /var/lib/apt/lists/*

# Fast DDS: no shared memory between container and host processes, UDP only.
# Without this the container sees the topics but receives no data.
ENV FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    PYTHONUNBUFFERED=1 \
    WEB_PORT=8080 \
    SIM=0

COPY app /app
RUN chmod +x /app/entrypoint.sh

EXPOSE 8080
HEALTHCHECK --interval=30s --timeout=3s CMD python3 -c "import urllib.request,os; urllib.request.urlopen('http://127.0.0.1:%s/api/health' % os.environ['WEB_PORT'])" || exit 1
ENTRYPOINT ["/app/entrypoint.sh"]
