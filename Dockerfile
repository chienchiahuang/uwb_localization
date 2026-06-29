FROM ghcr.io/zephyrproject-rtos/ci:latest

ARG WEST_WORKSPACE=/workdir

# Copy manifest first to leverage Docker layer cache
WORKDIR ${WEST_WORKSPACE}/uwb_localization
COPY west.yml .

# Initialize west workspace and fetch Zephyr v4.4.0 + modules
WORKDIR ${WEST_WORKSPACE}
RUN west init -l uwb_localization && \
    west update --narrow -o=--depth=1 && \
    west zephyr-export && \
    pip3 install -r zephyr/scripts/requirements.txt

ENV ZEPHYR_BASE=${WEST_WORKSPACE}/zephyr

# Copy project source
WORKDIR ${WEST_WORKSPACE}/uwb_localization
COPY . .

CMD ["/bin/bash"]
