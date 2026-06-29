#!/bin/bash
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
IMAGE_NAME="uwb_localization"
WEST_BOARD="nrf52840dk/nrf52840"

CMD="${1:-build}"
ROLE="${2:-tag}"

if [ "$ROLE" != "tag" ] && [ "$ROLE" != "anchor" ]; then
    echo "Invalid role: $ROLE (use 'tag' or 'anchor')"
    exit 1
fi

ensure_image() {
    if ! docker image inspect "$IMAGE_NAME" >/dev/null 2>&1; then
        echo "--- Docker image not found, building ---"
        docker build -t "$IMAGE_NAME" "$SCRIPT_DIR"
    fi
}

flash_board() {
    local HEX="$SCRIPT_DIR/output/${ROLE}.hex"
    local ELF="$SCRIPT_DIR/output/${ROLE}.elf"

    if [ ! -f "$HEX" ] && [ ! -f "$ELF" ]; then
        echo "No firmware found. Run './build.sh build ${ROLE}' first."
        exit 1
    fi

    if command -v nrfjprog >/dev/null 2>&1; then
        echo "=== Flashing ${ROLE} firmware via nrfjprog ==="
        nrfjprog --program "${HEX}" --chiperase --verify --reset
    elif command -v JLinkExe >/dev/null 2>&1; then
        echo "=== Flashing ${ROLE} firmware via JLinkExe ==="
        JLinkExe -device nRF52840_xxAA -if SWD -speed 4000 -autoconnect 1 <<JLINK
erase
loadfile ${HEX}
r
g
exit
JLINK
    else
        echo "ERROR: No flash tool found."
        echo ""
        echo "Install one of:"
        echo "  brew install --cask segger-jlink                   (JLinkExe)"
        echo "  brew install --cask nordic-nrf-command-line-tools   (nrfjprog)"
        exit 1
    fi
}

case "$CMD" in
    image)
        echo "=== Building Docker image ==="
        docker build -t "$IMAGE_NAME" "$SCRIPT_DIR"
        ;;
    rebuild-image)
        echo "=== Rebuilding Docker image from scratch ==="
        docker rmi "$IMAGE_NAME" 2>/dev/null || true
        docker build --no-cache -t "$IMAGE_NAME" "$SCRIPT_DIR"
        ;;
    build)
        ensure_image
        mkdir -p "$SCRIPT_DIR/output"
        echo "=== Building firmware (role=${ROLE}) ==="
        docker run --rm \
            -v "$SCRIPT_DIR/src:/workdir/uwb_localization/src" \
            -v "$SCRIPT_DIR/boards:/workdir/uwb_localization/boards" \
            -v "$SCRIPT_DIR/prj.conf:/workdir/uwb_localization/prj.conf" \
            -v "$SCRIPT_DIR/CMakeLists.txt:/workdir/uwb_localization/CMakeLists.txt" \
            -v "$SCRIPT_DIR/output:/output" \
            "$IMAGE_NAME" \
            bash -c "
                west build -p always -b ${WEST_BOARD} -d build -- -DDW1000_ROLE=${ROLE} && \
                cp build/zephyr/zephyr.elf /output/${ROLE}.elf && \
                cp build/zephyr/zephyr.bin /output/${ROLE}.bin && \
                cp build/zephyr/zephyr.hex /output/${ROLE}.hex 2>/dev/null; \
                echo '=== Build complete ===' && \
                find /opt -name arm-zephyr-eabi-size -exec {} build/zephyr/zephyr.elf \;
            "
        echo ""
        echo "Output files:"
        ls -la "$SCRIPT_DIR/output/${ROLE}".*
        ;;
    flash)
        flash_board
        ;;
    shell)
        ensure_image
        echo "=== Opening shell in build container ==="
        docker run --rm -it \
            -v "$SCRIPT_DIR/src:/workdir/uwb_localization/src" \
            -v "$SCRIPT_DIR/boards:/workdir/uwb_localization/boards" \
            -v "$SCRIPT_DIR/prj.conf:/workdir/uwb_localization/prj.conf" \
            -v "$SCRIPT_DIR/CMakeLists.txt:/workdir/uwb_localization/CMakeLists.txt" \
            "$IMAGE_NAME"
        ;;
    clean)
        echo "Cleaning output/"
        rm -rf "$SCRIPT_DIR/output"
        ;;
    *)
        echo "Usage: ./build.sh <command> [role]"
        echo ""
        echo "Commands:"
        echo "  image          Build Docker image"
        echo "  rebuild-image  Rebuild Docker image from scratch"
        echo "  build          Compile firmware (default)"
        echo "  flash          Flash firmware to board"
        echo "  shell          Open interactive shell in container"
        echo "  clean          Remove build artifacts"
        echo ""
        echo "Role: tag (default) or anchor"
        echo ""
        echo "Examples:"
        echo "  ./build.sh build tag"
        echo "  ./build.sh build anchor"
        echo "  ./build.sh flash tag"
        exit 1
        ;;
esac
