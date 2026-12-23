# Run this workspace's own image (see TAG_VARIANT in extra_build.bash).
VARIANT="${VARIANT:-clarence}"

# Add the container user to the host's "audio" group (by gid) so it
# actually has permission to open the /dev/snd nodes below, not just see them.
AUDIO_GID=$(getent group audio | cut -d: -f3)

# ALSA PCMs and mixer controls: use the host's definitions (see extra_build.bash).
ALSA_CONF=/etc/alsa/conf.d/99-ros.conf
if [ -f "${ALSA_CONF}" ]; then ALSA_ARGS="-v ${ALSA_CONF}:${ALSA_CONF}:ro"; else
	echo "Warning: ${ALSA_CONF} is missing on the host; the container has no ROS ALSA setup" >&2
	ALSA_ARGS=""; fi

# Clarence's hardware: LEDs (GPIO), servos and battery monitor (I2C), and the Pi's firmware
# mailbox. RPI_LGPIO_*: rpi-lgpio cannot detect the board from inside a container.
HARDWARE_ARGS="--device /dev/gpiochip0 --device /dev/i2c-1 --device /dev/vcio \
	-e RPI_LGPIO_REVISION=0xd04170 -e RPI_LGPIO_CHIP=0"

# The links in repos/ point to these checkouts, so they are mounted at the same paths.
# HF_HOME: Hugging Face's model cache goes in the workspace, which is mounted, so it is kept
# between containers (run with --rm) instead of being downloaded again in each.
export EXTRA_RUN_ARGS="${HARDWARE_ARGS} \
	--device /dev/snd:/dev/snd ${AUDIO_GID:+--group-add ${AUDIO_GID}} ${ALSA_ARGS} \
	-v /home/kent/github/rkent/audio2:/home/kent/github/rkent/audio2 \
	-v /home/kent/github/rkent/alsa_gain:/home/kent/github/rkent/alsa_gain \
	-e HF_HOME=/workspace/.cache/huggingface \
	-v ${XDG_RUNTIME_DIR}/pipewire-0:${XDG_RUNTIME_DIR}/pipewire-0 \
	-v ${XDG_RUNTIME_DIR}/pulse:${XDG_RUNTIME_DIR}/pulse \
	-e XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR} \
	-e AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 \
	-e PULSE_SERVER=unix:${XDG_RUNTIME_DIR}/pulse/native"
