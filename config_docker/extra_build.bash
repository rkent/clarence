# Tag this workspace's image ros-local:<distro>-clarence, so that it does not replace the
# ros-local:<distro>-ros-base image of other workspaces. extra_run.bash runs the same tag.
export TAG_VARIANT="${TAG_VARIANT:-clarence}"

# 1) Create the i2c and gpio groups with the host's gids, so that the user can open the devices
#    that extra_run.bash passes in.
# 2) Install pip's own copies of `packaging` and `numpy` before the image's main pip install.
#    Ubuntu's copies are too old for some pip requirements of the audio2 packages, and pip cannot
#    upgrade a package that apt installed ("Cannot uninstall numpy 1.26.4, RECORD file not
#    found"). --ignore-installed puts pip's copy in /usr/local, which comes first on sys.path.
#    pip is not in the ros base image yet at this point, so it is installed here first. PIP_FIX
#    is a build argument, so it is expanded in the image.
export EARLY_BUILD_RUN="
groupadd -f -g $(getent group i2c | cut -d: -f3) i2c
groupadd -f -g $(getent group gpio | cut -d: -f3) gpio
apt-get update && apt-get install -y python3-pip && \
pip install --no-cache-dir \${PIP_FIX} --ignore-installed packaging numpy"

export LATE_BUILD_RUN="
for group in audio i2c video gpio; do
  if getent group \$group > /dev/null; then usermod -aG \$group $(whoami); fi
done

# ALSA (sound) setup is not built into the image: the host's /etc/alsa/conf.d/99-ros.conf
# is mounted read-only at the same path by extra_run.bash, so the host and the container
# share one definition of the PCMs and of the mixer controls on the shared sound cards.
"
