# Source this file from the repository root, not execute it.
# (./rob5.sh does this for you.)
export HOST_UID="$(id -u)"
export HOST_GID="$(id -g)"
export ROB5_XAUTH="${XAUTHORITY:-$HOME/.Xauthority}"

# Same ~/.ros as without Docker: motor calibration and saved poses are shared.
export ROB5_ROS_HOME="$HOME/.ros"
# Rosbags: the bags/ folder next to the repository (override by exporting
# ROB5_BAGS before sourcing).
export ROB5_BAGS="${ROB5_BAGS:-$(cd .. && pwd)/bags}"
# Group that owns the serial devices (Pico and U2D2), normally dialout.
export SERIAL_GID="$(getent group dialout | cut -d: -f3)"

# Create the shared folders as the normal user. If they do not exist, Docker
# would create them owned by root.
mkdir -p docker-data/home logs "$ROB5_ROS_HOME" "$ROB5_BAGS"

if [ ! -r "$ROB5_XAUTH" ]; then
    echo "Xauthority file not readable: $ROB5_XAUTH" >&2
    return 1
fi
