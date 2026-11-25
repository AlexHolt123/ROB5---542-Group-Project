# Source this file from the repository root, not execute it.
export HOST_UID="$(id -u)"
export HOST_GID="$(id -g)"
export ROB5_XAUTH="${XAUTHORITY:-$HOME/.Xauthority}"
mkdir -p docker-data/home docker-data/logs
if [ ! -r "$ROB5_XAUTH" ]; then
    echo "Xauthority file not readable: $ROB5_XAUTH" >&2
    return 1
fi
