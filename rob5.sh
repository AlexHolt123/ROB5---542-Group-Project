#!/bin/bash
# One command for the Docker workflow. Run from anywhere:
#
#   ./rob5.sh sim                 simulated sensors and motors (default)
#   ./rob5.sh real                real Pico + real motors
#   ./rob5.sh real motors:=sim    real hardware compose, extra launch arguments
#   ./rob5.sh bag NAME [topics]   record a rosbag to ../bags/NAME (all topics
#                                 if none are given); stop with Ctrl+C
#   ./rob5.sh shell               open a terminal in the running container
#   ./rob5.sh down                stop and remove the container
#
# "sim" and "real" always rebuild the image first, so code changes (e.g. a new
# force_deadband) are never forgotten. Only changed layers are rebuilt.

set -e
cd "$(dirname "$(readlink -f "$0")")"
source ./docker-env.sh

SIM=(-f compose.yaml)
HW=(-f compose.yaml -f compose.hardware.yaml)
LAUNCH=(ros2 launch hand_bringup hand.launch.py)

mode="${1:-sim}"
shift || true

case "$mode" in
    sim)
        docker compose "${SIM[@]}" build
        if [ $# -gt 0 ]; then
            docker compose "${SIM[@]}" run --rm rob5 "${LAUNCH[@]}" sensors:=sim motors:=sim ur:=true "$@"
        else
            docker compose "${SIM[@]}" up
        fi
        ;;
    real)
        for dev in /dev/ttyACM0 /dev/ttyUSB0; do
            [ -e "$dev" ] || echo "Note: $dev is not plugged in." >&2
        done
        docker compose "${HW[@]}" build
        if [ $# -gt 0 ]; then
            docker compose "${HW[@]}" run --rm rob5 "${LAUNCH[@]}" sensors:=real motors:=real ur:=true "$@"
        else
            docker compose "${HW[@]}" up
        fi
        ;;
    bag)
        name="$1"
        if [ -z "$name" ]; then
            echo "Usage: ./rob5.sh bag NAME [topics...]" >&2
            exit 1
        fi
        shift
        if [ -e "$ROB5_BAGS/$name" ]; then
            echo "$ROB5_BAGS/$name already exists, choose another name." >&2
            exit 1
        fi
        if [ $# -gt 0 ]; then topics=("$@"); else topics=(-a); fi
        echo "Recording to $ROB5_BAGS/$name (Ctrl+C to stop)"
        # Runs in its own container from the same image, so it works whether
        # or not ROS 2 is installed on this computer.
        docker compose "${SIM[@]}" run --rm --no-deps rob5 \
            ros2 bag record -o "/bags/$name" "${topics[@]}"
        ;;
    shell)
        # ROB5: works for containers started with "up" and with "run" (extra
        # launch arguments). Goes through the entrypoint so ros2 is available.
        id="$(docker ps -q --filter ancestor=rob5:jazzy \
              --filter label=com.docker.compose.oneoff=False | head -n 1)"
        [ -n "$id" ] || id="$(docker ps -q --filter ancestor=rob5:jazzy | head -n 1)"
        if [ -z "$id" ]; then
            echo "No ROB5 container is running. Start one with ./rob5.sh sim or ./rob5.sh real." >&2
            exit 1
        fi
        docker exec -it "$id" /docker-entrypoint.sh bash
        ;;
    down)
        # ROB5: also stops containers started with "run" (extra launch
        # arguments, bag recordings), which "compose down" leaves running.
        docker compose "${HW[@]}" down --remove-orphans
        docker ps -q --filter ancestor=rob5:jazzy | xargs -r docker stop
        ;;
    *)
        sed -n '2,13p' "$0"
        exit 1
        ;;
esac
