#!/usr/bin/env bash
# Entry point for viam-server. Loads the AgiBot GDK environment, makes a venv that
# can also see the GDK's system packages, and starts the module.
set -euo pipefail

cd "$(dirname "$0")"
MODULE_DIR="$(pwd)"

# The GDK's env.sh sets PYTHONPATH and LD_LIBRARY_PATH for agibot_gdk.
# Local deployment (on the G2) keeps it in ~agi/app, hybrid deployment (a PC) in ~/.cache/agibot/app.
for candidate in \
    "${AGIBOT_GDK_ENV:-}" \
    /home/agi/app/env.sh \
    "${HOME:-/root}/app/env.sh" \
    /home/agi/.cache/agibot/app/env.sh \
    "${HOME:-/root}/.cache/agibot/app/env.sh"; do
    if [ -n "$candidate" ] && [ -f "$candidate" ]; then
        echo "loading AgiBot GDK environment from $candidate" >&2
        pushd "$(dirname "$candidate")" > /dev/null
        set +eu
        # env.sh reads $1 as the GDK app directory; without an argument it would
        # see this script's own arguments (the module socket path).
        # shellcheck disable=SC1090
        source "$candidate" "$(pwd)"
        set -eu
        popd > /dev/null
        break
    fi
done

# The X2 models need ROS 2 and the built AimDK workspace (aimdk_msgs) on PYTHONPATH.
# Each is sourced only if it exists, so G2 machines without ROS are unaffected.
ROS_SETUP="${AIMDK_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
AIMDK_SETUP="${AIMDK_SETUP:-${AIMDK_WS:-${HOME:-/root}/aimdk}/install/local_setup.bash}"
for candidate in "$ROS_SETUP" "$AIMDK_SETUP"; do
    if [ -f "$candidate" ]; then
        echo "loading ROS environment from $candidate" >&2
        set +eu
        # shellcheck disable=SC1090
        source "$candidate"
        set -eu
    fi
done

VENV="${VIAM_MODULE_DATA:-$MODULE_DIR}/venv"
PYTHON="${AGIBOT_PYTHON:-python3}"
STAMP="$VENV/.requirements"
if [ ! -x "$VENV/bin/python" ] || ! cmp -s requirements.txt "$STAMP"; then
    echo "creating virtualenv in $VENV" >&2
    "$PYTHON" -m venv --system-site-packages "$VENV"
    "$VENV/bin/pip" install -q --upgrade pip >&2
    "$VENV/bin/pip" install -q -r requirements.txt >&2
    cp requirements.txt "$STAMP"
fi

export PYTHONPATH="$MODULE_DIR/src${PYTHONPATH:+:$PYTHONPATH}"
# The GDK's LD_LIBRARY_PATH carries an older libexpat than the system Python was
# built against, so parsing the URDFs (pyexpat) dies with "undefined symbol:
# XML_SetHashSalt16Bytes". Load the system libexpat first.
for expat in /lib/aarch64-linux-gnu/libexpat.so.1 /usr/lib/aarch64-linux-gnu/libexpat.so.1 \
    /lib/x86_64-linux-gnu/libexpat.so.1 /usr/lib/x86_64-linux-gnu/libexpat.so.1; do
    if [ -f "$expat" ]; then
        export LD_PRELOAD="$expat${LD_PRELOAD:+:$LD_PRELOAD}"
        break
    fi
done

exec "$VENV/bin/python" -m main "$@"
