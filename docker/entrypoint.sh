#!/bin/sh
# Container entry point: python -m batch.campaign <args>, with a rendering environment suited to the machine.
#
# RENDER_MODE (default cpu):
#   cpu       Xvfb virtual display + Mesa llvmpipe. LP_NUM_THREADS (default 2) is the software rasterizer's thread
#             count PER Godot process: keep workers * LP_NUM_THREADS <= the CPUs given to the container.
#   display   use the X display given in $DISPLAY (for instance an X server running on the host with a GPU, shared
#             through /tmp/.X11-unix): rendering then uses that display's GL driver. Not exercised on hardware yet.
#   none      no display: only for campaigns whose profiles are headless (no camera rendering).
set -eu
cd /opt/eurobot-sim
export MATRIX_IN_CONTAINER=1
case "${RENDER_MODE:-cpu}" in
  cpu)
    export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
    exec xvfb-run -a -s "-screen 0 1280x720x24 -nolisten tcp" .venv/bin/python -m batch.campaign "$@"
    ;;
  display)
    : "${DISPLAY:?RENDER_MODE=display needs DISPLAY}"
    exec .venv/bin/python -m batch.campaign "$@"
    ;;
  none)
    exec .venv/bin/python -m batch.campaign "$@"
    ;;
  *) echo "unknown RENDER_MODE" >&2; exit 2;;
esac
