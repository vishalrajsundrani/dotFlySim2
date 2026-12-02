#!/bin/bash
# Capture one PPM per camera stream through the psdk_ros2 wrapper services,
# then tar everything. File names encode the exact service call used.
#
# Usage: ./capture_all_cameras.sh
#   OUT_ROOT=/ros2_ws/captures  GRAB_TIMEOUT=40  SVC_TIMEOUT=30  ./capture_all_cameras.sh

NS="${NS:-/wrapper/psdk_ros2}"
OUT_ROOT="${OUT_ROOT:-$PWD}"
GRAB_TIMEOUT="${GRAB_TIMEOUT:-30}"
SVC_TIMEOUT="${SVC_TIMEOUT:-30}"
SKIP_FRAMES="${SKIP_FRAMES:-3}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GRAB="$HERE/grab_ppm.py"

# ---- EDIT THIS LIST --------------------------------------------------------
# camera|<payload_index>|<camera_source>   -> camera_setup_streaming (decoded)
#     payload 7 = FPV -> fpv_camera_stream ; payload 1 = payload gimbal -> main_camera_stream
# perception|<DIRECTION>                   -> start_perception (left+right pair)
# Verify the camera_source numbers for the Matrice 4E in your dji_liveview.h.
JOBS=(
  "camera|7|0"
  "camera|1|0"
  "camera|1|1"
  "camera|1|2"
  "perception|FRONT"
  "perception|REAR"
  "perception|LEFT"
  "perception|RIGHT"
)
# ----------------------------------------------------------------------------

[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash

STAMP="$(date +%Y%m%d_%H%M%S)"
RUN="psdk_capture_$STAMP"
DIR="$OUT_ROOT/$RUN"
mkdir -p "$DIR" || { echo "cannot create $DIR"; exit 1; }
LOG="$DIR/service_log.txt"
MANIFEST="$DIR/manifest.csv"
echo "index,kind,args,topic,file,status" > "$MANIFEST"

call_stream() {  # payload source start_stop(true|false)
  timeout "$SVC_TIMEOUT" ros2 service call "$NS/camera_setup_streaming" \
    psdk_interfaces/srv/CameraSetupStreaming \
    "{payload_index: $1, camera_source: $2, start_stop: $3, decoded_output: true}" 2>&1
}
call_percep() {  # DIRECTION start_stop
  timeout "$SVC_TIMEOUT" ros2 service call "$NS/start_perception" \
    psdk_interfaces/srv/PerceptionStereoVisionSetup \
    "{stereo_cameras_direction: '$1', start_stop: $2}" 2>&1
}

PERCEP_STARTED=0
idx=0
for job in "${JOBS[@]}"; do
  idx=$((idx + 1)); nn=$(printf '%02d' "$idx")
  IFS='|' read -r kind a b <<< "$job"

  if [ "$kind" = "camera" ]; then
    payload="$a"; source="$b"
    if [ "$payload" = "7" ]; then topic="fpv_camera_stream"; else topic="main_camera_stream"; fi
    base="${nn}_camera_setup_streaming_payload${payload}_source${source}_decoded1"
    file="$DIR/${base}_${topic}.ppm"
    echo "== [$nn] camera_setup_streaming payload=$payload source=$source" | tee -a "$LOG"
    out="$(call_stream "$payload" "$source" true)"; echo "$out" >> "$LOG"
    if echo "$out" | grep -q "success=True"; then
      timeout $((GRAB_TIMEOUT + 10)) python3 "$GRAB" --timeout "$GRAB_TIMEOUT" --skip "$SKIP_FRAMES" \
        "$NS/$topic=$file" >> "$LOG" 2>&1 && st=OK || st=NO_FRAME
    else
      st=SERVICE_FAILED
    fi
    echo "   -> $st"
    echo "$nn,camera,payload=$payload;source=$source,$NS/$topic,$(basename "$file"),$st" >> "$MANIFEST"
    # always attempt a clean stop with the same arguments
    call_stream "$payload" "$source" false >> "$LOG" 2>&1
    sleep 1

  elif [ "$kind" = "perception" ]; then
    dir="$(echo "$a" | tr '[:lower:]' '[:upper:]')"
    base="${nn}_start_perception_${dir}"
    lf="$DIR/${base}_perception_stereo_left_stream.ppm"
    rf="$DIR/${base}_perception_stereo_right_stream.ppm"
    echo "== [$nn] start_perception $dir" | tee -a "$LOG"
    out="$(call_percep "$dir" true)"; echo "$out" >> "$LOG"
    if echo "$out" | grep -q "success=True"; then
      PERCEP_STARTED=1
      timeout $((GRAB_TIMEOUT + 10)) python3 "$GRAB" --timeout "$GRAB_TIMEOUT" --skip "$SKIP_FRAMES" \
        "$NS/perception_stereo_left_stream=$lf" "$NS/perception_stereo_right_stream=$rf" \
        >> "$LOG" 2>&1 && st=OK || st=NO_FRAME
    else
      st=SERVICE_FAILED
    fi
    echo "   -> $st"
    echo "$nn,perception,direction=$dir,$NS/perception_stereo_left_stream,$(basename "$lf"),$st" >> "$MANIFEST"
    echo "$nn,perception,direction=$dir,$NS/perception_stereo_right_stream,$(basename "$rf"),$st" >> "$MANIFEST"
    sleep 1
  else
    echo "unknown job kind: $job" | tee -a "$LOG"
  fi
done

# Stop perception only if we started it in this run (stop-before-start can crash the wrapper).
if [ "$PERCEP_STARTED" = "1" ]; then
  last_dir="$(printf '%s\n' "${JOBS[@]}" | grep '^perception|' | tail -n1 | cut -d'|' -f2 | tr '[:lower:]' '[:upper:]')"
  call_percep "$last_dir" false >> "$LOG" 2>&1
fi

TAR="$OUT_ROOT/${RUN}.tar.gz"
tar -czf "$TAR" -C "$OUT_ROOT" "$RUN" && echo "Archive: $TAR"
echo; column -s, -t "$MANIFEST" 2>/dev/null || cat "$MANIFEST"
