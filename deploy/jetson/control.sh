#!/usr/bin/env bash
# UT27 field trial on the Jetson. The laptop .bat files call these commands over SSH.
#   control.sh setup                     link the Python environment (~/ut27_venv with the CUDA build of PyTorch when
#                                        jetson/setup_gpu_env.sh has built it, otherwise the CPU one of ~/osprey2_jetson)
#                                        and choose the language-model runtime:
#                                        Ollama when it is installed, otherwise the llama.cpp server of ~/osprey2_jetson
#                                        with the model file ~/ut27_models/qwen3-4b-q4_k_m.gguf (written to state/llm.env)
#   control.sh selftest                  load the detector and the language model, run the unit checks of the onboard logic
#   control.sh start [send] [manual-offboard] [--goal TRACK|DIVE|HOLD|LAND] [--instruction "text"] [--launch-height m] [--allow-missing camera,gps]
#                                        log only by default; with send the program selects OFFBOARD by itself 3 s after the
#                                        safety pilot has armed, climbs and follows the target. It never arms.
#   control.sh say "text"                new operator sentence for the language model
#   control.sh stop | status | latest | files <run>
set -uo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"; cd "${root}"; mkdir -p logs state
chmod +x jetson/*.py jetson/*.sh 2>/dev/null
edge="${UT27_EDGE_WS:-${HOME}/edge_ws}"; py="${root}/.venv/bin/python"; [[ -x "${py}" ]] || py=python3
[[ -f state/llm.env ]] && while IFS='=' read -r key value; do [[ -z "${key}" || -n "${!key:-}" ]] || export "${key}=${value}"; done < state/llm.env
model="${UT27_MODEL:-qwen3:4b}"; endpoint="${UT27_ENDPOINT:-http://127.0.0.1:11434}"; export UT27_LLM_RUNTIME="${UT27_LLM_RUNTIME:-ollama}"
gguf="${UT27_GGUF:-${HOME}/ut27_models/qwen3-4b-q4_k_m.gguf}"; llama="${UT27_LLAMA_SERVER:-${HOME}/osprey2_jetson/third_party/llama.cpp/build/bin/llama-server}"
export MAVLINK20=1 PYTHONUNBUFFERED=1 OSPREY2_FRAMES="${UT27_FRAMES:-/dev/shm/ut27_stereo}" OSPREY2_MEDIUM="${UT27_MEDIUM:-/dev/shm/ut27_medium}"
pid_of() { [[ -f "state/$1.pid" ]] && kill -0 "$(<"state/$1.pid")" 2>/dev/null && cat "state/$1.pid"; }
running() { pid_of hub >/dev/null || pid_of onboard >/dev/null; }
launch() { local name=$1; shift; setsid nohup "$@" > "${run}/${name}.log" 2>&1 < /dev/null & echo $! > "state/${name}.pid"; }
wait_for() { local i; for ((i = 0; i < $3 * 10; i++)); do grep -q "$2" "$1" 2>/dev/null && return 0; pid_of "$4" >/dev/null || return 1; sleep 0.1; done; return 1; }
stop_one() {
  local pid i; pid="$(pid_of "$1")" || { rm -f "state/$1.pid"; return 0; }
  kill -TERM "${pid}" 2>/dev/null
  for ((i = 0; i < $2 * 10; i++)); do kill -0 "${pid}" 2>/dev/null || break; sleep 0.1; done
  kill -0 "${pid}" 2>/dev/null && kill -KILL "${pid}" 2>/dev/null; rm -f "state/$1.pid"
}
llama_ok() { curl -s --max-time 2 "${endpoint}/health" | grep -q '"ok"'; }
llm_up() {
  if [[ ${UT27_LLM_RUNTIME} == llama ]]; then
    llama_ok && return 0
    setsid nohup "${llama}" -m "${gguf}" --host 127.0.0.1 --port "${endpoint##*:}" -ngl 99 -c 2048 > logs/llama_server.log 2>&1 < /dev/null &
    echo $! > state/llama.pid
    for _ in $(seq 1 120); do llama_ok && return 0; pid_of llama >/dev/null || return 1; sleep 1; done; return 1
  fi
  curl -s --max-time 3 "${endpoint}/api/version" >/dev/null || sudo -n systemctl start ollama 2>/dev/null || (setsid nohup ollama serve > logs/ollama.log 2>&1 < /dev/null &)
  for _ in $(seq 1 30); do
    if curl -s --max-time 2 "${endpoint}/api/tags" | grep -q "\"${model}\""; then
      curl -s --max-time 120 "${endpoint}/api/generate" -d "{\"model\": \"${model}\", \"prompt\": \"\", \"keep_alive\": \"15m\"}" >/dev/null; return 0
    fi; sleep 1
  done; return 1
}
llm_down() {   # only a llama.cpp server that this script started is stopped
  if [[ ${UT27_LLM_RUNTIME} == llama ]]; then stop_one llama 5
  else curl -s --max-time 3 "${endpoint}/api/generate" -d "{\"model\": \"${model}\", \"keep_alive\": 0}" >/dev/null 2>&1; fi
}
release_locks() { local pid; pid="$(cat state/locks.pid 2>/dev/null)" || return 0; [[ -n "${pid}" ]] && kill -TERM -- "-${pid}" 2>/dev/null; rm -f state/locks.pid; }
stop_all() {
  echo "Stopping UT27 (in the air it descends onto the water and stops the motors there)..."
  stop_one onboard 35; stop_one detector 5; stop_one bridge 5
  [[ -f state/recorder.session ]] && "${edge}/record_all.sh" stop
  stop_one hub 5; stop_one power 5
  llm_down
  release_locks
  if [[ -f state/run ]]; then run="$(<state/run)"; [[ -f state/recorder.session ]] && cp state/recorder.session "${run}/recorder_session.txt"; rm -f state/recorder.session state/run; echo "RUN ${run}"; fi
}
case "${1:-}" in
  setup)
    venv="${HOME}/ut27_venv"; [[ -x "${venv}/bin/python" ]] || venv="${HOME}/osprey2_jetson/.venv"
    if [[ -L .venv || ! -e .venv ]]; then
      [[ -x "${venv}/bin/python" ]] || { echo "No Python environment: build ~/ut27_venv with jetson/setup_gpu_env.sh or install the OSPREY2 package first." >&2; exit 5; }
      ln -sfn "${venv}" .venv
    fi
    echo "Python environment: $(readlink -f .venv), $(.venv/bin/python -c 'import torch; print("torch", torch.__version__, "CUDA", torch.cuda.is_available())' 2>/dev/null | tail -n 1)"
    if command -v ollama >/dev/null; then
      curl -s --max-time 3 "${endpoint}/api/tags" | grep -q "\"${model}\"" || ollama pull "${model}" || echo "WARNING ${model} could not be pulled (no internet?). Menu goals work without it."
      printf 'UT27_LLM_RUNTIME=ollama\n' > state/llm.env
    elif [[ -x "${llama}" && -f "${gguf}" ]]; then
      printf 'UT27_LLM_RUNTIME=llama\nUT27_ENDPOINT=http://127.0.0.1:11481\nUT27_LLAMA_SERVER=%s\nUT27_GGUF=%s\n' "${llama}" "${gguf}" > state/llm.env
    else
      echo "WARNING no language-model runtime: Ollama is not installed and ${gguf} or ${llama} is missing. Menu goals work without it."; : > state/llm.env
    fi
    echo "Language-model runtime: $(grep RUNTIME state/llm.env || echo none)"
    echo "UT27 setup done" ;;
  selftest)
    "${py}" tools/test_pilot.py && "${py}" tools/test_core.py || exit 1
    llm_up || echo "WARNING the language model did not start (see logs/llama_server.log or the Ollama service)."
    "${py}" tools/selftest.py --model "${model}" --endpoint "${endpoint}"; code=$?
    running || llm_down
    exit "${code}" ;;
  say) shift; "${py}" -c "import json,socket,sys; socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(json.dumps({'type':'instruction','text':sys.argv[1]}).encode(), ('127.0.0.1', 47001))" "$1"; sleep 2; grep instruction "$(<state/run)/onboard.log" | tail -n 1 ;;
  start)
    shift; send=0; allow="depth"; node_args=(); instruction=""
    while [[ $# -gt 0 ]]; do
      case "$1" in send) send=1 ;; manual-offboard) node_args+=(--manual-offboard) ;; --goal) node_args+=(--goal "$2"); shift ;;
        --instruction) instruction="$2"; shift ;; --launch-height) node_args+=(--launch-height "$2"); shift ;; --allow-missing) allow="${allow},$2"; shift ;; esac; shift
    done
    running && { echo "UT27 is already running; stop it first." >&2; exit 1; }
    [[ -x "${py}" ]] || { echo "Setup has not run: control.sh setup" >&2; exit 5; }
    if [[ -z "${UT27_NO_LOCKS:-}" ]]; then   # the port and the camera are shared with the OSPREY2 and takeoff packages
      # The vendor water chain (water-chain.service) holds /tmp/jetson_px4.lock for as long as it runs and stays on (user,
      # 2026-11-27, takeoff package: the RC keeps the water thrusters). It reaches PX4 over TELEM1 and drives the thrusters
      # only while PX4 is disarmed; UT27 uses the USB port and acts only armed in OFFBOARD. Beside the chain the run takes
      # the run lock of the takeoff package instead, so that only one experiment runs at a time.
      port_lock=/tmp/jetson_px4.lock
      if systemctl is-active --quiet water-chain 2>/dev/null; then
        port_lock=/tmp/nezha_takeoff_run.lock
        echo "The water chain (water-chain) runs beside this run: keep RC channel 6 at its lowest position (thrusters locked) in flight."
      fi
      setsid nohup flock -w 10 "${port_lock}" flock -w 10 /tmp/jetson_camera.lock sh -c 'echo locked; exec sleep infinity' > state/locks.log 2>&1 < /dev/null &
      echo $! > state/locks.pid
      for _ in $(seq 1 120); do grep -q locked state/locks.log 2>/dev/null && break; kill -0 "$(<state/locks.pid)" 2>/dev/null || break; sleep 0.1; done
      grep -q locked state/locks.log 2>/dev/null || { release_locks; echo "Another program holds the PX4 port or the camera; stop it first." >&2; exit 7; }
    fi
    n=$(( $(cat state/run_counter 2>/dev/null || echo 0) + 1 )); echo "${n}" > state/run_counter
    run="${root}/logs/run_$(printf %04d "${n}")_$(date +%Y%m%d_%H%M%S)"; mkdir -p "${run}"; echo "${run}" > state/run; cp configs/ut27.json configs/water_thrusters.json "${run}/"
    echo "Run folder: ${run}"
    if [[ -n "${instruction}" ]]; then llm_up && node_args+=(--model "${model}" --endpoint "${endpoint}" --instruction "${instruction}") || { echo "The language model did not start; use a menu goal." >&2; release_locks; rm -f state/run; exit 6; }; fi
    launch hub "${py}" jetson/px4_hub.py --port "${OSPREY2_PX4_PORT:-auto}" --run-dir "${run}"
    wait_for "${run}/hub.log" "PX4 heartbeat" 10 hub || { cat "${run}/hub.log"; echo "No PX4 heartbeat (USB cable, QGC or MicroXRCEAgent on the port?)." >&2; stop_one hub 3; release_locks; rm -f state/run; exit 4; }
    camera_args=(); [[ ",${allow}," == *",camera,"* ]] || camera_args=(--camera-binary "${root}/jetson/camera_tap.py" $("${py}" -c "import json; c = json.load(open('configs/camera_sv1_25.json'))['capture']; print('--width', c['width'], '--height', c['height'])"))
    "${edge}/record_all.sh" --detach --px4-port udpin:127.0.0.1:14601 --depth-bus 99 --allow-missing "${allow}" "${camera_args[@]}" 2>&1 | grep -v "i2c-99"
    code=${PIPESTATUS[0]}; [[ ${code} == 0 ]] || { echo "The recorder did not start (code ${code})." >&2; stop_one hub 3; release_locks; rm -f state/run; exit "${code}"; }
    "${edge}/record_all.sh" status | head -n 1 | sed -n 's/.*session //p' > state/recorder.session
    launch power "${py}" jetson/power_logger.py --run-dir "${run}"
    launch bridge "${py}" jetson/vehicle_bridge.py --site configs/site_start.json --run-dir "${run}"
    [[ ",${allow}," == *",camera,"* ]] || launch detector "${py}" jetson/stereo_detector.py --weights weights/detector.pt --camera configs/camera_sv1_25.json --frames "${OSPREY2_FRAMES}" --run-dir "${run}"
    if [[ -f "${run}/detector.log" ]] && ! wait_for "${run}/detector.log" "frames, last" 60 detector; then
      tail -n 5 "${run}/detector.log"; echo "The detector delivers no frames; not starting." >&2; stop_all; exit 8
    fi
    [[ ${send} == 1 ]] && node_args+=(--send)
    launch onboard "${py}" jetson/ut27_onboard.py --run-dir "${run}" "${node_args[@]}"
    wait_for "${run}/onboard.log" "\[ut27\] running" 60 onboard || { tail -n 20 "${run}/bridge.log" "${run}/onboard.log"; echo "UT27 did not start." >&2; stop_all; exit 7; }
    cat "${run}/onboard.log"; echo "STARTED ${run}" ;;
  stop) stop_all ;;
  status)
    for name in onboard detector bridge hub power; do if pid="$(pid_of "${name}")"; then echo "${name}: running (pid ${pid})"; else echo "${name}: stopped"; fi; done
    [[ -f state/run ]] && grep "\[ut27\]" "$(<state/run)/onboard.log" | tail -n 5 ;;
  files)
    run="$2"; find "${run}" -type f -printf '%s %p\n'
    if [[ -f "${run}/recorder_session.txt" ]]; then
      session="$(<"${run}/recorder_session.txt")"
      [[ -d "${session}/bag" && ! -f "${session}/unpacked.tar" ]] && (set +u; source /opt/ros/humble/setup.bash; python3 "${edge}/tools/unpack_sensor_bag.py" "${session}/bag" "${session}/unpacked.tar") > "${run}/unpack.log" 2>&1
      [[ -d "${session}" ]] && find "${session}" -type f -printf '%s %p\n'
    fi ;;
  latest) ls -d logs/run_* 2>/dev/null | sort | tail -n 1 | sed "s#^#${root}/#" ;;
  *) sed -n '2,11p' "$0"; exit 2 ;;
esac
