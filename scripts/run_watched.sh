#!/usr/bin/env bash
# Run a resumable benchmark command under a watchdog.
#
#   scripts/run_watched.sh <log file> <command...>
#
# Every POLL_S seconds four signs of progress are read for the command's own process group:
#   cpu       CPU time (user + system) of its processes has grown
#   gpu       one of its processes is computing on the GPU (per-process utilisation from nvidia-smi pmon)
#   log       the log file has grown
#   progress  one of the files in PROGRESS (space separated, e.g. the benchmark's output file) has changed
# One sign is enough. A GPU-bound run that uses no CPU time is therefore not stopped, and neither is a run
# that only writes results.
#
# States written to the log and to <log file>.status:
#   running        at least one sign of progress in this interval
#   compiling      the last new log lines report kernel or module compilation; the run is given COMPILE_S
#                  instead of STALL_S before it counts as stalled
#   waiting        no sign of progress yet, limit not reached
#   deadlock       no sign for the limit and every process is sleeping: process states and wait channels are
#                  written to the log, the process group is stopped and the command is started again
#   stalled        no sign for the limit while a process is still runnable (should not happen: runnable
#                  processes use CPU time): treated as deadlock
#   out-of-memory  the command ended with an error and its log shows a failed allocation, or it was killed by
#                  signal 9 without the watchdog doing it (kernel out-of-memory killer). Started again at most
#                  OOM_TRIES times, because the same configuration would fail the same way
#   failed         the command ended with another error: started again
#   completed      exit code 0. Out-of-memory messages in the log are counted and reported: the benchmark
#                  scripts record such a configuration as failed and go on
#
# Settings (environment): POLL_S=60  STALL_S=300  COMPILE_S=900  TRIES=3  OOM_TRIES=1  PROGRESS=""
#   GPU_MIN=5 (per cent utilisation that counts as GPU activity)
#   GPU_PROBE: command that prints the utilisation to use instead of nvidia-smi (for tests of this script)
# The benchmark scripts keep finished rows in their output file, so a restart continues where the last attempt
# stopped. Only the processes started here are stopped.
# Exit code: 0 completed, 1 gave up, 3 out of memory.
set -uo pipefail
LOG=$1; shift
POLL_S=${POLL_S:-60}; STALL_S=${STALL_S:-300}; COMPILE_S=${COMPILE_S:-900}; TRIES=${TRIES:-3}; OOM_TRIES=${OOM_TRIES:-1}
PROGRESS=${PROGRESS:-}; GPU_MIN=${GPU_MIN:-5}
OOM_RE='Failed to allocate|[Oo]ut of memory|CUDA_ERROR_OUT_OF_MEMORY|MemoryError|Cannot allocate memory'
COMPILE_RE='\(compiled\)|[Cc]ompil(ing|ation)|Building module|Module .* load on device'
mkdir -p "$(dirname "$LOG")"; touch "$LOG"

say() { echo "[watch] $(date +%H:%M:%S) $*" >> "$LOG"; }
status() { printf '{"time": "%s", "state": "%s", "attempt": %s, "detail": "%s"}\n' "$(date +%Y-%m-%dT%H:%M:%S)" "$1" "$try" "$2" > "$LOG.status"; }
pids() { pgrep -g "$1" 2>/dev/null; }
cpu_ticks() {                       # user + system time of every process of the group, in clock ticks
  local t=0 p v
  for p in $(pids "$1"); do
    v=$(awk '{print $14 + $15}' "/proc/$p/stat" 2>/dev/null) && t=$((t + ${v:-0}))
  done
  echo $t
}
gpu_util() {                        # highest GPU utilisation of a process of the group, per cent; 0 if none
  if [[ -n ${GPU_PROBE:-} ]]; then $GPU_PROBE 2>/dev/null | head -1; return; fi
  command -v nvidia-smi > /dev/null || { echo 0; return; }
  local mine best=0 pid sm
  mine=" $(pids "$1" | tr '\n' ' ') "
  while read -r _ pid _ sm _; do
    [[ $pid =~ ^[0-9]+$ && $sm =~ ^[0-9]+$ && $mine == *" $pid "* ]] && (( sm > best )) && best=$sm
  done < <(nvidia-smi pmon -c 1 -s u 2>/dev/null)
  echo $best
}
gpu_mem() {                         # GPU memory held by the group's processes, MiB
  command -v nvidia-smi > /dev/null || { echo 0; return; }
  local mine t=0 pid mem
  mine=" $(pids "$1" | tr '\n' ' ') "
  while IFS=', ' read -r pid mem; do
    [[ $pid =~ ^[0-9]+$ && $mine == *" $pid "* ]] && t=$((t + ${mem:-0}))
  done < <(nvidia-smi --query-compute-apps=pid,used_memory --format=csv,noheader,nounits 2>/dev/null)
  echo $t
}
own_lines() { grep -c '^\[watch\]' "$LOG" 2>/dev/null || true; }
payload_bytes() { echo $(( $(stat -c %s "$LOG") - $(grep '^\[watch\]' "$LOG" | wc -c) )); }   # log size without this script's own lines
progress_stamp() { local f s=""; for f in $PROGRESS; do s+="$(stat -c %Y.%s "$f" 2>/dev/null || echo -) "; done; echo "$s"; }
all_sleeping() {                    # true if no process of the group is runnable
  local p st
  for p in $(pids "$1"); do
    st=$(awk '{print $3}' "/proc/$p/stat" 2>/dev/null)
    [[ $st == R || $st == D ]] && return 1
  done
  return 0
}

ooms=0; try=0
for try in $(seq 1 "$TRIES"); do
  say "attempt $try: $*"
  start_line=$(wc -l < "$LOG")
  setsid "$@" >> "$LOG" 2>&1 &
  pid=$!; killed=0; idle=0
  last_cpu=$(cpu_ticks $pid); last_log=$(payload_bytes); last_prog=$(progress_stamp); last_tail=$start_line
  status running "started"
  while kill -0 $pid 2>/dev/null; do
    sleep "$POLL_S" & wait $! 2>/dev/null
    kill -0 $pid 2>/dev/null || break
    cpu=$(cpu_ticks $pid); gpu=$(gpu_util $pid); gpu=${gpu:-0}; mem=$(gpu_mem $pid); log=$(payload_bytes); prog=$(progress_stamp)
    signs=""
    (( cpu > last_cpu + POLL_S )) && signs+="cpu "                       # more than 1 % of one core
    (( gpu >= GPU_MIN )) && signs+="gpu "
    (( log > last_log )) && signs+="log "
    [[ $prog != "$last_prog" ]] && signs+="progress "
    new=$(tail -n +$((last_tail + 1)) "$LOG" | grep -v '^\[watch\]' | tail -20)
    [[ -n $new ]] && { if grep -Eq "$COMPILE_RE" <<< "$(tail -3 <<< "$new")"; then compiling=1; else compiling=0; fi; }
    last_tail=$(wc -l < "$LOG"); last_cpu=$cpu; last_log=$log; last_prog=$prog
    limit=$STALL_S; (( ${compiling:-0} )) && limit=$COMPILE_S
    if [[ -n $signs ]]; then
      idle=0; state=running; (( ${compiling:-0} )) && [[ $signs != *gpu* || $signs == *log* ]] && state=compiling
    else
      idle=$((idle + POLL_S)); state=waiting; (( ${compiling:-0} )) && state=compiling
    fi
    say "$state: signs [${signs% }], cpu ticks $cpu, gpu ${gpu} % ${mem} MiB, no progress for $idle s of $limit"
    status "$state" "signs: ${signs% }; idle ${idle} s"
    if (( idle >= limit )); then
      if all_sleeping $pid; then kind=deadlock; else kind=stalled; fi
      say "$kind: no CPU time, no GPU activity, no log output and no progress file change for $idle s. Processes (pid, parent, state, wait channel, CPU, command):"
      ps -o pid=,ppid=,stat=,wchan:22=,psr=,args= -g "$pid" 2>/dev/null | cut -c1-150 | sed 's/^/[watch]   /' >> "$LOG"
      say "stopping process group $pid"
      status "$kind" "stopping process group"
      killed=1
      kill -TERM -- -$pid 2>/dev/null; sleep 5; kill -KILL -- -$pid 2>/dev/null
      break
    fi
  done
  wait $pid; rc=$?
  oom_lines=$(tail -n +$((start_line + 1)) "$LOG" | grep -v '^\[watch\]' | grep -Ec "$OOM_RE" || true)
  if (( rc == 0 )); then
    say "completed (exit code 0)$( (( oom_lines > 0 )) && echo "; $oom_lines out-of-memory message(s) in the log: those configurations were recorded as failed by the benchmark")"
    status completed "out-of-memory messages: $oom_lines"
    exit 0
  fi
  if (( killed == 0 )) && { (( oom_lines > 0 )) || (( rc == 137 )); }; then
    ooms=$((ooms + 1))
    say "out-of-memory: exit code $rc, $oom_lines out-of-memory message(s)$( (( rc == 137 )) && echo ", killed by signal 9 (kernel out-of-memory killer?)")"
    status out-of-memory "exit code $rc"
    if (( ooms > OOM_TRIES )); then say "giving up: out of memory again after $OOM_TRIES restart(s); reduce the configuration"; exit 3; fi
    continue
  fi
  if (( killed )); then say "attempt $try stopped by the watchdog (exit code $rc)"; else say "failed: exit code $rc"; status failed "exit code $rc"; fi
done
say "gave up after $TRIES attempts"
status failed "gave up after $TRIES attempts"
exit 1
