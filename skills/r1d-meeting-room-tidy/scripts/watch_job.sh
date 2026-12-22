#!/usr/bin/env bash
# watch_job.sh - the main session's eye on a sub-agent (2026-11-26 night; operator: "可以加上检查"). Rewritten 2026-11-30
# night after two things nobody noticed for minutes: the controller released the robot and the agent's first command was
# refused (5 min, the operator asked why nothing moved); an agent lost its connection with a hand held out at the light
# switch
#
# Run it IN THE BACKGROUND right after a job is handed to a sub-agent (stop the one of the job before first):
#     bash scripts/watch_job.sh [LOOK_EVERY_MIN] [WHO] [FIRST_S]      (from the skill root, or by absolute path)
#         LOOK_EVERY_MIN  a look every so many minutes (default 12; not a time limit)
#         WHO             the name the sub-agent puts in MR_WHO (default: anyone but `main`)
#         FIRST_S         seconds the agent has for its first command (default 75: an agent that was pre-warmed and got
#                         its start message. An agent that still has to read its documents: 240)
# It reads runs/cmd_live.log (one line per robot command, written by mr.sh) from NOW on, and the marks mr.sh
# leaves in runs/ (cmd_seen_<who>: touched by every call; cmd_busy_<pid>: a command that is running). It EXITS -
# which wakes the main session - with one line saying why:
#     WATCH: released / fault / stop   a result line with MOTOR FAULT / STOPPED BY OPERATOR / Traceback / not engaged /
#                                      RECORDING NOT RUNNING, or the result of a `stop` (STOP DONE / STOP FAILED, written
#                                      by scripts/mr.sh) -> status + rec-status now (not engaged, FAULTS []: start, down)
#                                      Seen whoever sent the command: it is the robot's state, not the agent's doing
#                                      (so is "no result line" below). The three counting verdicts - same failure
#                                      twice, three failures, measuring a lot - look at the sub-agent's commands only:
#                                      the manager's own ones used to wake it (2026-12-21)
#     WATCH: no first command          nothing from the sub-agent FIRST_S seconds after this watch began
#     WATCH: quiet                     no command from the sub-agent for 90 s and none running (WATCH_QUIET_S changes the 90).
#                                      It says how long, what the last command was, and whether the robot was left WAITING
#                                      with a hand out at something (then look at once: a hand held out heats up)
#     WATCH: same failure twice        the identical command (verb and arguments) failed twice in a row
#     WATCH: three failures            the same verb failed three times in a row, whatever the arguments
#                                      "Failed" = FAILED, or a DONE that did not work: NOT HELD, NOT CLOSED, DID NOT OPEN, edges not understood,
#                                      STOPPED: ... (anything but STOPPED: SHUT). door verbs are told apart by their second word.
#                                      Also failures: kept back, NOT at the wall, NO CONTACT, still holding, did not arrive, NOT in the hand.
#                                      Looks and measurements (view front status rec-status stats point keep mark dry thing scan site
#                                      here wall nogo stops bin) are not actions: they neither fail nor break the "in a row"
#     WATCH: no result line            a command ended without a result line (cut off by the Bash tool's timeout? the robot
#                                      may still be moving - status)
#     WATCH: measuring a lot           more than 14 point / near / site / scan / shift since the start
#     WATCH: look                      LOOK_EVERY_MIN minutes passed - not a time limit, just a look
# It never sends anything to the robot. After looking, start it again if the job is still running.
#     bash watch_job.sh --classify [WHO] < LINES     offline check of the rules that read result lines (prints the verdict;
#                                     WHO = the job name as above; without it anyone but `main` is counted)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUNS="${WATCH_RUNS:-$(cd "$HERE/.." && pwd)/runs}"
LOG="$RUNS/cmd_live.log"
QUIET="${WATCH_QUIET_S:-90}"

classify() {      # stdin = log lines since the watch began -> one verdict line, or nothing; $1 = WHO ("" = anyone but `main`)
  # 2026-12-21: the counting verdicts are about the watched agent only - the manager's own measurements and failures
  # used to wake it and to pre-empt "no first command". A fault / stop / no-result line is read whoever sent it.
  awk -F' [|] ' -v w="${1:-}" '
    /MOTOR FAULT|STOPPED BY OPERATOR|Traceback|not engaged|RECORDING NOT RUNNING|STOP DONE|STOP FAILED/ { if (!fault) fault = $0 }
    /NO RESULT LINE/ { if (!nores) nores = $0 }
    { if (w != "" ? $2 != w : $2 == "main") next
      split($4, a, " "); v = a[1]
      if (v ~ /^(point|near|site|scan|shift)$/) meas++
      if (v ~ /^(view|front|status|rec-status|stats|point|keep|mark|dry|thing|scan|site|here|wall|nogo|stops|bin)$/) next
      if (v == "door" && a[2] != "") v = v "_" a[2]
      r = ""; for (i = 5; i <= NF; i++) r = r " | " $i
      bad = (r ~ /FAILED|NOT HELD|NOT CLOSED|DID NOT OPEN|edges not understood|kept back|NOT at the wall|NO CONTACT|still holding|did not arrive|NOT in the hand/) || (r ~ /STOPPED: / && r !~ /STOPPED: SHUT/)
      n++; V[n] = v; C[n] = $4; B[n] = bad }
    END {
      if (fault) { print "WATCH: released / fault / stop line -> status + rec-status now | " substr(fault, 1, 230); exit }
      if (nores) { print "WATCH: no result line (cut off by a timeout? the robot may still be moving -> status) | " substr(nores, 1, 200); exit }
      if (n >= 2 && B[n] && B[n-1] && C[n] == C[n-1]) { print "WATCH: same failure twice (identical command: " C[n] ")"; exit }
      if (n >= 3 && B[n] && B[n-1] && B[n-2] && V[n] == V[n-1] && V[n] == V[n-2]) { print "WATCH: three failures in a row (" V[n] ", arguments changed)"; exit }
      if (meas > 14) { print "WATCH: measuring a lot (" meas " point / near / site / scan / shift)"; exit }
    }'
}
if [ "${1:-}" = "--classify" ]; then classify "${2:-}"; exit 0; fi

EVERY=$(( ${1:-12} * 60 ))
WHO="${2:-}"
# 2026-12-21: the mark file name mr.sh writes for this job (same sanitizing as scripts/mr.sh: WHOF=...)
WHOM="${WHO//[^A-Za-z0-9_]/_}"
FIRST="${3:-75}"
touch "$LOG"
n0=$(wc -l < "$LOG")
t0=$(date +%s); tlast=$t0; nseen=0; first=0
mine() {          # the lines of the sub-agent among the new ones
  if [ -n "$WHO" ]; then awk -F' [|] ' -v w="$WHO" '$2 == w'; else awk -F' [|] ' '$2 != "main"'; fi
}
show() { echo "--- commands since this watch began:"; tail -n +$(( n0 + 1 )) "$LOG" | tail -25 | cut -c1-300; }
running() {       # the sub-agent's commands that are running now (a mark older than the command may take is a leftover)
  local f ts tt who rest any=1
  for f in "$RUNS"/cmd_busy_*; do
    [ -f "$f" ] || continue
    read -r ts tt who rest < "$f" || continue
    case "$ts$tt" in ""|*[!0-9]*) continue ;; esac
    if [ -n "$WHO" ]; then [ "$who" = "$WHO" ] || continue; else [ "$who" != main ] || continue; fi
    if [ $(( ts + tt )) -gt "$now" ]; then echo "    running for $(( now - ts )) s: $who | $rest"; any=0; fi
  done
  return $any
}
seen() {          # the newest touch of a cmd_seen mark of the sub-agent (every mr.sh call leaves one, also keep / dry)
  local f m best=0
  # 2026-12-21: mr.sh names the mark after MR_WHO with every character outside A-Za-z0-9_ replaced by "_"
  # (scripts/mr.sh: WHOF="${MR_WHO//[^A-Za-z0-9_]/_}"). Comparing the raw name found nothing for a job name with a
  # hyphen, a blank or Chinese characters - exactly the names the jobs use (MR_WHO=<活名>) - so `keep` / `dry`
  # calls that write no log line were not seen and the watcher could say "no first command" / "quiet" wrongly.
  for f in "$RUNS"/cmd_seen_*; do
    [ -f "$f" ] || continue
    if [ -n "$WHO" ]; then [ "$f" = "$RUNS/cmd_seen_$WHOM" ] || continue; else [ "$f" != "$RUNS/cmd_seen_main" ] || continue; fi
    m=$(stat -c %Y "$f" 2>/dev/null || echo 0); [ "$m" -gt "$best" ] && best=$m
  done
  echo "$best"
}
while :; do
  sleep "${WATCH_STEP_S:-10}"
  now=$(date +%s)
  new=$(tail -n +$(( n0 + 1 )) "$LOG")
  its=$(printf '%s\n' "$new" | mine)
  n=$(printf '%s' "$its" | grep -c .)
  if [ "$n" -gt "$nseen" ]; then nseen=$n; tlast=$now; first=1; fi
  s=$(seen); if [ "$s" -ge "$t0" ] && [ "$s" -gt 0 ]; then first=1; [ "$s" -gt "$tlast" ] && tlast=$s; fi
  run=$(running) && { tlast=$now; first=1; }
  v=$(printf '%s\n' "$new" | classify "$WHO")
  if [ -n "$v" ]; then echo "$v"; show; exit 0; fi
  if [ "$first" = 0 ] && [ $(( now - t0 )) -gt "$FIRST" ]; then
    echo "WATCH: no first command from the sub-agent ${WHO:+($WHO) }in $(( now - t0 )) s - is it running? blocked by a permission prompt? did its first command go to the robot at all? (status)"; show; exit 0
  fi
  if [ "$first" = 1 ] && [ -z "$run" ] && [ $(( now - tlast )) -gt "$QUIET" ]; then
    last=$(printf '%s\n' "$its" | tail -1 | cut -c1-260)
    echo "WATCH: quiet - no command from the sub-agent for $(( now - tlast )) s and none running | last: ${last:-none}"
    case "$last" in *WAITING*) echo "    THE ROBOT WAS LEFT WAITING WITH A HAND OUT (the last result says WAITING): look at the agent NOW - lost connection? stuck? If it does not answer: TaskStop it, then pick back / door crel / into ... back as the job needs, then down" ;; esac
    show; exit 0
  fi
  if [ $(( now - t0 )) -gt "$EVERY" ]; then echo "WATCH: look - $(( (now - t0) / 60 )) min since the last look (not a limit)"; [ -n "$run" ] && echo "$run"; show; exit 0; fi
done
