#!/usr/bin/env bash
# room.sh - which saved site is on the robot. The package ships no site: open your own with `room new NAME` first.
#   bash scripts/mr.sh room | bash scripts/mr.sh room new NAME | bash scripts/mr.sh room save NAME | bash scripts/mr.sh room use NAME
#   (no argument)  list the sites saved under config/ and say which map is on the robot
#   new NAME       start on a room that is not mapped yet: config/NAME is created if it does not exist (it must not
#                  hold a map), and the map, the keep-out areas and the state on the robot are moved aside as
#                  <file>.bak_<stamp>. Then `site table_h M` and `survey new` - see references/mapping.md, "Build the map
#                  of your room".
#   save NAME      the other way round: copy the site that is on the robot into config/NAME (a directory that already
#                  holds a map is left alone). Nothing on the robot changes.
#   use NAME       put the saved site NAME on the robot (a site is config/NAME, or config/site_NAME):
#                  map.npz, map.json, nogo.json -> $R1_NX_MR_HOME/data,
#                  state.json (places, bin, door measurements) -> $R1_NX_MR_HOME/state.json.
#                  The files already there are kept as <file>.bak_<stamp>. No motion, no recording needed.
#                  The site is checked on the laptop first (map.npz, map.json and state.json must be there, or nothing
#                  is sent). The files are then taken from the package copy on the robot ($R1_NX_PKG/config/NAME): it
#                  must hold every file the laptop has, or nothing is touched. All of them are staged next to the
#                  files in use before the first of those is moved; from that first move on, anything that fails puts
#                  the previous files back and removes the new ones (2026-12-18: before, a failure half way through
#                  the moves left a mixture of two rooms). So after the command the robot has either the whole site
#                  or the one it had before - unless the rollback itself could not put a file back (the result says
#                  so) or the robot became unreachable in the middle of the swap (then check with `mr.sh room`
#                  before driving). A site without nogo.json on the robot has no keep-out areas: the ones on the
#                  robot are then removed (kept as nogo.json.bak_<stamp>).
#                  What the hands hold is taken over from the state on the robot (this command never resets it).
#                  The robot then knows a room it has measured: its places and the map frame are the ones saved with
#                  it. `mr.sh here NAME` still has to put the robot on the map after a power cycle (NAME = a place you
#                  marked in that site).
#   The site files are on the robot inside the package (scripts/deploy.sh copies src/ and config/ there), so this
#   script only runs a few commands on the robot.
#   R1_DRY=1: print what would be sent; nothing is sent.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$HERE/_nx_common.sh"

room_dir() {      # NAME -> the directory below config/ (config/NAME, or config/site_NAME when only that one exists); nothing if unknown
  [ -d "$R1_ROOT/config/$1" ] && { printf '%s' "$1"; return; }
  [ -d "$R1_ROOT/config/site_$1" ] && printf '%s' "site_$1"
}
list() {
  for d in "$R1_ROOT"/config/*/; do
    [ -f "$d/state.json" ] || continue
    n="$(basename "$d")"
    printf '  %-12s (mr.sh room use %s)\n' "$n" "$(printf '%s' "$n" | sed 's/^site_//')"
  done
}
usage() { echo "usage: mr.sh room | mr.sh room new NAME | mr.sh room save NAME | mr.sh room use NAME" >&2; exit 2; }

sub="${1:-}"
case "$sub" in use|new|save) ;; "") ;; *) usage ;; esac
if [ -z "$sub" ]; then
  echo "sites saved under config/ (the package ships none - 'mr.sh room new NAME' opens an empty one to map yourself):"; list
  echo "on the robot ($R1_NX_MR_HOME):"
  if [ -n "${R1_DRY:-}" ]; then echo "--- [dry] would ask the robot which map it has; nothing is sent"; exit 0; fi
  r1_need_login
  tmp="${TMPDIR:-/tmp}/r1room_$$.sh"
  { r1_hdr; cat <<'XEOF'
ls -la --time-style=+%m-%d_%H:%M "$R1D_MR_HOME/data/map.npz" "$R1D_MR_HOME/data/map.json" "$R1D_MR_HOME/data/nogo.json" "$R1D_MR_HOME/state.json" 2>&1 | awk '{print "  " $6, $7, $5, $8}'
python3 - "$R1D_MR_HOME" <<'MRSITE'
import json, os, sys
h = sys.argv[1]
try:
    st = json.load(open(os.path.join(h, "state.json"))); mp = json.load(open(os.path.join(h, "data", "map.json")))
    print("  %d surveys in the map | %d places: %s | bin %s" % (mp.get("n_surveys", 0), len(st.get("places") or {}),
          " ".join(sorted((st.get("places") or {}).keys())), st.get("bin")))
except Exception as e:
    print("  no site on the robot yet:", e)
MRSITE
XEOF
  } | tr -d '\r' > "$tmp"
  out=$(timeout 60 bash "$HERE/nxs.sh" "$tmp" 40 < /dev/null 2>&1 | grep -vE '^\[rc=0\]$|^[[:space:]]*$')
  rm -f "$tmp"
  printf '%s\n' "$out"
  case "$out" in
    *"[rc="*|*"r1: set"*|*"NOT OUR NX"*) echo "mr.sh room: the robot did not answer - nothing above is the robot's state" >&2; exit 1 ;;
  esac
  exit 0
fi

name="${2:-}"; [ -n "$name" ] || usage
[[ "$name" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "room: NAME is letters, digits, _ and - only" >&2; exit 2; }
stamp=$(date +%m%d_%H%M%S)
tmp="${TMPDIR:-/tmp}/r1room_$$.sh"

if [ "$sub" = use ]; then
  dir="$(room_dir "$name")"
  [ -n "$dir" ] || { echo "room: no site '$name' in $R1_ROOT/config (see: mr.sh room; an empty one: mr.sh room new $name)" >&2; exit 2; }
  miss=""
  for f in map.npz map.json state.json; do [ -f "$R1_ROOT/config/$dir/$f" ] || miss="$miss $f"; done
  [ -z "$miss" ] || { echo "room: config/$dir is not a complete site - missing:$miss - nothing was sent (a site that is not mapped yet: mr.sh room new $name, then references/mapping.md \"Build the map of your room\")" >&2; exit 2; }
  # the files come from the package copy on the robot ($R1_NX_PKG/config/$dir): every file the laptop has must be
  # there too (2026-12-18: the old code decided on the laptop whether the site has keep-out areas and never looked
  # at the copy it was about to install)
  need="map.npz map.json state.json"; [ -f "$R1_ROOT/config/$dir/nogo.json" ] && need="$need nogo.json"
  cat > "$tmp" <<EOF
set -e
# 2026-12-21: M and C are quoted where they are set AND wherever they are used (a robot-side home with a blank in it
# used to be split into two words by mkdir / cp / ls)
M=$(r1_quote "$R1_NX_MR_HOME"); S=$stamp; C=$(r1_quote "$R1_NX_PKG")/config/$dir
mkdir -p "\$M/data"
# whatever happens below, no staged file is left behind
trap 'rm -f "\$M/data"/.new_\$S.* "\$M/state.json".new_\$S' EXIT
for f in $need; do
  if [ ! -s "\$C/\$f" ]; then echo "ROOM FAILED: the site on the robot (\$C) has no \$f, which config/$dir has on the laptop - the room on the robot is unchanged (put the site on the robot first: bash scripts/deploy.sh)"; exit 1; fi
done
# 1. stage every file next to the ones in use: nothing in use is touched before all of them are there
for f in map.npz map.json; do cp -p "\$C/\$f" "\$M/data/.new_\$S.\$f"; done
cp -p "\$C/state.json" "\$M/state.json.new_\$S"
# keep-out areas: decided HERE, from the directory the files come from
if [ -s "\$C/nogo.json" ]; then cp -p "\$C/nogo.json" "\$M/data/.new_\$S.nogo.json"; NOGO=yes; else NOGO=no; fi
for f in "\$M/data/.new_\$S.map.npz" "\$M/data/.new_\$S.map.json" "\$M/state.json.new_\$S"; do
  [ -s "\$f" ] || { echo "ROOM FAILED: \$f was not copied - the room on the robot is unchanged"; exit 1; }
done
# 2. swap: the old files are kept as <file>.bak_<stamp>. From the first mv on, a failure puts everything back
# (2026-12-18: the swap was a bare sequence of mv, so a failure half way left a mixture of two rooms).
# away = the files moved aside so far, inst = the new files put in place so far; both are lists of fixed tokens
# (d/<name> = under data/, s/<name> = under \$M) so that a path with a blank is never split
# 2026-12-21: the \$M above has to stay escaped - this heredoc is expanded by the laptop shell, and an unescaped
# reference to it in that comment made the script fail with "M: unbound variable" (set -u) before the remote script
# was written at all
away=""; inst=""
rollback() {
  [ -n "\$away\$inst" ] || return 0
  set +e     # the rollback itself must run to the end, whatever fails on the way
  echo "ROOM FAILED: the switch broke off after the first move - putting the previous files back"
  for t in \$inst; do
    case "\$t" in d/*) rm -f "\$M/data/\${t#d/}" ;; s/*) rm -f "\$M/\${t#s/}" ;; esac
  done
  lost=0
  for t in \$away; do
    case "\$t" in d/*) p="\$M/data/\${t#d/}" ;; s/*) p="\$M/\${t#s/}" ;; esac
    if [ -f "\$p.bak_\$S" ]; then mv "\$p.bak_\$S" "\$p" || lost=1; elif [ ! -f "\$p" ]; then lost=1; fi
  done
  if [ "\$lost" = 0 ]; then echo "ROOM FAILED: the room on the robot is unchanged"
  else echo "ROOM FAILED: a previous file could NOT be put back - the robot holds a mixture of two rooms (the files moved aside are *.bak_\$S): check with 'mr.sh room' before driving"; fi
}
trap 'rc=$?; rm -f "\$M/data"/.new_\$S.* "\$M/state.json".new_\$S; rollback; exit \$rc' EXIT
for f in map.npz map.json nogo.json; do
  if [ -f "\$M/data/\$f" ]; then mv "\$M/data/\$f" "\$M/data/\$f.bak_\$S" && away="\$away d/\$f"; fi
done
if [ "\$NOGO" = yes ]; then mv "\$M/data/.new_\$S.nogo.json" "\$M/data/nogo.json" && inst="\$inst d/nogo.json"; fi
mv "\$M/data/.new_\$S.map.npz" "\$M/data/map.npz" && inst="\$inst d/map.npz"
mv "\$M/data/.new_\$S.map.json" "\$M/data/map.json" && inst="\$inst d/map.json"
if [ -f "\$M/state.json" ]; then mv "\$M/state.json" "\$M/state.json.bak_\$S" && away="\$away s/state.json"; fi
mv "\$M/state.json.new_\$S" "\$M/state.json" && inst="\$inst s/state.json"
if [ "\$NOGO" != yes ]; then echo "  this room has no keep-out areas: the nogo.json on the robot was removed (kept as nogo.json.bak_\$S if there was one)"; fi
python3 - "\$M" "\$S" "$name" <<'MRSITE'
import json, os, sys
h, stamp, name = sys.argv[1], sys.argv[2], sys.argv[3]
p = os.path.join(h, "state.json")
st = json.load(open(p)); mp = json.load(open(os.path.join(h, "data", "map.json")))
kept = ""
try:                                    # what a hand holds is a fact about the robot now, not about the room: keep it
    old = json.load(open(p + ".bak_" + stamp))
    if any((old.get("hold") or {}).values()):
        st["hold"] = old["hold"]; kept = " | what the hands hold was kept"
except Exception:
    pass
t = p + ".new"
json.dump(st, open(t, "w"), indent=1)
os.replace(t, p)
print("ROOM DONE %s | %d surveys in the map | %d places: %s | bin %s%s" % (name, mp.get("n_surveys", 0), len(st.get("places") or {}),
      " ".join(sorted((st.get("places") or {}).keys())), st.get("bin"), kept))
MRSITE
# 2026-12-18: the trap above would roll a finished switch back when the script ends - from here on it only cleans up
trap 'rm -f "\$M/data"/.new_\$S.* "\$M/state.json".new_\$S' EXIT
EOF
  if [ -n "${R1_DRY:-}" ]; then echo "--- [dry] would send:"; cat "$tmp"; rm -f "$tmp"; exit 0; fi
  r1_need_login
  out=$(timeout 60 bash "$HERE/nxs.sh" "$tmp" 40 < /dev/null 2>&1 | grep -vE '^\[rc=0\]$|^[[:space:]]*$')
  rm -f "$tmp"
  [ -z "$out" ] || printf '%s\n' "$out"
  case "$out" in
    *"ROOM DONE"*) exit 0 ;;
  esac
  # the remote script stops at the first failed copy (set -e) and says ROOM FAILED; a timeout, a lost connection or a
  # refused login prints no ROOM DONE at all: either way the caller must not go on as if the room had been switched
  # (a ROOM FAILED line from the robot means the files were put back; without any line nothing is known - a lost
  # connection in the middle of the swap cannot be undone from here)
  echo "room: use $name FAILED - the robot did not confirm ROOM DONE (the reason is in the lines above, if there are any): the robot-side script says the room is unchanged when it says ROOM FAILED; with no line at all (timeout / lost connection) the site may be only partly switched - check with 'mr.sh room' before driving" >&2
  exit 1
fi

if [ "$sub" = new ]; then
  dir="$(room_dir "$name")"
  if [ -n "$dir" ] && [ -f "$R1_ROOT/config/$dir/map.npz" ]; then
    echo "room: config/$dir already holds a map - put it on the robot with 'mr.sh room use $name'; to map that site again use 'survey fresh' / 'survey room' on the robot" >&2; exit 2
  fi
  [ -n "$dir" ] || dir="$name"
  cat > "$tmp" <<EOF
set -e
M=$(r1_quote "$R1_NX_MR_HOME"); S=$stamp
mkdir -p "\$M/data"
for f in map.npz map.json nogo.json; do
  [ -f "\$M/data/\$f" ] && mv "\$M/data/\$f" "\$M/data/\$f.bak_\$S"
done
[ -f "\$M/state.json" ] && mv "\$M/state.json" "\$M/state.json.bak_\$S"
echo "ROOM NEW $name | no map, no keep-out areas and no saved places on the robot now (the old ones are kept as *.bak_\$S)"
echo "  next: site table_h M (the table top in metres above the floor), then survey new - see references/mapping.md, \"Build the map of your room\""
EOF
  if [ -n "${R1_DRY:-}" ]; then echo "--- [dry] would create config/$dir if it does not exist, and send:"; cat "$tmp"; rm -f "$tmp"; exit 0; fi
  mkdir -p "$R1_ROOT/config/$dir" || { rm -f "$tmp"; exit 2; }
  r1_need_login
  # 2026-12-18: the command ended with an unconditional `exit 0` whatever the robot said (a timeout, a lost
  # connection or a failed mv looked like a new room). The robot-side script must print its ROOM NEW line.
  out=$(timeout 60 bash "$HERE/nxs.sh" "$tmp" 40 < /dev/null 2>&1 | grep -vE '^\[rc=0\]$|^[[:space:]]*$')
  rm -f "$tmp"
  [ -z "$out" ] || printf '%s\n' "$out"
  case "$out" in
    *"ROOM NEW"*) exit 0 ;;
  esac
  echo "room: new $name FAILED - the robot did not confirm ROOM NEW (the reason is in the lines above, if there are any): the files on the robot may not have been moved aside - check with 'mr.sh room' before mapping" >&2
  exit 1
fi

# save NAME: the room on the robot -> config/NAME (the robot is only read)
dir="$(room_dir "$name")"; [ -n "$dir" ] || dir="$name"
dst="$R1_ROOT/config/$dir"
if [ -f "$dst/map.npz" ] || [ -f "$dst/state.json" ]; then
  echo "room: config/$dir already holds a site - save under another NAME (or move that directory away first)" >&2; exit 2
fi
if [ -n "${R1_DRY:-}" ]; then
  echo "--- [dry] would fetch $R1_NX_MR_HOME/data/{map.npz,map.json,nogo.json} and $R1_NX_MR_HOME/state.json into config/$dir; nothing is sent"; exit 0
fi
r1_need_login
tmpd="${TMPDIR:-/tmp}/r1roomsave_$$"; mkdir -p "$tmpd"
NX_TIMEOUT=120 r1_pycmd "$HERE/nx_get.py"
timeout 120 "${R1_CMD[@]}" "$R1_NX_HOST" "$(r1_nxrel "$R1_NX_MR_HOME")/data/map.npz" "$(r1_nxrel "$R1_NX_MR_HOME")/data/map.json" \
  "$(r1_nxrel "$R1_NX_MR_HOME")/data/nogo.json" "$(r1_nxrel "$R1_NX_MR_HOME")/state.json" "$(r1_path "$tmpd")" < /dev/null 2>&1 | grep -vE '^\[rc=[0-9]+\]$|^[[:space:]]*$'
miss=""
for f in map.npz map.json state.json; do [ -s "$tmpd/$f" ] || miss="$miss $f"; done
if [ -n "$miss" ]; then
  rm -rf "$tmpd"
  echo "room: the robot has no complete site to save - missing:$miss (map the room first: references/mapping.md, \"Build the map of your room\")" >&2; exit 1
fi
mkdir -p "$dst"
for f in map.npz map.json state.json nogo.json; do [ -s "$tmpd/$f" ] && cp -p "$tmpd/$f" "$dst/$f"; done
rm -rf "$tmpd"
[ -s "$dst/nogo.json" ] || echo "  no keep-out areas on the robot: config/$dir has no nogo.json (room use removes the ones on the robot)"
echo "ROOM SAVED $name -> config/$dir | $(ls "$dst" | tr '\n' ' ')"
