#!/bin/bash
# Reproduces the SIL checks of docs/analysis/VALIDATION.md (V-2, V-3, V-4).
# Works in a temporary git worktree; the checkout of the caller is not touched.
#   docs/analysis/checks/sil_jardin_scan.sh history   # jardin result on every phase-7 commit touching code
#   docs/analysis/checks/sil_jardin_scan.sh seeds     # jardin over seeds 1..11 and 12345 at HEAD
#   docs/analysis/checks/sil_jardin_scan.sh bound     # same failing seeds with gnd_ey_max 0.30 / 0.50 (SIL only)
set -u
MODE=${1:-seeds}
REPO=$(git rev-parse --show-toplevel)
WT=$(mktemp -d)/wt
git -C "$REPO" worktree add -q --detach "$WT" HEAD
trap 'git -C "$REPO" worktree remove --force "$WT"' EXIT
jardin() { awk '/^jardin/{f=1} f' | grep -E 'RECOVER|FAULT|closure|jardin: ' | tr -s ' ' | tr '\n' ' '; }
build() { make -s -C "$WT/test" clean >/dev/null 2>&1; make -s -C "$WT/test" sim_vehicle >/dev/null 2>&1; }
case "$MODE" in
history)
  for c in $(git -C "$REPO" rev-list --reverse --first-parent 3e3c887^..HEAD -- Challenge_TestHC/Core test); do
    git -C "$WT" checkout -q --detach "$c"
    if build; then r=$(cd "$WT/test" && ./sim_vehicle | jardin); else r="BUILD-FAIL"; fi
    echo "$(git -C "$REPO" log -1 --format='%h %ad' --date=short "$c") | $r"
  done ;;
seeds)
  build || exit 1
  for sd in 1 2 3 4 5 6 7 8 9 10 11 12345; do echo "seed $sd: $(cd "$WT/test" && ./sim_vehicle $sd | jardin)"; done ;;
bound)
  # SIL-only experiment: allow the jardin run to override gnd_ey_max (621) from the environment.
  sed -i 's|if (c == &course_jardin) { (void)par_set(808U, 0.20f); }|if (c == \&course_jardin) { (void)par_set(808U, 0.20f); if (getenv("EYMAX")) (void)par_set(621U, (float)atof(getenv("EYMAX"))); }|' "$WT/test/sim_vehicle.c"
  grep -q '<stdlib.h>' "$WT/test/sim_vehicle.c" || sed -i '1a #include <stdlib.h>' "$WT/test/sim_vehicle.c"
  build || exit 1
  for e in 0.15 0.30 0.50; do for sd in 1 6 8 11 12345; do
    echo "gnd_ey_max $e seed $sd: $(cd "$WT/test" && EYMAX=$e ./sim_vehicle $sd | jardin)"; done; done ;;
esac
