#!/bin/bash
# Cut a release on main from the current dev branch without research/ and CLAUDE.md (run by the maintainer).
#   research/scripts/cut_release.sh v0.1.0            # commit + annotated tag on main
#   PUSH=1 research/scripts/cut_release.sh v0.1.0     # also push main and the tag
#   RETAG=1 PUSH=1 research/scripts/cut_release.sh v0.1.0
#                                                     # move an existing, not yet published tag to a new
#                                                     # main commit (force-pushes the tag, never main)
# main keeps its own history: each cut is one commit whose tree is dev's tree minus the dev-only paths.
set -euo pipefail
cd "$(dirname "$0")/../.."
VERSION=${1:?usage: $0 <version tag, e.g. v0.1.0>}
PUSH=${PUSH:-0}
RETAG=${RETAG:-0}
DEV_ONLY=(research CLAUDE.md)
DEV=$(git rev-parse --abbrev-ref HEAD)
[ "$DEV" != main ] || { echo "run from the dev branch" >&2; exit 2; }
git diff --quiet && git diff --cached --quiet || { echo "commit or stash dev changes first" >&2; exit 2; }
if git rev-parse -q --verify "refs/tags/$VERSION" >/dev/null && [ "$RETAG" != 1 ]; then
  echo "tag $VERSION exists (RETAG=1 moves it)" >&2; exit 2
fi
DEV_COMMIT=$(git rev-parse --short HEAD)
MSG="Astrobot $VERSION"
git rev-parse -q --verify "refs/tags/$VERSION" >/dev/null && MSG="Astrobot $VERSION (update)"

finished=0
trap '[ "$finished" = 1 ] || { git checkout -q -f "$DEV" && echo "stopped; back on $DEV" >&2; }' EXIT
git checkout -q main
git read-tree -u --reset "$DEV"            # main's index and work tree become dev's tree
git rm -r -q --cached "${DEV_ONLY[@]}"     # dev-only paths stay on disk, untracked on main
git diff --cached --stat | tail -3
read -rp "Release $VERSION from $DEV ($DEV_COMMIT) staged on main -- Enter to commit, Ctrl-C to abort "
git commit -q -m "$MSG

Release cut from $DEV at $DEV_COMMIT without ${DEV_ONLY[*]}."
git tag -a -f "$VERSION" -m "Astrobot $VERSION"
if [ "$PUSH" = 1 ]; then
  git push origin main
  if [ "$RETAG" = 1 ]; then git push -f origin "refs/tags/$VERSION"; else git push origin "$VERSION"; fi
fi
finished=1
git checkout -q -f "$DEV"                  # -f: the dev-only files on disk are identical to dev's
echo "Released $VERSION on main; back on $DEV."
