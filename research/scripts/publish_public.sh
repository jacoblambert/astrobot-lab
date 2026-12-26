#!/bin/bash
# Publish a release to the public repo as ONE commit per release (run by the maintainer, after cut_release.sh).
#   research/scripts/publish_public.sh v0.1.0            # build the commit, show it, push it to public main
# The commit's tree is exactly the tree of local tag <version> (main minus the dev-only paths); its only
# parent is the previous public release, so the public history is one commit per release and none of the
# development history, branches or author emails. Author and committer: the public identity below.
# The tag itself is created on the public repo by `gh release create --target` (see runs/release_0.1.sh).
set -euo pipefail
cd "$(dirname "$0")/../.."
VERSION=${1:?usage: $0 <version tag, e.g. v0.1.0>}
PUBLIC_URL=${PUBLIC_URL:-git@github.com:Open-Space-Systems/astrobot-lab.git}
export GIT_AUTHOR_NAME="Jacob Lambert" GIT_AUTHOR_EMAIL="10619580+jacoblambert@users.noreply.github.com"
export GIT_COMMITTER_NAME="$GIT_AUTHOR_NAME" GIT_COMMITTER_EMAIL="$GIT_AUTHOR_EMAIL"

TREE=$(git rev-parse "refs/tags/$VERSION^{tree}")
git remote get-url public >/dev/null 2>&1 || git remote add public "$PUBLIC_URL"
git remote set-url public "$PUBLIC_URL"
git config remote.public.tagOpt --no-tags            # never mix public tags into the dev repo's tags
PARENT=()
if git ls-remote --exit-code --heads public main >/dev/null 2>&1; then
  git fetch -q public main
  PREV=$(git rev-parse refs/remotes/public/main)
  [ "$(git rev-parse "$PREV^{tree}")" != "$TREE" ] || { echo "public main already has this tree ($PREV)"; exit 0; }
  PARENT=(-p "$PREV")
fi
for path in research CLAUDE.md; do
  ! git cat-file -e "$TREE:$path" 2>/dev/null || { echo "$path is in the tree: cut the release first" >&2; exit 2; }
done

# MSG overrides the message, e.g. for a docs-only follow-up after a release:
#   MSG="README: restore the banner" research/scripts/publish_public.sh v0.1.0
MSG=${MSG:-"Astrobot ${VERSION#v}

Open-source autonomy for lunar rovers, demonstrated in simulation. See CHANGELOG.md."}
COMMIT=$(git commit-tree "$TREE" "${PARENT[@]}" -m "$MSG")
git --no-pager log --stat --format='%H%n%an <%ae>%n%s%n' -1 "$COMMIT" | tail -5
echo "parents: ${PARENT[*]:-none (first public commit)}  files: $(git ls-tree -r --name-only "$COMMIT" | wc -l)"
read -rp "Push $COMMIT to $PUBLIC_URL main -- Enter to push, Ctrl-C to abort "
git push public "$COMMIT:refs/heads/main"
git fetch -q public main
echo "Public main is $COMMIT. Next: create the release on it (runs/release_0.1.sh publish)."
