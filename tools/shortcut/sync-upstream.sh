#!/usr/bin/env bash
# Merges the latest CoMaps main into the current branch and re-applies Shortcut branding.
#
# Usage: tools/shortcut/sync-upstream.sh [upstream-branch]   (default: main)
#
# Conflicts in localized strings are resolved by taking upstream's version and
# re-running rebrand.sh. Shortcut-owned files (README.md, NOTICE, docs/SHORTCUT.md,
# tools/shortcut/) keep Shortcut's version. Anything else stops the script so you
# can resolve it by hand, then run: tools/shortcut/rebrand.sh && git commit
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"
UPSTREAM_URL="https://codeberg.org/comaps/comaps.git"
BRANCH="${1:-main}"

if ! git remote get-url upstream >/dev/null 2>&1; then
  git remote add upstream "$UPSTREAM_URL"
fi

if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  echo "Working tree has uncommitted changes; commit or stash them first." >&2
  exit 1
fi

git fetch upstream "$BRANCH"

if git merge --no-edit --no-ff "upstream/$BRANCH" -m "Merge CoMaps upstream ($BRANCH)"; then
  echo "Merged cleanly."
else
  echo "Resolving conflicts..."
  unresolved=()
  while IFS= read -r f; do
    case "$f" in
      android/app/src/main/res/values*/strings.xml | iphone/Maps/LocalizedStrings/* | data/welcome.html | data/copyright.html)
        git checkout --theirs -- "$f" && git add -- "$f" ;;
      README.md | NOTICE | docs/SHORTCUT.md | tools/shortcut/*)
        git checkout --ours -- "$f" && git add -- "$f" ;;
      *)
        unresolved+=("$f") ;;
    esac
  done < <(git diff --name-only --diff-filter=U)

  if [ ${#unresolved[@]} -gt 0 ]; then
    echo "Resolve these by hand, then run 'tools/shortcut/rebrand.sh && git add -A && git commit':" >&2
    printf '  %s\n' "${unresolved[@]}" >&2
    exit 1
  fi
fi

tools/shortcut/rebrand.sh
git submodule update --init --recursive

if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  git add -A
  git commit -m "Re-apply Shortcut branding after CoMaps merge"
fi
echo "Done. Review with: git log --oneline -5"
