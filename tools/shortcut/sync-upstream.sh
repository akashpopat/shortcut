#!/usr/bin/env bash
# Merges the latest CoMaps main into the current branch and re-applies Shortcut branding.
#
# Usage: tools/shortcut/sync-upstream.sh [upstream-branch]   (default: main)
#
# Conflicts in localized strings and the bundled HTML pages are resolved by taking upstream's
# version and re-running rebrand.sh (which also restores the CoMaps credit on the credits page).
# README.md, docs/SHORTCUT.md and tools/shortcut/ keep Shortcut's version.
# Everything else, including NOTICE (upstream attribution notices must be kept, Apache-2.0 4(d)),
# stops the script so you can merge it by hand, then run:
#   tools/shortcut/rebrand.sh && git add -u && git commit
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
  if ! git rev-parse -q --verify MERGE_HEAD >/dev/null; then
    echo "git merge failed before merging (see the message above); nothing was changed." >&2
    exit 1
  fi
  echo "Resolving conflicts..."
  unresolved=()
  resolve() { # $1 = ours|theirs, $2 = path
    if git checkout "--$1" -- "$2" 2>/dev/null; then
      git add -- "$2"
    elif [ "$1" = theirs ] && ! git cat-file -e "MERGE_HEAD:$2" 2>/dev/null; then
      git rm -q -- "$2"  # deleted upstream
    else
      return 1
    fi
  }
  while IFS= read -r f; do
    case "$f" in
      android/app/src/main/res/values*/strings.xml | iphone/Maps/LocalizedStrings/* | data/welcome.html | data/copyright.html)
        resolve theirs "$f" || unresolved+=("$f") ;;
      README.md | docs/SHORTCUT.md | tools/shortcut/*)
        resolve ours "$f" || unresolved+=("$f") ;;
      *)
        unresolved+=("$f") ;;
    esac
  done < <(git diff --name-only --diff-filter=U)

  if [ ${#unresolved[@]} -gt 0 ]; then
    echo "Resolve these by hand, then run 'tools/shortcut/rebrand.sh && git add -u && git commit':" >&2
    printf '  %s\n' "${unresolved[@]}" >&2
    exit 1
  fi
fi

tools/shortcut/rebrand.sh
git submodule update --init --recursive

if git rev-parse -q --verify MERGE_HEAD >/dev/null; then
  git add -u
  git commit --no-edit
elif [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  git add -u
  git commit -m "Re-apply Shortcut branding after CoMaps merge"
fi
echo "Done. Review with: git log --oneline -5"
