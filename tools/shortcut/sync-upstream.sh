#!/usr/bin/env bash
# Brings new CoMaps commits onto the current branch by cherry-picking them one by one, then re-applies
# Shortcut branding. `main` requires linear history, so upstream is never merged.
#
# Usage: tools/shortcut/sync-upstream.sh [options] [upstream-ref]     (default ref: upstream/main)
#   --dry-run      list what would be picked or skipped; change nothing
#   --no-fetch     don't fetch the upstream remote first
#   -h, --help     show this help
#
# Environment:
#   SHORTCUT_COMMIT_TRAILER   text appended, after a blank line, to the Shortcut commit the script creates at
#                             the end (for example Co-Authored-By lines)
#
# How it works
# - tools/shortcut/UPSTREAM_SYNCED holds the last upstream commit already synced. The script picks
#   `git rev-list --reverse --no-merges <synced>..<upstream-ref>` in that order with `git cherry-pick -x`, so
#   upstream authors stay the authors and every commit names the upstream commit it came from.
# - Upstream merge commits are skipped: the commits on both sides of a merge are already in that list, so a
#   merge only adds something if it resolved conflicts by hand ("evil merge"). Picking it with `-m 1` would
#   re-apply the whole merged side on top of the commits already picked. Instead each merge is checked with
#   `git show --remerge-diff`, and a merge with changes of its own makes the script stop before picking
#   anything, so it can be ported by hand (rerun with --allow-evil-merges once that is done).
# - Skipped: commits patch-equivalent to a commit on this branch (`git cherry`), commits already picked
#   (found by their "(cherry picked from commit ...)" line, so a rerun after a manual fix continues where it
#   stopped), and commits that become empty because the change is already here (e.g. ported earlier by hand).
# - Conflicts resolved automatically; each adds "Ported-by: Shortcut. Conflict resolution: ..." to the message:
#     localized strings (android/app/src/main/res/values*/strings.xml, iphone/Maps/LocalizedStrings/*) and the
#     bundled HTML pages (data/welcome.html, data/copyright.html): conflicting hunks take upstream's text and
#     changes that merge cleanly are kept; rebrand.sh re-applies the name at the end. The script stops if a
#     string key that Shortcut added would be lost;
#     README.md, docs/SHORTCUT.md and tools/shortcut/: keep Shortcut's version.
#   Anything else, including NOTICE (upstream attribution notices must be kept, Apache-2.0 4(d)), stops the
#   script with instructions.
# - At the end: rebrand.sh, then one Shortcut commit with the branding changes (if any) and the new
#   UPSTREAM_SYNCED, and a summary. The working tree is left clean.
set -euo pipefail

usage() { sed -n '2,/^set -euo/{/^set -euo/d;s/^# \{0,1\}//;p;}' "$0"; }

ARGS=() # for the "rerun" hint
for a in "$@"; do [ "$a" = --no-fetch ] || ARGS+=("$a"); done
DRY_RUN=0
FETCH=1
ALLOW_EVIL=0
TARGET=""
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) DRY_RUN=1 ;;
    --no-fetch) FETCH=0 ;;
    --allow-evil-merges) ALLOW_EVIL=1 ;;
    -h | --help) usage; exit 0 ;;
    -*) echo "Unknown option: $1" >&2; exit 2 ;;
    *) TARGET="$1" ;;
  esac
  shift
done
TARGET="${TARGET:-upstream/main}"

cd "$(git rev-parse --show-toplevel)"
UPSTREAM_URL="https://codeberg.org/comaps/comaps.git"
SYNCED_FILE="tools/shortcut/UPSTREAM_SYNCED"

if ! git remote get-url upstream >/dev/null 2>&1; then
  git remote add upstream "$UPSTREAM_URL"
fi
if git rev-parse -q --verify CHERRY_PICK_HEAD >/dev/null; then
  echo "A cherry-pick is in progress. Finish it ('git cherry-pick --continue') or abort it, then rerun." >&2
  exit 1
fi
if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  echo "Working tree has uncommitted changes; commit or stash them first." >&2
  exit 1
fi
if [ "$FETCH" = 1 ]; then
  case "$TARGET" in
    upstream/*) git fetch upstream "${TARGET#upstream/}" ;;
  esac
fi

[ -f "$SYNCED_FILE" ] || { echo "Missing $SYNCED_FILE (the last synced upstream commit)." >&2; exit 1; }
SYNCED="$(git rev-parse --verify "$(tr -d '[:space:]' <"$SYNCED_FILE")^{commit}")"
TIP="$(git rev-parse --verify "$TARGET^{commit}")"
START="$(git rev-parse HEAD)"
if ! git merge-base --is-ancestor "$SYNCED" "$TIP"; then
  echo "$SYNCED_FILE ($SYNCED) is not an ancestor of $TARGET. Was upstream rewritten?" >&2
  exit 1
fi
if [ "$SYNCED" = "$TIP" ]; then
  echo "Already in sync with $TARGET ($(git rev-parse --short "$TIP"))."
  exit 0
fi

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

# Upstream commits already on this branch: patch-equivalent ones ("-" in git cherry) and earlier picks.
git cherry HEAD "$TIP" "$SYNCED" | sed -n 's/^- //p' >"$WORK/equivalent"
git log --format=%B "$TIP..HEAD" | sed -n 's/^(cherry picked from commit \([0-9a-f]\{40\}\))$/\1/p' >"$WORK/picked"

todo=() skip_equiv=() skip_picked=() skip_empty=() skip_resolved_empty=() done_list=() resolved_list=() merges=() evil_merges=()
while read -r sha; do
  if grep -qx "$sha" "$WORK/picked"; then
    skip_picked+=("$sha")
  elif grep -qx "$sha" "$WORK/equivalent"; then
    skip_equiv+=("$sha")
  else
    todo+=("$sha")
  fi
done < <(git rev-list --reverse --no-merges "$SYNCED..$TIP")
while read -r sha; do
  merges+=("$sha")
  if [ -n "$(git show --remerge-diff --format= "$sha")" ]; then evil_merges+=("$sha"); fi
done < <(git rev-list --reverse --merges "$SYNCED..$TIP")

line() { git log -1 --format='%h %s' "$1"; }
list() { # $1 = title, rest = commits
  local title="$1" s
  shift
  echo "$title: $#"
  for s in "$@"; do echo "  $(line "$s")"; done
}
summary() {
  echo
  echo "== Sync summary: upstream $(git rev-parse --short "$SYNCED")..$(git rev-parse --short "$TIP") =="
  list "${PICKED_TITLE:-Picked}" ${done_list[@]+"${done_list[@]}"}
  echo "Conflicts resolved automatically: ${#resolved_list[@]}"
  local s
  for s in ${resolved_list[@]+"${resolved_list[@]}"}; do echo "  $s"; done
  list "Skipped, patch-equivalent commit already here" ${skip_equiv[@]+"${skip_equiv[@]}"}
  list "Skipped, picked by an earlier run" ${skip_picked[@]+"${skip_picked[@]}"}
  list "Skipped, change already present (pick was empty)" ${skip_empty[@]+"${skip_empty[@]}"}
  echo "Skipped, nothing left after resolving conflicts: ${#skip_resolved_empty[@]}"
  for s in ${skip_resolved_empty[@]+"${skip_resolved_empty[@]}"}; do echo "  $s"; done
  list "Skipped upstream merge commits" ${merges[@]+"${merges[@]}"}
  if [ ${#evil_merges[@]} -gt 0 ]; then
    list "WARNING: merges with changes of their own (see git show --remerge-diff <sha>)" "${evil_merges[@]}"
  fi
}

if [ "$DRY_RUN" = 1 ]; then
  done_list=(${todo[@]+"${todo[@]}"})
  PICKED_TITLE="Would pick (cherry-picks that turn out empty are skipped then)" summary
  exit 0
fi
if [ ${#evil_merges[@]} -gt 0 ] && [ "$ALLOW_EVIL" = 0 ]; then
  summary
  echo >&2
  echo "Stopped before picking: the merges above carry changes of their own. Port them by hand after the sync" >&2
  echo "(or first), then rerun with --allow-evil-merges." >&2
  exit 1
fi

is_branded_text() {
  case "$1" in
    android/app/src/main/res/values*/strings.xml | iphone/Maps/LocalizedStrings/* | data/welcome.html | data/copyright.html) return 0 ;;
  esac
  return 1
}
is_ours() {
  case "$1" in
    README.md | docs/SHORTCUT.md | tools/shortcut/*) return 0 ;;
  esac
  return 1
}
# Keys defined in a strings file on stdin (Android strings.xml, iOS .strings and .stringsdict).
string_keys() {
  perl -ne 'print "$1\n" while /name="([^"]+)"/g; print "$1\n" if /^\s*"((?:[^"\\]|\\.)+)"\s*=/; print "$1\n" if /^\s*<key>([^<]+)<\/key>/' | sort -u
}

# Joins "<what was done>|<path>" notes into one sentence, grouping paths by what was done.
describe() {
  printf '%s\n' "$@" | awk -F'|' '
    !($1 in paths) { order[++n] = $1; paths[$1] = $2; next }
    { paths[$1] = paths[$1] ", " $2 }
    END { for (i = 1; i <= n; i++) printf "%s%s %s", (i > 1 ? "; " : ""), order[i], paths[order[i]] }'
  if printf '%s\n' "$@" | grep -q "^took upstream's text"; then
    printf '%s' "; the Shortcut name is re-applied by rebrand.sh in the closing sync commit"
  fi
}

# Resolves one conflicted path and prints "<what was done>|<path>"; returns 1 if the path needs a human.
resolve_path() {
  local f="$1" stages
  stages="$(git ls-files -u -- "$f" | awk '{print $3}' | sort -u | tr -d '\n')"
  if is_ours "$f"; then
    if [[ "$stages" == *2* ]]; then
      git checkout --ours -- "$f" && git add -- "$f"
    else
      git rm -q -- "$f"
    fi
    echo "kept Shortcut's version of|$f"
  elif is_branded_text "$f"; then
    if [ "$stages" = 123 ]; then
      git show ":1:$f" >"$WORK/base"
      git show ":2:$f" >"$WORK/ours"
      git show ":3:$f" >"$WORK/theirs"
      git merge-file --theirs -q "$WORK/ours" "$WORK/base" "$WORK/theirs" || true
      cp "$WORK/ours" "$f"
      git add -- "$f"
      echo "took upstream's text in the conflicting hunks, keeping the changes that merged cleanly, of|$f"
    elif [[ "$stages" != *3* ]]; then
      git rm -q -- "$f"
      echo "took upstream's deletion of|$f"
    else
      git checkout --theirs -- "$f" && git add -- "$f"
      echo "took upstream's version of|$f"
    fi
  else
    return 1
  fi
}

for sha in ${todo[@]+"${todo[@]}"}; do
  before="$(git rev-parse HEAD)"
  echo "-- $(line "$sha")"
  if git cherry-pick -x --empty=drop "$sha" >"$WORK/out" 2>&1; then
    if [ "$(git rev-parse HEAD)" = "$before" ]; then skip_empty+=("$sha"); else done_list+=("$sha"); fi
    continue
  fi
  if ! git rev-parse -q --verify CHERRY_PICK_HEAD >/dev/null; then
    if [ "$(git rev-parse HEAD)" = "$before" ] && [ -z "$(git status --porcelain --untracked-files=no)" ] &&
      grep -q empty "$WORK/out"; then
      skip_empty+=("$sha")
      continue
    fi
    cat "$WORK/out" >&2
    echo "git cherry-pick $sha failed before applying anything." >&2
    exit 1
  fi

  notes=() unresolved=()
  while IFS= read -r f; do
    if note="$(resolve_path "$f")"; then notes+=("$note"); else unresolved+=("$f"); fi
  done < <(git diff --name-only --diff-filter=U)
  # No string key that Shortcut added (in HEAD but not in upstream before this commit) may disappear.
  while IFS= read -r f; do
    [ -f "$f" ] || continue
    gone="$(comm -23 <(comm -23 <(git show "$before:$f" 2>/dev/null | string_keys) \
                                <(git show "$sha^:$f" 2>/dev/null | string_keys)) \
                     <(string_keys <"$f"))"
    if [ -n "$gone" ]; then
      unresolved+=("$f (Shortcut's keys were lost: $(echo $gone))")
    fi
  done < <(git diff --cached --name-only "$before" -- 'android/app/src/main/res/values*/strings.xml' \
             'iphone/Maps/LocalizedStrings/*')

  if [ ${#unresolved[@]} -gt 0 ]; then
    already=""
    if [ ${#notes[@]} -gt 0 ]; then already="Already resolved automatically: $(describe "${notes[@]}")"$'\n'; fi
    summary
    cat >&2 <<EOF

Stopped at $(line "$sha"). Resolve these by hand:
$(printf '  %s\n' "${unresolved[@]}")
${already}Then:
  git add <paths>
  git cherry-pick --continue    # add "Ported-by: Shortcut. Conflict resolution: <what you did>" to the message
  tools/shortcut/sync-upstream.sh --no-fetch ${ARGS[*]+"${ARGS[*]}"}    # continues with the remaining commits
EOF
    exit 1
  fi

  if git diff --cached --quiet; then # e.g. the only change was to a file where Shortcut's version is kept
    git cherry-pick --skip >/dev/null 2>&1
    skip_resolved_empty+=("$(line "$sha"): $(describe "${notes[@]}")")
    continue
  fi
  # Message: upstream's message with the -x line (prepared by git in MERGE_MSG), plus what was resolved.
  {
    git stripspace --strip-comments <"$(git rev-parse --git-path MERGE_MSG)" >"$WORK/upmsg"
    cat "$WORK/upmsg"
    grep -q "^(cherry picked from commit $sha)\$" "$WORK/upmsg" || echo "(cherry picked from commit $sha)"
    printf 'Ported-by: Shortcut. Conflict resolution: %s.\n' "$(describe "${notes[@]}")"
  } >"$WORK/msg"
  git commit -q --no-verify --cleanup=verbatim -F "$WORK/msg" \
    --author="$(git log -1 --format='%an <%ae>' "$sha")" --date="$(git log -1 --format=%aI "$sha")"
  done_list+=("$sha")
  resolved_list+=("$(line "$sha"): $(describe "${notes[@]}")")
done

git submodule update --init --recursive
tools/shortcut/rebrand.sh >/dev/null
echo "$TIP" >"$SYNCED_FILE"
changed=()
while IFS= read -r f; do changed+=("$f"); done < <(git diff --name-only --ignore-submodules=all)
git add -- "${changed[@]}"
branding=$((${#changed[@]} - 1))
{
  echo "[shortcut] Sync with CoMaps up to $(git rev-parse --short "$TIP")"
  echo
  echo "Records upstream $(git rev-parse --short=12 "$TIP") (\"$(git log -1 --format=%s "$TIP")\") as the last synced"
  echo "commit in $SYNCED_FILE."
  if [ "$branding" -gt 0 ]; then
    echo
    echo "Re-applies Shortcut branding (tools/shortcut/rebrand.sh) to $branding file(s) changed by the picked"
    echo "upstream commits."
  fi
  if [ -n "${SHORTCUT_COMMIT_TRAILER:-}" ]; then
    echo
    printf '%s\n' "$SHORTCUT_COMMIT_TRAILER"
  fi
} | git commit -q --no-verify --cleanup=verbatim -F -

summary
if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  echo "WARNING: the working tree is not clean after the sync:" >&2
  git status --short --untracked-files=no >&2
  exit 1
fi
echo "Done. Review with: git log --stat $(git rev-parse --short "$START")..HEAD"
