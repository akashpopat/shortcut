#!/usr/bin/env bash
# Lists library sources under libs/ that CMake compiles but no Xcode project (xcode/*/*.xcodeproj) references, so
# the iOS app would fail to link when such a file is added for desktop and Android only. Test directories (*_tests,
# *_test) are not checked: the Xcode test targets are not maintained. Desktop- and Android-only sources and tools
# are listed in tools/shortcut/xcode_sources_allowlist.txt.
#
# Usage: tools/shortcut/check_xcode_sources.sh   (from anywhere in the repository; exit 1 if a file is missing)
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"
allowlist=tools/shortcut/xcode_sources_allowlist.txt

# Every file name an Xcode project refers to (path = ...; and name = ...;), reduced to its base name.
referenced=$(grep -hoE '(path|name) = ("[^"]*"|[^;]*);' xcode/*/*.xcodeproj/project.pbxproj |
  sed -E 's/^(path|name) = //; s/;$//; s/"//g; s#.*/##' | sort -u)

# Allowlist entries: a file or a directory (ending in /), relative to the repository root; # starts a comment.
allowed=$(sed 's/#.*//; s/[[:space:]]*$//; /^$/d' "$allowlist")

# True if the file's base name is in a CMakeLists.txt of its directory or of a parent directory inside libs/.
in_cmake() {
  local dir name=$1
  dir=$(dirname "$2")
  while [[ "$dir" == libs/* ]]; do
    if [[ -f "$dir/CMakeLists.txt" ]] && grep -qwF "$name" "$dir/CMakeLists.txt"; then
      return 0
    fi
    dir=$(dirname "$dir")
  done
  return 1
}

is_allowed() {
  local entry
  while IFS= read -r entry; do
    [[ -z "$entry" ]] && continue
    if [[ "$entry" == */ ]]; then
      [[ "$1" == "$entry"* ]] && return 0
    elif [[ "$1" == "$entry" ]]; then
      return 0
    fi
  done <<< "$allowed"
  return 1
}

missing=0
while IFS= read -r file; do
  [[ "/$file" =~ /[^/]*_tests?/ ]] && continue
  name=$(basename "$file")
  grep -qxF "$name" <<< "$referenced" && continue
  in_cmake "$name" "$file" || continue
  is_allowed "$file" && continue
  echo "$file: compiled by CMake but not in any xcode/*/*.xcodeproj (add it, or to $allowlist if not for iOS)"
  missing=1
done < <(git ls-files 'libs/*.cpp' 'libs/*.mm' 'libs/*.m')

# Stale allowlist entries hide nothing and only confuse.
while IFS= read -r entry; do
  if ! git ls-files --error-unmatch "$entry" > /dev/null 2>&1 && [[ -z "$(git ls-files "$entry")" ]]; then
    echo "$allowlist: $entry does not exist"
    missing=1
  fi
done <<< "$allowed"

exit $missing
