# Shortcut fork notes

Shortcut is a fork of [CoMaps](https://codeberg.org/comaps/comaps). This file records what Shortcut changes,
how to keep the fork in sync, and what must happen before any public release.

## Changes from CoMaps

### Rebrand (fork setup)

| Area | Change | Where |
|---|---|---|
| App name | "CoMaps" → "Shortcut" in all localized UI strings (including inflected forms), the welcome page and the credits page intro. Strings about CoMaps' own services (default map server, volunteer page) keep the CoMaps name. | `tools/shortcut/rebrand.sh` (re-runnable, verified to give identical results on pristine upstream) |
| Links in shared text | CoMaps download links and support e-mail → this GitHub repository and its issue tracker | `tools/shortcut/rebrand.sh` |
| Android app ID | `app.comaps` → `io.github.akashpopat.shortcut` (installs next to CoMaps) | `android/app/build.gradle.kts` |
| Android "rate app" link | CoMaps store listings → this repository | `android/app/build.gradle.kts` |
| iOS bundle IDs, iCloud container | `app.comaps*` → `io.github.akashpopat.shortcut*`; display name "Shortcut" | `iphone/Maps/Maps.xcodeproj/project.pbxproj`, entitlements, `iphone/Maps/Core/iCloud/` |
| iOS signing | CoMaps' Apple development team removed; set your own in Xcode | `project.pbxproj` |
| Logo and icons | CoMaps logo replaced by the Shortcut mark: Android launcher/adaptive/monochrome icons and in-app logos; iOS app icons (opaque, App Store safe), Icon Composer icons, in-app logo and the SF Symbol used by the About screen and Live Activity; desktop window/Linux icons and macOS `.icns` | `tools/shortcut/make_icons.py` |
| Map server identification | Every `platform::HttpClient` request (metaserver, server pings, OSM API) and every map file download (desktop, Android, iOS background downloads) sends `User-Agent: Shortcut/<version>`, as the CoMaps CDN policy requires | `private.h` (`APP_USER_AGENT_PRODUCT`), `libs/platform/http_client.cpp`, `libs/platform/http_thread_apple.mm`, `libs/platform/http_thread_qt.cpp`, `libs/platform/background_downloader_ios.mm`, `android/sdk/.../downloader/ChunkTask.java` |
| OpenStreetMap edits and notes | Changesets are tagged `created_by=Shortcut <os> <version>`; notes carry `#Shortcut` and say "A Shortcut user reported…" | `android/sdk/.../editor/Editor.cpp`, `iphone/Maps/Core/Editor/MWMEditorHelper.mm`, `qt/mainwindow.cpp`, `libs/editor/server_api.cpp`, `libs/editor/osm_editor.cpp`, `android/.../values/donottranslate.xml` |
| Bug reports | No longer addressed to CoMaps support e-mails (left blank until Shortcut has one); iOS report header says Shortcut | `android/app/build.gradle.kts` (`SUPPORT_MAIL`), `iphone/Maps/Model/Social Media.swift`, `iphone/Maps/UI/MailComposer/MailComposer.swift` |
| Source repository link | In-app "source code" link → this repository (`UPSTREAM_CODE_REPO` keeps the CoMaps link) | `android/sdk/.../util/Constants.java` |
| Terms and privacy | About screen opens Shortcut's own [terms](TERMS.md) and [privacy policy](PRIVACY.md); "Website" opens this repository | `HelpFragment.java`, `InformationView.swift`, `Constants.java` |
| iCloud Drive | Container IDs and Files-app folder name "Shortcut" | `iphone/Maps/CoMaps.plist`, entitlements |
| Desktop app | Display name, window title/about name "Shortcut", Linux desktop entry and AppStream name/developer | `qt/CMakeLists.txt`, `qt/main.cpp`, `qt/res/linux/app.comaps.comaps.desktop`, `packaging/app.comaps.comaps.metainfo.xml` |
| Submodules | Relative submodule URLs made absolute so they resolve from GitHub | `.gitmodules` |
| Credits | README, NOTICE and the in-app copyright page credit CoMaps, Organic Maps, MAPS.ME and OpenStreetMap | `README.md`, `NOTICE`, `data/copyright.html` |
| Funding manifest | CoMaps' `funding.json` removed (it declares CoMaps as owner of the repository). `.github/FUNDING.yml` still points to CoMaps on purpose. | |

Intentionally **not** changed, so upstream syncs stay easy: internal code names (`app.organicmaps.*` Java
packages, `CoMaps` Xcode product and scheme names, `CoMaps.app` desktop bundle, Linux desktop/AppStream IDs, `omim`),
store listing metadata (`android/app/src/*/play/`, `iphone/metadata/`, AppStream descriptions), deep link schemes
(`comaps://`, `cm://`), the Android debug keystore alias (CoMaps' public debug key), and code comments.

## Keeping in sync with CoMaps

```bash
git switch -c sync/upstream-<date> origin/main
tools/shortcut/sync-upstream.sh --dry-run   # what would be picked or skipped
tools/shortcut/sync-upstream.sh
```

`main` requires linear history, so upstream is never merged. The script (git 2.45 or later) cherry-picks each new
CoMaps commit with `git cherry-pick -x` (upstream authors stay the authors; each commit names the upstream commit
it came from). Three tracked files in `tools/shortcut/` steer it:

| File | Contents |
|------|----------|
| `UPSTREAM_SYNCED` | The last upstream commit already synced; the closing sync commit moves it to the new tip. |
| `UPSTREAM_SKIPPED` | `<commit> <reason>` lines: upstream commits never to pick (dropped by hand, or ported another way), and upstream merges whose own changes were ported by hand. The script adds picks that conflict resolution left empty. |
| `UPSTREAM_IMPORTED` | `<commit> <note>` lines: tips of upstream history imported earlier as one commit. Their history is never picked, even after upstream merges it. Holds CoMaps' traffic branch (86d1614f4, imported in #370). |

- The script picks `git rev-list --reverse --topo-order --no-merges <tip> --not <synced> <imported tips>`.
- **Skipped:** commits listed in `UPSTREAM_SKIPPED`, commits patch-equivalent to one already on the branch
  (`git cherry`), commits picked by an earlier run, empty upstream commits, and picks that turn out empty because
  the change is already here (for example ported earlier by hand).
- **Upstream merge commits are not picked.** The commits on both sides of a merge are already in the list, so a
  merge only adds something if it resolved conflicts by hand. Picking it with `-m 1` would re-apply the whole
  merged side a second time. The script checks every merge with `git show --remerge-diff` and stops before picking
  if one carries changes of its own. Port those by hand, add `<merge> own changes ported in <commit>` to
  `UPSTREAM_SKIPPED`, commit, and rerun; the closing sync commit lists such merges.
- **Conflicts resolved automatically** (each resolved commit gets a wrapped
  `Ported-by: Shortcut. Conflict resolution: <what was done>` trailer):
  - Localized strings: if Shortcut's file differs from the merge base only by branding, the conflicting hunks
    take upstream's text and everything that merges cleanly is kept. Otherwise `strings.xml` and `.strings` files
    are checked key by key (`tools/shortcut/merge-strings.pl`): an entry Shortcut changed and upstream didn't keeps
    Shortcut's text; if both changed a key, a Shortcut key would be lost, or the file is a `.stringsdict`, the
    script stops and leaves the file unmerged with conflict markers. Duplicate keys are reported as warnings. A
    strings file upstream deletes or adds stops the script if Shortcut's version differs by more than branding.
  - Bundled HTML pages (`data/welcome.html`, `data/copyright.html`): upstream's text in the conflicting hunks;
    `rebrand.sh` re-applies Shortcut's edits.
  - `README.md`, `docs/SHORTCUT.md` and `tools/shortcut/`: Shortcut's version.
- **Anything else** (code, `NOTICE`, whose upstream attribution notices must be kept) stops the script and leaves
  the files unmerged. Either resolve, `git add` the paths and `git cherry-pick --continue` (add a `Ported-by:` line
  saying what you did), or drop the commit with `git cherry-pick --skip` and record it in `UPSTREAM_SKIPPED`
  (commit that). Then rerun the script; it continues where it stopped.
- At the end it runs `rebrand.sh` and makes one Shortcut commit with the branding changes, the new
  `UPSTREAM_SYNCED` and any new `UPSTREAM_SKIPPED` entries, and prints a summary. `SHORTCUT_COMMIT_TRAILER` adds
  trailers (for example `Co-Authored-By:`) to that commit.

Then build and run the tests, check that Shortcut's own fixes in the touched code still hold, and open a pull
request. The code style check covers every changed line, picked upstream lines included: if upstream's lines are
not clang-formatted, add one formatting-only commit at the end (as in PR #370) rather than editing the picks.
Check the picked messages for `Fixes #N`/`Closes #N` lines: they refer to Codeberg issues and would close
unrelated Shortcut issues on GitHub. Land the branch with a fast-forward push like any other pull request.

After changing the logo, re-run `python3 tools/shortcut/make_icons.py`.

## Before any public release (binaries, app stores, APK downloads)

These are required by upstream policies or to avoid impersonating CoMaps:

- [ ] **Own map servers.** Personal builds may use the CoMaps CDN; published apps must serve map files from their
      own servers ([CDN policy](https://codeberg.org/comaps/Governance/src/branch/main/CDN_USAGE.md),
      [docs/DEPLOY_OWN_MAP_SERVER.md](DEPLOY_OWN_MAP_SERVER.md)). Update `METASERVER_URL` and `DEFAULT_URLS_JSON`
      in `private.h`.
- [ ] **Own OpenStreetMap OAuth app (do this before using OSM editing at all).** `private.h` still uses CoMaps' OSM
      OAuth client IDs, so OSM login shows as CoMaps, and the `cm://oauth2/osm/callback` redirect can be captured by
      CoMaps if both apps are installed. Register an app at openstreetmap.org, replace `OSM_OAUTH2_CLIENT_ID_*`, and
      move the redirect to a Shortcut scheme (Android manifest intent filter + iOS URL types).
- [ ] **Support e-mail.** Set `SUPPORT_MAIL` (Android) and `emailAddress` (iOS) to a Shortcut address.
- [ ] **Hide empty support rows.** With no support e-mail, the Help "e-mail" rows open an empty compose window.
- [ ] **Own signing keys** (Android release/debug keystores, Apple team and provisioning).
- [ ] **Community and support links.** The About screen and `Constants.java` link to CoMaps' Matrix, Mastodon,
      Telegram, Instagram, Lemmy, Bluesky, Pixelfed, the iOS Codeberg link and the News page. Point them to Shortcut
      channels or hide them, so CoMaps volunteers don't get Shortcut support requests.
- [ ] **FAQ and store listings.** `data/faq.html` and `android/app/src/*/play/listings/` still describe CoMaps.
- [ ] **Exported files.** GPX `creator="CoMaps"` (`libs/kml/serdes_gpx.cpp`), "CoMaps Bookmarks and Tracks" and
      `CoMaps_backup_*` export names (`libs/map/bookmark_manager.cpp`, `libs/coding/zip_creator.cpp`), and the iOS share
      link `comaps.app/get` (`MWMEditorViralActivityItem.mm`). Tests reference some of these.
- [ ] **Identifiers shared with CoMaps.** `comaps://`/`comaps.at` links and intent filters, iOS 3D Touch action types
      `app.comaps.3daction.*`, Android navigation MIME types `vnd.android.cursor.*/app.comaps.navigation.*`.
- [ ] **Linux desktop/AppStream IDs** (`app.comaps.comaps`), needed before publishing to Flathub.
- [ ] Check every remaining user-visible "CoMaps" mention:
      `grep -rIn --exclude-dir=3party --exclude-dir=.git 'CoMaps' android/app/src/main iphone/Maps qt data`

## AI-assisted development

Shortcut welcomes AI-assisted changes, unlike CoMaps. Mark such commits with a `Co-Authored-By:` trailer naming the
tool, test every change (unit tests plus a real drive for navigation changes), and don't send Shortcut code to CoMaps
as pull requests: their [AI policy](https://codeberg.org/comaps/Governance/src/branch/main/AI_USAGE.md) does not allow it.

## Change process

1. Every change has a GitHub issue (mirrored CoMaps/Organic Maps issues link back to the source).
2. One branch and one pull request per issue, with `Fixes #N`. Commit subjects carry the area prefix
   (`[routing]`, `[android]`, `[ios]`, …); core changes are never hidden under a platform prefix.
3. `main` is protected (linear history, no force pushes). Changes land only through pull requests, and the
   four required checks must pass on the exact head being merged: **Core unit tests (Linux)**,
   **Android compile and JVM unit tests**, **Android native build (arm64)** and **code-style-check**.
   The iOS check also runs on iOS/core PRs; it is informational because GitHub's macOS runners are
   unreliable. So **any change under `libs/`, `iphone/` or `xcode/` needs a local iOS simulator build**
   recorded in the PR (and the unit tests on a fresh simulator, `-parallel-testing-enabled NO`, when
   iOS code changes). New source files under `libs/` must also be added to the matching
   `xcode/*.xcodeproj` (checked by `tools/shortcut/check_xcode_sources.sh` in CI).
4. The PR's *Testing* section lists only what was actually run, with links to CI runs or **saved logs**
   (command, commit, result). Logs from scratch directories must be archived before those are cleaned up.
   Device checks still pending are listed, the issue gets the `needs-device-verification` label, and the
   item is added to the device-check tracker (#315).
5. Changes to routing, navigation, traffic or search get an **independent review** before merging. Its
   verdict and findings are posted as a comment on the pull request, not only summarised in the description.
6. Ported upstream commits (Organic Maps, CoMaps) are cherry-picked with `-x`, so the original author is kept.
   Parts of an upstream feature that are skipped get their own issue.
7. Merges use the GitHub noreply address; personal e-mail addresses never go into commits.

### Notes
- **Upstream syncs** (`tools/shortcut/sync-upstream.sh`) cherry-pick CoMaps commits instead of merging, because
  `main` requires linear history (see [Keeping in sync with CoMaps](#keeping-in-sync-with-comaps)). They go
  through a pull request like any other change and are landed by fast-forward.
- **History rewrite, 2026-12-25:** `main` was rewritten twice that day to remove a personal e-mail address from
  commit metadata. Commit IDs quoted in issues or pull requests before 17:33 UTC that day (for example in the
  "merged commit" links of PRs #70–#82) no longer exist on any branch; the same changes are on `main` under new IDs.
- **Merging:** pull requests are merged by fast-forwarding `main` to the tested head (`git push origin <sha>:main`),
  never by squash, so authorship of ported commits is kept and commits carry the owner's noreply address.
