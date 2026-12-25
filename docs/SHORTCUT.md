# Shortcut fork notes

Shortcut is a fork of [CoMaps](https://codeberg.org/comaps/comaps). This file records what Shortcut changes,
how to keep the fork in sync, and what must happen before any public release.

## Changes from CoMaps

### Rebrand (fork setup)

| Area | Change | Where |
|---|---|---|
| App name | "CoMaps" → "Shortcut" in all localized UI strings, the welcome page and the credits page intro | `tools/shortcut/rebrand.sh` (re-runnable) |
| Links in shared text | CoMaps download links and support e-mail → this GitHub repository and its issue tracker | `tools/shortcut/rebrand.sh` |
| Android app ID | `app.comaps` → `io.github.akashpopat.shortcut` (installs next to CoMaps) | `android/app/build.gradle.kts` |
| Android "rate app" link | CoMaps store listings → this repository | `android/app/build.gradle.kts` |
| iOS bundle IDs, iCloud container | `app.comaps*` → `io.github.akashpopat.shortcut*`; display name "Shortcut" | `iphone/Maps/Maps.xcodeproj/project.pbxproj`, entitlements, `iphone/Maps/Core/iCloud/` |
| iOS signing | CoMaps' Apple development team removed; set your own in Xcode | `project.pbxproj` |
| Logo and icons | CoMaps logo replaced by the Shortcut mark (Android launcher/adaptive/monochrome icons and in-app logos, iOS app icons, Icon Composer icons, in-app logo) | `tools/shortcut/make_icons.py` |
| Map server identification | Metaserver and map download requests send `User-Agent: Shortcut/<version>`, as the CoMaps CDN policy requires | `private.h` (`APP_USER_AGENT_PRODUCT`), `libs/storage/map_files_downloader.cpp`, `libs/platform/http_thread_apple.mm`, `libs/platform/http_thread_qt.cpp`, `android/sdk/.../downloader/ChunkTask.java` |
| OpenStreetMap edits | Changesets are tagged `created_by=Shortcut <os> <version>` instead of CoMaps | `android/sdk/.../editor/Editor.cpp`, `iphone/Maps/Core/Editor/MWMEditorHelper.mm`, `qt/mainwindow.cpp` |
| Bug reports | No longer addressed to CoMaps support e-mails (left blank until Shortcut has one); iOS report header says Shortcut | `android/app/build.gradle.kts` (`SUPPORT_MAIL`), `iphone/Maps/Model/Social Media.swift`, `iphone/Maps/UI/MailComposer/MailComposer.swift` |
| Source repository link | In-app "source code" link → this repository (`UPSTREAM_CODE_REPO` keeps the CoMaps link) | `android/sdk/.../util/Constants.java` |
| Submodules | Relative submodule URLs made absolute so they resolve from GitHub | `.gitmodules` |
| Credits | README, NOTICE and the in-app copyright page credit CoMaps, Organic Maps, MAPS.ME and OpenStreetMap | `README.md`, `NOTICE`, `data/copyright.html` |
| Funding manifest | CoMaps' `funding.json` removed (it declares CoMaps as owner of the repository). `.github/FUNDING.yml` still points to CoMaps on purpose. | |

Intentionally **not** changed, so upstream merges stay easy: internal code names (`app.organicmaps.*` Java
packages, `CoMaps` Xcode product and scheme names, `omim`), store listing metadata (`android/app/src/*/play/`),
deep link schemes (`comaps://`, `cm://`), and code comments.

## Keeping in sync with CoMaps

```bash
tools/shortcut/sync-upstream.sh
```

Translation conflicts are resolved by taking upstream's text and re-running `rebrand.sh`. After changing the logo,
re-run `python3 tools/shortcut/make_icons.py`.

## Before any public release (binaries, app stores, APK downloads)

These are required by upstream policies or to avoid impersonating CoMaps:

- [ ] **Own map servers.** Personal builds may use the CoMaps CDN; published apps must serve map files from their
      own servers ([CDN policy](https://codeberg.org/comaps/Governance/src/branch/main/CDN_USAGE.md),
      [docs/DEPLOY_OWN_MAP_SERVER.md](DEPLOY_OWN_MAP_SERVER.md)). Update `METASERVER_URL` and `DEFAULT_URLS_JSON`
      in `private.h`.
- [ ] **Own OpenStreetMap OAuth app.** `private.h` still uses CoMaps' OSM OAuth client IDs, so OSM login would
      show as CoMaps. Register an app at openstreetmap.org and replace `OSM_OAUTH2_CLIENT_ID_*` and the redirect URI.
- [ ] **Support e-mail.** Set `SUPPORT_MAIL` (Android) and `emailAddress` (iOS) to a Shortcut address.
- [ ] **Own signing keys** (Android keystore, Apple team and provisioning).
- [ ] **Community and support links.** The About screen and `Constants.java` link to CoMaps' Matrix, Mastodon,
      Telegram, Instagram and website. Point them to Shortcut channels or hide them, so CoMaps volunteers don't get
      Shortcut support requests.
- [ ] **FAQ and store listings.** `data/faq.html` and `android/app/src/*/play/listings/` still describe CoMaps.
- [ ] **iOS Live Activity logo.** `iphone/Maps/CoMapsWidgetExtension/Assets.xcassets/Interface/Symbols/comaps.symbolset`
      is still the CoMaps symbol (needs an SF Symbol template).
- [ ] **Linux desktop ID.** `qt/res/linux/app.comaps.comaps.desktop` and AppStream metadata.
- [ ] Check every remaining user-visible "CoMaps" mention:
      `grep -rIn --exclude-dir=3party --exclude-dir=.git 'CoMaps' android/app/src/main iphone/Maps qt data`

## AI-assisted development

Shortcut welcomes AI-assisted changes, unlike CoMaps. Mark such commits with a `Co-Authored-By:` trailer naming the
tool, test every change (unit tests plus a real drive for navigation changes), and don't send Shortcut code to CoMaps
as pull requests: their [AI policy](https://codeberg.org/comaps/Governance/src/branch/main/AI_USAGE.md) does not allow it.
