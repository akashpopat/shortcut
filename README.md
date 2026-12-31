<div align="center">
<img src="iphone/Maps/Images.xcassets/Interface/Logo.imageset/Logo.svg" width="120">

<h1>Shortcut</h1>
<h3>Offline maps and navigation built on OpenStreetMap: an experimental, AI-assisted fork of CoMaps</h3>
</div>

---

Shortcut is a free and open source maps and navigation app for Android, iOS, macOS and Linux. It is a fork of
[**CoMaps**](https://codeberg.org/comaps/comaps), focused on closing the gap with commercial navigation apps
for long-distance driving: alternative routes, search along the route, speeding alerts, traffic and more.

Almost everything in this repository was built by the CoMaps and Organic Maps communities and by MAPS.ME before them.
Shortcut adds its own changes on top and regularly brings in upstream CoMaps changes.

> **Status: early and experimental.** There are no official builds yet. To try it, build it yourself (see below).

## Credits

Shortcut stands on the work of many people:

| Project | Role | License |
|---|---|---|
| [CoMaps](https://codeberg.org/comaps/comaps) | Direct upstream. Almost all of Shortcut's code, the map generator, and (for now) the map files. | Apache-2.0 |
| [Organic Maps](https://github.com/organicmaps/organicmaps) | CoMaps' upstream. | Apache-2.0 |
| [MAPS.ME](https://github.com/mapsme/omim) | The original open source codebase (My.com B.V.). | Apache-2.0 |
| [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors | All map data. | [ODbL 1.0](https://opendatacommons.org/licenses/odbl/) |
| Third-party libraries in [`3party/`](3party) and [`tools/`](tools) | See each library's own license. | Various |

Contributors to the upstream projects are listed in [CONTRIBUTORS](CONTRIBUTORS) and in the git history,
which this fork keeps intact. Full copyright notices are in [NOTICE](NOTICE) and [data/copyright.html](data/copyright.html).

**Shortcut is not affiliated with or endorsed by CoMaps, Organic Maps or MAPS.ME.** "CoMaps" and "Organic Maps"
are the names of their respective projects. Shortcut uses its own name and logo.

If you like the maps, please consider [supporting CoMaps](https://opencollective.com/comaps): they build and host
the map data and most of the code Shortcut is made of.

## How Shortcut differs from CoMaps

| | CoMaps | Shortcut |
|---|---|---|
| Governance | Community-run, elected committee, constitution | Personal/experimental project |
| AI use in contributions | Restricted by [CoMaps AI policy](https://codeberg.org/comaps/Governance/src/branch/main/AI_USAGE.md) | AI-assisted development is welcome. Changes are disclosed as AI-assisted and must be tested. |
| Focus | General-purpose offline maps | Driving and long-distance navigation features first |
| App ID | `app.comaps` | `io.github.akashpopat.shortcut` (installs next to CoMaps) |

Shortcut changes are listed in [docs/SHORTCUT.md](docs/SHORTCUT.md).

**CoMaps' AI policy bans agent-mode/autonomous contributions and AI-written pull request text, so Shortcut changes are not sent upstream as code.**
Ideas and road-test results that work out can be shared with CoMaps as issues.

## Maps

Shortcut uses the CoMaps map format and, for personal builds, downloads maps from the CoMaps servers under the
[CoMaps CDN usage policy](https://codeberg.org/comaps/Governance/src/branch/main/CDN_USAGE.md): requests identify
themselves with a `Shortcut/<version>` User-Agent. **Before any binary is published (app store, APK, release
download), Shortcut must serve maps from its own servers**, as that policy requires. See
[docs/DEPLOY_OWN_MAP_SERVER.md](docs/DEPLOY_OWN_MAP_SERVER.md).

## Building

Shortcut builds exactly like CoMaps:

- Full build guide (desktop, Android, iOS): [docs/INSTALL.md](docs/INSTALL.md)
- Desktop details: [docs/INSTALL_DESKTOP.md](docs/INSTALL_DESKTOP.md)
- iOS: set your own Apple development team in Xcode. The project ships without one.

```bash
git clone --recurse-submodules https://github.com/akashpopat/shortcut.git
cd shortcut
./configure.sh
```

## Keeping up with CoMaps

```bash
tools/shortcut/sync-upstream.sh
```

This cherry-picks the new CoMaps `main` commits and re-applies Shortcut branding (`tools/shortcut/rebrand.sh`);
see [docs/SHORTCUT.md](docs/SHORTCUT.md#keeping-in-sync-with-comaps).
Logo and icon assets come from `tools/shortcut/make_icons.py`.

## Privacy and terms

See [docs/PRIVACY.md](docs/PRIVACY.md) and [docs/TERMS.md](docs/TERMS.md).

## License

Shortcut is distributed under the [Apache License 2.0](LICENSE), the same license as CoMaps, Organic Maps and MAPS.ME.
See [NOTICE](NOTICE) for copyright notices and a summary of changes.
