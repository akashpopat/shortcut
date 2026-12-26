#!/usr/bin/env python3
"""Generates libs/routing/mwm_time_zones.inc: time zones of mwm regions as POSIX TZ strings.

Inputs:
  * data/borders/*.poly - borders of mwm regions.
  * "timezones-now" GeoJSON of https://github.com/evansiroky/timezone-boundary-builder, release
    BOUNDARIES_RELEASE (combined-now.json from timezones-now.geojson.zip): land areas of time zones
    built from OpenStreetMap data, where zones that keep the same time from now on are merged.
    Licence: ODbL.
  * The IANA time zone database (public domain) of the system, version TZDATA_VERSION: the last
    line of a TZif file is the POSIX TZ string with the current rules of the zone.

For every region the script intersects its border with the areas of time zones and writes the zones
ordered by the area they cover. Zones which cover less than MIN_SHARE of the region are dropped:
borders of regions are not exact. At most MAX_ZONES zones are written. Inhabited small zones listed
in EXTRA_ZONES are written in addition, whatever their area, so the router finds the zone of the
device among the zones of the region for people who live there (see RoadAccess::GetTimeZone()).

A POSIX TZ string knows only the current rules of a zone. If a zone has dated changes ahead (like
America/Havana in 2026: no fall back in November), its string is wrong for some time. So every
string is compared with its zone in the time zone database hourly for VERIFY_YEARS from now. If they
differ, the region is left out of the table and the router uses the zone of the device for it, as
before roads got time zones. Dropping only a wrong small zone would give its residents the time of
the main zone.

Usage (takes about 20 minutes):
  curl -LO https://github.com/evansiroky/timezone-boundary-builder/releases/download/2026f/timezones-now.geojson.zip
  unzip timezones-now.geojson.zip
  uv run --with shapely tools/python/generate_mwm_time_zones.py \\
      data/borders combined-now.json libs/routing/mwm_time_zones.inc [shares_cache.json]
"""

import datetime
import glob
import hashlib
import io
import json
import math
import os
import struct
import subprocess
import sys
import time
import zoneinfo

# Pinned versions of the inputs. Update them deliberately together with the generated file.
TZDATA_VERSION = "2026f"
BOUNDARIES_RELEASE = "2026f"

MIN_SHARE = 0.01
MAX_ZONES = 3
# Size of MwmZonesRecord::m_zones in libs/routing/time_zone.cpp.
MAX_ZONES_WITH_EXTRA = 4
VERIFY_YEARS = 3

# Main zones which are not the largest by area. The official time of the country that the region
# belongs to in countries.txt goes first.
MAIN_ZONE_OVERRIDES = {
    # Areas of time zones overlap in the source data, so the order of zones by area is arbitrary.
    # The source data names Beijing time (UTC+8, official; UTC+6 is in use too) "Asia/Manila".
    "China_Xinjiang": "Asia/Manila",
    "Abkhazia": "Europe/Moscow",  # UTC+3 is used in the region, UTC+4 is the time of Georgia.
    # The border of the region covers more of Morocco around Melilla than Melilla itself.
    "Spain_Melilla": "Europe/Madrid",
}


# Inhabited parts of regions with their own time which are too small for MIN_SHARE or don't fit into
# MAX_ZONES. Each is checked in the source data (the zone of the source data is in the comment).
EXTRA_ZONES = {
    "Australia_New South Wales": [
        "Australia/Broken_Hill",  # Broken Hill and the far west, ACST/ACDT (Australia/Adelaide, 0.9%).
        "Australia/Lord_Howe",  # Lord Howe Island, UTC+10:30/+11 (0.5%).
        "Pacific/Norfolk",  # Norfolk Island is inside the border of the region, UTC+11/+12 (0.4%).
    ],
    # Phenix City and around keep Eastern time (America/New_York, 0.8%).
    "US_Alabama_Montgomery": ["America/New_York"],
    # Southampton Island (Coral Harbour) keeps EST all year (America/Lima, 5.2%, the 4th zone).
    "Canada_Nunavut_South": ["America/Coral_Harbour"],
}


def tzdata_dir():
    for path in zoneinfo.TZPATH:
        if os.path.exists(os.path.join(path, "Europe", "Berlin")):
            return path
    sys.exit("No system time zone database in %s" % (zoneinfo.TZPATH,))


def tzdata_version(path):
    version_file = os.path.join(path, "+VERSION")
    if os.path.exists(version_file):
        with open(version_file) as f:
            return f.read().strip()
    zi = os.path.join(path, "tzdata.zi")
    if os.path.exists(zi):
        with open(zi) as f:
            first = f.readline().split()
            if first[:2] == ["#", "version"]:
                return first[2]
    return None


def zone_file(tzid):
    return os.path.join(tzdata_dir(), *tzid.split("/"))


def posix_tz(tzid):
    with open(zone_file(tzid), "rb") as f:
        data = f.read()
    assert data[:4] == b"TZif" and data[4] >= ord("2"), tzid
    return data.rstrip(b"\n").split(b"\n")[-1].decode()


def zone_with_rules_only(posix):
    """A zone which follows |posix| at any time: a TZif file without transitions, only the footer."""

    def block(version):
        header = b"TZif" + version + b"\0" * 15 + struct.pack(">6l", 0, 0, 0, 0, 1, 4)
        return header + struct.pack(">lBB", 0, 0, 0) + b"UTC\0"

    data = block(b"2") + block(b"2") + b"\n" + posix.encode() + b"\n"
    return zoneinfo.ZoneInfo.from_file(io.BytesIO(data), key=posix)


def first_mismatch(tzid, posix, begin, end):
    """@return The first hour in [begin, end) where |posix| gives another UTC offset than |tzid|."""
    with open(zone_file(tzid), "rb") as f:
        real = zoneinfo.ZoneInfo.from_file(f, key=tzid)
    rules = zone_with_rules_only(posix)
    for t in range(begin, end, 3600):
        moment = datetime.datetime.fromtimestamp(t, datetime.timezone.utc)
        if moment.astimezone(real).utcoffset() != moment.astimezone(rules).utcoffset():
            return moment
    return None


def read_poly(path):
    from shapely import make_valid
    from shapely.geometry import Polygon
    from shapely.ops import unary_union

    outers, holes = [], []
    with open(path) as f:
        lines = [line.strip() for line in f]
    i = 1
    while i < len(lines):
        name = lines[i]
        i += 1
        if name == "END" or not name:
            continue
        points = []
        while lines[i] != "END":
            x, y = lines[i].split()[:2]
            points.append((float(x), float(y)))
            i += 1
        i += 1
        if len(points) >= 3:
            (holes if name.startswith("!") else outers).append(points)
    geometry = unary_union([make_valid(Polygon(p)) for p in outers])
    if holes:
        geometry = geometry.difference(unary_union([make_valid(Polygon(p)) for p in holes]))
    return geometry


def area(geometry):
    """Area weighted by cos(latitude): enough to compare parts of one region."""
    total = 0.0
    for part in getattr(geometry, "geoms", [geometry]):
        if part.geom_type == "Polygon" and not part.is_empty:
            total += part.area * math.cos(math.radians(part.centroid.y))
        elif part.geom_type in ("MultiPolygon", "GeometryCollection"):
            total += area(part)
    return total


def calc_shares(borders_dir, tz_geojson):
    from shapely import make_valid
    from shapely.geometry import shape
    from shapely.strtree import STRtree

    with open(tz_geojson) as f:
        features = json.load(f)["features"]
    tzids = [f["properties"]["tzid"] for f in features]
    geometries = [make_valid(shape(f["geometry"])) for f in features]
    tree = STRtree(geometries)

    shares = {}
    for path in sorted(glob.glob(os.path.join(borders_dir, "*.poly"))):
        region = read_poly(path)
        areas = {}
        for i in tree.query(region):
            a = area(region.intersection(geometries[i]))
            if a > 0:
                areas[tzids[i]] = areas.get(tzids[i], 0.0) + a
        total = sum(areas.values())
        shares[os.path.basename(path)[: -len(".poly")]] = sorted(
            ((a / total, tzid) for tzid, a in areas.items()), reverse=True
        )
    return shares


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def borders_revision(borders_dir):
    try:
        return subprocess.check_output(
            ["git", "log", "-1", "--format=%h (%cs)", "--", "."], cwd=borders_dir, text=True
        ).strip() or "unknown"
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def main():
    borders_dir, tz_geojson, out_path = sys.argv[1:4]
    cache_path = sys.argv[4] if len(sys.argv) > 4 else None

    version = tzdata_version(tzdata_dir())
    if version != TZDATA_VERSION:
        sys.exit(
            "The system time zone database is %s, the script is pinned to %s. Update TZDATA_VERSION "
            "deliberately or run with tzdata %s." % (version, TZDATA_VERSION, TZDATA_VERSION)
        )

    if cache_path and os.path.exists(cache_path):
        with open(cache_path) as f:
            shares_by_region = json.load(f)["shares"]
    else:
        shares_by_region = calc_shares(borders_dir, tz_geojson)
        if cache_path:
            with open(cache_path, "w") as f:
                json.dump({"shares": shares_by_region}, f)

    now = int(time.time()) // 3600 * 3600
    verify_end = now + VERIFY_YEARS * 366 * 24 * 3600
    tzids = {tzid for shares in shares_by_region.values() for _, tzid in shares}
    tzids |= set(MAIN_ZONE_OVERRIDES.values())
    tzids |= {tzid for extra in EXTRA_ZONES.values() for tzid in extra}
    posix = {tzid: posix_tz(tzid) for tzid in sorted(tzids)}
    wrong = {}
    for tzid in sorted(tzids):
        moment = first_mismatch(tzid, posix[tzid], now, verify_end)
        if moment:
            wrong[tzid] = moment
            print(
                "WARNING: %s: rules %s are wrong at %s UTC, regions with this zone are not written"
                % (tzid, posix[tzid], moment.strftime("%Y-%m-%d %H:%M")),
                file=sys.stderr,
            )

    lines = []
    for name, shares in sorted(shares_by_region.items()):
        override = MAIN_ZONE_OVERRIDES.get(name)
        if override:
            shares = [(2.0, override)] + [s for s in shares if s[1] != override]

        # Different zones of the source data can have the same rules.
        by_rules = {}
        for share, tzid in shares:
            entry = by_rules.setdefault(posix[tzid], [0.0, []])
            entry[0] += share
            entry[1].append(tzid)
        main_rules = posix[override] if override else None
        zones = sorted(by_rules.items(), key=lambda kv: (kv[0] != main_rules, -kv[1][0], kv[0]))
        zones = [(rules, tz) for i, (rules, (share, tz)) in enumerate(zones) if i == 0 or share >= MIN_SHARE]
        if not zones:
            print("No time zone for", name, file=sys.stderr)
            continue
        zones = zones[:MAX_ZONES]
        for tzid in EXTRA_ZONES.get(name, []):
            rules = posix[tzid]
            if all(rules != r for r, _ in zones):
                zones.append((rules, [tzid]))
        assert len(zones) <= MAX_ZONES_WITH_EXTRA, name
        bad = sorted(tzid for _, tz in zones for tzid in tz if tzid in wrong)
        if bad:
            print("WARNING: %s is not written because of %s" % (name, ", ".join(bad)), file=sys.stderr)
            continue
        assert all('"' not in rules and "\\" not in rules for rules, _ in zones) and '"' not in name, name
        rules = ", ".join('"%s"' % rules for rules, _ in zones)
        # The source zone of every string: the largest one if several zones have the same rules.
        sources = ", ".join(tz[0] for _, tz in zones)
        lines.append('{"%s", {%s}},  // %s\n' % (name, rules, sources))

    with open(out_path, "w") as f:
        f.write(
            "// Time zones of mwm regions as POSIX TZ strings: the zone of the largest part of a region,\n"
            "// then zones of its other parts. A comment names the source IANA zone of each string.\n"
            "// Generated by tools/python/generate_mwm_time_zones.py on %s from:\n"
            "// - data/borders at commit %s,\n"
            "// - the IANA time zone database %s (public domain),\n"
            "// - timezones-now boundaries %s of timezone-boundary-builder (OpenStreetMap data, ODbL),\n"
            "//   combined-now.json sha256 %s.\n"
            "// Every string matches its zone in the database hourly till %s. Regions with a zone which\n"
            "// has other rules ahead are not written, the zone of the device is used for them. Such\n"
            "// zones: %s.\n"
            "// Do not edit.\n"
            "// clang-format off\n"
            % (
                time.strftime("%Y-%m-%d", time.gmtime(now)),
                borders_revision(borders_dir),
                TZDATA_VERSION,
                BOUNDARIES_RELEASE,
                sha256(tz_geojson),
                time.strftime("%Y-%m-%d", time.gmtime(verify_end)),
                ", ".join(sorted(wrong)) or "none",
            )
        )
        f.writelines(lines)
    print(len(lines), "regions written to", out_path)


if __name__ == "__main__":
    main()
