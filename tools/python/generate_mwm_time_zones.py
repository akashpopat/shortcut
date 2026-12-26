#!/usr/bin/env python3
"""Generates libs/routing/mwm_time_zones.inc: time zones of mwm regions as POSIX TZ strings.

Inputs:
  * data/borders/*.poly - borders of mwm regions.
  * "timezones-now" GeoJSON of https://github.com/evansiroky/timezone-boundary-builder
    (combined-now.json from timezones-now.geojson.zip): land areas of time zones built from
    OpenStreetMap data, where zones that keep the same time from now on are merged. Licence: ODbL.
  * The IANA time zone database (public domain) from the "tzdata" Python package: the last line
    of a TZif file is the POSIX TZ string with the current rules of the zone.

For every region the script intersects its border with the areas of time zones and writes the zones
ordered by the area they cover. Zones which cover less than MIN_SHARE of the region are dropped:
borders of regions are not exact. At most MAX_ZONES zones are written.

Usage (takes about 20 minutes):
  uv run --with shapely --with tzdata tools/python/generate_mwm_time_zones.py \\
      data/borders combined-now.json libs/routing/mwm_time_zones.inc [shares_cache.json]
"""

import glob
import importlib.resources
import json
import math
import os
import sys

MIN_SHARE = 0.01
MAX_ZONES = 3

# Regions where areas of time zones overlap in the source data, so the order of zones by area is
# arbitrary. The official time of the country that the region belongs to in countries.txt goes first.
MAIN_ZONE_OVERRIDES = {
    "China_Xinjiang": "Asia/Manila",  # Beijing time (UTC+8) is official, UTC+6 is in use too.
    "Abkhazia": "Europe/Moscow",  # UTC+3 is used in the region, UTC+4 is the time of Georgia.
}


def posix_tz(tzid):
    data = importlib.resources.files("tzdata.zoneinfo").joinpath(*tzid.split("/")).read_bytes()
    assert data[:4] == b"TZif" and data[4] >= ord("2"), tzid
    return data.rstrip(b"\n").split(b"\n")[-1].decode()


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
    return {"shares": shares, "posix": {tzid: posix_tz(tzid) for tzid in sorted(set(tzids))}}


def main():
    borders_dir, tz_geojson, out_path = sys.argv[1:4]
    cache_path = sys.argv[4] if len(sys.argv) > 4 else None

    if cache_path and os.path.exists(cache_path):
        with open(cache_path) as f:
            data = json.load(f)
    else:
        data = calc_shares(borders_dir, tz_geojson)
        if cache_path:
            with open(cache_path, "w") as f:
                json.dump(data, f)

    lines = []
    for name, shares in sorted(data["shares"].items()):
        # Different zones of the source data can have the same rules.
        by_rules = {}
        for share, tzid in shares:
            rules = data["posix"][tzid]
            by_rules[rules] = by_rules.get(rules, 0.0) + share
        main_rules = data["posix"].get(MAIN_ZONE_OVERRIDES.get(name))
        zones = sorted(by_rules.items(), key=lambda kv: (kv[0] != main_rules, -kv[1], kv[0]))
        zones = [rules for i, (rules, share) in enumerate(zones) if i == 0 or share >= MIN_SHARE]
        if not zones:
            print("No time zone for", name, file=sys.stderr)
            continue
        assert all('"' not in z and "\\" not in z for z in zones + [name]), name
        zones = ", ".join('"%s"' % z for z in zones[:MAX_ZONES])
        lines.append('{"%s", {%s}},\n' % (name, zones))

    with open(out_path, "w") as f:
        f.write(
            "// Time zones of mwm regions as POSIX TZ strings: the zone of the largest part of a region,\n"
            "// then zones of its other parts. Generated by tools/python/generate_mwm_time_zones.py from\n"
            "// data/borders, the IANA time zone database (public domain) and time zone boundaries of\n"
            "// timezone-boundary-builder (OpenStreetMap data, ODbL). Do not edit.\n"
            "// clang-format off\n"
        )
        f.writelines(lines)
    print(len(lines), "regions written to", out_path)


if __name__ == "__main__":
    main()
