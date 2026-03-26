"""
OSM → DXF (SketchUp 建模用)
============================
4 图层，BO 命令友好，拓扑干净。

  ROAD     — 道路边界（所有道路 buffer→union→提取边界，无断线）
  SITE     — 场地地块（居住/商业/工业等用地）
  BUILDING — 建筑体块（闭合轮廓 + 实心填充 + 高度标注）
  MOUNTAIN — 山体形状（林地/自然植被）

WGS84 (EPSG:4326) → EPSG:32650 (UTM 50N)

输出:
  2_SU建模底图.dxf
"""

import xml.etree.ElementTree as ET
from collections import defaultdict

import ezdxf
from pyproj import Transformer
from shapely.geometry import LineString, Polygon, MultiPolygon
from shapely.ops import unary_union
from shapely.validation import make_valid

# ======================== 配置 ========================

OSM_FILE = r"C:\Users\lymangos\Desktop\周边\转塘地块.osm"
OUT_DXF = r"C:\Users\lymangos\Desktop\周边\2_SU建模底图.dxf"

LEVELS_TO_HEIGHT = 3.0
LANE_WIDTH = 3.5

transformer = Transformer.from_crs("EPSG:4326", "EPSG:32650", always_xy=True)

ROAD_WIDTH = {
    "motorway": 28.0, "trunk": 20.0, "primary": 16.0,
    "secondary": 12.0, "tertiary": 9.0,
    "residential": 7.0, "unclassified": 7.0, "living_street": 6.0,
    "motorway_link": 8.0, "trunk_link": 7.0,
    "primary_link": 7.0, "secondary_link": 6.0, "tertiary_link": 5.0,
    "service": 4.0, "road": 7.0,
}

SITE_VALUES = {
    "residential", "commercial", "industrial", "construction",
    "retail", "institutional", "education",
}

MOUNTAIN_NATURAL = {"wood", "scrub", "heath", "bare_rock"}
MOUNTAIN_LANDUSE = {"forest"}


def to_xy(lon, lat):
    return transformer.transform(lon, lat)


# ======================== OSM 解析 ========================

def parse_osm(path):
    print(f"解析: {path}")
    tree = ET.parse(path)
    root = tree.getroot()
    nodes, ways, rels = {}, {}, []

    for e in root:
        if e.tag == "node":
            nid = int(e.attrib["id"])
            nodes[nid] = (float(e.attrib["lon"]), float(e.attrib["lat"]),
                          {t.attrib["k"]: t.attrib["v"] for t in e.findall("tag")})
        elif e.tag == "way":
            wid = int(e.attrib["id"])
            ways[wid] = (
                [int(nd.attrib["ref"]) for nd in e.findall("nd")],
                {t.attrib["k"]: t.attrib["v"] for t in e.findall("tag")},
            )
        elif e.tag == "relation":
            rels.append((
                int(e.attrib["id"]),
                [{"type": m.attrib["type"], "ref": int(m.attrib["ref"]),
                  "role": m.attrib.get("role", "")} for m in e.findall("member")],
                {t.attrib["k"]: t.attrib["v"] for t in e.findall("tag")},
            ))

    print(f"  节点={len(nodes)}  路径={len(ways)}  关系={len(rels)}")
    return nodes, ways, rels


def way_xy(refs, nodes):
    pts = []
    for nid in refs:
        if nid in nodes:
            lon, lat, _ = nodes[nid]
            pts.append(to_xy(lon, lat))
    return pts


def closed(refs):
    return len(refs) >= 4 and refs[0] == refs[-1]


def get_width(tags, hw):
    if "width" in tags:
        try:
            return float(tags["width"].replace("m", "").strip())
        except ValueError:
            pass
    if "lanes" in tags:
        try:
            return int(tags["lanes"]) * LANE_WIDTH
        except ValueError:
            pass
    return ROAD_WIDTH.get(hw, 7.0)


def get_height(tags):
    for k in ("building:height", "height"):
        if k in tags:
            try:
                return float(tags[k].replace("m", "").strip())
            except ValueError:
                pass
    if "building:levels" in tags:
        try:
            return float(tags["building:levels"]) * LEVELS_TO_HEIGHT
        except ValueError:
            pass
    return None


def collect_closed(ways, nodes, rels, match):
    out = []
    for wid, (refs, tags) in ways.items():
        if not match(tags) or not closed(refs):
            continue
        pts = way_xy(refs, nodes)
        if len(pts) >= 4:
            out.append({"coords": pts, "tags": tags})
    for rid, members, tags in rels:
        if tags.get("type") != "multipolygon" or not match(tags):
            continue
        for m in members:
            if m["type"] != "way" or m["role"] != "outer":
                continue
            if m["ref"] not in ways:
                continue
            refs2, _ = ways[m["ref"]]
            if not closed(refs2):
                continue
            pts = way_xy(refs2, nodes)
            if len(pts) >= 4:
                out.append({"coords": pts, "tags": tags})
    return out


# ======================== 道路 buffer+union ========================

def build_road_boundaries(ways, nodes):
    """
    所有道路中心线 → buffer 成面域 → unary_union 合并
    → 提取合并后的外边界和内环，作为干净的道路双线。
    交叉口自然融合，无毛刺断线。
    """
    road_polys = []
    hw_counts = defaultdict(int)

    for wid, (refs, tags) in ways.items():
        hw = tags.get("highway")
        if hw not in ROAD_WIDTH:
            continue
        pts = way_xy(refs, nodes)
        if len(pts) < 2:
            continue
        try:
            line = LineString(pts)
            if line.length < 0.5:
                continue
            w = get_width(tags, hw)
            poly = line.buffer(w / 2.0, cap_style="flat", join_style="mitre", mitre_limit=2.0)
            if poly.is_valid and not poly.is_empty:
                road_polys.append(poly)
                hw_counts[hw] += 1
        except Exception:
            continue

    print(f"  道路 buffer: {len(road_polys)} 个")
    for k, v in sorted(hw_counts.items()):
        print(f"    {k}: {v}  (W={ROAD_WIDTH.get(k, 7):.0f}m)")

    print("  合并道路面域 (unary_union)...")
    merged = unary_union(road_polys)
    if not merged.is_valid:
        merged = make_valid(merged)

    boundaries = []
    polys = []
    if merged.geom_type == "Polygon":
        polys = [merged]
    elif merged.geom_type == "MultiPolygon":
        polys = list(merged.geoms)

    for poly in polys:
        boundaries.append(list(poly.exterior.coords))
        for ring in poly.interiors:
            boundaries.append(list(ring.coords))

    print(f"  合并后边界线: {len(boundaries)} 条 (外环+内环)")
    return boundaries


# ======================== 建筑清洗 ========================

def clean_building_coords(coords):
    """确保建筑轮廓是有效的闭合多边形，修复自交"""
    if coords[0] == coords[-1]:
        pts = coords[:-1]
    else:
        pts = coords
    if len(pts) < 3:
        return None
    try:
        poly = Polygon(pts)
        if not poly.is_valid:
            poly = make_valid(poly)
        poly = _largest_polygon(poly)
        if poly is None or poly.is_empty or poly.area < 1.0:
            return None
        return list(poly.exterior.coords)
    except Exception:
        return None


def _largest_polygon(geom):
    if geom is None or geom.is_empty:
        return None
    if geom.geom_type == "Polygon":
        return geom
    if geom.geom_type == "MultiPolygon":
        return max(geom.geoms, key=lambda g: g.area)
    if geom.geom_type == "GeometryCollection":
        ps = [g for g in geom.geoms if g.geom_type == "Polygon"]
        return max(ps, key=lambda g: g.area) if ps else None
    return None


# ======================== DXF 写入 ========================

def write_dxf(road_bounds, sites, buildings, mountains, path):
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()

    doc.layers.add("ROAD", color=7)
    doc.layers.add("SITE", color=2)
    doc.layers.add("BUILDING", color=3)
    doc.layers.add("MOUNTAIN", color=94)

    # --- 山体 ---
    mt_n = 0
    for feat in mountains:
        pts = clean_building_coords(feat["coords"])
        if pts is None:
            continue
        if pts[0] == pts[-1]:
            pts = pts[:-1]
        pl = msp.add_lwpolyline(pts, dxfattribs={"layer": "MOUNTAIN"})
        pl.close()
        mt_n += 1

    # --- 场地地块 ---
    site_n = 0
    for feat in sites:
        pts = clean_building_coords(feat["coords"])
        if pts is None:
            continue
        if pts[0] == pts[-1]:
            pts = pts[:-1]
        pl = msp.add_lwpolyline(pts, dxfattribs={"layer": "SITE"})
        pl.close()
        site_n += 1

    # --- 道路边界 ---
    road_n = 0
    for ring in road_bounds:
        pts = ring
        if len(pts) > 1 and pts[0] == pts[-1]:
            pts = pts[:-1]
        if len(pts) < 3:
            continue
        pl = msp.add_lwpolyline(pts, dxfattribs={"layer": "ROAD"})
        pl.close()
        road_n += 1

    # --- 建筑（轮廓 + 实心填充） ---
    bldg_n = 0
    for feat in buildings:
        pts = clean_building_coords(feat["coords"])
        if pts is None:
            continue
        if pts[0] == pts[-1]:
            pts = pts[:-1]
        if len(pts) < 3:
            continue

        pl = msp.add_lwpolyline(pts, dxfattribs={"layer": "BUILDING"})
        pl.close()

        hatch = msp.add_hatch(dxfattribs={"layer": "BUILDING"})
        hatch.set_solid_fill(color=3)
        hatch.paths.add_polyline_path(
            [(p[0], p[1]) for p in pts],
            is_closed=True,
        )

        tags = feat["tags"]
        height = get_height(tags)
        name = tags.get("name", "")
        levels = tags.get("building:levels", "")
        parts = []
        if name:
            parts.append(name)
        if height is not None:
            parts.append(f"H={height:.1f}m")
        if levels:
            parts.append(f"{levels}F")
        if parts:
            cx = sum(p[0] for p in pts) / len(pts)
            cy = sum(p[1] for p in pts) / len(pts)
            msp.add_text(
                " ".join(parts),
                dxfattribs={"layer": "BUILDING", "height": 2.0, "insert": (cx, cy)},
            )

        bldg_n += 1

    doc.saveas(path)
    print(f"\n输出: {path}")
    print(f"  ROAD     : {road_n} 条闭合边界")
    print(f"  SITE     : {site_n} 个地块")
    print(f"  BUILDING : {bldg_n} 个建筑 (含填充)")
    print(f"  MOUNTAIN : {mt_n} 个山体")


# ======================== 主流程 ========================

def main():
    print("=" * 60)
    print("  OSM → DXF  SU建模精简版")
    print("  ROAD / SITE / BUILDING / MOUNTAIN")
    print("=" * 60)

    nodes, ways, rels = parse_osm(OSM_FILE)
    print()

    road_bounds = build_road_boundaries(ways, nodes)

    sites = collect_closed(ways, nodes, rels,
                           lambda t: t.get("landuse") in SITE_VALUES)
    print(f"  场地地块: {len(sites)}")

    buildings = collect_closed(ways, nodes, rels,
                               lambda t: "building" in t)
    print(f"  建筑: {len(buildings)}")

    mountains = collect_closed(ways, nodes, rels,
                                lambda t: (t.get("natural") in MOUNTAIN_NATURAL
                                           or t.get("landuse") in MOUNTAIN_LANDUSE))
    print(f"  山体: {len(mountains)}")

    write_dxf(road_bounds, sites, buildings, mountains, OUT_DXF)
    print("\n完成!")


if __name__ == "__main__":
    main()
