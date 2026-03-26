"""
OSM → DXF (SketchUp 建模用)
============================
3 图层，拓扑干净，BO 友好。

  ROAD     — 道路边界（buffer→union→提取边界，过滤碎片）
  BUILDING — 建筑体块（与道路做 difference，不相交）
  MOUNTAIN — 山体形状（与道路做 difference，不相交）

WGS84 (EPSG:4326) → EPSG:32650 (UTM 50N)

输出: 2_SU建模底图.dxf
"""

import xml.etree.ElementTree as ET
from collections import defaultdict

import ezdxf
from pyproj import Transformer
from shapely.geometry import LineString, Polygon
from shapely.ops import unary_union
from shapely.validation import make_valid

# ======================== 配置 ========================

OSM_FILE = r"C:\Users\lymangos\Desktop\周边\转塘地块.osm"
OUT_DXF = r"C:\Users\lymangos\Desktop\周边\4_SU建模底图_v4.dxf"

LEVELS_TO_HEIGHT = 3.0
LANE_WIDTH = 3.5
MIN_ROAD_RING_AREA = 50.0    # 道路边界环最小面积（m²），小于此值视为碎片
MIN_BUILDING_AREA = 4.0      # 裁剪后建筑最小面积（m²）
MIN_MOUNTAIN_AREA = 100.0    # 裁剪后山体最小面积（m²）
BUILDING_SETBACK = 9.0       # 建筑与道路的退让距离（m）
MOUNTAIN_SETBACK = 10.0      # 山体与道路的退让距离（m）

transformer = Transformer.from_crs("EPSG:4326", "EPSG:32650", always_xy=True)

ROAD_WIDTH = {
    "motorway": 28.0, "trunk": 20.0, "primary": 16.0,
    "secondary": 12.0, "tertiary": 9.0,
    "residential": 7.0, "unclassified": 7.0, "living_street": 6.0,
    "motorway_link": 8.0, "trunk_link": 7.0,
    "primary_link": 7.0, "secondary_link": 6.0, "tertiary_link": 5.0,
    "service": 4.0, "road": 7.0,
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


# ======================== 通用几何工具 ========================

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


def _all_polygons(geom):
    """从任意 shapely 几何体中提取所有 Polygon"""
    if geom is None or geom.is_empty:
        return []
    if geom.geom_type == "Polygon":
        return [geom]
    if geom.geom_type == "MultiPolygon":
        return list(geom.geoms)
    if geom.geom_type == "GeometryCollection":
        return [g for g in geom.geoms if g.geom_type == "Polygon"]
    return []


def coords_to_poly(coords):
    """坐标列表 → 有效 Polygon，失败返回 None"""
    pts = coords[:-1] if (len(coords) > 1 and coords[0] == coords[-1]) else coords
    if len(pts) < 3:
        return None
    try:
        poly = Polygon(pts)
        if not poly.is_valid:
            poly = make_valid(poly)
        poly = _largest_polygon(poly)
        if poly is None or poly.is_empty or poly.area < 1.0:
            return None
        return poly
    except Exception:
        return None


def poly_to_dxf_pts(poly):
    """Polygon → 去除闭合尾点的坐标列表，用于 LWPOLYLINE"""
    pts = list(poly.exterior.coords)
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    return pts


# ======================== 道路 buffer+union ========================

def build_road_union(ways, nodes):
    """
    所有道路中心线 → buffer → unary_union。
    返回 (merged_polygon, boundary_rings)。
    merged_polygon 用于后续对建筑/山体做 difference。
    boundary_rings 过滤掉碎片后用于绘制道路双线。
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

    # 提取边界环，过滤碎片
    boundaries = []
    skipped = 0
    for poly in _all_polygons(merged):
        ring_coords = list(poly.exterior.coords)
        ring_poly = Polygon(ring_coords)
        if ring_poly.area < MIN_ROAD_RING_AREA:
            skipped += 1
            continue
        boundaries.append(ring_coords)
        for ring in poly.interiors:
            interior_coords = list(ring.coords)
            interior_poly = Polygon(interior_coords)
            if interior_poly.area < MIN_ROAD_RING_AREA:
                skipped += 1
                continue
            boundaries.append(interior_coords)

    print(f"  合并后边界线: {len(boundaries)} 条  (过滤碎片: {skipped})")
    return merged, boundaries


# ======================== 建筑/山体 与道路做差集 ========================

def clip_features_by_road(features, road_union, min_area, setback, label):
    """
    将道路面域膨胀 setback 距离后，对每个要素做 difference，
    使要素与道路边线保持指定间距。
    """
    if setback > 0:
        expanded = road_union.buffer(setback, join_style="mitre", mitre_limit=2.0)
        if not expanded.is_valid:
            expanded = make_valid(expanded)
    else:
        expanded = road_union

    clipped = []
    clip_count = 0
    drop_count = 0

    for feat in features:
        poly = coords_to_poly(feat["coords"])
        if poly is None:
            continue

        if poly.intersects(expanded):
            try:
                diff = poly.difference(expanded)
                if diff.is_empty:
                    drop_count += 1
                    continue
                result = _largest_polygon(diff)
                if result is None or result.area < min_area:
                    drop_count += 1
                    continue
                clip_count += 1
                clipped.append({"poly": result, "tags": feat["tags"]})
            except Exception:
                clipped.append({"poly": poly, "tags": feat["tags"]})
        else:
            clipped.append({"poly": poly, "tags": feat["tags"]})

    print(f"  {label}: {len(clipped)} 个  (裁剪: {clip_count}, 删除: {drop_count})")
    return clipped


# ======================== DXF 写入 ========================

def write_dxf(road_bounds, buildings, mountains, path):
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()

    doc.layers.add("ROAD", color=7)
    doc.layers.add("BUILDING", color=3)
    doc.layers.add("MOUNTAIN", color=94)

    # --- 山体 ---
    mt_n = 0
    for feat in mountains:
        pts = poly_to_dxf_pts(feat["poly"])
        if len(pts) < 3:
            continue
        pl = msp.add_lwpolyline(pts, dxfattribs={"layer": "MOUNTAIN"})
        pl.close()
        mt_n += 1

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

    # --- 建筑（仅轮廓 + 高度标注）---
    bldg_n = 0
    for feat in buildings:
        pts = poly_to_dxf_pts(feat["poly"])
        if len(pts) < 3:
            continue

        pl = msp.add_lwpolyline(pts, dxfattribs={"layer": "BUILDING"})
        pl.close()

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
    print(f"  BUILDING : {bldg_n} 个建筑")
    print(f"  MOUNTAIN : {mt_n} 个山体")


# ======================== 主流程 ========================

def main():
    print("=" * 60)
    print("  OSM → DXF  SU建模精简版 v3")
    print("  ROAD / BUILDING / MOUNTAIN")
    print("=" * 60)

    nodes, ways, rels = parse_osm(OSM_FILE)
    print()

    road_union, road_bounds = build_road_union(ways, nodes)

    raw_buildings = collect_closed(ways, nodes, rels,
                                   lambda t: "building" in t)
    print(f"  原始建筑: {len(raw_buildings)}")
    buildings = clip_features_by_road(raw_buildings, road_union,
                                      MIN_BUILDING_AREA, BUILDING_SETBACK, "建筑裁剪后")

    raw_mountains = collect_closed(ways, nodes, rels,
                                    lambda t: (t.get("natural") in MOUNTAIN_NATURAL
                                               or t.get("landuse") in MOUNTAIN_LANDUSE))
    print(f"  原始山体: {len(raw_mountains)}")
    mountains = clip_features_by_road(raw_mountains, road_union,
                                       MIN_MOUNTAIN_AREA, MOUNTAIN_SETBACK, "山体裁剪后")

    write_dxf(road_bounds, buildings, mountains, OUT_DXF)
    print("\n完成!")


if __name__ == "__main__":
    main()
