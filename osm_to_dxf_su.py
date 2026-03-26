"""
OSM → DXF (SketchUp 建模用精简版)
===================================
4 个图层：
  1. ROAD       — 道路双线（左右道路边线）
  2. SITE       — 场地地块（居住/商业/工业等用地边界）
  3. BUILDING   — 建筑体块轮廓（含高度标注）
  4. MOUNTAIN   — 山体大致形状（林地/自然植被边界）

WGS84 (EPSG:4326) → EPSG:32650 (UTM 50N)
"""

import xml.etree.ElementTree as ET
from collections import defaultdict
from datetime import datetime

import ezdxf
from pyproj import Transformer
from shapely.geometry import LineString

# ======================== 配置 ========================

OSM_FILE = r"C:\Users\lymangos\Desktop\周边\转塘地块.osm"
ts = datetime.now().strftime("%H-%M-%S")
OUT_DXF = rf"C:\Users\lymangos\Desktop\周边\su_model_{ts}.dxf"

LEVELS_TO_HEIGHT = 3.0
LANE_WIDTH = 3.5

transformer = Transformer.from_crs("EPSG:4326", "EPSG:32650", always_xy=True)

ROAD_WIDTH_DEFAULTS = {
    "motorway": 28.0, "trunk": 20.0, "primary": 16.0,
    "secondary": 12.0, "tertiary": 9.0,
    "residential": 7.0, "unclassified": 7.0, "living_street": 6.0,
    "motorway_link": 8.0, "trunk_link": 7.0,
    "primary_link": 7.0, "secondary_link": 6.0, "tertiary_link": 5.0,
    "service": 4.0, "road": 7.0,
}

ROAD_TYPES = set(ROAD_WIDTH_DEFAULTS.keys())

SITE_VALUES = {
    "residential", "commercial", "industrial", "construction",
    "retail", "institutional", "education",
}

MOUNTAIN_NATURAL = {"wood", "scrub", "heath", "bare_rock"}
MOUNTAIN_LANDUSE = {"forest"}


def lonlat_to_xy(lon, lat):
    return transformer.transform(lon, lat)


# ======================== OSM 解析 ========================

def parse_osm(filepath):
    print(f"解析 OSM: {filepath}")
    tree = ET.parse(filepath)
    root = tree.getroot()
    nodes, ways, relations = {}, {}, []

    for elem in root:
        if elem.tag == "node":
            nid = int(elem.attrib["id"])
            nodes[nid] = {
                "lat": float(elem.attrib["lat"]),
                "lon": float(elem.attrib["lon"]),
                "tags": {t.attrib["k"]: t.attrib["v"] for t in elem.findall("tag")},
            }
        elif elem.tag == "way":
            wid = int(elem.attrib["id"])
            ways[wid] = {
                "nd_refs": [int(nd.attrib["ref"]) for nd in elem.findall("nd")],
                "tags": {t.attrib["k"]: t.attrib["v"] for t in elem.findall("tag")},
            }
        elif elem.tag == "relation":
            members = [{
                "type": m.attrib["type"],
                "ref": int(m.attrib["ref"]),
                "role": m.attrib.get("role", ""),
            } for m in elem.findall("member")]
            relations.append({
                "id": int(elem.attrib["id"]),
                "members": members,
                "tags": {t.attrib["k"]: t.attrib["v"] for t in elem.findall("tag")},
            })

    print(f"  节点: {len(nodes)}  路径: {len(ways)}  关系: {len(relations)}")
    return nodes, ways, relations


def way_coords(way, nodes):
    coords = []
    for nid in way["nd_refs"]:
        if nid in nodes:
            n = nodes[nid]
            coords.append(lonlat_to_xy(n["lon"], n["lat"]))
    return coords


def is_closed(way):
    refs = way["nd_refs"]
    return len(refs) >= 4 and refs[0] == refs[-1]


def _get_road_width(tags, hw):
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
    return ROAD_WIDTH_DEFAULTS.get(hw, 7.0)


def _get_height(tags):
    for key in ("building:height", "height"):
        if key in tags:
            try:
                return float(tags[key].replace("m", "").strip())
            except ValueError:
                pass
    if "building:levels" in tags:
        try:
            return float(tags["building:levels"]) * LEVELS_TO_HEIGHT
        except ValueError:
            pass
    return None


def _collect_closed_polygons(ways, nodes, relations, match_fn):
    """通用：从 ways 和 relations 中收集符合条件的闭合多边形"""
    results = []

    for wid, way in ways.items():
        if not match_fn(way["tags"]):
            continue
        if not is_closed(way):
            continue
        coords = way_coords(way, nodes)
        if len(coords) >= 4:
            results.append({"coords": coords, "tags": way["tags"]})

    for rel in relations:
        if rel["tags"].get("type") != "multipolygon":
            continue
        if not match_fn(rel["tags"]):
            continue
        for member in rel["members"]:
            if member["type"] != "way" or member["role"] != "outer":
                continue
            if member["ref"] not in ways:
                continue
            way = ways[member["ref"]]
            if not is_closed(way):
                continue
            coords = way_coords(way, nodes)
            if len(coords) >= 4:
                results.append({"coords": coords, "tags": rel["tags"]})

    return results


# ======================== 道路双线生成 ========================

def offset_line(coords, distance):
    """将折线向一侧偏移 distance，返回偏移后的坐标列表"""
    try:
        line = LineString(coords)
        if line.length < 0.1:
            return None
        offset = line.offset_curve(distance)
        if offset.is_empty:
            return None
        if offset.geom_type == "MultiLineString":
            longest = max(offset.geoms, key=lambda g: g.length)
            return list(longest.coords)
        return list(offset.coords)
    except Exception:
        return None


def build_road_double_lines(ways, nodes):
    """为每条道路生成左右两条边线"""
    roads = []
    for wid, way in ways.items():
        tags = way["tags"]
        hw = tags.get("highway")
        if hw not in ROAD_TYPES:
            continue
        coords = way_coords(way, nodes)
        if len(coords) < 2:
            continue
        width = _get_road_width(tags, hw)
        half_w = width / 2.0

        left = offset_line(coords, half_w)
        right = offset_line(coords, -half_w)
        if left and right:
            roads.append({"left": left, "right": right, "width": width, "highway": hw})

    hw_counts = defaultdict(int)
    for r in roads:
        hw_counts[r["highway"]] += 1
    print(f"  道路双线: {len(roads)} 条")
    for k, v in sorted(hw_counts.items()):
        print(f"    {k}: {v}  (W={ROAD_WIDTH_DEFAULTS.get(k, 7):.0f}m)")
    return roads


# ======================== DXF 写入 ========================

def write_dxf(roads, sites, buildings, mountains, output_path):
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()

    doc.layers.add("ROAD", color=7)       # 白
    doc.layers.add("SITE", color=2)       # 黄
    doc.layers.add("BUILDING", color=3)   # 绿
    doc.layers.add("MOUNTAIN", color=94)  # 深绿

    # --- 山体 ---
    mt_count = 0
    for feat in mountains:
        pts = feat["coords"]
        if pts[0] == pts[-1]:
            pts = pts[:-1]
        if len(pts) < 3:
            continue
        pl = msp.add_lwpolyline(pts, dxfattribs={"layer": "MOUNTAIN"})
        pl.close()
        mt_count += 1

    # --- 场地地块 ---
    site_count = 0
    for feat in sites:
        pts = feat["coords"]
        if pts[0] == pts[-1]:
            pts = pts[:-1]
        if len(pts) < 3:
            continue
        pl = msp.add_lwpolyline(pts, dxfattribs={"layer": "SITE"})
        pl.close()
        site_count += 1

    # --- 道路双线 ---
    road_count = 0
    for road in roads:
        msp.add_lwpolyline(road["left"], dxfattribs={"layer": "ROAD"})
        msp.add_lwpolyline(road["right"], dxfattribs={"layer": "ROAD"})
        road_count += 1

    # --- 建筑 ---
    bldg_count = 0
    for feat in buildings:
        pts = feat["coords"]
        if pts[0] == pts[-1]:
            pts = pts[:-1]
        if len(pts) < 3:
            continue
        pl = msp.add_lwpolyline(pts, dxfattribs={"layer": "BUILDING"})
        pl.close()
        bldg_count += 1

        height = _get_height(feat["tags"])
        name = feat["tags"].get("name", "")
        levels = feat["tags"].get("building:levels", "")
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

    doc.saveas(output_path)
    print(f"\n输出: {output_path}")
    print(f"  ROAD     : {road_count} 条道路 × 2 = {road_count * 2} 根线")
    print(f"  SITE     : {site_count} 个地块")
    print(f"  BUILDING : {bldg_count} 个建筑")
    print(f"  MOUNTAIN : {mt_count} 个山体")


# ======================== 主流程 ========================

def main():
    print("=" * 60)
    print("  OSM → DXF  SketchUp 建模精简版")
    print("  图层: ROAD / SITE / BUILDING / MOUNTAIN")
    print("=" * 60)

    nodes, ways, relations = parse_osm(OSM_FILE)
    print()

    roads = build_road_double_lines(ways, nodes)

    sites = _collect_closed_polygons(
        ways, nodes, relations,
        lambda tags: tags.get("landuse") in SITE_VALUES,
    )
    print(f"  场地地块: {len(sites)} 个")

    buildings = _collect_closed_polygons(
        ways, nodes, relations,
        lambda tags: "building" in tags,
    )
    print(f"  建筑: {len(buildings)} 个")

    mountains = _collect_closed_polygons(
        ways, nodes, relations,
        lambda tags: (
            tags.get("natural") in MOUNTAIN_NATURAL
            or tags.get("landuse") in MOUNTAIN_LANDUSE
        ),
    )
    print(f"  山体: {len(mountains)} 个")

    write_dxf(roads, sites, buildings, mountains, OUT_DXF)
    print("\n完成!")


if __name__ == "__main__":
    main()
