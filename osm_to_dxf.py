"""
OSM → DXF 转换器
=================
解析 .osm 文件中的建筑轮廓和道路，
从 WGS84 (EPSG:4326) 投影到 EPSG:32650 (UTM 50N)，
导出 AutoCAD 可直接编辑的 DXF 文件。

建筑高度属性 (building:height / building:levels) 保留为文字标注。
"""

import xml.etree.ElementTree as ET
from collections import defaultdict
from datetime import datetime

import ezdxf
from pyproj import Transformer

# ======================== 配置 ========================

OSM_FILE = r"C:\Users\lymangos\Desktop\周边\转塘地块.osm"
ts = datetime.now().strftime("%H-%M-%S")
OUT_DXF = f"buildings_roads_{ts}.dxf"

ROAD_TYPES = {
    "motorway", "trunk", "primary", "secondary", "tertiary",
    "residential", "unclassified", "service", "living_street",
    "motorway_link", "trunk_link", "primary_link", "secondary_link",
    "tertiary_link", "road", "pedestrian", "footway", "cycleway",
    "track", "path",
}

ROAD_COLORS = {
    "motorway": 1, "trunk": 1, "motorway_link": 1, "trunk_link": 1,
    "primary": 6, "primary_link": 6,
    "secondary": 2, "secondary_link": 2,
    "tertiary": 3, "tertiary_link": 3,
    "residential": 30, "unclassified": 30, "living_street": 30,
    "service": 9, "road": 9,
    "pedestrian": 8, "footway": 8, "cycleway": 8,
    "track": 8, "path": 8,
}

LEVELS_TO_HEIGHT = 3.0  # 每层楼高度（米）

transformer = Transformer.from_crs("EPSG:4326", "EPSG:32650", always_xy=True)


def lonlat_to_xy(lon, lat):
    return transformer.transform(lon, lat)


# ======================== OSM 解析 ========================

def parse_osm(filepath):
    """解析 OSM XML，返回 nodes, ways, relations"""
    print(f"解析 OSM 文件: {filepath}")
    tree = ET.parse(filepath)
    root = tree.getroot()

    nodes = {}
    ways = {}
    relations = []

    for elem in root:
        if elem.tag == "node":
            nid = int(elem.attrib["id"])
            lat = float(elem.attrib["lat"])
            lon = float(elem.attrib["lon"])
            tags = {t.attrib["k"]: t.attrib["v"] for t in elem.findall("tag")}
            nodes[nid] = {"lat": lat, "lon": lon, "tags": tags}

        elif elem.tag == "way":
            wid = int(elem.attrib["id"])
            nd_refs = [int(nd.attrib["ref"]) for nd in elem.findall("nd")]
            tags = {t.attrib["k"]: t.attrib["v"] for t in elem.findall("tag")}
            ways[wid] = {"nd_refs": nd_refs, "tags": tags}

        elif elem.tag == "relation":
            rid = int(elem.attrib["id"])
            members = []
            for m in elem.findall("member"):
                members.append({
                    "type": m.attrib["type"],
                    "ref": int(m.attrib["ref"]),
                    "role": m.attrib.get("role", ""),
                })
            tags = {t.attrib["k"]: t.attrib["v"] for t in elem.findall("tag")}
            relations.append({"id": rid, "members": members, "tags": tags})

    print(f"  节点: {len(nodes)}, 路径: {len(ways)}, 关系: {len(relations)}")
    return nodes, ways, relations


def way_to_coords(way, nodes):
    """将 way 的节点引用列表转为投影后坐标列表"""
    coords = []
    for nid in way["nd_refs"]:
        if nid not in nodes:
            continue
        n = nodes[nid]
        x, y = lonlat_to_xy(n["lon"], n["lat"])
        coords.append((x, y))
    return coords


def is_closed(way):
    refs = way["nd_refs"]
    return len(refs) >= 4 and refs[0] == refs[-1]


# ======================== 提取要素 ========================

def extract_buildings(ways, nodes, relations):
    """提取所有建筑（含 way 建筑和 relation multipolygon 建筑）"""
    buildings = []

    for wid, way in ways.items():
        tags = way["tags"]
        if "building" not in tags:
            continue
        if not is_closed(way):
            continue
        coords = way_to_coords(way, nodes)
        if len(coords) < 4:
            continue

        height = _get_height(tags)
        buildings.append({
            "id": wid,
            "coords": coords,
            "type": tags.get("building", "yes"),
            "name": tags.get("name", ""),
            "height": height,
            "levels": tags.get("building:levels", ""),
        })

    for rel in relations:
        tags = rel["tags"]
        if tags.get("type") != "multipolygon":
            continue
        if "building" not in tags:
            continue

        height = _get_height(tags)
        for member in rel["members"]:
            if member["type"] != "way" or member["role"] != "outer":
                continue
            wid = member["ref"]
            if wid not in ways:
                continue
            way = ways[wid]
            if not is_closed(way):
                continue
            coords = way_to_coords(way, nodes)
            if len(coords) < 4:
                continue
            buildings.append({
                "id": rel["id"],
                "coords": coords,
                "type": tags.get("building", "yes"),
                "name": tags.get("name", ""),
                "height": height,
                "levels": tags.get("building:levels", ""),
            })

    print(f"  建筑: {len(buildings)} 个")
    return buildings


def _get_height(tags):
    """从 tags 中推算建筑高度（米）"""
    if "building:height" in tags:
        try:
            return float(tags["building:height"].replace("m", "").strip())
        except ValueError:
            pass
    if "height" in tags:
        try:
            return float(tags["height"].replace("m", "").strip())
        except ValueError:
            pass
    if "building:levels" in tags:
        try:
            return float(tags["building:levels"]) * LEVELS_TO_HEIGHT
        except ValueError:
            pass
    return None


def extract_roads(ways, nodes):
    """提取所有道路"""
    roads = []
    for wid, way in ways.items():
        tags = way["tags"]
        hw = tags.get("highway")
        if hw not in ROAD_TYPES:
            continue
        coords = way_to_coords(way, nodes)
        if len(coords) < 2:
            continue
        roads.append({
            "id": wid,
            "coords": coords,
            "highway": hw,
            "name": tags.get("name", ""),
            "lanes": tags.get("lanes", ""),
        })

    road_counts = defaultdict(int)
    for r in roads:
        road_counts[r["highway"]] += 1
    print(f"  道路: {len(roads)} 条")
    for k, v in sorted(road_counts.items()):
        print(f"    {k}: {v}")
    return roads


# ======================== DXF 写入 ========================

def write_dxf(buildings, roads, output_path):
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()

    doc.layers.add("BUILDING", color=3)
    doc.layers.add("BUILDING_LABEL", color=2)
    doc.layers.add("ROAD_PRIMARY", color=6)
    doc.layers.add("ROAD_SECONDARY", color=2)
    doc.layers.add("ROAD_TERTIARY", color=3)
    doc.layers.add("ROAD_RESIDENTIAL", color=30)
    doc.layers.add("ROAD_SERVICE", color=9)
    doc.layers.add("ROAD_OTHER", color=8)

    bldg_count = 0
    for bldg in buildings:
        coords = bldg["coords"]
        pts = coords[:-1] if coords[0] == coords[-1] else coords
        if len(pts) < 3:
            continue

        pl = msp.add_lwpolyline(
            [(x, y) for x, y in pts],
            dxfattribs={"layer": "BUILDING"},
        )
        pl.close()
        bldg_count += 1

        label_parts = []
        if bldg["name"]:
            label_parts.append(bldg["name"])
        if bldg["height"] is not None:
            label_parts.append(f"H={bldg['height']:.1f}m")
        if bldg["levels"]:
            label_parts.append(f"{bldg['levels']}F")

        if label_parts:
            cx = sum(p[0] for p in pts) / len(pts)
            cy = sum(p[1] for p in pts) / len(pts)
            msp.add_text(
                " ".join(label_parts),
                dxfattribs={
                    "layer": "BUILDING_LABEL",
                    "height": 2.0,
                    "insert": (cx, cy),
                },
            )

    road_count = 0
    for road in roads:
        coords = road["coords"]
        if len(coords) < 2:
            continue

        hw = road["highway"]
        if hw in ("primary", "primary_link"):
            layer = "ROAD_PRIMARY"
        elif hw in ("secondary", "secondary_link"):
            layer = "ROAD_SECONDARY"
        elif hw in ("tertiary", "tertiary_link"):
            layer = "ROAD_TERTIARY"
        elif hw in ("residential", "unclassified", "living_street"):
            layer = "ROAD_RESIDENTIAL"
        elif hw == "service":
            layer = "ROAD_SERVICE"
        else:
            layer = "ROAD_OTHER"

        msp.add_lwpolyline(
            [(x, y) for x, y in coords],
            dxfattribs={"layer": layer},
        )
        road_count += 1

    doc.saveas(output_path)
    print(f"\n写入 DXF: {output_path}")
    print(f"  建筑轮廓: {bldg_count}")
    print(f"  道路线段: {road_count}")


# ======================== 主入口 ========================

def main():
    print("=" * 60)
    print("  OSM → DXF 转换器 (WGS84 → EPSG:32650)")
    print("=" * 60)

    nodes, ways, relations = parse_osm(OSM_FILE)
    buildings = extract_buildings(ways, nodes, relations)
    roads = extract_roads(ways, nodes)
    write_dxf(buildings, roads, OUT_DXF)

    print("\n完成!")


if __name__ == "__main__":
    main()
