# OSM → DXF 场地周边建模工具

将 OpenStreetMap 数据转换为 AutoCAD DXF，用于场地周边环境快速建模。

## 功能

- 解析 `.osm` 文件中的建筑、道路、地块、山体
- 坐标从 WGS84 (EPSG:4326) 投影到 UTM (EPSG:32650)
- 输出 AutoCAD / SketchUp 可直接使用的 DXF

### osm_to_dxf.py — 完整版

提取全部要素，道路带宽度属性，包含水系、公园等。

| 图层 | 内容 |
|------|------|
| BUILDING | 建筑轮廓 + 高度标注 |
| ROAD_* | 按等级分层的道路（带 const_width） |
| NATURAL_WOOD / WATER | 山体林地 / 水域 |
| LANDUSE_* | 各类用地 |

### 1_osm转dxf_SU建模版.py — SU 建模精简版

4 图层，道路 buffer+union 生成干净双线，建筑带实心填充，拓扑干净可直接 BO。

| 图层 | 内容 |
|------|------|
| ROAD | 道路边界（buffer 合并后的闭合轮廓，无断线） |
| SITE | 场地地块 |
| BUILDING | 建筑体块（轮廓 + HATCH 填充 + 高度标注） |
| MOUNTAIN | 山体形状 |

## 道路宽度规则

| 类型 | 默认宽度 |
|------|---------|
| motorway | 28m |
| trunk | 20m |
| primary | 16m |
| secondary | 12m |
| tertiary | 9m |
| residential | 7m |

优先使用 OSM 的 `width` / `lanes` 标签，无标签时按类型取默认值。

## 使用

```bash
pip install ezdxf shapely pyproj numpy
```

修改脚本顶部的 `OSM_FILE` 和 `OUT_DXF` 路径，然后运行：

```bash
python osm_to_dxf.py                # 完整版
python 1_osm转dxf_SU建模版.py       # SU 建模版
```
