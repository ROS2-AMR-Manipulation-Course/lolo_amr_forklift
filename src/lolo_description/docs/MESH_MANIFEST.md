# Mesh manifest

## Original CAD assets (preserved, not edited)

| Files | Used by the model | Installed |
|---|---|---|
| `meshes/stl/` (7 files, millimetres) | Source of the visual meshes; used directly only for the see-through chassis | Yes |
| `meshes/dae/` (7 files) | No: inconsistent unit/scale data (design §8.1) | No |
| `meshes/drawing/` (7 PDF) | No: reference only | No |

## Derived assets

| File | Derived from | Method | Units | Triangles |
|---|---|---|---|---|
| `meshes/visual/*.dae` (7 files) | The matching `meshes/stl` files | `tools/make_visual_meshes.py`: every triangle kept, coordinates unchanged, vertices rounded to 0.001 mm, normals to 0.01; one colour assigned per triangle by mesh body or position | metres | same as source |
| `meshes/visual_gazebo/*.dae` (7 files) | Same source | Same script and geometry as `meshes/visual`; only the colour values differ (converted from sRGB to linear for Gazebo, orange tuned) | metres | same as source |
| `meshes/collision/fork_tine_tip.stl` | One tine of `Fork_Holder_148.894Kg.stl` | Convex loft of four rectangular cross-sections measured on the tine at x = -1264, -1255, -1204 and -800 mm, written by a temporary NumPy script. Centred on y = 0; x and z stay in the CAD frame. | metres | 28 |

The hull is a simplified envelope: it can differ from the rounded tip by a few millimetres.
Mass values in the CAD file names are not physical data and are not used.
