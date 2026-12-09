# Phase 9A.3 asset credits

**Mina — 3D Person, Toddler standing** was authored by Innerscene using
MakeHuman/MPFB assets and dedicated to the public domain under **CC0 1.0**.
The source page and its GLB copyright metadata both grant redistribution and
modification. This is a fictional character built from age morphs, with a
nominal source age of two years. [Innerscene source](https://www.innerscene.com/tools/library/3d-parts/mina-3d-person-toddler-standing-a3361460) · [CC0 legal terms](https://creativecommons.org/publicdomain/zero/1.0/) · [MPFB core asset terms](https://github.com/makehumancommunity/mpfb2/blob/master/LICENSE.md)

The original download is a posed, textured mesh without a skin or animations.
The checked-in Gazebo derivative adds an 18-joint rig, normalized skin
weights and project-authored animation. It converts axes and units, trims
hidden geometry, trims hair and facial cards against the source opacity map,
and converts eight diffuse textures to JPEG at up to 1024 px per side.
The file contains no child scan or imported motion capture.

## Repeat the conversion

The checked-in COLLADA and textures are sufficient for runtime. To reproduce
the asset, use Python 3 with NumPy, PyYAML and Pillow, and fetch only the
publisher's original GLB. The converter verifies its exact SHA-256.

```zsh
cd /home/hiwonder/jethexa_vm/phase-9a3-ws/src/toddler_sim
curl -fL 'https://www.innerscene.com/api/library/mina-3d-person-toddler-standing-a3361460/download' -o /tmp/phase9a3-mina.glb
sha256sum /tmp/phase9a3-mina.glb
OPENBLAS_NUM_THREADS=1 python3 tools/phase9a3/build_character.py \
  /tmp/phase9a3-mina.glb models/animated_toddler config/animated_toddler_routes.yaml
```

Expected source SHA-256
`5b252559ef2ed997c9b0aab2c6572ad3b2c8341aa19e1730074d7eba4a9fec97`.
A different publisher revision requires inspection before rebuilding.
