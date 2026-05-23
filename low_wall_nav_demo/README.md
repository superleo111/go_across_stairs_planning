# Low-Wall Crossing Navigation Demo

This directory implements the prototype described in
`../nav_2_smac_lattice_low_wall_crossing_spec.md`.

Run the default scene:

```bash
python3 src_mr/low_wall_nav_demo/main.py
```

Useful options:

```bash
python3 src_mr/low_wall_nav_demo/main.py \
  --start 0.25 1.0 1.57079632679 \
  --goal -1.2 4.0 \
  --resolution 0.10 \
  --output /tmp/low_wall_nav_result.png
```

The program prints the selected crossing candidate, A* expansion count,
trajectory size, velocity command count, and writes a static matplotlib
visualization.

