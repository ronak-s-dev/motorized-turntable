# 100T GT2 driven pulley (6 mm belt)

**Status: DRAFT, toothed ring only.** The attachment to the Ebco TTM3G-8
rotating ring is not designed yet. It needs real bearing measurements
(underside photo with a rule, centre-opening diameter, which ring turns,
hole positions on the turning ring). Do not print the full ring as a final part.

## Geometry

| Item | Value | Source |
|---|---|---|
| Teeth | 100 | handover (confirmed choice) |
| Belt | GT2, 2 mm pitch, 6 mm wide | handover |
| Pitch diameter | 63.66 mm | 100 × 2 / π |
| Outside diameter (tooth tips) | 63.15 mm | PD − 2 × 0.254 mm PLD |
| Toothed face width | 8.0 mm | design choice: 6 mm belt + 1 mm each side |
| Flanges | 1.5 mm thick, 2 mm tall | design choice |
| Inner diameter | 49.6 mm | **placeholder** until hub/attachment is designed |
| Ratio with 20T motor pulley | 5 : 1 | handover (motor pulley provisional) |

All of these are parameters at the top of `gt2_driven_pulley.py`.

## Files

- `gt2_driven_pulley.py` – CadQuery source (`pip install cadquery`)
- `out/gt2_100T_test_slice.stl/.step` – 3 mm slice, no flanges, for belt-fit test
- `out/gt2_100T_ring_DRAFT.stl/.step` – full toothed ring with flanges (no attachment yet)

```
python3 gt2_driven_pulley.py --test   # test slice
python3 gt2_driven_pulley.py          # full ring
```

## Belt-fit test (do this first, ~10 min print)

1. Print `gt2_100T_test_slice.stl` with the settings below.
2. Wrap a length of the real 6 mm GT2 belt around it, teeth in.
3. Good fit: belt teeth drop fully into every groove with finger pressure and
   no rocking. If teeth ride on top or bind, raise `GROOVE_TOL` by 0.05 mm and
   reprint. If the belt slops around, lower it by 0.05 mm.
4. Check the OD with calipers: expect about 63.1–63.2 mm across tooth tips.

## Print settings (PETG recommended)

| Setting | Value | Why |
|---|---|---|
| Material | PETG (ASA also fine) | tougher than PLA, less creep under constant belt tension, tolerates a warm enclosure |
| Orientation | Flat, axis vertical, larger flange on the bed | teeth are formed by perimeters in XY, which gives the most accurate profile and round shape; top flange has a 45° underside, so no supports |
| Nozzle / layer | 0.4 mm / 0.16 mm | fine enough for 2 mm pitch teeth |
| Perimeters | 4 | tooth region printed solid from walls |
| Top/bottom | 5 layers | |
| Infill | 40 % gyroid | |
| Seam | aligned or rear | random seam leaves blobs on teeth |
| Elephant-foot compensation | on (0.1–0.15 mm) | keeps the bottom flange from flaring into the belt path |
| Supports | none | |
| Speed | outer wall ≤ 40 mm/s | tooth accuracy |
