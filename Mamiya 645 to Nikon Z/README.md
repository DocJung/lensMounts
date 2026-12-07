## Mamiya 645 Lens to Nikon Z Body Adapter

Built from the repo's `Mamiya 645/mountBodyBase_*` and `Nikon Z/mountLensBase_nikonZ` parts,
joined by a conical spacer tube (`build_adapter.py`).

- Register: 63.3 mm (M645) - 16.0 mm (Z) - 0.1 mm infinity margin = **47.2 mm** flange to flange
- `STL/adapter_M645_to_nikonZ.stl`: one-piece adapter body (Z bayonet + tube + M645 bayonet body)
- `STL/flange_M3_insert_M645.stl`: M645 flange with bosses for heat-set inserts (default)
- `STL/flange_M3_nut_M645.stl`: alternative flange with side-loaded slots for M3 hex nuts
- `STL/adapter_M645_to_nikonZ_printPlate.3mf`: adapter (M645 end on bed), insert flange
  (front face on bed), lock lever

Original M1.6 holes and countersinks are filled, the flange front face is flat.

### What you'll need
- 3x M3 x 10 mm socket head cap screws (ISO 4762 / DIN 912)
- 3x M3 x 5 x 5 brass heat-set inserts (OD 5 mm), or 3x M3 hex nuts with the nut flange
- 2.5 mm hex key, long arm about 40 mm or more

### How it holds
The screws come from the Nikon Z side. The screw head bears on a shoulder in the adapter,
the thread pulls the insert (or nut) and with it the flange down onto the adapter.

### Assembly
1. Melt the inserts flush into the three bosses on the back of the flange
   (or slide the nuts sideways into the slots).
2. Insert the lock lever as in the original `Mamiya 645` design.
3. Set the flange onto the adapter; the bosses key into the recesses (30, 150, 270 deg).
4. From the Nikon Z side, push the screws up the three grooves on the outside of the tube
   and tighten them. Do not over-tighten (PETG).

### Notes
- If infinity is not reached, shim between flange and adapter body; if focus goes far past
  infinity, reduce `INFINITY_MARGIN` and rebuild.
- Print in a matte black material to limit internal reflections.
- Rotational alignment (lens index on top) assumes both source parts use the same orientation.

### 3D preview
Open `viewer.html` in a browser (rotate/zoom with the mouse, optional half section).
Needs internet once to load three.js from the CDN. Regenerate with `python make_viewer.py`.

### Rebuild
```
pip install numpy trimesh manifold3d
python build_adapter.py
```
