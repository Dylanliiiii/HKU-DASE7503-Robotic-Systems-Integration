# Camera bracket angle variants

User-approved geometry: derive three independent editable SolidWorks parts from adapter.SLDPRT; 5, 10 and 15 degree camera tilt measured from vertical. Do not edit source part or assembly. Retain width, total vertical height, normal plate thickness, base mount interface, four camera holes and middle crossbar. Form an outward knee and add concave corner reinforcement.

Measured source: X width 30 mm, vertical direction -Y, total height 58 mm, foot depth Z=0..15 mm, wall normal thickness 3 mm. Base holes diameter 2.6 mm at X=5/25, Z=4.5 mm. Camera holes diameter 2.2 mm on a 21 x 12.5 mm pattern, X=4.5/25.5. Upper row 4 mm from top. Side strips 8 mm, central opening 14 mm, crossbar nominal heights 23..33 mm.

Implementation plan:
- [x] Inspect native source dimensions, geometry, sketch feature history and saved state.
- [x] Construct native, dimensioned side profiles with upper mounting plane tilted towards an upward camera optical axis. Outward knee at nominal height 28 mm; keep top at 58 mm.
- [x] Retain both source mounting interfaces; camera hole pattern stays rectangular in its inclined mounting plane.
- [x] Cut upper/lower lightening openings, retaining middle crossbar; add reinforcing inner R3 fillets and outer knee R1.
- [x] Save adapter 15 degree.SLDPRT, adapter 10 degree.SLDPRT and adapter 5 degree.SLDPRT beside original. Existing adapter_15degree.SLDPRT is not an output and remains unchanged.
- [x] Reopen and rebuild all three; check single solid, width/height/thickness, tilt and hole count/pitch; verify original part and assemblies remain unchanged.

SolidWorks will remain visible with a brief pause after each modelling feature.

Final results are recorded in verification.json. All three have one solid, zero feature errors, and four fully constrained native sketches. Measured height 58 mm, width 30 mm, normal upper-wall thickness 3 mm. Mounting face tilt and hole axes match 5/10/15 degrees; camera pattern measured 21 x 12.5 mm. Both original base mounting coordinates are unchanged. Original part, existing user 15degree file and assemblies match initial SHA256 hashes.
