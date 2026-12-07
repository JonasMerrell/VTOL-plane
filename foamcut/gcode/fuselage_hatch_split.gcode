; foamcut: fuselage_hatch_split -- pod x -360..440: lid split line (battery x -215..-5 at z=2, avionics x 80..262 at z=6)
; FOAMCUT_META {"name":"fuselage_hatch_split","za":50.0,"zb":50.0,"tower_span":850.0,"axes":"XYUV","feed_mode":"g93","cut_feed":200.0,"max_feed":1200.0,"kerf":{"mode":"fixed","kerf":1.2,"kerf_root":1.2,"kerf_tip":1.6,"wire_d":0.3,"kerf_ref":1.2,"v_ref":null,"exponent":1.0,"kerf_min":0.4,"kerf_max":3.0},"two_axis":true,"travel":{"h":[0.0,1000.0],"v":[0.0,450.0]},"heat_on":"M3","heat_off":"M5"}
; axes XY = left tower (h, v), UV = right tower (h, v); tower span 850 mm; plane a (root) at z=50, plane b (tip) at z=50 from left tower
; block: X 40.0..860.0  Y 10.0..130.0  Z 50.0..168.0 (mm, Z from left tower)  = 820 x 120 x 118
; pod x -360..440 cut 6: after the roof/floor slices are glued back, put the pod upright in the
; side cradle and cut the lid line: battery x -215..-5 at z=2, avionics x 80..262 at z=6, straight ramps between.
; Kerf 1.2 mm is lost at the joint. Saw the hatch ends free across the lid, glue the rest
; of the lid back; the hatches sit on lips/shims.
; feed: G93 inverse time (F = 1/minutes per line); foam speed 200 mm/min on the faster panel end
G21
G90
G94
M5
G1 X0 Y140 U0 V140 F600
G1 X35 Y140 U35 V140 F600
G1 X35 Y96 U35 V96 F600
M3 S1000
G4 P3.00
G93
G1 X50 Y96 U50 V96 F13.3333
G1 X195 Y96 U195 V96 F1.37931
G1 X405 Y96 U405 V96 F0.952381
G1 X490 Y100 U490 V100 F2.35034
G1 X672 Y100 U672 V100 F1.0989
G1 X850 Y100 U850 V100 F1.1236
G1 X865 Y100 U865 V100 F13.3333
G94
M5
G1 X865 Y140 U865 V140 F600
G1 X0 Y140 U0 V140 F600
G1 X0 Y0 U0 V0 F600
M2
