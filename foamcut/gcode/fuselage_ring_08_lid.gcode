; foamcut: fuselage_ring_08_lid -- fuselage ring 08: avionics hatch split at z = 6
; FOAMCUT_META {"name":"fuselage_ring_08_lid","za":507.0,"zb":507.0,"tower_span":1064.0,"axes":"XYZA","feed_mode":"g93","cut_feed":250.0,"max_feed":1200.0,"kerf":{"mode":"fixed","kerf":1.0,"kerf_root":1.0,"kerf_tip":1.3,"wire_d":0.4,"kerf_ref":1.0,"v_ref":null,"exponent":1.0,"kerf_min":0.4,"kerf_max":3.0},"two_axis":true,"travel":{"h":[0.0,1000.0],"v":[0.0,200.0]},"heat_on":"M3","heat_off":"M5"}
; axes XY = left tower (h, v), ZA = right tower (h, v); tower span 1064 mm; plane a (root) at z=507, plane b (tip) at z=507 from left tower
; block: X 40.0..158.0  Y 10.0..129.2  Z 507.0..557.0 (mm, Z from left tower)  = 118 x 119 x 50
; leave the cut ring in its offcut and run this straight pass; the part above the line is the lid
; feed: G93 inverse time (F = 1/minutes per line); foam speed 250 mm/min on the faster panel end
G21
G90
G94
M5
G1 X0 Y139.212 Z0 A139.212 F600
G1 X35 Y139.212 Z35 A139.212 F600
G1 X35 Y99.606 Z35 A99.606 F600
M3 S30
G4 P3.00
G93
G1 X40 Y99.606 Z40 A99.606 F50
G1 X158 Y99.606 Z158 A99.606 F2.11864
G1 X163 Y99.606 Z163 A99.606 F50
G94
M5
G1 X163 Y139.212 Z163 A139.212 F600
G1 X0 Y139.212 Z0 A139.212 F600
G1 X0 Y0 Z0 A0 F600
M2
