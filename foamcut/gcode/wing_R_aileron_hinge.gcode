; foamcut: wing_R_aileron_hinge -- wing half aileron hinge cut
; FOAMCUT_META {"name":"wing_R_aileron_hinge","za":50.0,"zb":754.0,"tower_span":1064.0,"axes":"XYZA","feed_mode":"g93","cut_feed":250.0,"max_feed":1200.0,"kerf":{"mode":"fixed","kerf":1.0,"kerf_root":1.0,"kerf_tip":1.3,"wire_d":0.4,"kerf_ref":1.0,"v_ref":null,"exponent":1.0,"kerf_min":0.4,"kerf_max":3.0},"two_axis":false,"travel":{"h":[0.0,1000.0],"v":[0.0,200.0]},"heat_on":"M3","heat_off":"M5"}
; axes XY = left tower (h, v), ZA = right tower (h, v); tower span 1064 mm; plane a (root) at z=50, plane b (tip) at z=754 from left tower
; block: X 116.0..360.7  Y 10.0..62.7  Z 50.0..754.0 (mm, Z from left tower)  = 245 x 53 x 704
; wing half: aileron hinge line at 75% chord (aileron y=380-720, 25% chord)
; panel back in its LOWER saddle exactly where it was cut (same block frame); wire comes down from above
; the wire spans the whole panel, so this separates the full-span TE strip: glue the strip back outside y=380-720 (add a balsa/ply hinge-line false spar while it is open), skin the wing, then free the aileron ends with a saw
; not kerf-compensated: kerf = hinge gap
; feed: G93 inverse time (F = 1/minutes per line); foam speed 250 mm/min on the faster panel end
G21
G90
G94
M5
G1 X0 Y72.741 Z0 A72.741 F600
G1 X179.323 Y72.741 Z239.616 A72.741 F600
G1 X179.323 Y53.148 Z239.616 A44.495 F600
M3 S30
G4 P3.00
G93
G1 X179.323 Y24.339 Z239.616 A30.252 F8.88904
G1 X179.323 Y53.148 Z239.616 A44.495 F8.88904
G94
M5
G1 X179.323 Y72.741 Z239.616 A72.741 F600
G1 X0 Y72.741 Z0 A72.741 F600
G1 X0 Y0 Z0 A0 F600
M2
