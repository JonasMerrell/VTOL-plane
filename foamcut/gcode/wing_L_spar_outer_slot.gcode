; foamcut: wing_L_spar_outer_slot -- wing half outer spar slot
; FOAMCUT_META {"name":"wing_L_spar_outer_slot","za":754.0,"zb":50.0,"tower_span":1064.0,"axes":"XYZA","feed_mode":"g93","cut_feed":250.0,"max_feed":1200.0,"kerf":{"mode":"fixed","kerf":1.0,"kerf_root":1.0,"kerf_tip":1.3,"wire_d":0.4,"kerf_ref":1.0,"v_ref":null,"exponent":1.0,"kerf_min":0.4,"kerf_max":3.0},"two_axis":false,"travel":{"h":[0.0,1000.0],"v":[0.0,200.0]},"heat_on":"M3","heat_off":"M5"}
; axes XY = left tower (h, v), ZA = right tower (h, v); tower span 1064 mm; plane a (root) at z=754, plane b (tip) at z=50 from left tower
; block: X 116.0..360.7  Y 10.0..62.7  Z 50.0..754.0 (mm, Z from left tower)  = 245 x 53 x 704
; wing half: outer spar slot: slot 10.6 mm wide at x=64 for a 10 mm tube/pin, axis z=3.06 (same as CAD), needed |y|=360-700
; panel UPSIDE DOWN (lower surface up) in its upper saddle, LE towards the origin, same Z position
; a straight wire cannot stop a slot: depth line tilted (2.50 mm deeper at |y|=360, tube-top at |y|=700); outboard it runs out through the lower surface
; glue the 10x8 outer tube in with filled epoxy, cap the slot with a foam/balsa strip, and lay a 25 mm wide glass strip over the slot from y=360 to the tip (only ~0.85-0.9 mm foam cover) before skinning; min foam left above the slot 0.85 mm
; feed: G93 inverse time (F = 1/minutes per line); foam speed 250 mm/min on the faster panel end
G21
G90
G94
M5
G1 X0 Y72.741 Z0 A72.741 F600
G1 X183.88 Y72.741 Z183.88 A72.741 F600
G1 X183.88 Y48.687 Z183.88 A54.159 F600
M3 S30
G4 P3.00
G93
G1 X183.88 Y32.706 Z183.88 A24.882 F9.84129
G4 P0.50
G1 X193.48 Y32.706 Z193.48 A24.882 F26.0417
G4 P0.50
G1 X193.48 Y48.687 Z193.48 A54.159 F9.84129
G94
M5
G1 X193.48 Y72.741 Z193.48 A72.741 F600
G1 X0 Y72.741 Z0 A72.741 F600
G1 X0 Y0 Z0 A0 F600
M2
