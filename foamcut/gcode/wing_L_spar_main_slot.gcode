; foamcut: wing_L_spar_main_slot -- wing half main spar sleeve slot (14 mm sleeve)
; FOAMCUT_META {"name":"wing_L_spar_main_slot","za":754.0,"zb":50.0,"tower_span":1064.0,"axes":"XYZA","feed_mode":"g93","cut_feed":250.0,"max_feed":1200.0,"kerf":{"mode":"fixed","kerf":1.0,"kerf_root":1.0,"kerf_tip":1.3,"wire_d":0.4,"kerf_ref":1.0,"v_ref":null,"exponent":1.0,"kerf_min":0.4,"kerf_max":3.0},"two_axis":false,"travel":{"h":[0.0,1000.0],"v":[0.0,200.0]},"heat_on":"M3","heat_off":"M5"}
; axes XY = left tower (h, v), ZA = right tower (h, v); tower span 1064 mm; plane a (root) at z=754, plane b (tip) at z=50 from left tower
; block: X 116.0..360.7  Y 10.0..62.7  Z 50.0..754.0 (mm, Z from left tower)  = 245 x 53 x 704
; wing half: main spar sleeve slot (14 mm sleeve): slot 14.6 mm wide at x=64 for a 14 mm tube/pin, axis z=3.06 (same as CAD), needed |y|=46-450
; panel UPSIDE DOWN (lower surface up) in its upper saddle, LE towards the origin, same Z position
; a straight wire cannot stop a slot: depth line tilted (3.40 mm deeper at |y|=46, tube-top at |y|=450); outboard it runs out through the lower surface
; bond the 14x12 sleeve into this slot with filled epoxy and cap the slot with a foam/balsa strip; the 12x10 main tube is NOT glued into the panel - the panels slide onto it. Outboard of y=450 the (empty) slot runs out shallow with ~0.9 mm cover at the tip: the 25 mm glass strip over the slots goes from y=360 to the tip; min foam left above the slot 0.92 mm
; feed: G93 inverse time (F = 1/minutes per line); foam speed 250 mm/min on the faster panel end
G21
G90
G94
M5
G1 X0 Y72.741 Z0 A72.741 F600
G1 X181.88 Y72.741 Z181.88 A72.741 F600
G1 X181.88 Y48.684 Z181.88 A54.206 F600
M3 S30
G4 P3.00
G93
G1 X181.88 Y32.916 Z181.88 A23.962 F9.60564
G4 P0.50
G1 X195.48 Y32.916 Z195.48 A23.962 F18.3824
G4 P0.50
G1 X195.48 Y48.684 Z195.48 A54.206 F9.60564
G94
M5
G1 X195.48 Y72.741 Z195.48 A72.741 F600
G1 X0 Y72.741 Z0 A72.741 F600
G1 X0 Y0 Z0 A0 F600
M2
