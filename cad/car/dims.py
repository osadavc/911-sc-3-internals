"""The numbers that make the car: published dimensions and the body's lines.

Lengths in mm. `s` runs rearward from the tip of the front bumper; the car
frame's z is s - S_MID. REAL marks published figures (1983 SC coupe). The body
lines are measured: cross-sections from the factory body-lines drawing (drawn
on a 100 mm grid), the side view and openings from the factory dimension
drawings, plan widths from a four-view, details from photos of 1981-83 cars.
"""

import numpy as np

LENGTH = 4291.0          # REAL
WIDTH = 1652.0           # REAL
HEIGHT = 1320.0          # REAL
WHEELBASE = 2272.0       # REAL
TRACK_F, TRACK_R = 1369.0, 1379.0                    # REAL

FRONT_OVERHANG = 932.0   # REAL
S_FRONT = FRONT_OVERHANG
S_REAR = S_FRONT + WHEELBASE
S_MID = S_FRONT + WHEELBASE / 2

# 185/70 VR15 on 6J (ET36), 215/60 VR15 on 7J (ET23.3), 5 x 130.   REAL
WHEEL_Y = 318.0
TYRE = {"front": {"r": 319.0, "w": 189.0, "rim_w": 6 * 25.4, "et": 36.0},
        "rear": {"r": 319.5, "w": 218.0, "rim_w": 7 * 25.4, "et": 23.3}}
RIM_R = 15 * 25.4 / 2

# Engine frame (cad/layout.py) -> car frame. The crank axis runs above and the
# engine hangs behind the rear axle.
ENGINE_BEHIND_AXLE = 405.0
ENGINE_Y = WHEEL_Y + 62.0
ENGINE_Z = S_REAR + ENGINE_BEHIND_AXLE - S_MID

# wheel openings: (s of the centre, height of the centre, radius)
ARCH = {"front": (S_FRONT, WHEEL_Y, 368.0), "rear": (S_REAR, WHEEL_Y, 356.0)}


def z(s):
    return s - S_MID


# --- the body's character lines -------------------------------------------------
# Twelve lines run front to back on the right half. The loft passes a section
# curve through all of them at every station.
#             front wing            cabin                 rear
#   0         floor edge            sill                  floor edge
#   1         lower side            door bottom           lower side
#   2         waist, widest         waist                 hip, widest
#   3         upper flank           door                  haunch
#   4         wing, outer           shoulder              haunch, upper
#   5         wing crest            window base (belt)    hip crest
#   6         wing, inner           side glass            deck shoulder
#   7         lid joint (valley)    side glass            deck side
#   8         lid                   roof rail, A-pillar   engine lid edge
#   9         lid, outside crease   roof                  deck
#  10         lid, inside crease    roof                  deck
#  11         centre line

# The front lid, in terms of which lines 7-11 are drawn ahead of the screen:
LID_CENTRE = [(170, 574), (200, 594), (250, 621), (300, 644), (380, 673), (440, 693), (500, 712), (600, 744),
              (700, 773), (800, 800), (900, 824), (1000, 846), (1100, 867), (1200, 889), (1300, 913)]
LID_FALL = [(170, 8), (200, 22), (250, 33), (300, 31), (500, 27), (800, 24), (1300, 23)]   # at x = 500
LID_STEP = [(500, 0), (700, 2), (800, 4), (900, 7), (1000, 10), (1100, 13), (1200, 17), (1300, 20)]
LID_EDGE = [(170, 385), (200, 398), (300, 413), (400, 429), (600, 466), (800, 505), (1000, 542), (1200, 578),
            (1300, 597)]
# Front wing: crest (x, y) and the plan half-width.
CREST_X = [(170, 560), (250, 590), (300, 606), (350, 614), (500, 626), (700, 640), (900, 651), (1100, 661),
           (1300, 668)]
CREST_Y = [(170, 574), (230, 604), (270, 702), (300, 768), (340, 809), (390, 826), (500, 840), (600, 847),
           (700, 852), (800, 857), (900, 862), (1000, 867), (1100, 872), (1200, 876), (1300, 881)]
HALF_WIDTH = [(170, 640), (250, 702), (300, 730), (400, 759), (600, 786), (800, 800), (940, 805), (1100, 801),
              (1300, 798)]
WAIST_Y = [(170, 520), (300, 565), (400, 605), (600, 632), (940, 642), (1300, 652)]

LID_KINK = 1404.0        # where the cowl turns up into the screen, at the centre


def _front(points, s):
    return float(np.interp(s, [a for a, _ in points], [b for _, b in points]))


def _front_columns(s):
    """(x, y) of lines 2..11 at a station ahead of the screen."""
    yc, fall, step, xe = (_front(t, s) for t in (LID_CENTRE, LID_FALL, LID_STEP, LID_EDGE))
    cx, cy, wide = (_front(t, s) for t in (CREST_X, CREST_Y, HALF_WIDTH))

    def lid(x):
        return yc - fall * (x / 500.0) ** 2.4

    y7 = lid(xe) - 3
    x8 = 0.52 * (264 + xe)
    out = {
        11: (0, yc), 10: (243, lid(243)), 9: (266, lid(266) + step), 8: (x8, lid(x8) + step * 0.55),
        7: (xe, y7), 6: (xe + 0.40 * (cx - xe), y7 + 0.66 * (cy - y7)), 5: (cx, cy),
        4: (cx + 0.56 * (wide - cx), cy - 0.115 * (cy - y7) - 15), 3: (wide - 17, cy - 88),
        2: (wide, _front(WAIST_Y, s)),
    }
    if cy - y7 < 40:      # the wing has not yet risen clear of the lid
        out[6] = (xe + 0.4 * (cx - xe), y7 + 0.55 * (cy - y7))
    return out


FRONT_STATIONS = [170, 200, 230, 250, 270, 300, 340, 390, 440, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300]

# From the screen back, the lines as (s, x, y).
_BACK = {
    0: [(1500, 755, 235), (2100, 757, 232), (2800, 760, 240), (3000, 758, 252), (3300, 746, 268),
        (3600, 724, 285), (3860, 702, 300), (4000, 668, 390), (4125, 572, 468)],
    1: [(1500, 786, 345), (2100, 788, 345), (2800, 790, 348), (3200, 792, 358), (3500, 772, 372),
        (3700, 738, 384), (3900, 712, 420), (4128, 590, 490)],
    2: [(1500, 797, 657), (2100, 799, 664), (2600, 797, 660), (2800, 800, 655), (3000, 804, 650),
        (3200, 806, 648), (3300, 800, 646), (3500, 778, 636), (3700, 734, 606), (3900, 710, 574),
        (4000, 694, 553), (4128, 600, 522)],
    3: [(1500, 783, 790), (2100, 783, 792), (2600, 778, 788), (2800, 770, 768), (3000, 767, 752),
        (3200, 765, 737), (3300, 761, 728), (3500, 747, 705), (3700, 719, 668), (3900, 693, 628),
        (4000, 673, 597), (4126, 612, 542)],
    4: [(1420, 745, 868), (1500, 750, 861), (2100, 750, 862), (2600, 748, 860), (2700, 744, 851),
        (2900, 737, 832), (3000, 735, 821), (3200, 732, 801), (3300, 729, 790), (3400, 725, 777),
        (3500, 718, 761), (3600, 707, 737), (3700, 695, 711), (3800, 684, 686), (3900, 672, 659),
        (4000, 652, 628), (4124, 606, 562)],
    5: [(1420, 700, 890), (1500, 703, 892), (1700, 700, 893), (2000, 699, 893), (2300, 697, 893),
        (2650, 689, 893), (2800, 672, 895), (2900, 661, 896), (3000, 654, 895), (3100, 651, 887),
        (3200, 652, 868), (3300, 655, 843), (3400, 659, 818), (3500, 661, 793), (3600, 659, 769),
        (3700, 651, 744), (3800, 640, 712), (3900, 628, 681), (4000, 613, 649), (4122, 578, 582)],
    8: [(1420, 628, 897), (1500, 668, 906), (1620, 680, 920), (1700, 656, 950), (1760, 631, 1030),
        (1860, 596, 1134), (1960, 560, 1227), (2060, 546, 1246), (2200, 538, 1252), (2400, 537, 1249),
        (2600, 537, 1233), (2700, 537, 1213), (2800, 535, 1190), (2900, 532, 1163), (3000, 528, 1135),
        (3100, 524, 1090), (3200, 520, 1044), (3300, 515, 1003), (3400, 508, 968), (3500, 500, 937),
        (3600, 492, 894), (3700, 482, 849), (3800, 473, 801), (3900, 465, 752), (4000, 458, 697),
        (4060, 450, 656), (4122, 428, 594)],
}
# lines 6 and 7 behind the quarter window (ahead of it they lie on the glass)
_DECK = {
    6: [(3300, 612, 878), (3500, 612, 816), (3700, 598, 755), (3900, 566, 697), (4000, 558, 659),
        (4122, 532, 585)],
    7: [(3300, 573, 944), (3500, 563, 862), (3700, 545, 790), (3900, 521, 719), (4000, 508, 675),
        (4122, 478, 590)],
}
# the centre line: the side view's top edge
CENTRE_BACK = [(1380, 933), (1404, 940), (1500, 1006), (1560, 1043), (1665, 1104), (1760, 1166), (1860, 1228),
               (1940, 1283), (1985, 1301), (2050, 1311), (2150, 1318), (2250, 1320), (2400, 1316),
               (2500, 1309), (2600, 1299), (2700, 1286), (2800, 1268), (2900, 1242), (3000, 1202),
               (3100, 1162), (3200, 1121), (3300, 1078), (3400, 1034), (3500, 990), (3600, 946),
               (3700, 900), (3800, 850), (3900, 797), (4000, 737), (4040, 706), (4075, 678),
               (4100, 646), (4122, 600)]
# roof and deck: line 10 at (s, x, drop below the centre), line 9 likewise
_LINE10 = [(1420, 300, 12), (1500, 300, 17), (1665, 300, 18), (1860, 300, 14), (2150, 300, 12), (2700, 300, 12),
           (2900, 300, 10), (3100, 300, 9), (3300, 300, 9), (3500, 285, 10), (3700, 270, 12), (3900, 260, 13),
           (4000, 255, 12), (4122, 240, 8)]
_LINE9 = [(1420, 520, 28), (1500, 505, 52), (1665, 482, 60), (1760, 470, 58), (1860, 465, 50), (1960, 462, 42),
          (2150, 462, 37), (2600, 462, 42), (2900, 450, 37), (3100, 440, 34), (3300, 425, 34), (3500, 415, 31),
          (3700, 400, 28), (3900, 392, 28), (4000, 388, 27), (4122, 366, 18)]

# where each line ends at the nose: (s, x, y), all hidden behind the bumper
_NOSE = {0: (440, 700, 380), 1: (360, 700, 440), 2: (262, 676, 515), 3: (232, 636, 538), 4: (212, 606, 556)}


def _columns():
    front = {s: _front_columns(s) for s in FRONT_STATIONS}
    centre = dict(CENTRE_BACK)
    out = []
    for j in range(12):
        xs, ys = [], []

        def add(s, x, y):
            xs.append((s, x))
            ys.append((s, y))

        if j in _NOSE:
            add(*_NOSE[j])
        start = _NOSE.get(j, (169,))[0]
        for s in FRONT_STATIONS:
            if s <= start:
                continue
            if j >= 2:
                add(s, *front[s][j])
            else:
                wide = _front(HALF_WIDTH, s)
                add(s, wide - (36 if j == 0 else 13), float(np.interp(s, *(
                    ([440, 600, 900, 1300], [380, 300, 250, 236]) if j == 0 else
                    ([360, 450, 600, 1300], [440, 382, 365, 345])))))
        if j in _BACK:
            for s, x, y in _BACK[j]:
                add(s, x, y)
        elif j in (6, 7):
            f = 0.30 if j == 6 else 0.64
            belt = _BACK[5]
            rail = _BACK[8]
            for s in (1420, 1500, 1620, 1700, 1760, 1860, 1960, 2060, 2200, 2400, 2600, 2700, 2800, 2900, 3000,
                      3100, 3200):
                bx, by = (np.interp(s, [p[0] for p in belt], [p[k] for p in belt]) for k in (1, 2))
                rx, ry = (np.interp(s, [p[0] for p in rail], [p[k] for p in rail]) for k in (1, 2))
                add(s, bx + f * (rx - bx) + 3.0, by + f * (ry - by))
            for s, x, y in _DECK[j]:
                add(s, x, y)
        elif j in (9, 10):
            # drawn at every station of the centre line, so it follows the same fall
            table = _LINE9 if j == 9 else _LINE10
            stations = sorted({1420, *(s for s, _ in CENTRE_BACK if s > 1420)})
            for s in stations:
                x, drop = (float(np.interp(s, [p[0] for p in table], [p[k] for p in table])) for k in (1, 2))
                add(s, x, float(np.interp(s, [p[0] for p in CENTRE_BACK], [p[1] for p in CENTRE_BACK])) - drop)
        else:
            for s, y in CENTRE_BACK:
                add(s, 0, y)
        col = {"x": xs, "y": ys}
        if j >= 9:
            col["kinks"] = [LID_KINK]
        out.append(col)
    return out


COLUMNS = _columns()

# Samples across each gap between the lines (about 14 mm apart where it matters).
SAMPLES = [7, 16, 9, 6, 6, 7, 6, 9, 9, 3, 15]
# how much the section's tangent breaks at a line: (s, 0..1)
SHARP = {
    5: [(170, 0.0), (1380, 0.0), (1500, 0.75), (2900, 0.7), (3300, 0.15), (4125, 0.1)],
    7: [(170, 0.55), (900, 0.5), (1300, 0.25), (1500, 0.0), (3300, 0.0), (3500, 0.25), (4125, 0.2)],
    8: [(170, 0.0), (1500, 0.0), (1760, 0.45), (2900, 0.3), (3300, 0.1), (4125, 0.0)],
    9: [(170, 0.0), (600, 0.2), (900, 0.8), (1290, 0.95), (1380, 0.0), (4125, 0.0)],
    10: [(170, 0.0), (600, 0.2), (900, 0.8), (1290, 0.95), (1380, 0.0), (4125, 0.0)],
}

# The SC's wider rear wings: (s, mm added to each side).  REAL: 21 mm a side.
FLARE = [(2640, 0), (2800, 8), (2950, 17), (3100, 21), (3300, 21), (3450, 18), (3650, 11), (3850, 4), (4000, 0)]
# a small rolled lip round each arch: (height, width)
LIP = {"front": (5.0, 30.0), "rear": (7.0, 34.0)}

# --- openings -------------------------------------------------------------------
# Side glass, seen from the side: (s, y, corner sharpness).
DOOR_GLASS = [(1744, 905, 0.8), (1810, 975, 0), (1900, 1070, 0), (1990, 1166, 0), (2070, 1212, 0), (2220, 1229, 0),
              (2420, 1224, 0), (2610, 1207, 0), (2716, 1186, 0.8), (2682, 1070, 0), (2630, 920, 0.5),
              (2600, 902, 0.6), (2300, 901, 0), (2000, 901, 0), (1800, 900, 0)]
QUARTER_GLASS = [(2690, 901, 0.5), (2728, 1000, 0), (2788, 1150, 0), (2812, 1170, 0.6), (2905, 1151, 0),
                 (3005, 1117, 0), (3100, 1072, 0), (3185, 1018, 0), (3240, 966, 0), (3250, 932, 0),
                 (3228, 908, 0), (3160, 899, 0), (2980, 899, 0), (2800, 900, 0)]
# the front quarter light's post: (s, y) top and bottom
VENT_POST = [(2097, 1212), (1978, 902)]
# black B-pillar between the windows
B_PILLAR = [(2640, 893, 0.9), (2718, 1190, 0.9), (2808, 1176, 0.9), (2688, 893, 0.9)]
# the door, seen from the side, window frame included
DOOR = [(1478, 342, 0.5), (1452, 386, 0), (1446, 560, 0), (1450, 720, 0), (1468, 792, 0), (1506, 840, 0),
        (1570, 872, 0), (1650, 884, 0), (1700, 889, 0.6), (1735, 922, 0.2), (1800, 992, 0), (1980, 1186, 0),
        (2060, 1235, 0), (2200, 1249, 0), (2420, 1245, 0), (2620, 1228, 0), (2748, 1205, 0.8), (2755, 1180, 0.5),
        (2714, 1072, 0), (2664, 920, 0.2), (2652, 870, 0), (2651, 800, 0), (2638, 700, 0), (2603, 600, 0),
        (2556, 500, 0), (2500, 410, 0), (2452, 358, 0.3), (2400, 342, 0.3), (2000, 340, 0)]

# Screen and rear window, from above: (x, s), right half, front centre to back centre.
WINDSCREEN = [(0, 1420, 0), (200, 1426, 0), (390, 1446, 0), (540, 1480, 0), (648, 1532, 0.4), (664, 1634, 0.2),
              (626, 1766, 0), (587, 1880, 0), (556, 1930, 0.45), (440, 1946, 0), (230, 1954, 0), (0, 1957, 0)]
REAR_WINDOW = [(0, 2888, 0), (250, 2892, 0), (410, 2904, 0), (466, 2930, 0), (486, 2990, 0), (482, 3180, 0),
               (474, 3390, 0), (462, 3470, 0.2), (432, 3508, 0.2), (250, 3526, 0), (0, 3534, 0)]
# Lids, from above: (x, s). The front lid's sides run along line 7.
FRONT_LID = [(0, 130, 0), (240, 138, 0), (398, 160, 0), (416, 215, 0), (424, 300, 0), (434, 400, 0),
             (466, 600, 0), (505, 800, 0), (542, 1000, 0), (578, 1200, 0), (597, 1302, 0.8), (540, 1322, 0),
             (300, 1306, 0), (0, 1298, 0)]
ENGINE_LID = [(0, 3554, 0), (300, 3555, 0), (440, 3560, 0), (488, 3600, 0.4), (484, 3700, 0), (470, 3830, 0),
              (462, 3940, 0), (452, 4040, 0), (436, 4106, 0.5), (330, 4118, 0), (0, 4122, 0)]
GRILLE = [(0, 3610, 0), (300, 3612, 0), (422, 3622, 0), (456, 3662, 0), (464, 3758, 0), (436, 3808, 0),
          (300, 3816, 0), (0, 3818, 0)]
FUEL_FLAP = (1268.0, 708.0, 170.0, 112.0)     # centre s and x (left wing), size along and across
LID_HINGE_S = 3560.0

# --- lamps ------------------------------------------------------------------------
# Head lamps: centre (x, y, s) and the way they look.
LAMP_C = (620.0, 709.0, 342.0)
LAMP_N = (0.035, 0.405, -0.914)     # 24 degrees back from upright
LAMP_R = 97.0           # lens
LAMP_RING = 124.0       # body-colour ring
REPEATER = (1368.0, 722.0)     # side indicator (s, y)

# what the bumpers and tail lamps cover, so the shell is cut away there
NOSE_CUT = (505.0, 550.0)       # s below, y below
TAIL_CUT = (3904.0, 590.0)      # s above, y below
