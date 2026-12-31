"""Starting points: the presets, and Surprise me."""
from __future__ import annotations

from .exact import uniform
from .modifiers import scatter
from .settings import MODIFIER_TYPES, Artwork, Modifier


def _flow_sheet():
    return Artwork({"swing": 4, "swing_length": 35, "roughness": 75, "ends": "Ragged", "raggedness": 3,
                    "end_margin": 25, "similarity": 0}, seed=2027)


def _folded_ribbons():
    return Artwork({"layout": "Ribbons", "shape": "Smooth", "spacing": "Dense at edges", "spacing_variation": 30,
                    "ends": "To page edge", "key_lines": 7, "lines_between": 58, "points": 30, "line_width": 0.2,
                    "swing": 38, "swing_length": 60, "drift": 25, "roughness": 0, "smoothness": 80,
                    "similarity": 0, "crossing": 80, "side_margin": 15}, seed=11)


def _pinned_cloth():
    art = Artwork({"shape": "Smooth", "key_lines": 8, "lines_between": 22, "points": 24, "swing": 12,
                   "swing_length": 110, "roughness": 0, "similarity": 60, "smoothness": 80, "end_margin": 15},
                  seed=5)
    for x, y, radius, kind in ((62, 80, 42, "Pinch"), (150, 118, 50, "Pinch"), (80, 190, 48, "Pinch"),
                               (152, 232, 40, "Pinch"), (112, 60, 28, "Spread"), (118, 170, 34, "Spread")):
        art.modifiers.append(Modifier(kind, {"x": x, "y": y, "radius": radius, "strength": 92, "falloff": 40}))
    return art


def _whirlpools():
    art = Artwork({"shape": "Smooth", "direction": "Horizontal", "key_lines": 9, "lines_between": 14, "points": 30,
                   "swing": 8, "swing_length": 120, "roughness": 0, "similarity": 70, "smoothness": 80,
                   "end_margin": 25}, seed=42)
    for x, y, radius, clockwise in ((70, 80, 48, 1), (145, 122, 44, 0), (72, 172, 40, 0), (140, 212, 50, 1),
                                    (152, 62, 26, 0), (52, 236, 26, 1)):
        art.modifiers.append(Modifier("Swirl", {"x": x, "y": y, "radius": radius, "strength": 85, "falloff": 10,
                                                "clockwise": clockwise}))
    return art


def _layered_folds():
    return Artwork({"shape": "Smooth", "spacing": "Dense at edges", "spacing_variation": 60, "ends": "To page edge",
                    "key_lines": 2, "lines_between": 60, "points": 30, "line_width": 0.2, "swing": 45,
                    "swing_length": 70, "drift": 45, "roughness": 0, "smoothness": 80, "similarity": 0,
                    "crossing": 100, "layers": 6, "layer_width": 35}, seed=9)


def _woven_ribbons():
    return Artwork({"layout": "Ribbons", "shape": "Smooth", "overlap": "Over and under", "key_lines": 5,
                    "lines_between": 24, "points": 30, "swing": 45, "swing_length": 60, "drift": 10, "roughness": 0,
                    "smoothness": 80, "similarity": 0, "crossing": 10, "layers": 2, "weave": 100,
                    "end_margin": 20}, seed=4)


def _fire():
    return Artwork({"layout": "Ribbons", "shape": "Smooth", "spacing": "Dense at edges", "spacing_variation": 40,
                    "key_lines": 6, "lines_between": 26, "points": 30, "line_width": 0.25, "swing": 12,
                    "swing_length": 80, "drift": 6, "roughness": 0, "smoothness": 80, "similarity": 10,
                    "crossing": 12, "top_width": 0, "middle_width": 75, "bottom_width": 130,
                    "height_variation": 65, "turbulence": 38, "whirl_size": 75, "turbulence_growth": 60,
                    "layers": 3, "layer_width": 80, "side_margin": 25, "end_margin": 25}, seed=3)


def _smoke():
    return Artwork({"layout": "Ribbons", "shape": "Smooth", "spacing": "Dense at edges", "spacing_variation": 30,
                    "key_lines": 4, "lines_between": 30, "points": 40, "line_width": 0.2, "swing": 30,
                    "swing_length": 90, "drift": 20, "roughness": 0, "smoothness": 80, "similarity": 20,
                    "crossing": 60, "taper": "Whole artwork", "top_width": 120, "middle_width": 60,
                    "bottom_width": 3, "turbulence": 60, "whirl_size": 60, "turbulence_growth": 80, "layers": 2,
                    "layer_width": 70, "side_margin": 35, "end_margin": 30}, seed=3)


SMOOTH = {"shape": "Smooth", "smoothness": 80, "roughness": 0}
FLAT = {**SMOOTH, "direction": "Horizontal"}


def _art(seed, values, modifiers=(), layers=None):
    """An artwork; `modifiers`: (type, x, y, radius, other values); `layers`: a layer's own values."""
    return Artwork(values, seed, [Modifier(kind, {"x": x, "y": y, "radius": radius, **more})
                                  for kind, x, y, radius, more in modifiers], layers)


# ---- Nature

def _dunes():
    # Seed 11 puts the first layer, the one on top, lowest on the page: in front.
    return _art(11, {**FLAT, "overlap": "Over and under", "layers": 5, "layer_width": 46, "key_lines": 3, "lines_between": 15,
                     "points": 24, "swing": 38, "swing_length": 115, "similarity": 85, "line_width": 0.25,
                     "spacing": "Dense at edges", "spacing_variation": 70, "ends": "To page edge", "end_margin": 25})


def _mountains():
    # Seed 11: the first layer is in front, as in the dunes. The far ranges are drawn lighter.
    return _art(11, {"direction": "Horizontal", "overlap": "Over and under", "layers": 5, "layer_width": 45, "key_lines": 3,
                     "lines_between": 14, "points": 44, "swing": 55, "swing_length": 42, "similarity": 100, "roughness": 12,
                     "line_width": 0.25, "end_margin": 25},
                layers={3: {"lines_between": 9, "swing": 42}, 4: {"lines_between": 6, "swing": 32}})


def _ocean():
    return _art(8, {**FLAT, "key_lines": 22, "lines_between": 5, "points": 60, "swing": 7, "swing_length": 26,
                    "similarity": 45, "spacing": "Dense at edges", "spacing_variation": 60, "side_margin": 12,
                    "end_margin": 25, "turbulence": 9, "whirl_size": 45})


def _aurora():
    return _art(6, {**SMOOTH, "key_lines": 14, "lines_between": 20, "points": 20, "swing": 26, "swing_length": 190,
                    "crossing": 100, "similarity": 10, "roughness": 0, "line_width": 0.2, "ends": "Ragged",
                    "raggedness": 30, "end_margin": 45, "drift": 25, "side_margin": 15, "top_width": 120,
                    "middle_width": 95, "bottom_width": 80})


def _wood_grain():
    knot = {"strength": 100, "falloff": 5, "stretch": 200}
    return _art(12, {**SMOOTH, "key_lines": 16, "lines_between": 8, "points": 30, "swing": 7, "swing_length": 130,
                     "similarity": 75, "spacing": "Random", "spacing_variation": 75, "drift": 8, "side_margin": 15,
                     "end_margin": 20},
                [("Spread", 72, 96, 36, knot), ("Spread", 72, 96, 20, knot), ("Spread", 142, 205, 42, knot),
                 ("Spread", 142, 205, 24, knot), ("Spread", 158, 60, 18, knot), ("Spread", 50, 232, 14, knot)])


def _agave():
    return _art(17, {**SMOOTH, "layout": "Ribbons", "overlap": "Over and under", "layers": 3, "layer_width": 90,
                     "key_lines": 8, "lines_between": 9, "points": 36, "swing": 13, "swing_length": 75, "crossing": 30,
                     "similarity": 25, "top_width": 0, "middle_width": 95, "bottom_width": 25, "height_variation": 65,
                     "line_width": 0.25, "end_margin": 22})


def _hurricane():
    return _art(3, {**SMOOTH, "key_lines": 14, "lines_between": 7, "points": 40, "swing": 6, "swing_length": 90,
                    "similarity": 60, "side_margin": 10, "end_margin": 25},
                [("Swirl", 105, 148, 98, {"strength": 100, "falloff": 45}),
                 ("Swirl", 105, 148, 60, {"strength": 100, "falloff": 40}), ("Spread", 105, 148, 22, {"strength": 95})])


# ---- Art

def _op_art():
    wave = {"strength": 100, "falloff": 0, "stretch": 100}
    return _art(1, {**SMOOTH, "key_lines": 2, "lines_between": 60, "points": 12, "swing": 0, "side_margin": 18,
                    "end_margin": 18, "line_width": 0.6},
                [("Spread", 70, 100, 62, {"strength": 95, "falloff": 0}), ("Spread", 145, 205, 58, {"strength": 95, "falloff": 0}),
                 ("Wave", 105, 148, 200, {**wave, "wavelength": 55, "strength": 35})])


def _silk():
    return _art(14, {**SMOOTH, "key_lines": 5, "lines_between": 40, "points": 26, "swing": 42, "swing_length": 105,
                     "similarity": 10, "crossing": 100, "spacing": "Dense at edges", "spacing_variation": 40,
                     "line_width": 0.2, "drift": 30, "ends": "To page edge", "side_margin": 15})


def _starry_sky():
    return _art(9, {**FLAT, "key_lines": 14, "lines_between": 9, "points": 40, "swing": 10, "swing_length": 85,
                    "similarity": 70, "line_width": 0.3, "side_margin": 12, "end_margin": 14},
                [("Swirl", 78, 92, 50, {"strength": 100, "falloff": 5}), ("Swirl", 142, 118, 42, {"strength": 95, "clockwise": 0, "falloff": 5}),
                 *[("Swirl", x, y, r, {"strength": 100, "falloff": 0, "clockwise": n % 2}) for n, (x, y, r) in enumerate(
                     ((35, 40, 16), (85, 30, 14), (128, 48, 15), (175, 35, 19), (180, 82, 13), (32, 140, 15)))]])


def _zen_garden():
    stone = {"strength": 100, "falloff": 0}
    return _art(5, {**FLAT, "key_lines": 3, "lines_between": 45, "points": 20, "swing": 0, "side_margin": 15,
                    "end_margin": 15, "line_width": 0.4},
                [("Spread", 68, 105, 45, stone), ("Spread", 68, 105, 24, stone), ("Spread", 148, 190, 34, stone),
                 ("Spread", 122, 215, 22, stone), ("Spread", 160, 62, 20, stone)])


def _marbled_paper():
    return _art(23, {**SMOOTH, "key_lines": 14, "lines_between": 9, "points": 60, "swing": 5, "swing_length": 60,
                     "spacing": "Random", "spacing_variation": 60, "turbulence": 75, "whirl_size": 62, "line_width": 0.25,
                     "side_margin": 15, "end_margin": 18})


def _art_deco():
    return _art(2, {"layout": "Ribbons", "layers": 2, "key_lines": 8, "lines_between": 9, "points": 3, "swing": 0,
                    "roughness": 0, "spacing": "Dense at edges", "spacing_variation": 100, "taper": "Whole artwork",
                    "top_width": 100, "middle_width": 54, "bottom_width": 8, "side_margin": 15, "end_margin": 22,
                    "line_width": 0.35, "layer_difference": 0},
                layers={1: {"top_width": 8, "bottom_width": 100}})


def _brush_strokes():
    return _art(31, {**SMOOTH, "layout": "Ribbons", "overlap": "Over and under", "weave": 60, "layers": 2, "key_lines": 4,
                     "lines_between": 30, "points": 24, "swing": 55, "swing_length": 110, "crossing": 5, "similarity": 0,
                     "spacing": "Random", "spacing_variation": 100, "ends": "Ragged", "raggedness": 22, "end_margin": 35,
                     "side_margin": 18, "line_width": 0.3})


# ---- Technology

def _pulse():
    calm = {"strength": 100, "falloff": 0, "stretch": 100}
    return _art(19, {"direction": "Horizontal", "key_lines": 40, "lines_between": 0, "points": 70, "swing": 11,
                     "swing_length": 14, "similarity": 0, "roughness": 40, "crossing": 0, "side_margin": 30,
                     "end_margin": 45, "line_width": 0.4},
                [("Calm", x, y, 62, calm) for x in (22, 188) for y in range(40, 270, 30)])


def _sound_wave():
    beats = (14, 26, 20, 44, 34, 66, 48, 80, 58, 70, 38, 50, 24, 32, 16)
    return _art(7, {**FLAT, "key_lines": 2, "lines_between": 44, "points": 40, "swing": 0, "side_margin": 12,
                    "end_margin": 128, "line_width": 0.25},
                [("Spread", 21 + 12 * n, 148, 20 + beat, {"strength": 100, "falloff": 25, "stretch": max(20, 1500 / (20 + beat))})
                 for n, beat in enumerate(beats)])


def _magnetic_field():
    return _art(1, {**SMOOTH, "key_lines": 2, "lines_between": 60, "points": 40, "swing": 0, "side_margin": 12,
                    "end_margin": 14, "line_width": 0.3},
                [("Pinch", 105, 88, 90, {"strength": 97, "falloff": 45}), ("Pinch", 105, 210, 90, {"strength": 97, "falloff": 45}),
                 ("Spread", 105, 149, 62, {"strength": 90, "falloff": 0})])


def _fibre_optics():
    return _art(15, {**SMOOTH, "layout": "Ribbons", "overlap": "Over and under", "weave": 100, "layers": 2, "key_lines": 9,
                     "lines_between": 7, "points": 30, "swing": 45, "swing_length": 85, "similarity": 25, "crossing": 0,
                     "spacing": "Dense at edges", "spacing_variation": 80, "top_width": 45, "middle_width": 45,
                     "bottom_width": 45, "ends": "To page edge", "side_margin": 15, "line_width": 0.25})


def _wind_tunnel():
    return _art(10, {**FLAT, "key_lines": 3, "lines_between": 45, "points": 40, "swing": 0, "side_margin": 10,
                     "end_margin": 20, "line_width": 0.3},
                [("Spread", 62, 148, 52, {"strength": 100, "falloff": 0, "stretch": 130}),
                 ("Spread", 62, 148, 26, {"strength": 100, "falloff": 0, "stretch": 130}),
                 *[("Swirl", x, y, r, {"strength": 90, "falloff": 10, "clockwise": n % 2})
                   for n, (x, y, r) in enumerate(((112, 134, 17), (131, 164, 20), (153, 132, 23), (178, 166, 26)))]])


def _moire():
    return _art(5, {**SMOOTH, "key_lines": 3, "lines_between": 60, "points": 30, "swing": 0, "layers": 2,
                    "side_margin": 18, "end_margin": 20, "line_width": 0.3},
                [("Spread", 105, 148, 110, {"strength": 40, "falloff": 0})],
                {1: {"swing": 9, "swing_length": 150, "similarity": 100, "lines_between": 57}})


# Functions, so an edited artwork never changes its preset. In groups, as in the window's list.
PRESET_GROUPS = {
    "Basics": {"Flow sheet": _flow_sheet, "Folded ribbons": _folded_ribbons, "Pinned cloth": _pinned_cloth,
               "Whirlpools": _whirlpools, "Layered folds": _layered_folds, "Woven ribbons": _woven_ribbons},
    "Nature": {"Fire": _fire, "Smoke": _smoke, "Dunes": _dunes, "Mountains": _mountains, "Ocean": _ocean,
               "Aurora": _aurora, "Wood grain": _wood_grain, "Agave": _agave, "Hurricane": _hurricane},
    "Art": {"Op art": _op_art, "Silk": _silk, "Starry sky": _starry_sky, "Zen garden": _zen_garden,
            "Marbled paper": _marbled_paper, "Art deco": _art_deco, "Brush strokes": _brush_strokes},
    "Technology": {"Pulse": _pulse, "Sound wave": _sound_wave, "Magnetic field": _magnetic_field,
                   "Fibre optics": _fibre_optics, "Wind tunnel": _wind_tunnel, "Moiré": _moire},
}
PRESETS = {name: preset for group in PRESET_GROUPS.values() for name, preset in group.items()}


# Stay when a preset is chosen or with Surprise me.
KEPT = ("name", "artist", "text_place", "font", "text_size", "letter_spacing")


def surprise(seed, keep=None):
    """An artwork with random settings, from ranges that tend to look good. The seed decides all of
    it. Paper, orientation, line width, name and artist come from the artwork `keep`."""
    numbers = iter([float(r) for r in uniform(seed, 950, range(80))])

    def between(low, high):
        return low + (high - low) * next(numbers)

    def one_of(*options):
        return options[int(next(numbers) * len(options))]

    keep = keep or Artwork()
    art = Artwork({key: keep[key] for key in ("paper", "orientation", "line_width", *KEPT)}, seed)
    width, height = art.page_mm()
    size = min(width, height) / 210.0  # The ranges in mm are for A4.
    ribbons = one_of(True, False)
    smooth = ribbons and one_of(True, True, True, False) or one_of(True, False)
    art.set("layout", "Ribbons" if ribbons else "Sheet")
    art.set("shape", "Smooth" if smooth else "Straight")
    art.set("direction", one_of("Vertical", "Vertical", "Horizontal"))
    art.set("spacing", one_of("Even", "Random", "Dense at edges"))
    art.set("spacing_variation", between(20, 80))
    art.set("ends", one_of("Straight", "Ragged", "To page edge"))
    art.set("raggedness", between(2, 12) * size)
    margin = between(10, 25) * size
    art.set("side_margin", margin)
    art.set("end_margin", margin * between(1.0, 1.6))
    keys = round(between(4, 9) if ribbons else between(5, 18))
    art.set("key_lines", keys)
    art.set("lines_between", between(130, 330) / keys)  # So many lines in all.
    art.set("points", between(18, 40) if smooth else between(8, 22))
    art.set("swing", (between(12, 50) if ribbons else between(9, 28)) * size)
    art.set("swing_length", between(40, 150) * size)
    art.set("drift", one_of(0.0, 1.0) * between(5, 35) * size)
    art.set("roughness", between(0, 12) if smooth else between(10, 80))
    art.set("smoothness", between(60, 100))
    art.set("similarity", between(0, 70))
    art.set("crossing", between(35, 100) if ribbons else one_of(0.0, 0.0, 1.0) * between(20, 100))
    kinds = one_of([], [one_of(*MODIFIER_TYPES)], [one_of(*MODIFIER_TYPES), one_of(*MODIFIER_TYPES)], [None])
    if not kinds and not ribbons:
        kinds = [None]  # A sheet alone is often too calm.
    for kind in kinds:
        scatter(art, round(between(3, 8)), kind)

    layers = one_of(1, 1, 2, 3, 4)
    if layers > 1:
        art.set("layers", layers)
        art.set("layer_width", between(35, 80))
        art.set("layer_difference", between(50, 100))
        art.set("lines_between", max(art["lines_between"] / layers, 10))
        art.set("drift", between(15, 45) * size)
    if one_of(True, False):
        art.set("overlap", "Over and under")
        art.set("weave", between(0, 100))
    if one_of(True, False, False):
        art.set("taper", one_of("Each band", "Whole artwork"))
        for key in ("top_width", "middle_width", "bottom_width"):
            art.set(key, between(0, 140))
        art.set("height_variation", one_of(0.0, 1.0) * between(10, 60))
    if one_of(True, False, False):
        art.set("turbulence", between(10, 50) * size)
        art.set("whirl_size", between(50, 120) * size)
        art.set("turbulence_growth", between(0, 100))
    return art
