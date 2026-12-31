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


# Functions, so an edited artwork never changes its preset.
PRESETS = {"Flow sheet": _flow_sheet, "Folded ribbons": _folded_ribbons, "Pinned cloth": _pinned_cloth,
           "Whirlpools": _whirlpools, "Layered folds": _layered_folds, "Woven ribbons": _woven_ribbons,
           "Fire": _fire, "Smoke": _smoke}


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
