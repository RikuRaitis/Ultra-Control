"""The drawing: identical every time, on the page, and each setting does what it says."""
import hashlib
from pathlib import Path
import sys
import tempfile
import unittest
from xml.etree import ElementTree

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from flow_line_generator import exact, lettering, overlap, svg
from flow_line_generator.generator import generate
from flow_line_generator.modifiers import scatter
from flow_line_generator.presets import PRESETS, surprise
from flow_line_generator.settings import (CHOICES, GENERATOR_VERSION, LAYER_KEYS, MODIFIER_TYPES, SLIDERS, Artwork, Modifier,
                                          SettingsError)

# SHA-256 of each preset's SVG. A change here means that old artwork would look different:
# raise GENERATOR_VERSION and then update these.
KNOWN = {
    "Flow sheet": "61235156e2295c6059b79c7405e0f7ea8945a4bb4f33a637e57a7be93c949dde",
    "Folded ribbons": "e5f68da7462d40bdcc27556b559517fcff1dbf79d20e8a9563b814a312cedfb1",
    "Pinned cloth": "1963677ff281c7dc454c1de0d03c74651e4fcb912456517b4ea6a42cb2f98fb8",
    "Whirlpools": "68d53c37bc80fcbd7bebf695383554c8de5f86aeb8d8c0925799ff81c4aa116a",
    "Layered folds": "374ac4a8a1f91f612ceb8fe5c45b978675ae779a351d9105d772104dd868a1f5",
    "Woven ribbons": "167f2d558284ae77e64318fdc6627a45cbc919b9f57d4c070bfaf72e4814d7ce",
    "Fire": "4bc8cd148d8bdf08840c690ef4103e69da9e8f44b142db597342b3cc50232a51",
    "Smoke": "eb9c11b80e6a4489cd1e16b0efd74cbd80278d3cef22764b4986a2831a30f613",
    "Dunes": "512ffbc57085ef68b40b6c1032952aec7fd392d58e253293925427fec9d2d2ec",
    "Mountains": "7e01edaa9c17480857cdbefb2648463fa14a42dde1c29502d7adde005c8435d5",
    "Ocean": "ae58689fb30dbdbd4813091804709555d1ba8347dc3cd8f17ef4b02863b67564",
    "Aurora": "03e9302f2ae8f436955a60366fc853c326d1e3a0646d276081feb07a445f5a16",
    "Wood grain": "67d8d4b617e58f53a21ef76c139f782712d4300eec3f0352fe197bc224b8f326",
    "Agave": "194703a017fd1ddb139908c693ed80826dda453021d5868096987c367af13ade",
    "Hurricane": "4b2437723fc9da3ba8e3fd7d9563f5ee8b476d3ab90610adc51dd7c483837707",
    "Op art": "f3eb5d6d61ce8146d05f53b310f084028e5e012b73542ab5e03fe6668e81ee63",
    "Silk": "5b6fcf7154ab7d8c082606f203ab09457d3c9d3f08017b9616b30ef6c2826e26",
    "Starry sky": "f838eacc118d4bd0877e02158b708857061371d8dec37c291f36f06c66732d31",
    "Zen garden": "3fcf34ebb3765669c1073a31425be90867828080ac069e5df81107ad00d54427",
    "Marbled paper": "43f4aea1f9c902a1b2a3b2f8076a290e86062cdb194d6462c49220efdb59284e",
    "Art deco": "2fe4cb04f7673efe3bc37b535a42b4d7f34e568a4e9190d6c44ffb6d2b3e14a9",
    "Brush strokes": "8fb85167b9f36e25fb254f4f50b641e88ae0ec0b6a78b14a6fcbfdebce319bc6",
    "Pulse": "6508e9a0380c54afa2d594db29cee3d179af7ec711dfd0ce866cc692fa95411f",
    "Sound wave": "160b953435e0cf2827a865902daa86d3195dcea77a73d3bf63157c261eba96f8",
    "Magnetic field": "aa4d0aa477ffa56e626b5528dda801a6463098e3b11a1fa97b1534f517befdb6",
    "Fibre optics": "41237cbce92c58c171c4d13f90d0a0794f98bd8e44640e8793bfac1cbe3a710e",
    "Wind tunnel": "a56fc3e03d2d9f201393f3198450126f10387d9e022768bbf95095c41faac4be",
    "Moiré": "34e19e68dca8ce34bb780caaa3494caf8d2c83a2932f6045397233f86d02b7d8",
}


def random_art(number):
    """Any settings, chosen from the whole range."""
    rng = np.random.default_rng(number)
    art = Artwork(seed=number)
    for choice in CHOICES:
        art.set(choice.key, choice.options[rng.integers(len(choice.options))])
    for slider in SLIDERS:
        art.set(slider.key, rng.uniform(slider.low, slider.high))
    art.set("lines_between", art["lines_between"] // 6)  # Quicker.
    for key in ("move_x", "move_y"):  # Most of the artwork stays on the page.
        art.set(key, art[key] / 10)
    for key in ("scale_x", "scale_y"):  # Quicker, too: a large one has more points.
        art.set(key, 30 + art[key] / 3)
    if number % 2:
        art.set("name", "Any settings")
        other = random_art(number + 1)
        for key in LAYER_KEYS[number % 3::3]:
            art.set_layer(number // 2 % 3, key, other[key])
    scatter(art, int(rng.integers(0, 12)))
    return art


def crossings(u):
    return int((np.diff(u, axis=0) < 0).sum())


class PresetTests(unittest.TestCase):
    def test_presets_draw_on_the_page_and_are_saved_as_they_are(self):
        self.assertEqual(len(PRESETS), 28)
        for name, preset in PRESETS.items():
            with self.subTest(name):
                art = preset()
                self.assertEqual(Artwork.from_json(art.to_json())[0].to_json(), art.to_json())
                self.assertFalse(art["name"] or art["artist"])
                self.assertGreaterEqual(len(generate(art, draft=True).lines), 40)


class SameEveryTimeTests(unittest.TestCase):
    def test_known_drawings(self):
        for name, preset in PRESETS.items():
            self.assertEqual(hashlib.sha256(svg.to_svg(preset()).encode()).hexdigest(), KNOWN.get(name), name)

    def test_saved_file_gives_the_same_file(self):
        with tempfile.TemporaryDirectory() as folder:
            for number in range(2):
                art = random_art(number)
                first, second = Path(folder, "a.svg"), Path(folder, "b.svg")
                svg.save(first, art)
                loaded, version = svg.load(first)
                svg.save(second, loaded)
                self.assertEqual(first.read_bytes(), second.read_bytes())
                self.assertEqual(version, GENERATOR_VERSION)
                self.assertEqual(sorted(p.name for p in Path(folder).iterdir()), ["a.svg", "b.svg"])

    def test_seed_changes_the_drawing(self):
        art = PRESETS["Flow sheet"]()
        other = art.copy()
        other.seed += 1
        self.assertNotEqual(svg.to_svg(art), svg.to_svg(other))

    def test_a_setting_does_not_reshuffle_the_others(self):
        art = PRESETS["Flow sheet"]()
        before = generate(art).lines
        art.set("lines_between", 8)  # Key lines are lines 0, 17, … and now 0, 9, …
        after = generate(art).lines
        for key in range(13):
            a, b = before[key * 17], after[key * 9]
            a, b = (line if line[0, 1] < line[-1, 1] else line[::-1] for line in (a, b))
            np.testing.assert_allclose(a, b, atol=1e-9)

    def test_exact_maths(self):
        x = np.linspace(-50, 50, 5001)
        np.testing.assert_allclose(exact.sin(x), np.sin(x), atol=1e-9)
        np.testing.assert_allclose(exact.cos(x), np.cos(x), atol=1e-9)
        r = exact.uniform(3, 1, np.arange(20000))
        self.assertTrue(0 <= r.min() and r.max() < 1 and abs(r.mean() - 0.5) < 0.01)


class PlaceTests(unittest.TestCase):
    """Scale and Move."""

    def test_the_drawing_is_scaled_and_moved_but_not_the_text(self):
        for direction in ("Vertical", "Horizontal"):
            art = Artwork({"direction": direction, "name": "Name", "side_margin": 60, "end_margin": 60,
                           "text_place": "Top left"})
            scatter(art, 4, "Swirl")
            before = generate(art)
            for key, value in {"scale_linked": 0, "scale_x": 50, "scale_y": 80, "move_x": 12, "move_y": -7.5}.items():
                art.set(key, value)
            after = generate(art)
            self.assertEqual(len(before.lines), len(after.lines))
            for a, b in zip(before.lines, after.lines):
                np.testing.assert_allclose(b[:, 0], 105 + (a[:, 0] - 105) * 0.5 + 12, atol=1e-9)
                np.testing.assert_allclose(b[:, 1], 148.5 + (a[:, 1] - 148.5) * 0.8 - 7.5, atol=1e-9)
            for a, b in zip(before.text, after.text):
                np.testing.assert_array_equal(a, b)
            np.testing.assert_allclose(art.unplace(*art.place(30.0, 250.0)), (30.0, 250.0))

    def test_linked_scale_uses_x_for_both(self):
        art = Artwork({"scale_x": 40, "scale_y": 90})
        self.assertEqual(art.scale(), (0.4, 0.4))
        art.set("scale_linked", 0)
        self.assertEqual(art.scale(), (0.4, 0.9))

    def test_a_larger_drawing_is_cut_at_the_page_and_stays_fine(self):
        for overlapping in ("See-through", "Over and under"):
            art = Artwork({"scale_x": 300, "overlap": overlapping, "layers": 2, "lines_between": 3})
            points = np.concatenate(generate(art, finest=1.0).lines)
            self.assertTrue((points >= 0).all() and (points <= np.array([210, 297])).all())
            steps = np.abs(np.diff(generate(art, finest=1.0).lines[3], axis=0)).max()
            self.assertLess(steps, 2.0)


class LayerSettingsTests(unittest.TestCase):
    """Settings of one layer alone."""

    def layers(self, art):
        """Per layer, its lines from start to end (See-through sheets, in order)."""
        lines = [line if line[0, 1] < line[-1, 1] else line[::-1] for line in generate(art).lines]
        out = []
        for own in map(art.layer, range(art["layers"])):
            count = (own["key_lines"] - 1) * (own.lines_between() + 1) + 1
            out.append(lines[:count])
            lines = lines[count:]
        self.assertEqual(lines, [])
        return out

    def test_only_that_layer_changes(self):
        # Seed 8 puts layer 2 in the middle: at an edge it would squeeze the whole artwork.
        art = Artwork({"layers": 3, "layer_width": 40, "key_lines": 4, "lines_between": 5}, seed=8)
        before = self.layers(art)
        for key, value in {"key_lines": 6, "lines_between": 2, "swing": 15, "turbulence": 5}.items():
            art.set_layer(1, key, value)
        after = self.layers(art)
        self.assertEqual([len(layer) for layer in after], [19, 16, 19])
        for layer in (0, 2):
            for a, b in zip(before[layer], after[layer]):
                np.testing.assert_allclose(a, b, atol=1e-9)

    def test_sheet_over_ribbons(self):
        art = Artwork({"layers": 2, "key_lines": 4, "lines_between": 10, "overlap": "Over and under", "swing": 3})
        art.set_layer(1, "layout", "Ribbons")
        sheet = art.copy()
        sheet.share(1)
        sheet.set("layers", 1)
        first = sum(len(line) for line in generate(sheet).lines)
        drawn = generate(art)
        self.assertGreater(len(drawn.lines), len(generate(sheet).lines))
        self.assertGreater(sum(len(line) for line in drawn.lines), first)
        self.assertTrue(generate(art, draft=True).lines)

    def test_saved_with_the_artwork(self):
        art = Artwork({"layers": 2, "swing": 9})
        self.assertNotIn('"layers":{', art.to_json())
        art.set_layer(1, "swing", 20)
        art.set_layer(1, "spacing", "Random")
        art.set_layer(0, "swing", 9)  # The same as the shared value, but the layer's own.
        again, _ = Artwork.from_json(art.to_json())
        self.assertEqual(again.to_json(), art.to_json())
        self.assertEqual(again.layer_values, {0: {"swing": 9}, 1: {"swing": 20, "spacing": "Random"}})
        self.assertEqual((again.layer(1)["swing"], again.layer(1)["spacing"], again["swing"]), (20, "Random", 9))
        again.share(1, "swing")
        again.share(0)
        self.assertEqual(again.layer_values, {1: {"spacing": "Random"}})

    def test_wrong_layer_settings_are_refused(self):
        art = Artwork()
        for layer, key, value in ((0, "seed", 1), (0, "paper", "A5"), (6, "swing", 1), (0, "spacing", "Odd"),
                                  (0, "swing", "x")):
            with self.assertRaises(SettingsError):
                art.set_layer(layer, key, value)
        self.assertEqual(art.layer_values, {})
        for broken in ('"layers":[1]', '"layers":{"a":{}}', '"layers":{"1":{"nothing":1}}', '"layers":{"1":3}'):
            with self.assertRaises(SettingsError):
                Artwork.from_json(art.to_json()[:-1] + "," + broken + "}")

    def test_the_limit_holds_with_own_line_numbers(self):
        art = Artwork({"layers": 6, "key_lines": 5, "lines_between": 60})
        for layer in range(6):
            art.set_layer(layer, "key_lines", 40)
        self.assertLessEqual(sum(40 * (art.layer(n).lines_between() + 1) for n in range(6)), 5000)


class PageTests(unittest.TestCase):
    def test_surprises_repeat_and_draw(self):
        for seed in range(25):
            art = surprise(seed)
            self.assertEqual(art.to_json(), surprise(seed).to_json())
            self.assertGreater(len(generate(art, draft=True).lines), 40, seed)

    def test_any_settings_stay_on_the_page(self):
        for number in range(30):
            art = random_art(100 + number)
            drawing = generate(art, draft=number % 2 == 0, finest=3.0)
            self.assertTrue(drawing.lines)
            points = np.concatenate(drawing.lines)
            self.assertTrue(np.isfinite(points).all())
            self.assertTrue((points >= 0).all() and (points <= np.array(drawing.page)).all(), number)

    def test_extreme_settings(self):
        for end in ("low", "high"):
            for layout in ("Sheet", "Ribbons"):
                art = Artwork({s.key: getattr(s, end) for s in SLIDERS} | {"layout": layout, "ends": "Ragged"})
                art.set("move_x", 0)  # At either end the artwork is beside the page.
                art.set("move_y", 0)
                if end == "low":  # Without any width there is only a point across.
                    art.set("bottom_width", 100)
                self.assertTrue(np.isfinite(np.concatenate(generate(art, draft=True).lines)).all())

    def test_margins_without_modifiers(self):
        art = Artwork({"swing": 80, "drift": 60, "crossing": 100, "side_margin": 20, "end_margin": 30})
        points = np.concatenate(generate(art).lines)
        self.assertGreaterEqual(points[:, 0].min(), 20 - 1e-6)
        self.assertLessEqual(points[:, 0].max(), 190 + 1e-6)
        self.assertAlmostEqual(points[:, 1].min(), 30)
        self.assertAlmostEqual(points[:, 1].max(), 267)

    def test_horizontal(self):
        lines = generate(Artwork({"direction": "Horizontal", "orientation": "Landscape"})).lines
        self.assertAlmostEqual(abs(lines[0][-1, 0] - lines[0][0, 0]), 297 - 2 * 15)

    def test_lines_alternate(self):
        lines = generate(Artwork()).lines
        self.assertEqual(len(lines), 13 + 12 * 16)
        self.assertLess(lines[0][0, 1], lines[0][-1, 1])
        self.assertGreater(lines[1][0, 1], lines[1][-1, 1])

    def test_no_crossing_at_zero(self):
        base = {"swing": 40, "roughness": 0, "similarity": 0}
        for crossing, found in ((0, False), (100, True)):
            lines = generate(Artwork(base | {"crossing": crossing})).lines
            u = np.array([line[:, 0] if line[0, 1] < line[-1, 1] else line[::-1, 0] for line in lines])
            self.assertEqual(crossings(u) > 0, found)


class ModifierTests(unittest.TestCase):
    """On straight, even, vertical lines 5 mm apart."""

    def lines(self, *modifiers, **values):
        art = Artwork({"key_lines": 37, "lines_between": 0, "swing": 0, "roughness": 0, "side_margin": 15,
                       "points": 12} | values, modifiers=modifiers)
        return [line if line[0, 1] <= line[-1, 1] else line[::-1] for line in generate(art).lines]

    def at_centre(self, kind, **values):
        lines = self.lines(Modifier(kind, {"x": 105, "y": 148.5, "radius": 40, "strength": 90, "falloff": 0} | values))
        return np.array([line[np.argmin(np.abs(line[:, 1] - 148.5)), 0] for line in lines])

    def test_pinch_and_spread_keep_the_order(self):
        for kind in ("Pinch", "Spread"):
            for falloff in (0, 50, 100):
                self.assertEqual(crossings(self.at_centre(kind, strength=100, falloff=falloff)), 0)
        self.assertLess(np.diff(self.at_centre("Pinch")).min(), 1.5)
        self.assertGreater(np.diff(self.at_centre("Spread")).max(), 8)

    def test_fold_crosses(self):
        self.assertGreater(crossings(self.at_centre("Fold")), 0)

    def test_push_moves_one_way(self):
        moved = self.at_centre("Push") - np.linspace(15, 195, 37)
        self.assertGreater(moved.max(), 15)
        self.assertGreaterEqual(moved.min(), -1e-9)

    def test_wave_and_swirl_change_lines_only_inside(self):
        straight = self.lines()
        for kind in ("Wave", "Swirl"):
            lines = self.lines(Modifier(kind, {"x": 105, "y": 148.5, "radius": 40}))
            self.assertGreater(np.ptp(lines[17][:, 0]), 2)
            self.assertAlmostEqual(np.ptp(lines[0][:, 0]), 0)
        self.assertAlmostEqual(np.ptp(straight[17][:, 0]), 0)

    def test_calm_straightens(self):
        rough = {"swing": 6, "roughness": 60, "key_lines": 13}
        calm = Modifier("Calm", {"x": 105, "y": 148.5, "radius": 100, "strength": 100, "falloff": 0})

        def error(lines):
            line = lines[6]
            near = np.abs(line[:, 1] - 148.5) < 15
            return np.abs(line[near, 0] - 105).max()
        self.assertGreater(error(self.lines(**rough)), 5 * error(self.lines(calm, **rough)))

    def test_angle_follows_the_page_in_both_directions(self):
        for direction, turn in (("Vertical", 0), ("Horizontal", 90)):
            push = Modifier("Push", {"x": 105, "y": 148.5, "radius": 40, "angle": 30})
            art = Artwork({"direction": direction, "swing": 0, "roughness": 0, "lines_between": 0, "key_lines": 21})
            plain = generate(art)
            art.modifiers = [push]
            moved = max((b - a for a, b in zip(map(_middle, plain.lines), map(_middle, generate(art).lines))),
                        key=lambda d: np.hypot(*d))
            angle = np.degrees(np.arctan2(moved[1], moved[0]))
            self.assertAlmostEqual(angle, 30 + turn, delta=3)

    def test_strength_zero_does_nothing(self):
        art = PRESETS["Pinned cloth"]()
        art.set("modifier_strength", 0)
        bare = art.copy()
        bare.modifiers = []
        self.assertEqual(svg.to_svg(art).split("</metadata>")[1], svg.to_svg(bare).split("</metadata>")[1])

    def test_scatter(self):
        a, b = Artwork(seed=4), Artwork(seed=4)
        self.assertEqual(scatter(a, 60), 60)
        self.assertEqual(scatter(a, 60), 40)  # 100 at most.
        scatter(b, 100)
        self.assertEqual(a.to_json(), b.to_json())
        self.assertEqual({m.kind for m in a.modifiers}, set(MODIFIER_TYPES))


def _middle(line):
    return line[len(line) // 2]


class LayerTests(unittest.TestCase):
    BASE = {"shape": "Smooth", "key_lines": 2, "lines_between": 20, "roughness": 0, "swing": 40, "swing_length": 80,
            "similarity": 0, "drift": 20}

    def test_layers_have_their_own_paths(self):
        lines = generate(Artwork(self.BASE | {"layers": 3})).lines
        self.assertEqual(len(lines), 3 * 22)
        same = generate(Artwork(self.BASE | {"layers": 3, "layer_difference": 0})).lines
        np.testing.assert_allclose(same[0], same[22], atol=1e-9)
        self.assertGreater(np.abs(lines[0] - lines[22]).max(), 5)

    def test_limit_for_all_lines(self):
        art = Artwork({"key_lines": 40, "lines_between": 60, "layers": 6, "points": 3})
        self.assertLessEqual(len(generate(art, finest=50).lines), 5000)

    def test_over_and_under_hides_what_is_below(self):
        """Two straight sheets on the same place: the first is whole, the second is hidden."""
        flat = {"swing": 0, "drift": 0, "roughness": 0, "key_lines": 2, "lines_between": 20, "layers": 2,
                "layer_difference": 0}
        self.assertEqual(len(generate(Artwork(flat)).lines), 44)
        lines = generate(Artwork(flat | {"overlap": "Over and under"})).lines
        self.assertGreaterEqual(len(lines), 22)
        self.assertLessEqual(len(lines), 24)  # The lower sheet's edge may still show.
        for line in lines[:22]:
            self.assertAlmostEqual(np.ptp(line[:, 1]), 297 - 40)

    def test_top_layer_is_whole(self):
        art = Artwork(self.BASE | {"layers": 3, "layer_width": 50, "crossing": 0})
        plain = generate(art).lines[:22]
        art.set("overlap", "Over and under")
        for a, b in zip(plain, generate(art).lines):
            np.testing.assert_allclose(a, b, atol=1e-9)

    def test_weave_changes_only_whole_crossings(self):
        """Two bands that cross four times take turns, and three bands are never all hidden."""
        rows = np.arange(400)
        middle = 40 * exact.sin(rows / 400 * 4 * exact.PI + 0.4)
        low, high = np.stack([middle - 5, -middle - 5]), np.stack([middle + 5, -middle + 5])
        self.assertTrue(overlap.order(1, 1, low, high, 0.0)[0, 1].all())
        over = overlap.order(1, 1, low, high, 1.0)[0, 1]
        meet = (low[0] < high[1]) & (low[1] < high[0])
        winners = [set(over[first:last].tolist()) for first, last in overlap._runs(meet)]
        self.assertEqual(len(winners), 4)
        self.assertTrue(all(len(w) == 1 for w in winners))
        self.assertTrue(all(a != b for a, b in zip(winners, winners[1:])))
        rng = np.random.default_rng(5)
        low = np.cumsum(rng.normal(0, 2, (9, 300)), axis=1) + rng.uniform(0, 40, (9, 1))
        high = low + rng.uniform(5, 25, (9, 1))
        over = overlap.order(2, 1, low, high, 1.0)
        for row in range(0, 300, 3):
            for place in np.linspace(low[:, row].min(), high[:, row].max(), 40):
                here = np.nonzero((low[:, row] < place) & (high[:, row] > place))[0]
                if len(here):
                    top = [b for b in here if not over[here, b, row].any()]
                    self.assertEqual(len(top), 1)

    def test_draft_with_very_many_ribbons(self):
        art = Artwork({"layout": "Ribbons", "overlap": "Over and under", "key_lines": 40, "lines_between": 0,
                       "layers": 6, "weave": 50})
        scatter(art, 80)
        self.assertTrue(generate(art, draft=True).lines)


class ShapeTests(unittest.TestCase):
    def test_width_shape(self):
        for layout in ("Sheet", "Ribbons"):
            for taper in ("Each band", "Whole artwork"):
                art = Artwork({"layout": layout, "taper": taper, "top_width": 0, "bottom_width": 100, "key_lines": 2,
                               "swing": 0, "roughness": 0})
                lines = [line if line[0, 1] < line[-1, 1] else line[::-1] for line in generate(art).lines]
                x = np.array([(line[0, 0], line[-1, 0]) for line in lines])
                self.assertLess(np.ptp(x[:, 0]), 0.01)
                self.assertGreater(np.ptp(x[:, 1]), 100)

    def test_height_variation(self):
        lines = generate(Artwork({"layout": "Ribbons", "height_variation": 60, "roughness": 0})).lines
        tops = {round(float(line[:, 1].min()), 3) for line in lines}
        self.assertEqual(len(tops), 12)
        self.assertGreater(max(tops), 60)
        self.assertAlmostEqual(max(float(line[:, 1].max()) for line in lines), 277)

    def test_turbulence_grows_upwards(self):
        base = Artwork({"swing": 0, "roughness": 0, "shape": "Smooth"})
        art = base.copy()
        art.set("turbulence", 20)
        art.set("turbulence_growth", 100)
        far = [0.0, 0.0]
        for a, b in zip(generate(base, finest=1).lines, generate(art, finest=1).lines):
            if len(a) == len(b):
                a, b = (line if a[0, 1] < a[-1, 1] else line[::-1] for line in (a, b))
                far = [max(f, float(np.hypot(*(a[n] - b[n])))) for f, n in zip(far, (len(a) // 5, -10))]
        self.assertGreater(far[0], 5)
        self.assertLess(far[1], 1)


class TextTests(unittest.TestCase):
    def art(self, **values):
        return Artwork({"name": "Still Breathing 2026", "artist": "Öä & Co"} | values)

    def test_places(self):
        for place in ("Bottom right", "Bottom center", "Bottom left", "Top right", "Top center", "Top left"):
            for ends in ("Straight", "To page edge"):
                art = self.art(text_place=place, ends=ends, layers=2, overlap="Over and under")
                drawing = generate(art, finest=1.5)
                strokes, box = lettering.lettering(art)
                points = np.concatenate(strokes)
                self.assertEqual(points[:, 1].mean() > 148, place.startswith("Bottom"))
                self.assertAlmostEqual({"right": 195 - points[:, 0].max(), "left": points[:, 0].min() - 15,
                                        "center": points[:, 0].min() + points[:, 0].max() - 210}[place.split()[1]], 0)
                self.assertTrue((points > 5).all() and (points < [205, 292]).all())
                for line in drawing.lines:  # Nothing is drawn through the text.
                    inside = ((line > np.array(box[:2]) + 0.3) & (line < np.array(box[2:]) - 0.3)).all(axis=1)
                    self.assertFalse(inside.any())

    def test_artist_is_under_the_name_and_smaller(self):
        name = np.concatenate(lettering.lettering(self.art(artist=""))[0])
        both = lettering.lettering(self.art())[0]
        count = len(lettering.lettering(self.art(artist=""))[0])
        artist = np.concatenate(both[count:])
        self.assertGreater(artist[:, 1].min(), np.concatenate(both[:count])[:, 1].max())
        self.assertAlmostEqual(np.ptp(name[:, 1]), 3.6)

    def test_long_name_fits_and_fonts_work(self):
        for font in lettering.FONTS:
            art = self.art(name="W" * 80, font=font, text_size=20)
            points = np.concatenate(lettering.lettering(art)[0])
            self.assertLessEqual(np.ptp(points[:, 0]), 180.001)
            self.assertEqual(lettering.missing(font, "Åäö é 0-9 (Test), it's & A/B?!"), "", font)
        self.assertEqual(lettering.missing("Sans", "a☃b"), "☃")
        self.assertEqual(lettering.lettering(self.art(name="☃", artist=" ")), ([], None))

    def test_in_the_svg(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "x.svg")
            art = self.art(name='A <b> & "c" </metadata>\n')
            svg.save(path, art)
            root = ElementTree.parse(path).getroot()
            self.assertEqual(root.find("{http://www.w3.org/2000/svg}title").text, 'A <b> & "c" </metadata>')
            self.assertEqual(root.find("{http://www.w3.org/2000/svg}desc").text, "Artist: Öä & Co")
            self.assertEqual(svg.load(path)[0].to_json(), art.to_json())


class SvgTests(unittest.TestCase):
    def test_paths_follow_the_drawing(self):
        """Simplified corners and fitted curves stay within 0.05 mm of the generated points."""
        for name, preset in PRESETS.items():
            drawing = generate(preset(), finest=0.6)
            for line in drawing.lines[::15]:
                if drawing.smooth:
                    p0, p1, p2, p3 = (p[:, None] for p in svg.curves(line))
                    t = np.linspace(0, 1, 40)[None, :, None]
                    r = 1 - t
                    drawn = (r**3 * p0 + 3 * r * r * t * p1 + 3 * r * t * t * p2 + t**3 * p3).reshape(-1, 2)
                    self.assertTrue((p0[1:] == p3[:-1]).all())
                else:
                    drawn = line[svg.corners(line)]
                a, d = drawn[:-1], np.diff(drawn, axis=0)
                size = np.maximum((d * d).sum(1), 1e-18)
                rel = line[:, None] - a[None]
                s = np.clip((rel * d).sum(2) / size, 0, 1)
                self.assertLess(np.hypot(*np.moveaxis(rel - s[..., None] * d, 2, 0)).min(1).max(), 0.05, name)

    def test_damaged_files(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "x.svg")
            text = svg.to_svg(Artwork())
            for bad in ("<svg/>", text.replace('"seed":1', '"seed":"x"'), text.replace("generator_version", "v"),
                        text.replace(f'"generator_version":{GENERATOR_VERSION}', '"generator_version":99'),
                        text.replace('"swing":5.0', '"swing":NaN'), text.replace('"Sheet"', '"Other"')):
                path.write_text(bad, encoding="utf-8")
                with self.assertRaises(SettingsError):
                    svg.load(path)


if __name__ == "__main__":
    unittest.main()
