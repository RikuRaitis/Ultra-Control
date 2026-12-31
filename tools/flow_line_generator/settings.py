"""The settings of an artwork: what can be chosen, the ranges, and the artwork itself."""
from __future__ import annotations

from dataclasses import dataclass, field
import json

from .lettering import FONTS

# Raise this when a change to the generator changes the drawing made from the same settings.
# 2 (2026-12-31): curves in the SVG follow every generated point; version 1 could be 0.14 mm off in tight bends.
GENERATOR_VERSION = 2
MAX_MODIFIERS = 100
MAX_LINES = 5000        # In all layers together.
MAX_SEED = 999_999_999


class SettingsError(ValueError):
    """The settings can't be read; the message is for the user."""


@dataclass(frozen=True)
class Choice:
    key: str
    label: str
    options: tuple
    default: str
    help: str
    group: str = "Style"


@dataclass(frozen=True)
class Slider:
    key: str
    label: str
    low: float
    high: float
    default: float
    unit: str
    help: str
    decimals: int = 0
    group: str = ""
    toggle: bool = False   # On or off: a checkbox.

    def clean(self, value):
        value = round(float(min(max(float(value), self.low), self.high)), self.decimals)
        return value if self.decimals else int(value)


@dataclass(frozen=True)
class Text:
    key: str
    label: str
    help: str
    longest: int = 80

    def clean(self, value):
        if not isinstance(value, str):
            raise SettingsError(f"{self.label}: not a text")
        return "".join(c for c in value if c.isprintable())[:self.longest]


TEXTS = (
    Text("name", "Artwork name", "Drawn on the page, and saved as the SVG's title. Empty: no name."),
    Text("artist", "Artist", "Drawn under the name in smaller letters. Empty: no artist."),
)

CHOICES = (
    Choice("layout", "Layout", ("Sheet", "Ribbons"), "Sheet",
           "Sheet: one field of lines from side to side.\nRibbons: separate bands that twist and overlap."),
    Choice("shape", "Line shape", ("Straight", "Smooth"), "Straight",
           "Straight pieces with corners, or smooth curves."),
    Choice("overlap", "Overlap", ("See-through", "Over and under"), "See-through",
           "Where sheets or ribbons cross.\nSee-through: all lines are drawn.\n"
           "Over and under: solid; the upper one hides the lines below it."),
    Choice("direction", "Direction", ("Vertical", "Horizontal"), "Vertical", "Which way the lines run."),
    Choice("spacing", "Spacing", ("Even", "Random", "Dense at edges"), "Even",
           "How the lines are spread between two key lines. Spacing variation sets how much."),
    Choice("ends", "Line ends", ("Straight", "Ragged", "To page edge"), "Straight",
           "Straight: on the margin.\nRagged: uneven, see End raggedness.\nTo page edge: no margin at the ends."),
    Choice("taper", "Width shape of", ("Each band", "Whole artwork"), "Each band",
           "What Top, Middle and Bottom width shape.\nEach band: every ribbon, or every layer of a sheet, "
           "as flames.\nWhole artwork: all together, as a column of smoke.", "Width shape"),
    Choice("text_place", "Text place", ("Bottom right", "Bottom center", "Bottom left", "Top right", "Top center",
                                        "Top left"), "Bottom right",
           "Where the name and the artist are. In the margin when they fit; artwork is cut away around them.",
           "Name and artist"),
    Choice("font", "Font", tuple(FONTS), "Technical",
           "Technical: capitals with cut corners. All fonts are drawn with single pen lines.", "Name and artist"),
    Choice("paper", "Paper", ("A5", "A4", "A3"), "A4", "Page size of the SVG."),
    Choice("orientation", "Orientation", ("Portrait", "Landscape"), "Portrait", "Which way the page is turned."),
)
PAPER_MM = {"A5": (148.0, 210.0), "A4": (210.0, 297.0), "A3": (297.0, 420.0)}

SLIDERS = (
    Slider("key_lines", "Key lines", 2, 40, 13, "", "Lines with a random path of their own. The rest are blended "
           "between them. Ribbons: one more than the number of ribbons.", group="Lines"),
    Slider("lines_between", "Lines between", 0, 60, 16, "", f"Blended lines between two key lines. Fewer are drawn when all "
           f"layers together would have more than {MAX_LINES} lines.", group="Lines"),
    Slider("points", "Points per line", 3, 80, 14, "", "Points that shape each line, from end to end.", group="Lines"),
    Slider("line_width", "Line width", 0.1, 1.0, 0.3, "mm", "Width of the pen line.", 2, "Lines"),
    Slider("swing", "Swing", 0, 80, 5, "mm", "How far the key lines wander sideways.", 1, "Shape"),
    Slider("swing_length", "Swing length", 10, 300, 40, "mm", "Length of one swing. Short: busy. Long: calm.",
           group="Shape"),
    Slider("drift", "Drift", 0, 80, 0, "mm", "How far the whole artwork sways sideways together.", 1, "Shape"),
    Slider("roughness", "Roughness", 0, 100, 40, "%", "Random move of every point on the key lines.", group="Shape"),
    Slider("smoothness", "Smoothness", 0, 100, 60, "%", "Rounds the curves. Only for Line shape Smooth.",
           group="Shape"),
    Slider("similarity", "Neighbour similarity", 0, 100, 20, "%", "How alike neighbouring key lines move.",
           group="Relation"),
    Slider("crossing", "Crossing", 0, 100, 0, "%", "Sheet: how freely key lines may cross.\n"
           "Ribbons: how much the ribbons curl and twist.", group="Relation"),
    Slider("spacing_variation", "Spacing variation", 0, 100, 50, "%", "Strength of the chosen Spacing. "
           "Not used for Even.", group="Relation"),
    Slider("top_width", "Top width", 0, 200, 100, "%", "Width at the top (direction Horizontal: at the left).",
           group="Width shape"),
    Slider("middle_width", "Middle width", 0, 200, 100, "%", "Width half way.", group="Width shape"),
    Slider("bottom_width", "Bottom width", 0, 200, 100, "%", "Width at the bottom (direction Horizontal: at "
           "the right).", group="Width shape"),
    Slider("height_variation", "Height variation", 0, 90, 0, "%", "How much lower than the page some ribbons or "
           "layers start.", group="Width shape"),
    Slider("turbulence", "Turbulence", 0, 100, 0, "mm", "How far lines are carried by random whirls, like smoke.",
           1, "Turbulence"),
    Slider("whirl_size", "Whirl size", 10, 200, 60, "mm", "Size of the whirls. Turbulence well above it makes curls.",
           group="Turbulence"),
    Slider("turbulence_growth", "Growth upwards", 0, 100, 0, "%", "0: the same everywhere. 100: calm at the bottom, "
           "wild at the top (direction Horizontal: from right to left).", group="Turbulence"),
    Slider("layers", "Layers", 1, 6, 1, "", "Artworks on top of each other, each with its own random paths.",
           group="Layers"),
    Slider("layer_difference", "Layer difference", 0, 100, 100, "%", "0: all layers follow the same path. "
           "100: each goes its own way.", group="Layers"),
    Slider("layer_width", "Layer width", 15, 100, 100, "%", "Width of each layer against the page. "
           "Narrower layers are spread side by side and overlap where they swing.", group="Layers"),
    Slider("weave", "Weave", 0, 100, 0, "%", "Over and under: how much layers and ribbons change places on the "
           "way, so that the same one goes over here and under there.", group="Layers"),
    Slider("text_size", "Text size", 1.5, 20, 3.6, "mm", "Height of the name's capital letters. The artist is "
           "smaller. A name too long for the page is made smaller.", 1, "Name and artist"),
    Slider("letter_spacing", "Letter spacing", 0, 150, 36, "%", "Extra space between letters, against their height.",
           group="Name and artist"),
    Slider("scale_x", "Scale X", 10, 300, 100, "%", "Width of the artwork, from the middle of the page. "
           "The name and the artist stay as they are.", group="Artwork size and place"),
    Slider("scale_y", "Scale Y", 10, 300, 100, "%", "Height of the artwork, from the middle of the page. "
           "The name and the artist stay as they are.", group="Artwork size and place"),
    Slider("scale_linked", "Same scale for X and Y", 0, 1, 1, "", "On: Scale X and Scale Y change together.",
           group="Artwork size and place", toggle=True),
    Slider("move_x", "Move X", -420, 420, 0, "mm", "Moves the artwork to the right, or to the left when negative. "
           "The name and the artist stay.", 1, "Artwork size and place"),
    Slider("move_y", "Move Y", -420, 420, 0, "mm", "Moves the artwork down, or up when negative. "
           "The name and the artist stay.", 1, "Artwork size and place"),
    Slider("side_margin", "Side margin", 0, 60, 15, "mm", "Empty space at the left and right. "
           "Modifiers can push lines into it.", 1, "Page"),
    Slider("end_margin", "Top/bottom margin", 0, 60, 20, "mm", "Empty space at the top and bottom. "
           "Modifiers can push lines into it.", 1, "Page"),
    Slider("raggedness", "End raggedness", 0, 30, 5, "mm", "How uneven the line ends are. Only for Line ends Ragged.",
           1, "Page"),
    Slider("modifier_strength", "Modifier strength", 0, 200, 100, "%", "Strength of all modifiers together.",
           group="Modifiers"),
)

# Settings that a layer can have for itself; the others are shared by all layers.
LAYER_KEYS = ("layout", "spacing", "key_lines", "lines_between", "swing", "swing_length", "drift", "roughness",
              "similarity", "crossing", "spacing_variation", "layer_width", "top_width", "middle_width",
              "bottom_width", "height_variation", "turbulence", "whirl_size", "turbulence_growth")

_X = Slider("x", "X", 0, 420, 105, "mm", "Place on the page from the left edge, before Scale and Move.", 1)
_Y = Slider("y", "Y", 0, 420, 148, "mm", "Place on the page from the top edge, before Scale and Move.", 1)
_RADIUS = Slider("radius", "Radius", 5, 200, 35, "mm", "How far the modifier reaches.", 1)
_STRENGTH = Slider("strength", "Strength", 0, 100, 80, "%", "How strongly it works at its centre.")
_FALLOFF = Slider("falloff", "Falloff", 0, 100, 30, "%", "Low: works almost to its edge. High: mostly at its centre.")
_ANGLE = Slider("angle", "Angle", -180, 180, 0, "°", "0° is straight across the lines; positive turns clockwise.")
_STRETCH = Slider("stretch", "Stretch", 20, 500, 100, "%", "Length of the area against its radius, "
                  "along the lines at angle 0°.")
_COMMON = (_X, _Y, _RADIUS, _STRENGTH, _FALLOFF)


@dataclass(frozen=True)
class ModifierType:
    name: str
    help: str
    extra: tuple = ()

    @property
    def sliders(self):
        return _COMMON + self.extra


MODIFIER_TYPES = {kind.name: kind for kind in (
    ModifierType("Pinch", "Pulls lines together.", (_ANGLE, _STRETCH)),
    ModifierType("Spread", "Pushes lines apart.", (_ANGLE, _STRETCH)),
    ModifierType("Push", "Moves lines one way.", (_ANGLE,)),
    ModifierType("Fold", "Flips the order of the lines, so that they cross.", (_ANGLE, _STRETCH)),
    ModifierType("Swirl", "Turns lines around its centre.",
                 (Slider("clockwise", "Clockwise", 0, 1, 1, "", "Which way it turns.", toggle=True),)),
    ModifierType("Wave", "Adds ripples.", (
        Slider("wavelength", "Wavelength", 4, 100, 15, "mm", "Length of one ripple.", 1), _ANGLE,
        Slider("phase", "Phase", 0, 360, 0, "°", "Moves the ripples along the lines."))),
    ModifierType("Calm", "Removes randomness: lines run straight here."),
)}

_TEXTS = {text.key: text for text in TEXTS}
_CHOICES = {choice.key: choice for choice in CHOICES}
_SLIDERS = {slider.key: slider for slider in SLIDERS}


@dataclass
class Modifier:
    kind: str
    values: dict = field(default_factory=dict)

    def __post_init__(self):
        if self.kind not in MODIFIER_TYPES:
            raise SettingsError(f"Unknown modifier type: {self.kind}")
        self.values = {s.key: _number(s, self.values.get(s.key, s.default)) for s in MODIFIER_TYPES[self.kind].sliders}

    def __getitem__(self, key):
        return self.values[key]

    def set(self, key, value):
        slider = next(s for s in MODIFIER_TYPES[self.kind].sliders if s.key == key)
        self.values[key] = _number(slider, value)

    def copy(self):
        return Modifier(self.kind, dict(self.values))

    def as_kind(self, kind):
        """The same place and shared settings with another type."""
        return Modifier(kind, dict(self.values))


def _number(slider, value):
    try:
        number = float(value)
        if number != number:
            raise ValueError
        return slider.clean(number)
    except (TypeError, ValueError, OverflowError):
        raise SettingsError(f"{slider.label}: not a number") from None


class Artwork:
    """All input of one drawing. The same artwork always gives the same SVG."""

    def __init__(self, values=None, seed=1, modifiers=(), layer_values=None):
        self.values = {t.key: "" for t in TEXTS} | {c.key: c.default for c in CHOICES} | {s.key: s.clean(s.default) for s in SLIDERS}
        self.seed = 1
        self.set("seed", seed)
        for key, value in (values or {}).items():
            self.set(key, value)
        self.modifiers = [m.copy() for m in modifiers][:MAX_MODIFIERS]
        self.layer_values = {}  # Layer number (0…): the settings it has for itself.
        for layer, own in (layer_values or {}).items():
            for key, value in own.items():
                self.set_layer(layer, key, value)

    def __getitem__(self, key):
        return self.values[key]

    def set(self, key, value):
        if key == "seed":
            try:
                self.seed = min(max(int(value), 0), MAX_SEED)
            except (TypeError, ValueError, OverflowError):
                raise SettingsError("Random seed: not a whole number") from None
        elif key in _TEXTS:
            self.values[key] = _TEXTS[key].clean(value)
        elif key in _CHOICES:
            if value not in _CHOICES[key].options:
                raise SettingsError(f"{_CHOICES[key].label}: unknown choice {value}")
            self.values[key] = value
        elif key in _SLIDERS:
            self.values[key] = _number(_SLIDERS[key], value)
        else:
            raise SettingsError(f"Unknown setting: {key}")

    def set_layer(self, layer, key, value):
        """Gives a layer (0…) a value of its own."""
        if key not in LAYER_KEYS or not 0 <= layer < _SLIDERS["layers"].high:
            raise SettingsError(f"Unknown layer setting: {key}")
        value = _number(_SLIDERS[key], value) if key in _SLIDERS else value
        if key in _CHOICES and value not in _CHOICES[key].options:
            raise SettingsError(f"{_CHOICES[key].label}: unknown choice {value}")
        self.layer_values.setdefault(layer, {})[key] = value

    def share(self, layer, key=None):
        """The layer uses the shared value again; without `key`, all of them."""
        own = self.layer_values.get(layer, {})
        own.pop(key, None)
        if key is None or not own:
            self.layer_values.pop(layer, None)

    def layer(self, layer):
        """The artwork as this layer sees it: with the layer's own values."""
        out = self.copy()
        out.values.update(self.layer_values.get(layer, {}))
        out.layer_values = {}
        return out

    def copy(self):
        return Artwork(self.values, self.seed, self.modifiers, self.layer_values)

    def scale(self):
        """(x, y), 1 is the size as it is."""
        x = self["scale_x"] / 100.0
        return x, x if self["scale_linked"] else self["scale_y"] / 100.0

    def place(self, x, y):
        """Where Scale and Move put a point of the page: (x, y)."""
        (width, height), (scale_x, scale_y) = self.page_mm(), self.scale()
        return (width / 2 + (x - width / 2) * scale_x + self["move_x"],
                height / 2 + (y - height / 2) * scale_y + self["move_y"])

    def unplace(self, x, y):
        """The point that place() puts at (x, y)."""
        (width, height), (scale_x, scale_y) = self.page_mm(), self.scale()
        return (width / 2 + (x - self["move_x"] - width / 2) / scale_x,
                height / 2 + (y - self["move_y"] - height / 2) / scale_y)

    def page_mm(self):
        """(width, height)"""
        width, height = PAPER_MM[self["paper"]]
        return (width, height) if self["orientation"] == "Portrait" else (height, width)

    def lines_between(self):
        """Lines between two key lines, within the limit for all lines."""
        most = MAX_LINES // (self["layers"] * self["key_lines"]) - 1
        return min(self["lines_between"], max(most, 0))

    def unused(self):
        """Keys of the sliders that do nothing with the current choices."""
        out = set()
        if self["turbulence"] == 0:
            out |= {"whirl_size", "turbulence_growth"}
        if self["layers"] == 1:
            out |= {"layer_difference", "layer_width"}
        if self["overlap"] == "See-through" or (self["layers"] == 1 and self["key_lines"] == 2):
            out.add("weave")
        if not (self["name"].strip() or self["artist"].strip()):
            out |= {"text_size", "letter_spacing"}
        if self["shape"] != "Smooth":
            out.add("smoothness")
        if self["spacing"] == "Even":
            out.add("spacing_variation")
        if self["ends"] != "Ragged":
            out.add("raggedness")
        if self["ends"] == "To page edge":
            out.add("end_margin" if self["direction"] == "Vertical" else "side_margin")
        return out

    def to_json(self):
        data = {"generator_version": GENERATOR_VERSION, "seed": self.seed, "settings": self.values,
                "modifiers": [{"type": m.kind, **m.values} for m in self.modifiers]}
        if self.layer_values:  # Always in the same order. Layers are counted from 1, as in the window.
            data["layers"] = {str(layer + 1): {key: own[key] for key in LAYER_KEYS if key in own}
                              for layer, own in sorted(self.layer_values.items())}
        return json.dumps(data, separators=(",", ":"), ensure_ascii=True)

    @classmethod
    def from_json(cls, text):
        """(artwork, version of the generator that made it)"""
        try:
            data = json.loads(text)
            version = int(data["generator_version"])
            modifiers = [Modifier(m["type"], {k: v for k, v in m.items() if k != "type"}) for m in data["modifiers"]]
            seed, values = data["seed"], dict(data["settings"])
            layers = {int(layer) - 1: dict(own) for layer, own in data.get("layers", {}).items()}
        except SettingsError:
            raise
        except (KeyError, TypeError, ValueError, AttributeError, RecursionError):
            raise SettingsError("The settings in the file are damaged.") from None
        if version > GENERATOR_VERSION:
            raise SettingsError("The file was made with a newer version of the generator.")
        return cls(values, seed, modifiers, layers), version
