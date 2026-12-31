# Flow line generator

A standalone tool that makes plotter artwork from flowing lines and saves it as an SVG: single pen
lines in mm, ready for Ultra Control or any other pen plotter. It doesn't connect to the robot.

## Start

Double-click `Flow Line Generator.bat`, or run from the project folder:

```powershell
py -3 tools/flow_line_generator/main.py
```

It needs Python 3 with PySide6 and numpy (Ultra Control uses the same). Drop an SVG made with the
tool on the `.bat` file to open it.

## Use

1. Choose a **Preset** at the top (28, by theme: basics, nature, art and technology), or press **Surprise me** for random settings and modifiers (paper,
   line width, name and artist stay; Undo brings the old artwork back).
2. Press **New seed** until you like the drawing, then adjust the dropdowns and sliders on the left.
   Point at a setting to see what it does. A grey slider has no effect with the current choices.
3. Add **modifiers**: double-click the page, or use *Add* and *Scatter* on the right. Drag them, or
   change their settings on the right.
4. Write the **artwork name** and the **artist**. They are drawn with single pen lines, by default at
   the bottom right in capitals; place, font, size and letter spacing can be changed. The name is also
   the SVG's title.
5. **Artwork size and place** makes the artwork larger or smaller (X and Y together or separately)
   and moves it. The name and the artist stay where they are; modifiers follow the artwork.
6. **Save SVG**. Open the same file later to continue: all settings are inside it.

### Layers, fire and smoke

- **Layers** puts up to six artworks on top of each other. *Layer width* makes them narrower, so that
  they swing over each other. Try the preset *Layered folds*.
- **Settings for** (above the settings) chooses whose settings you change: *All layers*, or one layer
  alone. A layer can have its own layout, spacing, lines, shape, width and turbulence; its own values
  have a bold name with a dot. Set one back to the value of all layers and it is shared again, or press
  *Reset layer*. Layer 1 is on top. When one layer goes over the margins, the whole artwork is made
  narrower to fit.
- **Overlap** (Style): *See-through* draws every line. *Over and under* makes the sheets and ribbons
  solid, so that the upper one hides the lines below. *Weave* lets them take turns at the crossings
  (preset *Woven ribbons*).
- **Width shape** makes the artwork, or each ribbon, narrower or wider at the top, middle and bottom.
  *Height variation* lets some start lower. Together they make flames (preset *Fire*).
- **Turbulence** carries the lines along random whirls; *Growth upwards* keeps the bottom calm (preset
  *Smoke*).

With *Live preview* off, the page changes only when you press **Generate**.

| On the page | |
|---|---|
| Mouse wheel / middle button | Zoom / move the page (Ctrl+0: whole page) |
| Double-click | Add a modifier of the type chosen under *Add modifiers* |
| Arrow keys (with Shift) | Move the selected modifier 1 mm (10 mm) |
| Del, Ctrl+D | Delete, duplicate |
| Ctrl+Z, Ctrl+Y | Undo, redo |
| Ctrl+R | Surprise me |
| Ctrl+H | Hide the modifiers |

| Modifier | Effect |
|---|---|
| Pinch / Spread | Pulls lines together / pushes them apart |
| Push | Moves lines one way |
| Fold | Flips the order of the lines, so that they cross |
| Swirl | Turns lines around its centre |
| Wave | Adds ripples |
| Calm | Removes randomness: lines run straight |

Modifiers work in the order of the list, except Calm, which always works first.

## Good to know

- **Same settings, same file.** The same seed, settings and modifiers always give the same SVG, byte
  for byte. If a later version of the tool draws differently, it says so when you open an older file.
- Lines are cut at the edge of the page. The margins hold until modifiers push lines into them.
- With very many lines and modifiers, a simpler drawing is shown while you change something, and
  saving can take a minute or more, longest with *Over and under*.

## For developers

`settings.py` (all settings and their ranges), `exact.py` (random numbers and maths that are the same
on every computer), `generator.py`, `overlap.py`,
`turbulence.py`, `modifiers.py` and `lettering.py` (the drawing), `svg.py` (files), `window.py`,
`page_view.py` and `fields.py` (the window). Tests, from the project folder:

```powershell
py -3 -X utf8 -m unittest discover -s tools/flow_line_generator/tests -t tools
```

`test_known_drawings` fails when the drawing made from the same settings changes. If the change is
wanted, raise `GENERATOR_VERSION` in `settings.py` and update the test's values.
