"""The main window: settings on the left, the page in the middle, modifiers on the right."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import random

from PySide6.QtCore import QSignalBlocker, QTimer, Qt, Signal
from PySide6.QtGui import QAction, QGuiApplication, QKeySequence
from PySide6.QtWidgets import (QCheckBox, QFileDialog, QFormLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
                               QListWidget, QMainWindow, QMessageBox, QPushButton, QScrollArea, QSplitter, QToolBar, QVBoxLayout,
                               QWidget)

from . import svg
from .fields import QuietCombo, QuietSpin, choice_box, field_for, mark
from .generator import effort, generate
from .lettering import missing
from .modifiers import scatter
from .page_view import PageView
from .presets import KEPT, PRESET_GROUPS, PRESETS, surprise
from .settings import (CHOICES, GENERATOR_VERSION, LAYER_KEYS, MAX_MODIFIERS, MAX_SEED, MODIFIER_TYPES, SLIDERS, TEXTS,
                       Artwork, Modifier, SettingsError)

SETTLE_MS = 300        # The full drawing (and an undo step) comes this long after the last change.
HEAVY = 0.8            # More effort than this: a draft first, and the full drawing in the background.
SCREEN_MM = 1.0        # Closest points on the screen. The saved file has finer ones where needed.
UNDO_STEPS = 200
TEXT_GROUP = "Name and artist"
GROUPS = ("Style", TEXT_GROUP, "Lines", "Shape", "Relation", "Layers", "Width shape", "Turbulence",
          "Artwork size and place", "Page", "Modifiers")
PLACE_KEYS = ("scale_x", "scale_y", "scale_linked", "move_x", "move_y")


class _OutOfDate(Exception):
    """Something changed while the drawing was made."""


class Window(QMainWindow):
    _drawn = Signal(int, object)  # From the background: number of the job, and the drawing or an error.

    def __init__(self):
        super().__init__()
        self.art = PRESETS["Flow sheet"]()
        self.selected = -1
        self.layer = -1  # The layer whose settings are shown; -1: the ones shared by all layers.
        self.path = None
        self.drawing = None
        self.job, self.future = 0, None
        self.worker = ThreadPoolExecutor(1)
        self._drawn.connect(self._show_drawn)
        self.history, self.position = [self.art.to_json()], 0
        self.saved = self.history[0]
        self._draft_timer = QTimer(self, singleShot=True, interval=0, timeout=self._quick_draw)
        self._settle_timer = QTimer(self, singleShot=True, interval=SETTLE_MS, timeout=self._settle)
        self._build_toolbar()
        self.view = PageView()
        self.view.moved.connect(self._handle_moved)
        self.view.picked.connect(self.select)
        self.view.add_at.connect(self.add_modifier)
        self.view.delete_pressed.connect(self.delete_modifier)
        splitter = QSplitter()
        left = QWidget()
        column = QVBoxLayout(left)
        column.setContentsMargins(0, 0, 0, 0)
        column.addLayout(self._build_layer_choice())
        column.addWidget(self._scrolled(self._build_settings()), 1)
        splitter.addWidget(left)
        splitter.addWidget(self.view)
        splitter.addWidget(self._scrolled(self._build_modifiers()))
        splitter.setStretchFactor(1, 1)
        splitter.setCollapsible(1, False)
        splitter.setSizes([300, 800, 300])
        self.setCentralWidget(splitter)
        self.status = QLabel()
        self.statusBar().addPermanentWidget(self.status)
        self.resize(1400, 900)
        self.show_all()
        self.draw()

    # ---- Building

    @staticmethod
    def _scrolled(widget):
        area = QScrollArea()
        area.setWidgetResizable(True)
        area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        area.setMinimumWidth(280)
        area.setWidget(widget)
        return area

    def _build_toolbar(self):
        bar = QToolBar("Main")
        bar.setMovable(False)
        bar.setToolButtonStyle(Qt.ToolButtonTextOnly)
        self.addToolBar(bar)

        def action(text, slot, keys=None, tip=""):
            item = QAction(text, self)
            item.triggered.connect(lambda _checked=False: slot())
            if keys:
                item.setShortcut(QKeySequence(keys))
                tip = f"{tip or text} ({QKeySequence(keys).toString(QKeySequence.NativeText)})"
            item.setToolTip(tip or text)
            bar.addAction(item)
            return item

        self.open_action = action("Open…", self.open, "Ctrl+O", "Open an SVG made with this tool and edit it")
        self.save_action = action("Save SVG", self.save, "Ctrl+S", "Save the SVG with its settings inside")
        self.save_as_action = action("Save as…", self.save_as, "Ctrl+Shift+S")
        bar.addSeparator()
        self.undo_action = action("Undo", self.undo, "Ctrl+Z")
        self.redo_action = action("Redo", self.redo, "Ctrl+Y")
        bar.addSeparator()
        bar.addWidget(QLabel(" Preset "))
        self.preset_box = QuietCombo()
        self.preset_box.setAccessibleName("Preset")
        self.preset_box.addItem("Choose…")
        for group, presets in PRESET_GROUPS.items():
            self.preset_box.addItem(group)  # A heading: can't be chosen.
            self.preset_box.model().item(self.preset_box.count() - 1).setEnabled(False)
            self.preset_box.addItems([*presets])
        self.preset_box.setMaxVisibleItems(self.preset_box.count())
        self.preset_box.setToolTip("Replaces all settings and modifiers, but not the name and the artist. "
                                   "Undo brings them back.")
        self.preset_box.activated.connect(self._preset_chosen)
        bar.addWidget(self.preset_box)
        bar.addSeparator()
        self.surprise_action = action("Surprise me", self.surprise_me, "Ctrl+R", "New random settings, modifiers and "
                                      "seed. Paper, line width, name and artist stay. Undo brings the old artwork back.")
        bar.addSeparator()
        action("Fit page", lambda: self.view.fit(), "Ctrl+0", "Show the whole page")
        self.handles_action = action("Hide modifiers", self._show_handles, "Ctrl+H",
                                     "Hide the handles to see the artwork alone")
        self.handles_action.setCheckable(True)
        duplicate = QAction(self, shortcut=QKeySequence("Ctrl+D"))
        duplicate.triggered.connect(lambda _checked=False: self.copy_modifier())
        self.addAction(duplicate)

    def _build_layer_choice(self):
        """Above the scrolled settings, so that it is always seen whose settings they are."""
        row = QHBoxLayout()
        row.setContentsMargins(9, 9, 9, 0)
        label = QLabel("Settings for")
        self.layer_box = QuietCombo()
        self.layer_box.setAccessibleName("Settings for")
        self.layer_box.activated.connect(lambda index: self.show_layer(index - 1))
        self.reset_layer_button = QPushButton("Reset layer")
        self.reset_layer_button.setToolTip("The layer uses the settings of all layers again")
        self.reset_layer_button.clicked.connect(self.reset_layer)
        for widget in (label, self.layer_box):
            widget.setToolTip("All layers: the settings shared by all layers.\nLayer 1, 2, …: settings of that layer "
                              "alone. Its own values have a bold name with a dot; set one back to the value of all "
                              "layers and it is shared again.\nLayer 1 is on top. Set the number of layers under "
                              "Layers.")
        row.addWidget(label)
        row.addWidget(self.layer_box, 1)
        row.addWidget(self.reset_layer_button)
        return row

    def _build_settings(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        top = QGroupBox("Generate")
        form = QVBoxLayout(top)
        row = QHBoxLayout()
        self.live_box = QCheckBox("Live preview")
        self.live_box.setChecked(True)
        self.live_box.setToolTip("Draw again after every change. Off: only with Generate.")
        self.live_box.toggled.connect(self._live_toggled)
        self.generate_button = QPushButton("Generate")
        self.generate_button.setToolTip("Draw with the settings as they are now")
        self.generate_button.clicked.connect(self.draw)
        row.addWidget(self.live_box, 1)
        row.addWidget(self.generate_button)
        form.addLayout(row)
        row = QHBoxLayout()
        self.seed_spin = QuietSpin()
        self.seed_spin.setRange(0, MAX_SEED)
        self.seed_spin.setKeyboardTracking(False)
        self.seed_spin.setAccessibleName("Random seed")
        self.seed_spin.valueChanged.connect(lambda value: self.set_value("seed", value))
        label = QLabel("Random seed")
        new_seed = QPushButton("New seed")
        new_seed.clicked.connect(lambda: self.seed_spin.setValue(random.randrange(1, 1_000_000)))
        for widget in (label, self.seed_spin, new_seed):
            widget.setToolTip("The same seed and settings always give the same drawing. "
                              "Another seed gives another drawing in the same style.")
        row.addWidget(label)
        row.addWidget(self.seed_spin, 1)
        row.addWidget(new_seed)
        form.addLayout(row)
        layout.addWidget(top)

        self.choice_boxes, self.choice_labels, self.sliders, self.text_fields, groups = {}, {}, {}, {}, {}
        for name in GROUPS:
            box = QGroupBox(name)
            groups[name] = QVBoxLayout(box)
            form = QFormLayout()
            groups[name].addLayout(form)
            layout.addWidget(box)
            for text in TEXTS if name == TEXT_GROUP else ():
                self.text_fields[text.key] = field = QLineEdit()
                field.setMaxLength(text.longest)
                field.setAccessibleName(text.label)
                field.setToolTip(text.help)
                field.textChanged.connect(lambda value, key=text.key: self.set_value(key, value))
                form.addRow(text.label, field)
            for choice in CHOICES:
                if choice.group == name:
                    self.choice_boxes[choice.key] = field = choice_box(choice, self.set_value)
                    self.choice_labels[choice.key] = label = QLabel(choice.label)
                    form.addRow(label, field)
        self.missing_label = QLabel()
        self.missing_label.setWordWrap(True)
        self.missing_label.hide()
        groups[TEXT_GROUP].addWidget(self.missing_label)
        for setting in SLIDERS:
            self.sliders[setting.key] = field = field_for(setting)
            field.changed.connect(self.set_value)
            groups[setting.group].addLayout(field)
        layout.addStretch(1)
        return page

    def _build_modifiers(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        add = QGroupBox("Add modifiers")
        form = QVBoxLayout(add)
        row = QHBoxLayout()
        self.kind_box = QuietCombo()
        self.kind_box.setAccessibleName("Type to add")
        for kind in MODIFIER_TYPES.values():
            self.kind_box.addItem(kind.name)
            self.kind_box.setItemData(self.kind_box.count() - 1, kind.help, Qt.ToolTipRole)
        self.add_button = QPushButton("Add")
        self.add_button.setToolTip("Adds one in the middle of the page. Or double-click the page.")
        self.add_button.clicked.connect(lambda: self.add_modifier())
        row.addWidget(self.kind_box, 1)
        row.addWidget(self.add_button)
        form.addLayout(row)
        row = QHBoxLayout()
        self.scatter_count = QuietSpin()
        self.scatter_count.setRange(1, MAX_MODIFIERS)
        self.scatter_count.setValue(8)
        self.scatter_count.setAccessibleName("Number to scatter")
        self.scatter_kind = QuietCombo()
        self.scatter_kind.setAccessibleName("Type to scatter")
        self.scatter_kind.addItems(["All types", *MODIFIER_TYPES])
        self.scatter_button = QPushButton("Scatter")
        self.scatter_button.setToolTip("Adds this many in places chosen by the random seed")
        self.scatter_button.clicked.connect(self.scatter_modifiers)
        row.addWidget(self.scatter_count)
        row.addWidget(self.scatter_kind, 1)
        row.addWidget(self.scatter_button)
        form.addLayout(row)
        layout.addWidget(add)

        self.list_box = QGroupBox("Modifiers")
        form = QVBoxLayout(self.list_box)
        self.list = QListWidget()
        self.list.setAccessibleName("Modifiers")
        self.list.setMinimumHeight(150)
        self.list.setStyleSheet("QListWidget::item:selected { background: #2f7de1; color: white; }")
        self.list.currentRowChanged.connect(self.select)
        form.addWidget(self.list)
        row = QHBoxLayout()
        self.copy_button = QPushButton("Duplicate")
        self.copy_button.setToolTip("Duplicate the selected modifier (Ctrl+D)")
        self.copy_button.clicked.connect(self.copy_modifier)
        self.delete_button = QPushButton("Delete")
        self.delete_button.setToolTip("Delete the selected modifier (Del on the page)")
        self.delete_button.clicked.connect(self.delete_modifier)
        self.clear_button = QPushButton("Delete all")
        self.clear_button.setToolTip("Delete all modifiers. Undo brings them back.")
        self.clear_button.clicked.connect(self.clear_modifiers)
        for button in (self.copy_button, self.delete_button, self.clear_button):
            row.addWidget(button)
        form.addLayout(row)
        layout.addWidget(self.list_box)

        self.modifier_box = QGroupBox("Selected modifier")
        form = QVBoxLayout(self.modifier_box)
        self.type_box = QuietCombo()
        self.type_box.setAccessibleName("Type")
        self.type_box.addItems(list(MODIFIER_TYPES))
        self.type_box.currentTextChanged.connect(self._type_changed)
        form.addWidget(self.type_box)
        self.modifier_fields, self.modifier_form = {}, form
        layout.addWidget(self.modifier_box)
        layout.addStretch(1)
        return page

    # ---- Showing the artwork's values

    def show_layer(self, layer):
        self.layer = layer
        self.show_all()

    def reset_layer(self):
        self.art.share(self.layer)
        self.show_all()
        self.changed()

    def _shown(self):
        """The artwork as the chosen layer sees it."""
        return self.art if self.layer < 0 else self.art.layer(self.layer)

    def _show_layers(self):
        layers = self.art["layers"] if self.art["layers"] > 1 else 0
        self.layer = min(self.layer, layers - 1)
        names = ["All layers"] + [f"Layer {n + 1}" + (" •" if self.art.layer_values.get(n) else "")
                                  for n in range(layers)]
        with QSignalBlocker(self.layer_box):
            if names != [self.layer_box.itemText(n) for n in range(self.layer_box.count())]:
                self.layer_box.clear()
                self.layer_box.addItems(names)
            self.layer_box.setCurrentIndex(self.layer + 1)
        self.layer_box.setEnabled(layers > 0)
        self.reset_layer_button.setEnabled(bool(self.art.layer_values.get(self.layer)))

    def show_all(self):
        self._show_layers()
        shown = self._shown()
        with QSignalBlocker(self.seed_spin):
            self.seed_spin.setValue(self.art.seed)
        for key, field in self.text_fields.items():
            if field.text() != self.art[key]:
                with QSignalBlocker(field):
                    field.setText(self.art[key])
        for key, box in self.choice_boxes.items():
            with QSignalBlocker(box):
                box.setCurrentText(shown[key])
        for key, field in self.sliders.items():
            field.show_value(shown[key])
        self._show_used()
        self.show_modifiers()

    def _show_used(self):
        self._show_layers()
        unused = self._shown().unused()
        one, own = self.layer >= 0, self.art.layer_values.get(self.layer, {})
        for key, field in self.sliders.items():
            field.set_used(key not in unused and (key != "modifier_strength" or bool(self.art.modifiers))
                           and (not one or key in LAYER_KEYS))
            if key in LAYER_KEYS:
                field.set_own(key in own)
        for key, box in self.choice_boxes.items():
            box.setEnabled(not one or key in LAYER_KEYS)
            mark(self.choice_labels[key], key in own)
        for field in self.text_fields.values():
            field.setEnabled(not one)
        letters = missing(self.art["font"], self.art["name"] + self.art["artist"])
        self.missing_label.setText(f"Not in this font, left out: {letters}")
        self.missing_label.setVisible(bool(letters))

    def show_modifiers(self):
        modifiers = self.art.modifiers
        self.selected = min(self.selected, len(modifiers) - 1)
        names = [f"{n + 1}  {m.kind}" for n, m in enumerate(modifiers)]
        with QSignalBlocker(self.list):
            if names != [self.list.item(n).text() for n in range(self.list.count())]:
                self.list.clear()
                self.list.addItems(names)
            self.list.setCurrentRow(self.selected)
        chosen = self.selected >= 0
        full = len(modifiers) >= MAX_MODIFIERS
        self.list_box.setTitle(f"Modifiers ({len(modifiers)} of {MAX_MODIFIERS})")
        self.copy_button.setEnabled(chosen and not full)
        self.delete_button.setEnabled(chosen)
        self.clear_button.setEnabled(bool(modifiers))
        self.add_button.setEnabled(not full)
        self.scatter_button.setEnabled(not full)
        self.modifier_box.setVisible(chosen)
        if chosen:
            self._show_modifier_fields(modifiers[self.selected])
        self.view.show_modifiers(self.art, self.selected, not self.handles_action.isChecked())
        self._show_used()

    def _show_modifier_fields(self, modifier):
        with QSignalBlocker(self.type_box):
            self.type_box.setCurrentText(modifier.kind)
        self.type_box.setToolTip(MODIFIER_TYPES[modifier.kind].help)
        wanted = MODIFIER_TYPES[modifier.kind].sliders
        if tuple(field.setting for field in self.modifier_fields.values()) != wanted:
            for field in self.modifier_fields.values():
                for widget in field.widgets():
                    widget.hide()
                    widget.deleteLater()
                self.modifier_form.removeItem(field)
                field.deleteLater()
            self.modifier_fields = {}
            for setting in wanted:
                self.modifier_fields[setting.key] = field = field_for(setting)
                field.changed.connect(self.set_modifier_value)
                self.modifier_form.addLayout(field)
        page = dict(zip("xy", self.art.page_mm()))
        for key, field in self.modifier_fields.items():
            if key in page:  # The sliders end at the edge of the page.
                with QSignalBlocker(field.slider), QSignalBlocker(field.spin):
                    field.slider.setMaximum(round(max(page[key], modifier[key]) * field.factor))
                    field.spin.setMaximum(max(page[key], modifier[key]))
            field.show_value(modifier[key])

    # ---- Changing the artwork

    def set_value(self, key, value):
        if self.layer >= 0 and key in LAYER_KEYS:
            self.art.set_layer(self.layer, key, value)
            if self._shown()[key] == self.art[key]:
                self.art.share(self.layer, key)
            self._show_used()
            self.changed()
            return
        self.art.set(key, value)
        if key in PLACE_KEYS:
            if self.art["scale_linked"] and key.startswith("scale"):  # Both sliders show the same.
                scale = self.art["scale_y" if key == "scale_y" else "scale_x"]
                for other in ("scale_x", "scale_y"):
                    self.art.set(other, scale)
                    self.sliders[other].show_value(scale)
            self.show_modifiers()
        elif key in self.choice_boxes:
            if key in ("paper", "orientation"):
                self._keep_on_page()
            self.show_modifiers()
        else:
            self._show_used()
        self.changed()

    def _keep_on_page(self):
        width, height = self.art.page_mm()
        for modifier in self.art.modifiers:
            modifier.set("x", min(modifier["x"], width))
            modifier.set("y", min(modifier["y"], height))

    def select(self, index):
        if index != self.selected:
            self.selected = index
            self.show_modifiers()

    def set_modifier_value(self, key, value):
        if self.selected >= 0:
            self.art.modifiers[self.selected].set(key, value)
            self.show_modifiers()
            self.changed()

    def _handle_moved(self, index, x, y):
        modifier = self.art.modifiers[index]
        modifier.set("x", x)
        modifier.set("y", y)
        self.selected = index
        self.show_modifiers()
        self.changed()

    def _type_changed(self, kind):
        if self.selected >= 0:
            self.art.modifiers[self.selected] = self.art.modifiers[self.selected].as_kind(kind)
            self.show_modifiers()
            self.changed()

    def _add(self, modifier):
        if len(self.art.modifiers) >= MAX_MODIFIERS:
            self.statusBar().showMessage(f"The page already has {MAX_MODIFIERS} modifiers.", 5000)
            return
        self.art.modifiers.append(modifier)
        self.selected = len(self.art.modifiers) - 1
        self.show_modifiers()
        self.changed()

    def add_modifier(self, x=None, y=None):
        width, height = self.art.page_mm()
        self._add(Modifier(self.kind_box.currentText(), {"x": width / 2 if x is None else x,
                                                         "y": height / 2 if y is None else y}))

    def copy_modifier(self):
        if self.selected >= 0:
            modifier = self.art.modifiers[self.selected].copy()
            for key, size in zip("xy", self.art.page_mm()):  # Beside the first one, on the page.
                modifier.set(key, modifier[key] + (10 if modifier[key] + 10 <= size else -10))
            self._add(modifier)

    def delete_modifier(self):
        if self.selected >= 0:
            del self.art.modifiers[self.selected]
            self.show_modifiers()
            self.changed()

    def clear_modifiers(self):
        self.art.modifiers.clear()
        self.show_modifiers()
        self.changed()

    def scatter_modifiers(self):
        kind = self.scatter_kind.currentText()
        scatter(self.art, self.scatter_count.value(), None if kind == "All types" else kind)
        self.selected = -1
        self.show_modifiers()
        self.changed()

    def _preset_chosen(self, index):
        if self.preset_box.itemText(index) in PRESETS:
            art = PRESETS[self.preset_box.itemText(index)]()
            for key in KEPT:
                art.set(key, self.art[key])
            self._replace(art)
            self.preset_box.setCurrentIndex(0)

    def surprise_me(self):
        self._replace(surprise(random.randrange(1, 1_000_000), self.art))

    def _replace(self, art):
        self._remember()
        self.art, self.selected, self.layer = art, -1, -1
        self.show_all()
        self._remember()
        self.draw()

    def _show_handles(self):
        self.show_modifiers()

    # ---- Drawing

    def changed(self):
        if self.live_box.isChecked():
            self._draft_timer.start()
        else:
            self.status.setText("Settings changed: press Generate")
        self._settle_timer.start()
        self._show_title()

    def _live_toggled(self, on):
        if on:
            self.draw()

    def _quick_draw(self):
        if not self.live_box.isChecked():
            return  # Switched off after the change.
        if effort(self.art) <= HEAVY:
            self.draw()
        else:
            self._next_job()  # A full drawing under way is out of date.
            self.view.show_drawing(generate(self.art, draft=True), self.art["line_width"])

    def _settle(self):
        self._remember()
        if self.live_box.isChecked() and effort(self.art) > HEAVY:
            self.draw()

    def draw(self):
        self._draft_timer.stop()
        job = self._next_job()
        if effort(self.art) <= HEAVY:
            self._show_drawn(job, generate(self.art, finest=SCREEN_MM))
            return
        self.status.setText("Drawing…")
        art = self.art.copy()

        def check():
            if job != self.job:
                raise _OutOfDate

        def work():
            try:
                result = generate(art, finest=SCREEN_MM, check=check)
            except _OutOfDate:
                return
            except Exception as error:  # Shown in the window; a lost one would leave "Drawing…" there.
                result = error
            self._drawn.emit(job, result)
        self.future = self.worker.submit(work)

    def _next_job(self):
        self.job += 1
        if self.future is not None:
            self.future.cancel()  # Only when it is still waiting.
        return self.job

    def _show_drawn(self, job, drawing):
        if job != self.job:
            return  # Something changed since.
        if isinstance(drawing, Exception):
            self.status.setText(f"Drawing failed: {drawing}")
            return
        self.drawing = drawing
        self.view.show_drawing(drawing, self.art["line_width"])
        count = len(drawing.lines)
        self.status.setText(f"{count} lines, one pen lift each   |   {drawing.length_mm() / 1000:.1f} m of line   |   "
                            f"{drawing.page[0]:g} × {drawing.page[1]:g} mm")

    # ---- Undo

    def _remember(self):
        self._settle_timer.stop()
        now = self.art.to_json()
        if now != self.history[self.position]:
            self.history = (self.history[:self.position + 1] + [now])[-UNDO_STEPS:]
            self.position = len(self.history) - 1
        self._show_title()

    def _go(self, step):
        self._remember()
        if 0 <= self.position + step < len(self.history):
            self.position += step
            self.art = Artwork.from_json(self.history[self.position])[0]
            self.show_all()
            self.draw()
        self._show_title()

    def undo(self):
        self._go(-1)

    def redo(self):
        self._go(1)

    def _show_title(self):
        now = self.art.to_json()
        name = self.path.name if self.path else "New artwork"
        self.setWindowTitle(f"{name}[*] – Flow line generator")
        self.setWindowModified(now != self.saved)
        pending = now != self.history[self.position]
        self.undo_action.setEnabled(self.position > 0 or pending)
        self.redo_action.setEnabled(self.position < len(self.history) - 1 and not pending)

    # ---- Files

    def open(self):
        if not self._may_leave():
            return
        name, _ = QFileDialog.getOpenFileName(self, "Open artwork", str(self.path or ""), "SVG files (*.svg)")
        if name:
            self.open_file(name)

    def open_file(self, name):
        try:
            art, version = svg.load(name)
        except (OSError, SettingsError) as error:
            QMessageBox.warning(self, "Can't open the file", str(error))
            return False
        self.path = Path(name)
        self.saved = art.to_json()
        self._replace(art)
        if version < GENERATOR_VERSION:
            QMessageBox.information(self, "Older version", "The file was made with an older version of the generator. "
                                    "The drawing may look different now. The file changes only if you save it.")
        return True

    def save(self):
        return self.save_file(self.path) if self.path else self.save_as()

    def save_as(self):
        title = "".join(c for c in self.art["name"] if c.isalnum() or c in " -_").strip()
        start = self.path or Path((title or f"flow_lines_{self.art['paper'].lower()}_{self.art.seed}") + ".svg")
        name, _ = QFileDialog.getSaveFileName(self, "Save SVG", str(start), "SVG files (*.svg)")
        return self.save_file(Path(name)) if name else False

    def save_file(self, path):
        self._remember()
        QGuiApplication.setOverrideCursor(Qt.WaitCursor)  # A very large artwork takes a while.
        try:
            svg.save(path, self.art)
            error = None
        except OSError as problem:
            error = problem
        finally:
            QGuiApplication.restoreOverrideCursor()
        if error is not None:
            QMessageBox.warning(self, "Can't save the file", str(error))
            return False
        self.path = Path(path)
        self.saved = self.art.to_json()
        self.draw()  # With Live preview off, the page shows what was saved.
        self._show_title()
        self.statusBar().showMessage(f"Saved {self.path.name}", 5000)
        return True

    def _may_leave(self):
        """True when nothing would be lost, or the user agrees."""
        if self.art.to_json() == self.saved:
            return True
        answer = QMessageBox.question(self, "Save changes?", "The artwork has changes that aren't saved.",
                                      QMessageBox.Save | QMessageBox.Discard | QMessageBox.Cancel, QMessageBox.Save)
        return self.save() if answer == QMessageBox.Save else answer == QMessageBox.Discard

    def closeEvent(self, event):
        if not self._may_leave():
            event.ignore()
            return
        self._draft_timer.stop()
        self._settle_timer.stop()
        self._next_job()
        self.worker.shutdown(cancel_futures=True)
        event.accept()
