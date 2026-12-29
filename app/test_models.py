"""Model import, persistent choices, and dropdown events without a GPU or a screen."""
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

if __package__:
    from . import model_catalog as catalog, model_picker as ui, start
else:
    import model_catalog as catalog, model_picker as ui, start


class Combo:
    """A read-only menu with the small subset of ttk operations used here."""
    def __init__(self):
        self.values = []
        self.text = ""
        self.state = ""

    def configure(self, **kw):
        vars(self).update(kw)

    def set(self, text):
        self.text = text

    def get(self):
        return self.text

    def current(self, idx=None):
        if idx is not None:
            self.text = self.values[idx]
        return self.values.index(self.text) if self.text in self.values else -1


class Models(unittest.TestCase):
    def setUp(self):
        t = TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.root = Path(t.name).resolve()
        self.catalog = catalog.Catalog(self.root / "catalog")
        self.path = self.root / "best.pt"
        self.path.write_bytes(b"synthetic stand-in")
        self.names = {0: "person", 1: "bird", 5: "Aquila chrysaetos", 12: "red_kite", 21: "car"}
        self.model = SimpleNamespace(task="detect", names=self.names)

    def inspect(self):
        with patch.object(catalog, "load_models", return_value=(self.model, None)):
            return catalog.inspect_model(self.path)

    def picker(self, optional=False):
        p = ui.ModelPicker.__new__(ui.ModelPicker)
        p.catalog, p.model, p.bird = self.catalog, Combo(), Combo()
        p.add, p.edit, p.on_busy = Mock(), Mock(), Mock()
        p.optional, p.enabled, p.loading = optional, True, False
        p.entries, p.entry = [], None
        p.refresh()
        return p

    def test_detects_labels_and_original_class_numbers(self):
        m = self.inspect()
        self.assertEqual(m.labels, self.names)
        self.assertEqual(set(m.birds), set(self.names))
        with self.assertRaises(ValueError):
            m.approved([999])
        entry = m.approved([12, 1, 5])
        self.assertEqual(entry.birds, (5, 1, 12))
        self.assertEqual(ui.display_labels(entry), ["Aquila chrysaetos", "bird", "red_kite"])
        choice = entry.select(12)
        self.assertEqual(catalog.resolve_label(self.model, choice), 12)
        self.assertEqual(catalog.Selection.from_dict(choice.to_dict()), choice)

    def test_general_model_and_kite_species(self):
        self.model.names = {0: "person", 14: "bird", 33: "kite", 55: "apple"}
        m = self.inspect()
        self.assertEqual(m.labels, self.model.names)
        self.assertEqual(catalog.resolve_label(self.model, m.select(33)), 33)
        subset = m.approved([14])
        self.assertEqual(ui.display_labels(subset), ["bird"])
        with self.assertRaises(ValueError):
            subset.select(33)
        self.model.names = ["kite", "bird", "Aigle royal"]
        self.assertEqual(self.inspect().labels[0], "kite")

    def test_segmenter_and_duplicate_names(self):
        self.model.task = "segment"
        self.model.names = {"12": "red kite", "1": "red kite"}
        entry = self.inspect().approved([12, 1])
        self.assertEqual(set(ui.display_labels(entry)), {"red kite  (class 12)", "red kite  (class 1)"})
        self.assertEqual(entry.select(1).task, "segment")

    def test_unusable_labels_and_types_are_rejected(self):
        for names in (None, {}, [""], [42], ["  "], {"x":"bird"},
                      {1: "owl", "1": "hawk"}, {-1:"eagle"}, ["owl\nignored"]):
            with self.subTest(names=names), self.assertRaises(ValueError):
                self.model.names = names
                self.inspect()
        self.model.names = ["hawk"]
        for task in ("classify", "pose", None):
            self.model.task = task
            with self.assertRaises(ValueError):
                self.inspect()

    def test_moved_changed_and_untrusted_inputs(self):
        item = self.inspect().approved([1]).select(1)
        catalog.verify_file(item)
        self.path.write_bytes(b"different")
        with self.assertRaisesRegex(ValueError, "changed"):
            catalog.verify_file(item)
        self.path.unlink()
        with self.assertRaisesRegex(ValueError, "Cannot open"):
            catalog.verify_file(item)
        with patch.object(catalog, "load_models") as loader:
            with self.assertRaises(ValueError):
                catalog.inspect_model(self.path)
            loader.assert_not_called()

    def test_persistence_aliases_no_automatic_model_load_or_deletion(self):
        entry = replace(self.inspect().approved([12, 5]), nickname="Europe • Spring")
        self.catalog.save(entry)
        other = self.root / "other" / "best.pt"
        other.parent.mkdir()
        other.write_bytes(self.path.read_bytes())
        self.catalog.save(replace(entry, path=other))
        (self.catalog.folder / "damaged.json").write_text("not JSON")
        with patch.object(catalog, "load_models") as loader:
            restored = catalog.Catalog(self.catalog.folder).entries()
            self.assertIn(entry, restored)
            self.assertEqual(len(set(ui.display_models(restored))), 2)
            self.catalog.remove(entry)
            self.assertTrue(self.path.is_file())
            self.assertEqual([x.path for x in self.catalog.entries()], [other])
            loader.assert_not_called()

    def test_switch_models_rebuilds_bird_menu_and_never_reuses_previous_id(self):
        first = replace(self.inspect().approved([5,12]), nickname="A")
        other = self.root / "hawk.pt"
        other.write_bytes(b"other")
        second = catalog.Model(other, catalog.file_digest(other), "segment",
                               {5:"hawk", 21:"osprey"}, nickname="B").approved([5, 21])
        self.catalog.save(first)
        self.catalog.save(second)
        p = self.picker()
        with self.assertRaises(ValueError):
            p.selection()
        p.model.current(1)
        p._change()
        p.bird.current(0)
        self.assertEqual(p.selection(), first.select(5))
        p.model.current(2)
        p._change()
        self.assertEqual(p.bird.values, ["hawk", "osprey"])
        with self.assertRaises(ValueError):
            p.selection()
        p.bird.current(0)
        self.assertEqual(p.selection(), second.select(5))
        p.set_enabled(False)
        self.assertEqual((p.model.state, p.bird.state), ("disabled", "disabled"))
        p.set_enabled(True)
        self.assertEqual((p.model.state, p.bird.state), ("readonly", "readonly"))

    def test_preview_profile_and_changes_in_another_window(self):
        p = self.picker(optional=True)
        self.assertIsNone(p.selection())
        entry = replace(self.inspect().approved([12, 5]), nickname="Birds")
        self.catalog.save(entry)
        chosen = entry.select(12)
        p.restore(entry.path, chosen)
        self.assertEqual(p.selection(), chosen)
        self.catalog.save(entry.approved([5]))
        with self.assertRaisesRegex(ValueError, "list changed"):
            p.selection()
        with self.assertRaisesRegex(ValueError, "saved bird"):
            p.restore(entry.path, chosen)
        p.restore(entry.path, None)
        self.assertEqual(p.selection(), entry.select(5))
        p.restore(None, None)
        self.assertIsNone(p.selection())

    def add_directly(self, p):
        p.after = lambda _, f: f()
        with patch.object(ui.filedialog, "askopenfilename", return_value=str(self.path)), \
                patch.object(ui.messagebox, "askokcancel", return_value=True) as trust, \
                patch.object(ui, "edit_labels") as editor, \
                patch.object(ui, "Thread", side_effect=lambda target: SimpleNamespace(start=target)), \
                patch.object(catalog, "load_models", return_value=(self.model, None)):
            p._add()
            trust.assert_called_once()
            editor.assert_not_called()

    def test_new_import_lists_exact_labels_without_species_prompt(self):
        p = self.picker()
        self.model.names = {0:"class0", 25:"Milvus_milvus", 17:"Aigle royal",
                            39:"Águila_real", 40:"鹰", 80:"red_kite", 81:"red kite"}
        self.add_directly(p)
        self.assertEqual(p.model.get(), "best.pt")
        self.assertEqual(set(p.bird.values), set(self.model.names.values()))
        with self.assertRaisesRegex(ValueError, "Choose a bird"):
            p.selection()
        for i, label in self.model.names.items():
            p.bird.current(p.bird.values.index(label))
            self.assertEqual(p.selection().label, label)
            self.assertEqual(catalog.resolve_label(self.model, p.selection()), i)
        self.assertEqual([c.args[0] for c in p.on_busy.call_args_list], [True, False])

    def test_optional_biologist_list_remembers_and_restores_original_ids(self):
        p = self.picker(optional=True)
        self.add_directly(p)
        with patch.object(ui, "edit_labels", return_value=replace(p.entry.approved([5]),
                                                                  nickname="Spring")):
            p._edit()
        self.assertEqual(p.model.get(), "Spring")
        self.assertEqual(p.selection().class_id, 5)
        self.assertEqual(p.bird.values, ["Aquila chrysaetos"])
        q = self.picker()
        q.restore(self.path, None)
        self.assertEqual(q.selection(), p.selection())
        self.add_directly(q)
        self.assertEqual(q.bird.values, ["Aquila chrysaetos"])
        with patch.object(ui, "edit_labels", return_value=q.entry.approved(q.entry.labels)):
            q._edit()
        self.assertEqual(set(q.bird.values), set(self.names.values()))
        self.assertEqual(q.selection().class_id, 5)
        with patch.object(ui, "edit_labels", return_value=False):
            q._edit()
        self.assertEqual(self.catalog.entries(), [])
        self.assertTrue(self.path.exists())

    def test_new_weights_at_same_path_clear_previous_shortlist(self):
        p = self.picker()
        self.add_directly(p)
        with patch.object(ui, "edit_labels", return_value=p.entry.approved([5])):
            p._edit()
        self.path.write_bytes(b"second training run")
        self.model.names = {5:"Strix_aluco", 17:"Tyto_alba"}
        self.add_directly(p)
        self.assertEqual(p.bird.values, ["Strix_aluco", "Tyto_alba"])
        with self.assertRaisesRegex(ValueError, "Choose a bird"):
            p.selection()

    def test_single_native_label_needs_no_click_to_confirm(self):
        self.model.names = {3: "Aquila_chrysaetos"}
        p = self.picker()
        self.add_directly(p)
        self.assertEqual(p.selection().class_id, 3)
        self.assertEqual(p.selection().label, "Aquila_chrysaetos")

    def test_native_duplicate_name_cannot_collide_with_class_suffix(self):
        self.model.names = {0:"Hawk", 1:"Hawk", 2:"Hawk  (class 1)", 4:"Choose a bird"}
        p = self.picker()
        self.add_directly(p)
        self.assertEqual(len(set(p.bird.values)), 4)
        self.assertEqual(p.bird.current(), -1)
        for index, class_id in enumerate(p.entry.birds):
            p.bird.current(index)
            self.assertEqual(p.selection().class_id, class_id)
            self.assertEqual(p.selection().label, self.model.names[class_id])

    def test_inspection_requires_trust_confirmation(self):
        p = self.picker()
        with patch.object(ui.filedialog, "askopenfilename", return_value=str(self.path)), \
                patch.object(ui.messagebox, "askokcancel", return_value=False), \
                patch.object(ui, "inspect_model") as inspect:
            p._add()
            inspect.assert_not_called()
            self.assertFalse(p.loading)

    def test_review_form_forwards_exact_selection(self):
        src = self.root / "clip.mp4"
        src.touch()
        choice = self.inspect().approved([12]).select(12)
        fields = {"recording": str(src), "classifier": ""}
        args = start.prepare("review", fields, False, str(self.root), choice)
        self.assertEqual(args["detector"], choice.path)
        self.assertEqual(args["selection"], choice)
        self.assertIsNone(args["classifier"])
        with self.assertRaises(ValueError):
            start.prepare("review", fields, False, str(self.root))
        board = start.prepare("board", {"distance":"1,5", "frames":"10"}, True, str(self.root))
        self.assertEqual(board["target_m"], 1.5)
        self.assertNotIn("selection", board)


if __name__ == "__main__":
    unittest.main()
