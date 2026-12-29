"""One model and bird picker shared by the camera and recording windows."""
from collections import Counter
from dataclasses import replace
from pathlib import Path
from queue import Empty, SimpleQueue
from threading import Thread
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

if __package__:
    from .model_catalog import Catalog, inspect_model
else:
    from model_catalog import Catalog, inspect_model


def display_labels(entry):
    """Keep model names verbatim. Disambiguate repeated names by their true IDs."""
    names = [entry.labels[i] for i in entry.birds]
    counts = Counter(names)
    shown = [f"{name}  (class {i})" if counts[name] > 1 or name == "Choose a bird" else name
             for i, name in zip(entry.birds, names)]
    if len(set(shown)) != len(shown):
        # A custom label can itself contain a "(class …)" suffix.
        return [f"{i} · {name}" for i, name in zip(entry.birds, names)]
    return shown


def display_models(entries):
    counts = Counter(e.title.casefold() for e in entries)
    names = [e.title if counts[e.title.casefold()] == 1
             else f"{e.title}  ·  {e.path.parent.name}" for e in entries]
    if len(set(names)) != len(names) or set(names) & {"Choose a model", "Preview only"}:
        names = [f"{i + 1}. {name}" for i, name in enumerate(names)]
    return names


def edit_labels(parent, entry):
    """Let the biologist optionally limit the list without changing the model."""
    dialog = tk.Toplevel(parent)
    dialog.title("Edit labels shown in the Bird menu")
    dialog.transient(parent.winfo_toplevel())
    dialog.resizable(True, True)
    body = ttk.Frame(dialog, padding=16)
    body.pack(fill="both", expand=True)
    body.columnconfigure(0, weight=1)
    body.rowconfigure(5, weight=1)
    task = "Detection" if entry.task == "detect" else "Instance segmentation"
    ttk.Label(body, text=f"{task}    ·    {len(entry.labels)} labels found",
              font=("TkDefaultFont", 12, "bold")).grid(row=0, column=0, sticky="w")
    ttk.Label(body, text=str(entry.path), wraplength=445, foreground="#526966").grid(
        row=1, column=0, sticky="w", pady=(3, 10))
    ttk.Label(body, text="Name to show in the Model menu").grid(row=2, column=0, sticky="w")
    title = tk.StringVar(value=entry.title)
    ttk.Entry(body, textvariable=title).grid(row=3, column=0, sticky="ew", pady=(3, 9))
    ttk.Label(body, wraplength=440, justify="left",
              text="Highlighted labels appear in the Bird menu. Click a name to show or hide it. "
                   "Select all restores the full list from the model.").grid(
                       row=4, column=0, sticky="w", pady=(0, 6))

    candidates = entry.labels
    ids = sorted(candidates, key=lambda i: (candidates[i].casefold(), i))
    area = ttk.Frame(body)
    area.grid(row=5, column=0, sticky="nsew")
    scroll = ttk.Scrollbar(area)
    scroll.pack(side="right", fill="y")
    items = tk.Listbox(area, height=min(10, max(3, len(ids))), width=48, selectmode=tk.MULTIPLE,
                       selectbackground="#04695d", selectforeground="white", exportselection=False,
                       yscrollcommand=scroll.set)
    items.pack(side="left", fill="both", expand=True)
    scroll.configure(command=items.yview)
    visible = set(entry.birds)
    for position, i in enumerate(ids):
        items.insert("end", f"  {i}    ·    {candidates[i]}")
        if i in visible:
            items.selection_set(position)
    row = ttk.Frame(body)
    row.grid(row=6, column=0, sticky="ew", pady=(5, 12))
    count = tk.StringVar()

    def update(_=None):
        count.set(f"{len(items.curselection())} selected")

    def mark(all_labels):
        action = items.selection_set if all_labels else items.selection_clear
        action(0, "end")
        update()

    ttk.Button(row, text="Select all", command=lambda: mark(True)).pack(side="left")
    ttk.Button(row, text="Clear", command=lambda: mark(False)).pack(side="left", padx=5)
    ttk.Label(row, textvariable=count).pack(side="right")
    items.bind("<<ListboxSelect>>", update)
    update()
    result = None

    def save():
        nonlocal result
        try:
            if not title.get().strip() or len(title.get().strip()) > 256:
                raise ValueError("Give this model a short name.")
            chosen = entry.approved(ids[p] for p in items.curselection())
            result = replace(chosen, nickname=title.get().strip())
        except ValueError as exc:
            messagebox.showwarning("Check labels", str(exc), parent=dialog)
            return
        dialog.destroy()

    def forget():
        nonlocal result
        if messagebox.askyesno("Remove from list?", "The model file stays on this computer.",
                               parent=dialog):
            result = False
            dialog.destroy()

    actions = ttk.Frame(body)
    actions.grid(row=7, column=0, sticky="ew")
    ttk.Button(actions, text="Remove from list", command=forget).pack(side="left")
    ttk.Button(actions, text="Save model", command=save).pack(side="right")
    ttk.Button(actions, text="Cancel", command=dialog.destroy).pack(side="right", padx=5)
    dialog.bind("<Escape>", lambda _: dialog.destroy())
    dialog.wait_visibility()
    dialog.grab_set()
    parent.wait_window(dialog)
    return result


class ModelPicker(ttk.Frame):
    """Refresh local metadata when the menu opens. Never load a model on startup."""
    def __init__(self, parent, on_busy, optional=False, catalog=None):
        super().__init__(parent)
        self.catalog = catalog or Catalog()
        self.optional = optional
        self.on_busy = on_busy
        self.entries = []
        self.entry = None
        self.enabled = True
        self.loading = False
        self.columnconfigure(1, weight=1)
        self.model = ttk.Combobox(self, state="readonly", width=19, postcommand=self.refresh)
        self.bird = ttk.Combobox(self, state="disabled", width=19)
        for i, (name, combo) in enumerate((("Model", self.model), ("Bird", self.bird))):
            ttk.Label(self, text=name).grid(row=i, column=0, sticky="w", padx=(0, 10))
            combo.grid(row=i, column=1, sticky="ew", pady=4)
        self.model.bind("<<ComboboxSelected>>", self._change)
        buttons = ttk.Frame(self)
        buttons.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(2, 4))
        self.add = ttk.Button(buttons, text="Add model…", command=self._add)
        self.edit = ttk.Button(buttons, text="Edit labels…", command=self._edit)
        self.add.pack(side="left")
        self.edit.pack(side="left", padx=(6, 0))
        self.refresh()

    def set_enabled(self, enabled):
        self.enabled = enabled
        active = enabled and not self.loading
        self.model.configure(state="readonly" if active else "disabled")
        self.add.configure(state="normal" if active else "disabled")
        self.edit.configure(state="normal" if active and self.entry else "disabled")
        self.bird.configure(state="readonly" if active and self.entry else "disabled")

    def refresh(self):
        new = self.catalog.entries()
        if self.entries == new and self.model.get():
            return
        old = self.entry
        current = self.bird.current()
        self.entries = new
        prompt = "Preview only" if self.optional else "Choose a model"
        self.model.configure(values=[prompt] + display_models(new))
        if old is not None and old in new:
            self._show(old, old.birds[current] if current >= 0 else None)
        else:
            self._show(None)

    def _show(self, entry, class_id=None):
        self.entry = entry
        self.model.current(self.entries.index(entry) + 1 if entry else 0)
        self.bird.configure(values=display_labels(entry) if entry else [])
        self.bird.set("Choose a bird" if entry else "")
        if entry and (class_id is not None or len(entry.birds) == 1):
            self.bird.current(entry.birds.index(class_id) if class_id is not None else 0)
        self.set_enabled(self.enabled)

    def _change(self, _=None):
        index = self.model.current()
        self._show(self.entries[index - 1] if index > 0 else None)

    def selection(self):
        if self.loading:
            raise ValueError("Wait for the model to finish loading.")
        if self.entry is None:
            if self.optional:
                return None
            raise ValueError("Choose a model or use Add model to load a trusted .pt file.")
        index = self.bird.current()
        if index < 0:
            raise ValueError("Choose a bird to track from the Bird menu.")
        if self.entry not in self.catalog.entries():
            self.refresh()
            raise ValueError("The model list changed. Select the model and bird again.")
        return self.entry.select(self.entry.birds[index])

    def restore(self, path, selection):
        self.refresh()
        if path is None and selection is None:
            self._show(None)
            return
        entry = next((e for e in self.entries if e.path == path), None)
        if entry is None:
            raise ValueError("First add this setup’s trusted model with Add model, then reopen the setup.")
        if selection is None:
            self._show(entry)
            return
        if selection.class_id not in entry.birds or entry.select(selection.class_id) != selection:
            raise ValueError("The saved bird or model changed. Check the model and choose again.")
        self._show(entry, selection.class_id)

    def _edit(self):
        if not self.entry:
            return
        entry = self.entry
        result = edit_labels(self, entry)
        if result is not None:
            self._save(entry, result)

    def _save(self, entry, result):
        try:
            if result is False:
                self.catalog.remove(entry)
                self.refresh()
                return
            index = self.bird.current()
            previous = None
            if self.entry == entry and index >= 0 and entry.birds[index] in result.birds:
                previous = entry.select(entry.birds[index])
            self.catalog.save(result)
            self.restore(result.path, previous)
        except (ValueError, OSError) as exc:
            messagebox.showerror("Could not save your model list", str(exc), parent=self)

    def _add(self):
        path = filedialog.askopenfilename(parent=self, title="Add a trusted bird model",
                                          filetypes=[("Ultralytics model", "*.pt")])
        if not path or not messagebox.askokcancel(
                "Load this trusted model?",
                f"{path}\n\nModel files can run code. Only continue if you trust the source.",
                parent=self):
            return
        self.loading = True
        self.add.configure(text="Reading labels…")
        self.set_enabled(self.enabled)
        self.on_busy(True)
        events = SimpleQueue()

        def read():
            try:
                events.put((inspect_model(Path(path)), ""))
            except ImportError as exc:
                events.put((None, f"Missing software ({exc.name or 'dependency'}). "
                                  "Check the installation instructions in README.md."))
            except Exception as exc:
                events.put((None, str(exc) or "Could not read the model."))

        def poll():
            try:
                entry, error = events.get_nowait()
            except Empty:
                self.after(80, poll)
                return
            try:
                if entry is None:
                    messagebox.showerror("Could not add model", error, parent=self)
                else:
                    existing = next((e for e in self.entries if e.path == entry.path), None)
                    if existing and (existing.digest, existing.task, existing.labels) == (
                            entry.digest, entry.task, entry.labels):
                        # Re-adding unchanged weights preserves any deliberate shortlist.
                        entry = existing
                    self._save(entry, entry)
            finally:
                self.loading = False
                self.add.configure(text="Add model…")
                self.on_busy(False)
                self.set_enabled(self.enabled)

        Thread(target=read).start()
        self.after(80, poll)
