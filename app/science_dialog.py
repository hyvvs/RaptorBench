"""Read-only proposal picker for the behaviour journal."""
if __package__:
    from . import model_catalog, science_motion
else:
    import model_catalog, science_motion


def choose(root, book, marked, media, preview, executor):
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk

    try:
        data = science_motion.interval(book,marked.segment,marked.start,marked.end)
        choices,detail = science_motion.suggest(book,data)
    except Exception as exc:
        messagebox.showerror("Could not read the interval",str(exc),parent=root)
        return None
    selected = None
    dialog = tk.Toplevel(root)
    dialog.title("Review suggestions")
    dialog.transient(root)
    pane = ttk.Frame(dialog,padding=16)
    pane.pack(fill="both",expand=True)
    ttk.Label(pane,text=f"Sighting {marked.segment}    •    Frames {marked.start}–{marked.end}",
              font=("TkDefaultFont",12,"bold")).pack(anchor="w")
    ttk.Label(pane,wraplength=500,text="Image motion includes movement of the camera. "
              "Check the footage before saving any behaviour.").pack(anchor="w",pady=6)
    results = ttk.Frame(pane)
    results.pack(fill="x")
    note = tk.StringVar(value=detail)
    ttk.Label(pane,textvariable=note,wraplength=500).pack(anchor="w",pady=6)
    actions = ttk.Frame(pane)
    actions.pack(fill="x")

    def use(item):
        nonlocal selected
        if marked.behaviour and not messagebox.askyesno("Replace draft behaviour",
                "Replace the behaviour field and reset observer confidence?",parent=dialog):
            return
        selected = item
        dialog.destroy()

    def show(items):
        for item in items:
            row = ttk.Frame(results,padding=(0,5))
            row.pack(fill="x")
            ttk.Button(row,text="Use draft",command=lambda result=item:use(result)).pack(side="right",padx=5)
            ttk.Label(row,text=item.label,wraplength=365,font=("TkDefaultFont",10,"bold")).pack(anchor="w")
            ttk.Label(row,text=item.evidence,wraplength=365).pack(anchor="w")

    def load():
        path = filedialog.askopenfilename(parent=dialog,title="Choose a trusted behaviour classifier",
                                          filetypes=[("YOLO classification weights","*.pt")])
        if not path or not messagebox.askyesno("Trust behaviour model?",
                "A .pt file can execute code. Do you trust this file and confirm it was "
                "trained to recognise behaviours in bird crops?",parent=dialog):
            return
        try:
            rig = science_motion.review_rig(book,lambda:filedialog.askopenfilename(
                parent=dialog,title="Choose original camera calibration",filetypes=[("Calibration","*.json")]))
        except Exception as exc:
            note.set(str(exc))
            return
        video = media.path

        def infer():
            digest = model_catalog.file_digest(path)
            model,_ = model_catalog.load_models(path)
            if digest!=model_catalog.file_digest(path):
                raise ValueError("The classifier changed. Reopen the original file.")
            original = preview(book,video)
            try:
                return science_motion.classify(data,original.frame_data,rig,model,digest)
            finally:
                original.close()

        def done():
            if not future.done():
                dialog.after(100,done)
                return
            try:
                items,reason = future.result()
                show(items)
                note.set(reason or "Check the model label against the recording.")
            except Exception as exc:
                note.set(f"Classification unavailable. {exc}")
                button.configure(state="normal")

        button.configure(state="disabled")
        note.set("Reviewing crops locally…")
        future = executor.submit(infer)
        dialog.after(100,done)

    show(choices)
    button = ttk.Button(actions,text="Classify behaviour with model…",command=load)
    button.pack(side="left")
    if not media or not data.complete:
        button.configure(state="disabled")
        if not media:
            note.set((detail+" Open the recording to use a behaviour model.").strip())
    ttk.Button(actions,text="Close",command=dialog.destroy).pack(side="right")
    dialog.grab_set()
    root.wait_window(dialog)
    return selected
