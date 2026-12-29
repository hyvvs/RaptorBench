"""Small Tk panel for a single physical PX4 USB connection."""
from __future__ import annotations

if __package__:
    from . import px4_monitor as px
else:
    import px4_monitor as px


class ControllerPanel:
    def __init__(self, parent):
        import tkinter as tk
        from tkinter import ttk
        self.receiver = None
        self.locked = False
        self.frame = ttk.Frame(parent, padding=(12,5))
        self.frame.columnconfigure(1,weight=1)
        ttk.Label(self.frame,text="PX4 USB  ·  read only",font=("TkDefaultFont",10,"bold")).grid(
            row=0,column=0,padx=(0,12))
        self.port = ttk.Combobox(self.frame, width=17, state="readonly")
        self.port.grid(row=0,column=1,sticky="ew")
        self.scan_button = ttk.Button(self.frame,text="Refresh ports",command=self.refresh)
        self.scan_button.grid(row=0,column=2,padx=6)
        self.link_button = ttk.Button(self.frame,text="Connect PX4",command=self.toggle)
        self.link_button.grid(row=0,column=3)
        self.status = tk.StringVar(value=px.status_text(px.empty("off")))
        ttk.Label(self.frame,textvariable=self.status,wraplength=910,justify="left",
                  foreground="#14564d").grid(row=1,column=0,columnspan=4,sticky="w",pady=(4,0))
        self.refresh()
        self.timer = self.frame.after(150,self.poll)

    def refresh(self):
        if self.receiver is not None or self.locked:
            return
        self.port.set("")
        try:
            available = px.ports()
            self.port.configure(values=available)
            self.status.set("Choose the PX4 port, then Connect PX4. USB power only. Leave propulsion disconnected."
                            if available else "No serial ports detected. Connect a PX4 board, then refresh. Camera works independently.")
        except ImportError:
            self.status.set("USB support is optional. Install requirements-px4.txt and restart to enable it.")
        except Exception as exc:
            self.status.set(f"Cannot list ports ({type(exc).__name__}). Check OS permissions.")
        self.set_locked(False)

    def set_locked(self,active):
        self.locked=active
        disabled=active or self.receiver is not None
        self.port.configure(state="disabled" if disabled else "readonly")
        self.scan_button.configure(state="disabled" if disabled else "normal")
        self.link_button.configure(state="disabled" if active and not self.receiver else "normal",
                                   text="Disconnect" if self.receiver else "Connect PX4")

    def toggle(self):
        if self.receiver:
            self.receiver.close()
            self.receiver = None
            self.status.set("PX4 disconnected. Additional frames will contain no aircraft readings.")
        elif not self.locked:
            try:
                self.receiver = px.Receiver(self.port.get())
            except ImportError:
                self.status.set("Install requirements-px4.txt and restart to enable USB support.")
            except (OSError,ValueError) as exc:
                self.status.set(str(exc))
        self.set_locked(self.locked)

    def poll(self):
        if self.receiver:
            self.status.set(px.status_text(self.receiver.snapshot(),self.receiver.problem))
        self.timer=self.frame.after(150,self.poll)

    def close(self):
        # The parent has already destroyed all Tk callbacks when the main loop exits.
        if self.receiver:
            self.receiver.close()
            self.receiver=None
