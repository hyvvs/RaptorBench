"""Start the desktop application. Loading this file never opens a device."""
from pathlib import Path
import runpy
import sys

def main():
    app = Path(__file__).resolve().parent / "app"
    if not (app / "home.py").is_file():
        raise FileNotFoundError("Extract the entire ZIP and leave the app folder beside this launcher.")
    if sys.version_info < (3,10):
        raise RuntimeError("Use Python 3.10 or later with Tk.")
    sys.path.insert(0,str(app))
    runpy.run_path(str(app/"home.py"),run_name="__main__")

if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        try:
            from tkinter import messagebox
            messagebox.showerror("Could not open Raptor Bench",str(exc))
        except Exception:
            raise exc
