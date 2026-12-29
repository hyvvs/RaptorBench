"""Read-only local prerequisites for the integrated survey.

No device opens, ROS nodes, model deserialization, bridge execution or commands.
Report package discovery separately from operator and aircraft verification.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import os
from pathlib import Path
import platform
import shutil
import socket
import stat
import sys


PACKAGES = ("rclcpp", "rclpy", "px4_msgs", "px4_ros2_cpp", "raptor_px4", "livox_ros_driver2")
MODULES = ("tkinter", "cv2", "numpy", "PIL", "serial", "pymavlink", "shapely", "torch",
           "ultralytics", "lap", "rclpy", "livox_ros_driver2")
SCOPE = ("Local software and file checks only. The report cannot confirm sensor data, "
         "controller settings, runtime performance or flight readiness.")


def _module(name):
    try:
        return importlib.util.find_spec(name) is not None
    except (ImportError, ValueError, OSError):
        return False


def _prefix(package):
    for item in os.environ.get("AMENT_PREFIX_PATH","").split(os.pathsep):
        if item and Path(item).is_absolute():
            prefix = Path(item)
            marker = prefix/"share/ament_index/resource_index/packages"/package
            if marker.is_file():
                return prefix
    return None


def _bridge(path):
    if path is None or not path.is_file() or not os.access(path, os.X_OK|os.R_OK):
        return False
    # Inspect the ELF identity without running a user-selected executable.
    try:
        with path.open("rb") as stream:
            header = stream.read(20)
    except OSError:
        return False
    machine = {"x86_64":62,"amd64":62,"aarch64":183,"arm64":183}.get(platform.machine().lower())
    return (machine is not None and len(header)==20 and header[:6]==b"\x7fELF\x02\x01"
            and int.from_bytes(header[16:18],"little") in (2,3)
            and int.from_bytes(header[18:20],"little")==machine)


def _device(path):
    try:
        return stat.S_ISCHR(path.stat().st_mode) and os.access(path,os.R_OK|os.W_OK)
    except OSError:
        return False


def _station(path):
    if __package__:
        from . import station_preset,model_catalog,field_area,field_plan,runway_plan,calibrate_pair
    else:
        import station_preset,model_catalog,field_area,field_plan,runway_plan,calibrate_pair
    if not Path(path).is_file():
        raise ValueError("Station missing.")
    saved = station_preset.load(path)
    if not saved.bird.path.is_file():
        raise ValueError("Model missing.")
    model_catalog.verify_file(saved.bird)
    calibrate_pair.load_rig(saved.camera.calibration)
    plan = saved.settings["fence"]
    area = field_area.load_area(plan)
    if saved.field is not None:
        field_plan.load(plan,area,saved.limits,saved.field)
    if saved.runway is not None:
        runway_plan.load(plan,area,saved.limits,saved.runway)
    return saved


def report(station=None):
    rows = []

    def add(name,good,fix,*,optional=False,ok="Found"):
        state = "pass" if good else ("review" if optional else "missing")
        rows.append(dict(name=name,status=state,detail=ok if good else fix))

    add("Linux sockets",sys.platform.startswith("linux") and hasattr(socket,"SOCK_SEQPACKET")
        and hasattr(socket,"AF_UNIX"),"Use a Linux companion computer.")
    add("Python",sys.version_info >= (3,10),"Use Python 3.10 or later.",ok=platform.python_version())
    add("Desktop display",os.environ.get("DISPLAY"),"Check your graphical session and Tk display.",
        optional=True,ok="DISPLAY set")
    add("ROS 2 Humble",os.environ.get("ROS_DISTRO")=="humble" and os.environ.get("ROS_VERSION")=="2",
        "Source the ROS 2 Humble environment.")
    for tool in ("ros2","MicroXRCEAgent","git","cmake","c++","rosdep","colcon"):
        fix = ("Check the local or remote DDS agent." if tool=="MicroXRCEAgent" else
               "Source the ROS setup." if tool=="ros2" else "Needed when building on this host.")
        add(tool,shutil.which(tool),fix,optional=tool!="ros2")
    for name in MODULES:
        if name in ("rclpy","livox_ros_driver2"):
            fix = "Source ROS and Livox overlays in this Python environment."
        elif name=="tkinter":
            fix = "Install Tk for this Python interpreter."
        else:
            fix = "Check app/requirements.txt and the companion's Python environment."
        add("Python · "+name,_module(name),fix,ok="Discoverable")
    prefixes = {name:_prefix(name) for name in PACKAGES}
    for name,prefix in prefixes.items():
        add("ROS · "+name,prefix,"Install or source the matching overlay.",ok="Indexed")
    prefix = prefixes["raptor_px4"]
    binary = prefix/"lib/raptor_px4/raptor_px4_bridge" if prefix else None
    add("Installed PX4 bridge",_bridge(binary),"Build and source the bridge for x86-64 or ARM64.",
        ok="Executable ELF header matches this host")
    if station:
        try:
            preset = _station(station)
        except Exception as exc:
            # Avoid exposing private site names, paths, coordinates or user labels.
            add("Station files",False,"Review the saved station, dependencies, file hashes, calibration and site plan "
                f"({type(exc).__name__}).")
        else:
            add("Station files",True,"",ok="Profile, fingerprints, calibration and local plan read")
            selected = Path(preset.settings["bridge"])
            add("Station bridge",_bridge(selected) and binary is not None and
                selected.resolve()==binary.resolve(),"Select the installed bridge from the active ROS overlay.",
                ok="Matches installed bridge")
            results = Path(preset.settings["output"])
            usable = results.is_dir() and os.access(results,os.W_OK|os.X_OK)
            try:
                free = shutil.disk_usage(results).free if usable else 0
            except OSError:
                free = 0
            add("Recording directory",usable and free>0,"Check recording directory permissions and free space.",
                ok=f"{free/2**30:.2f} GiB free. Check expected duration separately.")
            for key,device in (("MAVLink port",Path(preset.settings["port"])),
                               ("Camera node",Path(f"/dev/video{preset.camera.source}"))):
                add(key,_device(device),"Check the connected device and read/write permissions.",
                    ok="Character device accessible")
    else:
        add("Station files",False,"Choose a saved station to check files, storage and device access.",optional=True)
    return dict(format="RaptorBench/deployment-v1",scope=SCOPE,
                missing=sum(c["status"]=="missing" for c in rows),
                review=sum(c["status"]=="review" for c in rows),checks=rows)


def summary(result):
    headline = f'{result["missing"]} missing   ·   {result["review"]} to review'
    lines = [headline,SCOPE,""]
    for state in ("missing","review","pass"):
        lines.extend(f'{state.upper():7}  {row["name"]}   {row["detail"]}' for row in result["checks"]
                     if row["status"]==state)
    return "\n".join(lines)


def desktop(initial=None):
    import tkinter as tk
    from tkinter import filedialog,scrolledtext,ttk
    from concurrent.futures import ThreadPoolExecutor
    root = tk.Tk()
    root.title("Raptor Bench · Installation check")
    root.geometry("880x620")
    bar = ttk.Frame(root,padding=10)
    bar.pack(fill="x")
    output = scrolledtext.ScrolledText(root,wrap="word",padx=12,pady=8,state="disabled")
    output.pack(expand=True,fill="both")

    def show(message):
        output.configure(state="normal")
        output.delete("1.0","end")
        output.insert("1.0",message)
        output.configure(state="disabled")

    def refresh(path):
        host.configure(state="disabled")
        choose.configure(state="disabled")
        show("Reading local software and file information…")
        result = pool.submit(report,path)

        def finish():
            if not result.done():
                root.after(100,finish)
                return
            try:
                show(summary(result.result()))
            except Exception as exc:
                show(f"Unable to check this installation. {exc}")
            host.configure(state="normal")
            choose.configure(state="normal")

        root.after(100,finish)

    def select():
        path = filedialog.askopenfilename(title="Open a trusted local station",filetypes=[("Station","*.json")])
        if path:
            refresh(path)

    host = ttk.Button(bar,text="Check host",command=lambda:refresh(None))
    choose = ttk.Button(bar,text="Check saved station…",command=select)
    host.pack(side="left")
    choose.pack(side="left",padx=10)
    with ThreadPoolExecutor(max_workers=1) as pool:
        refresh(initial)
        root.mainloop()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--station",type=Path,help="A trusted local station JSON file")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--json",action="store_true",help="Print a machine-readable report and exit")
    mode.add_argument("--text",action="store_true",help="Print a plain-text report and exit")
    args = parser.parse_args(argv)
    if not (args.json or args.text):
        desktop(args.station)
        return 0
    result = report(args.station)
    print(json.dumps(result,indent=2) if args.json else summary(result))
    return int(result["missing"]>0)


if __name__ == "__main__":
    raise SystemExit(main())
