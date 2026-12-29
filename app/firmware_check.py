"""One fixed USB diagnostic. No flight, configuration or camera input."""
import time
from queue import Queue, Empty
from threading import Thread

if __package__:
    from .px4_monitor import ports
else:
    from px4_monitor import ports


def check(device, timeout=7):
    import serial
    from pymavlink.dialects.v20 import common as c
    if not device or device not in ports():
        raise ValueError("Refresh ports and select a connected board.")
    parser=c.MAVLink(None,srcSystem=255,srcComponent=190)
    parser.robust_parsing=True
    deadline=time.monotonic()+timeout
    system=first=sent=None
    acknowledged=False
    version=None
    with serial.Serial(device,115200,timeout=.05,write_timeout=.5) as usb:
        usb.reset_input_buffer()
        while time.monotonic()<deadline:
            data=usb.read(min(4096,max(1,usb.in_waiting)))
            ready=False
            for msg in parser.parse_buffer(data) or []:
                kind=msg.get_type()
                if kind not in ("HEARTBEAT","COMMAND_ACK","AUTOPILOT_VERSION"):
                    continue
                sid=msg.get_srcSystem()
                if msg.get_srcComponent()!=1 or not 1<=sid<255:
                    continue
                if kind=="HEARTBEAT" and msg.autopilot==c.MAV_AUTOPILOT_PX4 and msg.type!=c.MAV_TYPE_GCS:
                    if system is not None and sid!=system:
                        raise ValueError("More than one PX4 detected. Isolate one board.")
                    if msg.base_mode & c.MAV_MODE_FLAG_SAFETY_ARMED:
                        raise ValueError("Board reports armed. Test stopped.")
                    now=time.monotonic()
                    if system is None or now-first>2.5:
                        system,first=sid,now
                    elif now-first>=.25:
                        ready=True
                elif sent is not None and sid==system:
                    if kind=="COMMAND_ACK" and msg.command==c.MAV_CMD_REQUEST_MESSAGE:
                        if msg.target_system not in (0,255) or msg.target_component not in (0,190):
                            continue
                        if msg.result!=c.MAV_RESULT_ACCEPTED:
                            raise ValueError(f"Request not accepted (result {msg.result}).")
                        acknowledged=True
                    elif kind=="AUTOPILOT_VERSION":
                        version=msg.flight_sw_version
            if ready and sent is None and not usb.in_waiting:
                request=c.MAVLink_command_long_message(system,1,c.MAV_CMD_REQUEST_MESSAGE,0,
                          c.MAVLINK_MSG_ID_AUTOPILOT_VERSION,0,0,0,0,0,0)
                data=request.pack(parser)
                if usb.write(data)!=len(data):
                    raise IOError("Incomplete USB write. Disconnect and check the cable.")
                sent=time.monotonic()
            if acknowledged and version is not None:
                if not version:
                    return "Request acknowledged. Firmware version unavailable."
                return (f"PX4 #{system} acknowledged the request. Firmware "
                        f"{version>>24}.{version>>16 & 255}.{version>>8 & 255} (type {version & 255}).")
    if sent is None:
        raise TimeoutError("No consistent disarmed PX4 heartbeats. No request sent.")
    raise TimeoutError("Request sent. Missing acknowledgement or version reply. Check USB streaming.")


def main():
    import tkinter as tk
    from tkinter import ttk
    root=tk.Tk()
    root.title("PX4 firmware check")
    box=ttk.Frame(root,padding=20)
    box.pack(fill="both",expand=True)
    ttk.Label(box,text="Check a physical PX4 board",font=("TkDefaultFont",14,"bold")).pack(anchor="w")
    ttk.Label(box,wraplength=460,text="USB only. Disconnect propulsion, servos and the flight battery. "
              "Close the camera monitor and other programs using this port. The button sends one firmware query.").pack(pady=12)
    menu=ttk.Combobox(box,state="readonly")
    menu.pack(fill="x")
    status=tk.StringVar()
    jobs=Queue()
    def scan():
        menu.set("")
        try:
            available=ports()
            menu.configure(values=available)
            status.set("Select the controller port." if available else "No serial ports detected.")
        except Exception as exc:
            status.set(str(exc))
    def worker(device):
        try:jobs.put(check(device))
        except Exception as exc:jobs.put(str(exc))
    def poll():
        try:status.set(jobs.get_nowait())
        except Empty:
            root.after(100,poll)
            return
        menu.configure(state="readonly")
        for w in (refresh,run):w.configure(state="normal")
        root.protocol("WM_DELETE_WINDOW",root.destroy)
    def begin():
        device=menu.get()
        for w in (menu,refresh,run):w.configure(state="disabled")
        status.set("Checking disarmed heartbeats and waiting for a reply…")
        root.protocol("WM_DELETE_WINDOW",lambda:status.set("Finishing the current check…"))
        Thread(target=worker,args=(device,),daemon=True).start()
        poll()
    refresh=ttk.Button(box,text="Refresh ports",command=scan)
    run=ttk.Button(box,text="Request firmware version",command=begin)
    for w in (refresh,run):w.pack(fill="x",pady=5)
    ttk.Label(box,textvariable=status,wraplength=455).pack(anchor="w",pady=8)
    scan()
    root.mainloop()


if __name__=="__main__":
    main()
