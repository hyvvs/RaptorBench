"""Stationary checkerboard calibration for one synchronized left/right USB device.

Run python calibrate_pair.py for the desktop wizard. No flight controller is used.
The file describes software rectification, not a guarantee of absolute distance.
"""
from dataclasses import asdict
import json
from pathlib import Path
import math
import numpy as np

if __package__:
    from .stereo import Rig
else:
    from stereo import Rig

FORMAT = "RaptorBench/sbs-pinhole-v1"
PATTERN = (9, 6)
MIN_PAIRS = 20


def save_board(path):
    """Make an A4 SVG with 10 by 7 squares. Measure the physical print independently."""
    cells = ''.join(f'<rect x="{x*20}" y="{y*20}" width="20" height="20"/>'
                    for x in range(10) for y in range(7) if (x+y)%2 == 0)
    with Path(path).open("x", encoding="utf-8") as file:
        file.write('<svg xmlns="http://www.w3.org/2000/svg" width="297mm" height="210mm" '
                   'viewBox="0 0 297 210"><rect width="297" height="210" fill="white"/>'
                   '<g transform="translate(48.5 35)" fill="black">'+cells+'</g>'
                   '<text x="148.5" y="194" font-size="4" text-anchor="middle" '
                   'font-family="sans-serif">Raptor Bench   /   9 by 6 inner corners   /   '
                   'Measure the printed squares before calibration</text></svg>')


def _size(w, h):
    if (type(w) is not int or type(h) is not int or min(w,h)<120
            or max(w,h)>8192 or w*h>10_000_000):
        raise ValueError("Check the native dimensions per eye.")


def _metric(value, name):
    if isinstance(value, bool):
        raise ValueError(f"Check the {name} in millimetres.")
    try:
        v = float(value)
        if 0 < v <= 1000:
            return v / 1000
    except (ValueError,TypeError,OverflowError):
        pass
    raise ValueError(f"Check the {name} in millimetres.")


def _array(values, shape):
    a = np.asarray(values, dtype=np.float64)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError("Invalid or missing camera matrices.")
    return a


def _projection(rig):
    return np.array([[rig.focal_px,0.,(rig.width-1)/2],
                     [0.,rig.focal_px,(rig.height-1)/2],[0.,0.,1.]])


class RectifiedRig:
    """Rectify both raw eye images before either detection or matching."""
    def __init__(self, data):
        import cv2 as cv
        if data.get("format") != FORMAT:
            raise ValueError("Unrecognised calibration format.")
        try:
            self.rig = Rig(**data["rig"])
            self.width, self.height = self.rig.width, self.rig.height
            _size(self.width, self.height)
            self.maps = []
            for side in ("left","right"):
                k,d,r = (_array(data[side][key], shape)
                         for key,shape in (("K",(3,3)),("D",(5,)),("R",(3,3))))
                if (min(k[0,0], k[1,1]) <= 0 or not np.allclose(k[2],[0,0,1])
                        or not np.allclose(r.T@r, np.eye(3), atol=1e-5)
                        or np.linalg.det(r) < 0):
                    raise ValueError("Invalid camera rotation or intrinsics.")
                self.maps.append(cv.initUndistortRectifyMap(k,d,r,_projection(self.rig),
                                                           (self.width,self.height),cv.CV_16SC2))
        except (KeyError,TypeError,OverflowError,cv.error) as error:
            raise ValueError("Incomplete or corrupt rectification profile.") from error

    def split(self, bgr):
        import cv2 as cv
        parts = self.rig.split(bgr)
        return tuple(cv.remap(image, *maps, interpolation=cv.INTER_LINEAR,
                              borderMode=cv.BORDER_CONSTANT)
                     for image,maps in zip(parts,self.maps))

    def estimate(self, left, right, bbox):
        return self.rig.estimate(left,right,bbox)


def load_rig(path):
    """Also accept the original flat format for pre-rectified stereo cameras."""
    path = Path(path)
    if path.stat().st_size>128_000:
        raise ValueError("Unexpected calibration file size.")
    data = json.loads(path.read_text(encoding="utf-8"))
    if isinstance(data,dict) and "format" in data:
        return RectifiedRig(data)
    return Rig.load(path)


def _points(sq_m):
    xyz=np.zeros((np.prod(PATTERN),3),dtype=np.float32)
    xyz[:,:2]=np.mgrid[0:PATTERN[0],0:PATTERN[1]].T.reshape(-1,2)*sq_m
    return xyz


def _poses(pairs, size):
    """Discard repeats and align the corner index direction of each eye."""
    views=[]
    for a,b in pairs:
        left,right=(np.asarray(p,dtype=np.float32).reshape(-1,2) for p in (a,b))
        if any(len(p)!=np.prod(PATTERN) or not np.isfinite(p).all()
               or np.any(p<0) or np.any(p>=size) for p in (left,right)):
            raise ValueError("Checkerboard points fall outside their view.")
        if np.dot(left[-1]-left[0],right[-1]-right[0])<0:
            right=right[::-1]
        if left[0,0] > left[-1,0]:
            left,right=left[::-1],right[::-1]
        if np.any(np.ptp(left,axis=0)/size < .14):
            continue
        if any(np.linalg.norm((left-prev)/size,axis=1).mean()<.022 for prev,_ in views):
            continue
        views.append((left.copy(),right.copy()))
    if len(views)<MIN_PAIRS:
        raise ValueError(f"Only {len(views)} distinct usable pairs. Collect at least {MIN_PAIRS}, "
                         "showing the entire board in both eyes at different angles and positions.")
    centres=np.array([p.mean(axis=0) for p,_ in views])/size
    if np.min(np.ptp(centres,axis=0)) < .28:
        raise ValueError("Move the board toward the edges and corners in both directions.")
    return views


def fit(pairs, size, square_mm, spacing_mm, synchronized=False):
    """Use every fifth accepted board as a hold-out, separate from the fit."""
    import cv2 as cv
    if synchronized is not True:
        raise ValueError("Confirm that the two lenses capture synchronized frames.")
    _size(*size)
    xyz = _points(_metric(square_mm,"printed square width"))
    measured = _metric(spacing_mm,"lens spacing")
    views=_poses(pairs,size)
    fitviews=[pair for i,pair in enumerate(views) if i%5!=4]
    check=views[4::5]
    objects=[xyz]*len(fitviews)
    # Check perspective variation. Front-facing translations alone are degenerate.
    def tilt(p):
        c=p.reshape(PATTERN[1],PATTERN[0],2)
        widths=np.linalg.norm(c[:,0]-c[:,-1],axis=1)
        heights=np.linalg.norm(c[0]-c[-1],axis=1)
        return max(np.ptp(d)/max(d.max(),1) for d in (widths,heights))
    if sum(tilt(p)>.05 for p,_ in fitviews)<4:
        raise ValueError("Include more oblique poses. Tilt the board left, right, up and down.")
    left,right=map(list,zip(*fitviews))
    opt=cv.CALIB_FIX_K3
    a_rms,k,d,*_=cv.calibrateCamera(objects,left,size,None,None,flags=opt)
    b_rms,k2,d2,*_=cv.calibrateCamera(objects,right,size,None,None,flags=opt)
    rms,k,d,k2,d2,R,T,*_=cv.stereoCalibrate(objects,left,right,k,d,k2,d2,size,
                                              flags=cv.CALIB_FIX_INTRINSIC)
    if not all(math.isfinite(x) and x<1.0 for x in (a_rms,b_rms,rms)):
        raise ValueError("Calibration residual exceeds 1 pixel. Check focus, poses, synchronization and print flatness.")
    baseline=float(np.linalg.norm(T))
    if T[0,0]>=-.92*baseline:
        raise ValueError("Require a horizontal left-first pair. Check lens order and camera orientation.")
    if abs(baseline-measured)>.12*measured:
        raise ValueError("Estimated baseline differs by over 12% from the measured spacing. Check print scale and lens spacing.")
    r1,r2,p1,p2,*_=cv.stereoRectify(k,d,k2,d2,size,R,T,flags=cv.CALIB_ZERO_DISPARITY,alpha=0)
    if p2[0,3]>=0 or not .1*size[0]<p1[0,0]<6*size[0]:
        raise ValueError("Unusable stereo geometry. Check camera alignment.")
    rig=Rig(size[0],size[1],float(p1[0,0]),baseline,2,min(192,size[0]//3),1.0,True,True,"left_right")
    proj=_projection(rig)
    vertical, horiz, disparities=[],[],[]
    for a,b in check:
        aa=cv.undistortPoints(a,k,d,R=r1,P=proj).reshape(-1,2)
        bb=cv.undistortPoints(b,k2,d2,R=r2,P=proj).reshape(-1,2)
        ok,rot,pos=cv.solvePnP(xyz,a,k,d)
        if not ok:
            raise ValueError("Checkerboard validation failed.")
        rot2=cv.Rodrigues(R@cv.Rodrigues(rot)[0])[0]
        pred=cv.projectPoints(xyz,rot2,R@pos+T,k2,d2)[0]
        pred=cv.undistortPoints(pred,k2,d2,R=r2,P=proj).reshape(-1,2)
        vertical.extend(abs(aa[:,1]-bb[:,1]))
        horiz.extend(abs(pred[:,0]-bb[:,0]))
        disparities.extend(aa[:,0]-bb[:,0])
    dy,dx=(float(np.percentile(arr,95)) for arr in (vertical,horiz))
    if not (dy<1.0 and dx<2.0 and np.min(disparities)>0):
        raise ValueError("The held-out images did not align. Check capture timing, print dimensions and lens order.")
    cfg=asdict(rig)
    # Illustrative pixel envelope, including integer matching. Not a confidence interval.
    cfg["error_px"]=max(1.,math.ceil((dx+.5)*2)/2)
    cfg["min_disparity_px"]=max(2,math.floor(cfg["error_px"])+1)
    def eye(K,D,Q):
        return dict(K=K.tolist(),D=D.reshape(-1).tolist(),R=Q.tolist())
    return dict(format=FORMAT,rig=cfg,left=eye(k,d,r1),right=eye(k2,d2,r2),
                checks=dict(training_pairs=len(objects),held_out_pairs=len(check),stereo_rms_px=float(rms),
                            vertical_p95_px=dy,predicted_right_x_p95_px=dx,
                            measured_spacing_mm=measured*1000,square_mm=float(square_mm)))


def scan_folder(folder, progress=None):
    """Read one unchanged raw side-by-side image per checkerboard pose."""
    import cv2 as cv
    files=sorted(p for p in Path(folder).iterdir() if p.suffix.lower() in (".png",".jpg",".jpeg",".bmp"))
    if len(files)<MIN_PAIRS:
        raise ValueError("Choose a folder with at least 20 raw side-by-side photos of the board.")
    pairs=[]
    size=None
    for i,path in enumerate(files):
        if progress: progress(f"Checking photo {i+1} of {len(files)}")
        image=cv.imread(str(path),cv.IMREAD_GRAYSCALE | cv.IMREAD_IGNORE_ORIENTATION)
        if image is None or image.shape[1]%2:
            raise ValueError(f"Unreadable or odd-width image: {path.name}")
        h,w=image.shape
        dims=w//2,h
        _size(*dims)
        if size and size!=dims:
            raise ValueError("All calibration photos must use the same raw resolution.")
        size=dims
        points=[]
        for eye in np.hsplit(image,2):
            ok,corners=cv.findChessboardCornersSB(eye,PATTERN)
            if not ok:break
            points.append(corners)
        if len(points)==2:
            pairs.append(points)
    return pairs,size


def calibrate_folder(folder,path,square_mm,spacing_mm,synchronized=False,progress=None):
    if not synchronized:
        raise ValueError("Confirm camera synchronization first.")
    path=Path(path)
    if path.exists():raise FileExistsError("Choose a new profile filename.")
    pairs,size=scan_folder(folder,progress)
    if progress:progress("Fitting and checking both lenses…")
    result=fit(pairs,size,square_mm,spacing_mm,synchronized)
    RectifiedRig(result)
    text=json.dumps(result,allow_nan=False,indent=2)
    with path.open("x",encoding="utf-8") as file:file.write(text)
    return result


def _capture(parent, folder, camera, width, height):
    import tkinter as tk
    from tkinter import ttk, messagebox
    from PIL import Image, ImageTk
    if __package__:
        from .capture_device import Capture
    else:
        from capture_device import Capture
    _size(width,height)
    device=Capture(camera,width=2*width,height=height)
    device.open()
    window=tk.Toplevel(parent)
    window.title("Checkerboard pairs · raw preview")
    window.transient(parent)
    window.grab_set()
    label=ttk.Label(window)
    label.pack()
    bar=ttk.Frame(window,padding=10)
    bar.pack(fill="x")
    status=tk.StringVar(value="Position the board fully inside both views.")
    ttk.Label(bar,textvariable=status).pack(side="left",padx=5)
    frame=None
    count=0
    def close():
        device.close()
        window.destroy()
        if parent.winfo_exists():
            parent.grab_set()
    def snap():
        nonlocal count
        if frame is None:return
        try:
            path=folder/f"pair_{count+1:04d}.png"
            with path.open("xb") as file:
                Image.fromarray(frame[:,:,::-1]).save(file, format="PNG")
            count+=1
            status.set(f"Saved {count} pairs. Change tilt and position before the next.")
        except OSError as exc:
            messagebox.showwarning("Could not save image",str(exc),parent=window)
    def refresh():
        nonlocal frame
        try:
            frame=device.read().bgr
            if frame.shape[:2]!=(height,2*width):
                raise ValueError(f"Device provided {frame.shape[1]} × {frame.shape[0]}. "
                                 "Choose a supported combined width and height.")
            img=Image.fromarray(frame[:,:,::-1])
            img.thumbnail((min(1080,parent.winfo_screenwidth()-80),460))
            label.image=ImageTk.PhotoImage(img,master=window)
            label.configure(image=label.image)
        except Exception as exc:
            close()
            messagebox.showerror("Camera unavailable",str(exc),parent=parent)
            return
        window.after(50,refresh)
    ttk.Button(bar,text="Done",command=close).pack(side="right",padx=4)
    ttk.Button(bar,text="Save pair",command=snap).pack(side="right",padx=4)
    window.protocol("WM_DELETE_WINDOW",close)
    refresh()


def main_window(parent=None):
    """Desktop entry point. All model fitting runs on a separate worker thread."""
    import tkinter as tk
    from tkinter import ttk, filedialog, messagebox
    from queue import SimpleQueue, Empty
    import threading
    root=tk.Tk() if parent is None else tk.Toplevel(parent)
    root.title("Raptor Bench · Stereo calibration")
    area=ttk.Frame(root,padding=18)
    area.pack(fill="both",expand=True)
    area.columnconfigure(1,weight=1)
    params={}
    controls=[]
    def note(i,text):
        ttk.Label(area,text=text,wraplength=570,justify="left").grid(
            row=i,column=0,columnspan=3,sticky="w",pady=6)
    def field(i,key,caption,value=""):
        ttk.Label(area,text=caption).grid(row=i,column=0,sticky="w",padx=(0,12))
        params[key]=tk.StringVar(root,value=value)
        box=ttk.Entry(area,textvariable=params[key],width=26)
        box.grid(row=i,column=1,sticky="ew",pady=3)
        controls.append(box)
    def action(i,caption,fn):
        button=ttk.Button(area,text=caption,command=fn)
        button.grid(row=i,column=2,padx=(9,0),sticky="ew")
        controls.append(button)
    def board():
        path=filedialog.asksaveasfilename(parent=root,title="Save printable A4 board",
                                          defaultextension=".svg",initialfile="Board.svg")
        if path:
            try:save_board(path)
            except OSError as e:messagebox.showerror("Choose a new file",str(e),parent=root)
    def browse():
        value=filedialog.askdirectory(parent=root,title="Choose the folder of left and right pairs")
        if value:params["folder"].set(value)
    def folder():
        value=params["folder"].get().strip()
        if not value or not Path(value).is_dir():raise ValueError("Choose a photo folder.")
        return Path(value)
    def capture():
        try:
            path=folder()
            if any(path.iterdir()):raise ValueError("Choose a new empty folder for this capture.")
            width=int(params["width"].get())
            if width%2:raise ValueError("Combined width must be even.")
            _capture(root,path,int(params["camera"].get()),width//2,int(params["height"].get()))
        except Exception as exc:
            messagebox.showerror("Capture check",str(exc),parent=root)
    def fit_now():
        try:
            args=(folder(),params["square"].get().strip().replace(",","."),
                  params["spacing"].get().strip().replace(",","."))
            _metric(args[1],"square size")
            _metric(args[2],"lens spacing")
            if not sync.get():raise ValueError("Verify camera synchronization and left/right order first.")
        except ValueError as exc:
            messagebox.showerror("Check inputs",str(exc),parent=root)
            return
        path=filedialog.asksaveasfilename(parent=root,title="New stereo profile",
                                          initialfile="stereo.json",defaultextension=".json")
        if not path:return
        tasks=SimpleQueue()
        def work():
            try:
                result=calibrate_folder(args[0],path,args[1],args[2],True,lambda t:tasks.put(("busy",t)))
                c=result["checks"]
                tasks.put(("done",f"Saved {path}\nChecked {c['held_out_pairs']} held-out views. "
                           f"Vertical residual (95th percentile) {c['vertical_p95_px']:.2f} px. "
                           "Check range against independent measurements."))
            except Exception as exc:tasks.put(("error",str(exc)))
        def poll():
            try:
                while True:
                    state,info=tasks.get_nowait()
                    status.set(info)
                    if state!="busy":
                        for widget in controls:widget.configure(state="normal")
                        root.protocol("WM_DELETE_WINDOW",root.destroy)
                        return
            except Empty:root.after(125,poll)
        for widget in controls:widget.configure(state="disabled")
        status.set("Reading the photo folder…")
        root.protocol("WM_DELETE_WINDOW",lambda:status.set("Please wait for the calibration to finish."))
        threading.Thread(target=work,daemon=True).start()
        poll()

    note(0,"1. Print the checkerboard on a flat sheet. Enter the measured square width and distance "
         "between lens centres. Use one synchronized, horizontal stereo device.")
    field(1,"square","Printed square (mm)")
    action(1,"Save board",board)
    field(2,"spacing","Lens spacing (mm)")
    note(3,"2. Choose a folder with 25–35 raw side-by-side images, or an empty folder to take them "
         "using the camera below. Use different tilts, positions and distances. Stop observation first.")
    field(4,"folder","Photo folder")
    action(4,"Browse…",browse)
    field(5,"camera","Camera number","0")
    field(6,"width","Combined width (pixels)","2560")
    field(7,"height","Height (pixels)","720")
    action(7,"Capture pairs",capture)
    sync=tk.BooleanVar(master=root,value=False)
    confirmed=ttk.Checkbutton(area,text="I verified synchronization and left view first.",variable=sync)
    confirmed.grid(row=8,column=0,columnspan=3,pady=8,sticky="w")
    controls.append(confirmed)
    note(9,"3. Save a profile, then select it under Stereo calibration in the camera station.")
    action(10,"Fit and save…",fit_now)
    status=tk.StringVar(master=root,value="Close this window after calibration.")
    ttk.Label(area,textvariable=status,wraplength=405,justify="left").grid(
        row=10,column=0,columnspan=2,sticky="w")
    if parent is None:root.mainloop()
    return root


if __name__=="__main__":
    main_window()
