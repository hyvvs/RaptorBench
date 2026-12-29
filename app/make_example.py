"""Generate a locally viewable demonstration of the review format from synthetic data."""
from pathlib import Path
from types import SimpleNamespace
from tempfile import TemporaryDirectory
import csv
import math

if __package__:
    from . import station, flight_log, flight_review
    from .perception import Observation
else:
    import station, flight_log, flight_review
    from perception import Observation


def make_example(destination):
    with TemporaryDirectory() as work:
        root=Path(work)
        n=251
        times=[round(i*.2,2) for i in range(n)]
        stamps=[round((10+t)*1e6) for t in times]
        masked=range(204,222)
        with (root/"observations.csv").open("x", encoding="utf-8", newline="") as out:
            writer=csv.DictWriter(out,fieldnames=station.FIELDS)
            writer.writeheader()
            history=station.RangeHistory()
            for i,t in enumerate(times):
                seg=1 if t<34 else 2
                frame=SimpleNamespace(index=i,time_s=t)
                obs=Observation("tracking" if not 30<=t<34 else "lost", 5 if seg==1 else 12)
                depth=None
                if obs.state=="tracking" and i not in masked:
                    value=91+10*math.cos(t*.32)+2*math.cos(t*.22)
                    depth=SimpleNamespace(range_m=value,near_m=value-3,far_m=value+3,disparity_px=10,
                                         matches=6,score=.9)
                record=station.measurement(frame,seg,obs,depth,80,40,desired=90,
                          detector_info=("fictional.pt","a"*64,2,"golden_eagle"))
                history.apply(record)
                writer.writerow(record)
        velocity=SimpleNamespace(name=flight_log.POSITION, multi_id=0,
            data=dict(timestamp=stamps,timestamp_sample=stamps, vx=[14+2*math.sin(t/3) for t in times],
                      vy=[0]*n,v_xy_valid=[int(i not in masked) for i in range(n)],v_z_valid=[0]*n))
        air=SimpleNamespace(name=flight_log.AIR, multi_id=0,
            data=dict(timestamp=stamps,airspeed_source=[1]*n,
                      calibrated_airspeed_m_s=[15.8+1.9*math.sin(t/3+.2) for t in times]))
        flight_log.export(SimpleNamespace(data_list=[velocity,air]), root/"speeds.csv")
        flight_review.build_report(root/"observations.csv",root/"report",root/"speeds.csv",10)
        html=(root/"report"/"Flight_review.html").read_text(encoding="utf-8")
        html=(html.replace('Offline · No aircraft link','Synthetic example · No aircraft link')
                  .replace("'Recorded observations'","'Example · Synthetic data'")
                  .replace("'Flight review'","'Example flight review'")
                  .replace("Raptor Bench · Flight lab","Raptor Bench · Synthetic example"))
        with Path(destination).open("x",encoding="utf-8") as file:
            file.write(html)


if __name__=="__main__":
    make_example(Path(__file__).with_name("Example_review.html"))
