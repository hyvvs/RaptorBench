"""Optional whole-frame and four-tile detector for recorded-image audits.

Preserve a full view for objects split by cuts. Never use ground truth,
camera pose or a previous match to choose crops or restore a detection.
"""
from dataclasses import dataclass

if __package__:
    from .vision55 import _iou
else:
    from vision55 import _iou


@dataclass
class TiledDetector:
    detector: object

    @property
    def label(self):
        return self.detector.label

    @property
    def digest(self):
        return self.detector.digest

    def predict(self, frame, time_s):
        h,w=frame.shape[:2]
        if min(h,w)<32:
            raise ValueError('Need at least 32 pixels per dimension')
        tw,th=(3*w+4)//5,(3*h+4)//5
        hits=list(self.detector.predict(frame,time_s))
        for x in (0,w-tw):
            for y in (0,h-th):
                for hit in self.detector.predict(frame[y:y+th,x:x+tw],time_s):
                    left,top,right,bottom=hit['box']
                    # Ignore apparent fragments touching an internal tile cut.
                    if ((x and left<2) or (y and top<2) or
                        (x+tw<w and right>tw-2) or (y+th<h and bottom>th-2)):
                        continue
                    hits.append(dict(hit,box=(left+x,top+y,right+x,bottom+y)))
        kept=[]
        for hit in sorted(hits,key=lambda v:v['score'],reverse=True):
            if all(_iou(hit['box'],k['box'])<.45 for k in kept):
                kept.append(hit)
        return kept
