"""Generate the README's four projected stereo test scenes."""
import base64
from html import escape
import math

import cv2

if __package__:
    from . import vision55 as v
else:
    import vision55 as v


CASES = (
    (36, .26, (19., -1., -.9), 'Wetlands', 'Clear sky'),
    (1, .16, (19., -1., -.9), 'Valley', 'Camera vibration'),
    (66, .19, (24., .1, -3.1), 'Coastal cliffs', 'Rain and crossing birds'),
    (69, .16, (21., -1.6, -.4), 'Hills', 'Glare and a flock'),
)


def figure():
    cv2.setNumThreads(1)
    output = ['<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" '
              'width="1120" height="1000" role="img" aria-labelledby="title description" viewBox="0 0 1120 1000">',
              '<title id="title">Synthetic stereo range examples</title>',
              '<desc id="description">Four left views with an enlarged crop of the reference bird. '
              'Known left boxes isolate range matching from detection in this illustration.</desc>',
              '<rect width="1120" height="1000" fill="#f3f6f7"/>',
              '<rect width="1120" height="113" fill="#172e3b"/>',
              '<g font-family="DejaVu Sans, sans-serif">']
    def write(x, y, value, size, ink='#172e3b', bold=False, anchor='start'):
        output.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}" '
                      f'fill="{ink}" font-weight="{700 if bold else 400}">{escape(value)}</text>')
    def photograph(frame, x, y, w, h):
        ok, data = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise OSError('JPEG encoding failed')
        jpeg = base64.b64encode(data).decode('ascii')
        output.append(f'<image x="{x}" y="{y}" width="{w}" height="{h}" '
                      f'xlink:href="data:image/jpeg;base64,{jpeg}"/>')
    write(36, 34, 'RAPTOR BENCH   /   5.5       •       SIMULATED IMAGES', 15, '#99dacf', True)
    write(36, 81, 'Estimating distance from two camera views', 32, '#ffffff', True)
    for i, (seed, t, point, region, condition) in enumerate(CASES):
        x, y = 36+(i%2)*536, 140+(i//2)*389
        left, right, labels = v.render(point, t, seed)
        box = next(item['box'] for item in labels if item['id'] == 0)
        estimate = v._distance((left,right),dict(box=box,score=1.),{})['distance_m']
        write(x,y+17,region,20,bold=True)
        write(x+512,y+17,condition,17,'#465e6a',anchor='end')
        photograph(cv2.resize(left[172:704],(512,266),interpolation=cv2.INTER_AREA),
                   x,y+32,512,266)
        cx,cy = (box[0]+box[2])//2,(box[1]+box[3])//2
        crop=left[cy-25:cy+25,cx-62:cx+62]
        output.append(f'<rect x="{x+344}" y="{y+215}" width="159" height="67" '
                      'fill="#ffffff" stroke="#ffffff"/>')
        photograph(crop, x+346, y+217, 155, 62.5)
        output.append(f'<rect x="{x}" y="{y+298}" width="512" height="62" fill="#ffffff"/>')
        write(x+14,y+336,f'True range  {math.hypot(*point):.2f} m',16)
        status = 'No stereo match' if estimate is None else f'Estimated  {estimate:.2f} m'
        write(x+497,y+336,status,17,'#953617' if estimate is None else '#006453',True,'end')
    write(36,940,'Each panel shows the left view and a 2.5× crop. The estimate uses the synchronized left and right views.',17,bold=True)
    write(36,971,'These examples use known bird locations in the image. They measure stereo matching separately from YOLO detection.',16,'#465e6a')
    output.append('</g></svg>')
    return '\n'.join(output)+'\n'


if __name__ == '__main__':
    print(figure(), end='')
