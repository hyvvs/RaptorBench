"""Experimental, deterministic PX4 SIH camera stress tests. No flight transport.

observe() projects an ideal point through a noisy stereo model at low cost.
detect() estimates a range from two rendered images. audit() compares images
against truth independently, even when no object detector is available.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import hashlib
import json
import math
from pathlib import Path
import os
import random
import sys
import time

# Simulation optics, in rectified pixels and metres. Camera coordinates are
# forward, right, down relative to the midpoint, just like app/bird_stream.
WIDTH, HEIGHT, FOCAL, BASELINE = 1024, 800, 732., .32
ENVIRONMENTS = ('fields', 'valley', 'cliffs', 'forest', 'wetlands', 'hills', 'rocks', 'rural')
WEATHER = ('clear', 'glare', 'rain', 'fog', 'dusk', 'vibration', 'sun', 'overcast')
BEHAVIOURS = ('glide', 'soar', 'flap', 'circle', 'perch', 'migrate', 'flock', 'dive')
CHALLENGES = ('single', 'passing', 'branches', 'dropout', 'crossing', 'latency', 'small', 'clear')
APP = Path(__file__).resolve().parents[1] / 'app'


def profile(seed):
    if type(seed) is not int or seed < 0:
        raise ValueError('Specify a nonnegative integer scene seed.')
    # An eight-frame sliding offset prevents equally sized catalogs from
    # always pairing the same weather, habitat and behaviour.
    def select(items, stride, shift):
        return items[(seed*stride + seed//shift) % len(items)]
    return dict(seed=seed, environment=ENVIRONMENTS[seed % 8],
                weather=select(WEATHER, 5, 8), behaviour=select(BEHAVIOURS, 3, 9),
                challenge=select(CHALLENGES, 7, 11))


def _sample(xyz, elapsed):
    x, y, z = map(float, xyz)
    if not all(map(math.isfinite, (x, y, z, elapsed))) or elapsed < 0:
        raise ValueError('Expected finite camera coordinates and nonnegative time.')
    return x, y, z


def _transport(scene, elapsed):
    seed = scene['seed']
    k = round(elapsed * 10)
    event = (k + seed) % 29
    fault = scene['challenge']
    dropped = fault == 'dropout' and 8 <= event < 12
    delay = .023 + .006 * math.sin(.9*elapsed+seed)
    if fault == 'latency' and 8 <= event < 11:
        delay += .38
    return dict(delay_s=round(delay, 5), dropped=dropped)


def _missing(state, transport):
    return dict(state=state, xyz=None, distance_m=None, near_m=None,
                far_m=None, confidence=None, **transport)


def _measurement(u, v, disparity, error, confidence, transport):
    if not math.isfinite(disparity) or disparity <= error or disparity <= 0:
        return _missing('searching', transport)
    lateral = (u-WIDTH/2-disparity/2)/FOCAL
    vertical = (v-HEIGHT/2)/FOCAL
    f = FOCAL*BASELINE/disparity
    measured = (f, f*lateral, f*vertical)
    r = math.hypot(*measured)
    # This interval models the disparity term only. It cannot certify
    # correspondence, calibration, species or identity.
    return dict(state='tracking', xyz=measured, distance_m=r,
                near_m=r*disparity/(disparity+error),
                far_m=r*disparity/(disparity-error),
                confidence=confidence, **transport)


def observe(xyz, elapsed, seed):
    """Analytic observation, before transport. No true range on a lost frame.

    latency spikes are reported on the original observation. The caller must
    honour the timestamp and never apply the observation before delivery.
    """
    x, y, z = _sample(xyz, elapsed)
    scene = profile(seed)
    transport = _transport(scene, elapsed)
    if x <= .5 or transport['dropped']:
        return _missing('searching', transport)
    u = WIDTH/2 + FOCAL*(y+BASELINE/2)/x
    v = HEIGHT/2 + FOCAL*z/x
    d = FOCAL*BASELINE/x
    if not (0 < u-d < u < WIDTH and 0 < v < HEIGHT):
        return _missing('searching', transport)
    event = (round(10*elapsed) + seed) % 29
    if scene['challenge'] in ('passing','crossing','branches') and 8 <= event < 11:
        return _missing('ambiguous', transport)
    # Correlated vibration plus independent disparity noise, with a persistent
    # per-scene offset. A range error therefore grows with distance.
    weather = scene['weather']
    sigma = dict(clear=.027, glare=.085, rain=.10, fog=.18, dusk=.15,
                 vibration=.12, sun=.08, overcast=.045)[weather]
    if scene['challenge'] == 'small':
        sigma *= 1.65
    rng = random.Random((seed << 40) ^ round(elapsed*1000))
    pulse = math.sin(104.65*elapsed+seed)
    jitter = (2.1 if weather == 'vibration' else .45) * pulse
    noisy = d + sigma*(.28*math.sin(1.7*seed) + rng.gauss(0, 1))
    score = max(0., min(.99, .98 - sigma*.8 + rng.gauss(0, .012)))
    if noisy <= 1 or score < .8:
        return _missing('searching', transport)
    return _measurement(u+jitter, v-.4*jitter, noisy, 2.5*sigma, score, transport)


def _scene():
    if __package__:
        from . import scene55
    else:
        import scene55
    return scene55


def render(xyz, elapsed, seed):
    """Render a synchronized stereo pair plus *separate* left reference boxes.

    xyz=None requests a background-only negative control.
    """
    if not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError('Invalid exposure time.')
    if xyz is not None:
        xyz = _sample(xyz, elapsed)
    return _scene().stereo(profile(seed), xyz, elapsed, WIDTH, HEIGHT, FOCAL, BASELINE)


def _app():
    if str(APP) not in sys.path:
        sys.path.insert(0, str(APP))


@dataclass
class LocalDetector:
    model: object = field(repr=False)
    label: str
    class_id: int
    digest: str

    def predict(self, frame, time_s):
        """One selected class, CPU-only. No missed-detection substitution."""
        import torch
        from vision_support import _detections
        # The first Ultralytics CPU setup can reset this worker's pool.
        if torch.get_num_threads() != 1:
            torch.set_num_threads(1)
        h, w = frame.shape[:2]
        result = self.model.predict(frame, classes=[self.class_id], conf=.1, imgsz=640,
                                    device='cpu', verbose=False, save=False)[0]
        return [dict(box=hit.box, score=hit.confidence, label=self.label)
                for hit in _detections(result, self.class_id, w, h)]


def load_model(path, label='bird'):
    """Load once for a batch. Only use a trusted, local Ultralytics checkpoint."""
    os.environ.setdefault("OMP_WAIT_POLICY", "PASSIVE")
    _app()
    from model_catalog import load_models, label_map, file_digest
    model, _ = load_models(path)
    name = str(label).strip().casefold()
    names = label_map(model)
    keys = [k for k, v in names.items() if v.casefold() == name]
    if len(keys) != 1:
        raise ValueError('Select a single bird label from this local checkpoint.')
    import torch
    torch.set_num_threads(1)
    return LocalDetector(model, names[keys[0]], keys[0], file_digest(path))


def _baseline(frame):
    """Untrained contrast detector for a reproducible negative control."""
    import cv2
    im = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    mask = cv2.morphologyEx(im, cv2.MORPH_BLACKHAT,
                           cv2.getStructuringElement(cv2.MORPH_RECT, (23, 23)))
    _, mask = cv2.threshold(mask, 66, 255, cv2.THRESH_BINARY)
    count, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    candidates = []
    h, w = im.shape
    for x, y, width, height, area in stats[1:count].tolist():
        if (width < 7 or height < 3 or area < 24 or width > w//4 or height > h//5
                or width/height > 9 or width/height < .38 or area/(width*height) < .13):
            continue
        score = min(.98, .5 + area*.002) / (1. + abs(width/height-2.5)*.11)
        candidates.append(dict(box=(x, y, x+width, y+height), label='bird', score=score))
    return sorted(candidates, key=lambda x: -x['score'])[:20]


def correlate(left, right, box):
    """Offline subpixel stereo diagnostic on the rendered images.

    Search for a unique horizontal correlation peak in each direction and
    reject background matches, collisions with image edges and flat texture.
    Unlike the app's stereo.Rig this uses a whole detection, so it remains
    sensitive to background domination, occlusion and compound bird shapes.
    """
    import cv2
    import numpy as np
    if left.shape != (HEIGHT, WIDTH, 3) or left.shape != right.shape:
        raise ValueError('Unexpected dimensions for virtual stereo.')
    x1, y1, x2, y2 = map(int, box)
    if not (0 < x1 < x2 < WIDTH and 0 < y1 < y2 < HEIGHT and x2-x1 >= 7 and y2-y1 >= 3):
        return None
    size = x2-x1
    def gray(frame, a, b):
        return cv2.cvtColor(frame[y1:y2, a:b], cv2.COLOR_BGR2GRAY)
    def fit(template, strip):
        if float(template.std()) < 8:
            return None
        values = cv2.matchTemplate(strip, template, cv2.TM_CCOEFF_NORMED)[0]
        i = int(values.argmax())
        score = float(values[i])
        if i <= 0 or i >= len(values)-1 or score < .88:
            return None
        a, b = float(values[i-1]), float(values[i+1])
        values[max(0, i-2):i+3] = -1
        if score-float(values.max()) < .06 or 2*score-a-b <= 1e-5:
            return None
        return i, .5*(b-a)/(2*score-a-b), score
    span = min(x1, 66)
    if span < 4:
        return None
    forward = fit(gray(left, x1, x2), gray(right, x1-span, x2))
    if forward is None:
        return None
    idx, correction, score = forward
    rx = x1-span+idx
    reverse = fit(gray(right, rx, rx+size), gray(left, rx, min(WIDTH, rx+size+66)))
    if reverse is None:
        return None
    dx = x1-rx-correction
    if abs(reverse[0]+reverse[1]-dx) > .6 or not 1. < dx < 64.:
        return None
    return dx, min(score, reverse[2])


def _distance(pair, candidate, transport):
    x1, y1, x2, y2 = candidate['box']
    result = correlate(*pair, candidate['box'])
    if result is None:
        return _missing('searching', transport)
    disparity, score = result
    return _measurement((x1+x2)/2, (y1+y2)/2, disparity, .5,
                        min(score, candidate['score']), transport)


def detect(xyz, elapsed, seed, model):
    """Independent rendered-image observation. No analytic fallback."""
    if model is None:
        raise ValueError('An explicit local model is required for detect().')
    transport = _transport(profile(seed), elapsed)
    if transport['dropped']:
        return _missing('searching', transport)
    left, right, _ = render(xyz, elapsed, seed)
    hits = model.predict(left, elapsed)
    if len(hits) != 1:
        return _missing('ambiguous' if hits else 'searching', transport)
    return _distance((left,right), hits[0], transport)


def _iou(a, b):
    area = lambda r: (r[2]-r[0])*(r[3]-r[1])
    shared = (max(0, min(a[2], b[2])-max(a[0], b[0]))*
              max(0, min(a[3], b[3])-max(a[1], b[1])))
    return shared/(area(a)+area(b)-shared)


def _matches(hits, truth):
    """Match left-image boxes one to one without using range or identity."""
    pairs = sorted(((_iou(h['box'], r['box']), i, j)
                    for i, h in enumerate(hits) for j, r in enumerate(truth)), reverse=True)
    found, used = {}, set()
    for iou, i, j in pairs:
        if iou < .30:
            break
        if i not in found and j not in used:
            used.add(j)
            found[i] = truth[j]
    return found


def _fraction(n, total):
    return round(n/total, 5) if total else None


class _Score:
    """Image association and independent stereo errors for a scored sequence."""
    def __init__(self):
        self.hits = self.matched = self.objects = self.frames = self.background = 0
        self.switches = self.links = self.unique = self.reacquired = self.lost = 0
        self.previous = self.last_visible = None
        self.errors = []
        self.correct = self.covered = 0
        self.scores = []

    def step(self, hits, truth, pair=None, delay=None):
        self.frames += 1
        self.hits += len(hits)
        self.objects += len(truth)
        self.background += int(not truth)
        found = _matches(hits, truth)
        self.matched += len(found)
        self.correct += sum(hits[i]['label'].casefold() == r['label'].casefold()
                            for i, r in found.items())
        self.scores.extend(h['score'] for h in hits)
        # Only a single selected-class detection can be linked. No truth
        # coordinates enter the choice. Count an ID switch only over
        # consecutive unambiguous frames with a genuine spatial link.
        if len(hits) != 1:
            self.previous = None
            if self.last_visible is not None:
                self.lost += 1
            return
        hit = hits[0]
        self.unique += 1
        if 0 not in found:
            self.previous = None
            if self.last_visible is not None:
                self.lost += 1
            return
        r = found[0]
        if self.previous is not None and _iou(self.previous[0], hit['box']) > .05:
            self.links += 1
            self.switches += int(self.previous[1] != r['id'])
        if self.last_visible is not None and self.previous is None and self.last_visible==r['id']:
            self.reacquired += 1
        self.previous = hit['box'], r['id']
        self.last_visible = r['id']
        if pair is not None and r.get('range_m') is not None:
            measurement = _distance(pair, hit, delay)
            if measurement['distance_m'] is not None:
                self.errors.append(measurement['distance_m']-r['range_m'])
                self.covered += int(measurement['near_m'] <= r['range_m'] <= measurement['far_m'])

    def summary(self):
        return dict(frames=self.frames, negative_frames=self.background, objects=self.objects,
                    detections=self.hits, matched=self.matched, misses=self.objects-self.matched,
                    false_detections=self.hits-self.matched, precision=_fraction(self.matched,self.hits),
                    recall=_fraction(self.matched,self.objects),
                    label_agreement_given_match=_fraction(self.correct, self.matched),
                    mean_detection_score=_fraction(sum(self.scores), len(self.scores)),
                    unique_frames=self.unique, linked_transitions=self.links,
                    identity_switches=self.switches if self.links else None,
                    frames_without_unique_match_after_acquisition=self.lost,
                    same_id_after_gap=self.reacquired, stereo=_range_summary(self.errors, self.covered))


def _range_summary(errors, covered):
    n = len(errors)
    return dict(estimates=n, bias_m=_fraction(sum(errors), n),
                mae_m=_fraction(sum(map(abs, errors)), n),
                worst_m=round(max(map(abs, errors)), 4) if n else None,
                within_half_pixel_envelope=_fraction(covered, n))


def _picks(seed, frames, samples):
    if type(frames) is not int or not 1 <= frames <= 10000:
        raise ValueError('Specify 1 to 10000 audit frames.')
    if samples is None:
        behaviour = profile(seed)['behaviour']
        return [(i/10, _scene().path(i/10, behaviour)) for i in range(frames)]
    rows = []
    for t, xyz in samples:
        if not math.isfinite(t) or t < 0 or rows and t <= rows[-1][0]:
            raise ValueError('Camera sample times must increase, without repeats.')
        rows.append((float(t), None if xyz is None else _sample(xyz, t)))
    if not rows:
        raise ValueError('No samples. Use (time, None) for background frames.')
    if frames == 1:
        return [rows[0]]
    if len(rows) <= frames:
        return rows
    return [rows[round(i*(len(rows)-1)/(frames-1))] for i in range(frames)]


def audit(seed, frames=12, model=None, samples=None, *, save=None):
    """Score sampled PX4 FRD geometry or a standalone synthetic trajectory.

    No report is a flight pass. If model is omitted, no YOLO claims are made.
    A model object may be reused across multiple calls. It maintains no IDs.
    """
    import cv2
    import numpy as np
    cv2.setNumThreads(1)
    scene = profile(seed)
    picks = _picks(seed, frames, samples)
    if save is not None:
        save = Path(save)
        save.mkdir(parents=True,exist_ok=False)
    score, yolo = _Score(), _Score()
    rendered = dropped = late = covered = 0
    errors, timing = [], []
    digest = hashlib.sha256()
    for i, (elapsed, xyz) in enumerate(picks):
        transport = _transport(scene, elapsed)
        if transport['dropped']:
            score.previous = yolo.previous = None
            dropped += 1
            continue
        if transport['delay_s'] > .35:
            late += 1
        left,right,truth = render(xyz, elapsed, seed)
        rendered += 1
        digest.update(left)
        digest.update(right)
        if save is not None:
            if not cv2.imwrite(str(save/f'stereo-{i:04d}.png'), np.hstack((left, right))):
                raise OSError('Could not write stereo pair')
            (save/f'labels-{i:04d}.json').write_text(json.dumps(dict(
                elapsed_s=elapsed, truth=truth, **transport), allow_nan=False,indent=2)+'\n')
        # Stereo with reference crops isolates disparity error from detection
        # error. Only image pixels and a left crop enter the correspondence.
        for r in truth:
            m = _distance((left,right),dict(box=r['box'],score=1.),transport)
            if m['distance_m'] is not None:
                errors.append(m['distance_m']-r['range_m'])
                covered += int(m['near_m'] <= r['range_m'] <= m['far_m'])
        score.step(_baseline(left), truth, (left,right), transport)
        if model is not None:
            begin = time.perf_counter()
            hits = model.predict(left, elapsed)
            timing.append(time.perf_counter()-begin)
            yolo.step(hits, truth, (left,right), transport)
    detector = None
    if model is not None:
        detector = dict(label=model.label, sha256=model.digest, inference_calls=len(timing),
                        mean_inference_ms=_fraction(1000*sum(timing),len(timing)),
                        **yolo.summary())
        # Drawn birds have no verified species. A category match cannot
        # validate the biological label a custom model assigns to them.
        detector['label_agreement_given_match'] = None
    return dict(profile=scene, geometry='PX4 samples' if samples is not None else 'synthetic path',
                requested=len(picks), rendered=rendered, dropped=dropped, delayed=late,
                stereo_sha256=digest.hexdigest() if rendered else None,
                reference_crop_stereo=_range_summary(errors,covered),
                contrast_baseline=dict(score.summary(), label_agreement_given_match=None), yolo=detector)


def _annotations(path):
    if path is None:
        return {}
    labels = json.loads(Path(path).read_text(encoding='utf-8'))
    rows = {}
    if not isinstance(labels, list) or not labels:
        raise ValueError('Provide a list of annotated frames.')
    for row in labels:
        if not isinstance(row, dict):
            raise ValueError('Expected a frame number and an array of birds.')
        k, birds = row.get('frame'), row.get('birds')
        if type(k) is not int or k < 0 or k in rows or not isinstance(birds, list):
            raise ValueError('Each annotated frame must be unique and nonnegative.')
        identifiers = set()
        for bird in birds:
            if not isinstance(bird, dict):
                raise ValueError('Expected a bird annotation.')
            identity, label = bird.get('id'), bird.get('label')
            box, distance = bird.get('box'), bird.get('range_m')
            if (type(identity) is not int or identity < 0 or identity in identifiers
                    or not isinstance(label, str) or not label.strip()
                    or not isinstance(box, list) or len(box) != 4
                    or not all(type(v) is int for v in box)
                    or not (0 <= box[0] < box[2] and 0 <= box[1] < box[3])
                    or (distance is not None and
                        (type(distance) not in (int,float) or not math.isfinite(distance) or distance <= 0))):
                raise ValueError(f'Invalid reference bird in frame {k}.')
            identifiers.add(identity)
        rows[k] = birds
    return rows


def audit_clip(path, model, frames=None, annotations=None, calibration=None):
    """Evaluate an independently labelled local clip, without simulated truth.

    A JSON list can specify a subset of frames. A blank list of birds on an
    explicitly annotated frame is a negative example. Unlabelled frames have
    unknown content and are never scored as negatives.
    """
    if frames is not None and (type(frames) is not int or frames < 1):
        raise ValueError('A positive frame limit is required.')
    path = Path(path)
    if not path.is_file() or model is None:
        raise ValueError('Provide a local recording and a loaded detector.')
    _app()
    from capture_device import Capture
    from model_catalog import file_digest
    rig = None
    if calibration:
        from calibrate_pair import load_rig
        rig = load_rig(calibration)
    labels = _annotations(annotations)
    score = _Score()
    processed = detections = measured = 0
    references = 0
    latencies = []
    selected, selected_correct = 0, 0
    with Capture(source=path) as clip:
        while frames is None or processed < frames:
            frame = clip.read()
            if frame is None:
                break
            left, right = rig.split(frame.bgr) if rig else (frame.bgr, None)
            start = time.perf_counter()
            hits = model.predict(left, frame.time_s)
            latencies.append(time.perf_counter()-start)
            processed += 1
            detections += len(hits)
            depth = rig.estimate(left,right,hits[0]['box']) if rig and len(hits)==1 else None
            measured += int(depth is not None)
            targets = labels.pop(frame.index, None)
            if targets is None:
                score.previous = score.last_visible = None
                continue
            if any(r['box'][2] > left.shape[1] or r['box'][3] > left.shape[0] for r in targets):
                raise ValueError('Reference outside the left frame.')
            score.step(hits, targets)
            references += sum(r.get('range_m') is not None for r in targets)
            matches = _matches(hits,targets)
            is_selected = lambda r: r['label'].strip().casefold() == model.label.casefold()
            selected += sum(map(is_selected, targets))
            selected_correct += sum(map(is_selected, matches.values()))
            if depth and 0 in matches and matches[0].get('range_m') is not None:
                reference = matches[0]['range_m']
                score.errors.append(depth.range_m-reference)
                score.covered += int(depth.near_m <= reference <= depth.far_m)
    if labels:
        raise ValueError('Some annotations were not decoded. Check clip length and frame limit.')
    evidence = score.summary() if annotations else None
    if evidence is not None:
        evidence['stereo']['within_app_envelope'] = evidence['stereo'].pop('within_half_pixel_envelope')
        evidence.update(selected_label=model.label, selected_references=selected,
                        selected_precision=_fraction(selected_correct, score.hits),
                        selected_recall=_fraction(selected_correct, selected),
                        reference_ranges=references,
                        range_coverage=_fraction(len(score.errors),references))
    return dict(scope='Local file replay, one selected class, no flight interface',
                frames=processed, detections=detections, stereo_estimates=measured,
                mean_inference_ms=_fraction(1000*sum(latencies),len(latencies)),
                model_sha256=model.digest, label=model.label, clip_sha256=file_digest(path),
                labels_sha256=file_digest(annotations) if annotations else None,
                calibration_sha256=file_digest(calibration) if calibration else None,
                evidence=evidence)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--seed',type=int)
    source.add_argument('--clip',type=Path, help='Local recorded video file')
    parser.add_argument('--frames',type=int)
    parser.add_argument('--save',type=Path, help='New directory for rendered stereo pairs and labels')
    parser.add_argument('--annotations',type=Path, help='Independent clip reference JSON')
    parser.add_argument('--calibration',type=Path, help='Side-by-side clip calibration JSON')
    parser.add_argument('--trusted-weights',type=Path, help='Trusted local .pt checkpoint, can execute code')
    parser.add_argument('--label',default='bird')
    parser.add_argument('--tiles',action='store_true',help='Whole image plus four overlapping crops')
    args=parser.parse_args()
    if args.clip and (args.save or not args.trusted_weights):
        parser.error('Clip replay requires --trusted-weights and cannot use --save.')
    if not args.clip and (args.annotations or args.calibration):
        parser.error('Use independent references and calibration with --clip.')
    model = load_model(args.trusted_weights,args.label) if args.trusted_weights else None
    if args.tiles:
        if model is None:
            parser.error('Tile inference requires local --trusted-weights')
        from tiles55 import TiledDetector
        model=TiledDetector(model)
    if args.clip:
        result = audit_clip(args.clip,model,args.frames,args.annotations,args.calibration)
    else:
        result = audit(args.seed or 0,12 if args.frames is None else args.frames,model,save=args.save)
    result['detector_passes_per_frame']=5 if args.tiles else 1 if model is not None else 0
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
