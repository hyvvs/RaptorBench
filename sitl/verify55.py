"""Rebuild the 5.5 report from the archived inputs and check the published files.

No PX4 process, image generation, network access or model weights are needed.
This verifies aggregation, not the contents of the original flight logs.
"""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import approach55
import ledger55
import results55
import wind_matrix


HERE = Path(__file__).resolve().parent
REPORTS = ('evidence55.json', 'results55.csv', 'images55.csv', 'Flight_study55.html',
           'overview55.svg', 'coverage55.svg', 'Camera55.md', 'Landing55.md',
           'wind55repeat.svg')


def rebuild(source, out, work):
    """Use only the second regression run. Never merge cases across attempts."""
    ledger55.restore(source/'records55', work)
    regression = source/'wind55repeat.json'
    summary = results55.export(regression, source/'speed55repeat.json', work/'expanded',
                               work/'scenes', work/'views', source/'lidar55.jsonl', out)
    report = results55.load(regression)
    matrix = wind_matrix.render(report)
    (out/'wind55repeat.svg').write_text(matrix, encoding='utf-8')
    surfaces = (results55.load(p) for p in sorted((work/'expanded').glob('case-*/record.json')))
    study = approach55.analyse([results55.load(source/'wind54.json'),report],surfaces)
    (out/'Landing55.md').write_text(approach55.markdown(study).rstrip()+'\n',encoding='utf-8')
    return summary


def compare(source, out):
    changed = [name for name in REPORTS if not (source/name).is_file()
               or (source/name).read_bytes() != (out/name).read_bytes()]
    if changed:
        raise ValueError('Missing or changed reports: '+', '.join(changed))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--export', type=Path, help='Write a new directory instead of comparing files')
    args = parser.parse_args()
    with TemporaryDirectory() as work:
        root = Path(work)
        out = args.export or root/'results'
        out.mkdir()
        summary = rebuild(HERE, out, root/'inputs')
        print(f"{summary['attempts']} cases, {summary['logs']} unique logs, "
              f"{summary['flight_passes']} flight passes, {summary['ground_passes']} ground passes")
        if args.export:
            print('Reports written to', out)
        else:
            compare(HERE, out)
            print(f'All {len(REPORTS)} published outputs matched byte for byte.')


if __name__ == '__main__':
    main()
