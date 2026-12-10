#!/usr/bin/env python3
"""Redraw a frozen archive into a new folder, without the original output tree."""
import argparse
from contextlib import contextmanager
from pathlib import Path
import runpy
import sys
import tempfile


@contextmanager
def chinese_font():
    from matplotlib import font_manager
    names = {f.name for f in font_manager.fontManager.ttflist}
    if names & {'SimSun', 'Songti SC', 'Noto Serif CJK SC', 'Noto Sans CJK SC'}:
        yield
        return
    # FreeType/Matplotlib may enumerate only the JP face of a system TTC.
    # Select the installed SC face in a temporary file for this process only.
    candidates = [Path('/usr/share/fonts/opentype/noto/NotoSerifCJK-Regular.ttc'),
                  Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')]
    with tempfile.TemporaryDirectory(prefix='navigation_plot_fonts_') as temp:
        for p in candidates:
            if not p.is_file():
                continue
            from fontTools.ttLib import TTCollection
            collection = TTCollection(p)
            face = next((f for f in collection.fonts
                         if 'cjksc-' in (f['name'].getDebugName(6) or '').lower()), None)
            if face is not None:
                target = Path(temp)/'CJK_SC_Regular.ttf'
                face.save(target)
                font_manager.fontManager.addfont(str(target))
                collection.close()
                break
            collection.close()
        yield


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--archive', type=Path, default=Path(__file__).resolve().parent)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--zip', action='store_true')
    args = ap.parse_args()
    archive = args.archive.resolve()
    script = archive/'report/visualize_navigation_study.py'
    if not script.is_file():
        ap.error('Use --archive PATH_TO_RELEASE, or run the packaged reproduce.py')
    sys.argv = [str(script), '--bundle', str(archive/'report/data'), '--output', str(args.output.resolve())]
    if args.zip:
        sys.argv.append('--zip')
    with chinese_font():
        runpy.run_path(str(script), run_name='__main__')


if __name__ == '__main__':
    main()
