#!/usr/bin/env python3
"""Save the latest thesis-ready results, plot inputs and figures in a new release.

No historical comparisons, raw bags, duplicate maps or rendering caches are
copied. The resulting bundle can redraw its figures without the original output
tree. Existing releases are never overwritten; Git is not staged or pushed.
"""
import argparse
import csv
import datetime
import hashlib
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[2]


def read(p):
    return json.loads(Path(p).read_text())


def write(p, data):
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n')


def sha(p):
    h = hashlib.sha256()
    with Path(p).open('rb') as f:
        for block in iter(lambda: f.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def csv_table(path, rows):
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fields); w.writeheader(); w.writerows(rows)


def main():
    default = ROOT/'output/haven_unified_retest_20261208'
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--report', type=Path, default=default/'navigation_paper_results_20261208')
    ap.add_argument('--study', type=Path, default=default/'formal_v2')
    ap.add_argument('--height-suite', type=Path, default=default/'height_suite')
    ap.add_argument('--destination', type=Path, required=True)
    args = ap.parse_args()
    source, destination = args.report.resolve(), args.destination.resolve()
    fig = read(source/'figure_manifest.json')
    assert fig['current_count'] == 78 and fig['height_count'] == 6
    assert not fig.get('historical_catalog_count')
    assert len(fig['figures']) == 10
    assert not any(p.name.startswith(('11_', '12_', 'historical_', 'previous_')) for p in source.rglob('*'))
    for name, checksum in read(source/'data_sha256.json').items():
        assert sha(source/name) == checksum, name
    destination.mkdir(parents=True, exist_ok=False)
    shutil.copytree(source, destination/'report', ignore=shutil.ignore_patterns('fonts', '__pycache__', '.DS_Store'))
    (destination/'statistics').mkdir()
    summaries = []
    counts = {}
    for kind in ['static', 'dynamic', 'indoor']:
        p = source/'data'/f'{kind}_results.json'; d = read(p)
        counts[kind] = len(d['runs'])
        shutil.copy2(p, destination/'statistics'/p.name)
        if kind == 'dynamic':
            rows = [dict(method=m, **r) for m, r in d['summary'].items()]
        else:
            rows = [r for r in d['summary'] if kind != 'static' or r['world'] is None]
        for r in rows:
            summaries.append(dict(task=kind, method=r['method'], runs=r['runs'], reached=r['successes'],
                collisions=r['collisions'], timeouts=r['timeouts'], other_failures=r.get('other_failures', 0),
                mean_success_arrival_s=r['mean_success_arrival_s'],
                time_origin='goal_dispatch' if kind == 'indoor' else 'movement_start'))
    heights = read(source/'data/height_results.json'); counts['height'] = len(heights)
    shutil.copy2(source/'data/height_results.json', destination/'statistics/height_results.json')
    for policy in ['adaptive', 'fixed_nominal', 'fixed_low']:
        part = [r for r in heights if r['policy'] == policy]; ok = [r for r in part if r['transit_success']]
        summaries.append(dict(task='height', method=policy, runs=len(part), reached=len(ok),
            collisions=sum(r['contact_samples'] > 0 for r in part),
            full_task_success=sum(r['full_task_success'] for r in part),
            height_recovered=sum(r['height_recovered'] for r in part),
            mean_success_arrival_s=sum(r['arrival_s'] for r in ok)/len(ok) if ok else None,
            time_origin='goal_dispatch'))
    assert counts == dict(static=24, dynamic=30, indoor=24, height=6)
    csv_table(destination/'summary.csv', summaries)
    (destination/'provenance').mkdir()
    for src, name in [(args.study/'manifest.json', 'formal_manifest.json'),
                      (args.study/'progress.json', 'formal_progress.json'),
                      (args.height_suite/'protocol.json', 'height_protocol.json'),
                      (args.height_suite/'run_status.json', 'height_run_status.json')]:
        shutil.copy2(src, destination/'provenance'/name)
    algorithm = read(args.study/'manifest.json')['git_head']
    guide = {
        '01': ('5.3.5 汇总（可选）', '1×3'),
        '02': ('5.3.5.2 静态 BARN', '2×3'), '03': ('5.3.5.2 静态 BARN', '1×2'),
        '04': ('5.3.5.3 动态 DynaBARN', '1×3'), '05': ('5.3.5.3 动态 DynaBARN', '3×1'),
        '06': ('5.3.5.5 室内全流程', '2×2'), '07': ('5.3.5.5 室内全流程', '正文2×2，横版预览1×4'),
        '08': ('5.3.5.5 室内全流程', '4×1'), '09': ('5.3.5.4 高度专项', '2×2'),
        '10': ('5.3.5.4 高度专项（可选）', '1×3')}
    csv_table(destination/'paper_figure_replacement.csv', [dict(
        name=r['name'], title=r['title'], suggested_section=guide[r['name'][:2]][0],
        suggested_layout=guide[r['name'][:2]][1], caption=r['caption'],
        pdf='report/figures/'+r['name']+'.pdf', png='report/figures/'+r['name']+'.png',
        panels_prefix='report/panels/'+r['name']) for r in fig['figures']])
    shutil.copy2(Path(__file__).with_name('verify_navigation_archive.py'), destination/'verify.py')
    shutil.copy2(Path(__file__).with_name('replot_navigation_archive.py'), destination/'reproduce.py')
    write(destination/'manifest.json', dict(schema=1, release=destination.name,
        algorithm_commit=algorithm, created_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        counts=counts, current_total=84, figure_groups=10,
        independent_panels=len(list((destination/'report/panels').glob('*.pdf'))),
        fonts=fig['fonts'], current_only=True,
        scope='Latest formal method comparisons only. No older version comparisons or debugging cohorts.',
        data_scope='Per-run metrics, benchmark trajectories, six height traces, and the prescribed indoor representative. All figure inputs are included.',
        source_roots=dict(report=str(source), study=str(args.study.resolve()), height=str(args.height_suite.resolve())),
        excluded='Original sensor bags, full per-frame intermediate logs, map DBs, repeated PCD maps, rendering caches and system fonts.'))
    (destination/'.gitattributes').write_text('* -text\n')
    (destination/'index.html').write_text('<!doctype html><meta charset="utf-8"><meta http-equiv="refresh" content="0;url=report/index.html"><a href="report/index.html">最新版导航实验图册</a>\n')
    (destination/'README.txt').write_text(f'''最新版导航实验结果：{destination.name}
算法版本：{algorithm}
仅包含当前 78 次正式对比与 6 次高度实验，不包含旧版本对比、排障图或历史结果目录。

先打开 index.html，或 report/navigation_atlas.pdf。
  report/figures/      10 组组合图：300 DPI PNG 和嵌入字体的矢量 PDF
  report/panels/       36 张独立子图，可用 LaTeX 按论文版心重新拼接
  report/data/         全部绘图输入；包含逐次指标与轨迹，无需原 output 目录
  statistics/         静态、动态、室内、高度四类结果 JSON
  summary.csv         最新版各方法汇总；四类任务按各自计时定义分别统计
  report/*trials.csv  78 次正式运行与 6 次高度运行的逐次记录
  paper_figure_replacement.csv  建议章节、排版、图注及对应文件；不预设最终图号
  provenance/         实验冻结配置、代码指纹与完成清单
  manifest.json / CHECKSUMS.sha256  版本、数据范围与逐文件校验

核验：python3 verify.py
重绘：python3 reproduce.py --output ../paper_figures_rebuilt
重绘依赖：numpy、matplotlib>=3.6；字体为环境依赖，Linux 思源宋体集合可自动提取 SC 字面。
Mac 导出使用宋体常规字重与 Times New Roman。PDF 已嵌入字体，可直接用于论文。
正文建议使用独立子图排版，避免缩小整张组合图后字号过小。

这是“论文结果与绘图数据包”，不是全部原始传感器数据包。
不复制 rosbag、地图数据库、完整中间日志及渲染缓存；其位置保留在来源记录中。
重新绘制全部图表不依赖原运行目录；重新执行感知或导航实验仍需工程运行环境与原始输入。
静态/动态 BARN 仅二维导航，无腿高输出；室内为运动学链路；高度专项为 MuJoCo/VINS 链路。
固定正常高度未通过与固定低高度未恢复的结果均保留。未到达者不填零到达时间。
归档不覆盖、不修改论文正文，也不自动提交或推送 Git；新实验另建版本目录。
''')
    lines = [f'{sha(p)}  {p.relative_to(destination).as_posix()}'
             for p in sorted(destination.rglob('*')) if p.is_file()]
    (destination/'CHECKSUMS.sha256').write_text('\n'.join(lines)+'\n')
    print(json.dumps(dict(destination=str(destination), counts=counts, figures=10,
        panels=36, files=len(lines)+1,
        total_mib=sum(p.stat().st_size for p in destination.rglob('*') if p.is_file())/2**20), indent=2))


if __name__ == '__main__':
    main()
