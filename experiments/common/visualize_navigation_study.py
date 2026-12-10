#!/usr/bin/env python3
"""Portable, offline navigation experiment atlas. No experiment or thesis is modified.

Collect analyzed trials once, then regenerate from the exported data bundle:
  python3 experiments/common/visualize_navigation_study.py --help
  python3 .../visualize_navigation_study.py --bundle REPORT/data --output NEW_REPORT

Dots are individual recorded trials; short bars are means, whiskers are observed
ranges, not confidence intervals. Failed runs are retained in outcome panels and
excluded only from explicitly labeled successful-arrival time distributions.
"""
import argparse
import csv
import datetime
import gzip
import hashlib
import html
import json
import shutil
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patheffects as pe
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Polygon, Rectangle
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
COLORS = dict(mppi='#C84B31', mpc_d_cbf='#8064A2', cv_hard='#6B7280',
              frs_hard='#937A43', frs_soft='#0D9488', soft_time='#0D9488',
              slash='#0F4C81', frs_joint='#0F4C81', full='#0F4C81',
              adaptive='#0F4C81', fixed_nominal='#C84B31', fixed_low='#0D9488')
LABELS = dict(mppi='MPPI', mpc_d_cbf='MPC-D-CBF', cv_hard='CV-Hard',
              frs_hard='FRS-Hard', frs_soft='Soft-Time', soft_time='Soft-Time',
              slash='HAVEN-Planner', frs_joint='HAVEN-Planner', full='HAVEN-Planner',
              adaptive='自适应高度', fixed_nominal='固定正常高度', fixed_low='固定低高度')
STATIC = ['mppi', 'slash']
DYNAMIC = ['mppi', 'mpc_d_cbf', 'frs_hard', 'frs_soft', 'frs_joint']
INDOOR = ['cv_hard', 'frs_hard', 'soft_time', 'full']
HEIGHT = ['adaptive', 'fixed_nominal', 'fixed_low']
MARKERS = ['s', 'v', '^', 'D', 'o']
METHOD_MARKERS = dict(mppi='s', slash='o', mpc_d_cbf='v', cv_hard='v',
                      frs_hard='^', frs_soft='D', soft_time='D', frs_joint='o', full='o')
STATUS_COLORS = dict(success='#0F4C81', collision='#C84B31', timeout='#D4A24C',
                     startup_no_motion='#8064A2', other='#9CA3AF')
STATUS_LABELS = dict(success='到达', collision='碰撞', timeout='超时',
                     startup_no_motion='未起步', other='其他未完成')
HATCHES = dict(success='', collision='///', timeout='..', startup_no_motion='xx', other='')


def read(path):
    return json.loads(Path(path).read_text())


def write(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2,
                                   default=lambda x: x.item()) + '\n')


def dump_csv(path, rows):
    if not rows:
        return
    keys = list(dict.fromkeys(k for row in rows for k in row))
    with Path(path).open('w', newline='', encoding='utf-8-sig') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows({k: (json.dumps(v, ensure_ascii=False) if isinstance(v, (list, dict)) else v)
                     for k, v in row.items()} for row in rows)


def font_style(cjk=None, latin=None):
    # Matplotlib reads only the first face of some system TTC collections.
    # Prefer the repository's standalone SC font, or the portable report font.
    for p in [ROOT / 'experiments/benchmarks/dynamic_dynabarn/plot_fonts/NotoSerifCJKSC.ttf',
              Path(__file__).resolve().parent / 'fonts/NotoSerifCJKSC.ttf']:
        if p.is_file():
            font_manager.fontManager.addfont(str(p))
    names = {x.name for x in font_manager.fontManager.ttflist}
    cjk = cjk or next((n for n in ['SimSun', 'Songti SC', 'Noto Serif CJK SC',
                                  'Noto Sans CJK SC'] if n in names), None)
    latin = latin or ('Times New Roman' if 'Times New Roman' in names else 'DejaVu Serif')
    if not cjk:
        raise RuntimeError('Install SimSun/Songti SC/Noto Serif CJK SC for Chinese figures')
    # Apple's Songti TTC starts with the Black face. Matplotlib can silently
    # embed that face even for normal-weight text. Extract the regular SC face
    # to this user's cache; never redistribute the proprietary font file.
    songti = Path('/System/Library/Fonts/Supplemental/Songti.ttc')
    regular_face = None
    if cjk == 'Songti SC' and songti.is_file():
        from fontTools.ttLib import TTCollection
        regular_face = Path(matplotlib.get_cachedir())/'haven_font_faces/SongtiSC-Regular.ttf'
        regular_face.parent.mkdir(parents=True, exist_ok=True)
        if not regular_face.exists():
            collection = TTCollection(songti)
            face = next(f for f in collection.fonts
                        if f['name'].getDebugName(6) == 'STSongti-SC-Regular')
            face.save(regular_face)
            collection.close()
        font_manager.fontManager.addfont(str(regular_face))
        font_manager.fontManager.ttflist[:] = [f for f in font_manager.fontManager.ttflist
            if f.name != cjk or Path(f.fname).resolve() == regular_face.resolve()]
    plt.rcParams.update({'font.family': [latin, cjk], 'font.size': 9,
        'axes.labelsize': 9.5, 'xtick.labelsize': 8.5, 'ytick.labelsize': 8.5,
        'legend.fontsize': 8, 'axes.titlesize': 10.5, 'figure.facecolor': 'white',
        'axes.facecolor': 'white', 'axes.spines.top': False, 'axes.spines.right': False,
        'axes.edgecolor': '#374151', 'axes.linewidth': .8, 'axes.unicode_minus': False,
        'pdf.fonttype': 42, 'ps.fonttype': 42, 'savefig.facecolor': 'white',
        'mathtext.fontset': 'dejavuserif', 'legend.frameon': False})
    return {'chinese': cjk, 'chinese_face': 'STSongti-SC-Regular' if regular_face else cjk,
            'latin_digits': latin,
            'selection': 'SimSun/Times New Roman preferred; installed serif fonts used as fallback'}


def decorate(ax, grid='both'):
    ax.set_axisbelow(True)
    ax.grid(axis=grid, color='#E5E7EB', ls='--', lw=.6, alpha=.8)
    ax.tick_params(length=3, width=.7)


def subtitle(ax, text, y=-.25):
    ax.text(.5, y, text, ha='center', va='top', transform=ax.transAxes, fontsize=10.5)


def handles(methods):
    return [Line2D([], [], c=COLORS[m], marker=METHOD_MARKERS.get(m, 'None'), ms=4,
                   lw=1.8 if m in ['slash', 'frs_joint', 'full'] else 1.3,
                   label=LABELS[m]) for i, m in enumerate(methods)]


def place_legend(fig, *args, **kwargs):
    # Also works with Matplotlib 3.6, which lacks 'outside upper center'.
    if kwargs.get('loc') == 'outside upper center':
        kwargs.update(loc='upper center', bbox_to_anchor=(.5, 1.0))
        engine = fig.get_layout_engine()
        if engine is not None:
            engine.set(rect=(0, 0, 1, 1-min(.16, .58/fig.get_figheight())))
    return fig.legend(*args, **kwargs)


class Atlas:
    def __init__(self, out):
        self.out = out
        self.entries = []
        (out / 'figures').mkdir(parents=True, exist_ok=True)
        (out / 'panels').mkdir(exist_ok=True)

    def save(self, fig, name, title, caption, axes=()):
        # A PDF per figure and cropped independent panels support LaTeX assembly.
        for ext in ['png', 'pdf']:
            fig.savefig(self.out / 'figures' / f'{name}.{ext}', dpi=300, bbox_inches='tight')
        if len(axes):
            fig.canvas.draw()
            renderer = fig.canvas.get_renderer()
            for i, ax in enumerate(axes):
                box = ax.get_tightbbox(renderer).transformed(fig.dpi_scale_trans.inverted())
                box = box.expanded(1.025, 1.04)
                for ext in ['png', 'pdf']:
                    fig.savefig(self.out / 'panels' / f'{name}_{chr(97+i)}.{ext}',
                                dpi=300, bbox_inches=box)
        plt.close(fig)
        self.entries.append(dict(name=name, title=title, caption=caption))


def collect(study, height, previous, output, include_history=False):
    """Copy only portable measurements; bags, simulator state and maps stay put."""
    data = output / 'data'
    data.mkdir(parents=True, exist_ok=False)
    manifest = read(study / 'manifest.json')
    progress = read(study / 'progress.json')
    assert progress.get('finished_utc') and len(progress['completed']) == 78
    sources = []
    exported = study.parent / 'paper_package/code/ch5_navigation_validation_20261208/data'
    for name in ['static_results.json', 'dynamic_results.json', 'indoor_results.json']:
        src = study / 'analysis' / name
        shutil.copy2(src, data / name)
        sources.append(src)
    for name in ['static_traces.npz', 'dynamic_traces.npz', 'process_data.npz',
                 'response.csv', 'indoor_stage_selection.json', 'representative_summary.json']:
        src = exported / name
        shutil.copy2(src, data / name)
        sources.append(src)
    shutil.copy2(height / 'report/results.json', data / 'height_results.json')
    sources.append(height / 'report/results.json')
    cfg = read(height / 'protocol.json')
    write(data / 'height_protocol.json', cfg)
    traces = []
    for row in read(data / 'height_results.json'):
        run = height / f"{row['policy']}_{row['repeat']}"
        s = read(run / 'summary.json')
        t = np.atleast_1d(np.genfromtxt(run / 'simulation/truth.csv', delimiter=',', names=True))
        start = s['goal_sent'] - 1
        traces.append(dict(policy=row['policy'], repeat=row['repeat'], summary=row,
                           t=t['t'] - start, columns={k: t[k] for k in t.dtype.names}))
        sources += [run / 'summary.json', run / 'simulation/truth.csv']
    np.savez_compressed(data / 'height_traces.npz', traces=np.array(traces, dtype=object))
    old = {}
    if include_history and previous and previous.exists():
        for kind in ['static', 'dynamic', 'indoor']:
            p = previous / f'{kind}_results.json'
            if p.exists():
                old[kind] = read(p)
                sources.append(p)
    write(data / 'historical_formal.json', old)
    # All previous benchmark cohorts are catalogued, not pooled into current results.
    catalog = []
    for kind, directory in ([('static', ROOT / 'experiments/benchmarks/static_barn/results'),
                            ('dynamic', ROOT / 'experiments/benchmarks/dynamic_dynabarn/results')]
                            if include_history else []):
        for group in sorted(directory.iterdir()):
            if not group.is_dir():
                continue
            paths = sorted(group.glob('*_world_*_trial_*.json')) if kind == 'static' else sorted(group.glob('*/result.json'))
            for p in paths:
                d = read(p)
                catalog.append(dict(kind=kind, group=group.name,
                    method=d.get('method', d.get('mode', p.parent.name.split('_phase_')[0])),
                    status=d.get('status', 'unknown'), world=d.get('world'),
                    elapsed_s=d.get('elapsed_sim_s', d.get('sim_elapsed_s')),
                    protocol=d.get('protocol', d.get('scope', 'unrecorded')),
                    configuration_sha256=d.get('configuration_sha256', ''),
                    source_result=str(p.relative_to(ROOT)), sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
    write(data / 'historical_catalog.json', catalog)
    audit = []
    cohorts = [('迁移初版（未完成）', 'haven_20261208_formal'),
               ('边界修复中间版', 'haven_20261208_visibility_check'),
               ('修复回归', 'haven_20261208_cached_check'),
               ('当前正式', manifest['group'])]
    for label, group in cohorts:
        for row in catalog:
            if row['kind'] == 'static' and row['group'] == group and row['method'] == 'slash':
                audit.append(dict(stage=label, **row))
    write(data / 'startup_audit.json', audit)
    write(data / 'provenance.json', dict(
        created_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        formal_study=str(study), formal_manifest=manifest,
        height_protocol=cfg, formal_count=78, height_count=len(traces),
        historical_formal_label='此前论文结果（2026-11-17）',
        historical_scope='Separate versions; indoor minimum leg height changed from 0.13 to 0.14 m. No pooled estimate or causal version-effect claim.',
        samples='Every trial shown; mean/range marks are descriptive, not confidence intervals.',
        timings='BARN/DynaBARN: movement-start timing; indoor and height: goal-dispatch timing. Never pool across tasks.',
        source_files={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}))
    return data


def outcomes(ax, rows, methods):
    x = np.arange(len(methods))
    bottom = np.zeros(len(methods))
    for state in ['success', 'collision', 'timeout', 'startup_no_motion', 'other']:
        n = np.array([sum((r['status'] == state if state != 'other' else
                         r['status'] not in STATUS_COLORS) for r in rows if r['method'] == m) for m in methods])
        if not n.any():
            continue
        ax.bar(x, n, bottom=bottom, width=.6, color=STATUS_COLORS[state],
               label=STATUS_LABELS[state], edgecolor='white', lw=.65, hatch=HATCHES[state])
        for i, v in enumerate(n):
            if v:
                ax.text(i, bottom[i] + v / 2, str(v), ha='center', va='center', color='white', fontsize=9)
        bottom += n
    ax.set_xticks(x, [LABELS[m].replace('HAVEN-Planner', 'HAVEN-\nPlanner').replace('MPC-D-CBF', 'MPC-\nD-CBF') for m in methods])
    ax.set_ylabel('运行次数')
    ax.set_ylim(0, max(bottom) * 1.22)
    ax.set_yticks(np.arange(0, int(max(bottom)) + 1, 2))
    decorate(ax, 'y')


def individual_metric(ax, rows, methods, key, ylabel, successes=False):
    for i, m in enumerate(methods):
        values = [float(r[key]) for r in rows if r['method'] == m and r.get(key) is not None
                  and (not successes or r['status'] == 'success')]
        if not values:
            ax.text(i, .05, '无到达', transform=ax.get_xaxis_transform(), ha='center', fontsize=8, color=COLORS[m])
            continue
        jitter = np.linspace(-.12, .12, len(values)) if len(values) > 1 else [0.]
        ax.vlines(i, min(values), max(values), color=COLORS[m], lw=1.0, alpha=.65)
        ax.scatter(i + np.array(jitter), values, marker=MARKERS[i % len(MARKERS)],
                   s=24, fc='white', ec=COLORS[m], lw=1.1, zorder=4)
        ax.plot([i-.17, i+.17], [np.mean(values)]*2, color=COLORS[m], lw=2., zorder=5)
    ax.set_xticks(range(len(methods)), [LABELS[m].replace('HAVEN-Planner', 'HAVEN-\nPlanner').replace('MPC-D-CBF', 'MPC-\nD-CBF') for m in methods])
    ax.set_ylabel(ylabel)
    ax.set_xlim(-.55, len(methods)-.45)
    decorate(ax, 'y')


def overview(atlas, docs):
    fig, axs = plt.subplots(1, 3, figsize=(12.0, 3.8), constrained_layout=True)
    for ax, kind, methods, tag in zip(axs, ['static', 'dynamic', 'indoor'],
                                     [STATIC, DYNAMIC, INDOOR], ['(a) 静态 BARN · 24 次', '(b) 动态 DynaBARN · 30 次', '(c) 室内全流程 · 24 次']):
        outcomes(ax, docs[kind]['runs'], methods)
        subtitle(ax, tag, -.26)
    place_legend(fig, [Patch(fc=STATUS_COLORS[s], ec='white', hatch=HATCHES[s]) for s in ['success', 'collision', 'timeout']],
               [STATUS_LABELS[s] for s in ['success', 'collision', 'timeout']],
               ncol=3, loc='outside upper center')
    atlas.save(fig, '01_outcome_overview', '正式对比：全部运行的终止状态',
        '三类任务分别统计，不合并成功率。每根柱保留所有计划运行；当前无超时。高度专项单独展示。', axs)


def static_figures(atlas, doc, bundle):
    a = np.load(bundle / 'static_traces.npz', allow_pickle=True)
    traces, geometry = a['traces'], a['geometry'][0]
    fig, axs = plt.subplots(2, 3, figsize=(9.6, 10), constrained_layout=True)
    for ax, world in zip(axs.flat, [0, 6, 12, 18, 36, 54]):
        for x, y, radius in geometry[str(world)]:
            ax.add_patch(Circle((x, y), radius, fc='#D1D5DB', ec='none', zorder=1))
        for m in reversed(STATIC):
            for row in traces:
                if row['method'] != m or row['world'] != world:
                    continue
                p = row['trace']; trial = row['trial']
                ax.plot(p[:, 1], p[:, 2], c=COLORS[m], lw=1.5 if m == 'slash' else 1.15,
                        ls=['-', '--'][trial], zorder=3 if m == 'slash' else 4,
                        path_effects=[pe.Stroke(linewidth=2.2, foreground='white', alpha=.65), pe.Normal()])
                ids = np.linspace(.15 + .03 * STATIC.index(m), .85, 5) * (len(p)-1)
                ax.scatter(p[ids.astype(int), 1], p[ids.astype(int), 2], s=13,
                           marker='o' if m == 'slash' else 's', fc='white', ec=COLORS[m], lw=.8, zorder=6)
        ax.scatter([-2.25], [3], marker='o', s=27, c='#2A9D8F', ec='white', zorder=8)
        ax.scatter([-2.25], [13], marker='*', s=54, c='#9B7A3C', ec='white', zorder=8)
        ax.add_patch(Circle((-2.25, 13), 1, fc='none', ec='#9B7A3C', ls=':', lw=.8))
        ax.set(xlim=(-5.2, .7), ylim=(2.5, 14.2), aspect='equal', xlabel='$x$ / m', ylabel='$y$ / m')
        decorate(ax)
        subtitle(ax, f'地图 {world}', -.13)
    place_legend(fig, handles=handles(STATIC) + [Line2D([], [], c='#6B7280', ls=l, label=f'重复 {i+1}')
               for i, l in enumerate(['-', '--'])], loc='outside upper center', ncol=4)
    atlas.save(fig, '02_static_paths', '静态 BARN：六张地图的全部重复轨迹',
        '同一方法固定颜色，线型区分两次重复，空心符号帮助区分重合轨迹。灰色为场景几何；目标圆半径为评测采用的 1 m。轨迹点未平移或平滑。', list(axs.flat))
    fig, axs = plt.subplots(1, 2, figsize=(9.8, 3.8), constrained_layout=True)
    for ax, key, ylabel, tag in zip(axs, ['arrival_s', 'path_length_m'],
            ['移动后到达时间 / s', '实际路径长度 / m'], ['(a) 同地图的到达时间', '(b) 同地图的路径长度']):
        for i, m in enumerate(STATIC):
            for j, world in enumerate([0, 6, 12, 18, 36, 54]):
                rows = sorted([r for r in doc['runs'] if r['method'] == m and r['world'] == world], key=lambda r: r['trial'])
                values = [r[key] for r in rows if r['status'] == 'success']
                x = j + (i-.5)*.22
                ax.vlines(x, min(values), max(values), color=COLORS[m], lw=1)
                ax.scatter([x-.025, x+.025], values, c=COLORS[m], marker=['s', 'o'][i], s=25, zorder=4)
                ax.plot([x-.07, x+.07], [np.mean(values)]*2, c=COLORS[m], lw=1.8)
        ax.set(xticks=range(6), xticklabels=['0', '6', '12', '18', '36', '54'], xlabel='地图编号', ylabel=ylabel)
        decorate(ax, 'y'); subtitle(ax, tag)
    place_legend(fig, handles=handles(STATIC), loc='outside upper center', ncol=2)
    atlas.save(fig, '03_static_metrics', '静态 BARN：逐地图配对结果',
        '每个点对应一次运行；竖线为两次重复的取值范围，短横线为均值。所有 24 次均到达；不把地图间差异作为算法随机波动。', axs)


def dynamic_figures(atlas, doc, bundle):
    fig, axs = plt.subplots(1, 3, figsize=(13.0, 4.0), constrained_layout=True)
    outcomes(axs[0], doc['runs'], DYNAMIC)
    individual_metric(axs[1], doc['runs'], DYNAMIC, 'arrival_s', '成功运行的移动后用时 / s', True)
    individual_metric(axs[2], doc['runs'], DYNAMIC, 'truth_low_speed_s', '累计低速停留时间 / s')
    for ax, text in zip(axs, ['(a) 全部终止状态', '(b) 成功运行的用时', '(c) 全部运行的低速停留']):
        subtitle(ax, text, -.28)
    place_legend(fig, [Patch(fc=STATUS_COLORS[s], ec='white', hatch=HATCHES[s]) for s in ['success', 'collision']],
               ['到达', '碰撞'], ncol=2, loc='outside upper center')
    atlas.save(fig, '04_dynamic_metrics', '动态 DynaBARN：安全、效率与停留',
        '每方法共 6 次（3 个初相位×2 次重复）。用时仅展示到达者；没有到达的 MPPI 不填零用时。低速停留按原评测阈值统计，不等同于冻结或风险停车。碰撞终止运行的停留时间也保留。', axs)
    traces = np.load(bundle / 'dynamic_traces.npz', allow_pickle=True)['traces']
    fig, axs = plt.subplots(3, 1, figsize=(11, 7.4), constrained_layout=True)
    for ax, phase in zip(axs, [0, 7, 14]):
        for j, m in enumerate(DYNAMIC):
            for row in traces:
                if row['method'] != m or row['phase'] != phase:
                    continue
                p = row['trace']; trial = row['trial']
                ax.plot(p[:, 1], p[:, 2], c=COLORS[m], lw=1.65 if m == 'frs_joint' else 1.0,
                        ls=['-', '--'][trial], alpha=.95, zorder=3 if m == 'frs_joint' else 2)
                ids = (np.array([.23, .63]) + .018*j + .006*trial) * (len(p)-1)
                ax.scatter(p[ids.astype(int), 1], p[ids.astype(int), 2], s=18,
                           marker=MARKERS[j], fc='white', ec=COLORS[m], lw=.8, zorder=5)
                if row['status'] == 'collision':
                    ax.scatter(p[-1, 1], p[-1, 2], marker='x', c=COLORS[m], s=37, lw=1.1, zorder=7)
        ax.scatter([11, -9], [0, 0], c=['#2A9D8F', '#9B7A3C'], marker='*', s=50, zorder=8)
        ax.set(xlim=(-10.4, 12.1), ylim=(-1.75, 1.75), xlabel='$x$ / m', ylabel='$y$ / m')
        ax.set_aspect('equal', adjustable='box')
        decorate(ax); subtitle(ax, f'动态初相位 {phase} s', -.32)
    place_legend(fig, handles=handles(DYNAMIC) + [Line2D([], [], c='#6B7280', ls=l, label=f'重复 {i+1}')
               for i, l in enumerate(['-', '--'])] + [Line2D([], [], c='#6B7280', marker='x', ls='', label='接触终止')],
               loc='outside upper center', ncol=4)
    atlas.save(fig, '05_dynamic_paths', '动态 DynaBARN：不同初相位的全部真实轨迹',
        '每行包含 5 个方法各 2 次重复；叉号为接触终止位置。横纵坐标等比例。轨迹使用仿真真值作离线评价，非导航输入。', axs)


def indoor_figures(atlas, doc, bundle):
    fig, axs = plt.subplots(2, 2, figsize=(10.5, 8), constrained_layout=True)
    for ax, key, ylabel, tag in zip(axs.flat,
            ['arrival_s', 'risk_wait_s', 'min_beam_margin_m', 'longest_risk_wait_s'],
            ['目标下发后到达时间 / s', '累计风险停车时间 / s', '最小横梁包络净空 / m', '最长连续风险停车 / s'],
            ['(a) 通行效率', '(b) 主动让行等待', '(c) 高度通行裕度', '(d) 连续停车时长']):
        for j, m in enumerate(INDOOR):
            for i, speed in enumerate([.18, .22, .26]):
                rr = [r for r in doc['runs'] if r['method'] == m and r['speed'] == speed and r.get(key) is not None]
                vals = [r[key] for r in rr]; x = i + (j-1.5)*.17
                ax.vlines(x, min(vals), max(vals), color=COLORS[m], lw=1.1)
                ax.scatter([x-.02, x+.02], vals, marker=MARKERS[j+1], s=26, c=COLORS[m], zorder=4)
                ax.plot([x-.055, x+.055], [np.mean(vals)]*2, c=COLORS[m], lw=1.8)
        ax.set(xticks=range(3), xticklabels=['0.18', '0.22', '0.26'], xlabel='障碍运动速度 / (m/s)', ylabel=ylabel)
        ax.set_ylim(bottom=0); decorate(ax, 'y'); subtitle(ax, tag, -.25)
    place_legend(fig, handles=handles(INDOOR), ncol=4, loc='outside upper center')
    atlas.save(fig, '06_indoor_comparison', '室内全流程：四种策略、三档障碍速度',
        '共 24 次，全部完成任务。每个点对应一次运行，短横为两次重复均值。风险停车按控制器在线状态定义，不将所有静止时段解释为冻结；本组完整方案并非最快。', list(axs.flat))
    process = np.load(bundle / 'process_data.npz', allow_pickle=True)
    stages = read(bundle / 'indoor_stage_selection.json')
    fig, axs = plt.subplots(1, 4, figsize=(13.2, 4.65), constrained_layout=True)
    for i, (ax, f) in enumerate(zip(axs, process['frames'])):
        for lo, hi in process['static_boxes']:
            beam = lo[2] > .3
            ax.add_patch(Rectangle(lo[:2], *(hi-lo)[:2], fc='#8064A2' if beam else '#D1D5DB',
                                   alpha=.16 if beam else .75, ec='none', zorder=1))
        prior = process['prior']
        ax.scatter(prior[:, 0], prior[:, 1], s=.15, c='#9CA3AF', alpha=.5, rasterized=True)
        path = np.array(f['path']); ax.plot(path[:, 0], path[:, 1], c=COLORS['full'], lw=1.8, zorder=4)
        for tr in f['decision'].get('tracks', []):
            for horizon, alpha in [(1.5, .05), (1., .09), (.5, .14)]:
                _, x, y, hx, hy = min(tr['boxes'], key=lambda b: abs(b[0]-horizon))
                ax.add_patch(Rectangle((x-hx, y-hy), 2*hx, 2*hy, fc='#F59E0B', ec='#D99018', alpha=alpha, lw=.9, zorder=2))
        for o, trail in zip(f['truth'], f['trails']):
            p, half, trail = np.array(o['p']), np.array(o['half']), np.array(trail)
            if len(trail):
                ax.plot(trail[:, 0], trail[:, 1], c='#6B7280', lw=.8, alpha=.7)
            ax.add_patch(Rectangle(p-half, *(2*half), fc='#6B7280', ec='white', lw=.6, zorder=5))
        x, y, yaw = f['pose']; v = np.array([np.cos(yaw), np.sin(yaw)])
        ax.add_patch(Circle((x, y), .31, fc=COLORS['full'], ec='white', lw=.5, zorder=7))
        ax.annotate('', np.array([x, y])+.65*v, (x, y), arrowprops=dict(arrowstyle='->', color=COLORS['full'], lw=1.2), zorder=8)
        for xx, yy, label in [(0, 0, 'A'), (4, 0, 'P'), (4, 4.7, 'B')]:
            ax.plot(xx, yy, 'o', ms=3, mfc='white', mec='#374151', zorder=8)
            ax.annotate(label, (xx, yy), xytext=(5, 5), textcoords='offset points', fontsize=9)
        if i == 2:
            ax.text(.05, .97, f"腿高 {f['base_z']-.0322:.2f} m", transform=ax.transAxes, va='top', fontsize=8.5)
        ax.set(xlim=(-.6, 5.95), ylim=(-1.8, 6.2), aspect='equal', xlabel='$x$ / m', ylabel='$y$ / m')
        decorate(ax); subtitle(ax, f"({chr(97+i)}) {stages['titles'][i]}", -.15)
    place_legend(fig, handles=[Line2D([], [], c=COLORS['full'], lw=1.8, label='机器人实际轨迹'),
               Patch(fc='#6B7280', label='动态障碍物'), Patch(fc='#FEF3C7', ec='#D99018', label='记录的 FRS 矩形'),
               Patch(fc='#8064A2', alpha=.25, label='低横梁')], ncol=4, loc='outside upper center')
    atlas.save(fig, '07_indoor_process', '室内代表运行：四阶段交互与高度调节',
        '按实验前指定的完整方案、0.22 m/s、第 1 次运行取事件帧；FRS 框直接读取记录，未旋转或缩放。蓝色机器人为位置和朝向符号，非 XML 外形；本实验采用理想位姿、射线深度及运动学执行。', axs)
    r = np.genfromtxt(bundle / 'response.csv', delimiter=',', names=True, dtype=None, encoding='utf-8')
    fig, axs = plt.subplots(4, 1, figsize=(9.6, 8), sharex=True, constrained_layout=True)
    for ax, col, ylabel in zip(axs[:3], ['speed_m_s', 'leg_height_m', 'clearance_m'],
                                   ['前进速度 / (m/s)', '腿高 / m', '实体水平净距 / m']):
        ax.plot(r['time_s'], r[col], c=COLORS['full'], lw=1.8)
        ax.set_ylabel(ylabel); decorate(ax)
    axs[1].axhline(.14, c='#C84B31', lw=.8, ls=':', label='机械安全下限 0.14 m')
    axs[1].legend(loc='upper right')
    state_order = ['IDLE', 'TRACKING', 'ALIGNING', 'LOWERING', 'DYNAMIC_SLOW', 'DYNAMIC_WAIT', 'DYNAMIC_SHIELD', 'GOAL_REACHED']
    state_label = ['待规划', '跟踪', '转向', '降身', '风险减速', '风险等待', '近场保护', '到达']
    code = np.array([state_order.index(x) for x in r['state']])
    axs[3].step(r['time_s'], code, where='post', c=COLORS['full'], lw=1.2)
    axs[3].set(yticks=range(len(state_order)), yticklabels=state_label, ylabel='控制状态', xlabel='目标下发后的时间 / s')
    decorate(axs[3])
    for ax in axs:
        for j, t in enumerate(stages['times_since_goal']):
            ax.axvline(t, c='#D99018', ls='--', lw=.7, alpha=.8)
            if ax is axs[0]:
                ax.text(t, 1.01, ['I', 'II', 'III', 'IV'][j], transform=ax.get_xaxis_transform(), ha='center', color='#937A43', fontsize=9)
    atlas.save(fig, '08_indoor_response', '室内代表运行：运动、高度与控制状态',
        'I—IV 对应过程图四个事件帧。水平净距由障碍真值离线计算，控制状态为在线记录。转向和风险停车分开表示；横梁垂向净空见高度对照图。', axs)


def height_figures(atlas, rows, bundle):
    traces = np.load(bundle / 'height_traces.npz', allow_pickle=True)['traces']
    cfg = read(bundle / 'height_protocol.json')['protocol']
    fig, axs = plt.subplots(2, 2, figsize=(10.5, 7.9), constrained_layout=True)
    for row in traces:
        m, repeat, t, c = row['policy'], row['repeat'], row['t'], row['columns']
        active = t >= 0; color = COLORS[m]; ls = ['-', '--'][repeat-1]
        for ax, xx, yy in [(axs[0, 0], c['x'][active], c['base_z'][active]+.34),
                           (axs[0, 1], t[active], c['leg_height'][active]),
                           (axs[1, 0], t[active], c['vx'][active]),
                           (axs[1, 1], t[active], c['cmd_vx'][active])]:
            ax.plot(xx, yy, c=color, ls=ls, lw=1.8 if m == 'adaptive' else 1.3,
                    alpha=1 if repeat == 1 else .75)
    axs[0, 0].plot([2.5, 3.2], [.68, .68], c='#374151', lw=5, solid_capstyle='butt')
    axs[0, 0].axvspan(2.5, 3.2, color='#FEF3C7', alpha=.35, zorder=0)
    axs[0, 0].set(xlabel='实际前进位置 / m', ylabel='保守包络顶部高度 / m')
    axs[0, 1].axhline(.14, c='#6B7280', ls=':', lw=.8)
    axs[0, 1].set(xlabel='目标下发后的时间 / s', ylabel='实际腿高 / m')
    axs[1, 0].set(xlabel='目标下发后的时间 / s', ylabel='实际前进速度 / (m/s)')
    axs[1, 1].set(xlabel='目标下发后的时间 / s', ylabel='前进指令 / (m/s)')
    for ax, tag in zip(axs.flat, ['(a) 位置—包络高度', '(b) 降身与恢复', '(c) 动力学速度响应', '(d) 控制指令']):
        decorate(ax); subtitle(ax, tag)
    place_legend(fig, handles=handles(HEIGHT)+[Line2D([], [], c='#6B7280', ls=l, label=f'重复 {i+1}')
                for i, l in enumerate(['-', '--'])], ncol=5, loc='outside upper center')
    atlas.save(fig, '09_height_response', 'MuJoCo 接触动力学：三种高度策略',
        '6 次运行采用同一预建传感器地图、VINS 与重定位链路；真值仅用于传感器仿真和离线评价。梁底 0.68 m；(a) 为规划保守包络而非精确 CAD 表面。固定正常高度两次无运动指令退出，曲线仍保留。', list(axs.flat))
    fig, axs = plt.subplots(1, 3, figsize=(11.7, 3.7), constrained_layout=True)
    x = np.arange(3)
    for i, key in enumerate(['transit_success', 'full_task_success']):
        counts = [sum(r[key] for r in rows if r['policy'] == m) for m in HEIGHT]
        axs[0].bar(x + (i-.5)*.29, counts, width=.27, color='#0F4C81' if i == 0 else '#0D9488',
                   label='安全通行并停车' if i == 0 else '通行且恢复正常高度',
                   hatch='' if i == 0 else '//', edgecolor='white', lw=.6)
        for xx, n in zip(x+(i-.5)*.29, counts):
            axs[0].text(xx, n+.05, str(n), ha='center', fontsize=8.5)
    axs[0].set(yticks=[0, 1, 2], ylim=(0, 2.7), ylabel='完成次数')
    axs[0].legend(loc='upper center', fontsize=7.5)
    for ax in axs:
        ax.set_xticks(x, [LABELS[m] for m in HEIGHT]); decorate(ax, 'y')
    for i, m in enumerate(HEIGHT):
        rr = [r for r in rows if r['policy'] == m]
        vals = [r['final_goal_error_m'] for r in rr]
        axs[1].scatter([i-.035, i+.035], vals, c=COLORS[m], s=26)
        vals = [r['min_envelope_clearance_m'] for r in rr if r['min_envelope_clearance_m'] is not None]
        if vals:
            axs[2].scatter(np.linspace(i-.035, i+.035, len(vals)), vals, c=COLORS[m], s=26)
        else:
            axs[2].text(i, .05, '未进入梁下', transform=axs[2].get_xaxis_transform(), ha='center', fontsize=8)
    axs[1].axhline(cfg['goal_tolerance_m'], c='#6B7280', ls=':', lw=.9, label='终点阈值 0.25 m')
    axs[1].set_ylabel('真实终点误差 / m'); axs[1].legend(fontsize=7.5)
    axs[2].axhline(cfg['required_clearance_m'], c='#6B7280', ls=':', lw=.9, label='所需净空 0.03 m')
    axs[2].set(ylabel='梁下最小包络净空 / m', ylim=(0, .17)); axs[2].legend(fontsize=7.5)
    for ax, title in zip(axs, ['(a) 通行与高度恢复分别评价', '(b) 所有运行的终点误差', '(c) 实际进入梁下的净空']):
        subtitle(ax, title, -.25)
    atlas.save(fig, '10_height_outcomes', '高度专项：通行、恢复与几何评价',
        '固定低高度通行成功但按设计不恢复高度，不将其表述为导航失败。未进入梁下的运行不填零净空；所有 6 次均无接触。', axs)


def version_figures(atlas, docs, previous):
    if not previous:
        return
    fig, axs = plt.subplots(2, 3, figsize=(12.6, 7.4), constrained_layout=True)
    for col, (kind, methods, title) in enumerate(zip(['static', 'dynamic', 'indoor'], [STATIC, DYNAMIC, INDOOR], ['静态 BARN', '动态 DynaBARN', '室内全流程'])):
        for j, m in enumerate(methods):
            for version, doc in enumerate([previous[kind], docs[kind]]):
                rr = [r for r in doc['runs'] if r['method'] == m]
                ok = [r for r in rr if r['status'] == 'success']
                pos = j + (version-.5)*.22
                axs[0, col].scatter(pos, len(ok)/len(rr)*100, c=COLORS[m] if version else 'white',
                                   ec=COLORS[m], marker='o' if version == 0 else 's', s=42, lw=1.2, zorder=4)
                times = [r['arrival_s'] for r in ok]
                if times:
                    axs[1, col].vlines(pos, min(times), max(times), color=COLORS[m], lw=.9, alpha=.65)
                    axs[1, col].scatter(pos, np.mean(times), fc=COLORS[m] if version else 'white',
                                       ec=COLORS[m], marker='o' if version == 0 else 's', s=38, zorder=4)
        for row in range(2):
            ax = axs[row, col]
            ax.set_xticks(range(len(methods)), [LABELS[m].replace('HAVEN-Planner', 'HAVEN-\nPlanner').replace('MPC-D-CBF', 'MPC-\nD-CBF') for m in methods])
            decorate(ax, 'y')
            subtitle(ax, title, -.25)
        axs[0, col].set(ylim=(-6, 108), yticks=[0, 50, 100], ylabel='到达率 / %')
        axs[1, col].set_ylabel('成功运行的用时 / s')
    place_legend(fig, handles=[Line2D([], [], marker='o', mfc='white', mec='#374151', ls='', label='此前论文记录'),
                        Line2D([], [], marker='s', c='#374151', ls='', label='当前正式记录')],
               ncol=2, loc='outside upper center')
    atlas.save(fig, '11_version_review', '此前论文与当前正式结果：分版本核对',
        '两版各 78 次，分别计算，未合并样本。此前使用旧规划器接入，当前统一至 HAVEN；室内最低腿高从 0.13 m 改为 0.14 m。因此本图用于版本核对，差异不能归因于某一个改动。用时竖线为成功记录范围，符号为均值。', list(axs.flat))


def startup_figure(atlas, audit):
    stages = list(dict.fromkeys(r['stage'] for r in audit))
    cells = [(w, trial) for w in [0, 6, 12, 18, 36, 54] for trial in [0, 1]]
    fig, ax = plt.subplots(figsize=(11.5, 3.7), constrained_layout=True)
    for i, stage in enumerate(stages):
        for j, (world, trial) in enumerate(cells):
            rr = [r for r in audit if r['stage'] == stage and r['world'] == world and
                  f'_trial_{trial}.json' in r['source_result']]
            row = rr[0] if rr else None
            color = STATUS_COLORS.get(row['status'], STATUS_COLORS['other']) if row else '#F3F4F6'
            ax.add_patch(Rectangle((j-.46, i-.34), .92, .68, fc=color, ec='white'))
            if row:
                label = STATUS_LABELS.get(row['status'], '未完成')
                ax.text(j, i, label, color='white', ha='center', va='center', fontsize=8)
            else:
                ax.text(j, i, '—', color='#9CA3AF', ha='center', va='center')
    ax.set(xlim=(-.6, len(cells)-.4), ylim=(len(stages)-.5, -.6),
           yticks=range(len(stages)), yticklabels=stages,
           xticks=range(len(cells)), xticklabels=[f'{w}\n重复 {t+1}' for w, t in cells], xlabel='地图编号与重复编号')
    ax.tick_params(length=0); ax.spines[['left', 'bottom']].set_visible(False)
    atlas.save(fig, '12_startup_audit', '修复过程留档：已执行条件的终止状态',
        '空白表示未运行，不视为成功或失败；各行版本及运行数量不同，不合并统计或计算改进百分比。迁移初版中止的 10 次保留。当前正式行包含 12 次 HAVEN 运行。')


def gallery(atlas, docs, height, bundle, fonts):
    if shutil.which('pdfunite'):
        subprocess.run(['pdfunite', *[str(atlas.out/'figures'/f"{x['name']}.pdf")
                        for x in atlas.entries], str(atlas.out/'navigation_atlas.pdf')], check=True)
    rows = []
    for kind, doc in docs.items():
        for r in doc['runs']:
            rows.append(dict(task=kind, method=LABELS[r['method']], status=r['status'],
                world=r.get('world'), phase_s=r.get('phase_s'), obstacle_speed=r.get('speed'),
                repeat=r.get('trial', 0)+1, arrival_s=r.get('arrival_s'),
                path_m=r.get('path_m', r.get('path_length_m')), source_result=r.get('source_result')))
    dump_csv(atlas.out / 'current_78_trials.csv', rows)
    dump_csv(atlas.out / 'height_6_trials.csv', height)
    catalog = read(bundle / 'historical_catalog.json') if (bundle/'historical_catalog.json').exists() else []
    dump_csv(atlas.out / 'historical_catalog.csv', catalog)
    old = read(bundle / 'historical_formal.json') if (bundle/'historical_formal.json').exists() else {}
    dump_csv(atlas.out / 'previous_78_trials.csv', [dict(task=k, **r) for k, d in old.items() for r in d['runs']])
    groups = {}
    for row in catalog:
        key = (row['kind'], row['group'], row['method'])
        groups.setdefault(key, []).append(row)
    table_rows = []
    for (kind, group, method), records in sorted(groups.items()):
        counts = [len(records)] + [sum(r['status'] == status for r in records)
                                  for status in ['success', 'collision', 'timeout']]
        counts.append(sum(r['status'] not in ['success', 'collision', 'timeout'] for r in records))
        cells = [kind, group, str(method)] + [str(n) for n in counts]
        table_rows.append('<tr>'+''.join('<td>'+html.escape(v)+'</td>' for v in cells)+'</tr>')
    historical_table = '''<section id="history"><h2>全部基准批次索引</h2>
<p>按任务、批次、方法逐组列出；包含当前正式、旧正式、预检及排障运行。不同配置不合并统计，也不按成功率排序。</p>
<details><summary>展开历史批次与方法（可搜索）</summary>
<input type="search" placeholder="搜索批次或方法" oninput="filterRows(this.value)">
<div style="overflow:auto"><table id="historyTable"><thead><tr><th>任务</th><th>批次</th><th>方法</th><th>运行</th><th>到达</th><th>碰撞</th><th>超时</th><th>其他</th></tr></thead><tbody>'''+''.join(table_rows)+'''</tbody></table></div>
</details></section><script>function filterRows(v){for(const r of document.querySelectorAll('#historyTable tbody tr'))r.hidden=!r.textContent.toLowerCase().includes(v.toLowerCase());}</script>'''
    if not catalog:
        historical_table = ''
    write(atlas.out / 'figure_manifest.json', dict(fonts=fonts, figures=atlas.entries,
        source_bundle='data', current_count=len(rows), height_count=len(height),
        historical_catalog_count=len(catalog), renderer_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()))
    panels = '\n'.join(f'''<section id="{x['name']}"><h2>{html.escape(x['title'])}</h2>
<a href="figures/{x['name']}.png"><img loading="lazy" src="figures/{x['name']}.png" alt="{html.escape(x['title'])}"></a>
<p>{html.escape(x['caption'])}</p><a href="figures/{x['name']}.pdf">PDF 矢量图</a> ·
<a href="figures/{x['name']}.png">300 DPI PNG</a></section>''' for x in atlas.entries)
    nav = ' '.join(f'<a href="#{x["name"]}">{i+1:02d}</a>' for i, x in enumerate(atlas.entries))
    pdf_link = '<a href="navigation_atlas.pdf">完整 PDF 图册</a> · ' if (atlas.out/'navigation_atlas.pdf').exists() else ''
    history_cards = (f'<div><b>78</b>此前论文记录</div><div><b>{len(catalog)}</b>基准归档（含当前）</div>' if old else '')
    history_links = ('<a href="previous_78_trials.csv">此前 78 次 CSV</a> · <a href="historical_catalog.csv">历史基准目录</a> · ' if old else '')
    history_nav = '<a href="#history">批次索引</a>' if catalog else ''
    page = f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>HAVEN 导航实验结果图册</title><style>
body{{margin:0;background:#f5f6f8;color:#253447;font:16px/1.7 Georgia,"Noto Serif CJK SC",serif}}
main{{max-width:1280px;margin:auto;padding:32px 24px}}h1{{font-size:28px;margin-bottom:4px}}h2{{font-size:21px}}
header,section{{background:white;padding:24px 28px;border:1px solid #e5e7eb;border-radius:8px;margin-bottom:22px}}
img{{width:100%;height:auto}}a{{color:#0f4c81}}nav a{{display:inline-block;padding:5px 10px}}.cards{{display:flex;gap:20px;flex-wrap:wrap}}
.cards b{{display:block;color:#0f4c81;font-size:25px}}.cards div{{flex:1;min-width:160px;padding:12px;background:#f8fafc}}
p{{max-width:1100px}}small{{color:#64748b}}code{{font-size:13px}}
table{{border-collapse:collapse;font:12px/1.5 Georgia,serif;width:100%}}td,th{{padding:8px;border-bottom:1px solid #e5e7eb;text-align:left}}
input{{padding:8px;margin:12px 0;width:300px;border:1px solid #d1d5db}}summary{{cursor:pointer}}
</style><main><header><h1>HAVEN 导航实验结果图册</h1><small>2026-12-08 · 当前正式结果与方法对照</small>
<div class="cards"><div><b>78</b>当前正式对比</div><div><b>6</b>接触动力学高度专项</div>{history_cards}</div>
<p>依次查看总体状态、六地图轨迹、逐地图效率、动态安全与停留、室内全流程及高度机制。
每个点对应一次运行；均值和取值范围均为描述统计。未到达者没有“到达时间”，不填零、不用碰撞前时长替代。</p>
<p>静态与动态 BARN 使用 Jackal 二维导航，无腿高控制；室内采用原运动学链路；高度专项采用 MuJoCo 接触动力学、VINS 与地图重定位。
各任务的计时、几何与定位条件分别统计。</p>
<p>{pdf_link}<a href="current_78_trials.csv">当前 78 次 CSV</a> · <a href="height_6_trials.csv">高度 6 次 CSV</a> ·
{history_links}
<a href="figure_manifest.json">图表与字体记录</a> · <a href="data/provenance.json">数据来源</a></p>
<small>绘图字体：中文 {html.escape(fonts['chinese'])}；英文数字 {html.escape(fonts['latin_digits'])}。独立子图见 panels/；整图见 figures/。
静态页面可直接打开，无需启动服务或安装 ROS。</small><nav>{nav}{history_nav}</nav></header>{panels}{historical_table}</main></html>'''
    (atlas.out / 'index.html').write_text(page)
    shutil.copy2(Path(__file__), atlas.out / 'visualize_navigation_study.py')
    font = ROOT / 'experiments/benchmarks/dynamic_dynabarn/plot_fonts/NotoSerifCJKSC.ttf'
    if not font.exists():
        font = Path(__file__).resolve().parent / 'fonts/NotoSerifCJKSC.ttf'
    if font.is_file():
        (atlas.out/'fonts').mkdir(exist_ok=True)
        shutil.copy2(font, atlas.out/'fonts/NotoSerifCJKSC.ttf')
        license_path=Path('/usr/share/doc/fonts-noto-cjk/copyright')
        if license_path.is_file():
            shutil.copy2(license_path,atlas.out/'fonts/Noto_CJK_license.txt')

    write(atlas.out / 'data_sha256.json', {str(p.relative_to(atlas.out)): hashlib.sha256(p.read_bytes()).hexdigest()
                                        for p in bundle.iterdir() if p.is_file()})
    (atlas.out/'REPRODUCE.txt').write_text(
        'Dependencies: Python 3, numpy, matplotlib >= 3.6. No ROS runtime needed.\n'
        'From this folder:\n'
        'python3 visualize_navigation_study.py --bundle data --output ../review_rebuilt --zip\n'
        'Optional font arguments: --cjk-font "Songti SC" --latin-font "Times New Roman"\n'
        'PDF merging is automatic when pdfunite is installed.\n'
        'PNG files use 300 DPI. PDF plots remain vector apart from dense point-cloud dots.\n'
        'panels/ contains independently cropped panels; figures/ contains assembled figures.\n'
        'The recorded mean/range is not a confidence interval.\n'
        'Default output contains the current study only; --include-history is opt-in.\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    default = ROOT / 'output/haven_unified_retest_20261208'
    ap.add_argument('--study', type=Path, default=default / 'formal_v2')
    ap.add_argument('--height-suite', type=Path, default=default / 'height_suite')
    ap.add_argument('--previous', type=Path, default=default / 'mac_plot_template/data')
    ap.add_argument('--bundle', type=Path, help='Regenerate using only the exported data bundle')
    ap.add_argument('--include-history', action='store_true', help='Opt in to historical version review; default is current results only')
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--cjk-font'); ap.add_argument('--latin-font')
    ap.add_argument('--zip', action='store_true', help='Create a portable zip beside the report folder')
    args = ap.parse_args()
    out = args.output.resolve(); out.mkdir(parents=True, exist_ok=False)
    fonts = font_style(args.cjk_font, args.latin_font)
    if args.bundle:
        shutil.copytree(args.bundle.resolve(), out / 'data')
        data = out / 'data'
    else:
        data = collect(args.study.resolve(), args.height_suite.resolve(), args.previous.resolve(), out, args.include_history)
    if not args.include_history:
        for name in ['historical_catalog.json', 'historical_formal.json', 'startup_audit.json']:
            (data/name).unlink(missing_ok=True)
        provenance = read(data/'provenance.json')
        for key in ['historical_formal_label', 'historical_scope']:
            provenance.pop(key, None)
        provenance['source_files'] = {k:v for k,v in provenance['source_files'].items()
                                     if '/mac_plot_template/' not in k}
        provenance['presentation'] = 'Current 78 formal trials and 6 height trials only'
        write(data/'provenance.json', provenance)
    docs = {k: read(data / f'{k}_results.json') for k in ['static', 'dynamic', 'indoor']}
    heights = read(data / 'height_results.json')
    atlas = Atlas(out)
    overview(atlas, docs); print('Rendered overview', flush=True)
    static_figures(atlas, docs['static'], data); print('Rendered static comparison', flush=True)
    dynamic_figures(atlas, docs['dynamic'], data); print('Rendered dynamic comparison', flush=True)
    indoor_figures(atlas, docs['indoor'], data); print('Rendered indoor process/response', flush=True)
    height_figures(atlas, heights, data); print('Rendered height comparison', flush=True)
    if args.include_history:
        version_figures(atlas, docs, read(data / 'historical_formal.json'))
        startup_figure(atlas, read(data / 'startup_audit.json'))
    gallery(atlas, docs, heights, data, fonts)
    if args.zip:
        shutil.make_archive(str(out), 'zip', out.parent, out.name)
    print(out / 'index.html', flush=True)


if __name__ == '__main__':
    main()
