#!/usr/bin/env python3
"""Compare recorded planning costs and certified corridor outcomes (offline only)."""
import argparse
import json
import re
from pathlib import Path
import numpy as np
from analyze_drive_smoothness import read
from analyze_midcourse_heading import geometry


def audit(folder):
    summary, _, metrics = read(folder)
    log = (folder/'planner.log').read_text()
    costs = np.array([float(v) for v in re.findall(r'WHEEL_PLAN_MS ([\d.]+)', log)])
    metrics['planning_ms'] = dict(count=len(costs), mean=float(costs.mean()),
        median=float(np.median(costs)), p95=float(np.percentile(costs,95)), maximum=float(costs.max()))
    metrics['planning_samples_ms'] = costs.tolist()
    metrics['stages_ms'] = [{k:float(v) for k,v in re.findall(r'(\w+)=([\d.]+)',line)}
                           for line in re.findall(r'WHEEL_PROFILE[^\n]+',log)]
    metrics['rejections'] = re.findall(r'WHEEL_REJECT[^\n]+',log)
    metrics['map_digest'] = summary['database_sha256']
    curves = [g for r in json.loads((folder/'trajectories.json').read_text())
              if (g := geometry(r)) is not None]
    metrics['maximum_planned_lateral_deviation_m'] = max(g['max_lateral_deviation_m'] for g in curves)
    return metrics


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--before',type=Path,nargs='+',required=True)
    p.add_argument('--after',type=Path,nargs='+',required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    result=dict(before=[audit(x) for x in a.before],after=[audit(x) for x in a.after],
        scope='Independent sensor-driven dynamics runs on the same saved map and goal. '
              'All recorded planning calls included; desktop wall-clock costs, not ARM timings. '
              'No trajectory smoothing or true-state feedback.')
    result['same_map']=len({x['map_digest'] for key in ['before','after'] for x in result[key]})==1
    (a.output/'corridor_performance.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from visualize_perception import style
    style()
    fig,axes=plt.subplots(1,2,figsize=(8,3),constrained_layout=True)
    for key,label,color in [('before','优化前','#C84B31'),('after','优化后','#0F4C81')]:
        for i,m in enumerate(result[key]):
            y=m['planning_samples_ms']
            axes[0].plot(np.arange(1,len(y)+1),y,color=color,ls='-' if i==0 else '--',
                         marker='o' if i==0 else 's',ms=3,lw=1.3,label=f'{label} {i+1}')
    axes[0].set(xlabel='规划调用序号',ylabel='规划耗时 / ms');axes[0].legend(fontsize=8)
    stages=['search','height_chord','projection','shortcut','timing','finish']
    names=['搜索','高度候选','投影','捷径','时间分配','认证等']
    rows=[s for m in result['after'] for s in m['stages_ms']]
    means=[np.mean([r.get(k,0.) for r in rows]) for k in stages]
    axes[1].bar(np.arange(len(stages)),means,color=['#0F4C81','#2A9D8F','#6B7280','#D49436','#9CA3AF','#C84B31'])
    axes[1].set_xticks(np.arange(len(stages)),names,rotation=25,ha='right')
    axes[1].set_ylabel('优化后平均阶段耗时 / ms')
    for ax in axes:ax.grid(axis='y',color='#E5E7EB',ls='--',lw=.6);ax.set_axisbelow(True)
    for ext in ['png','pdf']:fig.savefig(a.output/f'corridor_performance.{ext}',dpi=300,bbox_inches='tight')
    plt.close(fig)
    for key in ['before','after']:
        for m in result[key]:print(key,Path(m['run']).name,m['planning_ms'],'completed',m['completed'])


if __name__=='__main__':main()
