#!/usr/bin/env python3
import argparse,collections,json,subprocess,tempfile
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

def configure():
 from fontTools.ttLib import TTCollection
 path=subprocess.check_output(['fc-match','Noto Serif CJK SC','-f','%{file}'],text=True).strip()
 if path.endswith('.ttc'):
  col=TTCollection(path);font=next(f for f in col.fonts if any(n.nameID in (1,16) and 'CJK SC' in n.toUnicode() for n in f['name'].names));dest=Path(tempfile.gettempdir())/'semantic_hold_noto_sc.ttf';font.save(dest);path=str(dest)
 font_manager.fontManager.addfont(path);zh=font_manager.FontProperties(fname=path).get_name()
 plt.rcParams.update({'font.family':['DejaVu Serif',zh],'pdf.fonttype':42,'axes.unicode_minus':False,'font.size':9,'axes.labelsize':9.5,'xtick.labelsize':8.5,'ytick.labelsize':8.5,'legend.fontsize':8.5,'figure.facecolor':'white'})
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path(__file__).resolve().parent/'results');args=ap.parse_args();root=args.root;configure();summary={};fig,axes=plt.subplots(2,2,figsize=(8.1,5.8),sharex='col',constrained_layout=True)
 for col,experiment in enumerate(('natural','controlled_semantic_miss')):
  folder=root/experiment;data={};met={}
  for name in ('base','hold'):
   rows=json.loads((folder/(name+'_tracked.json')).read_text());votes=collections.Counter(r['id'] for r in rows if r['dynamic']);target=votes.most_common(1)[0][0]
   s=sorted({r['time']:r for r in rows if r['id']==target}.values(),key=lambda r:r['time']);data[name]=s
   met[name]=dict(target_id=target,unique_observations=len(s),semantic_missing_observations=sum(r['semantic']!=1 for r in s),grace_observations=sum(r['grace'] for r in s))
  begin=max(next(r['relative_time'] for r in data[n] if r['dynamic']) for n in data);end=min(data[n][-1]['relative_time'] for n in data)
  for index,(name,color,ls) in enumerate([('base','#C84B31',':'),('hold','#0F4C81','-')]):
   s=data[name];duration=0.;gaps=[]
   for left,right in zip(s,s[1:]):
    lo=max(begin,left['relative_time']);hi=min(end,right['relative_time']);dt=hi-lo
    if dt>0 and right['time']-left['time']<=.5 and not left['dynamic']:duration+=dt;gaps.append([lo,hi])
   met[name].update(common_window_s=[begin,end],observed_nondynamic_duration_s=duration,intervals=gaps)
   masked=[r for r in s if 3.1<=r['relative_time']<=3.7 and r['semantic']!=1]
   met[name]['near_event_missing_semantic_samples']=len(masked);met[name]['near_event_missing_semantic_dynamic']=sum(r['dynamic'] for r in masked)
   target='onboard_'+str(met[name]['target_id']);frs=json.loads((folder/(name+'_frs.json')).read_text());t=[];v=[]
   for row in frs:
    t.append(row['relative_time']);v.append(np.linalg.norm(row['velocities'][row['ids'].index(target)]) if target in row['ids'] else np.nan)
   axes[0,col].plot(t,v,color=color,ls=ls,lw=1.4 if name=='base' else 1.9,label='基线' if name=='base' else '语义宽限')
   tx=np.array([r['relative_time'] for r in s]);sy=np.array([r['dynamic'] for r in s]);axes[1,col].step(tx,index+.3*sy,where='post',color=color,ls=ls,lw=1.5)
   grace=np.array([bool(r['grace']) for r in s]);axes[1,col].scatter(tx[grace],np.full(grace.sum(),index+.3),s=18,c='#F59E0B',marker='s',zorder=5)
  for row in range(2):
   ax=axes[row,col];ax.spines[['top','right']].set_visible(False);ax.grid(color='#E5E7EB',ls='--',lw=.6);ax.set_axisbelow(True)
   if col==1:ax.axvspan(3.1,3.55,color='#FEF3C7',alpha=.5,zorder=0)
  axes[0,col].set_title('原始 S1 回放' if col==0 else '受控语义漏检：0.45 s',fontsize=10.5,loc='left');axes[0,col].set_ylabel('FRS 速度 / (m/s)');axes[0,col].legend(frameon=False,ncol=2)
  axes[1,col].set_yticks([0,.3,1,1.3],['基线：非动态','基线：动态','新：非动态','新：动态']);axes[1,col].set_xlabel('时间 / s');axes[1,col].set_ylim(-.2,1.6)
  summary[experiment]=met
 for ext in ('png','pdf'):fig.savefig(root/('semantic_hold_comparison.'+ext),dpi=300,bbox_inches='tight')
 plt.close(fig);(root/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2));print(json.dumps(summary,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
