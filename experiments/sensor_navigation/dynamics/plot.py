#!/usr/bin/env python3
"""Measured control traces from the independent contact-dynamics check."""
import argparse
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
ap=argparse.ArgumentParser();ap.add_argument('run',type=Path);a=ap.parse_args();d=np.load(a.run/'telemetry.npz')
for file in font_manager.findSystemFonts():
 try:font_manager.fontManager.addfont(file)
 except (OSError,RuntimeError):pass
fonts={f.name for f in font_manager.fontManager.ttflist};cn=next((f for f in ['SimSun','Noto Serif CJK SC','AR PL SungtiL GB','Noto Sans CJK SC'] if f in fonts),'DejaVu Serif')
plt.rcParams.update({'font.family':['DejaVu Serif',cn],'font.size':9,'axes.spines.top':False,'axes.spines.right':False,'axes.unicode_minus':False,'pdf.fonttype':42})
fig,axes=plt.subplots(3,1,figsize=(7.2,6),sharex=True,constrained_layout=True);blue='#0F4C81';orange='#EA580C'
for ax in axes:ax.grid(c='#E5E7EB',ls='--',lw=.6);ax.axvspan(4,4.1,color='#FEF3C7',zorder=0)
axes[0].plot(d['t'],np.rad2deg(d['pitch']),color=blue,label='机身俯仰');axes[0].plot(d['t'],np.rad2deg(d['roll']),color=orange,ls='--',label='机身横滚');axes[0].set_ylabel('姿态角 / °');axes[0].legend(ncol=2)
axes[1].plot(d['t'],d['forward_true'],color=blue,label='实际前向速度（离线评价）');axes[1].plot(d['t'],d['vel_f'],color=orange,ls='--',label='轮编码器速度');axes[1].set_ylabel('速度 / (m/s)');axes[1].legend()
axes[2].plot(d['t'],d['h_meas'],color=blue,label='编码器 FK 腿高');axes[2].plot(d['t'],d['h_set'],color=orange,ls='--',label='升降参考');axes[2].set_ylabel('腿高 / m');axes[2].set_xlabel('时间 / s');axes[2].legend()
for suffix in ['png','pdf']:fig.savefig(a.run/f'balance_response.{suffix}',dpi=300,bbox_inches='tight')
