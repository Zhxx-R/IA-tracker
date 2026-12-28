"""A compact figure of the three turn events at fixed simulation times."""
from score import *
os.environ['MPLCONFIGDIR']=str(o/'mpl')
os.environ['XDG_CACHE_HOME']=str(o/'mpl')
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.lines import Line2D
cn=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
fig,axes=plt.subplots(2,3,figsize=(13,6.6),facecolor='white')
fig.subplots_adjust(left=.06,right=.983,top=.802,bottom=.16,hspace=.46,wspace=.19)
fig.text(.035,.932,'R73    /    Gazebo 实测过弯偏角',fontproperties=cn,size=17,color='#162e43')
fig.text(.036,.874,'同一地图按目标回放时间对齐。横虚线为 58.75° 视场边界，曲线上的实心圆表示射线受阻。',fontproperties=cn,size=11,color='#4e636b')
col={'S71':'#008775','A0':'#bd4a26','B1':'#455aa5'}
fig.legend([Line2D([0],[0],lw=2.4,color=col[k]) for k in col],list(col),ncol=3,loc='upper right',bbox_to_anchor=(.99,.98),frameon=False)
for j,(s,lo,hi) in enumerate([(2029,55.5,58.6),(72014,107.8,111.1),(72008,138.8,142.1)]):
 for i in [0,1]:
  ax=axes[i,j]; ax.set(xlim=(lo,hi),ylim=(0,73))
  ax.grid(axis='y',alpha=.24)
  ax.axhline(58.75,ls='--',lw=1,c='#535b64')
  ax.axhspan(58.75,73,color='#f6ece9',zorder=-4)
  ax.set_title(str(s)+'   /   '+('第一遍' if i==0 else '第二遍'),fontproperties=cn,fontsize=11,color='#283d55',loc='left')
  for m in ['A0','B1','S71']:
   p=path(m,s,i+1)
   if not (p/'elapsed.txt').exists():continue
   t=pd.read_csv(p/'trace.csv');x=np.arange(len(t))/20
   z=(x>=lo)&(x<=hi);b=z&(t.occ.values>0)
   ax.plot(x[z],t.angle_deg.values[z],c=col[m],lw=1.9)
   ax.scatter(x[b],t.angle_deg.values[b],s=19,color=col[m],linewidth=.4,edgecolors='white',zorder=5)
  ax.spines[['top','right','left']].set_visible(False)
  ax.spines['bottom'].set_color('#bfcad4')
  ax.tick_params(colors='#5a6c7b',labelsize=9)
  ax.set_yticks([0,15,30,45,58.75,70],['0°','15°','30°','45°','58.75°','70°'])
  ax.xaxis.set_major_locator(mpl.ticker.MultipleLocator(.5))
  ax.xaxis.set_major_formatter(mpl.ticker.FormatStrFormatter('%.1f'))
fig.text(.036,.049,'横轴为时间（秒），纵轴为车头与目标方位的绝对夹角。按 20 Hz 真值绘制，连接线仅辅助阅读。72005 的接触与停驶见独立分析。',fontproperties=cn,color='#4c606f',size=10)
fig.savefig(out/'turns.png',dpi=165)
