"""Render numeric R2 results using only the audit CSVs."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.font_manager import FontProperties
from pathlib import Path
import csv
import numpy as np

out=Path('r2out')
rows=list(csv.DictReader((out/'branches.csv').open()))
phases=list(csv.DictReader((out/'phases.csv').open()))
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
bold=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc')
navy='#102f48'; dim='#486174'; teal='#147b76'; orange='#ea9553'; blue='#5883bd'; grid='#e2eaf0'
fig=plt.figure(figsize=(13,8.1),facecolor='white')
ax=fig.add_axes([0,0,1,1]);ax.set_xlim(0,1);ax.set_ylim(0,1);ax.axis('off')
def text(x,y,s,size=12,c=navy,b=False,a='left'):
    ax.text(x,y,s,color=c,fontproperties=bold if b else font,ha=a,va='center',fontsize=size)
def rect(x,y,w,h,c):ax.add_patch(patches.Rectangle((x,y-h/2),w,h,color=c,linewidth=0))
text(.044,.948,'CMU AEDE     /     XYθ 主动观测     /     R2',11,teal,True)
text(.043,.888,'只看到达点，会漏掉沿途获得的地形信息',23,navy,True)
text(.045,.829,'条形表示缺测区 K 内首次出现合格实测高程的格数。数字为两个雷达种子的均值，各场景单独定标。',12,dim)
for j,(s,c) in enumerate([('去程',teal),('停留',orange),('回程',blue)]):
    x=.73+.077*j;rect(x,.949,.013,.018,c);text(x+.019,.949,s,10,dim)
for x,t in [(.046,'观测动作'),(.206,'预测可见'),(.331,'首次实测格数'),(.77,'新增地面 / m²'),(.913,'新增目标')]:
    text(x,.767,t,11,dim,True,'center' if x>.7 else 'left')
def num(s):return 0 if s=='-' else len(s.split('|'))
def mean(records,field):return np.mean([float(r[field]) for r in records])
for case,base,title,limit in [('b3',.717,'Tunnel   ·   21 秒   ·   缺测区 86 格',86),('i55',.357,'Indoor   ·   22 秒   ·   缺测区 965 格',300)]:
    rect(.04,base,.92,.046,'#edf4f7');text(.048,base,title,12,navy,True)
    for j,r in enumerate([r for r in rows if r['case']==case and r['run']=='p42']):
        ident=r['id'];y=base-.055-.06*j
        a=[t for t in rows if t['case']==case and t['id']==ident and t['run'].startswith('p')]
        assert len(a)==2
        z=[t for t in phases if t['case']==case and t['id']==ident]
        name={'wait':'原地等待','1121':'1121 ・线上','4365':'4365 ・线上','900000':'900000 ・评分首选','4265':'4265 ・评分首选'}.get(ident,ident)
        text(.048,y,name,10.7,navy,True)
        pred='全可见' if r['pred_vis']==r['K'] else ('不可见' if ident=='wait' else '未估出')
        text(.21,y,pred,11,dim if pred=='全可见' else '#a05424')
        x=.33
        rect(x,y,.288,.025,'#edf2f6')
        for phase,c in [('out',teal),('look',orange),('back',blue)]:
            n=sum(int(t['new_K']) for t in z if t['phase']==phase)/2
            width=n/limit*.288
            if width:rect(x,y,width,.025,c)
            x+=width
        text(.635,y,f"{mean(a,'actual_K_ever'):g}",11,navy,True)
        text(.77,y,f"{mean(a,'area'):.2f}",12,navy,True,'center')
        text(.916,y,str(num(r['new_Q'])),12,navy,True,'center')
        rect(.04,y-.03,.92,.001,grid)
text(.045,.081,'“未估出”表示视点脚下缺少合格高程，程序跳过了射线计算。线上指原始执行选择，评分首选指同条件离线比较。',10.5,dim)
text(.045,.046,'新增目标由 HT 图上往返重规划确认。两个起点、两个雷达种子，结果仅覆盖单次观测往返。',10.5,dim)
fig.savefig(out/'branches.png',dpi=155,facecolor='white')
