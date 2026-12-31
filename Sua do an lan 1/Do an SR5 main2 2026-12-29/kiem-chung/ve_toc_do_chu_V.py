#!/usr/bin/env python3
"""Vẽ tốc độ và sai số vị trí TCP trên đường chữ V. Dùng: ve_toc_do_chu_V.py <v_path.npz> <tệp png>"""
import sys,numpy as np,matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'axes.grid':True,'grid.alpha':.25})
V=np.load(sys.argv[1]);t=V['t'];B='#2a5b93'
f,a=plt.subplots(1,2,figsize=(10,3.44),layout='constrained')
a[0].plot(t,V['speedk'],color=B,lw=3,label='Tính từ Jacobi');a[0].plot(t,np.linalg.norm(V['Xd'],axis=1)*1e3,'--',color='#d9702a',label='Giá trị đặt')
a[0].set(xlabel='Thời gian (s)',ylabel='Tốc độ TCP (mm/s)',ylim=(-.2,6.3),title='(a)');a[0].legend(frameon=False,loc='center',bbox_to_anchor=(.27,.45))
a[0].text(15,5.4,'Cạnh V₁V₂',ha='center');a[0].text(47,5.4,'Cạnh V₂V₃',ha='center')
a[1].plot(t,V['ek'][:,0]*1e3,color=B);a[1].set(xlabel='Thời gian (s)',ylabel='Sai số vị trí TCP (µm)',title='(b)')
for x in a:
    for s in (2,28.077,34.077,60.154):x.axvline(s,color='.45',lw=.8,ls=':')
f.savefig(sys.argv[2],dpi=200)
