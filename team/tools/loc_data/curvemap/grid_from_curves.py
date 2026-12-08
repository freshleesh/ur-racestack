import sys, numpy as np
from matplotlib.path import Path
M=sys.argv[1]; out=sys.argv[2]
z=np.load(f'{M}/locest/curves.npz',allow_pickle=True)
c0,c1=z['c0'],z['c1']
for n,c in (('c0',c0),('c1',c1)):
    seg=np.hypot(*np.diff(c,axis=0).T); print(n,len(c),'len %.1f m'%seg.sum(),'max step %.3f'%seg.max(),'closing gap %.3f'%np.hypot(*(c[0]-c[-1])),'area %.1f'%(0.5*abs(np.dot(c[:,0],np.roll(c[:,1],1))-np.dot(c[:,1],np.roll(c[:,0],1)))))
# old grid geometry
hdr=open(f'{M}/grid/map_1207_1629.pgm','rb').read()
y=dict(l.split(':',1) for l in open(f'{M}/grid/map_1207_1629.yaml') if ':' in l)
res=float(y['resolution']); org=[float(v) for v in y['origin'].strip(' []\n').split(',')]
tok=hdr.split(maxsplit=4); assert tok[0]==b'P5'; W,H=int(tok[1]),int(tok[2])
old=np.frombuffer(hdr[-W*H:],np.uint8).reshape(H,W)
# cell centres (row 0 = top = max y)
xs=org[0]+(np.arange(W)+0.5)*res; ys=org[1]+(H-1-np.arange(H)+0.5)*res
X,Y=np.meshgrid(xs,ys); P=np.c_[X.ravel(),Y.ravel()]
a0=0.5*abs(np.dot(c0[:,0],np.roll(c0[:,1],1))-np.dot(c0[:,1],np.roll(c0[:,0],1)))
a1=0.5*abs(np.dot(c1[:,0],np.roll(c1[:,1],1))-np.dot(c1[:,1],np.roll(c1[:,0],1)))
outer,inner=(c0,c1) if a0>a1 else (c1,c0)
track=Path(outer).contains_points(P)&~Path(inner).contains_points(P)
img=np.full(H*W,205,np.uint8); img[track]=254
# curves: occupied, sampled every 1 cm
for c in (c0,c1):
    cc=np.vstack([c,c[:1]])
    for a,b in zip(cc[:-1],cc[1:]):
        n=max(2,int(np.hypot(*(b-a))/0.01)+1)
        for t in np.linspace(0,1,n):
            px,py=a+(b-a)*t
            i=int((px-org[0])/res); j=H-1-int((py-org[1])/res)
            if 0<=i<W and 0<=j<H: img[j*W+i]=0
img=img.reshape(H,W)
open(out,'wb').write(b'P5\n%d %d\n255\n'%(W,H)+img.tobytes())
print('old occupied',(old<50).sum(),'new occupied',(img==0).sum(),'free',(img==254).sum(),'unknown',(img==205).sum())
