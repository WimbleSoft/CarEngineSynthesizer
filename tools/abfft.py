import sys, struct, math, cmath
def load(p):
    d=open(p,'rb').read(); i=12
    while i<len(d):
        cid=d[i:i+4]; sz=struct.unpack('<I',d[i+4:i+8])[0]
        if cid==b'data': data=d[i+8:i+8+sz]; break
        i+=8+sz
    s=struct.unpack('<%dh'%(len(data)//2),data); return s[0::2]
def fft(a):
    n=len(a)
    if n==1: return a
    e=fft(a[0::2]); o=fft(a[1::2]); out=[0]*n
    for k in range(n//2):
        t=cmath.exp(-2j*math.pi*k/n)*o[k]; out[k]=e[k]+t; out[k+n//2]=e[k]-t
    return out
N=4096; edges=[50*2**(k/3) for k in range(23)]
def bands(x,a):
    X=fft([x[a+k]*(0.5-0.5*math.cos(2*math.pi*k/N)) for k in range(N)])
    p=[abs(X[k])**2 for k in range(N//2)]; out=[]
    for lo,hi in zip(edges[:-1],edges[1:]):
        k0=int(lo*N/48000); k1=max(k0+1,int(hi*N/48000))
        out.append(10*math.log10(sum(p[k0:k1])+1e-3))
    return out
L=load(sys.argv[1]); n0=int(sys.argv[2]); A=L[:n0]; B=L[n0+48000:]
tot=[]
for t in [0.5*i for i in range(1,19)]:
    a=int(t*48000)
    if a+N>=len(A): break
    ba=bands(A,a)
    tot.append(min(sum(abs(u-v) for u,v in zip(ba,bands(B,a+o)))/len(ba) for o in range(-4800,4801,1200) if 0<=a+o and a+o+N<len(B)))
print('%s mean band diff %.2f dB'%(sys.argv[1].split('\\')[-1], sum(tot)/len(tot)))
