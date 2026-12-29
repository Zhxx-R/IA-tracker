import os,sys,subprocess,ctypes as c
from pathlib import Path
import numpy as np,pandas as pd
A=Path(__file__).resolve().parent; W=A.parent/"native"
import offline as o
b=c.CDLL(str(W/'arc.so'))
I,T,V=o.I,o.P,o.V
mode=o.bind(b,'mode',I);change=o.bind(b,'change',T,V);samples=o.bind(b,'samples',T)
front=o.bind(b,'front',T,T,I,T,T);calc=o.bind(b,"calc",T,T,I,I,T,T);probe=o.bind(b,"probe",T,T)
lib=c.CDLL(str(A/'knots.so'));sample=o.bind(lib,'sample_curves',T,I,T)
def sim(k,u,d,s):
 u=np.ascontiguousarray(u);a=np.empty((len(u)*40+1,8));m=np.zeros(5)
 o.run(len(u),s,u,qt[k*10:],walls,len(walls),d,a.ctypes.data,m,1)
 return a
meta=np.zeros(5);cells=np.empty((385,385),np.int8)
def rear(s):
 x=s.copy();x[:2]-=.325*np.array([np.cos(s[2]),np.sin(s[2])]);return x
def decision(pt,ini,n,alg):
 r=np.zeros(30);p=np.zeros((2,7,5))
 samples(pt[1:]);calc(pt[::4].copy(),ini,n,alg,p,r)
 return r,p
