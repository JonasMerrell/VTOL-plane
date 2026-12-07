"""Shared geometry helpers for the CAD generator (airfoils, sections)."""
import json, numpy as np, aerosandbox as asb, os
HERE=os.path.dirname(os.path.abspath(__file__))
P=json.load(open(os.path.join(HERE,'..','design','params.json')))

def airfoil_xy(name, t=None, n=31, te=0.004):
    """Unit-chord airfoil as one open loop: upper TE -> LE -> lower TE (cosine spacing, n per side).
    t: rescale max thickness about camber. te: TE thickness as fraction of chord (blunt for foam)."""
    af=asb.Airfoil(name)
    up=af.upper_coordinates()[::-1]; lo=af.lower_coordinates()
    b=np.linspace(0,np.pi,n); x=(1-np.cos(b))/2
    yu=np.interp(x,up[:,0],up[:,1]); yl=np.interp(x,lo[:,0],lo[:,1])
    cam=(yu+yl)/2; th=(yu-yl)/2
    if t: th=th*t/(2*th.max())
    th=th+te/2*x            # open the TE linearly
    yu,yl=cam+th,cam-th
    return np.r_[x[::-1],x[1:]], np.r_[yu[::-1],yl[1:]]

def section(name,chord,twist_deg,le_x,z,t=None,n=31,te_mm=0.8,pivot=0.25):
    x,y=airfoil_xy(name,t,n,te_mm/chord)
    x=x*chord; y=y*chord
    # twist (+ = nose up) about pivot*chord
    a=np.radians(twist_deg); px=pivot*chord
    xr=px+(x-px)*np.cos(a)+y*np.sin(a)
    yr=-(x-px)*np.sin(a)+y*np.cos(a)
    return np.c_[xr+le_x, yr+z]
