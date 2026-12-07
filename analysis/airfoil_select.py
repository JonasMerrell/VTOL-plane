"""Airfoil trade study with NeuralFoil: Re at cruise (25 m/s) and fast (36 m/s), root & tip chords."""
import aerosandbox as asb, numpy as np, json
cands = ["mh32","mh45","rg15","sd7062","e387","s9000","hq259","ag35","mh30","s7075","naca2410","clarky"]
nu=1.46e-5
cases = {"cruise_root": (22,0.230),"cruise_tip":(22,0.145),"fast_root":(36,0.230)}
W=3.0*9.81; S=0.281; rho=1.225
out={}
for name in cands:
    try: af=asb.Airfoil(name)
    except Exception as e: print(name,"missing"); continue
    if af.coordinates is None: print(name,'nocoords'); continue
    t=af.max_thickness()
    row={"t":round(float(t),4)}
    for k,(V,c) in cases.items():
        Re=V*c/nu
        CLreq=W/(0.5*rho*V**2*S)
        a=np.linspace(-4,14,73)
        r=af.get_aero_from_neuralfoil(alpha=a,Re=Re,mach=V/340,model_size="large")
        CL,CD,CM=r["CL"],r["CD"],r["CM"]
        i=np.argmin(abs(CL-CLreq))
        row[k]={"Re":int(Re),"CLreq":round(CLreq,3),"CD":round(float(CD[i]),5),"CM":round(float(CM[i]),4),"alpha":round(float(a[i]),2),"CLmax":round(float(CL.max()),3)}
    out[name]=row
    print(f"{name:9s} t={t:.3f} cruise CD={row['cruise_root']['CD']:.5f} tip CD={row['cruise_tip']['CD']:.5f} fast CD={row['fast_root']['CD']:.5f} CM={row['cruise_root']['CM']:+.3f} CLmax={row['cruise_tip']['CLmax']:.2f}")
json.dump(out,open("analysis/out_airfoils.json","w"),indent=1)
