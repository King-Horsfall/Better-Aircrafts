import numpy as np, pandas as pd
rng=np.random.default_rng(20261017)
N=100000
# Illustrative non-CFD design-space surrogate. Dimensionless scores only.
family=rng.choice(['tube-and-wing','blended-wing-body','flying-wing','joined-wing','box-wing','canard','truss-braced'],N)
ar=rng.uniform(7,22,N); sweep=rng.uniform(5,42,N); morph=rng.uniform(0,1,N); stiffness=rng.uniform(.3,1,N)
# Penalize high sweep for low-speed gust response, high AR for bending and morphing complexity
f_drag={'tube-and-wing':.16,'blended-wing-body':.07,'flying-wing':.06,'joined-wing':.10,'box-wing':.11,'canard':.17,'truss-braced':.09}
f_stab={'tube-and-wing':.04,'blended-wing-body':.12,'flying-wing':.17,'joined-wing':.09,'box-wing':.08,'canard':.10,'truss-braced':.07}
f_mass={'tube-and-wing':.09,'blended-wing-body':.11,'flying-wing':.10,'joined-wing':.13,'box-wing':.15,'canard':.11,'truss-braced':.12}
fd=np.array([f_drag[x] for x in family]); fs=np.array([f_stab[x] for x in family]); fm=np.array([f_mass[x] for x in family])
# Lower better: illustrative proxies, not predictive physical calculations
energy=0.35+5.2/(np.pi*.83*ar)+.00019*(sweep-20)**2+fd+.045*morph**2
gust=.23+.008*np.maximum(ar-12,0)**1.4+.0025*np.abs(sweep-16)+fs-.09*morph*stiffness+.035*(1-stiffness)
mass=.18+.0018*(ar-11)**2+fm+.09*morph+.055*stiffness
risk=.08+fs+.09*morph**2+.055*(1-stiffness)**2
score=.35*energy+.35*gust+.20*mass+.10*risk
ix=np.argmin(score)
df=pd.DataFrame({'family':family,'aspect_ratio':ar,'sweep_deg':sweep,'morph_fraction':morph,'stiffness':stiffness,'energy_proxy':energy,'gust_proxy':gust,'mass_proxy':mass,'risk_proxy':risk,'weighted_score':score})
summary=df.loc[df.groupby('family').weighted_score.idxmin()].sort_values('weighted_score')
summary.to_csv('aircraft_shape_search_results.csv',index=False)
print('best',df.iloc[ix].to_dict());print(summary[['family','weighted_score','aspect_ratio','sweep_deg','morph_fraction']].to_string(index=False))
