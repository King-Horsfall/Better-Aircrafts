"""Vectorized cohort runner for V5; same forward-Euler equations as simulate()."""
from __future__ import annotations
from dataclasses import replace
import numpy as np
from programmable_v5 import Model,DT,N,MODES,SEED_START,SUITES,wind_scenario


def batch_simulate(winds: np.ndarray,mode:str,p:Model=Model())->list[dict]:
    if mode not in MODES:raise ValueError('Unknown mode')
    if winds.ndim!=3 or winds.shape[1:]!=(N,2) or not np.isfinite(winds).all():
        raise ValueError('winds should have shape (scenarios,N,2) and be finite')
    s=winds.shape[0];rigid=mode=='rigid_reference'
    material=mode in ('variable_stiffness','coordinated_variable')
    lift_active=mode in ('fixed_active','coordinated_variable')
    adaptive_cabin=mode=='coordinated_variable'
    mf=p.mass_frame_kg+(p.mass_cabin_kg if rigid else 0)
    mu=p.mass_panel_kg*mf/(p.mass_panel_kg+mf)
    r=np.zeros((s,2));rdot=np.zeros((s,2));vframe=np.zeros(s)
    z=np.zeros(s);zdot=np.zeros(s);lift=np.zeros((s,2));cabin_u=np.zeros(s)
    k=np.full((s,2),p.variable_k_rest_Npm if material else p.baseline_panel_k_Npm)
    zeta=np.full((s,2),p.variable_zeta_min if material else p.baseline_panel_zeta)
    cab_zeta=np.full(s,p.cabin_damping_ratio)
    wc=2*np.pi*p.cabin_frequency_Hz;kc=p.mass_cabin_kg*wc**2
    nd=max(1,round((p.variable_sense_delay_s+p.extra_delay_s)/DT))
    max_z=np.zeros(s);max_r=np.zeros(s);max_acc=np.zeros(s);max_stop=np.zeros(s)
    contact_count=np.zeros(s,dtype=int);was_contact=np.zeros(s,dtype=bool)
    max_material=np.zeros(s);max_lift=np.zeros(s);max_cab_u=np.zeros(s)
    sum_a2=np.zeros(s);sum_f2=np.zeros(s);positive_material=np.zeros(s)
    material_dissipated=np.zeros(s);control_work=np.zeros(s)
    for i in range(N):
        time=i*DT
        observed=winds[:,i-nd,:] if i>=nd else 0.0
        enabled=p.fail_active_at_s is None or time<p.fail_active_at_s
        if material and enabled:
            demand=np.minimum(1.,np.maximum(np.abs(r)/.095,np.abs(observed)/2.8))
            want_k=p.variable_k_rest_Npm+(p.variable_k_max_Npm-p.variable_k_rest_Npm)*demand
            want_zeta=p.variable_zeta_min+(p.variable_zeta_max-p.variable_zeta_min)*np.minimum(1.,np.abs(rdot)/1.+np.abs(observed)/3.)
            delta=np.clip((want_k-k)*DT/p.variable_k_tau_s,-p.variable_k_ramp_Npmps*DT,p.variable_k_ramp_Npmps*DT)
            new_k=np.clip(k+delta,p.variable_k_min_Npm,p.variable_k_max_Npm)
            positive_material+=np.sum(np.maximum(0.,.5*(new_k-k)*r**2),axis=1)
            k=new_k;zeta+=DT/p.variable_zeta_tau_s*(want_zeta-zeta)
        wanted_lift=(-p.lift_fraction*p.aero_gain_N_per_ms_each*observed if lift_active and enabled else 0.)
        wanted_lift=np.clip(wanted_lift,-p.lift_limit_N_each,p.lift_limit_N_each)
        lift=np.clip(lift+np.clip((wanted_lift-lift)*DT/max(DT,p.lift_tau_s),
            -p.lift_slew_Nps_each*DT,p.lift_slew_Nps_each*DT),-p.lift_limit_N_each,p.lift_limit_N_each)
        damp=2*zeta*np.sqrt(k*mu)
        spring=k*r+damp*rdot
        material_dissipated+=np.sum(damp*rdot**2,axis=1)*DT
        wing_vel=vframe[:,None]+rdot
        aero=p.aero_gain_N_per_ms_each*(winds[:,i,:]-wing_vel)+lift
        if rigid:
            cabin_force=np.zeros(s);stopforce=np.zeros(s);cabin_u=np.zeros(s)
        else:
            if adaptive_cabin and enabled:
                anticipated=z+.12*zdot
                blend=np.clip((np.abs(anticipated)-.04)/.06,0,1)
                target_zeta=p.cabin_zeta_low+(p.cabin_zeta_high-p.cabin_zeta_low)*blend
                cab_zeta+=DT/p.cabin_zeta_tau_s*(target_zeta-cab_zeta)
            elif not adaptive_cabin:
                cab_zeta[:]=p.cabin_damping_ratio
            cc=2*cab_zeta*p.mass_cabin_kg*wc
            anticipated=z+.12*zdot
            extra=np.maximum(0.,np.abs(anticipated)-p.cabin_guard_m)
            guard=-np.sign(anticipated)*p.cabin_guard_gain_per_s2*extra
            goal=p.mass_cabin_kg*(-p.cabin_skyhook_per_s*(vframe+zdot)+guard) if enabled else 0.
            goal=np.clip(goal,-p.cabin_actuator_limit_N,p.cabin_actuator_limit_N)
            cabin_u=np.clip(cabin_u+np.clip((goal-cabin_u)*DT/max(DT,p.cabin_actuator_tau_s),
                -p.cabin_actuator_slew_Nps*DT,p.cabin_actuator_slew_Nps*DT),
                -p.cabin_actuator_limit_N,p.cabin_actuator_limit_N)
            penetration=np.maximum(0.,np.abs(z)-p.cabin_travel_limit_m)
            outward=np.sign(z)*zdot
            stopforce=-np.sign(z)*(p.stop_stiffness_Npm*penetration+
                       np.where(penetration>0,p.stop_damping_Nspm*np.maximum(0.,outward),0.))
            contact=penetration>0
            contact_count+=(contact & ~was_contact)
            was_contact=contact
            cabin_force=-kc*z-cc*zdot+cabin_u+stopforce
        aframe=(np.sum(spring,axis=1)-cabin_force)/mf
        awing=(aero-spring)/p.mass_panel_kg
        if rigid:
            acab=aframe
        else:
            acab=cabin_force/p.mass_cabin_kg
            zdot+=(acab-aframe)*DT;z+=zdot*DT
        rdot+=(awing-aframe[:,None])*DT
        r+=rdot*DT
        vframe+=aframe*DT
        max_z=np.maximum(max_z,np.abs(z))
        max_r=np.maximum(max_r,np.max(np.abs(r),axis=1))
        max_acc=np.maximum(max_acc,np.abs(acab))
        max_stop=np.maximum(max_stop,np.abs(stopforce))
        max_material=np.maximum(max_material,np.max(np.abs(spring),axis=1))
        max_lift=np.maximum(max_lift,np.max(np.abs(lift),axis=1))
        max_cab_u=np.maximum(max_cab_u,np.abs(cabin_u))
        sum_a2+=acab**2;sum_f2+=aframe**2
        control_work+=(np.abs(cabin_u*zdot)+np.sum(np.abs(lift*(vframe[:,None]+rdot)),axis=1))*DT
    rows=[]
    for j in range(s):
        rows.append(dict(mode=mode,mean_rms_cabin_ms2=float(np.sqrt(sum_a2[j]/N)),
          peak_cabin_ms2=float(max_acc[j]),mean_rms_frame_ms2=float(np.sqrt(sum_f2[j]/N)),
          max_cabin_travel_m=float(max_z[j]),cabin_overtravel=int(max_z[j]>p.cabin_travel_limit_m),
          cabin_stop_engagements=int(contact_count[j]),peak_stop_force_N=float(max_stop[j]),
          max_panel_deflection_m=float(max_r[j]),panel_overtravel=int(max_r[j]>p.panel_deflection_limit_m),
          max_panel_joint_force_N=float(max_material[j]),max_lift_actuator_N=float(max_lift[j]),
          max_cabin_actuator_N=float(max_cab_u[j]),
          material_positive_modulation_work_J=float(positive_material[j]),
          material_damping_dissipation_J=float(material_dissipated[j]),
          absolute_actuator_work_proxy_J=float(control_work[j])))
    return rows


def batch_suite(suite='unseen',scenarios=200,p:Model=Model())->list[dict]:
    if suite not in SUITES:raise ValueError('Unknown suite')
    if scenarios<1:raise ValueError('scenarios must be >=1')
    if suite=='delay':p=replace(p,extra_delay_s=.20)
    if suite=='failure':p=replace(p,fail_active_at_s=10.)
    seeds=list(range(SEED_START[suite],SEED_START[suite]+scenarios))
    winds=np.stack([wind_scenario(s,suite) for s in seeds])
    by_mode={m:batch_simulate(winds,m,p) for m in MODES}
    rows=[]
    for j,seed in enumerate(seeds):
        for mode in MODES:
            item=by_mode[mode][j]
            item.update(suite=suite,seed=seed)
            rows.append(item)
    return rows
