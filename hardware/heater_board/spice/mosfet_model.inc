* Approximate AO3400A VDMOS model, hand-fitted to datasheet figures (NOT a vendor model).
* Typical: Vth 1.05 V, Rds(on) ~27-35 mOhm at 2.5-3.3 V gate, Qg ~6 nC at 4.5 V (cgs raised above Ciss to match gate charge).
.model AO3400A_TYP VDMOS(nchan vto=1.05 kp=30 rd=8m rs=4m rg=3 cgs=900p cgdmax=500p cgdmin=50p a=1 cjo=80p is=1e-12 rb=20m bv=33 ibv=250u)
* Slow/worst corner: Vth at max 1.45 V, kp chosen so Rds(on) at 2.5 V is about the 48 mOhm limit.
.model AO3400A_MAX VDMOS(nchan vto=1.45 kp=30 rd=10m rs=5m rg=3 cgs=900p cgdmax=500p cgdmin=50p a=1 cjo=80p is=1e-12 rb=20m bv=33 ibv=250u)
