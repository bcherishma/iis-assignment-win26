import numpy as np

g = 9.81
m_base, m1, m2, mg_ = 25.0, 3.0, 2.0, 0.5
L1, L2, LG = 0.45, 0.40, 0.12
r_w = 0.10

# E1: mobile base
m_total = m_base + m1 + m2 + mg_
a_base = 0.8
F_wheel = m_total * a_base
tau_w = F_wheel * r_w
print(f"E9: m_total = {m_total} kg, F_wheel = {F_wheel:.2f} N, tau_w = {tau_w:.3f} N*m")

# E2: static gravity torques at q = [0, 0, 0]
tau_g1 = g * (m1*L1 + m2*(L1+L2) + mg_*(L1+L2+LG))
tau_g2 = g * (m2*L2 + mg_*(L2+LG))
tau_g3 = g * (mg_*LG)
print(f"E10: tau_g = [{tau_g1:.2f}, {tau_g2:.2f}, {tau_g3:.3f}] N*m")

# E3: elbow torque with joint acceleration
I22 = m2*L2**2 + mg_*(L2+LG)**2
qdd2 = 1.5
tau2 = I22*qdd2 + tau_g2
print(f"E11: I22 = {I22:.4f} kg*m^2, I22*qdd2 = {I22*qdd2:.3f} N*m, tau2 = {tau2:.2f} N*m")