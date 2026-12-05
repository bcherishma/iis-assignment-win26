import numpy as np

g = 9.81
m = 1.06
w_m = 0.08
mu_dry, mu_wet = 0.35, 0.18
k_obj = 800.0
dd_max = 0.030
a_y = 2.0

# E1: slip edge
load = m*(g + a_y)
Fn_min = load / (2*mu_dry)
print(f"E12: m(g+a) = {load:.3f} N, Fn_min = {Fn_min:.2f} N per finger")

# E2: grasp force corridor
Fn_max = k_obj*dd_max
dd_at_min = Fn_min/k_obj
print(f"E13: Fn_max = {Fn_max:.1f} N, indentation at Fn_min = {dd_at_min*1000:.1f} mm")
print(f"     grip width window: [{(w_m-2*dd_max)*1000:.1f}, {(w_m-2*dd_at_min)*1000:.1f}] mm")

# E3: wet carton
Fn_wet = load / (2*mu_wet)
print(f"E14: Fn_min wet = {Fn_wet:.2f} N, indentation = {Fn_wet/k_obj*1000:.1f} mm")
print(f"     at rest: {m*g/(2*mu_wet):.2f} N vs Fn_max {Fn_max:.1f} N")
print(f"     mu needed to stay in corridor at 2 m/s^2: {load/(2*Fn_max):.3f}")

# E4: static wrench transmission at the E6 configuration
L1, L2, LG = 0.45, 0.40, 0.12
q1, q2, q3 = np.radians([54.704, -54.315, -0.389])
s1, s12, s123 = np.sin(q1), np.sin(q1+q2), np.sin(q1+q2+q3)
c1, c12, c123 = np.cos(q1), np.cos(q1+q2), np.cos(q1+q2+q3)
J = np.array([[-L1*s1-L2*s12-LG*s123, -L2*s12-LG*s123, -LG*s123],
              [ L1*c1+L2*c12+LG*c123,  L2*c12+LG*c123,  LG*c123],
              [1, 1, 1]])
f_ext = np.array([0.0, -m*g, 0.0])
dtau = -J.T @ f_ext
print("E15: delta tau [N*m] =", np.round(dtau, 2))