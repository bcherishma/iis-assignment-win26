import numpy as np

L1, L2, LG = 0.45, 0.40, 0.12
SX, SY = 0.15, 0.45   # shoulder offset from the base

def fk(xb, q):
    q1, q2, q3 = q
    p = q1 + q2 + q3
    x = xb + SX + L1*np.cos(q1) + L2*np.cos(q1+q2) + LG*np.cos(p)
    y = SY + L1*np.sin(q1) + L2*np.sin(q1+q2) + LG*np.sin(p)
    return np.array([x, y, p])

def jac(q):
    q1, q2, q3 = q
    s1, s12, s123 = np.sin(q1), np.sin(q1+q2), np.sin(q1+q2+q3)
    c1, c12, c123 = np.cos(q1), np.cos(q1+q2), np.cos(q1+q2+q3)
    return np.array([[-L1*s1 - L2*s12 - LG*s123, -L2*s12 - LG*s123, -LG*s123],
                     [ L1*c1 + L2*c12 + LG*c123,  L2*c12 + LG*c123,  LG*c123],
                     [1, 1, 1]])

def ik_elbow_up(xb, target, phi=0.0):
    dx = target[0] - LG*np.cos(phi) - (xb + SX)
    dy = target[1] - LG*np.sin(phi) - SY
    d = np.hypot(dx, dy)
    q2 = -np.arccos((d**2 - L1**2 - L2**2) / (2*L1*L2))
    q1 = np.arctan2(dy, dx) - np.arctan2(L2*np.sin(q2), L1 + L2*np.cos(q2))
    return np.array([q1, q2, phi - q1 - q2]), d

# E2: reachability and IK
d = np.hypot(1.48 - LG - 0.45, 0.82 - 0.45)
print("E6 distance base 0.30:", d, "reach L1+L2:", L1 + L2)
q, d = ik_elbow_up(0.55, [1.48, 0.82])
print("E6 base 0.55: d =", d, " q [deg] =", np.degrees(q))
print("   FK check:", fk(0.55, q))

# E3: Jacobian and joint velocities
J = jac(q)
qdot = np.linalg.solve(J, [0.15, 0.0, 0.0])
print("E7 J =\n", J, "\n   det J =", np.linalg.det(J))
print("   qdot [rad/s] =", qdot, " [deg/s] =", np.degrees(qdot))

# E4: singularity and base motion
print("E8 det J at q2 = 0:", np.linalg.det(jac([0, 0, 0])))
q2 = np.radians(-45)
q1 = np.arctan2(-L2*np.sin(q2), L1 + L2*np.cos(q2))
wrist_dx = L1*np.cos(q1) + L2*np.cos(q1 + q2)
xb = (1.67 - LG - wrist_dx) - SX
dxb = xb - 0.30
print("E8 q1 =", np.degrees(q1), " x_base =", xb, " dx_base =", dxb)
print("   wheel rotation:", dxb/0.10, "rad =", np.degrees(dxb/0.10), "deg")
print("   FK check:", fk(xb, [q1, q2, -q1 - q2]))