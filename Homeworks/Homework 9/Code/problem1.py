import numpy as np

d = 20/100
h = 5/10**3
r = d/2
rho = 2700

Rdisk = np.array([[0.96406, 0.26109, 0.04923],
                  [-0.23909, 0.93334, -0.26780],
                  [-0.11587, 0.24640, 0.96222]])

w = np.array([0, 0, 1])

F = np.array([.1, .2, .3])
              
n = np.array([.4, .5, .6])

m = rho * np.pi * r**2 * h

Ixx = (m/12)*(3*r**2+h**2)
Iyy = Ixx
Izz =(1/2)*m*r**2

J = np.diag([Ixx,Iyy,Izz])

print("\n(a) m =", m, "kg")
print("J_disk =\n", J)

I = Rdisk @ J @ Rdisk.T

print("\n(b) I_world =\n", I)

a_c = np.zeros(3)
gyro = np.cross(w, I @ w)
alpha_c = np.linalg.solve(I, -gyro)

print("\n(c) a =", a_c, " alpha =", alpha_c, "(gyro torque w x Iw =", gyro, ")")

a_d = F/m

alpha_d = np.linalg.solve(I, n-gyro)
print("\n(d) a =", a_d, " alpha =", alpha_d)