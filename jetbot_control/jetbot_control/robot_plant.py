"""
================================================================
robot_plant.py  —  Lagrangian Robot Plant + DC Motor Model
JetBot AI Kit Waveshare  |  TA Motion Control
================================================================
Referensi: Demirbaş & Kalyoncu (2017)
  Kinematics : Eq.1-9   → S(q), dS
  Dynamics   : Eq.16-25 → M̄η̇ = B̄τ − V̄η
  Motor DC   : Eq.26-29 (steady-state: i = (V - Kb·N·φ̇) / Ra)

[FIX-PLANT-1] Model arus STEADY-STATE (tanpa La):
  La = 0.1mH → tau_e = 0.033ms << SIM_DT → diabaikan
  i = (V - Kb·N·φ̇) / Ra  (Ohm's law + back-EMF)
  State vector: [x, y, θ, φ̇_R, φ̇_L]  (5 elemen, bukan 7)

Parameter JetBot Waveshare (versi awal, TT Motor 1:48, TB6612FNG):
  R=0.03m, L=0.065m, d=0.02m
  m_d=1.0kg, m_w=0.035kg, N=48, Kb=Kt=0.015
================================================================
"""

import math
import numpy as np

# ── Parameter hardware JetBot ──────────────────────────────────
R    = 0.03     # Radius roda (m)
L    = 0.065    # Setengah wheelbase (m)
d    = 0.02     # Jarak CoM ke poros roda (m)

m_d  = 1.0      # Massa body + Jetson + baterai (kg)
m_w  = 0.035    # Massa per roda (kg)
m    = m_d + 2.0*m_w

I_d  = 0.003    # Momen inersia body (kg.m²)
I_m  = 0.00001  # Momen inersia motor (kg.m²)
I_w  = 0.000015 # Momen inersia roda tentang sumbu roda (kg.m²)
I    = I_d + m_d*d**2 + 2.0*m_w*L**2 + 2.0*I_m

# ── Parameter motor DC ─────────────────────────────────────────
R_a  = 3.0      # Resistansi armature (Ohm)
K_b  = 0.015    # Back-EMF constant (V·s/rad)
K_t  = 0.015    # Torque constant (N·m/A)
N_g  = 48.0     # Gear ratio

# ── Batas hardware ─────────────────────────────────────────────
MAX_VOLT    = 7.4   # Voltase baterai JetBot (V)
MAX_CURRENT = 1.2   # Arus maksimal TB6612FNG (A)
W_WHEEL_MAX = MAX_VOLT / (K_b * N_g)  # ≈ 10.28 rad/s

# ── Sub-step fisika ────────────────────────────────────────────
SIM_DT = 0.0001  # 0.1ms physics sub-step (RK4 stabil)


class RobotPlant:
    """
    Model dinamika Lagrangian robot JetBot.

    State: [x, y, θ, φ̇_R, φ̇_L]
    Input: volt_L, volt_R (tegangan motor, V)

    Gunakan step() untuk satu control step (FIXED_DT).
    Secara internal melakukan N sub-step RK4 (SIM_DT).
    """

    def __init__(self, x0=0.0, y0=0.0, th0=0.0):
        self.q   = np.array([x0, y0, th0, 0.0, 0.0])
        self.dq  = np.zeros(5)
        self.i_R = 0.0   # untuk logging
        self.i_L = 0.0
        self.v   = 0.0   # kecepatan linear robot (m/s)
        self.w_b = 0.0   # kecepatan angular robot (rad/s)

    def reset(self, x0=0.0, y0=0.0, th0=0.0):
        self.__init__(x0, y0, th0)

    # ── Model arus steady-state [FIX-PLANT-1] ──────────────────
    def _current_ss(self, volt: float, phi_dot: float) -> float:
        """
        Arus steady-state dari Eq.26-27:
          V = Ra·i + Kb·N·φ̇  →  i = (V - Kb·N·φ̇) / Ra
        Di-clamp ke ±MAX_CURRENT (limit TB6612FNG).
        """
        i = (volt - K_b * N_g * phi_dot) / R_a
        return max(-MAX_CURRENT, min(MAX_CURRENT, i))

    # ── Matriks transformasi S(q) — Eq.13 ──────────────────────
    def _S(self, th: float) -> np.ndarray:
        c = math.cos(th); s = math.sin(th)
        S = np.zeros((5, 2))
        S[0,0] = (R/(2*L))*(L*c - d*s);  S[0,1] = (R/(2*L))*(L*c + d*s)
        S[1,0] = (R/(2*L))*(L*s + d*c);  S[1,1] = (R/(2*L))*(L*s - d*c)
        S[2,0] = R/(2*L);                 S[2,1] = -R/(2*L)
        S[3,0] = 1.0;                     S[3,1] =  0.0
        S[4,0] = 0.0;                     S[4,1] =  1.0
        return S

    def _dS(self, th: float, thd: float) -> np.ndarray:
        """dS/dt — Eq.13 diturunkan terhadap waktu."""
        c = math.cos(th); s = math.sin(th)
        dS = np.zeros((5, 2))
        dS[0,0] = (R/(2*L))*(-L*s - d*c)*thd
        dS[1,0] = (R/(2*L))*( L*c - d*s)*thd
        dS[0,1] = (R/(2*L))*(-L*s + d*c)*thd
        dS[1,1] = (R/(2*L))*( L*c + d*s)*thd
        return dS

    # ── Turunan state (untuk RK4) ───────────────────────────────
    def _deriv(self, st: np.ndarray, vL: float, vR: float) -> np.ndarray:
        """
        Hitung ṡt = f(st, vL, vR).
        st = [x, y, θ, φ̇_R, φ̇_L]
        """
        th  = st[2]; phR = st[3]; phL = st[4]
        thd = (R/(2*L)) * (phR - phL)

        # Matriks massa M(q) — Eq.17
        M = np.zeros((5,5))
        M[0,0] = m;  M[1,1] = m
        M[0,2] = -m_d*d*math.sin(th);  M[2,0] = M[0,2]
        M[1,2] =  m_d*d*math.cos(th);  M[2,1] = M[1,2]
        M[2,2] = I
        M[3,3] = I_w;  M[4,4] = I_w

        # Matriks Coriolis C(q,q̇) — Eq.18
        C = np.zeros((5,5))
        C[0,2] = -m_d*d*math.cos(th)*thd
        C[1,2] = -m_d*d*math.sin(th)*thd

        # Matriks input B
        B = np.zeros((5,2));  B[3,0] = 1.0;  B[4,1] = 1.0

        S  = self._S(th)
        dS = self._dS(th, thd)

        # [FIX-PLANT-1] Arus steady-state → torsi
        iR  = self._current_ss(vR, phR)
        iL  = self._current_ss(vL, phL)
        tau = np.array([N_g*K_t*iR, N_g*K_t*iL])   # Eq.28-29

        # Persamaan gerak tereduksi — Eq.25: M̄η̇ = B̄τ − V̄η
        eta   = np.array([phR, phL])
        M_bar = S.T @ M  @ S
        V_bar = S.T @ (M @ dS + C @ S)
        B_bar = S.T @ B
        eta_dot = np.linalg.solve(M_bar, B_bar @ tau - V_bar @ eta)

        q_dot    = S @ eta
        dst      = np.zeros(5)
        dst[0:3] = q_dot[0:3]
        dst[3:5] = eta_dot
        return dst

    # ── Satu langkah simulasi ───────────────────────────────────
    def step(self, vL: float, vR: float, control_dt: float) -> tuple:
        """
        Maju simulasi satu control step (control_dt).
        Menggunakan sub-step RK4 internal (SIM_DT).

        Returns:
            (v, w, x, y, theta, tau_R, tau_L)
        """
        n_sub = max(1, int(round(control_dt / SIM_DT)))
        dt_sub = control_dt / n_sub

        for _ in range(n_sub):
            st = np.array([self.q[0], self.q[1], self.q[2],
                           self.dq[3], self.dq[4]])

            k1 = self._deriv(st,             vL, vR)
            k2 = self._deriv(st+0.5*dt_sub*k1, vL, vR)
            k3 = self._deriv(st+0.5*dt_sub*k2, vL, vR)
            k4 = self._deriv(st+    dt_sub*k3, vL, vR)
            nst = st + (dt_sub/6.0)*(k1+2*k2+2*k3+k4)

            self.q[0:3] = nst[0:3]
            self.q[2]   = (self.q[2]+math.pi)%(2*math.pi)-math.pi
            phR = nst[3]; phL = nst[4]

            # Hitung arus untuk logging
            self.i_R = self._current_ss(vR, phR)
            self.i_L = self._current_ss(vL, phL)

            # Update dq eksplisit dari S × eta
            S        = self._S(self.q[2])
            eta      = np.array([phR, phL])
            qk       = S @ eta
            self.dq[0:3] = qk[0:3]
            self.dq[3]   = phR
            self.dq[4]   = phL

        self.v   = (R/2.0)    * (phR + phL)
        self.w_b = (R/(2.0*L))* (phR - phL)
        tau_R    = N_g * K_t * self.i_R
        tau_L    = N_g * K_t * self.i_L

        return self.v, self.w_b, self.q[0], self.q[1], self.q[2], tau_R, tau_L

    @property
    def pos(self):
        return self.q[0], self.q[1], self.q[2]

    @property
    def wheel_speeds(self):
        return self.dq[3], self.dq[4]  # phi_dot_R, phi_dot_L


if __name__ == "__main__":
    plant = RobotPlant()
    print("RobotPlant test: apply 3V to both motors for 1s")
    for i in range(100):
        v,w,x,y,th,tR,tL = plant.step(3.0, 3.0, 0.01)
    print(f"  After 1s: x={x:.4f} v={v:.4f} m/s  iR={plant.i_R:.4f}A  tR={tR:.5f}Nm")
