"""
    whole body velocity ik for g1 on the bar

    joint command  q_c = pelvis pose (p_c, R_c) + 29 joints 
                   ik solves qcdot = [v_pelvis (3), w_pelvis (3), qdot_upper (17)], N = 23

    primary p      grip: each hand's grip point (3) + palm axis along bar (2), plus a row holding any joint at its limit
    task t         primary rows stacked with torso (pelvis position and orientation) and waist held straight
    joint goal     qgdot = lams kgoal (qgoal - q)

    secondary      qsdot = Jt# xrt + (I - Jt# Jt) qgdot
    primary        qcdot = Jp# xrp + (I - Jp# Jp) qsdot
    damped inv     J#    = J^T (J J^T + gamma^2 I)^-1
    reference      xr    = xd_dot + lam e(t_k-1)

    caps for targets out of reach
        emax   torso error used in xrt capped at 0.10 m / 0.10 rad
        vmax   qsdot scaled down so no joint or pelvis speed passes 2.5
"""
import numpy as np

from utils.TransformHelpers import *
from muscleup.robot import *

# joint goal gains, multiply lams per joint (Set 7 3(c) used one joint only)
KROLL = 3.0       # shoulder roll, keeps elbows tucked
KELBOW = 0.1      # elbow, bends again after straight
KYAW = 1.0        # shoulder yaw, stops upper arm twist

def dinv(J, gamma):
    # damped inverse J_Dinv = J^T (J J^T + gamma^2 I)^-1, written J# here
    return J.T @ np.linalg.inv(J @ J.T + gamma**2 * np.eye(len(J)))

class G1():
    def __init__(self, chains, target, dt=0.01):
        self.chains = chains
        self.idx = {s: [J[n] for n in CHAIN[s]] for s in SIDES}
        self.dt = dt

        self.lam = 20.0         # task bandwidth
        self.lams = 5.0         # joint goal bandwidth
        self.gamma = 0.02       # primary (grip) damping
        self.gammat = 0.05      # task t damping
        self.emax = 0.10        # torso error cap, m and rad
        self.vmax = 2.5         # qsdot speed cap, rad/s and m/s

        # joint goal gain per upper body joint, shoulder pitch left free
        self.kgoal = np.array([KROLL if "shoulder_roll" in n else KYAW if "shoulder_yaw" in n else
                               KELBOW if "elbow" in n else
                               0.0 if "shoulder" in n else 1.0 for n in UPPER])

        # start arms up, then newton raphson onto bar (IK 1, c = 1)
        self.pc = target["pd"].copy()
        self.Rc = target["Rd"].copy()
        self.qc = target["qgoal"].copy()
        for (s, m) in (("left", 1), ("right", -1)):
            self.qc[J[f"{s}_shoulder_pitch_joint"]] = -2.8
            self.qc[J[f"{s}_shoulder_roll_joint"]] = 0.2 * m
            self.qc[J[f"{s}_elbow_joint"]] = 0.5
        still = dict(target, vd=vzero(), wd=vzero(), vhand={s: vzero() for s in SIDES})
        self.fkin()
        self.error(still)
        for _ in range(300):
            self.step(still, lam=1/dt)

    def hand(self, s):
        # grip point, hand orientation, 6xN world jacobian, chains combined
        (p, R, Jv, Jw) = self.chains[s].fkin(self.qc[self.idx[s]])
        r = R @ GRIP[s]
        p = self.pc + self.Rc @ (p + r)
        Jv = self.Rc @ (Jv - crossmat(r) @ Jw)
        Jw = self.Rc @ Jw
        Jh = np.zeros((6, N))
        Jh[0:3, 0:3] = Reye()
        Jh[0:3, 3:6] = -crossmat(p - self.pc)
        Jh[3:6, 3:6] = Reye()
        Jh[:, [U[n] for n in CHAIN[s]]] = np.vstack((Jv, Jw))
        return (p, self.Rc @ R, Jh)

    def fkin(self):
        # both hands at current command q_c
        self.hands = {s: self.hand(s) for s in SIDES}

    def error(self, tg):
        # e(t_k) = e(x_d(t_k), x_c(t_k)), stored for next cycle
        # grip: ep of grip point, palm axis a_c x y_hat (two rows)
        egrip = [np.concatenate((ep(tg["hand"][s], p), PERP @ cross(R @ GRIPAXIS[s], ny())))
                 for (s, (p, R, _)) in self.hands.items()]
        self.err = {"grip":  np.concatenate(egrip),
                    "torso": np.concatenate((ep(tg["pd"], self.pc), eR(tg["Rd"], self.Rc)))}

    def step(self, tg, lam=None):
        lam = lam or self.lam

        # primary p, grip, jacobian and error from last cycle
        Jgrip = np.vstack([np.vstack((Jh[0:3], PERP @ Jh[3:6])) for (_, _, Jh) in self.hands.values()])
        xrgrip = np.concatenate([np.concatenate((tg["vhand"][s], np.zeros(2))) for s in SIDES]) \
                 + lam * self.err["grip"]

        # torso, pelvis position and orientation, error capped at emax
        et = np.concatenate([v * min(1, self.emax / max(np.linalg.norm(v), 1e-9))
                             for v in (self.err["torso"][0:3], self.err["torso"][3:6])])
        Jtor = np.eye(6, N)
        xrtor = np.concatenate((tg["vd"], tg["wd"])) + lam * et

        # waist held straight, extra task rows
        iw = [J[n] for n in WAIST]
        Jwst = np.eye(N)[[U[n] for n in WAIST]]
        xrwst = lam * (0 - self.qc[iw])

        # joint goal, upper body joints only (pelvis is all in task t)
        dq = tg["qgoal"] - self.qc
        qgdot = np.concatenate((np.zeros(6), self.lams * self.kgoal * dq[IUP]))

        # solve
        lock = {}
        for _ in range(8):
            Jlim = np.array([np.eye(N)[U[n]] for n in lock]).reshape(-1, N)
            Jp = np.vstack((Jgrip, Jlim))
            xrp = np.concatenate((xrgrip, list(lock.values())))
            Jt = np.vstack((Jp, Jtor, Jwst))
            xrt = np.concatenate((xrp, xrtor, xrwst))
            qcdot = self.solve(Jp, xrp, Jt, xrt, qgdot)
            for (n, rate) in lock.items():
                qcdot[U[n]] = rate
            qn = self.qc[IUP] + self.dt * qcdot[6:]
            new = {n: ((QHI[k] if qn[k] > QHI[k] else QLO[k]) - self.qc[i]) / self.dt
                   for (k, (n, i)) in enumerate(zip(UPPER, IUP))
                   if n not in lock and not (QLO[k] - 1e-9 <= qn[k] <= QHI[k] + 1e-9)}
            if not new:
                break
            lock.update(new)

        # qdot = [v, w, 29 joints], legs 0
        qdot = np.concatenate((qcdot[0:6], np.zeros(len(JOINTS))))
        qdot[[6 + i for i in IUP]] = qcdot[6:]

        # integrate q_c(t_k) = q_c(t_k-1) + dt qcdot, pelvis rotates about w
        (v, w) = (qdot[0:3], qdot[3:6])
        self.pc = self.pc + self.dt * v
        if np.linalg.norm(w) > 1e-12:
            self.Rc = Rotn(w / np.linalg.norm(w), np.linalg.norm(w) * self.dt) @ self.Rc
        self.qc = self.qc + self.dt * qdot[6:]

        # forward kinematics and error for next cycle
        self.fkin()
        self.error(tg)
        return {"qdot": qdot, "locked": sorted(lock)}

    def solve(self, Jp, xrp, Jt, xrt, qgdot):
        # secondary: task t with joint goal in its null space
        Jtinv = dinv(Jt, self.gammat)
        qsdot = Jtinv @ xrt + (np.eye(N) - Jtinv @ Jt) @ qgdot

        # speed cap: scale qsdot so no joint or pelvis speed passes vmax
        fast = max(np.abs(qsdot[6:]).max(), np.linalg.norm(qsdot[0:3]), np.linalg.norm(qsdot[3:6]))
        if fast > self.vmax:
            qsdot = qsdot * self.vmax / fast

        # primary: grip, with qsdot in its null space
        Jpinv = dinv(Jp, self.gamma)
        return Jpinv @ xrp + (np.eye(N) - Jpinv @ Jp) @ qsdot
