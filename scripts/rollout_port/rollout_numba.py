"""Numba port of gfsem.models.rollout.rollout_distance (profiling only; the planner does not use it).

Same algorithm and, where possible, the same operation order as the PyTorch code: pure pursuit (windowed nearest
point, first waypoint >= lookahead ahead of it, else the extension of the last segment) + kinematic bicycle (steer-rate
and steer limits) at constant speed v (clamped to v_drive_min..v_max in the wrapper, as torch does), positions at equal
arc-length stations, then truncate_arc. Loop over candidates outside, steps inside. The dtype follows the inputs
(float32 or float64): every constant is passed in that dtype so no float64 promotion happens in the float32 kernel.
Per candidate the loop stops once its own arc length reaches arc_len (torch stops when all have); later steps never
change the interpolated stations, so the result is the same.
"""
from __future__ import annotations

import math

import numpy as np
from numba import njit  # pyright: ignore[reportMissingImports]  (port venv .rollout_port only)


@njit(cache=False, fastmath=False)
def rollout_kernel(C, V, ST0, STK, cf, n_steps):
    # cf: wb2 (= float(wheelbase * 2)), wheelbase, srate, smax, lookahead, dt, arc_len, half, eps6, big, zero, one
    wb2, wb, srate, smax, look, dt, arc_len, half, eps6, big, zero, one = (cf[0], cf[1], cf[2], cf[3], cf[4], cf[5],
                                                                           cf[6], cf[7], cf[8], cf[9], cf[10], cf[11])
    N, T = C.shape[0], C.shape[1]
    out = np.empty((N, T, 2), C.dtype)
    P = np.empty((T + 1, 2), C.dtype)
    d = np.empty(T + 1, C.dtype)
    X = np.empty(n_steps + 1, C.dtype)
    Y = np.empty(n_steps + 1, C.dtype)
    S = np.empty(n_steps + 1, C.dtype)
    E = np.empty((T, 2), C.dtype)
    for n in range(N):
        P[0, 0] = zero
        P[0, 1] = zero
        for i in range(T):
            P[i + 1, 0] = C[n, i, 0]
            P[i + 1, 1] = C[n, i, 1]
        sx = P[T, 0] - P[T - 1, 0]
        sy = P[T, 1] - P[T - 1, 1]
        nrm = math.sqrt(sx * sx + sy * sy)
        if nrm < eps6:
            nrm = eps6
        ldx, ldy = sx / nrm, sy / nrm
        arc_max = zero
        for i in range(T):
            ax = P[i + 1, 0] - P[i, 0]
            ay = P[i + 1, 1] - P[i, 1]
            arc_max = arc_max + math.sqrt(ax * ax + ay * ay)
        v = V[n]
        st = ST0[n]
        x = zero
        y = zero
        yaw = zero
        s = zero
        near = 0
        X[0] = x
        Y[0] = y
        S[0] = s
        K = 1
        for _ in range(n_steps):
            for i in range(T + 1):
                ex_ = P[i, 0] - x
                ey_ = P[i, 1] - y
                d[i] = math.sqrt(ex_ * ex_ + ey_ * ey_)
            best = big
            nn = near
            hi = near + 4
            if hi > T:
                hi = T
            for i in range(near, hi + 1):
                if d[i] < best:
                    best = d[i]
                    nn = i
            near = nn
            j = -1
            for i in range(near, T + 1):
                if d[i] >= look:
                    j = i
                    break
            if j >= 0:
                tx, ty = P[j, 0], P[j, 1]
            else:
                e = look - d[T]
                if e < zero:
                    e = zero
                tx, ty = P[T, 0] + ldx * e, P[T, 1] + ldy * e
            dx, dy = tx - x, ty - y
            c, sn = math.cos(yaw), math.sin(yaw)
            lx = c * dx + sn * dy
            ly = -sn * dx + c * dy
            ld2 = lx * lx + ly * ly
            if ld2 < eps6:
                ld2 = eps6
            st_cmd = math.atan(wb2 * ly / ld2)
            dd = st_cmd - st
            if dd < -srate:
                dd = -srate
            elif dd > srate:
                dd = srate
            st = st + dd
            if st < -smax:
                st = -smax
            elif st > smax:
                st = smax
            yr = v * math.tan(st) / wb
            ym = yaw + half * yr * dt
            nx = x + v * math.cos(ym) * dt
            ny = y + v * math.sin(ym) * dt
            s = s + math.hypot(nx - x, ny - y)
            x, y, yaw = nx, ny, yaw + yr * dt
            X[K] = x
            Y[K] = y
            S[K] = s
            K += 1
            if s >= arc_len:
                break
        for t in range(T):
            sk = STK[t]
            i = K                                   # searchsorted (left): first S >= sk
            for q in range(K):
                if S[q] >= sk:
                    i = q
                    break
            if i < 1:
                i = 1
            if i > K - 1:
                i = K - 1
            s0, s1 = S[i - 1], S[i]
            den = s1 - s0
            if den < eps6:
                den = eps6
            f = (sk - s0) / den
            if f < zero:
                f = zero
            elif f > one:
                f = one
            E[t, 0] = X[i - 1] + f * (X[i] - X[i - 1])
            E[t, 1] = Y[i - 1] + f * (Y[i] - Y[i - 1])
        # truncate_arc
        cum = zero
        px, py = zero, zero
        jfirst = T
        prev = zero
        for t in range(T):
            ax, ay = E[t, 0] - px, E[t, 1] - py
            cum_t = cum + math.sqrt(ax * ax + ay * ay)
            if cum_t > arc_max and jfirst == T:
                jfirst = t
                prev = cum
            cum = cum_t
            px, py = E[t, 0], E[t, 1]
        if jfirst < T:
            j = jfirst                              # == min(#not-over, T - 1) since cum is monotone
            ax0 = zero if j == 0 else E[j - 1, 0]
            ay0 = zero if j == 0 else E[j - 1, 1]
            bx, by = E[j, 0], E[j, 1]
            gx, gy = bx - ax0, by - ay0
            seg = math.sqrt(gx * gx + gy * gy)
            if seg < eps6:
                seg = eps6
            f = (arc_max - prev) / seg
            if f < zero:
                f = zero
            elif f > one:
                f = one
            cx, cy = ax0 + f * (bx - ax0), ay0 + f * (by - ay0)
            for t in range(j, T):
                E[t, 0] = cx
                E[t, 1] = cy
        for t in range(T):
            out[n, t, 0] = E[t, 0]
            out[n, t, 1] = E[t, 1]
    return out
