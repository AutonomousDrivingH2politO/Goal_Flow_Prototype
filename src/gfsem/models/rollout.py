"""Curvature feasibility of trajectory candidates and their closed-loop rollout.

Each candidate (16 waypoints at 0.25 s, ego frame) is driven through the same pure pursuit
(2.5 m lookahead) and kinematic bicycle (steering limited to 10 deg, rate- and accel-limited) as the
teacher validation, so the scorer and critics judge the path Juno would actually drive.
Vectorised over candidates in torch (runs on the model's device).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import torch


@dataclass(frozen=True)
class RolloutConfig:
    wheelbase: float = 1.60
    max_steer_deg: float = 10.0
    max_steer_rate_deg: float = 40.0
    max_accel: float = 1.0
    max_decel: float = 3.0
    lookahead: float = 2.5
    dt: float = 0.05
    wp_dt: float = 0.25
    v_max: float = 4.5          # speed cap for the rollout's speed command (1.5 x the 3 m/s target)
    # "time" (all results so far): T waypoints at wp_dt, speed from their spacing. "distance" (Juno-conditions track,
    # DEVIATIONS 2026-11-28): T waypoints at equal arc length over arc_len; each candidate is driven at the current
    # speed (clamped to v_drive_min..v_max) and the executed positions are taken at the same arc-length stations.
    mode: str = "time"
    arc_len: float = 12.0
    v_drive_min: float = 1.0
    # distance mode only: "torch" (rollout_distance below, the default) or "cpp" (the prebuilt C++ port,
    # src/gfsem/ext/rollout_cpp.cpp; same algorithm, float32 within 5e-6 m; DEVIATIONS 2026-12-06)
    backend: str = "torch"

    @property
    def kappa_max(self) -> float:
        return math.tan(math.radians(self.max_steer_deg)) / self.wheelbase


def discrete_curvature(xy: torch.Tensor) -> torch.Tensor:
    """(..., T, 2) waypoints after the ego origin -> (..., T-1) curvature at interior points."""
    p = torch.cat([torch.zeros_like(xy[..., :1, :]), xy], -2)
    d = p[..., 1:, :] - p[..., :-1, :]
    th = torch.atan2(d[..., 1], d[..., 0])
    ds = d.norm(dim=-1)
    dth = torch.remainder(th[..., 1:] - th[..., :-1] + math.pi, 2 * math.pi) - math.pi
    seg = 0.5 * (ds[..., 1:] + ds[..., :-1])
    k = dth / seg.clamp_min(1e-3)
    return torch.where(seg > 0.05, k, torch.zeros_like(k))     # ignore near-stationary steps


def curvature_penalty(xy: torch.Tensor, kappa_max: float) -> torch.Tensor:
    """mean(relu(|kappa| - kappa_max)^2) over the interior curvatures of (..., T, 2) paths (differentiable).
    Auxiliary stage-B penalty, pre-registered follow-up (DEVIATIONS "Curvature penalty: draft"); off by default."""
    return torch.relu(discrete_curvature(xy).abs() - kappa_max).pow(2).mean()


def kappa_feasible(xy: torch.Tensor, cfg: RolloutConfig = RolloutConfig(), tol: float = 1.0) -> torch.Tensor:
    """(...,) bool: every interior curvature within tol * kappa_max."""
    return (discrete_curvature(xy).abs() <= tol * cfg.kappa_max).all(-1)


@torch.no_grad()
def rollout(cands: torch.Tensor, v0: torch.Tensor, steer0: torch.Tensor,
            cfg: RolloutConfig = RolloutConfig()) -> torch.Tensor:
    """Drive each candidate path with pure pursuit + bicycle from (0, 0, 0, v0, steer0).

    cands (N, T, 2) metric ego frame; v0, steer0 (N,). Returns executed positions (N, T, 2) at the
    candidates' own timestamps (k * wp_dt). The speed command follows each candidate's speed profile.
    """
    if cfg.mode == "distance":
        if cfg.backend == "cpp":
            return rollout_distance_cpp(cands, v0, steer0, cfg)
        return rollout_distance(cands, v0, steer0, cfg)
    N, T, _ = cands.shape
    dev, dt = cands.device, cfg.dt
    P = torch.cat([torch.zeros(N, 1, 2, device=dev, dtype=cands.dtype), cands], 1)      # (N, T+1, 2)
    seg = P[:, 1:] - P[:, :-1]
    # speed command from a smoothed copy of the candidate (a zigzag would imply a much higher speed
    # than its net progress), capped at v_max
    Ps = P.clone()
    Ps[:, 1:-1] = (P[:, :-2] + P[:, 1:-1] + P[:, 2:]) / 3
    seg_s = Ps[:, 1:] - Ps[:, :-1]
    v_ref = (seg_s.norm(dim=-1) / cfg.wp_dt).clamp(max=cfg.v_max)                        # (N, T)
    arc_max = seg_s.norm(dim=-1).sum(-1)                                                 # (N,)
    last_dir = seg[:, -1] / seg[:, -1].norm(dim=-1, keepdim=True).clamp_min(1e-6)
    x = torch.zeros(N, device=dev, dtype=cands.dtype)
    y = torch.zeros_like(x)
    yaw = torch.zeros_like(x)
    v = v0.to(cands.dtype).clone()
    st = steer0.to(cands.dtype).clone()
    near = torch.zeros(N, dtype=torch.long, device=dev)
    idx_ar = torch.arange(T + 1, device=dev)[None]
    smax, srate = math.radians(cfg.max_steer_deg), math.radians(cfg.max_steer_rate_deg) * dt
    per = int(round(cfg.wp_dt / dt))
    out = []
    for k in range(T * per):
        pos = torch.stack([x, y], -1)
        d = (P - pos[:, None]).norm(dim=-1)                                             # (N, T+1)
        # monotone progress: nearest point at or after the previous nearest, within a window
        win = (idx_ar >= near[:, None]) & (idx_ar <= near[:, None] + 4)
        near = torch.where(win, d, torch.full_like(d, 1e9)).argmin(1)
        ahead = (idx_ar >= near[:, None]) & (d >= cfg.lookahead)
        has = ahead.any(1)
        j = torch.where(ahead, idx_ar.expand(N, -1), torch.full_like(idx_ar.expand(N, -1), T + 1)).min(1).values
        tgt = P[torch.arange(N, device=dev), j.clamp(max=T)]
        ext = P[:, -1] + last_dir * (cfg.lookahead - d[:, -1]).clamp_min(0)[:, None]
        tgt = torch.where(has[:, None], tgt, ext)
        dx, dy = tgt[:, 0] - x, tgt[:, 1] - y
        c, s = torch.cos(yaw), torch.sin(yaw)
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        ld2 = (lx * lx + ly * ly).clamp_min(1e-6)
        st_cmd = torch.atan(cfg.wheelbase * 2 * ly / ld2)
        st = (st + (st_cmd - st).clamp(-srate, srate)).clamp(-smax, smax)
        v_cmd = v_ref[:, min(k // per, T - 1)]
        v_new = (v + (v_cmd - v).clamp(-cfg.max_decel * dt, cfg.max_accel * dt)).clamp_min(0)
        vm = 0.5 * (v + v_new)
        yr = vm * torch.tan(st) / cfg.wheelbase
        ym = yaw + 0.5 * yr * dt
        x, y, yaw, v = x + vm * torch.cos(ym) * dt, y + vm * torch.sin(ym) * dt, yaw + yr * dt, v_new
        if (k + 1) % per == 0:
            out.append(torch.stack([x, y], -1))
    E = torch.stack(out, 1)                                                              # (N, T, 2)
    return truncate_arc(E, arc_max)


@torch.no_grad()
def rollout_distance(cands: torch.Tensor, v0: torch.Tensor, steer0: torch.Tensor, cfg: RolloutConfig) -> torch.Tensor:
    """Distance-based rollout: drive each candidate (N, T, 2; arc-length waypoints) with the same pure pursuit and
    bicycle at constant speed v0 (clamped), record the path and return positions at arc length arc_len * k / T."""
    N, T, _ = cands.shape
    dev, dt = cands.device, cfg.dt
    P = torch.cat([torch.zeros(N, 1, 2, device=dev, dtype=cands.dtype), cands], 1)
    seg = P[:, 1:] - P[:, :-1]
    last_dir = seg[:, -1] / seg[:, -1].norm(dim=-1, keepdim=True).clamp_min(1e-6)
    arc_max = seg.norm(dim=-1).sum(-1)
    v = v0.to(cands.dtype).clamp(cfg.v_drive_min, cfg.v_max)
    st = steer0.to(cands.dtype).clone()
    x = torch.zeros(N, device=dev, dtype=cands.dtype)
    y, yaw = torch.zeros_like(x), torch.zeros_like(x)
    near = torch.zeros(N, dtype=torch.long, device=dev)
    idx_ar = torch.arange(T + 1, device=dev)[None]
    smax, srate = math.radians(cfg.max_steer_deg), math.radians(cfg.max_steer_rate_deg) * dt
    n_steps = int(math.ceil((cfg.arc_len + 0.5) / (float(v.min()) * dt)))
    xs, ys, ss = [x], [y], [torch.zeros_like(x)]
    s = torch.zeros_like(x)
    for _ in range(n_steps):
        pos = torch.stack([x, y], -1)
        d = (P - pos[:, None]).norm(dim=-1)
        win = (idx_ar >= near[:, None]) & (idx_ar <= near[:, None] + 4)
        near = torch.where(win, d, torch.full_like(d, 1e9)).argmin(1)
        ahead = (idx_ar >= near[:, None]) & (d >= cfg.lookahead)
        has = ahead.any(1)
        j = torch.where(ahead, idx_ar.expand(N, -1), torch.full_like(idx_ar.expand(N, -1), T + 1)).min(1).values
        tgt = P[torch.arange(N, device=dev), j.clamp(max=T)]
        ext = P[:, -1] + last_dir * (cfg.lookahead - d[:, -1]).clamp_min(0)[:, None]
        tgt = torch.where(has[:, None], tgt, ext)
        dx, dy = tgt[:, 0] - x, tgt[:, 1] - y
        c, sn = torch.cos(yaw), torch.sin(yaw)
        lx, ly = c * dx + sn * dy, -sn * dx + c * dy
        ld2 = (lx * lx + ly * ly).clamp_min(1e-6)
        st_cmd = torch.atan(cfg.wheelbase * 2 * ly / ld2)
        st = (st + (st_cmd - st).clamp(-srate, srate)).clamp(-smax, smax)
        yr = v * torch.tan(st) / cfg.wheelbase
        ym = yaw + 0.5 * yr * dt
        nx, ny = x + v * torch.cos(ym) * dt, y + v * torch.sin(ym) * dt
        s = s + torch.hypot(nx - x, ny - y)
        x, y, yaw = nx, ny, yaw + yr * dt
        xs.append(x); ys.append(y); ss.append(s)
        if bool((s >= cfg.arc_len).all()):
            break
    X, Y, S = torch.stack(xs, 1), torch.stack(ys, 1), torch.stack(ss, 1)            # (N, K)
    st_k = cfg.arc_len * torch.arange(1, T + 1, device=dev, dtype=cands.dtype) / T     # (T,)
    i = torch.searchsorted(S.contiguous(), st_k[None].expand(N, -1).contiguous()).clamp(1, S.shape[1] - 1)
    s0, s1 = S.gather(1, i - 1), S.gather(1, i)
    f = ((st_k[None] - s0) / (s1 - s0).clamp_min(1e-6)).clamp(0, 1)
    ex = X.gather(1, i - 1) + f * (X.gather(1, i) - X.gather(1, i - 1))
    ey = Y.gather(1, i - 1) + f * (Y.gather(1, i) - Y.gather(1, i - 1))
    return truncate_arc(torch.stack([ex, ey], -1), arc_max)


def rollout_distance_cpp(cands: torch.Tensor, v0: torch.Tensor, steer0: torch.Tensor, cfg: RolloutConfig) -> torch.Tensor:
    """rollout_distance through the prebuilt C++ extension (single thread). Inputs formed exactly as rollout_distance
    forms them (speed clamped in the candidates' dtype, step count from the batch minimum, stations arc_len * k / T)."""
    import numpy as np
    from ..ext import load_rollout_cpp
    ext = load_rollout_cpp()
    dt_ = cands.dtype
    assert dt_ in (torch.float32, torch.float64), dt_
    c = cands.detach().to("cpu")
    N, T, _ = c.shape
    v = v0.detach().to("cpu", dt_).clamp(cfg.v_drive_min, cfg.v_max)
    n_steps = int(math.ceil((cfg.arc_len + 0.5) / (float(v.min()) * cfg.dt)))
    npdt = np.float32 if dt_ == torch.float32 else np.float64
    stk = (cfg.arc_len * torch.arange(1, T + 1, dtype=dt_) / T).numpy()
    cf = np.array([cfg.wheelbase * 2, cfg.wheelbase, math.radians(cfg.max_steer_rate_deg) * cfg.dt,
                   math.radians(cfg.max_steer_deg), cfg.lookahead, cfg.dt, cfg.arc_len, 0.5, 1e-6, 1e9, 0.0, 1.0], npdt)
    fn = ext.rollout_f32 if dt_ == torch.float32 else ext.rollout_f64
    out = fn(np.ascontiguousarray(c.numpy()), np.ascontiguousarray(v.numpy()),
             np.ascontiguousarray(steer0.detach().to("cpu", dt_).numpy()), stk, cf, n_steps, 1)
    return torch.from_numpy(out).to(cands.device)


def truncate_arc(E: torch.Tensor, arc_max: torch.Tensor) -> torch.Tensor:
    """Clip each path (N, T, 2, from the ego origin) at arc length ``arc_max`` (N,): waypoints beyond
    it are moved back onto the path at that arc length, so an executed path never reaches further
    than the (smoothed) candidate it follows."""
    P = torch.cat([torch.zeros_like(E[:, :1]), E], 1)
    seg = (P[:, 1:] - P[:, :-1]).norm(dim=-1)
    cum = torch.cumsum(seg, 1)                                                           # (N, T)
    over = cum > arc_max[:, None]
    if not over.any():
        return E
    # point at arc_max along each path
    j = torch.clamp((~over).sum(1), max=E.shape[1] - 1)                                  # first index over
    ar = torch.arange(E.shape[0], device=E.device)
    prev_cum = torch.where(j > 0, cum[ar, (j - 1).clamp(min=0)], torch.zeros_like(arc_max))
    a = P[ar, j]
    b = P[ar, j + 1]
    f = ((arc_max - prev_cum) / seg[ar, j].clamp_min(1e-6)).clamp(0, 1)[:, None]
    cut = a + f * (b - a)
    return torch.where(over[..., None], cut[:, None, :], E)
