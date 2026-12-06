// C++ distance rollout: planner backend (GoalFlowPlanner(rollout_backend="cpp"), DEVIATIONS 2026-12-06). Same algorithm
// and structure as gfsem.models.rollout.rollout_distance (loop over candidates outside, steps inside), templated on the
// float type. Moved from scripts/rollout_port/rollout_cpp.cpp (equivalence-tested there) unchanged below this header.
// Built by scripts/build_rollout_ext.sh into src/gfsem/ext/ (binary git-ignored); never compiled at run time.
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <algorithm>
#include <cmath>
#include <vector>
#ifdef _OPENMP
#include <omp.h>
#endif

namespace py = pybind11;

template <typename F>
static void roll_one(const F* C, int T, F v, F st, const F* STK, const F* cf, int n_steps, F* out,
                     std::vector<F>& P, std::vector<F>& d, std::vector<F>& X, std::vector<F>& Y, std::vector<F>& S,
                     std::vector<F>& E) {
    const F wb2 = cf[0], wb = cf[1], srate = cf[2], smax = cf[3], look = cf[4], dt = cf[5], arc_len = cf[6],
            half = cf[7], eps6 = cf[8], big = cf[9], zero = cf[10], one = cf[11];
    P[0] = zero; P[1] = zero;
    for (int i = 0; i < T; ++i) { P[2 * (i + 1)] = C[2 * i]; P[2 * (i + 1) + 1] = C[2 * i + 1]; }
    F sx = P[2 * T] - P[2 * (T - 1)], sy = P[2 * T + 1] - P[2 * (T - 1) + 1];
    F nrm = std::sqrt(sx * sx + sy * sy);
    if (nrm < eps6) nrm = eps6;
    const F ldx = sx / nrm, ldy = sy / nrm;
    F arc_max = zero;
    for (int i = 0; i < T; ++i) {
        F ax = P[2 * (i + 1)] - P[2 * i], ay = P[2 * (i + 1) + 1] - P[2 * i + 1];
        arc_max = arc_max + std::sqrt(ax * ax + ay * ay);
    }
    F x = zero, y = zero, yaw = zero, s = zero;
    int near = 0, K = 1;
    X[0] = x; Y[0] = y; S[0] = s;
    for (int k = 0; k < n_steps; ++k) {
        for (int i = 0; i <= T; ++i) {
            F ex = P[2 * i] - x, ey = P[2 * i + 1] - y;
            d[i] = std::sqrt(ex * ex + ey * ey);
        }
        F best = big;
        int nn = near, hi = std::min(near + 4, T);
        for (int i = near; i <= hi; ++i) if (d[i] < best) { best = d[i]; nn = i; }
        near = nn;
        int j = -1;
        for (int i = near; i <= T; ++i) if (d[i] >= look) { j = i; break; }
        F tx, ty;
        if (j >= 0) { tx = P[2 * j]; ty = P[2 * j + 1]; }
        else {
            F e = look - d[T];
            if (e < zero) e = zero;
            tx = P[2 * T] + ldx * e; ty = P[2 * T + 1] + ldy * e;
        }
        F dx = tx - x, dy = ty - y;
        F c = std::cos(yaw), sn = std::sin(yaw);
        F lx = c * dx + sn * dy;
        F ly = -sn * dx + c * dy;
        F ld2 = lx * lx + ly * ly;
        if (ld2 < eps6) ld2 = eps6;
        F st_cmd = std::atan(wb2 * ly / ld2);
        F dd = st_cmd - st;
        if (dd < -srate) dd = -srate; else if (dd > srate) dd = srate;
        st = st + dd;
        if (st < -smax) st = -smax; else if (st > smax) st = smax;
        F yr = v * std::tan(st) / wb;
        F ym = yaw + half * yr * dt;
        F nx = x + v * std::cos(ym) * dt;
        F ny = y + v * std::sin(ym) * dt;
        s = s + std::hypot(nx - x, ny - y);
        x = nx; y = ny; yaw = yaw + yr * dt;
        X[K] = x; Y[K] = y; S[K] = s; ++K;
        if (s >= arc_len) break;
    }
    for (int t = 0; t < T; ++t) {
        F sk = STK[t];
        int i = K;
        for (int q = 0; q < K; ++q) if (S[q] >= sk) { i = q; break; }
        if (i < 1) i = 1;
        if (i > K - 1) i = K - 1;
        F s0 = S[i - 1], s1 = S[i];
        F den = s1 - s0;
        if (den < eps6) den = eps6;
        F f = (sk - s0) / den;
        if (f < zero) f = zero; else if (f > one) f = one;
        E[2 * t] = X[i - 1] + f * (X[i] - X[i - 1]);
        E[2 * t + 1] = Y[i - 1] + f * (Y[i] - Y[i - 1]);
    }
    // truncate_arc
    F cum = zero, px = zero, py = zero, prev = zero;
    int jfirst = T;
    for (int t = 0; t < T; ++t) {
        F ax = E[2 * t] - px, ay = E[2 * t + 1] - py;
        F cum_t = cum + std::sqrt(ax * ax + ay * ay);
        if (cum_t > arc_max && jfirst == T) { jfirst = t; prev = cum; }
        cum = cum_t; px = E[2 * t]; py = E[2 * t + 1];
    }
    if (jfirst < T) {
        int j = jfirst;
        F ax0 = j == 0 ? zero : E[2 * (j - 1)], ay0 = j == 0 ? zero : E[2 * (j - 1) + 1];
        F bx = E[2 * j], by = E[2 * j + 1];
        F gx = bx - ax0, gy = by - ay0;
        F seg = std::sqrt(gx * gx + gy * gy);
        if (seg < eps6) seg = eps6;
        F f = (arc_max - prev) / seg;
        if (f < zero) f = zero; else if (f > one) f = one;
        F cx = ax0 + f * (bx - ax0), cy = ay0 + f * (by - ay0);
        for (int t = j; t < T; ++t) { E[2 * t] = cx; E[2 * t + 1] = cy; }
    }
    for (int t = 0; t < 2 * T; ++t) out[t] = E[t];
}

template <typename F>
static py::array_t<F> rollout(py::array_t<F, py::array::c_style | py::array::forcecast> C,
                              py::array_t<F, py::array::c_style | py::array::forcecast> V,
                              py::array_t<F, py::array::c_style | py::array::forcecast> ST0,
                              py::array_t<F, py::array::c_style | py::array::forcecast> STK,
                              py::array_t<F, py::array::c_style | py::array::forcecast> cf, int n_steps, int threads) {
    const int N = (int)C.shape(0), T = (int)C.shape(1);
    py::array_t<F> out({(py::ssize_t)N, (py::ssize_t)T, (py::ssize_t)2});
    const F* c = C.data();
    const F* v = V.data();
    const F* s0 = ST0.data();
    const F* stk = STK.data();
    const F* k = cf.data();
    F* o = out.mutable_data();
    {
        py::gil_scoped_release nogil;
#ifdef _OPENMP
#pragma omp parallel num_threads(threads)
#endif
        {
            std::vector<F> P(2 * (T + 1)), d(T + 1), X(n_steps + 1), Y(n_steps + 1), S(n_steps + 1), E(2 * T);
#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
            for (int n = 0; n < N; ++n)
                roll_one<F>(c + 2 * T * n, T, v[n], s0[n], stk, k, n_steps, o + 2 * T * n, P, d, X, Y, S, E);
        }
    }
    (void)threads;
    return out;
}

PYBIND11_MODULE(rollout_cpp, m) {
    m.def("rollout_f32", &rollout<float>, "distance rollout, float32");
    m.def("rollout_f64", &rollout<double>, "distance rollout, float64");
#ifdef _OPENMP
    m.attr("openmp") = true;
#else
    m.attr("openmp") = false;
#endif
}
