# ADE, the training loss, and better options for GoalFlow

Dec 5, 2026 · @Can

A stronger loss toward the teacher path won't make GoalFlow drive better. ADE measures distance from one teacher path, while a pin slalom often has several correct paths. Better targets: choose checkpoints by best-of-K distance plus drivability, add a hard track-edge check, and possibly an edge penalty or near-field weighting.

## What ADE is

Each GoalFlow plan has 16 waypoints over 12 m, one every 0.75 m. With model waypoints ŷ₁…ŷ₁₆ and teacher waypoints y₁…y₁₆, ADE (average displacement error) is the mean point-to-point distance:

```latex
\text{ADE} = \frac{1}{T}\sum_{t=1}^{T}\big\lVert \hat y_t - y_t \big\rVert_2, \qquad T = 16
```

An ADE of 1.17 m means each model waypoint sits on average 1.17 m from the teacher's matching waypoint. FDE (final displacement error) looks only at the last point, ‖ŷ\_T − y\_T‖.

All three Juno-conditions seeds reach almost the same best validation ADE (1.168, 1.187, 1.191 m), early in stage B, and never improve on it afterwards.

## What the training loss already does

GoalFlow is trained with flow matching, not with ADE. Noise x₀ \~ N(0, I) and the teacher path x₁ = y are mixed at a random time τ ∈ \[0, 1\]:

```latex
x_\tau = (1-\tau)\,x_0 + \tau\,x_1
```

The network v\_θ learns the direction that moves noise toward the teacher path, given the scene c and the goal point g:

```latex
\mathcal L_{\text{flow}} = \mathbb E_{\tau,\,x_0}\Big[\big\lVert v_\theta(x_\tau, \tau, c, g) - (x_1 - x_0)\big\rVert^2\Big]
```

This is already a squared error against the teacher path, applied at every step of the generation. Scaling it up only changes the effective learning rate. A "more aggressive" teacher loss would therefore mean adding ADE itself, or a higher power of it, as an extra term.

## Why ADE stops at about 1.17 m

The floor is mostly multimodality, not model error: in a slalom there are often two or three valid gaps, and the teacher takes only one.

&#91;embedded content: pin slalom with two valid gaps · illustration\]

The model's path drives perfectly, yet its middle waypoints sit more than a metre from the teacher's. Repeated over many scenes, that creates a floor training can't go below. A loss that pushes harder toward the one teacher path can only reduce that error by hedging between the gaps, pulling the output toward the average, straight through the pin. Flow matching with goal points exists so the model can commit to one gap instead.

The seeds show the same split: ADE stays flat for the last \~10,000 steps, while the share of curvature-feasible raw paths rises from 0.28–0.45 at the best-ADE checkpoint to 0.68–0.75 at the end.

## Better options

### (a) Choose checkpoints by best-of-K distance, not average distance

Generate K candidate paths for the same scene (GoalFlow already makes M = 128 before NMS; for scoring, use the K that remain after NMS) and score only the one closest to the teacher:

```latex
\text{minADE}_K = \min_{k=1..K}\; \frac{1}{T}\sum_{t=1}^{T}\big\lVert \hat y^{(k)}_t - y_t\big\rVert_2
```

If the model found the teacher's gap among its candidates, it isn't penalised for also proposing the other gap. Combine it with drivability, so the chosen checkpoint is both close to the teacher and steerable:

```latex
\text{pick the checkpoint with the lowest } \text{minADE}_K \text{ among those with } \kappa_{\text{ok,raw}} \ge 0.6
```

The 0.6 is an example; the real threshold is written down before any result is seen. This needs no retraining, only a new metric on the existing validation pass, and it answers the R7 question directly.

### (b) Weight the near waypoints more

The car drives only the first metre or two of each plan before replanning, so errors close to the car matter most. Waypoint t, at distance s\_t along the path, gets the weight

```latex
w_t = 1 + \alpha\, e^{-s_t / s_0}, \qquad \alpha = 2,\; s_0 = 3\ \text{m}
```

used inside the flow loss:

```latex
\mathcal L_{\text{flow},w} = \mathbb E\Big[\tfrac{1}{\sum_t w_t}\sum_{t=1}^{T} w_t \,\big\lVert v_{\theta,t} - (x_{1,t} - x_{0,t})\big\rVert^2\Big]
```

&#91;embedded content: computed from the weight formula · 16 waypoints over 12 m\]

This is still a teacher-distance loss, focused on the part the car actually drives. It doesn't fix the multimodality problem, so the expected gain is modest.

### (c) Penalise leaving the track

The R1 exits were footprints 4–11 cm over the right edge. From the network's output, estimate the finished path in one step, x̂₁ = x\_τ + (1 − τ) v\_θ, and penalise any footprint corner outside the track:

```latex
\mathcal L_{\text{edge}} = \frac{1}{T}\sum_{t=1}^{T}\sum_{c\,\in\,\text{corners}} \max\!\big(0,\; d_{\text{out}}(c_t) + m\big)^2
```

d\_out is the signed distance outside the track edge (negative inside) and m a small margin, e.g. 0.05 m. Total loss: L = L\_flow + λ · L\_edge. It is zero for every valid gap, so it doesn't fight the multimodality. It goes next to the hard edge check in the safety filter, never in place of it: a loss makes exits rarer, the filter makes them impossible.

## Priority

| Idea | Cost | Targets | When |
| --- | --- | --- | --- |
| minADE + drivability for checkpoint choice | metric only, no retraining | checkpoint choice | with the R7 result |
| Hard edge check in the safety filter | code, no retraining | the exits | first draft after R1–R12 |
| Edge penalty (c) | retrain | exits, earlier | if the filter alone isn't enough |
| Near-field weighting (b) | retrain | near-field accuracy | low priority |
| Stronger teacher-distance loss | retrain | the ADE number | not recommended |

None of these touches R1's biggest problem: 90 of 130 stalls were phantom obstacles in near-field memory, a perception issue. The persistence and phantom-classifier drafts cover that. Everything here waits until R1–R12 finish with the registered settings.
