# Exit-fix rule applied to the pooled exits of the completed runs (2026-12-06)

Rule: DEVIATIONS "PRE-REGISTERED (Can, 2026-12-05 17:50): choice of the track-exit fix", as amended by the plan change
(all exits of the runs actually completed, >= 30 classified). Every exit replayed with the run's settings and the full
logging (`scripts/classify_exits.py --run R<k>`), decision scan = last `plan` call; all 44 replays reproduce their rows.

| run | exits | (i) | (ii) | (iii) | (iv) | unclassifiable (last call a brake) |
|---|---|---|---|---|---|---|
| R1 (seed 0, B_best, w12) | 19 | 0 | 14 | 0 | 0 | 5 |
| R2 (seed 0, B_best, w14) | 9 | 0 | 7 | 0 | 0 | 2 |
| R7 (seed 0, B, w12) | 16 | 0 | 11 | 0 | 0 | 5 |
| **pooled** | **44** | **0** | **32 (100% of classified)** | **0** | **0** | **12** |

Classified 32 >= 30: the minimum is met (not "low confidence"). Decision, first match: rule 1, (ii) >= 50% ->
**hard edge check, without `_refine`** (margin 0 m per the edge-margin addendum; the 0.12 m circle margin unchanged).
This is Slot 2's fix; `_refine` stays gated as pre-registered (Slot 3 vs Slot 1).
