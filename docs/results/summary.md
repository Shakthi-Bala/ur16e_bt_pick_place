**200 random scenes, each run with both trees** (same seed = same scene).

| Scenario | Scenes | Baseline placed | Recovery placed |
|---|---:|---:|---:|
| nominal | 89 | 70/89 = **79%** (69-86) | 81/89 = **91%** (83-95) |
| occluded | 41 | 3/41 = **7%** (3-19) | 33/41 = **80%** (66-90) |
| wall | 52 | 0/52 = **0%** (0-7) | 45/52 = **87%** (75-93) |
| occluded+wall | 18 | 0/18 = **0%** (0-18) | 11/18 = **61%** (39-80) |
| **All** | 200 | 73/200 = **36%** (30-43) | 170/200 = **85%** (79-89) |

Percentages with 95% Wilson intervals. Paired seeds: recovery placed and baseline did not in 97, the reverse in 0 (exact McNemar p = 1.3e-29). Silent failures (tree reported SUCCESS, object not placed): baseline 0, recovery 0.

Recovery-tree failures by last failing check: no_plan 20, empty_grasp 5, no_candidates 3, not_detected 2.
