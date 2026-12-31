## Summary
# Final Review Report

## Summary

The paper studies who passes first when left turners meet opposing through traffic at a motorcycle-dominated signalized intersection in Hanoi. It uses two hours of overhead video. The authors find that predicted arrival time describes the order better than legal priority. They build this order into a lane-free simulator, calibrate it on the first hour, and compare it with SUMO and an extended particle model on the second. They then impose strict priority in simulation and report much longer standing times for left turners.

The empirical core is valuable, and the authors disclose limits with unusual openness. The control with pairs that never met is the best idea in the paper. The main problem is that the abstract and conclusion do not carry the bounds that the body establishes. Three results need correction or new evidence before the central claims hold at their stated strength:

1. **Prediction of order.** The 90.6% accuracy is measured at a time defined by the outcome. At a fixed distance it is 81.6%.
2. **Validation.** On the 27 criteria that exclude arm flows, the simulator and a forecast that repeats hour 1 both meet 25.
3. **Counterfactual.** The rise from 1.0 to 10.5 s uses parameters tuned for the other rule. After recalibration, standing is 4.2 s in hour 1 and 6.9 s in hour 2.

All three can be addressed with data and code the authors already have, plus the unprocessed peak-hour recording they mention.

**Basis of this review.** I read the 20-page manuscript and cross-checked the arithmetic of its tables. The supplementary sections (S1-S11) were not in the file, so points that depend on them are marked as requests. External papers were assessed from their abstracts, not their full texts.

### ASCII Diagram — Paper Structure & Evidence Map

```text
Thesis: predicted arrival, not legal priority, orders crossings; assuming the wrong rule misleads simulation
|
+-- RQ1 Order of crossing
|     Evidence: 14,260 pairs, never-met control, transfer to hour 2 / HDT / U-turns
|     Gap: evaluation time uses the outcome; 88.4% also holds for pairs that never met
|     Status: PARTIALLY PROVEN (direction yes, size no)
|
+-- RQ2 Simulator validity
|     Evidence: 29/31 on hour 2, no overlaps, two baselines
|     Gap: ties with persistence on 27 non-flow criteria; unequal tuning effort
|     Status: PARTIALLY PROVEN (stable fit yes, prediction not shown)
|
+-- RQ3 Effect of strict priority
      Evidence: paired runs, dose-response in beta_0, +/-10% perturbations
      Gap: headline without recalibration; few runs behind the gridlock claim
      Status: PARTIALLY PROVEN (sign yes, magnitude no)
```

## Strengths
1. **A strong control for coincidental order.** Pairing left turners with through vehicles from other signal cycles asks how much order arises without interaction (Page 6 - Section 4.2). The authors then test, inside the simulator, how much this control hides (Page 7 - Section 4.2). Few studies of yielding do either.

2. **A rich and useful dataset.** The study covers 14,260 encounters in hour 1 and 18,952 in hour 2, in a traffic type that is common in practice and rarely measured in this detail. Counts, classes and entry-exit links are audited by hand (Page 4 - Section 3.2).

3. **Clear evidence on how drivers yield.** Only 0.7% of yielding through vehicles stop, their median hardest braking is 0.97 m/s², and passing costs them little more than a second (Page 7 - Section 4.3). This holds independently of the simulator.

4. **Validation inside the box.** The evaluation includes occupancy, gaps, close passes and overlaps, not only flows and travel times (Page 11 - Section 6.2; Page 13 - Table 4). It exposes failures that flows alone would miss: the particle model matches all four flows but passes far too close.

5. **Paired experiments with a graded response.** Matched random numbers, clip means as units for the headline contrast, and the sweep of $\beta_0$ make the sign of the strict-priority effect credible within the model (Pages 15-17 - Section 7).

6. **Candid reporting.** The authors disclose that hour 2 is not blind, that repeating hour 1 passes 25 criteria, that search budgets differ, and that sharp braking is overstated. Most concerns below can be verified because the authors supplied the numbers.

## Weaknesses
Ordered by risk to the central claims. All are fixable; the first two are critical until addressed.

### W1. The headline accuracy uses a moment defined by the outcome (critical)
- **Evidence.** The lead is computed 3.5 s before the first vehicle actually reaches the common point (Page 5 - Section 4.1). At 12 m before the point, which the authors describe as independent of the outcome, accuracy is 81.6%, not 90.6% (Page 6 - Section 4.2).
- **Impact.** The eventual winner is 3.5 s away by construction, so the lead partly encodes the result. The comparison with gap acceptance suffers most: the lead's advantage falls from about 24 points to about 6.
- **Repair.** Make an outcome-independent moment the primary analysis and apply it to every competing rule.

### W2. Hour 2 does not yet show predictive skill (critical)
- **Evidence.** On 27 non-flow criteria, the model and a forecast that repeats hour 1 both meet 25, with mean normalized errors of 0.47 and 0.51 (Page 14 - Section 6.6). The model's lead of 29 to 25 comes from the four arm flows, whose vehicles are given as input (Page 10 - Section 6.1).
- **Impact.** RQ2 is answered for stability of fit, not for prediction under new conditions.
- **Repair.** Run a frozen blind test on the peak-hour recording and compare it with persistence.

### W3. The strict-priority headline is not the fairest estimate (major)
- **Evidence.** After recalibration for strict priority, standing is 4.2 s in hour 1 and 6.9 s in hour 2, and none of 16 hour-2 runs locks (Page 16 - Section 7.2). The abstract gives only 10.5 s.
- **Impact.** The effect remains, but its size depends heavily on calibration. The gridlock experiment was not repeated with recalibrated parameters.
- **Repair.** Report both contrasts together and repeat the demand scaling with an equal search budget.

### W4. The baseline ranking mixes model quality with tuning effort (major)
- **Evidence.** SUMO received 96 evaluations; the proposed model received about 2,000 runs, 34 refinement evaluations and structural rounds (Pages 11-12 - Sections 6.3-6.4). The abstract says "calibrated alike".
- **Impact.** The difference between 19 and 29 criteria cannot be assigned to model structure.
- **Repair.** Match budgets, or show score against budget and correct the wording.

### W5. Position error is unmeasured (major)
- **Evidence.** The audit covers counts, classes and links. Position error is stated to be unaudited (Page 18 - Limitations).
- **Impact.** At 8 m/s, a 1 m bias between opposing streams shifts the lead by about 0.12 s, which matters for the 0.69 s head start and the -0.03 s privilege test.
- **Repair.** Measure bias by arm and propagate it to the lead.

### W6. The model misstates the behavior it is meant to explain (major)
- **Evidence.** Yielding above 3 m/s² occurs in 9.4% of cases against 3.3% in the video, and this is tracked outside the criteria table (Page 12 - Section 6.5). The refitted constant moves from -2.40 to -3.25 (Page 6 - Table 2).
- **Impact.** Late, hard yielding in the simulator may distort delay under both rules.
- **Repair.** Add this measure as a criterion, and check how the rule estimated at one instant behaves when applied every 0.2 s.

### W7. Reproducibility and hand-set constants (major)
- **Evidence.** 93 constants are manual, none is reported as perturbed, and code and data are available on request only (Page 8 - Section 5; Page 19 - Data availability).
- **Impact.** Readers cannot test whether blocking depends on, for example, the 7 m keep-clear distance or the 8 s release time.
- **Repair.** Screen the behavioral constants and archive code, parameters and the encounter table.

### W8. Conclusions reach beyond one site (minor to major)
- **Evidence.** The practice paragraph addresses "sites of this class" (Page 18 - Implications for practice) from one skewed junction and two similar hours.
- **Impact.** Authorities could read a delay result as advice against enforcement, although safety is not assessed.
- **Repair.** Bound the text to this site and to waiting inside the box.

## Key Issues
### Ranked error board

| Rank | Issue | Severity | Research-value impact | Validity risk | Fixability | Confidence |
|---|---|---|---|---|---|---|
| 1 | Lead evaluated at an outcome-defined time | Critical | High: RQ1 headline | High | High, existing data | High |
| 2 | Tie with persistence on non-flow criteria | Critical | High: RQ2 | High | Medium, needs a new recording processed | High |
| 3 | Strict-priority headline without recalibration | Major | High: RQ3 | Medium | High, existing code | High |
| 4 | Unequal tuning effort across models | Major | Medium | Medium | Medium, compute | High |
| 5 | Unmeasured position error | Major | Medium | Medium | Medium, field or manual marking | Medium |
| 6 | Sharp-yielding tail and distorted refit | Major | Medium | Medium | Medium | High |
| 7 | Untested manual constants, closed code | Major | Medium | Medium | High | High |

### Claim-evidence audit

| Claim | Label | What is missing | Safer wording |
|---|---|---|---|
| Arrival-time difference decides over nine of ten encounters | Partially proven | Outcome-independent evaluation as the primary result | "predicts 82% at a fixed distance and 91% at 3.5 s before the first passage" |
| No large per-encounter privilege | Partially proven | Position-bias check; interval for the simulated gap | "we find no sign of a large direct privilege; a moderate one remains possible" |
| The rule transfers cleanly | Partially proven | Four of eight coefficients shift at the nominal 5% level | "accuracy and the lead slope transfer; secondary terms vary" |
| The model reproduces another hour | Partially proven | Skill over persistence on non-flow criteria | "the fit remains stable in a similar hour with 18% more traffic" |
| The model outperforms SUMO | Partially proven | Matched search effort | "under the stated tuning effort" |
| Strict priority adds 9.6 s of standing | Partially proven | Joint reporting of the recalibrated result | "9.6 s with fixed parameters; 4.2 s and 6.9 s total standing after recalibration" |
| Strict priority causes more gridlock under heavier demand | Partially proven | More seeds; recalibrated runs; both rules lock 1 of 6 runs at 1.5 times demand | "at twice the observed left-turn demand and above" |
| Yielding is early and gentle | Proven for the median at this site | Matching by traffic state for the cost estimate | Keep, bounded to this site |

### Item for verification, not scored
The HDT coefficients of -6.22 and -5.55 may point to near-separation in a sample of 1,609 pairs (Page 6 - Table 2). I could not confirm this from the table. A penalized refit would settle it.

## Actionable Suggestions
### Must

**A1. Re-anchor the order analysis.** (Page 5 - Section 4.1; Page 6 - Section 4.2)
- Evaluate each pair at the first moment either vehicle is predicted to be within a fixed time of the common point, using only past information.
- Compare lead, right of way, gap acceptance with equal covariates, and never-met pairs at that moment.
- *Acceptance:* the lead beats gap acceptance with a cycle-clustered interval that excludes zero.
- *Revised text:* "We evaluate each pair at the first moment at which either vehicle is predicted to be within 3.5 s of the common point, using only information available at that moment."

**A2. Separate input-linked from behavioral criteria.** (Page 10 - Section 6.1; Page 13 - Table 4)
- Give one score for the four flows and three discharge counts, another for the other 24 criteria, and show persistence in both.
- *Revised text:* "On the 27 criteria that exclude arm flows, the model and a forecast that repeats hour 1 both meet 25, with mean normalized errors of 0.47 and 0.51."

**A3. Run the blind test.** (Page 19 - Conclusions)
- Freeze code, parameters, criteria and tolerances, archive them, then process the 15:30-17:30 recording.
- *Acceptance:* lower normalized error than persistence on non-flow criteria.

**A4. Report the counterfactual twice.** (Page 16 - Section 7.2)
- Put fixed-parameter and recalibrated results side by side in Table 7 and in the abstract.
- *Revised text:* "With parameters held fixed, strict priority raises left-turn standing by 9.6 s per vehicle. With parameters recalibrated for it, standing is 4.2 s in hour 1 and 6.9 s in hour 2."

**A5. Correct "calibrated alike".** (Page 1 - Abstract)
- *Revised text:* "tuned on the same hour against the same criteria, with smaller search budgets for the baselines".

**A6. Measure position error.** (Page 4 - Section 3.2)
- Mark wheel contacts in about 200 frames, report bias by arm, and propagate it to the lead.

**A7. Add the failing braking tail to Table 4.** (Page 12 - Section 6.5)
- State plainly that the model does not meet it under a ±5-point tolerance.

**A8. Archive the code, parameter file and anonymized encounter table.** (Page 19 - Data availability)

**A9. Add two missing comparisons to Related Work.** (Page 3 - Order of arrival)
- A passing-order study using arrival time and logistic regression [2], and a simulation of strict against nonstrict yielding [6].

### Nice-to-have

- **B1.** Rename "collision-free" to "non-overlapping", because the property is numerical (Page 9 - Section 5.2.2).
- **B2.** State which accelerations enter $t_{ij}$ in the simulator. The analysis uses 1.3 and 0.95 m/s², the calibrated model 1.68 and 1.25 m/s² (Page 9 - Section 5.3.1; Page 12 - Table 3).
- **B3.** Name the run set behind each hour-1 standing value: 7.8, 8.1 and 8.41 s (Page 16).
- **B4.** Show the sensitivity of the HCM ratio to the motorcycle equivalent (Page 5 - Section 3.3).
- **B5.** Test whether a simpler model without the four minor elements performs equally well (Page 17 - Section 7.5).

## Storyline Options + Writing Outlines
### Current storyline
Law assumes priority -> streets differ -> arrival order rules -> simulator with this rule -> strict priority would be costly. The line is clear, but it treats predictive accuracy as proof of a behavioral rule, although much of the order appears without interaction.

### Candidates

| Option | Arc | Problem alignment | Variable alignment | Contribution-evidence alignment |
|---|---|---|---|---|
| S1. Who makes room | Dense crossing -> order is mostly kinematic -> behavior lies in who yields and how -> simulator needs both -> effect of the legal rule | Strong | Strong: lead, spacing and braking all appear later | **Strongest**: rests on the best evidence |
| S2. What validation misses | Flows match -> behavior is wrong -> box observables reveal it -> new benchmark | Good | Good | Medium: needs the blind test first |
| S3. Cost of the wrong rule | Simulators assume priority -> impose it -> measure delay | Strong | Good | Medium: needs recalibrated results |

**Recommended: S1.** It turns the never-met result from a caveat into the central insight. S3 follows as the consequence.

**Title option:** "Who makes room? Crossing order and yielding in a lane-free microsimulation of a motorcycle-dominated signalized intersection"

### Abstract outline
- **S1, problem.** At motorcycle-dominated signalized intersections, left turners and opposing traffic share one area without lanes, while law and simulators assume that through traffic goes first. *Anchor: Page 1 - Introduction.*
- **S2, gap.** Earlier studies relate passing order to arrival time for isolated pairs; dense streams and effects on the whole intersection are not quantified. *Anchor: Page 3 - Order of arrival.*
- **S3, finding.** In two hours of trajectories, the predicted arrival-time difference identifies who passes first in 82% of encounters at a fixed distance and 91% at 3.5 s before the first passage; pairs that never met show nearly the same order, so the behavior lies in who makes room. *Anchor: Page 6 - Section 4.2.*
- **S4, method and test.** A non-overlapping lane-free simulator with this rule meets 29 of 31 criteria in a second, non-blind hour, against 25 for repeating the first hour and 19 and 21 for two baselines tuned with smaller budgets. *Anchor: Page 14 - Table 5.*
- **S5, implication.** In this simulator, strict priority raises left-turn standing from 1.0 to 10.5 s with fixed parameters, and to 4.2 and 6.9 s in the two hours after recalibration, without a gain for through traffic in the fixed-parameter runs. *Anchor: Page 16 - Section 7.2.*

### Introduction outline
- **P1, big picture.** Describe permitted left turns in motorcycle traffic and give one local fact: left turns run at 1.36 times the standard estimate. *Transition:* the standard estimate assumes a rule.
- **P2, the assumed rule.** Explain legal priority and its use in simulators and capacity procedures. State that observations from Hanoi and China already contradict it. *Transition:* what replaces it?
- **P3, gap.** Credit pairwise evidence on arrival time. Name three open questions: dense streams, order without interaction, consequences for the intersection. *Evidence: Page 3.*
- **P4, approach.** Introduce trajectories, never-met pairs, and a simulator in which the order rule can be exchanged. State that each rule is also tested with its own calibration. *Evidence: Sections 4, 5 and 7.*
- **P5, findings preview.** Give order accuracy at both moments, the yielding result, the validation result with persistence, and both counterfactual values. *Evidence: Tables 2, 5 and 7.*
- **P6, questions and contributions.** List RQ1-RQ3, then the contributions, each with its boundary: one site, two similar hours, no safety claim.

## Priority Revision Plan
| Priority | Action | Closes | Needs | Expected impact |
|---|---|---|---|---|
| P0-1 | Re-anchor the order analysis (A1) | W1 | Existing trajectories | RQ1 becomes defensible |
| P0-2 | Add persistence and split criteria in all scores (A2) | W2 in part | Existing outputs | Honest answer to RQ2 |
| P0-3 | Report both counterfactuals in the abstract, Table 7 and conclusion (A4) | W3 in part | Existing outputs | Removes the main overstatement |
| P0-4 | Blind peak-hour test (A3) | W2 | Unprocessed recording | Decides whether RQ2 holds |
| P1-1 | Repeat demand scaling with recalibrated strict priority and more seeds | W3 | Simulator runs | Firm gridlock claim |
| P1-2 | Match baseline budgets or show budget curves | W4 | Simulator runs | Fair ranking |
| P1-3 | Position-error audit (A6) | W5 | Manual marking or field drive | Supports the 0.69 s and -0.03 s results |
| P1-4 | Screen manual constants; archive code (A8) | W7 | Simulator runs, repository | Reproducibility |
| P2-1 | Improve yielding onset and add the tail criterion (A7) | W6 | Model change | Better match to observed yielding |
| P2-2 | Bound the practice section; add missing references (A9) | W8 | Text | Correct positioning |

### ASCII Diagram — Revision Strategy Roadmap

```text
[W1 outcome-defined moment] -> [A1 re-anchor]            -> [RQ1 size of effect is credible]
                                                                  |
[W2 tie with persistence]   -> [A2 split scores] -> [A3 blind] -> [RQ2 prediction shown or bounded]
                                                                  |
[W3 fixed parameters only]  -> [A4 report both] -> [P1-1 rerun] -> [RQ3 range instead of one number]
                                                                  |
[W4/W5/W7 fairness, error,  -> [P1-2, P1-3, P1-4]        -> [Conclusions survive scrutiny]
 openness]
```

### If the blind test fails
The paper remains publishable as an empirical study with an explanatory simulator. In that case, present the simulator as a tool for comparing rules, not as a validated predictor, and lead with the yielding evidence.

### Page Coverage Audit

| Page | Annotation Count | Coverage Status | Skip Reason |
|---|---|---|---|
| 1 | 4 | covered | - |
| 2 | 3 | covered | - |
| 3 | 1 | covered | See skipped paragraphs |
| 4 | 1 | covered | See skipped paragraphs |
| 5 | 3 | covered | - |
| 6 | 2 | covered | - |
| 7 | 3 | covered | See skipped paragraphs |
| 8 | 2 | covered | See skipped paragraphs |
| 9 | 3 | covered | - |
| 10 | 2 | covered | See skipped paragraphs |
| 11 | 3 | covered | - |
| 12 | 2 | covered | - |
| 13 | 1 | covered | - |
| 14 | 1 | covered | - |
| 15 | 2 | covered | See skipped paragraphs |
| 16 | 3 | covered | - |
| 17 | 2 | covered | See skipped paragraphs |
| 18 | 2 | covered | See skipped paragraphs |
| 19 | 2 | covered | - |
| 20 | 0 | skipped | Reference list |

Total: 42 annotations (33 suggestions, 8 issues, 1 verification).

### Skipped paragraphs
- **Page 3 - Behavior at intersections, Priority in practice, Calibration with video, Site:** background and site description; I found no defect that affects the claims.
- **Page 4 - Detection and tracking, Box entry and signal reading:** clearly reported; the remaining gap, position error, is covered in the trajectory paragraph.
- **Page 7 - Size, speed and group; Where nobody has the right of way; Weaving and waiting:** the first agrees with Table 2; the others are descriptive.
- **Page 8 - Queues; Path choice:** descriptive; the utility is covered on Page 9.
- **Page 10 - U-turns, Signals:** specific to the implementation, with no defect found.
- **Page 15 - Integrity audit; opening of Section 7.2:** the overlap audit states its own limits, and the strict-priority result is covered on Page 16.
- **Page 17 - HCM comparison:** covered by the annotation on Page 5.
- **Page 18 - Robustness checks and Limitations:** used as evidence in annotations on Pages 4, 8 and 19.

## Experiment Inventory & Research Experiment Plan
### Completed experiments

| Exp ID | Objective/Hypothesis | Setup (data/split/protocol/baselines) | Metrics | Main Outcome | Claim Supported | Current Limitation |
|---|---|---|---|---|---|---|
| E1 | Lead predicts order | Hour 1, 14,260 LVL pairs; right of way, distance, speed, gap acceptance | Accuracy, AUC | 90.6% lead only, 93.3% all terms | RQ1 | Time defined by the outcome |
| E2 | Order at a fixed distance | 12 m before the crossing point | Accuracy | Lead 81.6%, gap time 75.3% | RQ1 | Not used in the headline |
| E3 | Order without interaction | Pairs from different cycles | Accuracy, spacing | 88.4%; 9.7% against 0.2% within 0.5 s | RQ1 | Absorbs about 67% of a rule shift |
| E4 | Timing of the decision | State 6.5 s before first passage | Accuracy | 77.3% against 69.5% | RQ1 | Only two time points shown |
| E5 | Transfer of the rule | HDT, U-turns, hour 2 | Accuracy, Wald tests | 95.3%, 91.2%, 93.4% | RQ1 | Small gain over the parameter-free rule on HDT and U-turns |
| E6 | Manner of yielding | 1,348 yielding through vehicles | Braking, stops, delay | 0.7% stop; about 1.3 s cost | RQ1 | Groups not matched by density |
| E7 | Fit on hour 1 | 8 seeds, 31 criteria | Criteria met, $J_{31}$ | 31/31 | RQ2 | Criteria are also the objective |
| E8 | Test on hour 2 | 4 seeds; two baselines and persistence | Criteria met, $J_{31}$ | 29/31; persistence 25/31 | RQ2 | Not blind; tie on 27 non-flow criteria |
| E9 | Overlap audit | 7 saved runs at 5 Hz | Contacts | None in 310 million pairs | RQ2 | Numerical property only |
| E10 | Strict priority | 28 paired runs, 7 clips | Standing, time, locks | +9.6 s; 2 locks | RQ3 | Parameters tuned for the other rule |
| E11 | Strict priority recalibrated | 300 clip runs | Criteria met, standing | 21/31; 4.2 s and 6.9 s | RQ3 | Smaller budget; not in the abstract |
| E12 | Priority strength and horizon | Sweeps of $\beta_0$ and $H$ | Standing, locks | Graded response | RQ3 | Two seeds per clip |
| E13 | Demand scaling | 1.5, 2 and 2.5 times, 6 runs each | Locks, served turns | 12/18 against 3/18 locks | RQ3 | Few runs; not recalibrated |
| E14 | Other elements | Five ablations | Standing, locks | Only no weaving locks (7/12) | RQ3 | No retuning |
| E15 | Numerical robustness | ±10% on 40 parameters; time step; update order | Standing, criteria | Contrast stays at 6.2-9.3 s | RQ3 | 93 manual constants not varied |

### Gaps in research value
- **New knowledge.** The insight that order is largely kinematic and behavior lies in yielding is present but not isolated. E3 and E4 should be joined.
- **Reproducibility.** Closed code and untested constants limit reuse.
- **Practical impact.** One site, no safety evidence and a contrast sensitive to calibration do not yet support advice to road authorities.

### Proposed experiments

Compute figures use the stated speed of 45 times real time on one core, which is about 27 s for a 20-minute clip before warm-up. Manual effort is described, not timed, because the manuscript gives no basis for a duration.

| ID | Target Claim | Hypothesis | Minimal Design | Controls/Baselines | Metrics | Success Criterion | Estimated Cost/Time | Expected Paper-Quality Gain |
|---|---|---|---|---|---|---|---|---|
| N1 (P0) | RQ1 | Lead predicts order at an outcome-independent moment | Anchor at first predicted time of 2-6 s to the point | Right of way, gap acceptance, never-met pairs | Accuracy, Brier score | Interval for lead minus gap acceptance excludes zero | Reanalysis of existing trajectories | Validity of the main finding |
| N2 (P0) | RQ2 | The model predicts better than persistence | Frozen model on the 15:30-17:30 recording | Persistence, SUMO, particle model | Normalized error on 24 behavioral criteria | Lower error than persistence, cycle-bootstrap interval excluding zero | About 11 core-minutes for 4 seeds, plus processing and auditing the video | Decides RQ2 |
| N3 (P0) | RQ3 | The effect survives equal calibration | 2,000 clip runs for strict priority, then Table 7 again | Arrival order with its own calibration | Standing, network time, locks | Interval for the contrast excludes zero | About 15 core-hours | Fair counterfactual |
| N4 (P1) | RQ3 gridlock | Strict priority locks more often at high demand | 4 demand levels, 10 seeds, 3 clips, 3 variants (360 runs) | Arrival order; recalibrated strict | Lock probability | Clip-clustered intervals separate | About 2.7 core-hours | Firm capacity claim |
| N5 (P1) | RQ2 ranking | The ranking holds at equal budgets | Score against budget for all models, in clip runs | Same objective and seeds | Best $J_{31}$ | Curves flatten and order persists | Depends on SUMO run time, which is not reported | Fair comparison |
| N6 (P1) | RQ1 head start | Position bias does not explain 0.69 s | About 200 marked frames; bias by arm | Per-arm even-chances lead | Bias in m, shift in s | Shift well below 0.69 s and reported beside -0.03 s | Manual marking | Measurement validity |
| N7 (P1) | RQ3 mechanism | Blocking causes the loss for through traffic | Left turners wait at the stop line above a set number in the box | Strict priority waiting inside | Through mean time, standing | Clear change in through mean | About 13 core-minutes for 28 runs, plus a code change | Useful for practice |
| N8 (P2) | Robustness | Manual constants do not drive the contrast | ±20% screen of behavioral constants | Both rules | Standing contrast | Sign unchanged, range reported | Scales with the number of constants screened | Reproducibility |

### ASCII Diagram — Experiment Upgrade Plan

```text
P0  N1 re-anchored order ----------------------+
    N3 equal calibration for strict priority --+--> freeze model, rule, criteria --> N2 blind test
                                               |
P1  N6 position error --> informs N1 --------- +
    N3 --> N4 demand scaling with both calibrations
    N3 --> N7 waiting at the stop line
    N5 budget curves (independent)

P2  N8 screen of manual constants (after N3)
```

## Novelty Verification & Related-Work Matrix
The search used 10 calls and 16 distinct queries. External papers were judged from their abstracts, and the one deep-read request also returned only an abstract. Verdicts are therefore conservative.

### 9A. Contribution Novelty Verdict Board

| Claim ID | Author Contribution Claim | Key Evidence Papers [n] | Novelty Verdict Tag | Why | Confidence | Required Repositioning |
|---|---|---|---|---|---|---|
| C1 | A rule for crossing order based on predicted arrival, compared with priority, gap acceptance and never-met pairs | [1][2][3] | partially_overlapping | Arrival time and passing order are already linked for pairs. New: dense signalized motorcycle stream, never-met control, value of the right of way in seconds | Medium-high | Claim the control and the dense-stream measurement, not the arrival effect itself |
| C2 | A lane-free, non-overlapping junction simulator validated with box-interior observables | [7][8][9] | partially_overlapping | Planar and social-force models of mixed traffic exist, including left turns against through motorcycles. New: exchangeable order rule, hard non-overlap and box-level validation together | Medium | Present the combination as the contribution |
| C3 | Effect of strict priority on the whole intersection | [4][5][6] | partially_overlapping | Nonstrict left-turn capacity is modeled, and strict and nonstrict yielding have been compared in simulation at crosswalks. New: box blocking and paired contrasts at a real junction | Medium | Stress the blocking mechanism; report both calibrations |

### 9B. Related-Work Taxonomy Matrix

| Taxonomy Layer | Branch/Leaf | Representative Papers [n] | Common Assumptions | Difference vs This Paper | Novelty Risk Signal |
|---|---|---|---|---|---|
| Branch 1: Order of crossing | Leaf 1.1: Endogenous order from joint optimization | [1] | Drivers minimize shared interaction costs | Order is an explicit empirical rule here | Medium |
| Branch 1: Order of crossing | Leaf 1.2: Regression on observed passing order | [2][3] | Isolated pairs at unsignalized junctions | Dense stream, signal, never-met control | Medium-high |
| Branch 2: Nonstrict priority | Leaf 2.1: Left-turn behavior and capacity | [4][5] | Car traffic, left-turn groups | Motorcycles, trajectory-based simulation | Medium |
| Branch 2: Nonstrict priority | Leaf 2.2: Simulated strict against nonstrict yielding | [6] | Cellular automaton at crosswalks | Lane-free junction with box blocking | Medium |
| Branch 3: Planar mixed-traffic simulation | Leaf 3.1: Force and particle models | [7][8] | Interaction through forces | Explicit order and hard non-overlap | Medium |
| Branch 3: Planar mixed-traffic simulation | Leaf 3.2: Velocity-space crowd simulation | [9] | Built to test automated driving | Calibrated to traffic performance at one site | Low |

### 9C. Head-to-Head Comparison Matrix

| Ref [n] | Problem/Setting | Method Core | Strongest Overlap Point | Clear Difference | Impact on Final Judgment |
|---|---|---|---|---|---|
| [1] | Interactions inside intersections | Joint cost optimization | Model yields order of crossing vehicles | Pairs, no dense motorcycle stream | Narrows C1 |
| [2] | Priority-to-the-right junction, 202 cases | Logistic regression with arrival time | Same outcome variable and model family | Unsignalized, cars and bicycles | Narrows C1; should be cited |
| [3] | Cyclists and vehicles, unsignalized | Model from kinematics and cues | Predicts yielding from kinematics | Adds behavioral cues, small scale | Minor |
| [4] | Permitted left turns in China | Field observation | Nonstrict priority shown empirically | Cars; maneuver types, not order | Supports motivation |
| [5] | Permitted left-turn capacity | Probability model | Capacity without strict priority | Analytical, no box blocking | Candidate capacity baseline |
| [6] | Vehicles and bicycles at crosswalks | Cellular automaton | Strict against nonstrict in simulation | Crosswalk, not a junction | Narrows C3; should be cited |
| [7] | Left turn against through traffic, motorcycles | Social force | Nearest traffic setting | Order not exchangeable | Narrows C2 |
| [8] | Disordered mixed traffic | Particle model | Lane-free motion | One-directional; extended by the authors here | Baseline, name the extension |
| [9] | Dense unregulated urban traffic | Multi-agent motion model | Heterogeneous agents in the plane | Aimed at automated driving | Minor |

### ASCII Diagram — Related-Work Taxonomy Tree (Layered)

```text
Conflicts of mixed traffic at intersections (Root)
├── Branch 1: Order of crossing            value sought: who goes first, and why
│   ├── Leaf 1.1: Endogenous order from joint optimization [1]
│   └── Leaf 1.2: Regression on observed passing order [2][3]
│        └── THIS PAPER (C1): dense signalized stream + never-met control
├── Branch 2: Nonstrict priority           value sought: capacity and delay under real yielding
│   ├── Leaf 2.1: Left-turn behavior and capacity [4][5]
│   └── Leaf 2.2: Simulated strict against nonstrict yielding [6]
│        └── THIS PAPER (C3): whole junction, box blocking, paired contrasts
└── Branch 3: Planar mixed-traffic simulation   value sought: realistic lane-free motion
    ├── Leaf 3.1: Force and particle models [7][8]
    │    └── THIS PAPER (C2): exchangeable order rule + non-overlap + box-level validation
    └── Leaf 3.2: Velocity-space crowd simulation [9]
```

### Contribution-level Novelty Conclusion
**C1 is partially_overlapping:** arrival-based passing order is known for pairs [1][2][3], while the dense-stream measurement and never-met control appear new within this search. **C2 is partially_overlapping:** lane-free models exist [7][8][9], and the novelty lies in combining an exchangeable rule, non-overlap and box-level validation. **C3 is partially_overlapping:** nonstrict priority has been modeled [4][5] and contrasted in simulation [6], while box blocking at a real junction is a useful addition. The paper's position is strongest when it presents itself as a measurement and rule-comparison study, not as the discovery that arrival order matters.

## References
The search returned DOIs and no arXiv identifiers for most papers, so the DOI is given where no arXiv identifier exists.

[1] Microscopic Traffic Modeling Inside Intersections: Interactions Between Drivers doi:10.1287/trsc.2022.1163

[2] Do cyclists disregard ‘priority-to-the-right’ more often than motorists? doi:10.1016/j.trf.2024.09.010

[3] How do cyclists interact with motorized vehicles at unsignalized intersections? Modeling cyclists’ yielding behavior using naturalistic data doi:10.1016/j.aap.2023.107156

[4] Nonstrict Priority Left-Turning Maneuvers with a Permitted Phase at Signalized Intersections: Empirical Study in China doi:10.1061/jtepbs.0000015

[5] Estimating Permitted Left-Turn Capacities with Nonstrict Priority Crossing Maneuvers doi:10.1061/jtepbs.0000506

[6] A Mixed-Flow Cellular Automaton Model for Vehicle Nonstrict Priority Give-Way Behavior at Crosswalks doi:10.1155/2020/5073023

[7] Modelling Mixed Traffic Flow at Signalized IntersectionUsing Social Force Model doi:10.11175/easts.10.1734

[8] Self-driven particle model for mixed traffic and other disordered flows doi:10.1016/j.physa.2018.05.086

[9] Simulating Autonomous Driving in Massive Mixed Urban Traffic arXiv:2011.05767

## Scores
**Final Score: 5.5/10**

**Post-Revision Target: [7.0, 8.0]/10**

### Rationale

| Dimension | Assessment |
|---|---|
| Research value | Good. Rare trajectory evidence on an important traffic type, and a clear practical question |
| Novelty | Moderate. All three contributions overlap partly with earlier work; the never-met control and the rule comparison at junction level stand out |
| Soundness | Limited at present. The headline accuracy, the validation claim and the size of the counterfactual each need correction |
| Reproducibility | Limited. Methods are well described, but code and data are available on request only and 93 constants are untested |
| Clarity and candor | Good in the body; the abstract and conclusion are stronger than the evidence |

The paper has a real finding: at this junction, the vehicle that is due second usually makes room, whatever the law says. That deserves publication. The score reflects the distance between this finding and the stronger statements built on it.

The lower end of the target assumes that the re-anchored analysis, the split scores and both counterfactuals are reported, and that the blind test is run and discussed honestly even if the model does not beat persistence. The upper end requires the blind test to succeed and the strict-priority effect to survive equal calibration.

Most of the needed evidence already exists in the authors' files. A revision that leads with who makes room, and that states each effect as a range, would be considerably more convincing than the current version.