Overall rating: 5

Significance and novelty: The paper asks who goes first when permitted left turners cross opposing through traffic in a dense, motorcycle-dominated signalized intersection, and what a simulation loses by assuming strict legal priority. The question matters for Southeast and South Asian cities, where standard simulators and HCM-type procedures rest on lane discipline and strict priority.

The individual ingredients are not new. Arrival-time difference as a predictor of crossing order, non-strict priority, planar lane-free motion and logit crossing models all exist, as the authors acknowledge. The novelty lies in three things:
- the scale of the measurement (more than 14,000 encounters in hour 1 and nearly 19,000 in hour 2);
- the "never-met" cross-cycle control;
- the embedding of the estimated rule in a non-overlapping planar simulator, which is then used for a rule-swap counterfactual.

The contribution is potentially valuable to traffic simulation researchers. Its significance is limited by evidence from one site and two similar off-peak hours, a non-blind test, and headline claims stronger than the paper's own controls support.

Reasons for acceptance:

1. **Large, relevant empirical dataset.** Two hours of overhead trajectories cover left turns on two roads as well as U-turns. The crossing rule transfers with unchanged hour-1 coefficients to the crossing road (95.3%), U-turns (91.2%) and hour 2 (93.4%). Line counts and entry–exit links are audited manually.

2. **Thoughtful identification checks.** Pairing left turners with through vehicles from other signal cycles is a clever test of how much ordering arises without interaction. The authors also run this diagnostic inside the simulator, where the true rule is known. They report that it absorbs about 67% of a rule-level shift, which weakens their own null result.

3. **Validation beyond flows and travel times.** Box occupancy, left-turn advance, passing gaps, yielding behavior, close passes and body overlaps are all evaluated. The paper shows convincingly that a model can match flows while getting interactions badly wrong. For example, 91% of SUMOext left turners pass within 1 s of an opposing vehicle on hour 1, against 20% in the video.

4. **Extensive counterfactual analysis and candid reporting.** The study includes common random numbers, clip-level inference, ablations, parameter perturbations, numerical checks and a recalibration of the strict-priority variant. Locked runs, the non-blind status of hour 2 and residual model errors are disclosed.

Reasons for rejection:

1. **The headline "over nine of ten" is inflated by the evaluation design and is weak evidence of a behavioral rule.**
   - The lead is computed 3.5 s before the first of the two vehicles reaches the common point. This moment is defined using the realized outcome, and the paths and crossing points are also ex post. At a reference point the authors describe as independent of the outcome (12 m before the crossing point), lead accuracy falls to 81.6% (80.6% in hour 2). At 6.5 s before the first passage, the refitted model reaches only 77.3%, against 69.5% for right of way.
   - The lead predicts the order of pairs that never met with 88.4% accuracy, close to the 90.6% for real encounters. Most of the predictive power therefore reflects kinematics: the closer, faster vehicle usually arrives first. The behavioral evidence lies in the spacing adjustment (0.2% vs. 9.7% passing within 0.5 s), not in the headline accuracy.
   - The 14,260 LVL encounters involve only 1,268 left turners, or about 11 per left turner, and many of these pairs are not in real contention. On adjacent pairs, accuracy drops to 85.5%. Literal "first come, first served" is right in only 82.3% of LVL cases, and the higher figures need a fitted offset.
   - The comparators are weak. "The through vehicle always goes first" is not how priority works, since the law lets left turners use adequate gaps. The gap-acceptance model is a pairwise logit, not a sequential accept/reject model over the gaps each driver faces.

2. **The hour-2 validation has little power to show that the simulator predicts well.**
   - Repeating the observed hour-1 values passes 25 of 27 non-flow criteria, exactly the same as the model. The model's mean error/limit ratio is only slightly better (0.47 vs. 0.51). The model's advantage in criteria met (29 vs. 25 of 31) therefore comes entirely from the four arm flows.
   - Those flows are largely given to the simulator, which receives the vehicles that crossed each stop line in each cycle. Matching them shows that the model can discharge the supplied demand, not that it forecasts demand. The abstract reports 29/31 without mentioning the persistence benchmark.
   - Hour 2 was used in two sublane prototype runs and four planar iterations and motivated three fixes. Thirteen of the 31 criteria were added after visual review of hour 1. The abstract says "seen in earlier development", but the conclusions present the hour-2 result without this caveat.
   - Important mismatches remain within or outside the pass/fail scoring. Hour-2 median through time on LVL is 7.2 s against 8.2 s observed. Yielding above 3 m/s² occurs in 9.4% of cases against 3.3%. Refitting the rule to simulated trajectories gives β0 = −3.25 instead of −2.40 and γc = −0.59 instead of −1.96, so the simulator does not fully reproduce the rule it embeds.

3. **The strict-priority counterfactual is overstated and confounded with other modeling choices.**
   - The headline increase from 1.0 to 10.5 s uses parameters calibrated for arrival order. After recalibration, hour-1 standing falls from 8.1 to 4.2 s, hour-2 standing is 6.9 s, and none of the 16 hour-2 runs lock. The abstract gives only the unrecalibrated result.
   - The claim of "only the rule changed" is not strictly accurate, because strict priority also disables override (iii) for cars and heavy vehicles inside opposing lanes. Left turners still enter and wait inside the box, and gaps must exceed the horizon H (4.1 s). The result therefore describes one implementation of strict priority, not legal priority in general.
   - The claim that through traffic gains no meaningful benefit rests on a median shift of +0.14 s, while the model's median through time is already 0.5–1.0 s too fast. The effect is smaller than the model's bias on the same quantity.
   - The gridlock evidence is thin, with two seeds per clip. At 1.5× demand both rules lock in 1 of 6 runs. Arrival-order locks are non-monotonic (1/6, 0/6, 2/6). No pair survives at 2×, and one survives at 2.5×.

4. **Generality, baseline fairness and measurement validity are insufficient for the broad conclusion.**
   - All data come from one skewed intersection on one early afternoon. Peak traffic, other geometries and other sites are untested. Reference paths come from 8,783 observed trajectories at the same site, and the synthetic path formulas are untested. "Simulations of such intersections should therefore not take strict right of way for granted" is reasonable as a caution, but wider transfer is not demonstrated.
   - Tuning effort was unequal. The proposed model had about 2,000 global-search runs, 34 refinement evaluations and structural inspection rounds. SUMO had 96 evaluations for 41 parameters. The planar model had 1,000 clip runs but no structural rounds, and its crossing extension was written by the authors. No social-force or velocity-obstacle baseline is included.
   - The simulator has 46 calibrated and 93 hand-set constants, plus several overrides and deadlock-recovery actions. Only 40 calibrated parameters are perturbed, by ±10%, so the influence of the hand-set choices is largely unknown.
   - Positional error is unaudited, although encounters are defined at 0.9 m and the key offset is 0.69 s. A single oblique camera, occlusion and a bounding-box reference point could introduce direction-dependent bias. The manual audit validates counts, classes and links, not positions or speeds.

Suggestions for improvement:

1. **Recast the crossing-order claim around outcome-independent evidence.** Report accuracy at fixed distances or times that do not use the realized first arrival, with paths predicted from information available at that moment. Put the adjacent-pair and close-lead results next to the headline number, and state the 88.4% never-met result in the abstract. Add a proper sequential gap-acceptance model, and report calibration and log-loss with uncertainty clustered by cycle. The spacing and delay adjustments should be presented as the main behavioral evidence.

2. **Strengthen the out-of-sample test.** Process the 15:30–17:30 peak recording with the model, criteria and analysis code frozen beforehand, and ideally add a second intersection. Include the persistence benchmark in the main results table and the abstract. Separate criteria largely determined by the inputs from true predictions, and report continuous errors with uncertainty as well as pass counts.

3. **Make the strict-priority experiment more robust.** Lead with the recalibrated comparison and give the unrecalibrated one as a sensitivity case. Test several plausible implementations: different critical gaps decoupled from H, override (iii) kept on, and left turners held behind the stop line. Use more seeds at scaled demand, and analyze locking as an outcome with confidence intervals or survival methods. Discuss the through-traffic result explicitly against the model's 0.5–1.0 s speed bias.

4. **Improve measurement validation, baseline parity and reproducibility.** Quantify position and speed error with surveyed points, a GNSS-instrumented vehicle or a second camera view, then propagate it to the 0.69 s estimate. Give all models comparable tuning budgets, or plot performance against evaluations, and add at least one social-force or velocity-obstacle baseline. Run ablations or a global sensitivity analysis on the most influential hand-set constants and recovery rules. Deposit the code, parameters, encounter table and anonymized trajectories in a public repository instead of offering them on request.

<EOS>
