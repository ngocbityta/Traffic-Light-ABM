THOUGHT:
The paper makes an empirical claim (predicted arrival order, not legal priority, decides crossings), a simulator claim (31/31 and 29/31 criteria), and a counterfactual claim (strict priority causes large left-turn delay with no through benefit). I checked each against the paper's own numbers.

**Empirical rule**
- The 90.6%/93.3% accuracy is measured 3.5 s before the *first* vehicle reaches the common point, so the time origin depends on the outcome. At an outcome-independent anchor (12 m before the crossing), the lead predicts 81.6%, against 75.3% for the through vehicle's arrival time alone. The margin over gap acceptance shrinks from 12–14 points to about 6.
- Pairs that never met are predicted at 88.4%. Most of the accuracy is therefore kinematic, not evidence of a decision rule. The authors are honest about this, but the abstract does not convey it.
- 14,260 encounters come from only 1,268 left turners (about 11 each), so many pairs are easy. Adjacent pairs give 85.5% vs 58.2%. This is the more meaningful result, and it is still good.
- The met-minus-unmet gap in the video is −0.03 s (interval −0.12 to 0.07). The simulator with the estimated β0 yields 0.18 s, outside that interval, while β0 = 0 yields 0.07 s. This suggests β0 is partly a kinematic or measurement artifact that is injected into the simulator as behavior. The simulated even-chances lead overshoots (0.88 vs 0.69), which is consistent with this. The paper does not discuss it.

**Simulator validation**
- Hour 2 has little diagnostic power: repeating hour 1's values passes 25/27 non-flow criteria, the same as the model.
- Flows are nearly inputs, since vehicles are injected from observed stop-line crossings by cycle.
- Some tolerances are nearly vacuous (yielding stops 0.7% ± 5 points).
- Hour 2 is non-blind, and 13 criteria were added after visual inspection.
- Sharp yielding braking, the behavior at issue, is about 2.8 times too frequent and sits outside the scored criteria.

**Counterfactual**
- The abstract's 10.5 s uses parameters tuned for the other rule. Recalibration halves the added hour-1 standing.
- The gridlock claim rests on two seeds per clip with uncalibrated strict priority. At 1.5× demand both rules lock 1/6.
- The model's through median is 1.0 s too fast in hour 2, against a claimed effect of 0.14 s.

**Fit and novelty**
Arrival-order precedence is known, as the authors cite. The new parts are the dense-stream measurement, the never-met control and the integrated simulator. That is valuable for a transportation journal, but there is little ML contribution. Code and data are only available on request, and there is one site.

All required sections are present, so there is no deduction there. The authors are unusually candid, which I reward. I could not see the supplement, so claims resting on it are unchecked. I lean to reject for an ML venue, with a clear path to improvement.

REVIEW JSON:
```json
{
  "Summary": "The paper studies how left-turning, U-turning and opposing through vehicles resolve conflicts at a motorcycle-dominated (81%) signalized intersection in Hanoi with permitted left turns. From two hours of overhead video trajectories, it fits a logit model of crossing order and finds that the predicted arrival-time lead predicts who passes first far better than legal priority (90.6% with lead only and 93.3% with all terms, vs 66.7% for right of way). An even-chances lead of about 0.69 s favors through vehicles, and pairs from different signal cycles that never met show a similar value. The rule is embedded in a lane-free, non-overlapping planar microsimulation with 46 calibrated parameters. The model is calibrated on hour 1 and compared on hour 2 with SUMO's sublane model and an extended planar particle model. It meets 29 of 31 criteria on hour 2, against 19 for the best SUMO configuration and 21 for the particle model. Paired counterfactual simulations indicate that strict priority raises left-turn standing from 1.0 to 10.5 s per vehicle, with no meaningful benefit to through traffic and more frequent gridlock under scaled demand.",
  "Strengths": [
    "The empirical question is well motivated and under-measured: who goes first in dense, lane-free, motorcycle-dominated conflicts under a signal. The dataset is substantial for this setting (14,260 and 18,952 LVL encounters in the two hours).",
    "The 'pairs that never met' control is a clever identification device. The authors also test it inside the simulator, where the true rule is known, and report that it absorbs about 67% of a rule-level shift.",
    "The order rule is compared with several alternatives (right of way, distance, speed, gap acceptance with and without covariates). It transfers with frozen coefficients to the second hour, the crossing road and U-turns.",
    "Box-interior observables (occupancy, passing gaps, close passes, overlaps) are used in addition to flows and travel times. The comparison shows convincingly that aggregate metrics can hide implausible interactions, e.g. SUMO with 91-94% of left turners passing within 1 s of an opposing vehicle.",
    "The counterfactual design is careful: common random numbers, clip-level units to avoid pseudo-replication, locked runs reported separately, a recalibrated strict-priority variant, and parameter, time-step and update-order checks.",
    "The authors are unusually candid about non-blindness, unequal tuning budgets, residual behavioral mismatches and the limits of the null result on direct privilege."
  ],
  "Weaknesses": [
    "The headline accuracy depends on an outcome-conditioned time origin. The lead is evaluated 3.5 s before the first of the two vehicles reaches the common point. At the outcome-independent anchor the authors also report (12 m before the crossing), accuracy falls to 81.6%, against 75.3% for the through vehicle's arrival time alone. The advantage over a gap-type predictor thus shrinks from 12-14 points to about 6. The abstract and conclusions report only 'over nine of ten'.",
    "Much of the predictive accuracy is kinematic rather than behavioral. The lead predicts the order of pairs that never met at 88.4%, close to the 90.6% for real pairs. In addition, 14,260 encounters come from 1,268 left turners, so many pairs are non-adjacent and easy. The most informative result (adjacent pairs: 85.5% vs 58.2% for right of way) is buried in the text. The wording that the lead 'decides' or 'governs' the order is stronger than this evidence supports.",
    "The intercept β0 may be misinterpreted when transferred to the simulator. The observed met-minus-unmet gap is -0.03 s (interval -0.12 to 0.07 s). The simulator gives 0.18 s with the estimated β0, outside that interval, and 0.07 s with β0 = 0. This suggests β0 partly reflects kinematic or measurement effects that arise anyway, and that injecting it as a decision bias double-counts them. The overshoot in the simulated even-chances lead (0.88 vs 0.69 s in hour 1, 0.87 vs 0.62 s in hour 2) is consistent with this. The paper does not address the discrepancy, although β0 = 0 fits worse overall (27/31 and 26/31).",
    "The simulator does not reproduce its own interaction rule well. Refitting the logit on simulated trajectories changes several terms strongly: through vehicle is a car -0.59 vs -1.96, through vehicle slow 0.29 vs 2.76, turning vehicle slow -0.18 vs -1.02, and β0 -3.25 vs -2.40. Sharp yielding braking (>3 m/s2) is 9.4% vs 3.3% in the video, yet it is not among the 31 criteria. This is a central behavior for a paper about how vehicles yield.",
    "The hour-2 test has little diagnostic power. Repeating hour 1's observed values passes 25 of 27 non-flow criteria, the same as the model, with a similar mean error/limit (0.51 vs 0.47). The model's advantage over this naive forecast comes from the flow criteria, but the simulators receive the observed vehicles per stop line and cycle, so flows are close to inputs. Hour 2 was also used during earlier development. '29 of 31' should not be presented as strong evidence of generalization.",
    "The '31 criteria met' score is hard to interpret. The criteria are correlated, 13 were added after visual inspection of hour 1, the final calibration directly optimizes them, and some tolerances are very loose relative to the quantity measured (e.g. yielding vehicles that stopped: 0.7% with ±5 points). The even-chances criterion of ±0.3 s accepts values well outside the video's own confidence interval (0.59-0.78 s).",
    "The headline counterfactual uses parameters calibrated for the competing rule. After recalibration for strict priority, hour-1 left-turn standing falls from 8.1 to 4.2 s, and hour-2 standing is 6.9 s. The abstract reports only the unrecalibrated 10.5 s. The strict-priority condition also disables the car/HV-in-lanes override, so slightly more than the ordering rule changes.",
    "The gridlock claim under heavier demand is thinly supported. It uses two seeds per clip and unrecalibrated strict priority. Both rules lock in 1 of 6 runs at 1.5x demand, and the arrival-order lock rate is non-monotonic (1/6, 0/6, 2/6). The recalibrated strict-priority model does not appear to have been tested under scaled demand.",
    "The claim that strict priority does not benefit through traffic rests on a small effect (+0.14 s in the median) in a model whose median through time is already 0.5 s (hour 1) to 1.0 s (hour 2) faster than observed. The authors note that yielding losses may be understated, but the abstract states the conclusion without this caveat.",
    "The baseline comparison is asymmetric. The proposed model received about 2,000 global-search runs, 34 refinement evaluations and several rounds of structural inspection against the video. SUMO received 96 evaluations for 41 parameters, and neither baseline received structural refinement. The planar baseline is the authors' own extension of a model designed for one-directional traffic. No social-force or velocity-obstacle model is compared.",
    "Complexity and transferability are concerns. The model has 46 calibrated and 93 hand-set constants and relies on 8,783 observed reference paths from the same site. Evidence comes from one skewed intersection and two consecutive off-peak hours, so the general recommendation about 'such intersections' is under-supported.",
    "Novelty relative to prior work is moderate. Arrival-order precedence and arrival-time difference as a predictor are already reported (refs. 5, 26, 27, 28). The new elements are the dense-stream measurement, the unmet-pair control and the system-level counterfactual. For an ML venue there is little methodological ML contribution: perception uses fine-tuned off-the-shelf components, and the behavioral model is a logit.",
    "Reproducibility is limited because code, parameters, encounter tables and run outputs are available only on request. No reason is given for withholding the non-video material.",
    "The presentation is very dense. Many paragraphs pack in numbers, parenthetical caveats and supplement references, and key results are hard to separate from secondary checks. Tables 4 and 6 are difficult to read."
  ],
  "Originality": 3,
  "Quality": 2,
  "Clarity": 2,
  "Significance": 2,
  "Questions": [
    "Can you report all rule comparisons (right of way, gap acceptance with and without covariates, lead only, all terms) at an outcome-independent anchor, and separately for adjacent pairs only? If the advantage remains clear there, my view of the empirical claim would improve.",
    "The simulator's met-minus-unmet gap with the estimated β0 (0.18 s) lies outside the video's interval (-0.12 to 0.07 s), while β0 = 0 gives 0.07 s. How do you reconcile this with treating β0 as a behavioral head start? Could part of β0 come from the assumed class speeds and accelerations or from projection bias?",
    "What are the predictive log-loss, calibration and accuracy on never-met pairs of the full model, compared with real pairs? How much predictive value remains beyond kinematics?",
    "Why is the frequency of yielding braking above 3 m/s2 not one of the 31 criteria, given that how vehicles yield is central to the paper? What happens to the fit if it is included in the calibration?",
    "How do the model and baselines compare on hour 2 when flow and discharge criteria are excluded and the remaining criteria are weighted by the observed sampling variability instead of hand-set tolerances?",
    "What are the lock rates and left-turn throughput under scaled demand for the strict-priority model with its own recalibrated parameters, using more seeds?",
    "Can you add an intermediate counterfactual such as limited priority or a critical-gap rule with motorcycle-specific gaps? Strict priority over a 4.1 s horizon is an extreme alternative.",
    "How sensitive are the SUMO and planar results to a tuning budget comparable to that of the proposed model?",
    "Can you evaluate the frozen model on the unprocessed 15:30-17:30 recording? A truly blind peak-hour test would be the most persuasive addition.",
    "Can the code, parameters, anonymized trajectories and encounter table be released publicly, given that the privacy concern applies to the raw video?"
  ],
  "Limitations": [
    "The authors discuss limitations openly, including the single site, the non-blind second hour, the attenuated cross-cycle control, the unaudited positional error and the residual behavioral mismatches. This deserves credit. Several of these caveats should also appear in the abstract, where the claims are stated more strongly.",
    "Positional error is not measured. With a single oblique camera, a stream-dependent projection bias could shift the estimated 0.69 s lead directly. An independent check with surveyed points or an instrumented vehicle is needed.",
    "Generalization to peak demand, other geometries, other cities, rain and pedestrian activity is untested, and the use of observed site-specific paths limits application elsewhere.",
    "Counterfactual results hold driver adaptation fixed and exclude locked runs from paired means. They should be read as model-based scenarios, not predictions of the effect of enforcement.",
    "Potential societal impact: the results could be read as an argument against enforcing right of way. The study does not evaluate safety, and its model over-produces sharp braking and close passes, so any policy use should state explicitly that no safety conclusion can be drawn.",
    "The paper should state what permission or ethical review covered the video recording of road users, and how identifiable information such as faces and plates is stored and protected."
  ],
  "Ethical Concerns": false,
  "Soundness": 2,
  "Presentation": 2,
  "Contribution": 2,
  "Overall": 4,
  "Confidence": 3,
  "Decision": "Reject"
}
```
