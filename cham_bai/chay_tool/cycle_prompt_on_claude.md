# Peer reviews: "First-come, first-served in the intersection box"

I wrote these four reviews from different angles, but they all come from one model, so agreement between them is not independent confirmation. The supplementary material was not provided, so I could not check anything that rests on Sections S1–S11 or Tables S1–S11. The paper also says Claude helped with its code, analysis and text. I am a Claude model too and may share some blind spots.

---

## Review 1: Traffic behavior and empirical analysis

**1. Summary**
The paper uses two hours of overhead trajectories (81% motorcycles) from a Hanoi intersection to study who goes first when turning and opposing through vehicles conflict. It argues that predicted arrival-time difference ("lead") decides the order far better than legal priority. The rule is embedded in a lane-free simulator and compared with strict priority.

**2. Soundness: 2.5/4**
The dataset is rich, and the never-met pairs are a clever control. The main accuracy figure, however, depends on an outcome-anchored measurement time.
- **Anchoring:** Lead is evaluated 3.5 s before *the first of the two* reaches the common point. The first vehicle is therefore about 3.5 s away by construction, which partly encodes the outcome.
- **Effect:** At an outcome-independent moment (12 m before the crossing point), accuracy falls from 90.6% to 81.6%. The through vehicle's arrival time alone reaches 75.3%.
- **Consequence:** The advantage over a gap-type predictor shrinks from about 24 points (90.6% vs. 66.8%) to about 6.

**3. Presentation: 3/4**
Fig. 1 explains the concepts well, and Section 4 is readable. The 12 m result gets one sentence and is missing from the abstract and conclusions.

**4. Contribution: 3/4**
Arrival precedence is known from pairwise studies [5, 26, 27]. The new elements are the dense signalized stream, the scale (14,260 and 18,952 encounters), and the never-met baseline.

**5. Strengths**
- The never-met comparison separates kinematic ordering from reaction: 9.7% of never-met pairs pass within 0.5 s, against 0.2% of real ones.
- Yielding is well characterized: 0.97 m/s² median hardest braking, with only 0.7% stopping.
- The paper reports hard cases (adjacent pairs: 85.5% vs. 58.2% for right of way) and an independent reimplementation.

**6. Weaknesses**
- "Over nine of ten encounters" is the outcome-anchored figure and overstates real predictive ability.
- Never-met pairs already give 88.4%, so most of the accuracy reflects kinematics, not a behavioral rule. The better evidence is *who adjusts*, and that should lead the paper.
- "Transferring cleanly" to the crossing road is too strong. On HDT, β₀ changes sign (−2.40 to +1.40), γc goes from −1.96 to −6.22, and the even-chances lead is 0.05 s, not 0.69 s.

**7. Questions**
1. What are all the Table 2 accuracies when evaluated at outcome-independent moments, such as fixed distances or fixed clock times?
2. How does gap acceptance with all covariates perform at those same moments?
3. Why does the head start vanish on HDT? Is it the start-up of the SE stream or leftover precedence?

**8. Rating: 6/10**
The data and the question are valuable, but the headline claim needs re-measurement and reframing.

**9. Meta review: Accept, conditional on major revision**
The core finding probably survives in a weaker form. The outcome-independent results should become the primary ones.

---

## Review 2: Simulation, calibration and benchmarking

**1. Summary**
The paper presents a four-layer planar microsimulation with an arrival-order rule and non-overlapping bodies. It is calibrated on hour 1 and compared on hour 2 with SUMO SL2015 and a planar particle model, using 31 criteria.

**2. Soundness: 2/4**
The engineering is careful, but the validation has limited power.
- **Naive benchmark:** Repeating hour-1 observations passes 25 of the 27 non-flow criteria on hour 2, exactly as many as the model. Mean error/limit is 0.51 against 0.47.
- **Flow criteria:** The simulators receive the exact vehicles crossing each stop line in each cycle. Matching the four arm flows is therefore largely a test of not losing throughput.
- **Not blind:** Hour 2 was used during earlier development, as the authors disclose.

**3. Presentation: 2.5/4**
Algorithm 1 and Table 3 help. Many mechanisms are described only in words, and important details are left to the supplement.

**4. Contribution: 3/4**
A dense, lane-free junction simulator without body overlap is useful. The box-interior validation measures could be widely adopted.

**5. Strengths**
- The same measuring code and smoothing filter are applied to video and simulation.
- The integrity reporting is unusually candid, covering locks, removals, safeguard activations and the 5 Hz audit caveat.
- Giving the planar baseline the authors' own order rule helps separate motion from ordering.

**6. Weaknesses**
- **Complexity:** The model has 46 calibrated and 93 hand-set constants, with no sensitivity analysis reported for the hand-set ones.
- **Unequal effort:** The model had about 2,000 global-search runs, 34 refinement evaluations and structural inspection. SUMO had 96 evaluations for 41 parameters. The disclosure is good, but the abstract's 29 vs. 19 comparison carries no such caveat.
- **Criteria design:** Thirteen of the 31 criteria were added after visual review of hour 1, and the calibration objective is built on the same 31.
- **Rule not reproduced:** Refitting Eq. (1) to simulated trajectories gives γc = −0.59 (video −1.96) and γs = 0.29 (video 2.76). The even-chances lead is 0.88 s, not 0.69 s.
- **Braking:** Sharp yielding braking is 2.8 times too frequent (9.4% vs. 3.3%), which conflicts with the "early and gently" finding.

**7. Questions**
1. Can the unprocessed 15:30–17:30 recording serve as a truly blind test?
2. How do the results change with ±10–20% variation in the most influential hand-set constants?
3. Eq. (1) was estimated 3.5 s before the first passage but is applied every 0.2 s within a 4.1 s horizon. How does this mismatch affect the realized order?
4. How does SUMO perform with a matched search budget?

**8. Rating: 5/10**
The simulator is strong, but the evidence for out-of-sample validity is weak.

**9. Meta review: Reject in current form, encourage resubmission**
A blind test on the peak recording would address the most serious concern.

---

## Review 3: Statistics and causal inference

**1. Summary**
The paper fits clustered logit models of crossing order, uses never-met pairs to assess right-of-way privilege, and runs paired counterfactual simulations with common random numbers.

**2. Soundness: 2.5/4**
Several choices are good, including cycle clustering, clip-level units for the headline contrast, and a simulator check of the never-met method. Some inferences go further than the design allows.

**3. Presentation: 2.5/4**
Uncertainty is reported often, but caveats are packed into long parentheses and footnotes. Readers may miss which results are primary.

**4. Contribution: 3/4**
Testing the never-met estimator inside a simulator with known privilege is a real methodological contribution. It shows that the method absorbs about 67% of a rule shift.

**5. Strengths**
- The authors limit their own null result: it rules out a large privilege, not a moderate one.
- Locked runs are counted separately, and the censoring direction is discussed.
- Strict priority was recalibrated, a fairness check that many studies omit.

**6. Weaknesses**
- **"Only the rule changed" is inaccurate:** The strict-priority variant also disables override (iii) for cars and heavy vehicles already in the opposing lanes. The effects are confounded.
- **Headline effect size:** The abstract reports 1.0 to 10.5 s using parameters tuned for the competing rule. After recalibration, standing is 4.2 s in hour 1 and 6.9 s in hour 2. These figures belong in the abstract.
- **Possible tension over β₀:** The simulated met-minus-unmet gap is 0.18 s with the estimated β₀, outside the observed interval (−0.12 to 0.07 s). With β₀ = 0 it is 0.07 s, at the edge. The data may favor a smaller privilege than the model uses.
- **Few clusters:** Fifty cycles over two hours means roughly 25 clusters per hour for eight coefficients, so conventional clustered errors may be too small.
- **Inconsistent errors:** The transfer calibration slope uses pair-level errors, despite residual correlations of 0.51–0.75.
- **Gridlock evidence is thin:** Locks total 12/18 vs. 3/18 under scaled demand, but both rules lock 1/6 at 1.5×, with only two seeds per clip.

**7. Questions**
1. What is the strict-priority effect with override (iii) kept, and the effect of removing the override alone?
2. Do the conclusions hold under a wild cluster bootstrap?
3. Can β₀ be estimated by matching the observed met-minus-unmet gap in simulation?
4. Section 7.2 gives 8.1 s for unrecalibrated strict priority, while Table 6 implies 8.41 s. Is this due to a different set of surviving runs?

**8. Rating: 5/10**
The direction of the effect is credible. Its size and its attribution to a single rule are not yet secure.

**9. Meta review: Reject in current form, encourage resubmission**
Most fixes need re-analysis and a few additional runs, not new data collection.

---

## Review 4: Practice, relevance and clarity

**1. Summary**
The paper asks whether simulations of motorcycle-dominated intersections should assume strict right of way. It finds that doing so greatly exaggerates left-turn waiting and blocking without helping through traffic.

**2. Soundness: 3/4**
The practical conclusion is supported in direction by the video, the ablation and the recalibrated variant. The generalization rests on one skewed junction and two similar early-afternoon hours.

**3. Presentation: 2/4**
The introduction is excellent, but Sections 6 and 7 are very dense. Section 6.6 combines the transfer test, blindness disclosure, rule transfer and collision audit. Tables 4 and 6 need long captions to decode.

**4. Contribution: 3/4**
The topic matters for many Southeast Asian cities. The warning that flow-only validation can hide wrong yielding behavior is useful beyond this site.

**5. Strengths**
- The practical message is clear and backed by a mechanism: stalled left turners block through traffic.
- Count validation is strong (F1 99.60%, 98.8% correct entry–exit links).
- The limitations section is thorough, and the authors avoid causal safety claims.

**6. Weaknesses**
- **HCM comparison:** Footnote 1 assumes one left-turn lane, but Section 3.1 says riders turn from the BRT lane and cars from the innermost mixed lane. Part of the 1.36× and 1.91× surplus may come from this assumption.
- **Realism of the counterfactual:** Strict priority lets turners enter and stall in the box. Real enforcement might hold them at the stop line, which the authors mention only in a parenthesis.
- **Position accuracy:** Positional error is unaudited, although the analysis uses a 0.9 m crossing threshold and sub-second leads. Motorcycle mAP50–95 is 65.8%, which suggests loose box localization.
- **Baseline bias:** The model stands less than the video (1.0 vs. 1.7 s), and its through traffic is 0.5–1.0 s too fast.
- **Openness:** Code and trajectories are available only on request, which is weak for a model with about 160 parameters.

**7. Questions**
1. How does the HCM comparison change with two effective left-turn lanes or motorcycle-specific headways?
2. Can you simulate turners waiting behind the stop line under strict priority?
3. Can you measure position error with surveyed ground points or an instrumented vehicle?
4. Can the code and anonymized trajectories be deposited publicly?

**8. Rating: 6/10**
The paper is relevant and mostly convincing in direction, but it is hard to read and limited to one site.

**9. Meta review: Accept, conditional on major revision**
Shorten Sections 6–7, revise the HCM comparison and release the materials.

---

## Consolidated assessment

| Review | Focus | Rating | Recommendation |
|---|---|---|---|
| 1 | Behavior | 6 | Accept after major revision |
| 2 | Simulation | 5 | Reject, resubmit |
| 3 | Statistics | 5 | Reject, resubmit |
| 4 | Practice | 6 | Accept after major revision |
| **Mean** | | **5.5** | **Borderline** |

**Overall recommendation: major revision. If only Accept or Reject is allowed, Reject in current form with encouragement to resubmit.** The dataset, never-met control and simulator are real strengths, and the authors are candid about limitations. The problem is that the abstract and conclusions are stronger than the paper's own caveated results.

**Revisions in priority order**
1. Make outcome-independent prediction accuracy the primary result, and revise "over nine of ten."
2. Run a blind test on the 15:30–17:30 recording, and report the naive "repeat hour 1" benchmark prominently.
3. Isolate the priority rule from override (iii), and put the recalibrated strict-priority results in the abstract.
4. Reconcile the estimated β₀ with the observed met-minus-unmet gap.
5. Quantify trajectory position error and its effect on the 0.69 s head start.
6. Correct or justify the one-lane HCM assumption.
7. Use few-cluster inference, and test sensitivity to the hand-set constants.
8. Simplify Sections 6–7, and deposit the code and data publicly.
