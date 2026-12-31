# Methods and technical review (strict policy)

**Scope:** I reviewed the manuscript text only. I did not see the supplement (S1–S11), code, data or rendered figures. Points marked "check" may already be answered there. I recomputed figures from values printed in the text but reproduced no analysis, and I did not check the references externally.

**Verdict:** major revision.

| Severity | Count |
|---|---|
| CRITICAL | 0 |
| MAJOR | 9 |
| MINOR | 7 |

I found no CRITICAL defect. The qualitative conclusion that strict priority does not describe this site has independent support: 1,348 through vehicles let a left turner pass, and strict priority fits poorly even after recalibration. However, several headline statements are stronger than the evidence, and M1, M2, M4 and M5 affect primary claims.

## 1. Method validity and assumptions

**M1. MAJOR: The "nine of ten" accuracy is weak evidence that arrival order *decides* who goes first.**
*Location: Abstract; Section 4.1; Section 4.2, paragraphs 1–2; Section 9 (RQ1)*

- **Excerpt:** "the predicted arrival-time difference, not legal priority, largely decides who passes first: it predicts over nine of ten encounters."
- **Near-equal null:** Pairs that never met are predicted at 88.4%, against 90.6% for real pairs. Most of the accuracy therefore arises without any interaction.
- **Outcome-dependent clock:** The state is taken 3.5 s before the *first* vehicle arrives. At the outcome-independent point (12 m), the lead scores 81.6% and the through vehicle's arrival time alone scores 75.3%. The advantage falls from about 24 points to about 6.
- **Fitted offset:** The literal rule scores 82.3% on LVL. Exceeding 90% there requires a fitted head start.
- **Easy pairs:** 14,260 encounters come from 1,268 left turners, about 11 each. On the adjacent, contested pairs, accuracy is 85.5%.
- **Revision:** Put the 12 m result, the never-met result and the adjacent-pair result beside the headline figure. Replace "decides" with "predicts". Base the behavioral claim on who makes room, which is the stronger evidence.

**M2. MAJOR: The logit coefficients are not identified as behavioral rule parameters, yet they are used as such.**
*Location: Section 4.2 "Direct privilege"; Section 5.3.1; Section 6.5; Table 2, last column*

- **Failed recovery:** The simulator offers a known-truth test. Refitting its output does not return several inputs:

| Coefficient | Input | Refitted |
|---|---|---|
| β0 | −2.40 | −3.25 |
| γc | −1.96 | −0.59 |
| γs | 2.76 | 0.29 |
| βs | −1.02 | −0.18 |

- **The authors' own diagnostic points toward a weaker β0:** The simulated met-minus-unmet gap is 0.07 s at β0 = 0 and 0.18 s with the estimated β0. The observed gap is −0.03 s (−0.12 to 0.07). Taken at face value, the estimated β0 falls outside the observed interval, while β0 = 0 sits at its edge.
- **Possible double counting:** Imposing β0 on top of stream effects that the simulation already generates may explain the overshoot in even-chances lead (0.88 s against 0.69 s).
- **Consequence:** "What the right of way is worth" (RQ1) is not established. The strict-priority contrast is less exposed, because β0 = 0 still meets 27/31 and 26/31 criteria.
- **Revision:** Call the coefficients reduced-form. Report uncertainty on the simulated gaps. Either estimate β0 by matching simulated to observed statistics, or present β0 = 0 as an equally plausible variant.

**M3. MAJOR: Transfer to the crossing road and U-turns is overstated.**
*Location: Contribution 1; Table 2; Section 9 ("transferring cleanly")*

- **U-turns:** LVL coefficients score 91.2%, against 90.9% for the literal rule with no fitted parameters. The simulator itself uses separate U-turn coefficients.
- **HDT:** The even-chances lead is 0.05 s, against 0.69 s on LVL. β0 changes sign (+1.40 against −2.40) and γc is −6.22 against −1.96. The simulator nevertheless applies LVL coefficients there.
- **Revision:** Claim transfer of the lead's predictive value, not of the full rule or head start. Test the simulator with HDT-specific coefficients.

## 2. Evidence-to-claim mapping

**M4. MAJOR: The abstract says the baselines were "calibrated alike"; Section 6.4 says otherwise.**
*Location: Abstract; Section 6.4 "Search effort"; Table 5*

- **Excerpt:** "The budgets differ… and only our model went through structural inspection rounds."
- **Unequal effort:** The proposed model had about 2,000 global-search runs, 34 refinement evaluations, structural redesign and fixes prompted by hour 2. SUMO had 96 evaluations for 41 parameters.
- **Consequence:** The 29 / 19 / 21 ranking mixes model form with development effort.
- **Revision:** Replace "calibrated alike" with "calibrated on the same hour and objective, with smaller search budgets". Add convergence curves, or equalize the numerical budget. Carry the caveat into the abstract and Section 9.

**M5. MAJOR: The hour-2 test has little power to show predictive skill.**
*Location: Section 6.1; Section 6.6; Section 9 (RQ2)*

- **Persistence does as well:** On the 27 non-flow criteria, repeating hour-1 observations passes 25, the same as the model. Mean error/limit is 0.51 against 0.47.
- **Flows are largely inputs:** Simulators receive "the exact vehicles crossing each stop line during that cycle", so matching arm flows within 0.8% mainly shows that the model does not choke.
- **Hour 2 shaped the model:** It prompted three fixes, and an earlier version had already met 28 criteria on it. The statement that 13 criteria were added "prior to running the model on hour 2" holds only because "the model" is defined as the final version.
- **Revision:** State the persistence result in the abstract or conclusions. Score flow criteria separately. Give a dated sequence of criteria, hour-2 runs and code changes. Describe hour 2 as a consistency check. The recorded 15:30–17:30 peak would be the natural blind test. If it is not run, narrow the claim.

**M6. MAJOR: "Without benefiting through traffic" rests on the stream the model reproduces least well.**
*Location: Table 4; Section 7.2; Section 9 (RQ3)*

- **Bias exceeds the effect:** Median through time is 6.9 s against 7.4 s in hour 1, and 7.2 s against 8.2 s in hour 2. The strict-priority effect on that median is only +0.14 ± 0.12 s.
- **Weak demand response:** From hour 1 to hour 2 the video rises by 0.8 s and the model by 0.3 s.
- **Hidden by aggregation:** The 15% criterion averages seven movements, so the 12% hour-2 error does not register as a miss.
- **Consequence:** Yielding losses under arrival order may be understated, which would hide a benefit of priority. The authors' estimate of about 0.3 s per arrival limits this concern but does not remove it.
- **Revision:** Report through-movement errors separately. Repeat the contrast with a variant that matches through times. Limit the claim to "no benefit detected in this model".

**M7. MAJOR: The headline strict-priority effect omits its largest known sensitivity.**
*Location: Abstract; Sections 7.1, 7.2 and 7.4; Section 9 (RQ3)*

- **Recalibration halves it in hour 1:** Standing falls to 4.2 s, against 0.8 s under arrival order. None of the 16 hour-2 runs lock. The abstract gives only 1.0 to 10.5 s.
- **More than the rule changes:** Strict priority also disables override (iii), so "with only the rule changed" is inaccurate.
- **Gridlock evidence is thin:** The demand series uses six runs per cell and the original parameters. At 1.5× demand, both rules lock in 1 of 6 runs.
- **Revision:** Report fixed-parameter and recalibrated effects together in the abstract. Isolate override (iii). Rerun the demand series with the recalibrated strict-priority model, or qualify the gridlock claim.

## 3. Missing controls or comparisons

**M8. MAJOR: The HCM comparison appears to use the wrong lane configuration.**
*Location: Section 3.1; Section 3.3, footnote 1; Sections 7.4 and 8*

- **Conflict:** Footnote 1 assumes "One lane turns left". Section 3.1 says riders turn from the BRT lane and cars from the innermost mixed lane, which through cars share.
- **Consequence:** Part of the 1.36× and 1.91× surplus may reflect lane assumptions rather than motorcycle behavior or non-strict priority.
- **Revision:** Justify the one-lane assumption or recompute with the actual lane use. Add sensitivity to PCU factors and critical and follow-up headways.

**m1. MINOR: "Only weaving is essential" was tested without recalibration.**
*Location: Section 7.5; Section 9*

No-weaving locks 7 of 12 runs with parameters tuned for weaving. Strict priority improved substantially once recalibrated, so the same control is relevant here. Recalibrate, or write "essential at the calibrated parameters".

**m2. MINOR: The gap-acceptance comparator needs explanation.**
*Location: Section 4.2, paragraph 1*

The fitted arrival-time logit scores 66.8% and 64.3%, essentially the majority-class rates (66.7% and 64.3%). The same variable scores 75.3% at 12 m. Explain why it carries almost no information at the 3.5 s point, and report AUC or log-loss. Also state which vehicle defines the 12 m point.

**m3. MINOR: Secondary ablation effects are close to numerical error.**
*Location: Table 6; Sections 7.6 and 8*

Halving the time step shifts standing by about 0.15 s and median left-turn time by 0.39 s. The bolded ablation effects on standing are at most 0.21 s. State that these effects are not resolved, or repeat them at 0.05 s.

## 4. Reproducibility and measurement

**M9. MAJOR: Positional error is unquantified, although the main quantities depend on it.**
*Location: Section 3.2; Section 8 "Measurement"*

- **What the audit covers:** It validates counts, classes and entry–exit links, not position or speed. The analysis relies on a 0.9 m crossing criterion, sub-second leads and close-pass shares from one oblique camera.
- **Consequence:** At about 6 m/s, a 1 m stream-dependent bias shifts the lead by roughly 0.17 s, a quarter of the reported head start. The met/never-met difference is less exposed, since both share the bias.
- **Revision:** Measure error by box region and class against surveyed points or an instrumented vehicle, then propagate it to the 0.69 s estimate. Report the overlap rate of the *video* capsules, which Table 4 leaves blank. It is a useful check on position and body-size error.

**m4. MINOR: The model cannot be reproduced from the paper.**
*Location: Section 5; Data availability*

There are 93 hand-set constants, and the parameter file and code are available only on request. The ±10% test covers 40 calibrated parameters and none of the hand-set ones. Deposit the code, parameters and encounter table, and test the most influential hand-set values.

**m5. MINOR: Uncertainty units are inconsistent.**
*Location: Section 6.6; Section 7.2; Table 7*

The calibration slope uses pair-level errors although encounters are clustered by cycle. Network-time and flow intervals use runs, although the paper adopts clips to avoid pseudo-replication. Use cycle-clustered and clip-level intervals respectively.

**m6. MINOR: Strict-priority standing in hour 1 has three values.**
*Location: Table 6 note; Sections 7.2 and 7.3*

The text gives 8.41 s, 8.1 s ("same seeds") and 7.8 s. Seed subsets or pooling may explain this, but the text should say so.

**m7. MINOR: The conclusion misplaces the horizon result.**
*Location: Section 9 (RQ3)*

"More frequent gridlock under heavier demand—persisting even when the gap horizon H is shortened" joins two separate experiments. As described, the horizon sweep was not run at scaled demand. Separate the two statements.

## Priority order for revision

1. **Correct the wording now:** M3, M4 and M7, plus the framing in M1 and M5. The evidence is already in the manuscript.
2. **Reanalyze existing data:** M8, m2, m5 and the video-overlap check in M9.
3. **Run targeted simulations:** M2 (β0), M6 (matched through times) and M7 (override and demand series).
4. **Collect new measurements, or narrow the claims:** positional error (M9) and the blind peak-hour test (M5).

**Strengths to keep:** the never-met control and its simulator diagnostic, the strict-priority recalibration, the persistence benchmark and the open reporting of residual misfit. Most of the concerns above can be raised only because the authors reported these results. The main task is to bring the abstract and conclusions into line with them.
