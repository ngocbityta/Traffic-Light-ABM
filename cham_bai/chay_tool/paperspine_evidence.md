# Evidence review: "First-come, first-served in the intersection box"

**Verdict: major revision.** I found no CRITICAL defect in the available text. M1-M9 affect primary claims and should block submission under the strict policy until resolved. Most can be fixed by rewording or re-tabulating existing results.

**Basis:** I had only the 20-page manuscript text, with no supplement, code, data, rendered figures or source papers. Literature findings marked "verify" rest on general knowledge. The manuscript discloses using Claude for coding, analysis and drafting. I am also a Claude-based agent, so this review does not replace an independent human one.

## 1. Claim support

**M1. MAJOR (blocking): The "over nine of ten" headline depends on an outcome-anchored evaluation.**
*Abstract; §4.1; §4.2; §9*
- The lead is computed "3.5 s before the first of the two reaches the common point", using ex-post paths and crossing points. That moment is known only after the event.
- At the outcome-independent 12 m anchor, the lead scores 81.6% (hour 2: 80.6%), against 75.3% (73.7%) for the through vehicle's arrival time alone. The advantage falls from about 24 points to about 6-7.
- Literal "first come, first served", as in the title, scores 82.3% on LVL.
- **Repair:** Report the 12 m result in the abstract and conclusions. Call the 90.6% figure a classification at 3.5 s before passage.

**M2. MAJOR (blocking): "Decides" and "governs" are stronger than the never-met control allows.**
*Abstract; §4.2; §9*
- The lead orders pairs that never met with 88.4% accuracy, against 90.6% for real pairs. Most of the accuracy therefore needs no interaction.
- The better evidence of interaction is the spacing result: 0.2% of real pairs pass within 0.5 s, against 9.7% of never-met pairs.
- **Repair:** Put 88.4% beside 90.6% in the abstract, and base the behavioral claim on spacing and on who makes room.

**M3. MAJOR (blocking): The estimation sample is selected in a way related to the outcome.**
*§4.1; Tables 2 and 4*
- Only 14,260 of 17,277 LVL encounters are used. In most of the excluded cases the opposing vehicle is out of frame, and the left turner goes first in 87% of them.
- Left turners go first in 33.3% of the estimation sample, but in 45% of all crossings in Table 4.
- This inflates the right-of-way benchmark (66.7%, against about 55% overall) and may bias β₀ and the 0.69 s head start.
- **Repair:** Report results with bounds or imputation for the excluded pairs, or restrict to a region where visibility does not depend on the outcome.

**M4. MAJOR (blocking): The interpretation of β₀ conflicts with the paper's own simulator check.**
*§4.2; §5.3.1; §6.5; §7.3*
- The observed met-minus-unmet gap is −0.03 s (interval −0.12 to 0.07).
- The simulator gives 0.07 s at β₀ = 0 and 0.18 s with the estimated β₀. The second value lies outside the observed interval.
- The simulator also overshoots the head start (0.88 vs 0.69 s), and its refitted constant is −3.25 rather than −2.40.
- One plausible reading is that β₀ partly captures a stream effect that the simulator then generates again.
- **Repair:** Give uncertainty for the simulated gaps, and discuss double counting directly. Do not say only that a moderate privilege "cannot be excluded".

**M5. MAJOR (blocking): "Transferring cleanly… with a stable arrival-lead slope" is not supported.**
*§9; §6.6; Table 2*
- **U-turns:** the slope is 2.84 (0.21) against 3.36 (0.08). Treating the estimates as independent, I get z ≈ 2.3, p ≈ 0.02.
- **Intercepts:** they are −2.40 on LVL, 1.40 on HDT and 0.28 for U-turns.
- **Head start:** it is 0.69 s on LVL but 0.05 s on HDT and 0.00 s for U-turns. The abstract gives 0.69 s without limiting it to LVL.
- **Hour 2:** the intercept, group and slow-through terms all shift (p = 0.021, 0.044 and 0.002).
- **U-turn accuracy:** the transferred model scores 91.2%, against 90.9% for simply picking the earlier arrival.
- The simulator nevertheless applies LVL coefficients to HDT left turns.
- **Repair:** Claim transfer of classification accuracy, not of coefficients. Test HDT-specific coefficients in the simulator.

**M6. MAJOR (blocking): The hour-2 test has little diagnostic power, and the abstract does not convey this.**
*Abstract; §6.1; §6.6; §9*
- Repeating hour-1 observations passes 25 of 27 non-flow criteria, the same as the model. Mean error/limit is 0.51 against 0.47.
- The model's advantage in criteria met comes from the four flow criteria, yet observed vehicles by cycle are simulator inputs.
- Hour 2 was used in earlier development, and 13 of 31 criteria were added after visual inspection of hour 1. Section 2 itself cites guidance to fix criteria in advance.
- **Repair:** State the persistence benchmark in the abstract or conclusions, and score input-driven criteria separately. The planned blind peak-hour test is the real remedy.

**M7. MAJOR (blocking): The scorecard does not establish that "interactions" are reproduced.**
*§6.5; Table 4; §9*
- **Stopped share:** the tolerance is ±5 points around an observed 0.7%, so zero stopping also passes.
- **Crossing speed:** the tolerance is ±25% around 5.9 m/s. Vehicles that met no left turner pass at 6.6 m/s, so non-yielding traffic would also pass.
- **SUMOcal:** it passes five of the seven interaction criteria in both hours while ignoring right-of-way foes with probability 0.96.
- **Sharp braking:** the share above 3 m/s² is 9.4% against 3.3% in the video, but is "tracked outside Table 4".
- **Repair:** Add sharp braking to the scorecard, tighten the non-discriminating tolerances, and limit the conclusion to the interactions that match.

**M8. MAJOR (blocking): The strict-priority headline uses parameters tuned for the competing rule.**
*Abstract; §7.2; §9*
- After recalibration, strict-priority standing is 4.2 s in hour 1 (8.1 s before) and 6.9 s in hour 2, and none of the 16 hour-2 runs lock.
- The abstract reports only 10.5 s. The heavier-demand gridlock runs also keep the original parameters.
- "With only the rule changed" is inexact, because override (iii) is also disabled.
- The demand test has six runs per level. Both rules lock in 1 of 6 at 1.5×, so the difference appears only from 2×.
- **Repair:** Report both parameterizations in the abstract, and rerun the demand scaling with recalibrated strict priority.

**M9. MAJOR (blocking): "Calibrated alike" is contradicted by the methods.**
*Abstract; §6.3-6.4*
- The model received about 2,000 global-search runs, 34 further evaluations and structural inspection rounds. SUMO received 96 evaluations, and the particle model 1,000 clip runs.
- Section 6.4 concedes that "the budgets differ".
- **Repair:** Write "calibrated to the same objective with different search effort". Equalize budgets or show convergence curves before ranking the models.

**M10. MAJOR: The cost of yielding is diluted by pairs with little conflict.**
*§4.3; §7.2; §9*
- "Little more than one second" averages over all through vehicles that let a left turner pass.
- For pairs due within 1 s of each other, the second-place through vehicle arrives 2.8 s later than computed, against 0.5 s for vehicles that met nobody.
- **Repair:** Report braking, stopping and delay by initial lead, and qualify "early and gently" accordingly.

**M11. MAJOR: Recommendations extend beyond one site.**
*Abstract, last sentence; §8 "Implications"*
- The evidence is one skewed intersection on one early afternoon.
- **Repair:** Present the advice as a hypothesis for similar sites. Separate "assuming strict priority in a simulator" from "enforcing it on the street".

**m1. MINOR: In-sample fit is weak evidence.** *§6.5.* Meeting 31/31 with 46 calibrated and 93 hand-set constants, selected on those same criteria, shows feasibility rather than validity. Say so there.

**m2. MINOR: Inference rests on few clusters.** *Table 2; §6.6.* The two hours contain only 50 cycles. Use a small-cluster correction or wild bootstrap, and replace the pair-level SEs on the transfer calibration slope and intercept.

**m3. MINOR: "Conflict-free operation" is the wrong term.** *§9.* The no-weaving evidence concerns lock-ups, not conflicts.

## 2. Citation relevance and recency

**m4. MINOR: Legal and simulator premises lack citations.** *§1, "By law…" and "Most simulators and capacity procedures assume the same".* The law [39] is cited only for U-turns in §5.3.2. Cite the provision for left turns, plus simulator and HCM documentation.

**m5. MINOR: "Contrary to" [2] appears unjustified.** *§8.* Section 2 says [2] found that larger groups accept shorter gaps. This paper tests an immediate predecessor within 1.5 s and finds an effect in the same direction. Rephrase as a difference in measure and magnitude.

**m6. MINOR: Reference [15] may be mischaracterized (verify).** *§2.* Its title concerns "non-normative traffic", yet it is grouped with models using "lane-based priority rules".

**m7. MINOR: "Stricter than FHWA guidelines" is too broad.** *§6.6.* The support is a 2004 journal paper [31], and several tolerances are ±20-35%. Limit the claim to flows and left-turn means, and cite the guideline itself.

**m8. MINOR: Some sources need checking or adding.**
- [7] is a general SUMO paper, so add a primary source for the sublane model.
- TCVN 13592:2022 (§3.3 footnote) is missing from the reference list.
- [28] and [34] are 2026 preprints. Confirm their identifiers and status.

## 3. Traceability

**M12. MAJOR: Trajectory accuracy, on which the lead depends, is unaudited.**
*§3.2; §8 "Measurement"*
- The audits cover counts, classes and entry-exit links, not position or speed. The key quantities are sub-second leads from one oblique camera.
- The text mentions checks for random errors, while §8 concedes that systematic projection bias could shift the result.
- **Repair:** Validate against surveyed points or an instrumented vehicle, and propagate plausible systematic bias into the 0.69 s estimate.

**m9. MINOR: Possible transcription error.** *Table 2, U-turn column.* β₀ and β_g are both 0.28 (0.47). Check this against the output, since the simulator uses this column.

**m10. MINOR: Survey durations disagree.** *§3.2; §6.* Hour 1 is "12:30-13:30", "three 20-min clips" and "61.8 min". Give exact clip times.

**m11. MINOR: Audit details are incomplete.** *§3.2.* State which clip was audited, how it was chosen, whether counting was blind to the automatic output, and the heavy-vehicle count behind −4.76%.

**m12. MINOR: Cross-reference conflict.** *§7.3; §8.* Table S11 is cited for the β₀ sweep and later for the H-sweep, which §7.3 places in Section S10.

**m13. MINOR: Key material is available only on request.** *§5; Data availability.* With 93 hand-set constants, deposit the code, parameters and encounter table in a repository.

## 4. Literature coverage

The bibliography has 41 entries. I had no target journal or venue sample, so I cannot judge whether that number is adequate.

**M13. MAJOR: The gap statement needs a wider search on two-dimensional intersection models.**
*§2, "What is missing…"*
- Only [14] is discussed as a planar model inside a junction. From memory, Ma, Sun and Wang (2017, *Transportation Research Part C*) modeled turning vehicles at mixed-flow intersections in two dimensions (verify).
- **Repair:** Search this line of work, then restate the novelty as dense-stream measurement, the never-met control and the system-level counterfactual.

**m14. MINOR: Motorcycle-specific capacity work is thin.** *§3.3; §7.4.* The 1.36× and 1.91× ratios compare motorcycle traffic with passenger-car defaults. Add motorcycle saturation-flow and PCU literature, and test sensitivity to the 0.3 PCU factor.

## What holds up

- The flow, PCU, HCM-ratio, audit and criteria totals I recomputed agree with the text, apart from trivial rounding.
- The never-met comparison, clip-level inference, recalibrated counterfactual and persistence benchmark are real strengths. The main problem is that their cautions do not reach the abstract and conclusions.

## Not examined

- Supplement Sections S1-S11, its tables and the STRESS checklist
- Code, data and figure legibility
- Whether each reference exists and supports its cited use

**Suggested order:** Correct the abstract and conclusions first (M1, M2, M5, M6, M8, M9). Then do the reanalyses (M3, M4, M7, M10), followed by positional validation and the blind peak-hour test.
