# Response to Reviewer 1

Response: We thank the reviewer for the careful reading. We agree with most of the criticisms. Below we separate what we can answer from results already in the paper, what we will reword, and what needs new experiments. We have not run any new simulations for this response.

**W1. "Over nine of ten" overstates the behavioral evidence.**
We agree. The 90.6% (lead only) must be read next to the 88.4% for pairs that never met, so accuracy alone does not show that drivers follow a rule. The behavioral evidence is in the spacing and the delay:
- Only 0.2% of real pairs pass within 0.5 s of each other, against 9.7% of never-met pairs, although 26.0% of the real pairs were due within 0.5 s.
- Where the two were due within 1 s of each other, the vehicle going second arrived 2.8 s (through) or 3.3 s (left turn) later than computed. The one going first arrived only 0.6 s later.

The 3.5 s reference moment does use the realized first arrival, and the paths are ex post. We will revise as follows:
- **Abstract:** it will lead with the spacing evidence and the adjacent-pair result (85.5% vs. 58.2% for right of way). The 90%+ figure will appear only beside the 88.4% baseline.
- **Outcome-independent result:** the figure at 12 m (81.6% vs. 75.3%) will move into Table 2.
- **Literal rule:** we will state that it is right in 82.3% of LVL encounters and that higher values need a fitted offset.
- **New analysis:** we will add log-loss and Brier scores against the never-met baseline, and an analysis with paths predicted from information available at the time.

**W2. Hour 2 provides little evidence of predictive validity.**
We agree that hour 2 is a temporal consistency check, not a strong transfer test. The tie with persistence on the 27 non-flow criteria (25 each) will be stated in the abstract and added to Table 5.
- **What the test does show:** it separates the simulators. Without the four arm flows, our model meets 25 of 27 criteria, SUMOext 19 and the planar model 17. Flows are a test of discharge, not of demand prediction. They are not automatic, however: SUMO receives the same arrivals and misses all four.
- **β0:** the pass count hardly identifies it, as the reviewer says. We did not estimate it that way; it is fitted to the observed encounters and held fixed in calibration. We will say explicitly that the criteria do not validate the head start.
- **Visible errors:** the through-time error (7.2 vs. 8.2 s) and the lead error (0.87 vs. 0.62 s) will be discussed in the main text, with continuous errors alongside pass counts.

A blind test on the 15:30–17:30 recording, with model, criteria and tolerances frozen, is the right next step. We have no results from it yet and will not imply otherwise.

**W3. Size and robustness of the strict-priority effect.**
- **Recalibration:** the abstract should give both versions. We will report hour-1 standing of 0.8 s (arrival order), 4.2 s (strict, recalibrated) and 8.1 s (strict, not recalibrated), and 6.9 s for the recalibrated variant in hour 2. The direction holds, but the size depends on calibration.
- **"Only the rule changed":** this is imprecise. We disabled override (iii) because it lets turning vehicles precede through traffic, which contradicts strict priority. Its separate contribution was not measured. We will correct the wording and add the ablation.
- **Rigid implementation:** the horizon sweep does couple gap acceptance and look-ahead. It shows only that strict priority leaves more standing than arrival order at each tested horizon. We will describe our variant as one strict implementation, and add one with a critical gap decoupled from H and one that holds left turners behind the stop line.
- **Gridlock:** from the reported counts, 95% Wilson intervals are 44–84% for strict priority (12/18) and 6–39% for arrival order (3/18). These treat runs as independent, although runs share clips and seeds, so they are optimistic. Single cells are uninformative (1/6 gives 3–56%), so the non-monotonic pattern may be noise. We will soften the claim and add seeds.

**W4. Model fidelity and uneven comparison.**
- **Sharp braking and stops:** this is a real gap. Median yielding braking is close (0.84 vs. 0.97 m/s²), but the tail is not (9.4% vs. 3.3%). We will limit "early and gently" to the video and to the model's median behavior, and test earlier anticipation.
- **Coefficient drift:** the emergent rule differs from the input rule. The counterfactual therefore compares two implemented rules, not the measured rule with the law. We will say so.
- **Tuning effort:** we agree that the ranking partly reflects development effort. Tripling SUMO's evaluations moved it from 26 to 27 criteria in hour 1, which suggests slow gains but does not prove convergence. We will add performance-versus-evaluations curves and avoid ranking language.
- **Complexity:** group terms, keeping clear and clearing first had little effect when removed one at a time. We have not removed them jointly. We will test a reduced model and the sensitivity to the most influential hand-set constants.

**Other suggestions.** We will audit positions against surveyed ground points, by direction of travel. We will also deposit the code, parameters and anonymized encounter table publicly.

---

# Response to Reviewer 2

Response: We thank the reviewer for the detailed assessment. We accept that several headline statements are stronger than our own controls support, and we will revise them. No new experiments are reported here; planned ones are marked as such.

**W1. The headline accuracy and the comparators.**
- **Outcome-dependent moment and kinematics:** we agree. The abstract will report the 88.4% for never-met pairs next to the 90.6%, and the 12 m result (81.6%; hour 2: 80.6%) will move into the main table. The spacing (0.2% vs. 9.7% within 0.5 s) and the delay of the second vehicle will be presented as the main evidence of interaction.
- **Many pairs per left turner:** clustering by signal cycle handles the dependence in the standard errors, but it does not make easy pairs harder. We will therefore lead with the contested cases. The full model is right in 85.5% of adjacent pairs (right of way 58.2%). In hour 2, for leads within 1 s of even chances (40.4% of pairs), it is right in 85.1% (right of way 59.7%).
- **Weak comparators:** "through always first" is a reference for the simplest reading of priority, not a model of the law, and we will say so. Our gap-acceptance model is pairwise. We will add a sequential accept/reject model over the gaps each driver faces, with log-loss and calibration clustered by cycle. Until then, we will not claim superiority over gap acceptance in general.

**W2. Limited power of the hour-2 validation.**
- **Persistence:** the reviewer is right that our advantage in criteria met comes from the four arm flows. The persistence benchmark will go into Table 5 and the abstract. Hour 2 does distinguish between simulators: on the 27 non-flow criteria, our model meets 25, SUMOext 19 and the planar model 17.
- **Supplied inputs:** we will separate input-driven criteria from behavioral ones and describe the flows as a test of discharge.
- **Non-blind status:** the conclusions omit this caveat. We will add it there, together with the timing of the 13 later criteria.
- **Remaining mismatches:** through times, sharp braking and the refitted coefficients will be summarized beside the pass counts. We will state that the simulator embeds the measured rule but does not fully reproduce it in its output.

**W3. The strict-priority counterfactual.**
- **Recalibration:** we will lead with the recalibrated comparison, as suggested (hour 1: 4.2 s vs. 0.8 s; hour 2: 6.9 s, no locks in 16 runs), and give the original parameters as a sensitivity case.
- **Confounding:** "only the rule changed" will be corrected to include override (iii), and the result will be described as one implementation of strict priority. We plan to run variants with override (iii) kept on, with critical gaps decoupled from H, and with left turners held behind the stop line.
- **Through-traffic benefit:** the +0.14 s median shift is indeed smaller than the model's 0.5–1.0 s bias, so it cannot carry the claim alone. A separate indication comes from the video: yielding costs about 1.3 s for 25% of through arrivals, or roughly 0.3 s per arrival. This suggests that the direct gain from removing yielding would be small. In the model, mean through time rises by 1.43 ± 0.64 s because of box blocking, but that estimate shares the model's bias. We will set out this argument and its limits.
- **Gridlock:** we agree that the evidence is thin. The pooled counts give 95% Wilson intervals of 44–84% (strict, 12/18) and 6–39% (arrival order, 3/18). These ignore the dependence between runs that share clips and seeds. We will add seeds, analyze locking as an outcome, and present the present result as suggestive.

**W4. Generality, baselines and measurement.**
- **Scope:** we will limit the conclusions to this site and period. The closing sentence will become a caution against assuming strict priority without checking it, not a claim of transfer.
- **Baselines:** the scores show what each model reached under the stated effort. We will add performance-versus-evaluations curves, and we agree that a social-force or velocity-obstacle baseline would strengthen the comparison.
- **Hand-set constants:** their influence is largely untested, since our perturbations cover only 40 calibrated parameters. We will add a sensitivity analysis of the most influential constants and recovery rules.
- **Positional error:** we tested random errors (Section S5), but not systematic, direction-dependent ones. Such a bias would largely cancel in the comparison of real and never-met pairs (−0.03 s), because both use the same measurements. It would not cancel in the 0.69 s itself. The strict-priority contrast depends little on that value: standing is 0.4 s at β0 = 0, 0.8 s at the estimate and 7.8 s under strict priority. We will add a ground-point audit and propagate the error.

**Reproducibility.** We will deposit the code, parameters and encounter table publicly, along with anonymized trajectories where privacy rules allow.

---

# Response to Reviewer 3

Response: We thank the reviewer for the precise comments, especially on the LVL–HDT difference, the tolerances and the reference paths. No new experiments are reported here; planned ones are marked as such.

**W1. Identification of the arrival-order claim.**
- **Outcome-dependent state and never-met pairs:** we agree that both limit what accuracy can show. The abstract will report the 88.4% never-met baseline, and Table 2 will include the 12 m result (81.6% vs. 75.3%). The main evidence will be the spacing (0.2% vs. 9.7% within 0.5 s) and the delay of the second vehicle (2.8–3.3 s, against 0.6 s for the first).
- **Easy pairs:** we will lead with flanking pairs (85.5% vs. 58.2% for right of way) and report the 77.3% at 6.5 s beside it. We will add the majority-class baseline, log-loss and calibration for each case.
- **LVL vs. HDT:** the text should have addressed this.
  - *Interpretation:* the two β0 values are not directly comparable, because the other coefficients also differ strongly (for example γc = −6.22 vs. −1.96) and HDT has far fewer encounters (1,609). Still, the lead-only offsets (0.05 vs. 0.69 s) show a real difference.
  - *Possible cause:* NW left turners are already moving when SE receives green, whereas both LVL streams start together. We have not tested this explanation.
  - *Why we used the LVL coefficients:* they predict 95.3% of HDT outcomes, against 97.3% for the HDT refit.
  - *Revision:* we will state that the head start is specific to LVL, and test a road-specific β0 in the simulator.

**W2. Limited power of the hour-2 validation.**
- **Persistence and non-blindness:** we agree with "closer to a consistency check" and will adopt that framing. Persistence will be added to the main results table. A frozen-model test on the 15:30–17:30 recording remains to be done.
- **Supplied information:** we will describe the entering flows as a test of discharge. The hour-1 paths may indeed encode evasive maneuvers. Two facts limit this concern without removing it: hour 2 is simulated with hour-1 paths, not those of the vehicles being tested, and locking vehicles onto the paths locks 7 of 12 runs, so the paths alone do not resolve conflicts. We will test synthetic or held-out paths.
- **Loose tolerances:** the reviewer is right. ±5 points is too wide for an event observed in 0.7% of cases. With a ±1 point limit, the model would fail in both hours (2.4% vs. 0.7%; 2.6% vs. 0.8%). It would also fail any reasonable criterion on braking above 3 m/s² (9.4% vs. 3.3% in hour 1). We will report both as failures under rare-event tolerances, marked as added after the fact.

**W3. The strict-priority counterfactual.**
- **Abstract:** it will give the recalibrated result (4.2 s) beside the unrecalibrated one (8.1 s) and arrival order (0.8 s), all for hour 1.
- **Override (iii):** "only the rule changed" will be corrected, and we will separate the two effects in a factorial ablation.
- **Severity:** we agree that this is a severe form of priority without driver adaptation. We will say so and add a softer variant with plausible accepted gaps and holding back when the box is full.
- **Higher demand:** two seeds per clip are too few. Single cells such as 1/6 have a 95% Wilson interval of about 3–56%, so the non-monotonic locks may be noise. We will add seeds, report intervals, and withdraw any capacity conclusion that rests on the single surviving pair at 2.5×.

**W4. Fidelity, complexity and fairness.**
- **Source of the fit:** we cannot attribute the fit to the arrival rule alone. The closest evidence is the recalibrated strict-priority variant, which keeps the rest of the model but reaches only 21 of 31 criteria in hour 1, against 31. The rule therefore matters, but this does not show which hand-set mechanisms are needed. We will test a reduced model and the main hand-set constants.
- **Biased interactions:** sharp braking, the longer even-chances lead and the coefficient drift will be moved from the detailed results into the summary of model performance.
- **Uneven comparison:** we will add convergence curves, present the scores as results under the stated effort, and repeat that the planar model's crossing extension is ours.
- **Positional error:** the reviewer's estimate is fair: 1–2 m at 6 m/s is about 0.17–0.33 s, a substantial part of 0.69 s. The near-zero offsets on HDT and for U-turns argue against one uniform timing offset, but not against a direction-dependent bias. We will audit positions against ground points and propagate the error into β0. The strict-priority contrast is less exposed, since setting β0 = 0 changes left-turn standing only from 0.8 to 0.4 s, against 7.8 s under strict priority.

**Presentation.** We will state clearly that Table 4 shows SUMOcal (16/31 in hour 2) and the abstract cites SUMOext (19/31), and move secondary numbers to the supplement. The code will be deposited publicly, with anonymized trajectories where privacy rules allow.
