THOUGHT:
The paper takes two hours of overhead video at one Hanoi junction, fits a logit for who crosses first, embeds it in a 46-parameter planar simulator, and runs a strict-priority counterfactual. The encounter dataset and the candor of the reporting are real strengths. My concerns are whether the headline claims survive the paper's own controls, and whether this fits an ML venue.

1. **The "over nine in ten" accuracy depends on the evaluation moment.**
   - The lead is computed 3.5 s before the first vehicle reaches the common point, using ex-post paths and crossing points. Both the anchor and the geometry use future information.
   - At an outcome-independent moment (12 m before the crossing point), lead accuracy drops to 81.6%, against 75.3% for the through vehicle's arrival time alone. At 6.5 s before, the refitted model gets 77.3%, against 69.5% for right of way.
   - The abstract gives only the favorable number.

2. **The rule is only partly identified as behavior.**
   - Pairs that never met are ordered correctly by lead in 88.4% of cases, against 90.6% for real encounters (lead only). Most of the accuracy is therefore kinematic.
   - The authors' simulator check shows that the never-met control absorbs about 67% of a known rule shift.
   - The simulator with the estimated β0 gives a met-minus-unmet gap of 0.18 s. This lies outside the video interval of −0.12 to 0.07 s, and the paper does not discuss it.

3. **The hour-2 test has little discriminating power.**
   - On the 27 non-flow criteria, repeating hour-1 observations scores 25/27, the same as the model. The model's mean error/limit is only slightly better (0.47 vs 0.51).
   - The model's 29 vs 25 advantage over all 31 criteria comes from the four flows, and the demand is supplied as input from the observed stop-line crossings.
   - Hour 2 was also used in earlier development.
   - β0 = 0 still meets 27/31 and 26/31, and removing the group, keeping-clear, clearing-first or burst elements leaves hour 2 at 29/31. The criteria barely identify the mechanisms.

4. **The counterfactual headline is the unfavorable version of strict priority.**
   - The 1.0 to 10.5 s result uses parameters tuned for the competing rule, and it also disables override (iii).
   - Recalibrated, hour-1 standing is 4.2 s rather than 8.1 s, and no hour-2 run locks. The abstract omits this.
   - The heavier-demand gridlock result uses two seeds per clip and the original parameters.

5. **The baselines are not on equal terms.** Search budgets differ, only the authors' model had structural inspection rounds, and SUMO never received the order rule.

6. **Venue fit.** The ML content is a logistic regression and off-the-shelf detection and tracking. There is one site, and code and data are available only on request.

I lean reject. The work would suit a transportation journal better after the claims are reframed.

REVIEW JSON:
```json
{
    "Summary": "The paper studies how conflicts between turning and opposing through vehicles are resolved at a motorcycle-dominated signalized intersection in Hanoi. From two hours of elevated oblique video, the authors extract trajectories and fit a logit model showing that the predicted arrival-time difference (lead) predicts crossing order much better than legal right of way. Through vehicles have an effective head start of about 0.69 s, which also appears in pairs of vehicles that never met. The rule is embedded in a lane-free planar microsimulation with non-overlapping vehicle bodies, calibrated on hour 1 and evaluated on a non-blind hour 2, where it meets 29 of 31 criteria. The best SUMO sublane configuration meets 19 and an extended planar particle model meets 21. Counterfactual runs suggest that strict priority would greatly increase left-turn standing time and cause more gridlock under heavier demand, without benefiting through traffic.",
    "Strengths": [
        "The empirical resource is valuable: 14,260 usable left-turn/through encounters in hour 1 and 18,952 in hour 2 on the main road, from dense mixed traffic that is under-represented in trajectory research.",
        "The never-met control, which pairs vehicles from different signal cycles, is a thoughtful way to ask how much of the crossing order would arise without interaction. The authors also test this control inside the simulator, where the true rule is known, and report that it attenuates rule shifts.",
        "Validation goes beyond flows and travel times to box occupancy, crossing gaps, yielding behavior and body overlaps. The paper shows that aggregate flows can look acceptable while the interactions are implausible.",
        "The paper is unusually candid. It discloses that hour 2 is not blind, that 13 criteria were added after visual inspection of hour 1, that search budgets were unequal, that a persistence forecast performs well, and that sharp braking is overproduced.",
        "The counterfactual is accompanied by many checks, including a sweep of the priority intercept, a horizon sweep, parameter perturbations, time-step and update-order checks, and a recalibration under strict priority."
    ],
    "Weaknesses": [
        "The headline predictive accuracy depends on a favorable evaluation point. The lead is computed 3.5 s before the first vehicle reaches the common point, using the realized paths and crossing point, so both the anchor and the geometry use future information. At 12 m before the crossing point, which the authors describe as independent of the outcome, lead accuracy falls to 81.6%, against 75.3% for the through vehicle's arrival time alone. At 6.5 s before, the refitted model reaches 77.3%, against 69.5% for right of way. The abstract reports only 'over nine of ten encounters'.",
        "The behavioral interpretation is weakly identified. Lead orders never-met pairs correctly in 88.4% of cases, against 90.6% for real encounters with lead only, so most of the accuracy reflects kinematics rather than a negotiated rule. The paper acknowledges that the control absorbs about 67% of a known rule shift. In addition, the simulator with the estimated intercept gives a met-minus-unmet gap of 0.18 s, outside the video's interval of -0.12 to 0.07 s. This apparent inconsistency between the embedded rule and the data is not discussed.",
        "The hour-2 evaluation has little discriminating power. On the 27 non-flow criteria, repeating hour-1 observations passes 25, exactly as many as the model, with a similar mean error/limit (0.51 vs 0.47). The model's advantage over persistence in criteria met (29 vs 25 of 31) comes from the four entering flows, although demand is supplied from the observed stop-line crossings. Hour 2 was also used during earlier development and is the adjacent hour at the same site on the same day.",
        "The 31 criteria barely identify the proposed mechanisms. Setting the priority intercept to zero still meets 27/31 in hour 1 and 26/31 in hour 2. Removing the group, keeping-clear, clearing-first or burst-correlation elements leaves the hour-2 seed-101 score at 29/31. Good scores are therefore weak evidence for the specific model, which has 46 calibrated and 93 hand-set parameters.",
        "The headline counterfactual (1.0 to 10.5 s of standing) uses parameters calibrated for the competing arrival-order rule and also disables a separate override for cars and heavy vehicles already in the opposing lanes, so it is not purely a change of one rule. After recalibration, hour-1 standing under strict priority is 4.2 s rather than 8.1 s, and none of the 16 hour-2 runs lock. The abstract does not mention this. The gridlock result under scaled demand uses only two seeds per clip and the original parameters.",
        "The simulator misses the yielding behavior the paper emphasizes. Yielding with braking above 3 m/s2 occurs in 9.4% of cases, against 3.3% in the video, and yielding stops are 2.4% against 0.7%. Through vehicles are too fast, and the left-turn standing baseline is below the video. These errors bear directly on the claims that drivers yield 'early and gently' and that yielding costs through traffic little.",
        "The baseline comparison is uneven. The authors' model received about 2,000 global-search runs, 34 refinement evaluations and structural inspection rounds. SUMO received at most 96 evaluations for 41 parameters, and neither baseline had structural inspection. SUMO was not given the arrival-order rule, so its comparison confounds crossing order, motion model and tuning effort. The planar baseline is a unidirectional model extended to junctions by the authors, and its hour-2 score excludes 3 of 16 locked runs.",
        "Positional error is not audited, although key quantities depend on sub-meter and sub-second precision: the 0.9 m encounter threshold, the 0.69 s head start and the share of crossings within 1 s. The camera is oblique, and the authors acknowledge that stream-dependent projection bias could shift the head-start estimate. The manual audit covers counts, classes and entry-exit links, not position or speed.",
        "External validity is very limited: one skewed junction and two adjacent early-afternoon hours on a single day. Confidence intervals over seven clips quantify variation within this sample, not across days or sites, yet the abstract draws a recommendation for 'such intersections' generally.",
        "The contribution to machine learning is small. The learned components are a low-dimensional logistic regression and off-the-shelf detection and tracking. There is no comparison with learned trajectory-prediction or interaction models, and no general methodological insight is developed for an ML audience.",
        "The paper is very dense. Important caveats are placed in table footnotes, parentheses and supplementary references, and the many seed subsets, matched-pair baselines and criteria counts make the main evidence hard to follow. Code and data are available only on request, which limits reproducibility for a system with this many hand-set constants."
    ],
    "Originality": 2,
    "Quality": 2,
    "Clarity": 2,
    "Significance": 2,
    "Questions": [
        "What are the accuracy, AUC and calibration of every rule (right of way, gap acceptance, lead only, full model) at outcome-independent evaluation points, using predicted rather than realized paths? Would you lead with these numbers in the abstract?",
        "How do you reconcile the simulator's met-minus-unmet gap of 0.18 s under the estimated intercept with the video estimate of -0.03 s (interval -0.12 to 0.07 s)? What is the uncertainty of the simulated value, and does the discrepancy suggest that the intercept overstates direct priority?",
        "On the 27 non-flow criteria the model ties with simply repeating hour 1. Which hour-2 results show predictive value beyond persistence? Can you report a blind test on the unprocessed 15:30-17:30 recording with all criteria fixed in advance?",
        "Please report the main strict-priority contrasts with the recalibrated parameters for both hours and for the scaled-demand series, with more seeds. How much of the effect comes from disabling override (iii) rather than from changing the order rule?",
        "Can the arrival-order rule be implemented in SUMO, for example through external control, and can all models be tuned with matched budgets? This would separate the value of the rule from the value of the motion model.",
        "What are the positional and speed errors against surveyed ground truth or an instrumented vehicle, by location and direction of travel? How do they propagate to the 0.69 s estimate?",
        "Would strict priority still harm through traffic if turning vehicles waited behind the stop line, or adapted their entry decisions, instead of accumulating in the box?",
        "How sensitive are the conclusions to the 93 hand-set constants? The perturbation study covers only 40 of the 46 calibrated parameters, by up to 10%."
    ],
    "Limitations": [
        "The authors disclose many limitations, including the single site, the non-blind second hour, the unaudited positional error, the attenuation in the never-met control and the residual simulator biases. However, the abstract and conclusions do not carry the most consequential ones, notably the accuracy at outcome-independent evaluation points, the persistence result and, in the abstract, the recalibrated counterfactual.",
        "The results could be read as an argument against enforcing right of way. The paper does not evaluate safety, pedestrians are not covered, and the simulator overproduces sharp braking and close passes. The practical recommendations should be restricted accordingly.",
        "The video records identifiable road users in public space. The raw video is withheld for privacy, but the paper should also state whether ethical review or recording permission was obtained and how the footage is stored and retained.",
        "The simulator and analysis code were written with substantial AI assistance, which is disclosed. Public release of code and derived data would allow independent verification."
    ],
    "Ethical Concerns": false,
    "Soundness": 2,
    "Presentation": 2,
    "Contribution": 2,
    "Overall": 3,
    "Confidence": 4,
    "Decision": "Reject"
}
```
