THOUGHT:
I had only the main text. The research plan is marked unavailable, and I have not seen the supplement (Sections S1–S11, Tables S1–S11), so claims that rest on it are unverified.

**What the paper does well.** This is a careful empirical and simulation study, unusually candid about its own weaknesses. The trajectory data are valuable, the manual audit of counts is strong, and the never-met-pairs control is a clever idea. The authors also test their own identification strategy inside the simulator and find that it absorbs about 67% of a rule-level shift. All expected sections are present (abstract, introduction, methods, results, discussion), so I make no deduction there.

**Main concerns:**

1. **The headline accuracy is mostly kinematic.** Lead alone predicts 90.6% of real encounters, but also 88.4% of pairs that never met. "Predicts over nine of ten encounters" is therefore weak evidence for a behavioral rule. The better evidence is the gap distribution (0.2% vs 9.7% within 0.5 s) and the adjacent pairs (85.5% vs 58.2%). The abstract leads with the weaker number. The literal rule, whoever would arrive first goes first, gets 82.3%.

2. **Hour 2 has little diagnostic power.** On the 27 non-flow criteria, copying hour-1 observations passes 25, exactly what the model passes. Hour 2 was also used in development. The abstract discloses the second fact but not the first.

3. **The criteria do not discriminate well between rules.** Setting β0 = 0 still meets 27/31 and 26/31. Removing group, keeping clear, clearing first or burst correlation still gives 29/31 on hour 2 (seed 101). Median through time in hour 2 is 7.2 s vs 8.2 s for the largest stream, yet this passes because it is pooled over seven movements.

4. **The headline counterfactual uses parameters tuned for the competing rule.** After recalibration, hour-1 standing under strict priority falls from 8.1 to 4.2 s, and hour 2 gives 6.9 s with no locks in 16 runs. The abstract reports only the 1.0 to 10.5 s contrast. The heavier-demand gridlock result was not repeated with recalibrated parameters.

5. **The baseline comparison is confounded.** Search effort is about 2,000 runs plus 34 evaluations plus structural rounds for the model, against 96 evaluations for SUMO. The final objective is the same 31 criteria used for scoring.

6. **Scope and fit.** The study covers one site and two adjacent hours, with 93 hand-set constants, data on request only, and little that is new for machine learning.

**Decision.** The core observation is probably right and useful to traffic engineers. For a selective ML venue, the narrow scope, weak held-out test, and headline claims stronger than the evidence lead me to reject. A blind peak-hour test, a second site, and reframed headline numbers would move my score.

REVIEW JSON:
```json
{
  "Summary": "The paper studies how left-turning and opposing through vehicles resolve conflicts at a signalized, motorcycle-dominated (81%) intersection in Hanoi with permitted left turns. From two hours of overhead video trajectories, the authors fit a logit model showing that the predicted arrival-time difference (lead) at the crossing point, rather than legal right of way, largely determines who passes first. The even-chances point is a lead of about 0.69 s for the left turner, and pairs from different signal cycles that never met show a similar value. Through vehicles that yield slow early and gently and rarely stop. The rule is embedded in a lane-free planar microsimulation with non-overlapping bodies, calibrated on hour 1 and evaluated on hour 2 against SUMO's sublane model and an extended planar particle model. The model meets 29 of 31 criteria on hour 2, against 19 for the best SUMO configuration and 21 for the particle model. Counterfactual runs indicate that strict priority raises left-turn standing from 1.0 to 10.5 s per vehicle, increases network time and produces more lock-ups under scaled demand, without meaningful benefit to through traffic. Ablations find weaving essential and the other secondary mechanisms minor.",
  "Strengths": [
    "Valuable and unusual data: 14,260 and 18,952 left-turn/opposing-through encounters on the main road in two hours, in a dense signalized motorcycle stream where earlier work mostly studied isolated pairs.",
    "Counting and classification are carefully audited: a 10-minute manual audit of 4,961 crossings gives an F1 of 99.6%, and 98.8% of the judged entry-exit links are correct.",
    "The never-met-pairs control asks how much of the ordering would arise without any interaction. The authors also test this control inside the simulator, where the rule is known, and report that it absorbs about 67% of a rule-level shift.",
    "The rule is compared with several alternatives (right of way, distance, speed, gap acceptance), at several prediction moments, on the harder adjacent pairs, and with a second independent implementation.",
    "Using box-interior observables (occupancy, crossing gaps, close passes, overlaps) in addition to flows and travel times is a useful methodological lesson. The baselines show that flows alone can hide implausible behavior.",
    "The strict-priority experiment uses common random numbers, clip-level units for the headline contrast, parameter perturbations, update-order and time-step checks, and a recalibration of the strict-priority variant.",
    "Candid reporting: the non-blind status of hour 2, the residual braking and jerk mismatches, the unequal search budgets and the censoring by locked runs are all disclosed."
  ],
  "Weaknesses": [
    "The headline predictive accuracy is weak evidence for a behavioral rule. Lead alone predicts 90.6% of real encounters but also 88.4% of pairs that never met, so most of the accuracy reflects kinematics and pairs that were never in contention. The stronger evidence (0.2% vs 9.7% of pairs within 0.5 s, and 85.5% vs 58.2% on adjacent pairs) is not in the abstract. The literal 'whoever would arrive first' rule reaches 82.3% on the main road, and the figure above 90% needs a fitted offset.",
    "The advantage of the lead depends on when it is measured. Evaluated 12 m before the crossing point, a moment that does not depend on the outcome, the lead predicts 81.6% against 75.3% for the through vehicle's arrival time alone. At 6.5 s before the first passage the full model reaches 77.3% against 69.5% for right of way. The main analysis anchors on 3.5 s before the first actual passage and uses realized paths and crossing points, which conditions on the outcome.",
    "The hour-2 test has little diagnostic power. On the 27 non-flow criteria, simply repeating the hour-1 observations passes 25, the same number as the calibrated model. The model's advantage in criteria met therefore comes from the four entering flows, for which it receives the observed vehicles and signal plan as inputs. Hour 2 was also used during earlier development. The abstract mentions the prior use but not the persistence result.",
    "The 31 criteria discriminate poorly between behavioral hypotheses. Removing the priority constant (beta_0 = 0) still meets 27/31 in hour 1 and 26/31 in hour 2, and removing group terms, keeping clear, clearing first or burst correlation leaves the hour-2 seed-101 score at 29/31. The criteria support rejecting strict priority but say little about the finer elements of the model.",
    "The criteria are both the final calibration objective and the evaluation scorecard, and 13 of the 31 were added after visual inspection of hour 1. Pooling also hides errors: the hour-2 median through time on the main road is 7.2 s against 8.2 s observed, about 12% too fast for the largest stream, yet it only enters an average over seven movements. The statement that the model matches both traversal-time distributions is too strong.",
    "The headline counterfactual keeps parameters tuned for arrival order. After recalibration for strict priority, hour-1 standing falls from 8.1 to 4.2 s on the same seeds, and hour 2 gives 6.9 s with no locks in 16 runs. The abstract reports only the unrecalibrated 1.0 to 10.5 s contrast. The heavier-demand gridlock experiment was not repeated with the recalibrated parameters.",
    "The heavier-demand evidence is thin and noisy: two seeds per clip, equal lock rates for both rules at 1.5x (1/6 each), non-monotonic locking for arrival order (1/6, 0/6, 2/6), no surviving pairs at 2x and one at 2.5x.",
    "The simulator has behavioral errors in the interactions it is meant to explain. Sharp yielding braking is 9.4% against 3.3% in the video, yielding stops are 2.4% against 0.7%, left turners stand about half as long as observed in hour 1 (0.8 vs 1.6 s), and refitting the logit on simulated trajectories shifts the constant and attenuates several terms. The sharp-braking error is larger than the strict-priority effect on the same measure.",
    "The baseline comparison is confounded. The proposed model received about 2,000 global-search runs, 34 refinement evaluations and structural inspection rounds, whereas SUMO received at most 96 evaluations for 41 parameters. The particle model is the authors' own extension of a unidirectional model to a junction. No social-force or velocity-obstacle junction model is compared, although such models are cited.",
    "Generality is not shown. The data cover one skewed intersection and two adjacent early-afternoon hours. The model uses 93 hand-set constants and reference paths sampled from the same site. Transfer is argued mainly through accuracy, while coefficients differ strongly between roads (constant -2.40 vs 1.40, opposing-car term -1.96 vs -6.22).",
    "Trajectory positional error is not audited, although the lead depends directly on position and speed from a single oblique camera. A stream-dependent projection bias could shift the 0.69 s estimate, which is central to the priority claim.",
    "The paper is very dense. Key results are buried in long paragraphs of numbers, the tables carry many footnotes and exceptions, and many essential checks are deferred to the supplement. The main message is hard to extract.",
    "Relevance to a machine learning venue is limited. The learning components are a fine-tuned off-the-shelf detector, a logistic regression and black-box parameter search, and no learned trajectory or interaction model is considered. Code and data are only available on request."
  ],
  "Originality": 3,
  "Quality": 3,
  "Clarity": 2,
  "Significance": 2,
  "Questions": [
    "What is the accuracy of the lead, the right of way and gap acceptance when restricted to pairs in genuine contention (for example, due within 1 s of each other), and what is the matching accuracy for never-met pairs under the same restriction? A clear gap here would strengthen the behavioral claim considerably.",
    "Can the main logit be re-estimated with a moment and a crossing point that do not depend on the outcome, for example a fixed distance and a path predicted from the state at that moment? How do the 0.69 s offset and the coefficients change?",
    "Given that repeating hour 1 passes 25 of the 27 non-flow criteria, what evidence shows that the model predicts hour 2 rather than reproducing hour 1? Can you report results on the unprocessed 15:30-17:30 peak recording with all parameters and criteria frozen?",
    "Why does the abstract report the strict-priority effect without recalibration? Please report the recalibrated contrast alongside it and repeat the scaled-demand experiment with the recalibrated strict-priority parameters.",
    "How do SUMO and the particle model perform with a search budget equal to that of the proposed model? Do their failures persist, or do they reflect limited tuning?",
    "How would an intermediate rule perform, such as limited priority in which through vehicles accept a small delay, or gap acceptance with a calibrated critical gap? The current contrast is between arrival order and a strict rule that few drivers would follow.",
    "What causes the excess of sharp yielding braking (9.4% vs 3.3%), and does fixing it change the estimated cost of strict priority?",
    "What is the positional and speed error of the trajectories against surveyed or instrumented ground truth, by distance from the camera and by stream, and how does it propagate to the even-chances lead?",
    "How were the 93 hand-set constants chosen, and how sensitive are the results to them? The reported perturbation covers 40 of the 46 calibrated parameters.",
    "Which criteria separate the full model from the beta_0 = 0 variant and from the secondary ablations? If few do, can you propose measures with more discriminating power?"
  ],
  "Limitations": [
    "The authors list most limitations openly, including the single site, the non-blind second hour, the unaudited positional error, the hand-set constants and the censoring by locked runs. Several of these are not reflected in the strength of the abstract and conclusions.",
    "The equality between the model and a simple repetition of hour 1 on non-flow criteria should be stated in the abstract or conclusions, since it changes how the 29/31 result should be read.",
    "The practical implication that strict priority has large costs could be misread as an argument against enforcement or protected phases. Safety outcomes are not evaluated, and the simulator's sharp-braking and close-pass errors prevent safety conclusions, as the authors acknowledge.",
    "Pedestrians, peak hours, adverse weather and driver adaptation to an enforced priority rule are not modeled.",
    "The video records identifiable road users in public space. The raw video is withheld for privacy, but the paper does not describe permission, consent, retention or ethics review. A short statement should be added."
  ],
  "Ethical Concerns": false,
  "Soundness": 3,
  "Presentation": 2,
  "Contribution": 2,
  "Overall": 4,
  "Confidence": 4,
  "Decision": "Reject"
}
```
