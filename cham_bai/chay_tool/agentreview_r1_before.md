Overall rating: 5

Significance and novelty:

The paper asks who goes first when permitted left turners meet opposing through traffic in a dense, motorcycle-dominated signalized intersection, and what a simulator gets wrong by assuming legal priority. The question matters for cities across Southeast Asia, and standard tools (HCM procedures, lane-based simulators) handle it poorly.

- **Empirical novelty is moderate to good.** Arrival-order precedence and priority reversal are already known, as the authors acknowledge (e.g., De Ceunynck et al.; Zhao et al.). The new parts are:
  - the scale (14,260 and 18,952 encounters in two hours);
  - the dense signalized motorcycle setting;
  - the "pairs that never met" control;
  - the attempt to put a value on the right of way in seconds.
- **Methodological novelty is moderate.** The simulator combines known ingredients: IDM free-road acceleration, candidate-path utility, a logit order rule and deadlock recovery. The integration is careful, but it is heavily engineered for one site.
- **Generality is not yet shown.** The evidence covers one skewed junction and two adjacent off-peak hours. The work suits a transportation or simulation venue better than a general machine learning audience.

I did not have the supplementary material, so my comments on material cited there rely on the main text.

Reasons for acceptance:

1. **Valuable data and a well-designed empirical control.** The cross-cycle pairing asks how much of the crossing order would arise with no interaction at all. The contrast in crossing-time separation is persuasive evidence of real interaction: 0.2% of real pairs pass within 0.5 s, against 9.7% of never-met pairs. The authors also use the simulator to show that this control absorbs about 67% of a rule-level shift, and they weaken their claim accordingly.

2. **Evaluation goes beyond aggregate flows.** The criteria include box occupancy, left-turn advance, accepted gaps, close passes and yielding behavior. The planar particle model holds all four flows within 1% in hour 1, yet 64% of its left turners pass within 1 s of an opposing vehicle (video: 20%). This shows clearly why flow and travel-time validation is not enough.

3. **A controlled counterfactual with a practical message.** Strict priority is tested with common random numbers, clip-level units, a horizon sweep, demand scaling, ±10% parameter perturbations and a separate recalibration. The direction of the effect (more left-turn standing, little or no benefit to through traffic) is consistent across these tests.

4. **Unusual transparency.** The paper discloses that hour 2 is not blind, that 13 criteria were added later, that search budgets were unequal, that 93 constants were set by hand, and that locked runs censor the results. It also reports a naive "repeat hour 1" forecast that weakens its own validation claim.

Reasons for rejection:

1. **The headline "over nine of ten encounters" overstates the behavioral evidence for the rule.**
   - Much of the accuracy is kinematic. The lead predicts the order of pairs that never met in 88.4% of cases, against 90.6% for real encounters with the lead-only model. Accuracy therefore cannot be read as evidence that drivers follow an arrival-order rule. The evidence for interaction lies in the spacing and delay of the second vehicle, which the abstract does not convey.
   - The evaluation moment depends on the outcome. The lead is computed 3.5 s before the *first* vehicle reaches the common point, using paths and crossing points known only afterwards. At an outcome-independent moment (12 m before the crossing point), accuracy falls to 81.6%, against 75.3% for the through vehicle's arrival time alone. At 6.5 s it is 77.3%, against 69.5% for right of way.
   - The literal rule is weaker than the slogan. "Whoever would arrive first goes first" is right in 82.3% of LVL encounters. Exceeding 90% requires a fitted offset of about 0.69 s, and the full model adds class, speed and group terms.
   - The more informative figure is the 85.5% on adjacent pairs that had something to settle (right of way: 58.2%). It is still a good result, but it appears only in the body.

2. **The hour-2 test provides little evidence of predictive validity.**
   - On the 27 non-flow criteria, simply repeating hour 1's observed values passes 25, exactly as many as the model. The mean error/limit ratios are also close (0.51 vs. 0.47). The model's advantage in the full count (29 vs. 25 of 31) therefore comes from the four entering flows, for which every simulator receives the observed hour-2 arrivals as input.
   - Hour 2 was used in two sublane prototype runs and four planar iterations, and it motivated three fixes. Thirteen of the 31 criteria were added after visual review of hour 1. "Held out from calibration" is accurate, but the test cannot support a strong transfer claim.
   - The criteria barely identify the parameter of most interest. Setting β0 = 0 still meets 27/31 criteria in hour 1 and 26/31 in hour 2, so the pass count hardly separates a head start from none.
   - Pass counts also hide visible errors. In hour 2, the median through time on LVL is 7.2 s against 8.2 s observed, and the even-chances lead is 0.87 s against 0.62 s, close to the ±0.3 s limit.

3. **The size of the strict-priority effect is not robust, and the abstract reports the larger version.**
   - The abstract's 1.0 to 10.5 s uses parameters calibrated for arrival order. After recalibration for strict priority, hour-1 standing is 4.2 s, against 8.1 s without recalibration and 0.8 s under arrival order. About half of the added standing thus comes from parameter mismatch. The abstract omits this.
   - "With only the rule changed" is not strictly correct. The counterfactual also disables override (iii), which protects cars and heavy vehicles already inside the opposing lanes. Its separate contribution to box blocking is not reported in the main text.
   - Strict priority is implemented rigidly: left turners cross only in gaps exceeding H = 4.1 s, during deadlock recovery, or at phase changes. The horizon sweep changes gap acceptance and collision look-ahead together, so it does not isolate a realistic law-abiding driver who accepts shorter gaps.
   - The gridlock evidence is thin. With two seeds per clip, both rules lock in 1/6 runs at 1.5× demand. Arrival-order locks are non-monotonic (1/6, 0/6, 2/6), and no pair survives at 2×. The pooled contrast (12/18 vs. 3/18) is suggestive, but no uncertainty is given.

4. **The simulator does not fully reproduce the behavior it is built on, and the baseline comparison is uneven.**
   - The paper's key finding is that through vehicles yield "early and gently". Yet braking above 3 m/s² occurs in 9.4% of the model's yielding cases against 3.3% in the video, and yielding stops in 2.4% against 0.7%.
   - Refitting Eq. (1) to simulated trajectories does not recover several input coefficients. The slow-through-vehicle term falls from 2.76 to 0.29, the opposing-car term from −1.96 to −0.59, and the constant shifts from −2.40 to −3.25. The rule that emerges therefore differs from the rule that was measured, which complicates claims about what "this rule" does.
   - Tuning effort was unequal. The authors' model had about 2,000 global-search runs, 34 further evaluations and structural inspection rounds. SUMO had at most 96 evaluations for 41 parameters, and neither baseline had structural rounds. The 29 vs. 19 vs. 21 ranking partly reflects development effort.
   - The model has 46 calibrated and 93 hand-set constants and uses observed paths from the same site. Several mechanisms (keeping clear, clearing first, group terms) show little effect when removed. This raises concerns about over-parameterization and about use at sites without trajectory data.

Suggestions for improvement: <EOS>

1. **Reframe the empirical claim around the informative evidence.** Lead the abstract with accuracy on contested or adjacent pairs, accuracy at an outcome-independent moment, and the never-met baseline alongside the 90%+ figure. Use predicted rather than ex-post paths in at least one main analysis. Report log-loss or Brier score improvement over the never-met baseline, and present the delay of the second vehicle as the main evidence of interaction.

2. **Run a truly blind and more demanding validation.** The unprocessed 15:30–17:30 peak recording is the obvious candidate. Freeze the model, criteria and tolerances first, then report results beside the "repeat hour 1" forecast. Separate criteria driven by supplied inputs from those that test behavior, and report continuous errors with uncertainty as well as pass counts. A second intersection, even a small one, would strengthen the paper considerably.

3. **Strengthen the counterfactual and report its range.** Put the recalibrated strict-priority results in the abstract and conclusions next to the unrecalibrated ones. Ablate override (iii) separately, and add a strict-priority variant with an explicit critical gap decoupled from the look-ahead horizon. Use more seeds in the demand-scaling runs and give intervals for lock probabilities. A variant that holds left turners behind the stop line would make the policy discussion more useful.

4. **Close the gap between measured and simulated behavior, and make the comparison fairer and reproducible.**
   - Investigate why sharp yielding braking is 2.8 times too frequent and why the refitted coefficients drift, for example by testing earlier anticipation or a different treatment of slow vehicles.
   - Give the baselines a comparable tuning budget, or plot performance against the number of evaluations for all models.
   - Prune mechanisms that have no measurable effect, and report sensitivity to the most influential hand-set constants.
   - Audit positional error against surveyed ground points or a second view, including systematic bias by direction of travel, since this could shift the 0.69 s estimate.
   - Deposit the code, parameters and anonymized encounter table in a public repository instead of offering them on request.
