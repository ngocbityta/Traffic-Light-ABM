Score: 5

Summary: The paper studies who goes first when permitted left turners cross opposing through traffic at a motorcycle-dominated signalized intersection in Hanoi. From two hours of overhead video (14,260 and 18,952 left-turn encounters on the main road), it finds that predicted arrival-time difference predicts crossing order far better than legal priority. This rule is embedded in a lane-free, non-overlapping planar microsimulation, calibrated on hour 1 and compared on hour 2 with SUMO's sublane model and a planar particle model. Counterfactual runs then estimate the effect of imposing strict right of way.

**Strengths.** The reviewers agree on four points.
- The dataset is large and covers an under-studied setting.
- The "pairs that never met" control is well designed. Only 0.2% of real pairs pass within 0.5 s of each other, against 9.7% of never-met pairs, which is convincing evidence of interaction. The authors also use their simulator to expose the limits of this control.
- Validation inside the box (gaps, occupancy, close passes, overlaps) shows that models can match flows while misrepresenting interactions.
- The paper and rebuttal are unusually candid about limitations.

**Concerns resolved by the rebuttal.** The authors accept most criticisms, and I treat the promised textual changes as made.
- **Crossing rule:** The 90%+ accuracy now appears beside the 88.4% never-met baseline. The spacing evidence, the adjacent-pair result (85.5% vs. 58.2% for right of way) and the outcome-independent result at 12 m (81.6%) are given prominence.
- **Hour 2:** It is framed as a temporal consistency check, with the persistence benchmark reported.
- **Strict priority:** The recalibrated result is reported alongside the original, and "only the rule changed" is corrected.
- **Scope and reproducibility:** The conclusions are limited to this site and period, and the code, parameters and encounter table will be deposited publicly.

**Remaining concerns.** These depend on evidence that is not yet available, so better wording cannot settle them.
1. **Predictive validity.** On the 27 non-flow criteria, the model ties with simply repeating hour-1 values (25 each). It outperforms SUMOext (19) and the planar model (17), but this does not show skill beyond persistence. Hour 2 also informed earlier development, and there is no blind or second-site test.
2. **Strict-priority effect.** The direction appears robust, but the magnitude does not. Recalibration cuts hour-1 standing from 8.1 to 4.2 s, against 0.8 s under arrival order. The contribution of override (iii) is unmeasured. Variants with a decoupled critical gap, or with left turners held behind the stop line, could change the size of the effect and the practical implications. The gridlock evidence rests on few seeds.
3. **Behavioral fidelity.** Yielding with braking above 3 m/s² occurs in 9.4% of simulated cases against 3.3% in the video. Refitting the rule to simulated trajectories gives noticeably different coefficients. The counterfactual therefore compares two implemented rules, not observed behavior with the law.
4. **Complexity, baselines and measurement.** The influence of the 93 hand-set constants is largely untested, and only the authors' model received structural inspection rounds. The gap-acceptance comparator is pairwise, not sequential. Direction-dependent positional bias could shift the 0.69 s head start, although the strict-priority contrast is less sensitive to it.

**Assessment.** All three reviewers kept their scores at 5 after the rebuttal. They lean slightly towards rejection but would not strongly oppose acceptance based on the empirical contribution. I agree with this reading. The empirical part is valuable and, as reframed, reasonably supported. However, the simulation and policy conclusions make up much of the paper and remain insufficiently established. The corrected claims also narrow the contribution to a single-site study with one implementation of strict priority. In addition, the methodological novelty is moderate, since the simulator mainly integrates known components with site-specific rules, and the work fits a transportation or simulation venue better than a general machine learning conference.

I therefore lean towards rejection. The most persuasive additions would be a frozen-model test on the 15:30–17:30 recording (ideally with a second site), an override (iii) ablation with softer strict-priority variants, a sequential gap-acceptance comparison, and a ground-point audit of positional error. <EOS>
