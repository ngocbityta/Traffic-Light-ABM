# Writing, structure and rhetoric review (strict policy)

**Recommendation: major revision. CRITICAL: 0, MAJOR: 9, MINOR: 14.**

The core evidence is substantial, and the body text is often candid about its limits. The main weakness is that the abstract, contribution list and conclusions are repeatedly stronger than the sections behind them. Most major findings can be fixed with numbers already in the paper.

**Scope**
- I read the extracted text only. I did not see the rendered figures, the supplement, the target-venue rules, exemplars or style notes.
- Figure legibility, layout, venue fit, literature novelty and the content of cited sources are therefore not assessed.
- I had no file access, so this review exists only here, not as a saved review file.

## MAJOR findings

### Structure and argument flow

**M1. The headline accuracy depends on an evaluation moment set by the outcome.**
- **Location:** Abstract; §4.1; §4.2, first paragraph; §9 (RQ1).
- **Excerpt:** "it predicts over nine of ten encounters"
- **Problem:** The lead is measured 3.5 s before *the first of the two* reaches the common point, so the moment depends on who went first. At a moment that "does not depend on the outcome" (12 m before the crossing), accuracy is 81.6%, against 75.3% for the through vehicle's arrival time alone. The advantage over gap acceptance is then about 6 points, not the 12–14 reported for the main comparison. At 6.5 s before, the refitted model reaches 77.3%.
- **Repair:** Report 90.6% and 81.6% together in the abstract and conclusion. Explain the conditioning in §4.1, where the moment is defined, and justify which figure is primary.

**M2. Three different rules share one name.**
- **Location:** Title; Abstract; §1, contribution 1; Table 2; §4.2.
- **Excerpt:** "The answer is simple: first come, first served"
- **Problem:** On LVL, the literal rule is right in 82.3% of encounters. Lead plus a fitted head start gives 90.6%, and the eight-coefficient logit gives 93.3%. The title names the first, the abstract quotes the second, and contribution 1 quotes transfer results for the third.
- **Repair:** Name the three versions once, for example "literal arrival order", "lead-only model" and "full order model". Attach the right name to every percentage.

**M3. "Decides" and "governs" outrun the never-met comparison.**
- **Location:** Abstract; §4.2; §8, first paragraph; §9.
- **Excerpt:** "largely decides who passes first"
- **Problem:** The lead also orders 88.4% of pairs that never met, so much of its predictive success is kinematic. The behavioral evidence is different: the order is kept and the second vehicle makes room (0.2% against 9.7% passing within 0.5 s). §8 says this, but the abstract does not.
- **Repair:** Use "predicts" for the accuracy result. Make the spacing and yielding evidence the behavioral claim, and put the 88.4% in the abstract or conclusion.

**M4. The privilege argument leaves a visible tension unresolved.**
- **Location:** §4.2, "Direct privilege from the right of way"; §8; §9.
- **Excerpt:** "0.07 s at β0 = 0, 0.18 s with the estimated β0, and 0.43 s under strict priority"
- **Problem:** The observed gap is −0.03 s (interval −0.12 to 0.07 s). The simulator's 0.18 s under the *estimated* β0 lies outside that interval, while 0.07 s at β0 = 0 lies at its edge. Read directly, this favors little or no privilege, yet the text concludes only that a moderate one cannot be excluded. No uncertainty is given for the simulated gaps.
- **Repair:** Report intervals for the three simulated gaps and discuss the mismatch explicitly. Then state what β0 represents.

**M5. The 0.69 s head start is generalized beyond LVL.**
- **Location:** Abstract; §1; §4.2; Table 2; §5.3.1; §9.
- **Excerpt:** "Through vehicles keep an effective head start of about 0.69 s"
- **Problem:** On HDT and for U-turns, even chances occur at 0.05 s and 0.00 s. The HDT constant is +1.40, against −2.40 on LVL. The simulator nevertheless applies LVL coefficients to all left turns. Their 95.3% accuracy on HDT supports classification there, but does not explain the missing head start.
- **Repair:** Add "on the main road" wherever 0.69 s appears. Explain the difference, and justify the use of LVL coefficients on HDT in §5.3.1.

### Claim strength in the simulation results

**M6. "Calibrated alike" contradicts the reported search effort.**
- **Location:** Abstract, against §6.4, "Search effort".
- **Excerpt:** "a published planar particle model calibrated alike" / "only our model went through structural inspection rounds"
- **Problem:** The proposed model had about 2,000 global-search runs, 34 further evaluations and structural redesign. SUMO had 32 or 96 evaluations, and the particle model had 1,000 clip runs. The final objective was shared, but the effort was not.
- **Repair:** Write "tuned on the same hour against the same final criteria, with different search effort". Carry the §6.4 caveat ("not the best they could reach") into the conclusion.

**M7. The hour-2 test is weaker than the abstract and conclusion suggest.**
- **Location:** Abstract; §6.3; §6.6; Table 4 caption; §9 (RQ2).
- **Excerpt:** "forecasting hour-1 observed values directly passes 25/27 … compared with the model at 25/27"
- **Problems:**
  - On the 27 non-flow criteria, the model ties with simply repeating hour 1. §6.6 uses the repeat-hour-1 benchmark against the baselines, but does not draw out the model's own tie.
  - §6.3 says hour 2 was excluded from tuning and selection. However, §6.6 says hour-2 prototype results "motivated three fixes", and the final search was seeded with "prior prototypes".
  - The caption says 13 criteria were added "before running the model on hour 2", although four planar iterations had already run on it.
- **Repair:** State the tie in the abstract or conclusion. Add a short chronology of prototypes, hour-2 use, criteria and final lock. Replace "excluded" with wording that covers indirect influence.

**M8. The strict-priority headline omits the recalibrated result and a second change.**
- **Location:** Abstract; §5.3.1; §7.1; §7.2; §9 (RQ3).
- **Excerpt:** "With only the rule changed, strict priority raises left-turn standing from 1.0 to 10.5 s"
- **Problems:**
  - Strict priority also disables override (iii) for cars and heavy vehicles already in the opposing lanes.
  - After recalibration, standing is 4.2 s in hour 1 and 6.9 s in hour 2, and none of the 16 hour-2 runs lock. The abstract omits this, and the conclusion mentions only the hour-1 reduction.
  - The heavier-demand gridlock result uses two seeds per clip and the original parameters. Arrival order also locks there, in 3 of 18 runs against 12 of 18.
- **Repair:** Give both the fixed-parameter and recalibrated effects in the abstract. Describe the intervention as "strict priority, including removal of the in-lane override". Give the lock counts for both rules.

**M9. Hand-set behavioral constants are under-described.**
- **Location:** §5, opening; §5.2.1; §5.3.1; §7.6; §8, Limitations.
- **Excerpt:** "93 set manually (mostly numerical and safety bounds)"
- **Problem:** Several stated constants look behavioral: the 5.5×, 2.7× and 5× maneuver costs, the 0.35 s reversal threshold and the 85% shared variance. The burst scale is 5 s although the trajectories give 3 s. The ±10% test covers only 40 of the 46 *calibrated* parameters, so the robustness claim does not reach the hand-set ones.
- **Repair:** Report how many of the 93 are behavioral and list them in the supplement. Then either test the influential ones or limit the robustness claim in §7.6.

## MINOR findings

### Structure and paragraph coherence

| # | Location | Issue and excerpt | Repair |
|---|---|---|---|
| m1 | §6.6 | One section covers non-blindness, model performance, rule transfer and the collision audit, so the key caveat is buried. | Split it into three subsections, with test independence first. |
| m2 | §6.5–7.5 | Prose becomes compressed and heavily parenthetical, unlike the clear style of §§1–4. The "NW entries fall by up to 40.1% (…)" sentence in §7.4 is an example. | Give one result per sentence and move seed-level detail to tables. |
| m3 | Tables 4 and 6, captions | Captions carry definitions, audit caveats and alternative baselines. | Keep what is needed to read the table and move the rest to notes or text. |
| m4 | §6.5, Table 4, Fig. 4 | The full comparison shows SUMOcal (16/31 on hour 2), while the abstract cites the stronger SUMOext (19/31). | Show SUMOext in Table 4 and Fig. 4, or signpost the difference clearly. |

### Precision and consistency

| # | Location | Issue and excerpt | Repair |
|---|---|---|---|
| m5 | Abstract | "overhead trajectories", but the camera looks down at 38.5° and §8 calls it "a single oblique camera". | Write "elevated oblique video". |
| m6 | §4.1, Tables 2 and 4 | The left turner goes first in 33.3% of encounters in Table 2 but 45% in Table 4. Exclusion of out-of-view cases (87% left turner first) probably explains part of this. | State both denominators and discuss the effect of the exclusion. |
| m7 | §7.2, §7.3, Table 6 | Hour-1 strict-priority standing appears as 8.41, 8.1 and 7.8 s. | State the runs and seeds behind each value. |
| m8 | §9 (RQ1) | "transferring cleanly", although §6.6 reports shifts in β0 (p = 0.021), the group terms (p = 0.044) and γs (p = 0.002). | Write "predictive accuracy transfers, although some coefficients shift". |
| m9 | §9, RQ3 paragraph | "only weaving is essential for conflict-free operation". The ablation shows locking, not conflicts, and 5 of 12 runs survive. | Write "only removing weaving caused locks at observed demand". |
| m10 | Abstract, §§6–9 | "Gridlock", "lock", "lock-up" and "deadlock" alternate. The run-level definition arrives only in §7.1. | Define "locked run" at first use and keep "deadlock" for local waiting loops. |
| m11 | Eq. (3), Algorithm 1, Table 3, §5.3.1 | The switching gain is δ in the text but δq in Table 3. "Time-to-conflict tij" renames the arrival time of Eq. (1). | Use one symbol and one term throughout. |

### Register, workflow narration and citations

| # | Location | Issue and excerpt | Repair |
|---|---|---|---|
| m12 | §3.2, §8 | "reclassified from heavy vehicles in the updated dataset prior to this calibration" is version history. "Early prototypes … looking implausible" has no evidence shown. | State the final class definition only. Support the prototype remark or cut it. Keep the hour-2 development history, which is a methodological disclosure. |
| m13 | §8, "Micro-level groups versus bursts" | "Contrary to descriptions … [2]". §2 says [2] found that larger groups accept shorter gaps, and a 0.5 s gain behind another turner points the same way. | Recast as "smaller than suggested by", after checking [2]. |
| m14 | §6.6, §7, §8 | Supplement pointers need checking. The H-sweep is cited to Section S10 in §7.3 but to Table S11 in §8. Table S7 is cited for both the non-flow criteria and the ablations. | Check every pointer against the supplement. |

The generative-AI declaration serves a transparency purpose and should stay. In the text supplied, all 41 references are cited and all main-text tables and figures are mentioned.

## Revision order

1. Rewrite the abstract, contribution 1 and §9 together to resolve M1–M3 and M5–M8.
2. Resolve the β0 interpretation (M4), because it affects §4.2, §8 and §9.
3. Document the hand-set constants (M9) and add the hour-2 chronology (M7).
4. Restructure §6.6, then simplify §7 and the captions.
5. Finish with the terminology, denominator and cross-reference checks.
