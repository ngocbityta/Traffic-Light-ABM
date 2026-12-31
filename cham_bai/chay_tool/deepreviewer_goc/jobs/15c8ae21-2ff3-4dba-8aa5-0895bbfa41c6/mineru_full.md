## Page 1

First-come, first-served in the intersection box: A lane-free microsimulation of
a motorcycle-dominated signalized intersection
Manh-Khai Trana,∗, Huu-Tu Danga, The-Phong Nguyena, Tat-Thanh Daoa, Duy Nguyena
aHanoi University of Science and Technology, Hanoi, Vietnam
Abstract
At dense, motorcycle-dominated signalized intersections, vehicles cross, turn and weave without lane
discipline inside the shared intersection box. Traffic law and standard microsimulators give opposing
through traffic priority, yet how conflicts are actually resolved, and what assuming the wrong rule
costs a simulation, remains poorly quantified. From two hours of overhead trajectories in Hanoi (81%
motorcycles), we show that the predicted arrival-time difference, not legal priority, largely decides who
passes first: it predicts over nine of ten encounters. Through vehicles keep an effective head start
of about 0.69 s; pairs that never met show the same, which rules out a large per-encounter privilege
but not a moderate one. Yielding through vehicles slow early and gently. We embed this rule in a
collision-free, lane-free planar microsimulation calibrated on the first hour and compare it with SUMO’s
sublane model and a published planar particle model calibrated alike. On the second hour, held out
from calibration but seen in earlier development, our model satisfies 29 of 31 criteria on flows, traversal
times, interactions and box occupancy without overlaps or removals, whereas SUMO satisfies 19 while
relying on near-total priority ignoring and the particle model, with our order rule, satisfies 21 but
overlaps and sometimes locks. With only the rule changed, strict priority raises left-turn standing
from 1.0 to 10.5 s per vehicle (video: 1.7 s) and causes more frequent gridlock under heavier demand,
without meaningfully benefiting through traffic. Simulations of such intersections should therefore not
take strict right of way for granted.
Keywords: Mixed traffic microsimulation, Motorcycle-dominated traffic, Permitted left turn, Priority
and yielding, Vehicle trajectories, Calibration and validation
1. Introduction
Signalized intersections in Southeast Asian cities carry dense traffic dominated by motorcycles,
which share weakly channelized space with cars, buses and trucks [1, 2]. Many of them operate with
permitted left turns: left turners and U-turners receive green together with the opposing through traffic.
The signal then decides who may enter the area between the stop lines, which we call the box. Inside
the box, vehicles of very different size and agility have to settle among themselves who goes first.
By law, the through vehicle has the right of way, and the left turner waits for a gap in which nobody
has to brake (Fig. 1a). Most simulators and capacity procedures assume the same. On the street, this
priority is not strict. Left-turning motorcycles in Hanoi cross in groups, for which opposing drivers slow
down or steer around [2]; left-turning cars in China do so as well [3, 4]; and at intersections without
signals, drivers without priority go first more often if they arrive first [5]. What decides who goes first
in a dense stream of motorcycles, how the other one gives way, and what this means for the intersection
as a whole has hardly been measured. Yet a simulator that assumes the wrong rule predicts the wrong
waiting times, and cannot tell what a road authority would gain from protecting left turns or from
enforcing the right of way.
Two difficulties explain this gap. Dozens of vehicles interact at the same time, so that one needs the
paths of all of them. And the effect of one rule can only be isolated when everything else is held fixed.
That takes a simulation in which vehicles neither overlap nor vanish, and which reproduces behavior
to which it was not fitted.
∗Corresponding author.
Email address: tranmanhkhai2004@gmail.com (Manh-Khai Tran)

## Page 2

(a) Strict priority
left turners wait for a gap
in which nobody brakes
(b) First come, first served
whoever would be there first
goes first, the other slows down
(c) Following the group
close followers are more
likely to get through as well
(d) Keeping clear
wait before the path of the
others, not inside it
Figure 1: Left turners (orange) and opposing traffic (blue) at a permitted left turn: (a) strict priority, as the law has it,
and (b)–(d) three elements of the behavior studied here. The red bar in (b) marks a vehicle that brakes. The red line
in (d) is where opposing traffic stops to keep the path of the left turners clear; the dashed vehicles show where it would
stand otherwise.
This paper addresses both difficulties at an intersection in Hanoi where 81% of the vehicles are
motorcycles. Two hours of video from a camera 44 m above the road give the trajectories of the
vehicles in the box. They show who went first in 14,260 encounters between a left turner and an
opposing through vehicle in the first hour and in 18,952 in the second one. The answer is simple: first
come, first served, in the sense that whoever would reach the crossing point first goes first, not whoever
has waited longer. Through vehicles keep a head start of about 0.69 s, which pairs of vehicles that
never met show as well; this rules out a large privilege in a single encounter, but not a moderate one
(Section 4.2). The one who comes second makes room, and through vehicles do so early and gently
instead of stopping. We turn this observation into a rule for a lane-free microsimulation, in which all
vehicles move and weave in the plane, calibrate the model on the first hour and test it on the second
one. Paired simulation runs then show what each element of the behavior is worth. We ask three
questions:
RQ1. Who goes first where a left turner and an opposing vehicle cross, what is the right of way worth
in this, and how does the other one give way?
RQ2. Does a simulation with this rule, calibrated on one hour, reproduce the flows, the traversal
times, the interactions and the vehicles in the box of another hour, compared with an existing
simulator?
RQ3. What would change if drivers insisted on the right of way, and what are the other elements of
the behavior worth: weaving, following the group, keeping clear of others, and precedence for
vehicles that are still in the box when the signal changes?
The contributions are
1. a rule for the order of crossing, compared with the right of way, with gap acceptance and with
pairs of vehicles that never met (Section 4); without a new estimate, it predicts 95.3% of the
encounters on the crossing road, 91.2% of those of U-turners and 93.4% of those in the next hour;
2. a simulator built on this rule, in which vehicles move freely in the plane and weave around each
other without overlapping bodies, in traffic as dense as in the video (Section 5);
3. a calibration that also uses what is visible in the box, and a comparison with the sublane model
of SUMO and with a planar particle model on a second hour (Section 6);
4. an experiment on what strict priority would do to waiting, times and the number of left turns
served, and on what the other elements of the behavior are worth (Section 7).
2. Related work
Models of motorcycle-dominated traffic. Strip- and sublane-based models [1, 6, 7] and two-
dimensional social-force or particle models [8, 9] reproduce filtering, oblique following and lane-free
queues on road segments, and are calibrated on corridor speeds and flows; Section 6.4 takes one of
the planar models [8] into the junction as a benchmark. General traffic [10], automated vehicles on
lane-free roads [11] and crowds [12] have been modeled in the plane as well, and GAMMA plans the
motion of heterogeneous road users in the space of their velocities [13]. There, the two sides of an
encounter avoid each other at the same time; who passes first is an outcome, not a rule that can be
compared with the law. Inside a junction, Huynh et al. [14] simulated a left-turn stream against the
opposing through stream in Ho Chi Minh City with social forces, but left out the force that forms
groups and compared the flows only graphically. Agent-based models of Hanoi traffic [15], commercial
simulators adapted to motorcycles [16] and SUMO models of heterogeneous traffic [17] resolve crossings
with lane-based priority rules.
2

## Page 3

Behavior at intersections. On video from four two-phase signals in Hanoi, Tuan and Shimizu [2]
observed that the leaders of opposing groups drive on, steer around a left-turning group, or slow down
and give way to it; their logit model of gap acceptance shows that larger groups of motorcycles accept
shorter gaps. Minh et al. [18] modeled maneuvers in stop-line queues, and Trinh et al. [19, 20] treated
yielding and head-on conflicts of motorcycles as games of two players.
Priority in practice. That drivers give way although they have priority is known from intersections
without signals. Gap forcing and priority reversal explain why entry flows exceed the predictions of
gap acceptance [21], and limited-priority models let the major stream be delayed slightly [22]. At
signals in China, left-turning cars cross in groups without strict priority [3], for which models of the
capacity [23, 4] and, with a given probability that the other side yields, of the delay [24] have been
derived. Capacity can also be computed from conflicting streams without any critical gap [25].
Order of arrival. That it matters who comes first is known as well. At two intersections without
signals in Belgium, drivers without priority were more likely to go first if they arrived first [5]. In a
model checked on 60 pairs of vehicles in Shanghai, some of them at permitted left turns, the one who
can arrive first crosses first if both drive alike [26]. The difference between the two arrival times predicts
who goes first between cyclists and cars (83% of 105 cases) [27] and, in driving simulators, at a left
turn [28]. For drivers at an intersection without signals in Kunming, it is mainly the difference of the
two speeds, and most settle the matter without stopping [29]. First come, first served is also a policy
for reservation-based control of automated vehicles [30]. These studies treat one pair at a time. What
is missing is a measurement in a dense stream under a signal, where everybody meets many others; a
check of how much of the order would arise even if nobody reacted to anybody; a value for the right of
way; and an account of what the rule means for the whole intersection.
Calibration with video. Guidelines call for local data, separate calibration and validation sets, and
criteria fixed in advance [31]. At intersections in Hanoi, video gives counts by class with more than 90%
accuracy [32] and the time spent standing within 2–3 s [33]. Calibration mostly targets flows, travel
times and queues, which different rules of behavior can fit equally well. We therefore add targets for
what is visible inside the box.
3. Site and data
3.1. Site
The data come from the intersection of Le Van Luong (LVL) and Hoang Dao Thuy (HDT) in Hanoi
(Fig. 2), a skewed four-arm junction with median U-turns and left turns that are permitted against
opposing traffic. Arms are named after the side on which they lie: LVL has the arms NE and SW,
HDT the arms NW and SE. Stop lines, medians and lanes were measured in frames of the video that
had been rectified to the road plane (Section 3.2); their scale differs from that of a satellite image by
less than 1%. The approaches are 14.9 m (NE), 13.4 m (SW), 12.1 m (NW) and 15.6 m (SE) wide.
On LVL, a bus rapid transit (BRT) lane runs beside the median, on approaches and exits. Apart
from the BRT buses, motorcycles may use it, but cars and other heavy vehicles may not. Riders on
LVL therefore turn left from the BRT lane and cars from the innermost mixed lane, which through cars
share; both turn right from the curb lane.
The signal has 4 s of yellow after every green and no all-red interval. A cycle has three phases: all
movements from LVL, then through and left-turning traffic from the NW arm, then all movements from
the SE arm. The green for left turns from NW goes on for some time after SE has received green, so
left turns against opposing traffic occur on both roads. The green times change from cycle to cycle (the
signal appears to operate adaptively/automatically, though controller logs were not available): read
from the trajectories, the green of LVL lasts 40–95 s, and 105–177 s pass from one start of green to the
next. All simulations of the two hours run with the 50 observed cycles.
3.2. Video survey and trajectories
The intersection was recorded on Thursday, 10 December 2026, from 12:30 to 14:30, with a DJI
Osmo Action 5 Pro camera at 4K and 50 frames per second. The camera stood 44.3 m above the road,
on the BRG Le Van Luong building at the east corner between the NE and SE arms (Fig. 2 and Fig. S1),
and looked down at 38.5◦ below the horizontal; its estimated focal length of 3,462 px corresponds to a
horizontal field of view of 58◦. With these data, every image point is mapped to the road plane. The
picture covers the four stop lines and the whole box. The two hours were processed in seven clips of 7
3

## Page 4

N
20 m
58°
NE
SW
NW
SE
BRG
Le Van Luong
Camera
Figure 2: Layout of the LVL–HDT intersection (north up; road geometry surveyed, building footprint schematic), showing
the camera mount on the BRG Le Van Luong building at the east corner and its 58◦ horizontal field of view over the box.
to 21 min. Hour 1 (12:30–13:30) is used for estimation and calibration, hour 2 (13:30–14:30) for testing;
for the simulator, this test is not a blind one (Section 6.6).
Vehicles were detected and classified with a YOLO26m network [34] that had been fine-tuned on
323 annotated frames of the site. On a test set of 30 frames (2,793 boxes), precision, recall, mAP50
and mAP50–95 over its six original classes were 95.2%, 96.8%, 98.3% and 80.9% (motorcycles alone:
96.6%, 95.1%, 98.2% and 65.8%). Its labels were merged into three classes: motorcycles (including
bicycles), cars (including pickup trucks, reclassified from heavy vehicles in the updated dataset prior
to this calibration), and heavy vehicles (buses and larger trucks). The detections were linked to tracks
with BoT-SORT [35], which also compares the appearance of the vehicles. The camera drifted by up to
99 px and 0.7◦ within a clip; this was measured on fixed features of the background every 0.5 s (77–86%
inliers per clip) and removed. The class of a vehicle was settled over its whole track, and tracks that
broke inside the box were linked again across the gap. Against a 10 min manual audit of 4,961 inferred
crossings across all eight entry and exit stop lines (4,981 automatic counts, 30 false positives, 10 false
negatives; detection precision 99.40%, recall 99.80%, F1 99.60%), the automatic flows are off by +0.40%
overall (motorcycles +0.47%, cars incl. pickups +0.34%, heavy vehicles−4.76%; class-weighted mean
absolute percentage error 0.48%, 0.52% across lines; hourly-scaled GEH 0.69 overall and 0.12–0.62
across the eight lines, range−0.36% to +1.30% net error). Among the 4,951 matched crossings, 99.88%
(6 car/HV confusions, zero motorcycle confusions) carry the right class (per-line range 99.73–100.00%),
and the numbers of paired vehicles by entry arm and movement differ from the manual counts by 9 of
2,424 (0.4%). Entry–exit linking inside the box was checked vehicle by vehicle on a sample of 1,000
entries: of the 977 entry–exit pairs that could be judged, 965 (98.8%) join the same vehicle.
The result is a trajectory of every vehicle, i.e. its position on the road plane ten times per second.
The tracked point, the middle of the lower edge of the bounding box [32, 33], is moved to the center of
thevehiclewiththedirectionofviewandthedimensionsoftheclass. Positions, speedsandaccelerations
are smoothed by a quadratic filter over 1.1 s. The simulated trajectories go through the same filter and
the same measuring code.
A vehicle enters the box, i.e. the area between the four stop lines, when its center crosses the stop
line of its arm, and leaves it at the level of the stop line of the exit side; the time between the two is its
traversal time, and the two arms give its movement. In hour 1, i.e. in 61.8 min of video, 12,933 vehicles
entered the box. The tracks of 2.4% of those that entered (2.0–3.3% by arm) break inside the box;
they count as entered, but have no traversal time. Another 2.6% are first seen a few meters beyond the
stop line, mostly riders from NW whom others hide in the queue; the moment at which they entered
is extrapolated. The signal was read from the same trajectories: a green starts at the median time at
which the vehicles of the front row begin to move, less 1 s for their reaction, which is accurate to about
2 s; its length is rounded to 5 s, since the greens at this signal are multiples of 5 s.
4

## Page 5

3.3. Observed traffic
Table 1 summarizes the observed traffic. In hour 1, an average of 3,140 veh/h entered from each
arm, 81.1% of them motorcycles, 17.4% cars and 1.5% heavy vehicles. LVL carried 63% of the traffic.
Left turns on LVL, which face the opposing stream during their whole green, took 14.0 s (NE) and
13.1 s (SW) in the median, nearly twice as long as the through vehicles. Of the 30 vehicles that are in
the box on average, only 2.3 stand.
The left turns are far more than a standard procedure expects. For the observed opposing flows,
that of the Highway Capacity Manual (HCM) for permitted left turns [36], with its default headways
for cars, gives the left turns from NE and SW a capacity of 218 and 201 passenger car units (PCU)
per hour.1 The video counts 290 and 281 PCU/h, 1.36 times as many (hour 2, with denser opposing
streams: 1.91 times). The surplus arises during the green. While the opposing queue discharges, i.e. in
the first 22 s on average, the procedure expects nobody to cross, but 15% of the left turns (in PCU)
do; in the rest of the green, 1.30 times as many cross as it expects, often side by side (41% of the riders
within 0.5 s of another left turner of their arm); after the green, fewer cross than it allows.
Table 1: Observed demand, composition and turning shares by arm in hour 1. Turning shares are among vehicles whose
movement is known.
Arm Flow (veh/h) Flow (PCU/h) MC (%) Car (%) HV (%) Left (%) Through (%) Right (%) U-turn (%)
NE 4,188 1,918 81.1 17.6 1.3 16.2 64.8 13.4 5.6
SW 3,770 1,699 83.1 15.2 1.6 17.1 68.5 7.4 7.0
NW 2,584 1,258 77.8 20.6 1.6 48.2 35.1 14.5 2.3
SE 2,018 936 81.5 16.7 1.7 23.2 40.2 35.6 1.0
4. Who goes first
4.1. Encounters and lead
An encounter is a pair of a turning vehicle and an opposing through vehicle that pass the same
point, i.e. within 0.9 m, less than 6 s apart. Hour 1 has 17,277 encounters of left turners on LVL,
2,128 of left turners from NW on HDT, and 804 of U-turners on LVL. For each of them, we go back
to the moment 3.5 s before the first of the two reaches the common point, and compute how long
each would still need if there were nobody else: from its distance along its path and its speed at that
moment, it accelerates with the value usual for its class up to the usual speed (riders: 1.3 m/s2 up to
8.3 m/s straight on, 6.0 m/s in a left turn and 3.5 m/s in a U-turn; cars: 0.95 m/s2 up to 7.0, 5.0 and
2.8 m/s). The lead of the turning vehicle is the time by which it would arrive earlier than the other
one, a predicted form of the time advantage used in safety studies [37]. On LVL, both vehicles are in
the picture at that moment in 14,260 cases, with 1,268 left turners and 3,921 through vehicles. In most
of the others, the opposing vehicle is still outside it, and the left turner goes first anyway (87%).
The probability that the turning vehicle i goes before the opposing through vehicle j is described
by a logit model,
Pij = 1 1 +e−Vij , Vij =β0 +βt (tji−tij) +βcCi +γcCj +βsSi +γsSj +βgGi +γgGj, (1)
where tij is the time that i needs to reach the common point with j, so that tji−tij is the lead; C = 1
for cars and heavy vehicles,S = 1 for a vehicle slower than 1 m/s, andG describes the group: Gi = 1 if
another left turner (or, for a U-turner, another U-turner) is about to cross the path of j less than 1.5 s
before i, and Gj = 1 if another through vehicle is about to cross the path of i less than 1.5 s before j.
Like the lead, the group is judged from what can be seen 3.5 s before the encounter; the order in which
the vehicles then really pass would give away the outcome.
1One lane turns left; the opposing queue discharges at 1,900 PCU/h on each of three lanes; critical headway 4.5 s,
follow-up headway 2.5 s, two turns at the end of every green. PCU factors of the Vietnamese standard TCVN 13592:2022:
motorcycles 0.3, cars 1.0, heavy vehicles 3.0. Left turners cross the opposing stream when they pass 31 m beyond their
stop line, the median place of the crossing points of Section 4.
5

## Page 6

Table 2: Logit model for the probability that the turning vehicle goes before the opposing through vehicle (Eq. (1)), and
how often this and simpler rules predict the outcome. Standard errors in parentheses are clustered by signal cycle, since
encounters of one cycle are not independent; –: too few cases. The simulator uses the first column for all left turns and
the third one for U-turns. The last two columns were fitted afterwards, for comparison only; the last one describes what
the calibrated simulator does (seed 101; Section 6.5).
Video, hour 1 Video, hour 2 Model, hour 1
Left turns, LVL Left turns, HDT U-turns, LVL Left turns, LVL Left turns, LVL
Constant β0 −2.40 (0.18) 1.40 (0.60) 0.28 (0.47) −1.78 (0.20) −3.25 (0.16)
Lead in arrival time βt (s−1) 3.36 (0.08) 3.85 (0.43) 2.84 (0.21) 3.33 (0.18) 3.09 (0.07)
Turning vehicle is a car βc 2.69 (0.20) 3.03 (0.65) 1.72 (0.60) 2.40 (0.27) 3.07 (0.15)
Through vehicle is a car γc −1.96 (0.18) −6.22 (0.74) −2.30 (0.52) −1.79 (0.13) −0.59 (0.14)
Turning vehicle slower than 1 m/s βs −1.02 (0.29) −5.55 (0.95) −1.46 (1.00) −1.29 (0.21) −0.18 (0.24)
Through vehicle slower than 1 m/s γs 2.76 (0.36) – – 0.91 (0.46) 0.29 (0.20)
Another turning vehicle just ahead βg 1.58 (0.13) 1.54 (0.48) 0.28 (0.47) 1.25 (0.10) 1.12 (0.12)
Another through vehicle just ahead γg −0.87 (0.10) −2.45 (0.54) −0.44 (0.80) −1.20 (0.13) −0.46 (0.12)
Encounters used 14,260 1,609 704 18,952 20,431
Lead for even chances, lead only (s) 0.69 0.05 0.00 0.62 0.87
Outcomes predicted correctly (%)
the through vehicle always goes first 66.7 33.6 46.3 64.3 61.9
whoever would arrive first goes first 82.3 93.8 90.9 83.5 83.4
lead as the only variable 90.6 93.7 90.9 91.1 93.0
all terms 93.3 97.3 93.8 93.4 94.3
all terms, first column’s coefficients 95.3 91.2 93.4
4.2. The order is that of arrival
The lead nearly decides who goes first (Fig. 3a, Table 2). Taken literally, first come, first served
means that whoever would be at the crossing point first goes first; it does not refer to the order in
which the two joined a queue. This is right in 82.3% of the encounters on LVL, 93.8% of those on HDT
and 90.9% of those of U-turners. With the lead as its only variable, the logit model, which allows for
a head start of either side, is right in 90.6% on LVL, and with all its terms in 93.3% (area under the
ROC curve 0.98). That the through vehicle always goes first is right in 66.7%, which is just the share of
the more frequent outcome. Neither the place nor the speed alone tells as much (difference in distance
81.5%, in speed 67.2%), nor does a fitted gap-acceptance logit model on the opposing through vehicle’s
arrival time alone (66.8% in hour 1, 64.3% in hour 2; adding class, speed and group raises this to 78.5%
and 77.4%, still 12–14 points below the arrival-time lead alone). Evaluated 12 m before the crossing
point, a moment that does not depend on the outcome, the time that the through vehicle still needs
predicts 75.3% of the outcomes, the lead 81.6% (hour 2: 73.7% and 80.6%).
−4 −2 0 2 4
Lead of the left turner (s)
0
20
40
60
80
100
Left turner goes first (%)
a
Video, hour 1
Video, hour 2
Logit model
Pairs that
never met
Strict priority
(simulated)
−4 −2 0 2 4
Time between the two at
the crossing point (s)
0
1
2
3
4
Share of pairs (%)
b
Encounters Pairs that never met
0 1 2 3 4
Hardest braking (m/s²)
0
20
40
60
80
100
Through vehicles (%)
c
Let a left
turner pass
Met none
Figure 3: Order of crossing and yielding in the trajectories. (a) Share of the encounters on LVL in which the left turner
goes first, by its lead, with 95% intervals that allow for the signal cycles; line: mean prediction of the first column of
Table 2. For comparison: pairs of vehicles from different signal cycles, which never met, and the simulation under strict
priority (Section 5.3.1). (b) Time between the two at the crossing point, positive if the left turner goes first, in the
encounters of hour 1 and in pairs that never met. (c) Hardest braking in the last 5 s before the crossing point, cumulative,
of the through vehicles that let a left turner pass and of those that met none.
Would whoever is closer not pass first even if the two did not react to each other? To find out, we
paired each left turner with through vehicles of other signal cycles at the same time after the onset of
green, i.e. with vehicles that it never met. The lead predicts the order of these pairs almost as well
(88.4%). What differs is the room between the two (Fig. 3b): 9.7% of these pairs, but only 0.2% of the
real ones, pass the crossing point within 0.5 s of each other, although 26.0% of the real ones were due
6

## Page 7

within 0.5 s. People thus react, but they keep the order in which they would arrive anyway, and the
one who comes second makes the room, whoever it is: where the two were due within 1 s of each other,
through vehicles that went second arrived 2.8 s later than computed and left turners that went second
3.3 s, those that went first only 0.6 s.
Direct privilege from the right of way. On LVL, the chances of a left turner are even if it would
arrive 0.69 s earlier (95% interval 0.59–0.78 s, from resampling whole signal cycles). This looks like
a privilege of the through vehicles, but pairs that never met show the same value, 0.71 s (difference
−0.03 s, interval−0.12 to 0.07 s). The lag is consistent with what the opposing stream as a whole
costs the left turners: the few that met no opposing vehicle at all (30 in two hours) arrive no later
than through vehicles that met nobody (0.4 and 0.5 s later than computed). However, this test cannot
rule out internalized priority shared across the stream. In the simulator, where the privilege is known
(Section S5, 4-seed pooled), switching from β0 = 0 to strict priority shifts the even-chances lead of real
encounters by +1.11 s (0.46 to 1.56 s) while also shifting the never-met baseline by +0.74 s (0.39 to
1.13 s)—absorbing about 67% of the rule-level shift (70% on seed 101 alone). The residual met-minus-
unmet gap is therefore attenuated: 0.07 s at β0 = 0, 0.18 s with the estimated β0, and 0.43 s under
strict priority. Thus, the near-zero observed gap (−0.03 s) rules out a large direct per-encounter jump
comparable to strict priority, but cannot exclude a moderate stream-level bias reflected inβ0. On HDT
and for U-turns, the chances are even at 0.05 and 0.00 s.
Size, speed and group. A left-turning car goes first as easily as a rider with 0.8 s more lead, and
against an opposing car, 0.6 s more are needed; a through vehicle slower than 1 m/s loses 0.8 s. A left
turner who will cross right behind another one gains 0.5 s, a through vehicle in a platoon 0.3 s. Waiting
earns no right: a wait of 10 s in the box shifts the comparison by only 0.1 s, and to the disadvantage
of the one who waited.
How firm this is. The order is settled in the last few seconds: refitted to the state 6.5 s before
the first one passes, the model is right in only 77.3% (right of way: 69.5%). The hardest test are the
pairs that had to settle something: for the last through vehicle before and the first one behind each left
turner, it is right in 85.5%, the right of way in 58.2%. A second implementation, written from scratch,
which starts from the raw tracks and uses one acceleration for all vehicles, finds the lead right in 87%
(hour 2: 88%) and even chances at 0.6 s. Table S4 and Section S5 give further checks, among them
random errors of the positions and speeds.
Where nobody has the right of way. The same comparison decides between vehicles of one arm
whose paths cross, for example when a car turns around from the lane to the right of the left turners.
In 86% of 1,812 such pairs in hour 1, the one that needed less time went first, and the lead for even
chances differs from zero by at most 0.2 s. Only cars that turn around do better: they go first even if
they are up to 0.65 s later. Vehicles left in the box from the phase before go first in 97% of their 976
meetings with vehicles that have just received green.
4.3. How the other one gives way
Through vehicles that go second hardly ever stop. Of the 1,348 that let a left turner pass, 0.7%
came to a stop. The median of their hardest braking was 0.97 m/s2, against 0.37 m/s2 of those that
met no left turner (Fig. 3c); they were slowest 2.6 s before they reached the crossing point (the others:
4.9 s) and passed it at 5.9 m/s (6.6 m/s). They arrived there 1.8 s later than computed, those that
met nobody 0.5 s. To let a left turner pass thus costs a through vehicle little more than one second.
Of the left turners that gave way, 33% drove more slowly than 1 m/s at some moment, but only 19%
of all left turners on LVL stood for a second or more.
Bursts. Encounters that happen at about the same time tend to go the same way. The residuals of
the logit model have a correlation of 0.51 between encounters less than 1.5 s apart that have no vehicle
in common, and of 0.75 if one vehicle takes part in both; beyond 4 s, nothing of this is left. The two
streams thus take turns in bursts of a few seconds. Yet they are not separated: between 20 and 60 s
after the onset of green, left-turning and opposing through vehicles are in the crossing area together
during 51% of the time, and only during 12% is nobody there.
Weaving and waiting. Left turners do not wait until the opposing stream is over. They roll into it,
at 3.2 m/s in the median, and weave through, i.e. move sideways around others; through riders do so
as well. Those who have to wait do so 16–24 m beyond the stop line (middle half), close to the center
of the box, and through vehicles pass them at a clearance of 4.2 m in the median. Cars wait in front
of the opposing lanes (18–24 m) and want a larger gap: they cross 2.5 s after the last through vehicle
7

## Page 8

in the median, riders 1.3 s. The denser the opposing stream, the more slowly riders turn left: over the
first 12 m, at 3.6 m/s during the first 20 s of a green and at 4.8 m/s after 40 s.
Queues. Riders queue 2.5 m apart (from center to center) and leave 1.2–3.8 m clear at the curb,
where right turners pass them on red; the start runs back through the queue at 4.2 m/s. No two
paths through the box are alike, and those of left turners from opposing arms hardly ever cross (43 of
6,284 pairs that were in the box together); the simulator therefore takes its reference paths from the
trajectories.
5. Simulation model
Because riders and drivers do not follow lanes inside the box, the simulator moves vehicles continu-
ously in the plane without lanes or a grid. It comprises four layers: vehicles and reference paths, planar
motion, crossing order, and signals. Vehicles update positions every 0.1 s and re-evaluate decisions
every 0.2 s (Algorithm 1). While the architecture applies to other intersections, its constants come
from this site. Table 3 summarizes the main parameters and a parameter file (available on request)
lists all of them: 46 calibrated, 11 measured directly from trajectories, 10 derived from others, and 93
set manually (mostly numerical and safety bounds). Implemented in C and called from Python, the
model runs 45 times faster than real time on one CPU core with roughly 150 vehicles in the network.
Algorithm 1 One time step of 0.1 s.
1: Spawn arriving vehicles on the candidate path with the shortest queue and no body contact
2: Update signals, desired speeds, and each vehicle’s announced motion
3: Every 0.2 s: determine crossing order for every pair with overlapping paths (Section 5.3)
4: Every 1 s: break any deadlock loop among standing vehicles (Section 5.3.3)
5: for every vehicle i deciding in this step (cadence 0.2 s) do
6: for every candidate path of i do
7: a← largest acceleration≤afree i keeping i clear over horizon H of higher-priority vehicles
and of lower-priority vehicles braking at bc, without stopping across the path of the former
8: U← candidate utility with acceleration a, Eq. (3)
9: Select the path maximizing U (switching only for a gain >δ) and announce its motion
10: for every vehicle sequentially do
11: Advance along its path; if contact would occur, scale the move to 40%, 16%, or 0%
5.1. Layer 1: Vehicles and reference paths
Three classes represent the fleet: motorcycles (MC; 1.9 m long, 0.7 m wide), passenger cars (4.5 m,
1.7 m), and heavy vehicles (HV; buses and trucks, 6.5 m, 2.45 m), with full attributes in Table S1. Each
vehicle’s body is a capsule—all points within W/2 of a centerline segment of length L−W—rotating
about its rear axle with minimum turning radius Rmin, so the front sweeps outward on tight turns.
Vehicles loosely track reference paths drawn from 8,783 complete, unbroken hour-1 trajectories
(smoothed and extended along the approach and exit; broken or boundary-truncated tracks are ex-
cluded). Each arriving vehicle samples three paths matching its arm, movement, and class from similar
times after green onset, choosing the one with the shortest queue. Upstream of the stop line, non-right-
turning vehicles stay within the observed waiting zone, keeping the curb open for right turns on red.
Shortly before crossing the line, each vehicle switches to the reference path nearest its actual position;
for left- and U-turners, paths intersecting oncoming left-turn paths are penalized as farther away.
5.2. Layer 2: Motion in the plane
5.2.1. Path choice and longitudinal acceleration
At each decision, a vehicle evaluates candidate paths that return toward its reference path at lateral
offsetq: either its current offset or up to eight alternatives spanning 0.5–2.6 m on either side (0.4–1.8 m
for cars and HV). Steering targets a look-ahead point growing with speed, subject to Rmin, lateral
acceleration alat, and maximum steering rate. Slow, blocked vehicles additionally try sharper steering
and up to three neighboring reference paths passing near their position.
Along each candidate path, the vehicle selects the largest constant acceleration up to the free-road
term of the intelligent driver model [38],
afree i =ai [︁ 1− (vi/v0,i)4]︁ , (2)
8

## Page 9

that keeps its capsule clear over the next H = 4.1 s from (a) higher-priority vehicles following their
announced motion and (b) lower-priority vehicles braking comfortably at bc. Priority comes from
Layer 3 (within a single stream, the trailing vehicle yields). A vehicle held up by a third vehicle for over
0.6 s is treated as stationary so others do not stall behind it. Clearance requires following gaps0 +Tivi
behind same-direction vehicles, lateral marginm∥ beside parallel vehicles, and marginm× +mvvi from
all others. A yielding vehicle also leaves an extra crossing lag behind the vehicle passing first: 1.03 s for
through motorcycles, 0.25 s for left-turning motorcycles, and 2.07 s for left-turning cars, which cannot
filter between opposing vehicles and thus pause ahead of opposing lanes. Below 2.5 m/s, margins taper
linearly with speed down to one-third, and pre-existing shortfalls need not be recovered instantaneously,
letting motorcycles squeeze past where cars wait.
Let S be the distance covered over horizon H at this acceleration, and D≤ 12 m the unobstructed
path length ahead of standing bodies. The vehicle maximizes
U =S +κD−cq|∆q|−cr|q|, (3)
where ∆q is the lateral offset change (accepted only if U improves by >δ), cq (Table 3) and cr = 0.15
penalize lateral shifting and deviation from the reference path, andκ weights open space ahead. Rarely
observed maneuvers carry extra cost: 5.5× for waiting left turners shifting right (deeper into the box)
and 2.7× (5× on the approach) for through vehicles shifting left into the left-turn waiting zone. Once
chosen, the vehicle announces its path and the acceleration it would take respecting only higher-priority
vehicles, letting lower-priority neighbors slow down early or weave clear before reacting.
Two end-of-horizon guards prevent avoidable blocking: a vehicle may not plan to stop across the
next 7 m of a higher-priority vehicle’s path if it can stop short of it, and vehicles wait behind the stop
line on green whenever a leftover from the previous phase occupies the zone ahead or a car/HV has
been stuck for 10 s within the next 30 m.
Desired speeds v0,i are drawn normally around each class mean (CV 21%), capped on curves by√alatR, and scaled by fapp on approaches. Reflecting Section 4.3, left turners facing opposing traffic
scale speed by fL(1−dLρ) until clear, where ρ rises linearly from 0 to 1 as opposing through vehicles
in and approaching the box reach 12; crossing-road left turners (HDT) use factor fH.
5.2.2. Collision-free stepping
Every 0.1 s, vehicles advance sequentially along their chosen paths with jerk capped at 6 m/s3
(24 m/s3 when braking harder than 3 m/s2). Before committing a move, the target capsule is checked
against all current capsules; if contact would occur, the step shrinks to 40%, then 16%, and otherwise
holds at 0%. Because arrivals are spawned contact-free, body overlaps are prevented by construction
at every step. Section 6.6 reports safeguard activation rates.
5.3. Layer 3: Who goes first
5.3.1. Order of arrival
Every 0.2 s, Layer 3 assigns crossing order to all pairs whose paths intersect within horizon H.
Turning versus opposing-through pairs follow Eq. (1) using the fixed hour-1 logit coefficients from
Table 2 (first column for left turns, third for U-turns; none tuned in calibration). Time-to-conflicttij is
evaluated at the first point of path overlap. All other intersecting pairs give precedence to the smaller
t (accounting for announced waits behind third vehicles), except that U-turning cars receive a 0.65 s
head start over same-arm vehicles (Section 4.2). An established order flips only when the lead reverses
by more than 0.35 s.
To capture crossing bursts (Section 4.3), 85% of the logistic error variance is driven by a shared
Gaussian process per crossing direction with correlatione−(∆t/τw)2 ; the remainder reflects driver-specific
assertiveness. The trajectory-fitted correlation scale is τw = 3 s; because vehicle motion blurs bursts
dynamically, the simulator uses 5 s. Every individual encounter draw still follows Eq. (1).
Three situational rules override nominal ordering: (i) vehicles remaining inside the box after a signal
change precede newly released traffic; (ii) if two vehicles stall on each other, the obstructing vehicle
proceeds first if clear; and (iii) a left-turning car or HV already inside the opposing lanes precedes any
vehicle able to brake comfortably at≤3 m/s2. In the strict priority counterfactual (Section 7), opposing
through traffic always precedes turning vehicles and override (iii) is disabled, so left turners cross only
during gaps exceeding H, deadlock recovery, or phase transitions.
9

## Page 10

5.3.2. U-turns
U-turners share the green with the left turners of their arm and the opposing through traffic; in
the video, 19–35% of them also turn on red. Under Vietnamese law, a U-turn is a change of direction,
and whoever changes direction must yield to oncoming vehicles [39, Art. 15(1) and (3)]. On the street,
the order of arrival decides (Section 4.2), so that the model treats U-turners like left turners, with the
coefficients of the third column of Table 2; with the left turners of its own arm, a U-turner crosses in
the order of arrival, except for the head start of cars. At median openings in India, Sil et al. [40] saw
U-turners roll slowly into the opposing stream while through vehicles slowed down or changed lane.
The trajectories show the same here: U-turners drive at 2.6–3.0 m/s in the median, 5% of the riders
and 8% of the cars stand for a second or more, and 0.3% of the 396 through vehicles that let one go
first stop. In the model, this needs no rule of its own. A U-turner announces its motion like everybody
else (Section 5.2.1), and through vehicles that go second slow down for it or steer around it as soon as
its path comes within their horizon. On the arc, U-turners drive at the share fU of the curve speed√alatR (Table 3). The supplementary material describes their paths and exits, with formulas for sites
where paths have to be drawn.
5.3.3. Standing vehicles
When dense flow produces local standstills, four recovery actions apply: a rider blocking a higher-
priority or larger vehicle walks the motorcycle aside up to 2 m; nose-to-nose blocked vehicles nudge
backward as followers yield space; in a circular waiting loop, the easiest vehicle to clear yields to its
follower for 8 s (14 s for cars, allowing rollback or wider turning); and cars blocked near the stop line
may steer laterally out of line. As a final failsafe, any vehicle motionless in the box for 120 s is removed.
Loop-opening and contact-safeguard rates are reported in Section 6.6.
5.4. Layer 4: Signals
Each movement has its own signal head obeying the cycle-varying plan, permitting right turns on red
and observed red-light U-turns. On yellow, drivers stop if deceleration≤3.0 m/s2 suffices. Motorcycles
gather across the stop line, slightly farther forward at the edges as observed. Front-row startup lag
is drawn normally (mean 0.36 s, SD 0.84 s; negative values represent early rolling starts), and each
queued follower starts 0.36 s (0.56 s for cars) after the leader ahead begins moving.
6. Calibration and test
We calibrate our model and two baselines, SUMO’s sublane model and a published planar particle
model, strictly on hour 1 (three 20-min clips: 12:30–13:30) and then evaluate all of them unchanged
on hour 2 (four clips totaling 56 min within 13:30–14:30). Below, the model is our final calibrated
simulator (earlier prototypes are mentioned only where they bear on the independence of the test).
6.1. Inputs
For every clip, all simulators receive the observed cycle-by-cycle signal plan and the exact vehicles
crossing each stop line during that cycle, with their class and movement (broken-track vehicles draw a
movement from arm-and-class shares). Because the camera frame ends 6–17 m upstream of the stop
lines, exact queue-joining times are unobserved and therefore reconstructed. Vehicles crossing more
than 11 s after green onset—after the standing queue has discharged—spawn as if intending to cross 5 s
earlier (8 s for cars and heavy vehicles, HV) to absorb moving-queue delay. Earlier vehicles distribute
randomly across the preceding red phase, separately for motorcycles and larger vehicles so riders filter
forward. On the two arms whose queue tails remain visible (NE and SW), simulated and observed
queue lengths match closely (NE: 39 vs. 40 veh; SW: 37 vs. 41 veh; NW and SE tails lie outside the
frame). Each random seed varies arrival timing, sampled reference paths, desired speeds, startup lags,
and Eq. (1) draws. Runs open with one to two warm-up cycles at mean arrival rates to populate the
network before measurement begins.
10

## Page 11

6.2. Targets and objectives
Because entering flows and median times alone cannot distinguish realistic yielding from unrealistic
rules, evaluation combines three metric families computed by identical code on observed and simulated
trajectories: (i) arm entering flows, 5 s early-green discharge bins (summed to 10 s totals in Table 4), and
stop-linecrossingoffsets; (ii)mean, median, and85th-percentiletraversaltimesacrosssevenmovements;
and (iii) box-interior observables—vehicle counts within 12 m of the box center every 5 s of green, left-
turn advance 1–20 s past the stop line, stop shares and waiting positions, lateral passing clearances,
car/HV traversal times, and end-of-green residuals inside the box and behind the stop line. Stop-line
crossingoffsetsandlateralpassingclearancesenteronlytheinitialexplorationobjectiveJ(θ)(TableS2),
not the 31 final benchmark criteria in Table 4.
Calibrationproceededintwostages: anexploratoryglobalsearchagainstagroup-weightedobjective
J(θ) (Section S3), and a final selection of the model and both baselines on the 31 benchmark criteria
of Table 4, seven of which (22.6% by count, marked †) directly assess crossing interactions, yielding, or
gaps. With tolerance-normalized residuals rk =|ˆyk−yk|/δk, we compute
J31 = 1 31 31∑︂ k=1 min {︂ 9, r2 k }︂ (4)
and minimize J31 plus heuristic penalties for thin margins and failed criteria (Section S3).
6.3. Calibration procedure
Calibration used hour 1 exclusively and alternated between structural inspection and numerical
tuning. In structural rounds, simulated and observed trajectories were inspected side by side to in-
corporate observable mechanisms such as dense-stream left-turn speed scaling, curb clearance, and car
stop-line setback (3.6 m). The eight logistic rule coefficients (Table 2) stayed fixed as estimated from
hour 1; only the burst correlation scale τw (Section 5.3.1) was adjusted in simulation.
Numerical tuning comprised two stages on hour 1:
1. Initial global search. Forty-four parameters were tuned over eight rounds of Latin hypercube
sampling (LHS) with ridge-regression surrogates (≈2,000 runs) against J(θ), locating a feasible
region near the observed flow and travel-time distributions.
2. Final evolutionary refinement. Starting from that feasible region (after the pickup-truck reclas-
sification of Section 3.2 and re-estimation of Table 2), a fixed-budget 14-generation evolutionary
refinement(6initialcandidatesincludingpriorprototypes, plus2offspringpergeneration: 34eval-
uations total on hour 1, seed 101; elitism retaining up to 8 top candidates, crossover probability
0.55, decaying Gaussian mutation scale 0.90→ 0.28) tuned 46 behavioral and dynamic parame-
ters (including H; two fine-tuning controls added beyond the 44 parameters of Stage 1) against
the composite objective built on J31. Table 3 lists the 21 main calibrated rows (31 scalar values;
the remaining 15 scalars appear in the parameter file); derived class links, Table 2 coefficients,
and safety limits remained fixed.
Top candidates were screened on hour-1 seeds 101–104 and verified on four fresh hour-1 seeds (201–
204) before locking the model. Hour 2 was excluded from tuning and selection of the model, though
Section 6.6 discloses its earlier use during model development.
6.4. Baselines: SUMO and a planar particle model
Two external benchmarks receive the exact same cycle-by-cycle signals, vehicle arrivals, classes, and
movements as our model and are scored against the video by the same code (Table 5).
SUMO. SUMO 1.27.1 runs with the SL2015 sublane model [7] (default 0.8 m lateral sublanes, 0.2 s
time step), with geometry matched to the survey (Section S4). Forty-one parameters (car-following,
movement-specific speeds, headways, crossing gaps, impatience, lateral sublane behavior, and the prob-
abilities of ignoring right-of-way and in-junction foes; Table S3) were tuned on hour 1 (seed 101) against
the same J31 objective. A first evolutionary search of 32 evaluations gives SUMOcal, for which Table 4
and Fig. 4 show every measure. Because that is few for 41 parameters, a second search added 16 ran-
dom and 48 evolutionary candidates (96 evaluations in total; Section S4). Its winner, SUMOext, is
the strongest SUMO result we obtained. Both are Krauss solutions that ignore right-of-way foes with
probability 0.96. Lowering it to 0.50 left 5 of 31 criteria on hour 1, at zero no run finished, and overlaps
11

## Page 12

Table 3: Main calibrated parameters of the model: explored range and locked value. Observed values come directly from
hour-1 trajectories where available. Pairs denote motorcycles / cars unless noted. ∗Free-road car acceleration is 0.95 m/s2
in Section 4.1; the search lower bound (1.00 m/s2) was set to allow crisp box-discharge starts. Gain δq is distinct from
tolerance δk used in the prose definitions of J and J31.
Parameter Symbol Observed Range Value
Motion
Desired speed in the box, motorcycles / cars v0 (m/s) 8.3 / 7.0 7.2–9.8 / 6.6–9.2 8.2 / 7.6
Share of it on the approach fapp – 0.75–1.05 1.01
Share of it for left turners facing a stream fL – 0.58–0.98 / 0.60–1.10 0.84 / 1.00
and its loss in a dense opposing stream dL – 0.15–0.65 0.41
Share of v0 on the crossing road (HDT) fH – 0.81–1.05 / 0.75–1.00 0.87 / 0.81
Share of curve speed for U-turners fU – 0.82–1.00 0.91
Acceleration∗ a (m/s2) 1.3 / 0.95 1.20–2.00 / 1.00–2.00 1.68 / 1.25
Lateral acceleration in curves alat (m/s2) – 1.4–2.8 / 1.1–2.2 2.1 / 1.5
Reaction to green (mean / SD) (s) – −0.10–0.80 / 0.35–1.15 0.36 / 0.84
Distances
Time gap when following T (s) – 0.20–0.55 / 0.30–0.80 0.33 / 0.39
Margin to parallel vehicles m∥ (m) – 0.08–0.26 / 0.18–0.36 0.12 / 0.22
Margin to crossing vehicles at rest m× (m) – 0.18–0.44 / 0.28–0.54 0.32 / 0.42
and its increase with speed mv (s) – 0.005–0.075 0.04
Crossing lag, riders (through / left) (s) – 0.40–1.80 / 0.02–0.60 1.03 / 0.25
Crossing lag, cars and HV turning left (s) – 0.2–2.2 2.07
Decision
Horizon H (s) – 3.2–5.4 4.1
Comfortable braking expected of others bc (m/s2) – 1.4–3.2 2.65
Braking accepted, car among opposing lanes (m/s2) – 2.0–5.5 3.0
Value of free path ahead κ – 0.30–1.00 0.77
Cost of changing the displacement cq – 0.70–2.20 1.78
Gain needed to change it δq (m) – 0.25–0.95 0.50
stayed above 4,500 per hour throughout (Section S4). Junction-collision checks did not help either
(Section S9).
Planar particle model. The second benchmark is the self-driven particle model of Kanagaraj and
Treiber [8], proposed for mixed traffic without lane discipline. Each vehicle responds to its strongest
longitudinal interaction through an adaptive-cruise-control car-following law and steers sideways under
a repulsion that decays with lateral clearance. It covers traffic moving in one direction, so we added
what a junction needs: our hour-1 reference paths as longitudinal axes, a weak pull toward them, the
signals, and, for crossing streams, our own Eq. (1) with the coefficients of Table 2. The comparison
thus mainly concerns how vehicles move, not who goes first; the additions are ours, not those of the
original authors. The published model has no hard non-overlap constraint, and we kept it that way:
with such a constraint, 13 of 14 parameter sets tested on one hour-1 clip locked the junction at the
observed demand. Thirty-seven parameters were tuned on hour 1 (seed 101) against the same objective
in 1,000 clip runs (Section S4).
Search effort. The budgets differ (our model: ≈2,000 global-search runs and 34 evaluations), and
only our model went through structural inspection rounds. No objective penalizes body overlaps. The
benchmarks show what these models reached under the stated effort, not the best they could reach.
6.5. Fit to the calibration hour (hour 1)
Table 4 (left half) evaluates in-sample fit on hour 1 across seeds 101–104. The model meets all
31 criteria on every seed across both screening (101–104; pooled J31 = 0.196, worst 83.1%; per-seed
J31 = 0.211± 0.006, range 0.206–0.217) and fresh confirmation (201–204; pooled J31 = 0.214, worst
84.0%; per-seed J31 = 0.232± 0.012, range 0.215–0.242). Extra stops relative to the video (76.3% vs.
81.4% never-stop) last under 1 s.
Three residual mismatches remain. First, even-chances lead is modestly high (0.88 s vs. 0.69 s).
Second, 26% of left turners pass within 1 s of an opposing vehicle (video 20%). Third, 85th-percentile
jerk is 20.8% below video (1.02 vs. 1.29 m/s3), while median yielding braking is slightly lower (0.84
vs. 0.97 m/s2) yet the tail of sharp yielding braking (>3 m/s2, tracked outside Table 4) is 2.8× higher
(9.4% across seeds 101–104, 8.9% on seed 101, vs. 3.3% in video) alongside elevated yielding stops
(2.4% vs. 0.7%). Position noise of 5 cm added to the model trajectories would close the jerk gap but
raise the braking tail further (Section S11), so the firmer braking and extra stops remain a behavioral
gap. Refitting Eq. (1) on the model trajectories (Table 2, last column) reproduces the arrival-lead and
turning-car slopes but shifts β0 toward through priority and attenuates the opposing-car, slow-speed,
and group terms (Section S5), a real interaction-rule gap.
12

## Page 13

Baselines. SUMOcal meets 26/31 criteria on hour 1 and SUMOext 27/31 (fresh seeds: 26/31). The
wider search removes most teleports but not the failure modes: with SUMOext, 91% of left turners still
pass within 1 s of an opposing vehicle (video 20%), the median gap they pass through is 75% shorter
than observed, cars and heavy vehicles turn left in 17% less time, the SE flow is 5.7% low, and bodies
overlap in 4,531 pairs per hour. The planar model meets 21/31 (fresh seeds: 21/31) without locks and
holds all four flows within 1%, but 64% of its left turners pass within 1 s of an opposing vehicle, through
gaps half as long as observed; vehicles that yield brake 35% harder, twice as many through vehicles as
observed fill the middle of the box, and bodies overlap in 1,141 pairs per hour.
Table 4: The model and SUMOcal (1.27.1, SL2015) against video (4 seeds/clip: 101–104). Hour 2 was excluded from the
model and SUMOcal tuning but is not strictly blind (Section 6.6). Italic entries miss the criterion before rounding. Four
rows without criteria are informational. Video flows are those of the benchmark code and differ from Table 1 by at most
0.2%. †Seven interaction, yielding, and gap criteria. ‡Thirteen criteria added after earlier visual inspection of hour 1,
before running the model on hour 2. Crossings: intersecting left-turn/opposing-through pairs within 6 s; middle: vehicles
within 12 m of box center (5–60 s of green, MAE as % of mean); advance: distance 1–20 s past stop line (mean relative
error); within 1 s: time separation < 1 s; the model enforces non-overlap at each 0.1 s step (see Section 6.6 for the 5 Hz
capsule audit caveat).
Hour 1 (calibration) Hour 2 (non-blind test)
Measure Video Model SUMOcal Video Model SUMOcal Criterion
Entering flow, NE (veh/h) 4,193 4,188 4,001 4,834 4,817 4,302 ±5%
Entering flow, SW (veh/h) 3,766 3,768 3,582 4,493 4,474 4,203 ±5%
Entering flow, NW (veh/h) 2,580 2,574 2,496 3,075 3,051 2,890 ±5%
Entering flow, SE (veh/h) 2,015 2,013 1,901 2,350 2,336 2,124 ±5%
Median time, LVL, through (s) 7.4 6.9 7.2 8.2 7.2 7.3
Median time, LVL, left (s) 13.5 13.1 14.3 14.7 14.9 15.2
Mean error of the medians of 7 movements (%) 4 11 6 12 ≤15%
of their mean times (%) 6 13 11 18 ≤15%
of their 85th percentiles (%) 5 16 9 20 ≤25%
Left turner first (% of crossings)† 45 43 46 46 43 46 ±5 points
Lead for even chances (s)† 0.69 0.88 0.90 0.62 0.87 0.92 ±0.3 s
Yielding braking, median (m/s2)† 0.97 0.84 1.13 0.98 0.90 0.89 ±25%
of these, stopped (%)† 0.7 2.4 0.0 0.8 2.6 0.0 ±5 points
speed at the crossing point, med. (m/s)† 5.9 6.5 6.6 5.4 6.2 6.5 ±25%
Left turners standing for≥ 1 s (%) 19 16 19 23 24 33 ±10 points
Vehicles in the box (veh.) 29.9 28.7 26.7 38.5 34.8 30.9 ±15%
Entering in 10 s of green, LVL (veh.) 38.4 39.4 33.9 43.2 42.8 35.3 ±15%
NW (veh.) 33.7 32.3 29.1 32.5 31.3 28.9 ±15%
SE (veh.) 32.1 34.1 34.7 33.1 34.5 35.3 ±15%
Left turners within 1 s of opposing (%)† 20 26 91 22 25 94 ±10 points
Pairs of overlapping bodies per hour – 0 4,849 – 0 6,140
Vehicles removed or teleported per hour – 0.0 26.2 – 0.0 23.5
Mean time of left turns, LVL (s)‡ 15.5 14.3 15.1 16.9 16.1 17.0 ±10%
NW (s)‡ 10.3 10.0 10.3 11.2 9.9 10.4 ±10%
SE (s)‡ 9.5 9.6 9.6 9.5 9.2 9.7 ±10%
Left turners in the middle, MAE (%)‡ 15 23 14 21 ≤25%
through vehicles, MAE (%)‡ 24 22 25 36 ≤35%
Advance of the left turners, MRE (%)‡ 3.2 9.5 2.2 10.2 ≤10%
Left turners that never stop (%)‡ 81.4 76.3 77.0 76.7 67.3 63.6 ±8 points
Gap that left turners pass through, med. (s)†‡ 4.5 4.0 1.1 4.4 4.1 1.0 ±20%
Left before the line at end of green, MAE/arm (veh.)‡ 1.5 1.4 1.3 1.2 ≤3 veh.
Jerk, 85th percentile (m/s3)‡ 1.29 1.02 1.32 1.33 1.07 1.33 ±25%
Cars and HV, LVL: mean time of left turns (s)‡ 18.9 17.2 15.2 21.7 19.4 16.4 ±15%
of through movements (s)‡ 9.2 9.5 7.6 10.8 10.4 7.6 ±15%
Cars and HV still in box at NW green (veh.)‡ 2.1 2.7 2.5 5.0 5.0 4.6 ±1.5 veh.
Criteria met 31 of 31 26 of 31 29 of 31 16 of 31
6.6. Temporal transfer to hour 2 (non-blind), rule transfer, and collision audit
Applying locked parameters unchanged to hour 2 (18% more traffic; 3,688 veh/h per arm) with
hour-1 reference paths tests temporal transfer under tolerances stricter than FHWA guidelines [31]
(flows and left-turn means tightened below 15%, plus box-interior and interaction checks). Eighteen
criteria were fixed before inspecting hour-2 outcomes; the 13 criteria marked ‡ in Table 4 were added
after earlier visual review of hour 1, prior to running the model on hour 2.
Non-blindness and diagnostic power. Hour 2 is not a blind test: during earlier model development,
it was used in two sublane prototype runs and four planar iterations, where 23 criteria passed and
13

## Page 14

Table 5: The model and the baselines against the 31 criteria, tuned on hour 1 and run unchanged on hour 2. J31 is pooled
over the seeds, without the 3 of 16 hour-2 runs of the planar model that locked; overlapping body pairs and removed or
teleported vehicles (rem.) are per hour; –: not run.
Hour 1, seeds 101–104 Hour 1, seeds 201–204 Hour 2, seeds 101–104
Tuned Met J31 Overlaps Rem. Met J31 Met J31 Overlaps Rem.
Our model 46 31 0.20 0 0.0 31 0.21 29 0.27 0 0.0
SUMOcal (32 evaluations) 41 26 1.05 4,849 26.2 – – 16 1.68 6,140 23.5
SUMOext (96 evaluations) 41 27 1.01 4,531 5.3 26 1.05 19 1.57 5,622 2.9
Planar particle model [8] 37 21 1.28 1,141 0.0 21 1.26 21 1.35 1,935 0.0
motivated three fixes (deadlock code bugs, stuck left-turning cars verified on hour 1, and initial-queue
over-insertion of up to 28%, affecting SUMO equally). Two later minor hour-1 refinements were kept
though hour 2 had already met 28 criteria. Moreover, hour 2 closely resembles hour 1 aside from
demand inputs: evaluated on the same 27 non-flow criteria (Table S7), forecasting hour-1 observed
values directly passes 25/27 (mean error/limit 0.51; all 31: 25/31, 0.83), compared with the model at
25/27 (mean error/limit 0.47; all 31: 29/31, 0.43) and SUMOcal at 16/27 (mean error/limit 1.15; all
31: 16/31, 1.21).
Model performance. The model meets 29/31 criteria on every seed (pooledJ31 = 0.268, worst 1.18×
tolerance; per-seed J31 = 0.294± 0.044, range 0.252–0.332), whereas SUMOcal drops to 16/31 (seed
range 15–19; Table 4), SUMOext to 19/31, missing all four arm flows by up to 10.6%, and the planar
model stays at 21/31 but locks in 3 of 16 runs, which its scores leave out (Table 5). All baselines thus
stay below the 25 criteria met by simply repeating hour 1. Fig. 4 illustrates hour-2 behavior: the model
reproduces the timing of left turners entering the central box (a) and their advance past the stop line
(b), matches both traversal-time distributions (c), and tracks the empirical crossing-order curve (d),
whereas SUMOcal underfills the box and shifts left-turn arrivals. The model holds all four arm flows
within 0.8% (SUMOcal misses all four, up to 11.0% short) and in the pooled 4-seed summary narrowly
misses only two margins: NW left-turn mean time (11.3% vs.±10%) and never-stop left turners (67.3%
vs. 76.7%±8 points; seed 102 misses NW and SE left-turn mean times instead). Ranking is invariant
to tolerance scaling: halving all limits gives 21 vs. 9 passed; widening by 25% gives 31 vs. 22. Errors
cycle by cycle are listed in Section S7: the model is closer on box occupancy and leftovers, SUMOcal
on mean through time and left turners in the box.
1
02 03 04 05 06 0T
ime after onset of green (s)0
2
4
6
8
1
01
2Left turners within 12 m of center(
a) Left turners in the middle of the box2
.55 .07 .51 0.01 2.51 5.01 7.52 0.0T
ime after crossing the stop line (s)1
02
03
04
0Distance from stop line (m)(
b) Advance of left turners0
5 1 01 52 02 53 03 5T
raversal time on LVL (s)0
.00
.20
.40
.60
.81
.0Cumulative share(
c) Traversal times: left (orange) and through (blue)L
eft (video)T
hrough (video)−
3− 2− 10 1 2 3 L
ead of left turner (s)0
2
04
06
08
01
00Left turner goes first (%)
(
d) Who goes first, by lead
Video
This model
SUMO 1.27.1
Left (model)
Through (model)
Left (SUMO)
Through (SUMO)
Video
Model
SUMO
Figure 4: The model and SUMOcal (1.27.1) versus video in hour 2. (a) LVL left turners within 12 m of box center by time
after green onset. (b) Left-turn advance past the stop line. (c) Cumulative traversal-time distributions on LVL (orange:
left turn; blue: through). (d) Share of encounters where the left turner passes first, by arrival-time lead.
Standalone rule transfer. Evaluating Eq. (1) directly on observed trajectories tests the empirical
crossing rule independently of the model. With hour-1 coefficients unchanged, Eq. (1) predicts 93.4%
14

## Page 15

of hour-2’s 18,952 LVL encounters, matching an in-sample hour-2 refit (93.45%) with calibration slope
0.98 (pair-level SE 0.02) and intercept 0.08 (SE 0.03). On the hardest encounters—leads within 1 s
of the 0.62 s even-chances threshold (40.4% of pairs)—it reaches 85.1% (vs. right of way 59.7%), and
85.5% on the 2,311 adjacent pairs directly flanking each left turner. Transfer holds on hour-2 U-turns
(92.9%, n = 843; hour-1 HDT transfer is 95.3% in Table 2). Cycle-clustered Wald tests show no
statistically significant shift in the core arrival-lead slope βt (3.36 vs. 3.33, z =−0.15, p = 0.88) or
class/turning-slow terms (p = 0.39–0.45); without equivalence bounds or multiplicity adjustment, these
null tests rule out large shifts rather than proving exact invariance. The intercept (β0:−2.40 vs.−1.78,
z = 2.30,p = 0.021) and group terms (p = 0.044) shift modestly, while the opposing-slow term declines
substantially (γs: 2.76 vs. 0.91, z =−3.17, p = 0.002) under the 18% denser hour-2 stream.
Integrity and zero-contact audit. Pooling all 40 nominal model runs (24 hour-1, 16 hour-2), zero
runs locked, no vehicles were removed, and the longest box standstill was 42 s. Six more runs with 25%
more vehicles than observed (hour 1, seeds 101 and 102) had 0 locks and removed 0 vehicles (longest
stand 45.3 s). The contact safeguard (Section 5.2.2) shortened only 0.0016% of moves. Loops of waiting
vehicles were opened (Section 5.3.3) 5 times per hour in hour 1 and 7 times in hour 2. An independent
checker inspecting all vehicle capsules across seven saved runs (one per clip, sampled at 5 Hz) detected
zero contacts in 310 million pairs (minimum clearance 0.69 mm); because checks ran at 5 Hz on a 7-run
subset rather than swept volumes at every 0.1 s step, ultra-brief intra-step grazes cannot be excluded
by this audit alone.
7. Experiment
7.1. Design
One-factor-at-a-time ablations disable one behavioral element of the model while holding all other
parameters fixed: strict priority enforces legal right of way for opposing through traffic (and disables
the car/HV-in-lanes override (iii) of Section 5.3.1); no weaving locks every vehicle onto its reference
path; no group zeroes βg and γg in Eq. (1); no keeping clear removes the end-of-horizon anti-blocking
rule (Section 5.2.1); no clearing first disables leftover precedence at signal changes; and independent
draws removes burst correlation in Eq. (1).
All experiments run natively on the model. Main ablations evaluate the three hour-1 clips (Ta-
ble 6) and four hour-2 clips (Table S7 lists 4-seed lock counts and seed-101 fit scores for the four
non-weaving ablations; strict priority also appears in Table 7) with four seeds/clip (12 and 16 runs per
variant) using common random numbers (matched arrivals, signals, and per-vehicle hashes). Run-level
paired differences with 95% t-intervals appear in Table 6 (primary outcome: LVL left-turn standing
time <0.5 m/s per vehicle; secondary intervals are exploratory and unadjusted for multiplicity). To
avoid pseudo-replication across seeds, the headline strict-priority contrast uses the seven clip means
as statistical units (Table 7). A run terminates as locked if >60 vehicles stand in the box for 40 s;
vehicles motionless for 120 s are removed beforehand as a deadlock failsafe (Section 5.3.3) and tallied in
Rem. Locked runs are counted separately and omitted from paired means, so surviving-run contrasts
conservatively understate disruption.
Four supplementary series probe sensitivity on hour 1 (two seeds/clip unless noted): (i) shifting the
intercept β0 of left- and U-turns (plus β0 = 0 in hour 2); (ii) sweeping the horizon H from 4.1 down
to 2.0 s under both rules; (iii) scaling LVL left-turn demand by 1.5, 2, and 2.5 under both rules; and
(iv) perturbing 40 of the 46 calibrated parameters by up to±10% in 12 random sets (one seed/clip;
Table S5), alongside update-order and time-step checks (Table S6).
7.2. Order of arrival or right of way
Crossing order governs both left-turn delay and total system efficiency (Tables 6 and 7). Under
strict priority, turning vehicles lacking a clear gap accumulate inside the box, often clearing only after
green ends. Averaged across the seven clip units, LVL left-turn standing rises from 1.0 to 10.5 s (video:
1.7 s; +9.6± 2.4 s) and median traversal time increases by +9.9± 2.3 s. Since the baseline already
stands less than the video, absolute differences rather than ratios should be read. Under strict priority,
1 of the 12 runs of hour 1 and 1 of the 16 runs of hour 2 lock, removing 10 and 28 vehicles in total
respectively. In run-level system metrics (Table 7), denser hour 2 shows leftovers at NW green jumping
+22.5± 6.2 veh and total four-arm entering flow dropping by 726± 644 veh/h (about 5.0% of the
15-pair matched model baseline of 14,496 veh/h; full 16-run Table 4 sum is 14,678 veh/h), versus a
smaller, non-significant flow change in hour 1 (−85± 103 veh/h).
15

## Page 16

Crucially, through traffic gains no net benefit: across the seven clips, median through time shifts by
only +0.14± 0.12 s while mean through time increases by +1.43± 0.64 s because stalled left turners
obstruct the box. Evaluated at the run level across all movements rather than per vehicle, strict priority
adds +16.2± 6.3 veh-h/h of network time in hour 1 (+12.5% vs. 130.2 veh-h/h matched baseline) and
+48.5± 18.1 veh-h/h in hour 2 (+31.7% vs. 152.8 veh-h/h matched baseline). Because the model’s
through vehicles run 0.5–1.0 s faster than observed (Table 4), direct yielding losses could be slightly
understated; still, the video indicates yielding costs just 1.3 s across 25% of through arrivals (0.3 s per
arrival). We do not draw causal safety conclusions from the two diagnostic rows (†) in Table 6: baseline
error in sharp yielding deceleration (9.4% vs. 3.3%, +6.1 points) exceeds the rule shift (+4.5 points),
and baseline error in<1 s crossings (+6.0 points) is comparable in magnitude to the shift (−6.7 points).
Strict priority with its own parameters. The contrasts above keep the parameters calibrated for
order of arrival, which may not suit strict priority. We therefore recalibrated 45 parameters for it on
hour 1 (300 clip runs; Section S7). The fit improves from 17 to 21/31 criteria (J31 from 2.89 to 2.20,
seeds 101–104; 21/31 and 2.19 on fresh seeds), but order of arrival reaches 31/31 and 0.20. Left turners
still stand for 4.2 s, against 8.1 s without recalibration (same seeds) and 0.8 s under order of arrival,
and go first in 34% of the crossings (video 45%). On hour 2 it meets 17/31 (J31 = 2.80), none of 16 runs
lock, and left turners stand for 6.9 s. Tuning thus removes about half of the added hour-1 standing,
not the mismatch; locks at the observed demand are too rare in either case to compare. The sensitivity
series below keep the original parameters.
Table 6: One-factor-at-a-time hour-1 ablations versus the model (paired run-level mean ± 95% CI half-width; bold
intervals exclude zero). Video and Model columns reproduce 12-run Table 4 benchmarks for reference; for strict priority,
the model’s 11-pair matched standing baseline is 0.79 s (giving 0.79 + 7.62 = 8.41 s; Table S6).
Strict No No No keeping No clearing Independent
Outcome Video Model priority weaving group clear first draws
Standing / left turn, LVL (s) 1.6 0.8 +7.62± 1.14 +2.9∗ +0.21± 0.14 +0.12± 0.09 +0.08± 0.10 +0.21± 0.14
Median time, LVL left (s) 13.5 13.1 +7.96± 1.01 – +0.36± 0.22 +0.02± 0.24 +0.33± 0.21 +0.51± 0.36
85th percentile (s) 21.6 19.9 +20.7± 1.9 – +0.82± 0.79 +0.38± 0.57 −0.09± 0.55 +0.28± 0.53
Median time, LVL through (s) 7.4 6.9 +0.08± 0.07 – +0.09± 0.04 0.00± 0.05 0.00± 0.05 +0.04± 0.05
85th percentile (s) 9.8 9.5 +1.0± 0.6 – +0.24± 0.15 −0.01± 0.13 +0.13± 0.16 +0.18± 0.16
mean (s) 8.0 7.7 +1.13± 0.43 – +0.16± 0.10 0.00± 0.12 +0.07± 0.09 +0.13± 0.11
Entering box (veh/h) 12,555 12,529 −85± 103 – −1± 7 −2± 12 0± 10 −3± 7
Network time (veh-h/h) – 130.2 +16.2± 6.3 – +0.9± 1.0 0.0± 0.9 −0.1± 0.8 +0.6± 0.9
Left in box at NW green (veh.) 14.6 14.5 +15.0± 2.5 – +0.4± 1.1 −0.4± 0.6 +0.2± 0.9 +0.3± 1.0
Yielding > 3 m/s2 (%)† 3.3 9.4 +4.5± 2.0 – +0.4± 1.4 −0.3± 1.6 −0.6± 1.3 −0.3± 1.0
Within 1 s of opposing (%)† 20.2 26.2 −6.7± 1.8 – +0.3± 1.6 −0.2± 1.9 0.0± 1.5 +1.2± 2.2
Non-locked paired runs (n) – 12 11 5 12 12 12 12
Runs that locked (of 12) – 0 1 7 0 0 0 0
∗Five surviving matched pairs vs. the model baseline 0.81 s (paired difference +2.86± 0.89 s; surviving mean and fit in
Section 7.5 and Table S7); unbolded due to heavy survivorship censoring (7/12 locks). †Diagnostic only (unbolded; not
claimed as causal safety effects; Section 7.2). The model entering-box value (12,529) is the 11-pair matched baseline
(12-run Table 4 sum: 12,543). Video network time is unobserved upstream of the camera frame. Secondary run-level
intervals are unadjusted for multiplicity; clip-level headline contrasts appear in Table 7.
Table 7: Strict-priority minus arrival-order (model) contrasts across hour 1, hour 2, and the 7-clip headline unit (± 95%
CI half-width). Only non-locked pairs enter differences (two clip means in the combined row each drop one locked run);
Rem. counts vehicles removed after 120 s motionless before termination.
Scope (unit) Pairs (locks) Rem. ∆Standing (s) ∆Med. left (s) ∆Med. thr. (s) ∆Mean thr. (s)
Hour 1 (run, df=10) 11/12 (1) 10 +7.62± 1.14 +7.96± 1.01 +0.08± 0.07 +1.13± 0.43
Hour 2 (run, df=14) 15/16 (1) 28 +10.88± 1.60 +11.25± 1.50 +0.19± 0.13 +1.69± 0.57
Combined (clip, df=6) 7/7 clips (2) 38 +9.56± 2.42 +9.90± 2.29 +0.14± 0.12 +1.43± 0.64
Run-level system-wide metrics (all movements, df=10 hour 1 and df=14 hour 2) are reported in Section 7.2 (network
time, box leftovers, and four-arm entering flow).
7.3. Priority strength and horizon sensitivity
Shifting the intercept β0 (baseline−2.40; a positive ∆β0 favors left turners) trades delay smoothly
between the streams (Fig. 5a–c; Table S11): left-turn standing rises from 0.4 s atβ0 = 0 to 0.8 s in the
model and 7.8 s under strict priority, while median through time shifts by only 0.21 s between the two
ends. The fit is best in-sample at the calibrated value, although removing the constant (β0 = 0) still
meets 27/31 criteria in hour 1 and 26/31 in hour 2.
Shortening the prediction horizon H, which lets left turners accept shorter gaps but also shortens
collision look-ahead, does not rescue strict priority: at every horizon from 4.1 to 2.0 s it leaves more
16

## Page 17

standing than the order of arrival run at the same horizon, and below 4.1 s it also locks more runs (1/6
rising to 5/6; none at 4.1 s) (Section S10).
0
.40 .60 .81 .01 .21 .41 .6M
easured lead for even chances (s)7
.51
0.01
2.51
5.01
7.52
0.0Median traversal time (s)
(
a) Median traversal timesS
trict priority
0
.20 .40 .60 .81 .01 .21 .41 .6M
easured lead for even chances (s)0
2
4
6
8
Standing per left turner (s)
(
b) Standing time of left turnersS
trict priority
0
.20 .40 .60 .81 .01 .21 .41 .6M
easured lead for even chances (s)1
52
02
5Vehicles left in the box
(
c) Left in the box when NW gets green
1
0001 5002 0002 5003 0003 5004 000L
eft turners arriving, LVL (veh/h)1
0001
5002
0002
5003
0003
500Left turners served (veh/h)(
d) Capacity under scaled left-turn demandA
ll servedA
rrival lockedS
trict locked
Left turn (model)
Through (model) Calibrated model
Video
Order of arrival
Strict priority
Figure 5: Effect of opposing-stream priority (hour 1; larger dot: calibrated model; squares: strict priority; dashed
lines/vertical bar: video). (a) Median traversal times. (b) Left-turn standing time. (c) LVL vehicles left in the box at NW
green. (d) LVL left turners served per hour under scaled left-turn demand (dots: arrival order; squares: strict priority;
crosses: locked runs; grey line: all served).
7.4. Capacity of the left turn
With the observed hour-1 mix (0.44 PCU/veh), HCM default passenger-car headways predict
953 left turners/h on LVL (419 PCU/h), capturing 73% of observed hour-1 throughput (1,298 veh/h,
571 PCU/h; observed is 1.36× HCM). Recomputed from hour 2’s denser opposing flows (Section 3.3),
HCM captures 52% of hour-2 throughput (1.91× HCM in PCU/h). Because baseline demand is not
continuously saturated, observed throughput represents a lower bound on true capacity. At baseline
demand both rules serve nearly all arrivals, but cross at different times (Table S9, seed 101; video sum
561 PCU/h sits 10 PCU/h below Section 3.3 because a few tracks end before 31 m): after green ends,
strict priority clears 28% of left-turn PCUs (164 PCU/h, over 1.5× the 104 PCU/h HCM end-of-green
allowance), versus 13% under arrival order (74 PCU/h) and 12% in the video (67 PCU/h); even under
strict priority, 63 PCU/h (10.8%) still cross during HCM’s queue-discharge window gq.
Under scaled LVL left-turn demand (1.5–2.5×, 2 seeds/clip; Fig. 5d, Table S8), arrival order locks
in 3/18 runs (1/6 at 1.5×, 0/6 at 2×, 2/6 at 2.5×), serving up to 3,190 veh/h. NW entries fall by up to
40.1% (in a run serving 3,071 veh/h, against a 2,757 veh/h seed-102 clip baseline; strict priority drops
NW by 65.8% in its lone 2.5× survivor). Strict priority locks in 12/18 runs (1/6 at 1.5×, 6/6 at 2×, 5/6
at 2.5×). Across the four surviving pairs at 1.5×, strict priority serves 5.5% fewer left turners (range
−1.9% to−13.9%); at 2× no pair survives; and the single surviving pair at 2.5× (−43.5%) drives the
larger unweighted 5-pair mean drop (13.1%; volume-weighted pooled: 16.5%).
7.5. Weaving and secondary mechanisms
At baseline hour-1 demand, weaving is essential for feasibility: locking vehicles onto their reference
paths locks 7 of 12 runs (clustered by seed: three each on 101 and 103, one on 104, zero on 102), while
surviving runs stand 3.67 s (range 2.41–4.45 s; 13/31 criteria, Table S7; matched 5-pair difference +2.86
± 0.89 s vs. 0.81 s model baseline). Hour-2 no-weaving was omitted given this baseline collapse. By
contrast, disabling group terms, keeping clear, clearing first, or burst correlation produces zero locks
across all hour-1 (12/variant) and hour-2 (16/variant) runs, preserving the model’s hour-2 seed-101
score at 29/31 (error/limit 0.44–0.46, 16-run mean standing 1.15–1.50 s; Table S7). In absolute terms
their hour-1 standing shifts are small (≤0.21 s vs. +7.62 s for strict priority), though relative to the
model’s brief 0.8 s baseline +0.21 s represents roughly 26%.
17

## Page 18

7.6. Robustness and numerical checks
Across all 12 simultaneous±10% parameter perturbations (1 seed/clip, confounding minor Monte
Carlo variation with parameter sensitivity; Table S5), strict priority adds 6.2–9.3 s to left-turn standing
and 6.6–8.9 s to median left-turn time, while shifting through medians by only−0.09 to 0.14 s. Arrival-
order runs meet 27–31/31 criteria with zero locks (strict priority: 1 lock).
Reversing the update order of vehicles or halving the movement step to 0.05 s leaves the headline
effect intact (Table S6): arrival order does not lock, and left-turn standing changes by at most about
0.15 s on average.
8. Discussion
Why arrival order emerges. Inside this dense mixed-traffic box, crossing order follows predicted
arrival lead rather than legal priority. Because cross-cycle pairs reproduce much of the same ordering,
the decisive signature is who yields: whichever vehicle arrives second slows early and clears the conflict
zone. While cross-cycle pairing detects no statistically significant direct privilege beyond stream-level
expectations, a check run inside the simulator (Section S5) indicates such pairing absorbs roughly 67%
of any rule-level shift (4-seed pooled; 70% on seed 101)—so the null result rules out a large jump
comparable to strict priority, not moderate internalized deference insideβ0. Building on prior evidence
of yielding by priority holders [2, 3, 4, 21, 22] and arrival precedence [5, 26], these trajectories quantify
how strongly arrival order dominates dense signalized motorcycle streams.
Micro-level groups versus bursts. Contrary to descriptions of left-turning motorcycles forcing entry
through tight follower platoons [2], an immediate preceding left turner shifts effective lead by only 0.5 s,
anddisablingexplicitgrouptermsaltershour-1standingfarlessthanruleorweavingchanges(matching
in magnitude the 12-pair 0.05 s step and update-order shifts; Section 7.6). Residual clustering instead
appears in short multi-second bursts, pointing toward joint rider decisions, shared platoon speed waves,
or correlated local cues rather than pairwise following rules.
What aggregate validation misses. Entering flows often fail to expose invalid yielding assumptions:
even after 96 evaluations, SUMO carries most traffic only by ignoring right of way 96% of the time
and letting bodies overlap. The planar particle model, given our own order rule, holds all four flows
in both hours, yet passes far too close, overlaps, and sometimes locks. In this comparison, lane-free
motion and the right order are thus not enough; how early vehicles slow at the crossing matters as well.
Box-interior observables (occupancy profiles, crossing gaps, close passes, and body overlaps) separate
behavioral mechanisms far more cleanly. Early prototypes of our own model likewise passed aggregate
metrics while looking implausible beside the video, so visual inspection before tuning is valuable.
Implications for practice. Using passenger-car headways, HCM capacity procedures lie far below
observedleft-turnthroughput(Section7.4)becausemotorcyclesdischargesidebysideandstartcrossing
during opposing queue discharge; motorcycle-calibrated non-strict analytical models remain to be tested
on this dataset. For sites of this class, enforcing strict priority without adding a protected phase risks
severe box-blocking delays and more frequent gridlock with negligible median benefit—and higher mean
delay (+1.1 to +1.7 s)—for through traffic, alongside +12.5% to +31.7% higher total all-movement
network time (note that enforcement which physically holds turning vehicles behind the stop line could
avoidboxblockingandalterthethrough-trafficpenalty). However, protected-phasewarrantsinpractice
also depend on safety outcomes, clearance intervals, and channelization, all of which lie outside this
delay-based evaluation.
Limitations. Four groups of constraints bound interpretation:
• Scope and independence: Data cover one skewed intersection and two similar early-afternoon
hours; hour 2 is non-blind and closely resembles hour 1 (Section 6.6). Peak-hour (15:30–17:30),
weather, pedestrian, protected-phase, and multi-site transfer remain untested.
• Measurement: Trajectories originate from a single oblique camera without controller logs. While
the 10-min manual audit confirms accurate line counts and classification (0.48% WMAPE, GEH
0.12–0.62, 99.88% class accuracy) and 98.8% correct entry–exit links (Section 3.2), positional
projection error, and video localization noise remain unaudited. Systematic stream-dependent
projection bias could shift even-chances lead, while the 1.1 s quadratic smoother (applied identi-
cally to video and simulation) attenuates instantaneous peak braking.
• Identification and baselines: Arrival lead uses ex-post paths and crossing points; cross-cycle pair-
ing attenuates rule shifts (as noted above); and only one planar model was benchmarked, with our
18

## Page 19

own extension to crossing streams, while social-force and velocity-obstacle models and motorcycle-
calibrated analytical capacity models were not.
• Model and counterfactual fidelity: The model uses 93 hand-set constants and observed hour-1
paths (the synthetic U-turn formulas in supplementary Section S1 remain untested). Residual
biases include faster through traffic (6.9 vs. 7.4 s hour 1; 7.2 vs. 8.2 s hour 2), elevated close passes
(+6.0 points), firmer sharp yielding braking (9.4% vs. 3.3%), 20.8% lower 85th-percentile jerk,
modestly longer even-chances lead, missed hour-2 never-stop share (−9.4 points), 11.3% faster
NW left turns in hour 2, and less left-turn standing than observed (1.0 vs. 1.7 s over the seven
clips). Locked runs and 120 s removals censor extreme delays under strict priority, no weaving,
and tight H-sweeps; 0.05 s stepping shifts baseline standing by +0.15 s and median left turn
by +0.39 s; and strict priority omits higher-level driver adaptation beyond the coupled H-sweep
(controlled against arrival order in Table S11).
9. Conclusions
This study examines how conflicts resolve across the shared box of a motorcycle-dominated signal-
ized intersection in Hanoi and what assuming legal right of way costs a microsimulation. Answering
RQ1, predicted arrival-time lead, much more than strict priority or opposing-gap acceptance, gov-
erns crossing order in over nine of ten encounters, transferring cleanly to the next hour, the crossing
road, and U-turns with a stable arrival-lead slope. Yielding through vehicles slow early and gently,
rarely stop, and lose roughly a second, while through vehicles keep a head start of about 0.69 s; cross-
cycle comparisons rule out a large per-encounter privilege but, because pairing attenuates rule shifts
(Section S5), not a moderate one.
Answering RQ2, embedding this rule inside a collision-free, lane-free planar microsimulation repro-
duces flows, traversal times, box occupancy, and interactions across both hours without body overlaps
or removals, whereas the best calibrated SUMO 1.27.1 (SL2015) meets 19 of the 31 criteria on hour 2,
fails key gap and flow checks, and in the tested configurations cannot simultaneously achieve zero over-
lap, zero collision, and active weaving at this demand; a published planar particle model with our order
rule meets 21, with overlaps and lock-ups. Answering RQ3, paired counterfactuals that change only
the rule show that enforcing strict priority adds 9.6 s to left-turn standing per vehicle (from 1.0 to
10.5 s; video 1.7 s) and triggers much more frequent gridlock under heavier demand—persisting even
when the gap horizon H is shortened—without benefiting through traffic. Recalibrating the simulator
for strict priority removes about half of the added hour-1 standing but still meets only 21 of 31 criteria.
Among secondary mechanisms, only weaving is essential for conflict-free operation.
Priority next steps are measuring the positional error of the trajectories, executing a blind test on
the unprocessed 15:30–17:30 peak recording, validating transferability on additional intersections using
synthetic paths, and benchmarking further planar models and non-strict capacity procedures.
CRediT authorship contribution statement
Manh-Khai Tran: Conceptualization, Methodology, Software, Validation, Formal analysis, Investigation, Visualiza-
tion, Writing – original draft. Huu-Tu Dang: Conceptualization, Supervision, Project administration, Writing – review
& editing. The-Phong Nguyen: Software, Investigation, Data curation, Writing – original draft. Tat-Thanh Dao:
Methodology, Software, Formal analysis, Investigation, Writing – original draft. Duy Nguyen: Methodology, Software,
Investigation, Writing – original draft.
Declaration of competing interest. The authors declare that they have no known competing financial interests or
personal relationships that could have appeared to influence the work reported in this paper.
Funding. This research did not receive any specific grant from funding agencies in the public, commercial, or not-for-profit
sectors.
Declaration of generative AI and AI-assisted technologies in the manuscript preparation process. During
the preparation of this work the authors used Claude (Anthropic) to write and test the code of the simulator and of the
analysis, to run the analyses, and to draft and edit text, and the review form of The AI Scientist (Sakana AI) to look
for weaknesses of a draft. The results were checked with separate programs (Sections 4.2 and 6.6) and against the video.
After using these tools, the authors reviewed and edited the content as needed and take full responsibility for the content
of the published article.
Data availability. The source code of the simulator, all its parameters with the way in which each was set, the reference
paths, the vehicles and signals of the two hours, the table of encounters behind Table 2, the outputs of the runs and the
scripts that produce the tables and figures are available from the corresponding author on reasonable request. The raw
video is not shared, to protect the privacy of road users. The supplementary material contains the completed checklist of
the STRESS guidelines for simulation studies [41].
19

## Page 20

References
[1] T.-C. Lee, J. W. Polak, M. G. H. Bell, New approach to modeling mixed traffic containing motorcycles in urban areas, Transp. Res.
Rec. 2140 (2009) 195–205. doi:10.3141/2140-22.
[2] V. A. Tuan, T. Shimizu, An analysis of the interactions between vehicle groups at intersections under mixed traffic flow conditions,
J. East. Asia Soc. Transp. Stud. 8 (2010) 1999–2017. doi:10.11175/easts.8.1999.
[3] Q.-W. Bai, Y.-H. Chen, Z.-W. Qu, P.-F. Tao, N.-B. Cao, Y. Shen, Nonstrict priority left-turning maneuvers with a permitted phase
at signalized intersections: Empirical study in China, J. Transp. Eng. Part A Syst. 143 (3) (2017) 04016009. doi:10.1061/JTEPBS.
0000015.
[4] Q. Bai, Y. Chen, Y. Bie, Y. Xing, H. Yan, Estimating permitted left-turn capacities with nonstrict priority crossing maneuvers, J.
Transp. Eng. Part A Syst. 147 (3) (2021) 04021003. doi:10.1061/JTEPBS.0000506.
[5] T. De Ceunynck, E. Polders, S. Daniels, E. Hermans, T. Brijs, G. Wets, Road safety differences between priority-controlled intersec-
tions and right-hand priority intersections: Behavioral analysis of vehicle–vehicle interactions, Transp. Res. Rec. 2365 (2013) 39–48.
doi:10.3141/2365-06.
[6] T. V. Mathew, C. R. Munigety, A. Bajpai, Strip-based approach for the simulation of mixed traffic conditions, J. Comput. Civ. Eng.
29 (5) (2015) 04014069. doi:10.1061/(ASCE)CP.1943-5487.0000378.
[7] P. A. Lopez, M. Behrisch, L. Bieker-Walz, J. Erdmann, Y.-P. Flötteröd, R. Hilbrich, et al., Microscopic traffic simulation using
SUMO, in: Proc. 21st Int. Conf. Intell. Transp. Syst. (ITSC), IEEE, 2018, pp. 2575–2582. doi:10.1109/ITSC.2018.8569938.
[8] V. Kanagaraj, M. Treiber, Self-driven particle model for mixed traffic and other disordered flows, Phys. A Stat. Mech. Appl. 509
(2018) 1–11. doi:10.1016/j.physa.2018.05.086.
[9] J. Sun, H. Liu, Z. Ma, Modelling and simulation of highly mixed traffic flow on two-lane two-way urban streets, Simul. Model. Pract.
Theory 95 (2019) 16–35. doi:10.1016/j.simpat.2019.04.005.
[10] M. Treiber, A. A. Chaudhari, The intelligent agent model: A fully two-dimensional microscopic traffic flow model, in: Lecture Notes
in Civil Engineering, Springer, 2024, pp. 319–326. doi:10.1007/978-981-99-7976-9_39.
[11] M. Papageorgiou, K.-S. Mountakis, I. Karafyllis, I. Papamichail, Y. Wang, Lane-free artificial-fluid concept for vehicular traffic, Proc.
IEEE 109 (2) (2021) 114–121. doi:10.1109/JPROC.2020.3042681.
[12] H.-T. Dang, B. Gaudou, N. Verstaevel, A literature review of dense crowd simulation, Simul. Model. Pract. Theory 134 (2024)
102955. doi:10.1016/j.simpat.2024.102955.
[13] Y. Luo, P. Cai, Y. Lee, D. Hsu, GAMMA: A general agent motion model for autonomous driving, IEEE Robot. Autom. Lett. 7 (2)
(2022) 3499–3506. doi:10.1109/LRA.2022.3144501.
[14] D. N. Huynh, M. Boltze, A. T. Vu, Modelling mixed traffic flow at signalized intersection using social force model, J. East. Asia Soc.
Transp. Stud. 10 (2013) 1734–1749. doi:10.11175/easts.10.1734.
[15] A. Saval, D. P. Minh, K. Chapuis, P. Tranouez, C. Caron, É. Daudé, et al., Dealing with mixed and non-normative traffic. An
agent-based simulation with the GAMA platform, PLoS ONE 18 (2023) e0281658. doi:10.1371/journal.pone.0281658.
[16] V. B. Nguyen, N. S. Nguyen, Q. T. Pham, V. M. Nguyen, M. T. Vu, Research on traffic organisation to prohibit left turn at signalised
intersections in Hanoi, J. Sci. Technol. Civ. Eng. 19 (2025) 1–17. doi:10.31814/stce.huce2025-19(2)-01.
[17] M. M. H. Chowdhury, T. Chakraborty, Calibration of SUMO microscopic simulation for heterogeneous traffic condition: The case of
the city of Khulna, Bangladesh, Transp. Eng. 18 (2024) 100281. doi:10.1016/j.treng.2024.100281.
[18] C. C. Minh, K. Sano, S. Matsumoto, Maneuvers of motorcycles in queues at signalized intersections, J. Adv. Transp. 46 (2012) 39–53.
doi:10.1002/atr.144.
[19] L.T.Trinh, K.Sano, A.Jayasinghe, T.V.Tran, Two-playergame-theory-basedanalysisofmotorcycledriver’sbehavioratasignalized
intersection, Asian Transp. Stud. 5 (2018) 272–291. doi:10.11175/eastsats.5.272.
[20] L. T. Trinh, K. Sano, K. Hatoyama, Modelling and simulating head-on conflict-solving behaviour of motorcycles under heterogeneous
traffic condition in developing countries, Transp. A Transp. Sci. 17 (4) (2021) 921–945. doi:10.1080/23249935.2020.1819911.
[21] R. M. Kimber, Gap-acceptance and empiricism in capacity prediction, Transp. Sci. 23 (2) (1989) 100–111. doi:10.1287/trsc.23.2.100.
[22] R. J. Troutbeck, S. Kako, Limited priority merge at unsignalized intersections, Transp. Res. Part A Policy Pract. 33 (3–4) (1999)
291–304. doi:10.1016/S0965-8564(98)00046-9.
[23] Q.-w. Bai, Z.-w. Qu, X.-m. Song, S. Xiong, N.-b. Cao, A method for determining the capacity of an exclusive left lane with a
permitted phase under nonstrict priority, Adv. Civ. Eng. 2019 (2019) 2357437. doi:10.1155/2019/2357437.
[24] D. Wang, G. Yang, Z. Tian, D. Wei, X. Mao, Effects of probabilistic priority on delay at permissive left-turn signalized intersections,
IEEE Trans. Intell. Transp. Syst. 25 (5) (2024) 3402–3419. doi:10.1109/TITS.2023.3329584.
[25] W. Brilon, N. Wu, Capacity at unsignalized intersections derived by conflict technique, Transp. Res. Rec. 1776 (1) (2001) 82–90.
doi:10.3141/1776-11.
[26] J. Zhao, V. L. Knoop, M. Wang, Microscopic traffic modeling inside intersections: Interactions between drivers, Transp. Sci. 57 (1)
(2023) 135–155. doi:10.1287/trsc.2022.1163.
[27] A. Mohammadi, G. Bianchi Piccinini, M. Dozza, How do cyclists interact with motorized vehicles at unsignalized intersections?
Modeling cyclists’ yielding behavior using naturalistic data, Accid. Anal. Prev. 190 (2023) 107156. doi:10.1016/j.aap.2023.107156.
[28] Y. C. Lee, J. Wang, Interpretable prediction of human drivers’ crossing order and pre-entry speed reduction in unprotected left-turn
interactions, arXiv:2612.11530 (2026).
[29] G. Lu, M. Liu, Y. Wang, H. Wan, D. Tian, Logit-based analysis of drivers’ crossing behavior at unsignalized intersections in China,
Hum. Factors 57 (7) (2015) 1101–1114. doi:10.1177/0018720815592097.
[30] K. Dresner, P. Stone, A multiagent approach to autonomous intersection management, J. Artif. Intell. Res. 31 (2008) 591–656.
doi:10.1613/jair.2502.
[31] R. Dowling, A. Skabardonis, J. Halkias, G. McHale, G. Zammit, Guidelines for calibration of microsimulation models: framework
and applications, Transp. Res. Rec. 1876 (2004) 1–9. doi:10.3141/1876-01.
[32] T. Vu, H. N. Thai, V. N. Pham, H. T. Vu, A. T. Luong, T. V. Luong, Counting mixed traffic volumes at motorcycle-dominated
intersections by using computer vision, Int. J. Intell. Transp. Syst. Res. 23 (1) (2025) 146–164. doi:10.1007/s13177-024-00442-z.
[33] T. Vu, N. V. Pham, AI-based estimation of vehicle dwell time at signalized intersections in motorcycle-dominated mixed traffic
environment: A case study in Hanoi, J. Sci. Technol. Civ. Eng. 20 (2026) 100–112. doi:10.31814/stce.huce2026-20(1)-07.
[34] G. Jocher, J. Qiu, M. Liu, S. Lyu, F. C. Akyon, M. E. Kalfaoglu, Ultralytics YOLO26: Unified real-time end-to-end vision models,
arXiv:2606.03748 (2026).
[35] N. Aharon, R. Orfaig, B.-Z. Bobrovsky, BoT-SORT: Robust associations multi-pedestrian tracking, arXiv:2206.14651 (2022).
[36] Transportation Research Board, Highway Capacity Manual: A Guide for Multimodal Mobility Analysis, 7th Edition, The National
Academies Press, Washington, DC, 2022.
[37] A. Laureshyn, Å. Svensson, C. Hydén, Evaluation of traffic safety, based on micro-level behavioural data: Theoretical framework
and first implementation, Accid. Anal. Prev. 42 (6) (2010) 1637–1646. doi:10.1016/j.aap.2010.03.021.
[38] M. Treiber, A. Hennecke, D. Helbing, Congested traffic states in empirical observations and microscopic simulations, Phys. Rev. E
62 (2000) 1805–1824. doi:10.1103/PhysRevE.62.1805.
[39] National Assembly of Vietnam, Law on road traffic order and safety (No. 36/2024/QH15), Official Gazette of the Socialist Republic
of Vietnam (2024).
[40] G. Sil, S. S. Mohapatra, P. P. Dey, S. Chandra, Merging process of U-turns at uncontrolled median openings under mixed traffic
conditions, Transport 33 (2018) 370–379. doi:10.3846/16484142.2016.1247295.
[41] T. Monks, C. S. M. Currie, B. S. Onggo, S. Robinson, M. Kunc, S. J. E. Taylor, Strengthening the reporting of empirical simulation
studies: Introducing the STRESS guidelines, J. Simul. 13 (2019) 55–67. doi:10.1080/17477778.2018.1442155.
20