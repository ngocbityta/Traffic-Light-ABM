# 3.3.2 U-turn maneuvers

*Path.* U-turners share the green with the left turners of their approach and the opposing through traffic. Each path runs straight past the stop line, around a semicircle centered 0.5 m beyond the median nose and straight into the exit leg (Figs. 2b and X). Motorcycles start next to the median. Cars start from the third sublane open to them, counted from the median side; on LVL, the BRT lane is open to motorcycles only. Heavy vehicles do not U-turn in the model; they turn left. The radius of the vehicle center is

$$
R = \tfrac{1}{2}\,\big(w_{\text{m}} + x_{\text{in}} + x_{\text{out}}\big),
\tag{6}
$$

where $w_{\text{m}}$ is the median width and $x_{\text{in}}$, $x_{\text{out}}$ are the distances of the center from the median on the approach and exit legs. Speed on the arc is limited as in Section 3.2.

![U-turn paths](fig_uturn.png)

**Fig. X.** U-turn paths on an arm with a BRT lane, drawn to scale: one path per exit option for motorcycles (solid) and cars (dashed). Bands show left turners of the same approach and opposing through traffic.

*Exit choice.* A U-turner keeps the exit sublane drawn when it is generated. A motorcycle draws sublane $e$ with probability

$$
P_i(e) = \frac{q^{\,e-e_{\min}}}{\sum_{e' \in \mathcal{E}_i} q^{\,e'-e_{\min}}},
\qquad e \in \mathcal{E}_i \subseteq \{e_{\min}, \dots, e_{\min}+3\},
\tag{7}
$$

where $\mathcal{E}_i$ holds the open exit sublanes, $e_{\min}$ is nearest the median and $q = 0.5$. This multinomial logit in distance [benakiva1985] favors short paths: with four options the shares are 53, 27, 13 and 7%. Cars draw uniformly from up to three central positions, away from the two innermost and two outermost sublanes.

*Gap acceptance.* Under Vietnamese law, a U-turning vehicle yields to oncoming traffic [law2024vn]. In the model, it also yields to left turners, right turners and committed vehicles (those that cannot stop) unless it can clear first. Against opposing through vehicles, it applies the logit model of Tuan and Shimizu [tuan2010], Eq. (5), to the smallest gap,

$$
T^{*}_{g,i} = \min_j \big(t_j - t_i\big) = t_{j^{*}} - t_i,
\tag{8}
$$

where $t_j$ is the arrival time of opposing vehicle $j$ at the conflict zone and $t_i$ the clearing time of the U-turner, computed conservatively with half its acceleration. Using left-turn coefficients for U-turns is an assumption. Following the same study [tuan2010], the expected waiting time adds the time for the current stream to pass to the time already waited:

$$
\text{EWT}_i = \min\!\left(\text{EWT}_{\max},\; t^{\text{wait}}_i + t_{j^{*}} + \frac{L^{\text{pl}}_{j^{*}}}{\max(v_{j^{*}},\, 2~\text{m/s})}\right),
\tag{9}
$$

where $t^{\text{wait}}_i$ is the time already waited and $L^{\text{pl}}_{j^*}$ the length of the platoon behind $j^*$ (followers within 4.0 m). The 2 m/s floor keeps the term finite for a standing platoon, and $\text{EWT}_{\max} = 40$ s is the largest value examined in [tuan2010].

U-turner $i$ accepts the gap if $\xi_i < P_{\text{accept}}(i, j^{*})$, keeping one $\xi_i$ per trip, unlike left turners. It refuses a gap that would require the opposing vehicle to brake above 3 m/s², the comfortable deceleration of cars and motorcycles. A follower within 4.0 m of an accepted U-turner goes with it, as in multiple-entry merging at median openings [sil2018]. The decision is repeated every time step until the U-turner is committed: its path is clear and it can no longer stop comfortably, or it is inside a zone shared with another approach.

*Creeping and claiming.* At uncontrolled median openings in India, Sil et al. [sil2018] saw U-turners wait, then roll slowly into the opposing stream while through vehicles slowed down or changed lane. The model includes similar behavior, not yet verified at this site. During green, U-turners take conflict zones one at a time, stop short of the first one they cannot take and creep at no more than 1.0 m/s towards a blocked or claimed zone. Within 2 m of a zone where its gap is refused, a U-turner claims it. As in cooperative and forced merging [hidas2005], through vehicle $j$ yields if it can still stop:

$$
z_i^{\text{in}} - s_i \le d_{\text{claim}}
\quad\text{and}\quad
\frac{v_j^2}{2\,\phi\, b^{\text{emg}}_j} \le z_j^{\text{in}} - s_j - s_{0,j},
\tag{10}
$$

where $z^{\text{in}}$ is the zone entry on each path, $d_{\text{claim}} = 2$ m, $b^{\text{emg}}_j = 7.5$ m/s² is the emergency deceleration and $\phi = 0.6$, as in group claiming. A claim can thus exceed the 3 m/s² limit. Within 2 m of its stop line, a U-turner also claims against uncommitted right turners that can stop comfortably. It never claims against left turners or committed or leftover vehicles, and it passes its stop line only if the remaining green covers the whole turn.

*Reference variant.* In Ref-UTurn there are no claims. U-turners wait before the left-turn paths of their own approach until they can take all zones there, then proceed zone by zone. After 3.0 s of waiting, through vehicles that can still brake yield to them.

The start sublanes, the car exit positions, $q$, $d_{\text{claim}}$, the creeping speed, the nose offset and the 3.0-s delay are uncalibrated assumptions.

---

## Bản nháp gốc của bạn (không đưa vào bài)

> 3.3.2 U-turn maneuvers
> This U-turn model applies to phases that allow vehicles to make U-turns during the same green phase as left-turning vehicles on the same branch and the opposing through vehicles. Geometrically,vechicles follow a orbit connector run from in lane to out lane. Orbit istself divided into 3 steps straigh, semicircle and creeping.
> [Fig2b]
