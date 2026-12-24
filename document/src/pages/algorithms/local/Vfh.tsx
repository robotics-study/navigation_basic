import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import VfhSandbox from "../../../components/panels/local/vfh/VfhSandbox";
import VfhOpenFieldDemo from "../../../components/panels/local/vfh/VfhOpenFieldDemo";
import VfhHistogramFigure from "../../../components/panels/local/vfh/VfhHistogramFigure";
import vfhPy from "../../../../../python/navigation/local_planning/reactive/vfh.py?raw";
import vfhCpp from "../../../../../cpp/src/local_planning/reactive/vfh.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — RRT*/Informed RRT* 등 global planner 페이지의 Proof 관례를
// 그대로 따른다(형식 증명은 아니지만 가정→관계식→결론 전개는 같은 틀을 쓴다).
const Collapsible = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Vfh = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Potential Fields answers "which way?" with a single vector. Nearby obstacles
                    push, the goal pulls, and the robot follows the sum. The sum is convenient,
                    but it throws information away. Two very different obstacle layouts can
                    produce the same resultant, and a total repulsion of zero looks the same
                    whether the robot is boxed in evenly on all sides or standing in open space.
                    Vector Field Histogram (Borenstein &amp; Koren, 1991) keeps the shape of the
                    surroundings. It bins nearby obstacles by bearing into a polar histogram,
                    reads off which directions are open, and then chooses one.
                </p>}
                ko={<p>
                    Potential Fields는 "어느 쪽으로 갈까"라는 질문에 벡터 하나로 답한다. 주변
                    장애물은 밀고 목표는 당기고, 로봇은 그 합을 따라간다. 합산은 간편하지만
                    정보를 버린다. 전혀 다른 장애물 배치가 같은 합력을 낼 수 있다. 반발력의 합이
                    0이라는 결과만으로는 사방이 고르게 막힌 것인지 주변이 탁 트인 것인지 알 수
                    없다. Vector Field Histogram(Borenstein &amp; Koren, 1991)은 주변의 형태를
                    남겨 둔다. 근처 장애물을 방위별로 폴라 히스토그램에 나눠 담고, 열려 있는
                    방향을 읽은 뒤 그중 하나를 고른다.
                </p>}
            />

            <h2>{t("From Forces to a Histogram", "힘에서 히스토그램으로")}</h2>
            <T
                en={<>
                    <p>
                        Replace the single force vector with a function of bearing: how much
                        obstacle mass lies nearby in each direction? Each sensed obstacle at
                        bearing <InlineMath math="\beta"/> and
                        distance <InlineMath math="d"/> votes into the sector its bearing falls
                        in, and closer obstacles get larger votes. In the original paper
                        (Borenstein &amp; Koren, eq. 2) the vote depends on the certainty value of
                        the cell as well as on distance:
                    </p>
                    <BlockMath math="m = (c^*)^2 (a - b \cdot d), \qquad 0 \le d \le r_w"/>
                    <Terms items={[
                        ["m", "the vote one obstacle contributes to its sector"],
                        ["c^*", "the cell's certainty value from the occupancy grid, i.e. how confident the sensor model is that the cell is occupied"],
                        ["a,\\ b", <>positive constants tuned so the magnitude reaches zero at the
                            edge of the window, i.e. <InlineMath math="a = b \cdot r_w"/></>],
                        ["d", "distance from the robot to that obstacle"],
                        ["r_w", <>the window radius; obstacles farther than <InlineMath math="r_w"/> are
                            ignored</>],
                        ["\\beta", "bearing of the obstacle relative to the robot (which sector it falls in)"],
                    ]}/>
                    <p>
                        On a binary occupancy grid <InlineMath math="c^*"/> is 0 or 1. For an
                        occupied cell the certainty term is 1 and drops out, which leaves a linear
                        falloff with distance, <InlineMath math="1 - d/r_w"/>. This implementation
                        departs from the paper and squares the falloff, so that nearby cells weigh
                        more relative to distant ones:
                    </p>
                    <BlockMath math="m = \left(1 - \frac{d}{r_w}\right)^{2}, \qquad 0 \le d \le r_w"/>
                    <Terms items={[
                        ["m", "the vote one obstacle contributes to its sector, as implemented here"],
                        ["d", "distance from the robot to that obstacle"],
                        ["r_w", <>the window radius; obstacles farther than <InlineMath math="r_w"/> are
                            ignored</>],
                    ]}/>
                    <p>
                        Adding every vote into its sector gives a histogram over bearing. A cluster
                        on the left and a cluster on the right no longer cancel. They appear as two
                        separate peaks, and the low region between them still shows up as a way
                        through.
                    </p>
                </>}
                ko={<>
                    <p>
                        힘 벡터 하나 대신 방위의 함수를 쓴다. 각 방향마다 가까운 곳에 장애물이
                        얼마나 몰려 있는지를 센다. 방위 <InlineMath math="\beta"/>, 거리{" "}
                        <InlineMath math="d"/>에서 감지된 장애물은 자기 방위가 속하는 sector에 표를
                        던지고, 가까울수록 표가 크다. 원 논문(Borenstein &amp; Koren, 식 2)에서 이
                        표의 크기는 거리뿐 아니라 cell의 certainty 값에도 의존한다:
                    </p>
                    <BlockMath math="m = (c^*)^2 (a - b \cdot d), \qquad 0 \le d \le r_w"/>
                    <Terms items={[
                        ["m", "장애물 하나가 자기 sector에 던지는 표"],
                        ["c^*", "occupancy grid의 certainty 값. 그 cell이 점유되어 있다고 센서 모델이 확신하는 정도"],
                        ["a,\\ b", <>window 경계에서 magnitude가 0이 되도록 맞춘 양의 상수, 즉{" "}
                            <InlineMath math="a = b \cdot r_w"/></>],
                        ["d", "로봇에서 그 장애물까지 거리"],
                        ["r_w", <>window 반경. <InlineMath math="r_w"/>보다 먼 장애물은 무시한다</>],
                        ["\\beta", "로봇 기준 장애물의 방위(어느 sector에 속하는지 결정)"],
                    ]}/>
                    <p>
                        binary occupancy grid에서 <InlineMath math="c^*"/>는 0 아니면 1이다. 점유된
                        cell에서는 certainty 항이 1이라 사라지고, 거리에 따라 선형으로 줄어드는{" "}
                        <InlineMath math="1 - d/r_w"/>만 남는다. 이 구현은 논문과 달리 이 감쇠를
                        제곱한다. 가까운 cell의 비중을 선형 감쇠보다 키우기 위해서다:
                    </p>
                    <BlockMath math="m = \left(1 - \frac{d}{r_w}\right)^{2}, \qquad 0 \le d \le r_w"/>
                    <Terms items={[
                        ["m", "이 구현에서 장애물 하나가 자기 sector에 던지는 표"],
                        ["d", "로봇에서 그 장애물까지 거리"],
                        ["r_w", <>window 반경. <InlineMath math="r_w"/>보다 먼 장애물은 무시한다</>],
                    ]}/>
                    <p>
                        모든 표를 각자의 sector에 더하면 방위에 대한 히스토그램이 나온다. 왼쪽
                        뭉치와 오른쪽 뭉치는 더 이상 서로 상쇄되지 않는다. 봉우리 둘로 따로
                        나타나고, 그 사이의 낮은 구간은 지나갈 수 있는 길로 보인다.
                    </p>
                </>}
            />
            <VfhHistogramFigure/>

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Memoryless and reactive</strong>: every tick rebuilds the
                        histogram from the current sensor view. There is no planning horizon and
                        no notion of a path. The robot only asks which direction looks open
                        now.</li>
                    <li><strong>Not complete</strong>: a local histogram cannot see whether a
                        direction leads to a dead end outside its window. VFH avoids the force
                        cancellation that traps Potential Fields, but it can still get stuck in
                        maze-like structures. Such environments need a global planner on top.</li>
                    <li><strong>Cost per tick</strong>: <InlineMath math="O(k)"/> to bin the{" "}
                        <InlineMath math="k"/> obstacle cells within the window, plus{" "}
                        <InlineMath math="O(n)"/> to smooth and scan <InlineMath math="n"/>{" "}
                        sectors for valleys (the smoothing width is a constant). The window size
                        and the grid resolution bound <InlineMath math="k"/>, so the cost does not
                        grow with the size of the map.</li>
                    <li><strong>Density-scaled speed</strong>: the denser the chosen direction,
                        the slower the robot drives.</li>
                    <li><strong>Mostly robust to the threshold</strong>: Borenstein &amp; Koren
                        report that VFH is largely insensitive to the threshold. In their tests,
                        changing it by a factor of 3–4 mainly changed the width of the valleys.
                        Marginal gaps are the exception. Whether a gap counts as a valley depends
                        on a single inequality against{" "}
                        <InlineMath math="h_{\text{smooth}}[k]"/>, so close to that boundary a small
                        change in the threshold can open or block a passage.</li>
                </ul>}
                ko={<ul>
                    <li><strong>무기억 반응형</strong>: 매 tick 현재 센서 뷰만으로 히스토그램을
                        처음부터 다시 만든다. 계획 horizon도 경로라는 개념도 없다. 지금 어느 방향이
                        열려 보이는지만 따진다.</li>
                    <li><strong>완전하지 않다</strong>: 국소적인 히스토그램으로는 어떤 방향이 window
                        밖에서 막다른 길로 이어지는지 알 수 없다. Potential Fields를 가두는 힘의 상쇄는
                        피하지만, 미로 같은 구조에서는 여전히 갇힐 수 있다. 그런 환경에서는 global
                        planner와 함께 써야 한다.</li>
                    <li><strong>tick당 비용</strong>: window 안의 장애물 cell{" "}
                        <InlineMath math="k"/>개를 나눠 담는 데 <InlineMath math="O(k)"/>, sector{" "}
                        <InlineMath math="n"/>개를 스무딩하고 valley를 스캔하는 데{" "}
                        <InlineMath math="O(n)"/>이 든다(스무딩 폭은 상수로 본다).{" "}
                        <InlineMath math="k"/>는 window 크기와 격자 해상도로 제한되므로 맵이 커져도
                        비용은 늘지 않는다.</li>
                    <li><strong>밀도에 따른 감속</strong>: 선택한 방향의 밀도가 높을수록 로봇이
                        느려진다.</li>
                    <li><strong>threshold에 대체로 강건하다</strong>: Borenstein &amp; Koren은 VFH가
                        threshold에 크게 민감하지 않다고 보고한다. 논문의 실험에서 threshold를 3~4배
                        바꿔도 대개 valley 폭만 달라졌다. 경계에 걸친 gap은 예외다. gap이 valley로
                        인정되는지는 <InlineMath math="h_{\text{smooth}}[k]"/>에 대한 부등식 하나로
                        정해진다. 그래서 경계 근처에서는 threshold를 조금만 바꿔도 통로가 열리거나
                        막힌다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    One tick makes four passes: build the histogram, smooth it, apply the
                    threshold, and steer.
                </p>}
                ko={<p>
                    한 tick은 네 단계로 돈다. 히스토그램을 만들고, 스무딩하고, threshold를 적용하고,
                    조향 방향을 고른다.
                </p>}
            />
            <Pseudocode code={`h ← zeros(n)
for each obstacle (β, d) within window_radius:                    # 1
    k ← sector(β)
    h[k] += (1 − d / window_radius)²
h_smooth ← circular_moving_average(h, smoothing_window)            # 2
valleys ← maximal runs of sectors where h_smooth[k] < threshold     # 3
if no valleys: return stop
k_target ← sector(bearing to goal)
best ← valley minimizing (distance in sectors to k_target, −width)  # 4
θ_sel ← steering direction for best (goal / border-hugged / center) # 5
v ← max_speed · (1 − min(h_smooth[θ_sel], h_m) / h_m)               # 6
return heading_command(θ_sel − θ, v)`}/>
            <BlockMath math="h_{\text{smooth}}[k] = \frac{1}{w}\sum_{j=-\lfloor w/2 \rfloor}^{\lfloor w/2 \rfloor} h[(k+j) \bmod n]"/>
            <Terms items={[
                ["h_{\\text{smooth}}[k]", "the smoothed histogram value at sector k"],
                ["h[k]", "the raw, unsmoothed vote total at sector k, before averaging"],
                ["w", "smoothing_window, the odd number of sectors averaged together"],
                ["n", "num_sectors, the number of sectors covering the full turn"],
            ]}/>
            <T
                en={<ol>
                    <li>Accumulate the magnitude from the previous section per sector. Obstacles
                        outside <InlineMath math="r_w"/> do not enter the sum.</li>
                    <li>Take a circular moving average over <InlineMath math="w"/> sectors to
                        remove single-sector noise before classifying anything as open or blocked.
                        Without it, a one-sector slit between two obstacles would count as a gap
                        even though it is too narrow to drive through. Eq. (5) of the paper uses a
                        triangular kernel that weights the center sector most. This implementation
                        uses a simpler uniform average.</li>
                    <li>A valley is a maximal run of sectors below the threshold. Runs narrower
                        than the smoothing window are treated as ripple and dropped, unless no
                        wider run exists.</li>
                    <li>Pick the valley closest to the goal bearing in sectors. If two are equally
                        close, pick the wider one, which leaves more clearance.</li>
                    <li>The steering direction inside the chosen valley follows the wide/narrow
                        rule in the next section. If the goal lies well inside the valley, steer at
                        the goal. Otherwise steer near the closer border of a wide valley, or at
                        the center of a narrow one.</li>
                    <li>Scale speed down with the density of the chosen direction, saturating
                        at <InlineMath math="h_m"/>. If there is no valley at all, step 3 has
                        already returned a stop command, and the simulator's stall detector ends
                        the episode.</li>
                </ol>}
                ko={<ol>
                    <li>앞 절의 magnitude를 sector별로 누적한다. <InlineMath math="r_w"/> 밖의
                        장애물은 합에 들어오지 않는다.</li>
                    <li><InlineMath math="w"/>개 sector에 걸친 원형 이동평균으로, 열림/막힘을
                        분류하기 전에 sector 하나짜리 잡음을 지운다. 이 단계가 없으면 장애물 사이의
                        sector 하나짜리 틈이 지나갈 수 없을 만큼 좁은데도 열린 것으로 잡힌다. 논문
                        식 (5)는 중심 sector에 가장 큰 가중치를 주는 삼각 커널을 쓴다. 이 구현은 더
                        단순한 균일 이동평균을 쓴다.</li>
                    <li>valley는 threshold 미만인 sector가 이어진 극대 구간이다. 스무딩 창보다 좁은
                        구간은 잔물결로 보고 버린다. 더 넓은 구간이 하나도 없을 때만 남긴다.</li>
                    <li>sector 거리로 goal 방위에 가장 가까운 valley를 고른다. 거리가 같으면 여유가
                        더 큰 넓은 쪽을 고른다.</li>
                    <li>고른 valley 안의 조향 방향은 다음 절의 wide/narrow 규칙을 따른다. goal이
                        valley 안쪽에 충분히 들어와 있으면 goal을 직접 겨눈다. 아니면 넓은 valley에서는
                        가까운 경계 근처를, 좁은 valley에서는 중심을 겨눈다.</li>
                    <li>선택한 방향의 밀도가 높을수록 속도를 줄인다. 감속은{" "}
                        <InlineMath math="h_m"/>에서 한도에 이른다. valley가 하나도 없으면 스텝 3에서
                        이미 정지 명령을 반환하고, 시뮬레이터의 정체 판정이 episode를 끝낸다.</li>
                </ol>}
            />

            <h2>{t("Valleys, Wide and Narrow", "넓은 valley, 좁은 valley")}</h2>
            <T
                en={<p>
                    The pseudocode above leaves one thing open: which direction to steer when the
                    goal is not well inside the chosen valley. The rule depends on the width of the
                    valley.
                </p>}
                ko={<p>
                    위 pseudocode는 goal이 고른 valley 안쪽에 충분히 들어와 있지 않을 때 어느 방향으로
                    조향하는지 적지 않았다. 규칙은 valley의 폭에 따라 갈린다.
                </p>}
            />
            <Collapsible title={t(
                "Why wide valleys steer to the border, not the center",
                "넓은 valley가 중심이 아니라 경계 쪽으로 도는 이유",
            )}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Let valley <InlineMath math="V"/> span
                            sectors <InlineMath math="[s, e]"/> with
                            width <InlineMath math="w_V"/>, and let{" "}
                            <InlineMath math="k_g"/> be the goal's sector. Define the border
                            standoff
                        </p>
                        <BlockMath math="\mu = \min\!\left(\left\lfloor \tfrac{w_{\text{wide}}}{2} \right\rfloor,\; \left\lfloor \tfrac{w_V - 1}{2} \right\rfloor\right)"/>
                        <Terms items={[
                            ["V", "the valley under consideration, a maximal run of open sectors"],
                            ["s,\\ e", <>the first and last sector of <InlineMath math="V"/> (walked
                                +1 mod n from s to e)</>],
                            ["w_V", <>the width of <InlineMath math="V"/>, in sectors</>],
                            ["k_g", "the sector containing the goal bearing"],
                            ["w_{\\text{wide}}", "wide_valley_sectors; a valley at least this wide is classified as wide"],
                            ["\\mu", <>the minimum sector distance <InlineMath math="k_g"/> must
                                keep from both borders of <InlineMath math="V"/> before the robot
                                steers straight at the goal</>],
                        ]}/>
                        <p>
                            When <InlineMath math="k_g \in V"/> and its distance to both borders
                            is <InlineMath math="\ge \mu"/>, the algorithm steers straight at the
                            goal. This rule is an addition of this implementation. The 1991 paper
                            always steers to the midpoint <InlineMath math="(k_n + k_f)/2"/> of the
                            near border <InlineMath math="k_n"/> and the far
                            border <InlineMath math="k_f"/>, wherever the goal sits. What remains is
                            the case where the condition fails
                            and <InlineMath math="w_V \ge w_{\text{wide}}"/>.
                        </p>
                        <p>
                            <strong>Why not the border itself.</strong> Steering at the border
                            sector puts the heading one histogram bin away from an obstacle. The
                            border also describes the geometry of a single tick. As the robot
                            advances, newly sensed obstacles can shrink the valley from that side,
                            so a heading with no standoff may already lie outside the valley when
                            it is executed.
                        </p>
                        <p>
                            <strong>Why not the geometric center.</strong> The center is safe by
                            the same argument. In a wide valley, however, it can be many sectors
                            away from <InlineMath math="k_g"/>. The robot would detour toward the
                            middle of the opening. Once it is <InlineMath math="\mu"/> sectors clear
                            of the obstacle, that detour adds path length and little safety.
                        </p>
                        <BlockMath math="\theta_{\text{sel}} = \text{sector\_center}\bigl(s + \lfloor w_{\text{wide}}/2 \rfloor\bigr) \ \text{ or }\ \text{sector\_center}\bigl(e - \lfloor w_{\text{wide}}/2 \rfloor\bigr)"/>
                        <Terms items={[
                            ["\\theta_{\\text{sel}}", "the selected steering direction (world bearing)"],
                            ["s,\\ e", <>the two borders of <InlineMath math="V"/> as above; the one
                                closer to <InlineMath math="k_g"/> is used</>],
                            ["w_{\\text{wide}}", "wide_valley_sectors, whose half is the fixed offset from the border"],
                        ]}/>
                        <p>
                            Stepping <InlineMath math="w_{\text{wide}}/2"/> inward from the border
                            nearer the goal keeps a constant angular margin from the obstacle,
                            however wide the valley is, and stays on the side the robot wants to
                            reach. A narrow valley (<InlineMath math="w_V < w_{\text{wide}}"/>) has
                            no room for this. Every direction inside it is close to both borders, so
                            its center gives the largest margin.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>설정.</strong> valley <InlineMath math="V"/>가 sector{" "}
                            <InlineMath math="[s, e]"/>를 폭 <InlineMath math="w_V"/>로 덮고,{" "}
                            <InlineMath math="k_g"/>를 goal이 속한 sector라 하자. 경계에서 떨어져야
                            하는 여유(standoff)를 다음과 같이 정의한다:
                        </p>
                        <BlockMath math="\mu = \min\!\left(\left\lfloor \tfrac{w_{\text{wide}}}{2} \right\rfloor,\; \left\lfloor \tfrac{w_V - 1}{2} \right\rfloor\right)"/>
                        <Terms items={[
                            ["V", "지금 고려 중인 valley(열린 sector의 극대 연속 구간)"],
                            ["s,\\ e", <><InlineMath math="V"/>의 첫/끝 sector(s에서 e까지 +1 mod
                                n으로 걷는다)</>],
                            ["w_V", <><InlineMath math="V"/>의 폭(sector 수)</>],
                            ["k_g", "goal 방위가 속한 sector"],
                            ["w_{\\text{wide}}", "wide_valley_sectors(이 폭 이상이면 valley를 wide로 분류하는 임계값)"],
                            ["\\mu", <>로봇이 goal을 직접 겨누기 전에 <InlineMath math="k_g"/>가{" "}
                                <InlineMath math="V"/>의 양쪽 경계로부터 유지해야 하는 최소 sector
                                거리</>],
                        ]}/>
                        <p>
                            <InlineMath math="k_g \in V"/>이고 양쪽 경계까지 거리가{" "}
                            <InlineMath math="\ge \mu"/>이면 goal을 직접 겨눈다. 이 규칙은 1991년
                            논문에는 없고 이 구현이 추가한 것이다. 논문은 goal이 어디에 있든 항상
                            가까운 경계 <InlineMath math="k_n"/>과 먼 경계{" "}
                            <InlineMath math="k_f"/>의 중점 <InlineMath math="(k_n + k_f)/2"/>를
                            겨눈다. 남은 것은 이 조건이 깨지고{" "}
                            <InlineMath math="w_V \ge w_{\text{wide}}"/>인 경우다.
                        </p>
                        <p>
                            <strong>경계 자체를 겨누지 않는 이유.</strong> 경계 sector를 겨누면
                            heading이 장애물에서 히스토그램 bin 하나 거리에 놓인다. 게다가 경계는 그
                            tick 한 순간의 기하다. 로봇이 전진하면 새로 감지된 장애물 때문에 그
                            쪽에서 valley가 더 줄어들 수 있다. 여유가 0인 heading은 실행할 때 이미
                            valley 밖일 수 있다.
                        </p>
                        <p>
                            <strong>기하학적 중심을 겨누지 않는 이유.</strong> 중심은 같은 논리로
                            안전하다. 하지만 넓은 valley에서는 중심이{" "}
                            <InlineMath math="k_g"/>에서 여러 sector 떨어져 있을 수 있다. 그러면 로봇은
                            opening의 한가운데 쪽으로 돌아가게 된다. 장애물에서 이미{" "}
                            <InlineMath math="\mu"/> sector만큼 떨어졌다면, 이 우회로 안전은 거의
                            늘지 않고 경로만 길어진다.
                        </p>
                        <BlockMath math="\theta_{\text{sel}} = \text{sector\_center}\bigl(s + \lfloor w_{\text{wide}}/2 \rfloor\bigr) \ \text{ 또는 }\ \text{sector\_center}\bigl(e - \lfloor w_{\text{wide}}/2 \rfloor\bigr)"/>
                        <Terms items={[
                            ["\\theta_{\\text{sel}}", "선택된 조향 방향(world 방위)"],
                            ["s,\\ e", <>위와 같은 <InlineMath math="V"/>의 양쪽 경계. <InlineMath math="k_g"/>에
                                더 가까운 쪽을 쓴다</>],
                            ["w_{\\text{wide}}", "wide_valley_sectors. 이 값의 절반이 경계에서 물러나는 고정 offset이다"],
                        ]}/>
                        <p>
                            goal에 더 가까운 경계에서 <InlineMath math="w_{\text{wide}}/2"/>만큼 안쪽을
                            겨누면, valley가 얼마나 넓든 장애물과 일정한 각도 여유를 유지하면서 가려는
                            쪽에 머문다. 좁은 valley(<InlineMath math="w_V < w_{\text{wide}}"/>)에는
                            이럴 공간이 없다. 어느 방향을 겨눠도 양쪽 경계에 가까우므로 여유가 가장
                            큰 중심을 겨눈다.
                        </p>
                    </>}
                />
            </Collapsible>

            <h2>{t("The Open-Field Zigzag", "개활지 지그재그")}</h2>
            <T
                en={<p>
                    VFH can behave worse in open space than in clutter. The steering direction is
                    decided from scratch every tick, and nothing carries over from the previous
                    decision. With no obstacle in the window, every sector is open and a single
                    valley covers the full turn. This implementation stores that valley as sectors
                    0 to <InlineMath math="n-1"/>, which creates a border at sector 0 (the world +x
                    direction) that does not exist in reality. When the goal bearing falls next to
                    that border, the condition for steering straight at the goal fails, and the
                    rule for wide valleys aims <InlineMath math="w_{\text{wide}}/2"/> sectors
                    inside one border or the other. The nearer border keeps changing, so the
                    steering target jumps between about +63° and −63°, and forward speed drops with
                    the heading error. The robot zigzags and needs about 2.5 times as many ticks as
                    it does with a wall beside the route, where the wall gives the valley a real
                    border. VFH+ (Ulrich &amp; Borenstein, 1998) reduces oscillation in steering by
                    adding threshold hysteresis and a cost for changing direction.
                </p>}
                ko={<p>
                    VFH는 밀집 지형보다 빈 공간에서 더 불안하게 움직일 수 있다. 조향 방향은 매 tick
                    처음부터 다시 정해지고, 직전 결정을 참고하지 않는다. window 안에 장애물이 없으면
                    모든 sector가 열려 valley 하나가 한 바퀴를 다 차지한다. 이 구현은 그 valley를 sector
                    0부터 <InlineMath math="n-1"/>까지로 저장한다. 그래서 sector 0(world +x 방향)에
                    실제로는 없는 경계가 생긴다. goal 방위가 이 경계 옆에 놓이면 goal을 직접 겨누는
                    조건이 깨지고, 넓은 valley의 규칙에 따라 한쪽 경계에서{" "}
                    <InlineMath math="w_{\text{wide}}/2"/> sector 안쪽을 겨눈다. 어느 경계가 더 가까운지는
                    계속 바뀌므로 조향 목표가 약 +63°와 −63° 사이를 오간다. heading 오차가 커질 때마다
                    전진 속도도 줄어든다. 로봇은 지그재그로 움직이며, 경로 옆에 벽이 있을 때보다 tick을
                    2.5배쯤 쓴다. 벽이 있으면 valley에 실제 경계가 생겨 이런 일이 없다. VFH+(Ulrich &amp;
                    Borenstein, 1998)는 threshold hysteresis와 방향 변경 비용을 더해 조향 진동을 줄인다.
                </p>}
            />
            <VfhOpenFieldDemo/>

            <h2>Demo</h2>
            <T
                en={<p>
                    Both presets use the repository config for smoothing, valley width, speed and
                    turning limits. The maps are built for this demo. The threshold and window
                    sliders start at 0.02 and 1.8 m instead of the tuned defaults (0.041 and
                    1.32 m), because the valleys then open and close more visibly. Move the sliders
                    to the tuned values to see that behavior. In the narrow corridor the walls stay
                    inside the window the whole way, so the forward valley does not move and the
                    robot drives straight down the middle. In dense clutter, several valleys open
                    and close as the robot moves. The rose changes shape every tick, and the
                    selected direction moves from one valley to another. Lower the threshold to see
                    the valleys narrow and close.
                </p>}
                ko={<p>
                    두 프리셋 모두 스무딩, valley 폭, 속도, 회전 한계는 저장소 config 값을 쓰고, 맵은
                    이 데모용으로 만들었다. threshold와 window 슬라이더는 튜닝된 기본값(0.041,
                    1.32 m)이 아니라 0.02와 1.8 m에서 시작한다. valley가 열리고 닫히는 모습이 더 잘
                    보이기 때문이다. 튜닝된 동작을 보려면 슬라이더를 기본값으로 옮기면 된다. 좁은
                    통로에서는 양쪽 벽이 계속 window 안에 있어 전방 valley가 움직이지 않고, 로봇은
                    한가운데를 곧게 따라간다. 밀집 프리셋에서는 로봇이 움직이는 동안 여러 valley가
                    열리고 닫힌다. 장미 모양이 매 tick 바뀌고, 선택된 방향도 valley 사이를 옮겨 다닌다.
                    threshold를 내리면 valley가 좁아지다 닫히는 것을 볼 수 있다.
                </p>}
            />
            <VfhSandbox/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The heading-command law (turn-rate clamp and forward speed scaled by the cosine
                    of the heading error) is shared with Potential Fields. Everything specific to
                    VFH is in the file below: binning, smoothing, valley search, and the
                    wide/narrow steering rule.
                </p>}
                ko={<p>
                    heading 명령 법칙(회전율 clamp, heading 오차의 cosine을 곱한 전진 속도)은 Potential
                    Fields와 공유한다. binning, 스무딩, valley 탐색, wide/narrow 조향 규칙 등 VFH 고유의
                    부분은 모두 아래 파일에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/local_planning/reactive/vfh.py",
                            code: vfhPy,
                            href: `${REPO}/python/navigation/local_planning/reactive/vfh.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/local_planning/reactive/vfh.cpp",
                            code: vfhCpp,
                            href: `${REPO}/cpp/src/local_planning/reactive/vfh.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete VFH implementation, embedded from the repository sources",
                    "VFH 전체 구현. 저장소 소스를 그대로 불러왔다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    J. Borenstein, Y. Koren,{" "}
                    <a href="https://doi.org/10.1109/70.88137" target="_blank" rel="noopener noreferrer">
                        <em>The Vector Field Histogram — Fast Obstacle Avoidance for Mobile
                            Robots</em>
                    </a>,
                    IEEE Transactions on Robotics and Automation, 1991.
                </li>
                <li>
                    I. Ulrich, J. Borenstein,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.1998.677362" target="_blank" rel="noopener noreferrer">
                        <em>VFH+: Reliable Obstacle Avoidance for Fast Mobile Robots</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation, 1998.
                </li>
            </ol>
        </>
    )
}

export default Vfh
