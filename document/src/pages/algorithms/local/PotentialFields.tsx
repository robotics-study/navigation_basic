import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import ForceVectorsFigure from "../../../components/panels/local/potential_fields/ForceVectors";
import UTrapEquilibrium from "../../../components/panels/local/potential_fields/UTrapFigure";
import PotentialFieldsSandbox from "../../../components/panels/local/potential_fields/PotentialFieldsSandbox";
import potentialFieldsPy from "../../../../../python/navigation/local_planning/reactive/potential_fields.py?raw";
import potentialFieldsCpp from "../../../../../cpp/src/local_planning/reactive/potential_fields.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 다른 알고리즘 페이지와 같은 패턴(본문은 직관, 형식 논증은 원할 때만).
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const PotentialFields = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Potential Fields (Khatib, 1986) treats the robot as a particle in an
                    artificial force field. The goal pulls, every nearby obstacle pushes, and
                    at each control tick the robot drives in the direction of the sum. There is
                    no search, no tree and no plan to follow. Every 100 ms the robot computes
                    one vector from scratch, using only what it currently sees. That makes it
                    the cheapest reactive controller in this section. It is also prone to trap situations:
                    as the demo below shows, a single badly placed wall is enough.
                </p>}
                ko={<p>
                    Potential Fields(Khatib, 1986)는 로봇을 인공적인 힘의 장에 놓인 입자로
                    다룬다. 목표는 당기고, 주변 장애물은 저마다 민다. 로봇은 매 제어 tick마다
                    그 합의 방향으로 달린다. 탐색도, 트리도, 따라갈 계획도 없다. 100 ms마다
                    로봇이 지금 보는 것만으로 벡터 하나를 처음부터 다시 계산할 뿐이다. 그래서
                    이 section의 reactive 제어기 가운데 계산이 가장 싸다. 대신 쉽게 갇힌다.
                    아래 demo처럼 벽 하나만 잘못 놓여도 빠져나오지 못한다.
                </p>}
            />

            <h2>{t("Attractive and Repulsive Potentials", "attractive potential과 repulsive potential")}</h2>
            <T
                en={<p>
                    The force depends only on the robot's position{" "}
                    <InlineMath math="p=(x,y)"/>. Heading does not enter it and only decides how
                    far the robot has to turn. Every tick, two forces add up to one resultant:
                    an attractive pull toward the goal, and a repulsive push from every obstacle
                    cell within a fixed influence radius.
                </p>}
                ko={<p>
                    힘은 로봇의 위치 <InlineMath math="p=(x,y)"/>에만 의존한다. heading은 힘에
                    들어가지 않고, 로봇이 얼마나 돌아야 하는지만 정한다. 매 tick 두 힘을 더해
                    합력 하나를 만든다. 하나는 목표로 당기는 attractive force고, 다른 하나는 고정된 영향
                    반경 안의 모든 장애물 셀이 미는 repulsive force다.
                </p>}
            />
            <BlockMath math="F_{\text{att}} = k_{\text{att}} \,(g - p)"/>
            <Terms items={[
                ["F_{\\text{att}}", t("the attractive force vector", "attractive force 벡터")],
                ["k_{\\text{att}}", t("attractive gain, a fixed constant with no normalization by distance",
                    "attractive gain. 거리로 정규화하지 않은 고정 상수")],
                ["g", t("the goal position (x, y)", "목표 위치 (x, y)")],
                ["p", t("the robot's current position (x, y)", "로봇의 현재 위치 (x, y)")],
            ]}/>
            <T
                en={<p>
                    The pull is proportional to distance, so it is strong far from the goal and
                    decreases as the robot gets close. The repulsive term is the FIRAS function
                    of Khatib (1986). The name is a French acronym for a force inducing an
                    artificial repulsion from the surface of the obstacle. It is the only term
                    that knows about obstacles:
                </p>}
                ko={<p>
                    attractive force는 거리에 비례한다. 목표에서 멀면 세게 당기고, 가까워지면 저절로 약해진다.
                    repulsive force 항은 Khatib(1986)의 FIRAS 함수다. 장애물 표면에서 인공 repulsive force를 일으키는
                    힘이라는 뜻의 프랑스어 약어다. 두 힘 가운데 장애물을 고려하는 것은 이 항뿐이다:
                </p>}
            />
            <BlockMath math="F_{\text{rep}} = \sum_{o\,\in\,\mathcal{O}(p,\rho_0)} k_{\text{rep}} \left(\frac{1}{d} - \frac{1}{\rho_0}\right) \frac{1}{d^2} \, \frac{p - o}{d}, \qquad d = \max\!\bigl(\lVert p - o \rVert,\, d_{\min}\bigr)"/>
            <Terms items={[
                ["F_{\\text{rep}}", t("the summed repulsive force vector", "합산된 repulsive force 벡터")],
                ["\\mathcal{O}(p,\\rho_0)", t(
                    "every occupied (or out-of-bounds) cell center within radius \\rho_0 of p",
                    "p에서 반경 ρ₀ 안의 모든 점유(또는 경계 밖) 셀 중심")],
                ["o", t("one such obstacle cell center", "그 안의 장애물 셀 중심 하나")],
                ["k_{\\text{rep}}", t("repulsive gain", "repulsive gain")],
                ["\\rho_0", t("influence radius; obstacles farther than this are ignored",
                    "영향 반경. 이보다 먼 장애물은 무시한다")],
                ["d", t("distance from the robot to o, never taken below d_{\\min}", "로봇에서 o까지 거리. d_{\\min}보다 작으면 d_{\\min}으로 둔다")],
                ["d_{\\min}", t("the footprint radius, used as the smallest distance the formula accepts",
                    "footprint 반경. 식에 넣는 거리의 하한으로 쓴다")],
            ]}/>
            <T
                en={<>
                    <p>
                        Each term in the sum points away from its obstacle, along{" "}
                        <InlineMath math="(p-o)/d"/>. Its magnitude grows roughly as{" "}
                        <InlineMath math="1/d^3"/> at close range and stops growing at{" "}
                        <InlineMath math="d = d_{\min}"/>, where the distance is clamped. It falls
                        continuously to zero as <InlineMath math="d \to \rho_0"/>. The{" "}
                        <InlineMath math="1/\rho_0"/> term is what makes this happen, so the force
                        does not jump when an obstacle enters or leaves the influence radius.
                    </p>
                    <p>
                        The two forces add up to a single
                        resultant <InlineMath math="F = F_{\text{att}} + F_{\text{rep}}"/>, and the
                        robot steers toward it.
                    </p>
                </>}
                ko={<>
                    <p>
                        합의 각 항은 장애물에서 멀어지는 방향 <InlineMath math="(p-o)/d"/>를
                        향한다. 가까운 거리에서 크기는 대략 <InlineMath math="1/d^3"/>로 커지고,
                        거리를 clamp하는 <InlineMath math="d = d_{\min}"/>에서 더 커지지 않는다.{" "}
                        <InlineMath math="d \to \rho_0"/>이면 연속적으로 0이 된다.{" "}
                        <InlineMath math="1/\rho_0"/> 항이 있어서 그렇다. 덕분에 장애물이 영향
                        반경을 드나드는 순간에도 힘이 튀지 않는다.
                    </p>
                    <p>
                        두 힘을 더해 합력 <InlineMath math="F = F_{\text{att}} + F_{\text{rep}}"/>{" "}
                        하나를 만들고, 로봇은 그쪽으로 조향한다.
                    </p>
                </>}
            />
            <ForceVectorsFigure/>

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Reactive and memoryless</strong>: every tick recomputes{" "}
                        <InlineMath math="F"/> from the current pose, the visible obstacles and the
                        fixed goal. Nothing carries over between ticks.</li>
                    <li><strong>No completeness guarantee</strong>: unlike the search and
                        sampling planners on the earlier pages, Potential Fields is neither
                        resolution complete nor probabilistically complete. The resultant can
                        become zero before the robot reaches the goal. Such a point is a local
                        minimum of the artificial potential. When the robot stops there, the
                        simulator reports <code>STALLED</code>.</li>
                    <li><strong>Cost per tick</strong>: one bounded-box scan to find the
                        obstacles <InlineMath math="\mathcal{O}(p,\rho_0)"/> within{" "}
                        <InlineMath math="\rho_0"/>, plus <InlineMath math="O(1)"/> vector
                        arithmetic per obstacle found. There is no queue or tree, and memory does
                        not grow with the length of the episode.</li>
                    <li><strong>Speed follows the force</strong>: effective speed is{" "}
                        <InlineMath math="\min(v_{\max}, k_v\lVert F \rVert)"/>. As the resultant
                        shrinks near a minimum, the robot slows down and stops instead of
                        oscillating at full speed.</li>
                    <li><strong>The gain ratio decides narrow passages</strong>: <InlineMath math="k_{\text{rep}}/k_{\text{att}}"/>{" "}
                        and <InlineMath math="\rho_0"/> together set how strongly walls resist the
                        pull of a distant goal. If repulsion is tuned too high, the robot will not
                        enter a corridor narrower than roughly <InlineMath math="2\rho_0"/>.</li>
                </ul>}
                ko={<ul>
                    <li><strong>reactive, memoryless</strong>: 매 tick 현재 pose, 보이는 장애물, 고정된
                        목표만으로 <InlineMath math="F"/>를 처음부터 다시 계산한다. tick 사이에
                        넘어가는 상태는 없다.</li>
                    <li><strong>completeness 보장 없음</strong>: 앞 페이지들의 탐색·sampling
                        planner와 달리 probabilistic completeness도 resolution completeness도 없다. 목표에 닿기 전에
                        합력이 0이 될 수 있다. 이런 지점이 인공 potential의 local minimum이다.
                        로봇이 여기서 멈추면 시뮬레이터는 <code>STALLED</code>로 보고한다.</li>
                    <li><strong>tick당 비용</strong>: <InlineMath math="\rho_0"/> 안의 장애물{" "}
                        <InlineMath math="\mathcal{O}(p,\rho_0)"/>을 찾는 bounded-box 스캔 한
                        번과, 찾은 장애물마다 <InlineMath math="O(1)"/> 벡터 연산이 든다. queue도
                        tree도 없고, episode가 길어져도 메모리는 늘지 않는다.</li>
                    <li><strong>속도는 힘을 따라간다</strong>: 유효 속도는{" "}
                        <InlineMath math="\min(v_{\max}, k_v\lVert F \rVert)"/>다. minimum
                        근처에서 합력이 줄면 로봇도 느려진다. 그래서 전속력으로 oscillation하지 않고
                        멈춘다.</li>
                    <li><strong>gain 비율이 좁은 통로의 통과 여부를 가른다</strong>: <InlineMath math="k_{\text{rep}}/k_{\text{att}}"/>와{" "}
                        <InlineMath math="\rho_0"/>이 함께, 먼 목표의 attractive force에 벽이 얼마나 세게
                        맞서는지를 정한다. repulsive force를 너무 크게 잡으면 폭이 대략{" "}
                        <InlineMath math="2\rho_0"/>보다 좁은 통로에는 들어가지 않는다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Each tick does one force sum and one heading conversion. There is no memory
                    to update and no set of candidates to score:
                </p>}
                ko={<p>
                    매 tick 힘을 한 번 합산하고 heading 명령으로 한 번 변환한다. 갱신할 상태도,
                    채점할 후보도 없다:
                </p>}
            />
            <Pseudocode code={`p, theta ← state.pose;  g ← task.goal                                # 1
F_att ← k_att * (g - p)                                              # 2
F_rep ← (0, 0)
for o in occupied_within(p, rho_0):                                  # 3
    d ← max(||p - o||, d_min)
    if d >= rho_0: continue                                          # 4
    F_rep += k_rep * (1/d - 1/rho_0) * (1/d^2) * (p - o) / d
F ← F_att + F_rep
emit force_computed(p, F_att, F_rep, F)                               # 5
theta_d ← atan2(F.y, F.x)
v ← min(max_speed, k_v * ||F||)                                       # 6
return heading_command(wrap_to_pi(theta_d - theta), k_omega, v, max_omega)  # 7`}/>
            <T
                en={<ol>
                    <li>Read the current pose and the fixed goal. There is no path and no
                        history.</li>
                    <li>Compute the attractive pull once, before looking at any obstacle.</li>
                    <li><code>occupied_within</code> is the only obstacle query of the tick. It
                        scans the cells of a bounded box around the robot once and returns those
                        within <InlineMath math="\rho_0"/>.</li>
                    <li>Skip an obstacle whose clamped distance is <InlineMath math="\rho_0"/> or
                        more. Its magnitude would be zero at <InlineMath math="\rho_0"/> and
                        negative beyond it, so without this check a distant obstacle would
                        attract the robot.</li>
                    <li>Emit <code>force_computed</code> before building the velocity command.
                        The force arrows in a replay are therefore the values that decided this
                        tick's heading.</li>
                    <li>Make effective speed proportional to the magnitude of the resultant. This
                        is why the robot comes to a stop at a local minimum.</li>
                    <li><code>heading_command</code> clamps the turn rate and scales forward speed
                        by the cosine of the heading error. If the resultant points behind the
                        robot, it rotates in place instead of driving a wide arc or
                        reversing.</li>
                </ol>}
                ko={<ol>
                    <li>현재 pose와 고정된 목표를 읽는다. 경로도 이력도 쓰지 않는다.</li>
                    <li>장애물을 보기 전에 attractive force를 한 번 계산한다.</li>
                    <li><code>occupied_within</code>은 이 tick의 유일한 장애물 query다. 로봇 주변
                        bounded box의 셀을 한 번 스캔해 <InlineMath math="\rho_0"/> 안에 있는 것을
                        돌려준다.</li>
                    <li>clamp한 거리가 <InlineMath math="\rho_0"/> 이상인 장애물은 건너뛴다. 식의
                        크기는 <InlineMath math="\rho_0"/>에서 0이고 그 밖에서는 음수가 된다.
                        이 검사가 없으면 먼 장애물이 로봇을 끌어당긴다.</li>
                    <li>속도 명령을 만들기 전에 <code>force_computed</code>를 방출한다. 그래서
                        replay의 force 화살표는 이 tick의 heading을 실제로 정한 값이다.</li>
                    <li>유효 속도를 합력 크기에 비례하게 둔다. 로봇이 local minimum에서 멈추는
                        이유다.</li>
                    <li><code>heading_command</code>는 angular velocity를 clamp하고, 전진 속도에 heading 오차의
                        cosine을 곱한다. 합력이 로봇 뒤를 향하면 크게 돌거나 후진하지 않고
                        제자리에서 회전한다.</li>
                </ol>}
            />

            <h2>{t("Trap Situations Due to Local Minima", "Local minimum에 의한 trap situation")}</h2>
            <T
                en={<p>
                    A local minimum is a point where the resultant force is zero but the robot has
                    not reached the goal. The attractive pull and the summed repulsion cancel, and
                    since effective speed is proportional to{" "}
                    <InlineMath math="\lVert F \rVert"/>, the robot stays there. The textbook case
                    is a U-shaped obstacle with the goal behind its closed end. The attraction
                    points straight through the wall, and the wall pushes straight back.
                </p>}
                ko={<p>
                    local minimum은 합력이 0인데 로봇이 아직 목표에 닿지 못한 지점이다. attractive force와
                    합산된 repulsive force가 상쇄되고, 유효 속도는 <InlineMath math="\lVert F \rVert"/>에
                    비례하므로 로봇은 그 자리에 멈춘다. 교과서에 나오는 예는 목표가 닫힌 끝 너머에
                    있는 U자 장애물이다. attractive force는 벽을 관통하는 방향으로 당기고, 벽은 그 반대로 민다.
                </p>}
            />
            <Proof title={t("Proof: the symmetric U-trap has a zero-force equilibrium",
                "증명: 대칭 U-trap에는 합력 0인 equilibrium point가 있다")}>
                <>
                        <T
                            en={<p>
                                <strong>Setup.</strong> Put the robot on the goal axis at axial
                                position <InlineMath math="p_x"/>, with the goal ahead at{" "}
                                <InlineMath math="g_x > p_x"/>. Model the closed end of the U by two
                                occupied cells that lie symmetrically on either side of the axis,
                                ahead of the robot at offset <InlineMath math="(d_x, \pm d_y)"/> and
                                equal distance <InlineMath math="d = \sqrt{d_x^2+d_y^2}"/>. The wall
                                in <code>pf_trap01</code> consists of several such pairs plus one
                                cell on the axis itself. Those cells push backward along the same
                                axis, so they change the magnitude but not the argument. Assume the
                                side walls are farther than <InlineMath math="\rho_0"/> from the
                                axis, as they are in <code>pf_trap01</code>, so they exert no force.
                                Write <InlineMath math="\Delta(p_x) = g_x - p_x"/> for the remaining
                                distance to the goal.
                            </p>}
                            ko={<p>
                                <strong>설정.</strong> 로봇을 목표 축 위 축 방향 위치{" "}
                                <InlineMath math="p_x"/>에 두고, 목표는 앞쪽{" "}
                                <InlineMath math="g_x > p_x"/>에 둔다. U자의 닫힌 끝은 축 양쪽에
                                대칭으로 놓인 occupied cell 둘로 모델링한다. 두 셀은 로봇 앞쪽 offset{" "}
                                <InlineMath math="(d_x, \pm d_y)"/>, 같은 거리{" "}
                                <InlineMath math="d = \sqrt{d_x^2+d_y^2}"/>에 있다.{" "}
                                <code>pf_trap01</code>의 벽은 이런 쌍 여러 개와 축 위의 셀 하나로
                                이루어진다. 이 셀들도 같은 축을 따라 뒤로 밀기 때문에 힘의 크기만
                                달라지고 논증은 그대로다. 좌우 벽은 축에서{" "}
                                <InlineMath math="\rho_0"/>보다 멀어 힘을 내지 않는다고 가정한다.{" "}
                                <code>pf_trap01</code>도 그렇다. 목표까지 남은 거리는{" "}
                                <InlineMath math="\Delta(p_x) = g_x - p_x"/>로 쓴다.
                            </p>}
                        />
                        <BlockMath math="F_{\text{att}} = (k_{\text{att}}\Delta,\ 0), \qquad F_{\text{rep}} = \left(-2\varphi(d)\,\frac{d_x}{d},\ 0\right), \qquad \varphi(d) = k_{\text{rep}}\left(\frac{1}{d}-\frac{1}{\rho_0}\right)\frac{1}{d^2}"/>
                        <Terms items={[
                            ["F_{\\text{att}}", t("the attractive force at the robot's position", "로봇 위치에서의 attractive force")],
                            ["F_{\\text{rep}}", t("the summed repulsive force from the two mirrored front-wall cells",
                                "축을 사이에 둔 정면 벽 셀 둘에서 오는 합산 repulsive force")],
                            ["\\Delta", t("remaining distance to the goal along the axis, g_x - p_x", "축을 따른 목표까지 남은 거리, g_x - p_x")],
                            ["k_{\\text{att}},\\,k_{\\text{rep}}", t("attractive / repulsive gains", "attractive force / repulsive gain")],
                            ["d_x,\\,d_y", t("longitudinal (toward-goal) / lateral offset from the robot to each front-wall cell",
                                "로봇에서 각 정면 벽 셀까지의 축 방향(목표 쪽) / 옆 방향 offset")],
                            ["d", t("distance to each front-wall cell, \\sqrt{d_x^2+d_y^2}", "각 정면 벽 셀까지 거리")],
                            ["\\rho_0", t("influence radius", "영향 반경")],
                            ["\\varphi(d)", t(
                                "the FIRAS magnitude a single obstacle at distance d contributes",
                                "거리 d인 장애물 하나가 만드는 FIRAS 크기")],
                        ]}/>
                        <T
                            en={<p>
                                The lateral (<InlineMath math="y"/>) components from the two cells are
                                equal and opposite by mirror symmetry, so they cancel. Only the
                                backward axial component survives, opposing the goal's pull. Track
                                that axial balance as the robot advances. Let{" "}
                                <InlineMath math="G(p_x)"/> be the net force projected on the axis,
                                counted positive toward the goal.
                            </p>}
                            ko={<p>
                                두 셀이 미는 힘의 옆(<InlineMath math="y"/>) 성분은 거울 대칭으로
                                크기가 같고 부호가 반대라 상쇄된다. attractive force에 맞서는 축 방향 성분만
                                남는다. 로봇이 전진함에 따라 이 축 방향 균형이 어떻게 변하는지 본다.
                                축에 사영한 합력을 목표 쪽을 양으로 해서{" "}
                                <InlineMath math="G(p_x)"/>라 하자.
                            </p>}
                        />
                        <BlockMath math="G(p_x) = k_{\text{att}}\,\Delta(p_x) \;-\; 2\,\varphi\bigl(d(p_x)\bigr)\,\frac{d_x(p_x)}{d(p_x)}"/>
                        <Terms items={[
                            ["G(p_x)", t(
                                "the net force projected on the corridor axis (positive toward the goal) when the robot sits at axial position p_x",
                                "로봇이 축 방향 위치 p_x에 있을 때 통로 축에 사영한 합력(목표 쪽이 양)")],
                            ["p_x", t("the robot's position along the goal axis, increasing as it advances toward the goal",
                                "목표 축을 따른 로봇 위치, 목표로 전진할수록 커진다")],
                            ["\\Delta(p_x)", t("remaining axial distance to the goal, g_x - p_x, shrinking as p_x grows",
                                "목표까지 남은 축 방향 거리, g_x - p_x, p_x가 커지면 줄어든다")],
                            ["d_x(p_x)", t("axial offset from the robot to the front-wall cells, shrinking as the robot approaches",
                                "로봇에서 정면 벽 셀까지의 축 방향 offset, 로봇이 다가갈수록 줄어든다")],
                            ["d(p_x)", t("distance to each front-wall cell, never taken below d_{\\min}", "각 정면 벽 셀까지 거리. 하한은 d_{\\min}")],
                            ["\\varphi", t("the FIRAS magnitude, \\varphi(d)=k_{\\text{rep}}(1/d-1/\\rho_0)/d^2",
                                "FIRAS 크기, \\varphi(d)=k_{\\text{rep}}(1/d-1/\\rho_0)/d^2")],
                            ["k_{\\text{att}}", t("attractive gain", "attractive gain")],
                        ]}/>
                        <T
                            en={<p>
                                As the robot moves up the axis, <InlineMath math="d(p_x)"/> decreases
                                monotonically. So <InlineMath math="\varphi"/> grows
                                while <InlineMath math="\Delta(p_x)"/> shrinks: the backward push
                                strengthens and the forward pull weakens. Evaluate{" "}
                                <InlineMath math="G"/> at the two ends of the approach. At the mouth
                                the robot is still <InlineMath math="\rho_0"/> away from the wall
                                cells, so the FIRAS term is zero and only the pull remains. Deep in
                                the trap the clamp is reached at <InlineMath math="d_{\min}"/> and
                                the FIRAS magnitude takes its largest value. If the repulsive gain is
                                large enough relative to the attractive one, the push there exceeds
                                the pull.
                            </p>}
                            ko={<p>
                                로봇이 축을 따라 전진하면 <InlineMath math="d(p_x)"/>가 단조
                                감소한다. 그러면 <InlineMath math="\varphi"/>는 커지고{" "}
                                <InlineMath math="\Delta(p_x)"/>는 줄어든다. 뒤로 미는 힘은 세지고
                                앞으로 당기는 힘은 약해진다. 접근 구간의 양 끝에서{" "}
                                <InlineMath math="G"/>를 따져 본다. 입구에서는 벽 셀까지 거리가 아직{" "}
                                <InlineMath math="\rho_0"/>라 FIRAS 항이 0이고 attractive force만 남는다. U-trap
                                깊숙한 곳에서는 거리가 clamp 값 <InlineMath math="d_{\min}"/>에
                                이르러 FIRAS 크기가 최대가 된다. repulsive gain이 attractive gain에 비해 충분히
                                크면 여기서는 미는 힘이 당기는 힘보다 크다.
                            </p>}
                        />
                        <BlockMath math="G(p_{\text{mouth}}) = k_{\text{att}}\,\Delta_{\text{mouth}} \;>\; 0 \;>\; k_{\text{att}}\,\Delta_{\text{deep}} - 2\,\varphi(d_{\min})\,\frac{d_x}{d_{\min}} = G(p_{\text{deep}})"/>
                        <Terms items={[
                            ["p_{\\text{mouth}}", t("axial position where the robot first reaches the influence boundary, d(p_{\\text{mouth}}) = \\rho_0",
                                "로봇이 영향 경계에 처음 닿는 축 방향 위치, d(p_{\\text{mouth}}) = \\rho_0")],
                            ["\\Delta_{\\text{mouth}}", t("remaining distance to the goal at the mouth, g_x - p_{\\text{mouth}} > 0",
                                "입구에서 목표까지 남은 거리, g_x - p_{\\text{mouth}} > 0")],
                            ["p_{\\text{deep}}", t("axial position near the closed end where the clamp binds, d(p_{\\text{deep}}) = d_{\\min}",
                                "닫힌 끝 근처에서 clamp가 걸리는 축 방향 위치, d(p_{\\text{deep}}) = d_{\\min}")],
                            ["\\Delta_{\\text{deep}}", t("remaining distance there, still positive because the robot is short of the goal",
                                "그 지점에서 남은 거리. 아직 목표에 못 미쳐 양수다")],
                            ["\\varphi(d_{\\min})", t("the largest FIRAS magnitude, reached when the robot is pressed to the wall",
                                "로봇이 벽에 밀착했을 때 도달하는 FIRAS 최대 크기")],
                            ["d_{\\min}", t("the footprint radius, the closest d can get before clamping",
                                "footprint 반경, clamp 전 d가 도달할 수 있는 최솟값")],
                            ["d_x", t("axial offset to the front-wall cells at p_{\\text{deep}}, positive since the robot is still short of the wall",
                                "p_{\\text{deep}}에서 정면 벽 셀까지의 축 방향 offset, 로봇이 아직 벽 앞이라 양수")],
                        ]}/>
                        <T
                            en={<p>
                                <InlineMath math="G"/> is continuous in <InlineMath math="p_x"/>,
                                because <InlineMath math="\varphi"/> is continuous on{" "}
                                <InlineMath math="[d_{\min},\rho_0]"/> and the geometry varies
                                smoothly. It is positive at{" "}
                                <InlineMath math="p_{\text{mouth}}"/> and negative at{" "}
                                <InlineMath math="p_{\text{deep}}"/>. By the intermediate value
                                theorem some position <InlineMath math="p_x^\ast"/> between them
                                satisfies <InlineMath math="G(p_x^\ast) = 0"/>. There the axial pull
                                and push cancel, and the lateral components are already zero by
                                symmetry. The full resultant therefore vanishes at a point with{" "}
                                <InlineMath math="\Delta(p_x^\ast) > 0"/>, short of the goal.
                                {" "}<InlineMath math="\blacksquare"/>
                            </p>}
                            ko={<p>
                                <InlineMath math="\varphi"/>가{" "}
                                <InlineMath math="[d_{\min},\rho_0]"/>에서 연속이고 기하도 매끄럽게
                                변하므로, <InlineMath math="G"/>는 <InlineMath math="p_x"/>에 대해
                                연속이다. 부호는 <InlineMath math="p_{\text{mouth}}"/>에서 양수,{" "}
                                <InlineMath math="p_{\text{deep}}"/>에서 음수다. 중간값 정리에 따라
                                둘 사이 어떤 위치 <InlineMath math="p_x^\ast"/>에서{" "}
                                <InlineMath math="G(p_x^\ast) = 0"/>이 성립한다. 그 지점에서 축 방향
                                attractive force와 repulsive force가 상쇄되고 옆 성분은 대칭으로 이미 0이다. 따라서 합력은{" "}
                                <InlineMath math="\Delta(p_x^\ast) > 0"/>인 지점, 곧 목표에 못 미친
                                지점에서 0이 된다.
                                {" "}<InlineMath math="\blacksquare"/>
                            </p>}
                        />
                        <p>
                            {t(
                                "The trap comes from the method itself, which keeps no memory of where the robot has been. Koren and Borenstein (1991) list it among the inherent limits of potential field methods, together with the failure to pass between closely spaced obstacles and oscillation near obstacles and in narrow passages. The VFH histogram on the next page is one response from the same authors.",
                                "이 trap situation은 지나온 곳을 기억하지 않는 방법 자체에서 나온다. Koren과 Borenstein(1991)은 이것을 potential field 방법의 내재적 한계로 꼽았다. 촘촘한 장애물 사이를 통과하지 못하는 문제, 장애물 근처와 좁은 통로에서 oscillation하는 문제도 함께 들었다. 다음 페이지의 VFH histogram은 같은 저자들이 내놓은 대안이다.",
                            )}
                        </p>
                    </>
            </Proof>
            <UTrapEquilibrium/>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox runs the same closed-loop simulation as the repository's Python
                    demo in the browser. On <code>pf_trap01</code> the default gains fall into the
                    trap described above: the resultant drops to almost zero and the simulator
                    reports <code>STALLED</code>. Switch to the clutter field and the same
                    controller with the same gains passes between six scattered blocks and reaches
                    the goal. Whether Potential Fields works depends on the environment.
                </p>}
                ko={<p>
                    sandbox는 저장소 python demo와 같은 closed loop 시뮬레이션을 브라우저에서 돌린다.{" "}
                    <code>pf_trap01</code>에서는 기본 gain으로 앞에서 본 local minimum에 빠진다. 합력이 거의
                    0이 되고, 시뮬레이터는 <code>STALLED</code>를 보고한다. clutter preset으로 바꾸면 같은
                    제어기가 같은 gain으로 흩어진 블록 여섯 개 사이를 지나 목표에 닿는다. Potential
                    Fields가 통하는지는 환경에 달려 있다.
                </p>}
            />
            <PotentialFieldsSandbox/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner stores only its parameters and loops once per tick over the result
                    of <code>occupied_within</code>. It keeps no per-episode state, so both
                    versions are short. The full sources are below.
                </p>}
                ko={<p>
                    planner가 저장하는 것은 parameter뿐이고, tick마다{" "}
                    <code>occupied_within</code>의 결과를 한 번 순회한다. episode 단위 상태가 없어
                    두 언어 버전 모두 짧다. 아래에 전체 소스를 실었다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/local_planning/reactive/potential_fields.py",
                            code: potentialFieldsPy,
                            href: `${REPO}/python/navigation/local_planning/reactive/potential_fields.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/local_planning/reactive/potential_fields.cpp",
                            code: potentialFieldsCpp,
                            href: `${REPO}/cpp/src/local_planning/reactive/potential_fields.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete Potential Fields implementation, embedded from the repository sources",
                    "Potential Fields 전체 구현. 저장소 소스를 그대로 불러왔다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    O. Khatib,{" "}
                    <a href="https://doi.org/10.1177/027836498600500106" target="_blank"
                       rel="noopener noreferrer">
                        <em>Real-Time Obstacle Avoidance for Manipulators and Mobile Robots</em>
                    </a>,
                    The International Journal of Robotics Research, 1986.
                </li>
                <li>
                    Y. Koren, J. Borenstein,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.1991.131810" target="_blank"
                       rel="noopener noreferrer">
                        <em>Potential Field Methods and Their Inherent Limitations for Mobile
                            Robot Navigation</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation, 1991.
                </li>
            </ol>
        </>
    )
}

export default PotentialFields
