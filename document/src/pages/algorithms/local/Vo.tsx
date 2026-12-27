import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import VoSandbox from "../../../components/panels/local/vo/VoSandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import voPy from "../../../../../python/navigation/local_planning/velocity/vo.py?raw";
import velocityObstaclePy from "../../../../../python/navigation/local_planning/velocity/_velocity_obstacle.py?raw";
import voHpp from "../../../../../cpp/include/navigation/local_planning/velocity/vo.hpp?raw";
import voCpp from "../../../../../cpp/src/local_planning/velocity/vo.cpp?raw";
import velocityObstacleHpp from "../../../../../cpp/include/navigation/local_planning/velocity/velocity_obstacle.hpp?raw";
import velocityObstacleCpp from "../../../../../cpp/src/local_planning/velocity/velocity_obstacle.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 유도 블록 -- DWA/VFH 등 다른 local planner 페이지의 Proof 관례를 그대로 따른다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Vo = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    DWA and VFH judge safety from the obstacles around the robot at this instant. Neither
                    models where a moving obstacle will <em>be</em> a moment from now. A pedestrian or another
                    robot is treated as a static obstacle that happens to have moved the next time it is sensed. Velocity
                    Obstacles (VO), introduced by Paolo Fiorini and Zvi Shiller in 1998, asks a different
                    question: which of the robot's velocities, if held for a few seconds, lead to a collision
                    with something that is also moving? The answer is a region in velocity space. Reciprocal
                    Velocity Obstacles (RVO) and ORCA, covered on the next pages, build on this same velocity
                    obstacle.
                </p>}
                ko={<p>
                    DWA와 VFH는 지금 이 순간 로봇 주변에 있는 장애물로 안전을 판단한다. 움직이는 장애물이 잠시 후{" "}
                    <em>어디에</em> 있을지는 고려하지 않는다. 보행자나 다른 로봇은 다음에 감지했을 때 위치가
                    바뀐 정적 장애물로 취급될 뿐이다. Paolo Fiorini와 Zvi Shiller가 1998년에 발표한 Velocity Obstacle(VO)은
                    질문을 바꾼다. 로봇이 어떤 속도를 몇 초간 유지하면 움직이는 물체와 충돌하게 되는가? 그 답은 속도
                    공간의 한 영역으로 나타난다. 이어지는 페이지의 Reciprocal Velocity Obstacle(RVO)과 ORCA도 이
                    velocity obstacle을 바탕으로 한다.
                </p>}
            />

            <h2>{t("The Velocity Obstacle", "Velocity obstacle의 정의")}</h2>
            <T
                en={<p>
                    Take one nearby obstacle: a disc of radius <InlineMath math="r_o"/> at
                    position <InlineMath math="p_o"/>, moving at velocity <InlineMath math="v_o"/>. A stationary
                    wall cell has <InlineMath math="v_o = 0"/>. As is usual with a Minkowski sum, grow the
                    obstacle by the robot's radius and shrink the robot to a point. The question becomes: which
                    of the robot's absolute velocities <InlineMath math="v"/>, held
                    for <InlineMath math="\tau"/> seconds, bring the point inside the grown disc as that disc
                    moves? These velocities form a truncated cone in velocity space. Its apex is at the
                    obstacle's velocity <InlineMath math="v_o"/>, because two bodies moving at the same velocity
                    never get closer. From there the cone opens along the bearing to the obstacle:
                </p>}
                ko={<p>
                    근처의 obstacle 하나를 생각한다. 위치 <InlineMath math="p_o"/>에서 속도{" "}
                    <InlineMath math="v_o"/>로 움직이는, 반경 <InlineMath math="r_o"/>인 원판이다. 정지한 벽 셀은{" "}
                    <InlineMath math="v_o = 0"/>이다. Minkowski 합을 쓸 때처럼 obstacle을 로봇 반경만큼 키우고
                    로봇을 점으로 줄인다. 그러면 문제는 로봇의 절대 속도 <InlineMath math="v"/> 중 어느 것을{" "}
                    <InlineMath math="\tau"/>초 동안 유지하면, 커진 원판이 움직이는 동안 그 안으로 들어가게 되는지로
                    바뀐다. 이런 속도들은 속도 공간에서 끝이 잘린 cone(truncated cone)을 이룬다. apex는 obstacle의
                    속도 <InlineMath math="v_o"/>에 있다. 같은 속도로 움직이는 둘은 가까워지지 않기 때문이다. cone은
                    여기서 obstacle 방향으로 벌어진다:
                </p>}
            />
            <BlockMath math="\sin\phi = \frac{r_o + r_{\text{self}}}{\lVert p_o - p_{\text{self}} \rVert}"/>
            <T
                en={<Terms items={[
                    ["\\phi", "the cone's half-angle, i.e. how wide the velocity obstacle opens from its apex"],
                    ["r_o,\\ r_{\\text{self}}", "the obstacle's radius and the robot's radius. Their sum is the combined (Minkowski) radius"],
                    ["p_o,\\ p_{\\text{self}}", "world positions of the obstacle and the robot. Their difference sets the cone's axis"],
                ]}/>}
                ko={<Terms items={[
                    ["\\phi", "cone의 half-angle. velocity obstacle이 apex에서 벌어지는 정도"],
                    ["r_o,\\ r_{\\text{self}}", "obstacle의 반경과 로봇의 반경. 둘의 합이 결합(Minkowski) 반경이다"],
                    ["p_o,\\ p_{\\text{self}}", "obstacle과 로봇의 world 위치. 두 위치의 차가 cone의 축 방향을 정한다"],
                ]}/>}
            />
            <T
                en={<p>
                    The time window is finite for a reason. Without a limit, distant obstacles that will not
                    matter for minutes would forbid a large share of all directions. The cone is therefore
                    truncated at <InlineMath math="\tau"/> seconds. Pointing toward the obstacle is not enough to
                    count as a violation. The approach speed must also be high enough to close the gap within that
                    time. The true truncation boundary is an arc. This implementation approximates it with a
                    straight line:
                </p>}
                ko={<p>
                    시간 범위는 유한하게 잡는다. 제한이 없으면 몇 분 뒤에나 문제가 될 먼 장애물 때문에 많은 방향이
                    금지된다. 그래서 cone을 <InlineMath math="\tau"/>초에서 자른다. 속도의 방향이 cone 안에 있어도 그
                    시간 안에 간격을 다 좁힐 만큼 빠를 때만 위반으로 본다. 실제로 잘린 경계는 arc이지만 이 구현은
                    직선으로 근사한다:
                </p>}
            />
            <BlockMath math="w_{\parallel} \ge \frac{d - r_o - r_{\text{self}}}{\tau}"/>
            <T
                en={<Terms items={[
                    ["w_{\\parallel}", <>the component of the relative velocity <InlineMath math="v - v_o"/> along the
                        bearing to the obstacle, i.e. how fast the gap closes</>],
                    ["d", <>current distance <InlineMath math="\lVert p_o - p_{\text{self}} \rVert"/> between centers</>],
                    ["r_o,\\ r_{\\text{self}}", "as above. Subtracting their sum leaves the gap between the surfaces"],
                    ["\\tau", "the time horizon. Only approach speeds that can cause a collision within this many seconds count as violations"],
                ]}/>}
                ko={<Terms items={[
                    ["w_{\\parallel}", <>상대 속도 <InlineMath math="v - v_o"/>의 obstacle 방향 성분. 간격이 좁혀지는
                        속도다</>],
                    ["d", <>두 중심 사이의 현재 거리 <InlineMath math="\lVert p_o - p_{\text{self}} \rVert"/></>],
                    ["r_o,\\ r_{\\text{self}}", "위와 동일. 거리에서 둘의 합을 빼면 표면 사이의 간격이 된다"],
                    ["\\tau", "time horizon. 이 시간 안에 충돌할 만큼 빠른 접근만 위반으로 본다"],
                ]}/>}
            />
            <T
                en={<p>
                    A velocity is admissible only if it lies outside the cone of <em>every</em> nearby obstacle.
                    There is one cone per obstacle B, written VO(A|B). Every tick, the planner picks the
                    admissible velocity closest to the one the robot would prefer.
                </p>}
                ko={<p>
                    로봇의 속도는 근처 <em>모든</em> obstacle의 cone 밖에 있어야 admissible하다. cone은 obstacle
                    B마다 하나씩 있고 VO(A|B)로 쓴다. planner는 매 tick admissible한 속도 중에서 로봇이 원하는
                    속도에 가장 가까운 것을 고른다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Cost per tick: <InlineMath math="O(m \cdot n_s)"/></strong>, for{" "}
                        <InlineMath math="m"/> obstacles (neighbors plus occupied cells) within{" "}
                        <InlineMath math="\text{neighbor\_dist}"/> and <InlineMath math="n_s"/>{" "}
                        sampled candidate velocities. Building one cone per obstacle
                        is <InlineMath math="O(m)"/>, and checking every candidate against every cone
                        is <InlineMath math="O(m \cdot n_s)"/>.</li>
                    <li><strong>Deterministic, but not exhaustive.</strong> Candidates come from a fixed polar
                        grid of speeds and bearings, with no random sampling. An admissible velocity that falls
                        between grid points is missed, so the grid resolution has to be tuned.</li>
                    <li><strong>No jitter in free space.</strong> Candidate 0
                        is <InlineMath math="v_{\text{pref}}"/> itself, with cost 0 when nothing is in the way. An
                        unobstructed robot therefore heads straight for the goal, unaffected by the sampling
                        grid.</li>
                    <li><strong>Assumes the obstacle keeps its velocity.</strong> The cone's apex is the
                        obstacle's <em>current</em> velocity, assumed constant for
                        all <InlineMath math="\tau"/> seconds. This is true for a wall. For another agent that is
                        also avoiding <em>this</em> robot it is false, and both sides make the same mistake. That
                        causes the failure mode described below.</li>
                    <li><strong>No completeness or optimality guarantee.</strong> VO returns the admissible grid
                        candidate closest to <InlineMath math="v_{\text{pref}}"/> in the current tick. It does not
                        guarantee reaching the goal. Unlike DWA it has no clearance term, so the only margin is the
                        one implied by <InlineMath math="\tau"/> and the combined radius.</li>
                </ul>}
                ko={<ul>
                    <li><strong>tick당 비용 <InlineMath math="O(m \cdot n_s)"/></strong>.{" "}
                        <InlineMath math="\text{neighbor\_dist}"/> 이내의 obstacle(이웃과 occupied cell)이{" "}
                        <InlineMath math="m"/>개, 후보 속도가 <InlineMath math="n_s"/>개라고 하자. obstacle마다
                        cone을 하나씩 만드는 데 <InlineMath math="O(m)"/>, 모든 후보를 모든 cone과 대조하는 데{" "}
                        <InlineMath math="O(m \cdot n_s)"/>가 든다.</li>
                    <li><strong>결정적이지만 전수 탐색은 아니다.</strong> 후보는 속력과 방향으로 만든 고정된 극좌표
                        grid에서 나오며 난수를 쓰지 않는다. grid point 사이에 있는 admissible 속도는 찾지 못하므로 grid
                        해상도를 튜닝해야 한다.</li>
                    <li><strong>열린 공간에서는 jitter가 없다.</strong> 후보 0이{" "}
                        <InlineMath math="v_{\text{pref}}"/> 자신이고, 막는 것이 없으면 비용이 0이다. 그래서 장애물이
                        없으면 로봇은 sample grid의 영향을 받지 않고 goal을 향해 곧장 간다.</li>
                    <li><strong>obstacle이 속도를 유지한다고 가정한다.</strong> cone의 apex는 obstacle의{" "}
                        <em>현재</em> 속도이고, 이 속도가 <InlineMath math="\tau"/>초 내내 그대로라고 본다. 벽에
                        대해서는 맞는 가정이다. 하지만 상대도 <em>이</em> 로봇을 피하고 있는 agent라면 틀린 가정이고,
                        양쪽이 같은 잘못을 한다. 아래에서 다룰 실패 모드가 여기서 생긴다.</li>
                    <li><strong>completeness도 최적성도 보장하지 않는다.</strong> VO는 현재 tick의 grid에서{" "}
                        <InlineMath math="v_{\text{pref}}"/>에 가장 가까운 admissible 후보를 고를 뿐이고, goal에
                        도달한다는 보장은 없다. DWA와 달리 clearance 항이 없어서, 여유는{" "}
                        <InlineMath math="\tau"/>와 combined radius에서 나오는 만큼뿐이다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Every tick starts fresh. The planner gathers the current obstacles, computes a preferred
                    velocity toward the goal, and scans a fixed candidate grid for the admissible velocity closest
                    to it. Nothing from the search carries over from the previous tick.
                </p>}
                ko={<p>
                    매 tick 새로 시작한다. 현재의 obstacle을 모으고, goal을 향하는 preferred velocity를 계산한 뒤, 고정된 후보
                    grid를 훑어 preferred velocity에 가장 가까운 admissible 속도를 찾는다. 이전 tick의 탐색에서 이어지는 것은
                    없다.
                </p>}
            />
            <Pseudocode code={`statics ← occupied_cells_within(neighbor_dist) as velocity-0 obstacles     # 1
obstacles ← neighbors + statics                                            # 2
v_pref ← toward(goal), capped at max_speed, tapered near goal              # 3
cones ← [truncated_vo_cone(o.pos − pos, r_self + o.r, o.velocity, tau)     # 4
         for o in obstacles if dist(o.pos, pos) < neighbor_dist + o.r]
candidates ← [v_pref] + polar_grid(max_speed, speed_samples, angle_samples) # 5
best ← v_pref, best_cost ← ∞                                               # 6
for v in candidates:                                                        # 7
    violated ← any(in_velocity_obstacle(v, c) for c in cones)
    cost ← dist(v, v_pref) + (PENALTY if violated else 0)                  # 8
    if cost < best_cost: best, best_cost ← v, cost                         # 9
return velocity_to_command(best, theta, max_omega, heading_gain)           # 10`}/>
            <T
                en={<ol>
                    <li>Static obstacles need no separate code path. Every occupied cell within sensing range
                        becomes a <InlineMath math="\text{DynamicObstacle}"/> with zero velocity.</li>
                    <li>Neighbors (other agents) and static obstacles are concatenated. The cone construction and
                        the scan below treat them identically.</li>
                    <li>The preferred velocity points straight at the goal at full speed. Within{" "}
                        <InlineMath math="\text{max\_speed}"/> meters of the goal it decreases linearly, so the
                        robot settles at the goal instead of orbiting it.</li>
                    <li>Build one truncated cone per obstacle in range, using the geometry derived above with the
                        apex at the obstacle's velocity.</li>
                    <li>The candidate grid is fixed. <InlineMath math="v_{\text{pref}}"/> comes first, followed by a
                        polar sweep with speed in the outer loop and angle in the inner loop. Without random
                        sampling, the same scene always produces the same choice.</li>
                    <li>The best cost starts at infinity, so the first candidate,{" "}
                        <InlineMath math="v_{\text{pref}}"/>, is always recorded. If it violates no cone its cost is
                        0, and no later candidate can beat it.</li>
                    <li>Every candidate is checked against all cones and scored independently of the others.</li>
                    <li>The cost is the distance to <InlineMath math="v_{\text{pref}}"/>, plus a fixed penalty if the
                        candidate violates any cone. The penalty is large enough that an admissible candidate always
                        beats a violating one. A violating velocity is chosen only when <em>every</em> sampled
                        velocity violates some cone.</li>
                    <li>The strict less-than means that, at equal cost, the earlier candidate is kept. Together with
                        the fixed order from step 5, this makes tie-breaking reproducible.</li>
                    <li>The chosen absolute velocity is converted to a differential-drive command with the same
                        heading law as Potential Fields and VFH. The robot turns toward the velocity's direction, and
                        its magnitude becomes the speed cap.</li>
                </ol>}
                ko={<ol>
                    <li>정적 장애물을 따로 처리하지 않는다. 감지 범위 안의 모든 occupied cell을 속도가 0인{" "}
                        <InlineMath math="\text{DynamicObstacle}"/>로 바꾼다.</li>
                    <li>이웃(다른 agent)과 정적 obstacle을 이어 붙인다. 이후의 cone 구성과 스캔은 둘을 똑같이
                        다룬다.</li>
                    <li>preferred velocity는 goal을 똑바로 향하고 크기는 최고 속도다. goal까지{" "}
                        <InlineMath math="\text{max\_speed}"/>미터 이내로 들어오면 선형으로 줄어들어, 로봇이 goal
                        주위를 맴돌지 않고 멈춘다.</li>
                    <li>범위 안의 obstacle마다 truncated cone을 하나씩 만든다. 위에서 본 기하를 그대로 쓰며 apex는
                        obstacle의 속도에 있다.</li>
                    <li>후보 grid는 고정돼 있다. <InlineMath math="v_{\text{pref}}"/>가 맨 앞에 오고, 그다음은 속력을
                        바깥 루프로, 각도를 안쪽 루프로 도는 극좌표 grid다. 난수를 쓰지 않으므로 같은 장면에서는 항상
                        같은 선택이 나온다.</li>
                    <li>최소 비용을 무한대로 초기화하므로 첫 후보인 <InlineMath math="v_{\text{pref}}"/>는 반드시
                        기록된다. 이 후보가 어떤 cone도 위반하지 않으면 비용이 0이라 뒤의 어떤 후보도 이기지
                        못한다.</li>
                    <li>후보마다 모든 cone과 대조하고, 다른 후보와 무관하게 채점한다.</li>
                    <li>비용은 <InlineMath math="v_{\text{pref}}"/>까지의 거리이고, cone을 하나라도 위반하면 고정
                        penalty를 더한다. penalty가 충분히 커서 admissible한 후보는 항상 위반 후보를 이긴다. 위반하는
                        속도가 선택되는 것은 sample로 뽑은 <em>모든</em> 속도가 어떤 cone이든 위반할 때뿐이다.</li>
                    <li>부등호가 엄격하므로 비용이 같으면 먼저 나온 후보가 유지된다. 5단계의 고정된 순서와 함께 동점
                        처리를 재현 가능하게 만든다.</li>
                    <li>고른 절대 속도를 Potential Fields, VFH와 같은 조향 법칙으로 differential drive 명령으로 바꾼다. 로봇은
                        그 속도의 방향으로 돌고, 속도의 크기가 속력의 상한이 된다.</li>
                </ol>}
            />
            <T
                en={<p>
                    The half-angle used in step 4 comes from a right triangle with a tangent line. RVO and ORCA use
                    the same combined-radius geometry, so it is worth deriving once here.
                </p>}
                ko={<p>
                    4단계에서 쓴 cone의 half-angle은 접선이 만드는 직각삼각형에서 나온다. RVO와 ORCA도 같은 combined radius
                    기하를 쓰므로 여기서 한 번 유도해 둔다.
                </p>}
            />
            <Proof title={t("Derivation (tangent half-angle of the truncated cone)", "유도 (truncated cone의 접선 half-angle)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Put the robot at the origin. The obstacle is then at relative
                            position <InlineMath math="\text{rel} = p_o - p_{\text{self}}"/>, at
                            distance <InlineMath math="d = \lVert \text{rel} \rVert"/>. The grown
                            disc has combined radius <InlineMath math="r = r_o + r_{\text{self}}"/>. The
                            boundary rays of the cone are the two lines through the origin tangent to that disc.
                        </p>
                        <BlockMath math="\sin\phi = \frac{r}{d}"/>
                        <Terms items={[
                            ["\\phi", "half-angle between the cone's axis and either tangent boundary"],
                            ["r", "combined radius, equal to the perpendicular distance from the disc's center to the tangent line"],
                            ["d", "distance from the robot (origin) to the obstacle's center"],
                        ]}/>
                        <p>
                            The radius drawn to the point of tangency is perpendicular to the tangent line. The
                            triangle formed by the origin, the disc center, and the tangent point therefore has a
                            right angle at the tangent point, hypotenuse <InlineMath math="d"/>, and opposite
                            side <InlineMath math="r"/>. The cosine follows from the same triangle. As long as the
                            obstacle is outside the combined radius, <InlineMath math="\phi \in [0, \pi/2]"/>, so the
                            non-negative root applies:
                        </p>
                        <BlockMath math="\cos\phi = \sqrt{1 - \sin^2\phi} = \sqrt{1 - \frac{r^2}{d^2}}"/>
                        <Terms items={[
                            ["\\phi,\\ r,\\ d", "as above"],
                        ]}/>
                        <p>
                            The axis is the unit bearing <InlineMath math="u = \text{rel}/d"/>.
                            Rotating <InlineMath math="u"/> by <InlineMath math="\pm\phi"/> gives the two tangent
                            directions. Since the sine and cosine of <InlineMath math="\phi"/> are already known, the
                            rotation can be written directly without computing the angle:
                        </p>
                        <BlockMath math="\begin{gathered} \text{left} = (u_x\cos\phi - u_y\sin\phi,\ u_x\sin\phi + u_y\cos\phi), \\[6pt] \text{right} = (u_x\cos\phi + u_y\sin\phi,\ -u_x\sin\phi + u_y\cos\phi) \end{gathered}"/>
                        <Terms items={[
                            ["\\text{left},\\ \\text{right}", "unit vectors along the cone's two boundary rays, from the apex"],
                            ["u_x,\\ u_y", "components of the unit bearing u toward the obstacle"],
                            ["\\phi", "the half-angle derived above"],
                        ]}/>
                        <p>
                            If the obstacle already overlaps the robot's disc (<InlineMath math="d \le r"/>), this
                            right triangle does not exist. There is no external tangent line and no cone to build.
                            The pair is already in collision, so every relative velocity counts as a violation and no
                            admissible velocity is left to choose. In that state the implementation commands a
                            standstill without building any cones, and the simulator ends the episode as
                            COLLISION. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>설정.</strong> 로봇을 원점에 둔다. obstacle은 상대 위치{" "}
                            <InlineMath math="\text{rel} = p_o - p_{\text{self}}"/>, 거리{" "}
                            <InlineMath math="d = \lVert \text{rel} \rVert"/>에 있다. 커진 원판의 combined radius는{" "}
                            <InlineMath math="r = r_o + r_{\text{self}}"/>다. cone의 두 경계 반직선은 원점을 지나
                            이 원판에 접하는 두 직선이다.
                        </p>
                        <BlockMath math="\sin\phi = \frac{r}{d}"/>
                        <Terms items={[
                            ["\\phi", "cone의 축과 접선 경계 사이의 각"],
                            ["r", "combined radius. 원판 중심에서 접선까지의 수직 거리와 같다"],
                            ["d", "로봇(원점)에서 obstacle 중심까지의 거리"],
                        ]}/>
                        <p>
                            접점으로 그은 반지름은 접선과 수직이다. 따라서 원점, 원판 중심, 접점이 이루는 삼각형은
                            접점에서 직각이고, 빗변이 <InlineMath math="d"/>, 대변이 <InlineMath math="r"/>이다.
                            코사인도 같은 삼각형에서 나온다. obstacle이 combined radius 밖에 있으면{" "}
                            <InlineMath math="\phi \in [0, \pi/2]"/>이므로 음이 아닌 근을 취한다:
                        </p>
                        <BlockMath math="\cos\phi = \sqrt{1 - \sin^2\phi} = \sqrt{1 - \frac{r^2}{d^2}}"/>
                        <Terms items={[
                            ["\\phi,\\ r,\\ d", "위와 동일"],
                        ]}/>
                        <p>
                            축은 obstacle을 향하는 단위 벡터 <InlineMath math="u = \text{rel}/d"/>다.{" "}
                            <InlineMath math="u"/>를 <InlineMath math="\pm\phi"/>만큼 회전하면 두 접선 방향이 된다.{" "}
                            <InlineMath math="\phi"/>의 사인과 코사인을 이미 알고 있으므로 각도를 계산하지 않고 회전을
                            바로 쓸 수 있다:
                        </p>
                        <BlockMath math="\begin{gathered} \text{left} = (u_x\cos\phi - u_y\sin\phi,\ u_x\sin\phi + u_y\cos\phi), \\[6pt] \text{right} = (u_x\cos\phi + u_y\sin\phi,\ -u_x\sin\phi + u_y\cos\phi) \end{gathered}"/>
                        <Terms items={[
                            ["\\text{left},\\ \\text{right}", "apex에서 뻗는 cone의 두 경계 반직선 방향의 단위 벡터"],
                            ["u_x,\\ u_y", "obstacle을 향한 단위 방위 u의 성분"],
                            ["\\phi", "위에서 유도한 half-angle"],
                        ]}/>
                        <p>
                            obstacle이 이미 로봇의 원판과 겹치면(<InlineMath math="d \le r"/>) 이 직각삼각형이
                            존재하지 않는다. 바깥 접선이 없으니 cone도 만들 수 없다. 이미 충돌한 상태이므로 어떤 상대
                            속도도 위반이고, 고를 수 있는 admissible 속도가 없다. 구현은 이 상태에서 cone을 만들지 않고
                            정지를 명령하며, 시뮬레이터는 에피소드를 COLLISION으로 끝낸다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Oscillation Between Reacting Agents", "상호 회피의 oscillation")}</h2>
            <T
                en={<p>
                    The cone assumes that the obstacle will keep its current velocity. For a wall this does no
                    harm. It is false for another VO-driven agent, which at the same moment is making the same
                    assumption about <em>this</em> robot. Consider two such agents on a perfectly symmetric head-on
                    course.
                </p>}
                ko={<p>
                    cone은 obstacle이 지금 속도를 그대로 유지한다고 가정한다. 벽이라면 문제가 없다. 하지만 상대가 VO로
                    움직이는 agent라면 틀린 가정이다. 상대도 같은 순간 <em>이</em> 로봇에 대해 똑같은 가정을 하고
                    있기 때문이다. 이런 agent 둘이 완전히 대칭인 정면 코스에서 만난다고 하자.
                </p>}
            />
            <Proof title={t("Why a symmetric encounter oscillates instead of settling", "대칭 마주침이 정착 대신 oscillation하는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Two agents A and B have identical parameters and are placed
                            point-symmetrically about the midpoint between them. Each{" "}
                            <InlineMath math="v_{\text{pref}}"/> points straight at the other's start. At
                            tick <InlineMath math="t"/>, suppose both are still moving
                            at <InlineMath math="v_{\text{pref}}"/> along the straight line.
                        </p>
                        <BlockMath math="\text{cone}_A^{(t)} = \text{cone}(\text{apex} = v_B^{(t)}), \qquad \text{cone}_B^{(t)} = \text{cone}(\text{apex} = v_A^{(t)})"/>
                        <Terms items={[
                            ["\\text{cone}_A^{(t)}", "A's velocity obstacle at tick t, as computed from B's current velocity"],
                            ["v_A^{(t)},\\ v_B^{(t)}", "A's and B's actual velocities at tick t"],
                        ]}/>
                        <p>
                            By symmetry, <InlineMath math="v_A^{(t)} = -v_B^{(t)}"/> while both are on the straight
                            line, with equal speed and opposite heading. The two cones are symmetric in the same way.
                            Each agent's <InlineMath math="v_{\text{pref}}"/> lies on the axis of its own cone and
                            violates it, so the straight line is blocked for both agents at once.
                        </p>
                        <p>
                            <strong>Tick t + 1.</strong> Both scan symmetric candidate sets with the same cost
                            function <InlineMath math="\text{dist}(v, v_{\text{pref}})"/>, so both pick the evasive
                            candidate on the same relative side, for example each to its own right. They appear to
                            coordinate, but only because they solve the same geometry.
                        </p>
                        <BlockMath math="v_A^{(t+1)} \ne v_{\text{pref}}, \qquad v_B^{(t+1)} \ne v_{\text{pref}}, \qquad v_A^{(t+1)} = -v_B^{(t+1)}"/>
                        <Terms items={[
                            ["v_A^{(t+1)},\\ v_B^{(t+1)}", "the avoidance velocities each agent chooses for tick t+1"],
                        ]}/>
                        <p>
                            <strong>Tick t + 2.</strong> At the next step, each agent rebuilds its cone with the
                            apex at the <em>other's new velocity</em>, which now points off to the side. From this
                            apex, the <InlineMath math="v_{\text{pref}}"/> that was blocked one tick ago is no longer
                            inside the cone:
                        </p>
                        <BlockMath math="v_{\text{pref}} \notin \text{cone}_A(\text{apex} = v_B^{(t+1)}), \qquad v_{\text{pref}} \notin \text{cone}_B(\text{apex} = v_A^{(t+1)})"/>
                        <p>
                            Both agents therefore return to the collision line, and
                            tick <InlineMath math="t+2"/> repeats the situation of tick <InlineMath math="t"/>, and
                            the oscillation continues. VO's apex rule does not account for the
                            fact that the other agent's avoidance was itself a <em>reaction</em>, so the cycle repeats
                            until the positions change enough for the cones to stop
                            blocking. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            The Reciprocal Velocity Obstacle of van den Berg, Lin and Manocha (2008) addresses this
                            problem. It is covered on the next page.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>설정.</strong> agent A와 B는 파라미터가 같고 둘 사이의 중점에 대해 점대칭인
                            위치에 있다. 각자의 <InlineMath math="v_{\text{pref}}"/>는 상대의 시작점을 똑바로
                            향한다. tick <InlineMath math="t"/>에서 둘 다 아직 직선을 따라{" "}
                            <InlineMath math="v_{\text{pref}}"/>로 움직이고 있다고 하자.
                        </p>
                        <BlockMath math="\text{cone}_A^{(t)} = \text{cone}(\text{apex} = v_B^{(t)}), \qquad \text{cone}_B^{(t)} = \text{cone}(\text{apex} = v_A^{(t)})"/>
                        <Terms items={[
                            ["\\text{cone}_A^{(t)}", "tick t에서 A의 velocity obstacle. B의 현재 속도로 계산한다"],
                            ["v_A^{(t)},\\ v_B^{(t)}", "tick t에서 A와 B의 실제 속도"],
                        ]}/>
                        <p>
                            대칭이므로 둘 다 직선 위에 있는 동안에는 <InlineMath math="v_A^{(t)} = -v_B^{(t)}"/>
                            이다. 속력은 같고 heading은 반대다. 두 cone도 같은 방식으로 대칭이다. 각 agent의{" "}
                            <InlineMath math="v_{\text{pref}}"/>는 자기 cone의 축 위에 있어 그 cone을 위반한다. 즉
                            직선 진행이 두 agent 모두에게 동시에 막힌다.
                        </p>
                        <p>
                            <strong>tick t + 1.</strong> 둘은 대칭인 후보들을 같은 비용 함수{" "}
                            <InlineMath math="\text{dist}(v, v_{\text{pref}})"/>로 훑으므로, 자기 기준으로 같은
                            쪽(예를 들어 각자 오른쪽)의 회피 후보를 고른다. 서로 조율한 것처럼 보이지만 통신은 없고,
                            같은 기하 문제를 풀었을 뿐이다.
                        </p>
                        <BlockMath math="v_A^{(t+1)} \ne v_{\text{pref}}, \qquad v_B^{(t+1)} \ne v_{\text{pref}}, \qquad v_A^{(t+1)} = -v_B^{(t+1)}"/>
                        <Terms items={[
                            ["v_A^{(t+1)},\\ v_B^{(t+1)}", "tick t+1에 각 agent가 실행하기로 한 회피 속도"],
                        ]}/>
                        <p>
                            <strong>tick t + 2.</strong> 다음 단계에서 각 agent는 <em>상대의 새 속도</em>를 apex로 삼아
                            cone을 다시 만든다. 이 속도는 이제 옆으로 비켜나 있다. 새 apex를 기준으로 하면 한 tick 전에
                            막혀 있던 <InlineMath math="v_{\text{pref}}"/>가 더는 cone 안에 있지 않다:
                        </p>
                        <BlockMath math="v_{\text{pref}} \notin \text{cone}_A(\text{apex} = v_B^{(t+1)}), \qquad v_{\text{pref}} \notin \text{cone}_B(\text{apex} = v_A^{(t+1)})"/>
                        <p>
                            그래서 둘 다 충돌 직선으로 되돌아가고, tick <InlineMath math="t+2"/>는 tick{" "}
                            <InlineMath math="t"/>의 상황을 반복한다. 이후에도 oscillation이 이어진다. VO의
                            apex 규칙은 상대의 회피가 <em>반응</em>이었다는 사실을 반영하지 않는다. 그래서 위치가
                            충분히 바뀌어 cone이 더는 막지 않을 때까지 이 순환이 반복된다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            van den Berg, Lin, Manocha가 2008년에 발표한 Reciprocal Velocity Obstacle이 이 문제를
                            다룬다. 다음 페이지에서 설명한다.
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<p>
                    The head-on preset below places two agents on a nearly symmetric course with a small lateral
                    offset. In the ego inset, the chosen velocity (solid) swings away from the preferred one
                    (dashed) and back several times as the agents close in. They pass with a gap of only about 2 cm.
                </p>}
                ko={<p>
                    아래의 head-on preset은 옆으로 조금 어긋난, 거의 대칭인 코스에 agent 둘을 놓는다. 둘이 가까워지면
                    ego inset의 선택 속도(실선)가 preferred velocity(파선)에서 벗어났다가 돌아오기를 몇 번 반복한다. 둘은 약
                    2cm의 간격만 두고 스쳐 지나간다.
                </p>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The crossing preset has one planner-driven agent and one scripted mover that never yields, so
                    any avoidance is up to the planner. With the default settings the two pass more than 1.6 m
                    apart and the planner keeps its preferred velocity. The head-on preset is the nearly symmetric
                    two-agent course described above. Watch the cone in the ego inset block the preferred velocity
                    again and again before the two agents pass.
                </p>}
                ko={<p>
                    crossing preset에는 planner로 움직이는 agent 하나와, 정해진 속도로만 움직이며 양보하지 않는 mover
                    하나가 있다. 피해야 한다면 planner가 피해야 한다. 기본 설정에서는 둘이 1.6m 넘게 떨어져 지나가므로
                    planner가 preferred velocity를 그대로 유지한다. head-on preset은 위에서 설명한 거의 대칭인 두 agent 코스다.
                    둘이 지나치기 전까지 ego inset의 cone이 preferred velocity를 반복해서 막는 모습을 볼 수 있다.
                </p>}
            />
            <VoSandbox/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    <InlineMath math="\text{vo.py}"/> and <InlineMath math="\text{vo.cpp}"/> only set up the
                    parameters and place each cone's apex at the obstacle's velocity. The cone geometry, candidate
                    grid, and penalized cost scan are in <InlineMath math="\text{\_velocity\_obstacle.py}"/>{" "}
                    and <InlineMath math="\text{velocity\_obstacle.cpp}"/>, shared with RVO.
                </p>}
                ko={<p>
                    <InlineMath math="\text{vo.py}"/>와 <InlineMath math="\text{vo.cpp}"/>는 파라미터를 읽고 각
                    cone의 apex를 obstacle의 속도에 두는 일만 한다. cone 기하, 후보 grid, penalty를 포함한 비용 스캔은{" "}
                    <InlineMath math="\text{\_velocity\_obstacle.py}"/>와{" "}
                    <InlineMath math="\text{velocity\_obstacle.cpp}"/>에 있으며 RVO와 공유한다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/local_planning/velocity/vo.py",
                                code: voPy,
                                href: `${REPO}/python/navigation/local_planning/velocity/vo.py`,
                            },
                            {
                                name: "python/navigation/local_planning/velocity/_velocity_obstacle.py",
                                code: velocityObstaclePy,
                                href: `${REPO}/python/navigation/local_planning/velocity/_velocity_obstacle.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/navigation/local_planning/velocity/vo.hpp",
                                code: voHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/velocity/vo.hpp`,
                            },
                            {
                                name: "cpp/src/local_planning/velocity/vo.cpp",
                                code: voCpp,
                                href: `${REPO}/cpp/src/local_planning/velocity/vo.cpp`,
                            },
                            {
                                name: "cpp/include/navigation/local_planning/velocity/velocity_obstacle.hpp",
                                code: velocityObstacleHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/velocity/velocity_obstacle.hpp`,
                            },
                            {
                                name: "cpp/src/local_planning/velocity/velocity_obstacle.cpp",
                                code: velocityObstacleCpp,
                                href: `${REPO}/cpp/src/local_planning/velocity/velocity_obstacle.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "The cone geometry, candidate grid, and VO's rule of placing the apex at the obstacle's velocity, embedded from the repository sources",
                    "cone 기하, 후보 grid, apex를 obstacle의 속도에 두는 VO 규칙. 저장소 소스를 그대로 불러온 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    P. Fiorini, Z. Shiller,{" "}
                    <a href="https://doi.org/10.1177/027836499801700706" target="_blank" rel="noopener noreferrer">
                        <em>Motion Planning in Dynamic Environments Using Velocity Obstacles</em>
                    </a>, The International Journal of Robotics Research, vol. 17, no. 7, pp. 760–772, 1998.
                </li>
            </ol>
        </>
    )
}

export default Vo
