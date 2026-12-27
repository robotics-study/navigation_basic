import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import OrcaSandbox from "../../../components/panels/local/orca/OrcaSandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import orcaPy from "../../../../../python/navigation/local_planning/velocity/orca.py?raw";
import velocityObstaclePy from "../../../../../python/navigation/local_planning/velocity/_velocity_obstacle.py?raw";
import orcaHpp from "../../../../../cpp/include/navigation/local_planning/velocity/orca.hpp?raw";
import orcaCpp from "../../../../../cpp/src/local_planning/velocity/orca.cpp?raw";
import velocityObstacleHpp from "../../../../../cpp/include/navigation/local_planning/velocity/velocity_obstacle.hpp?raw";
import velocityObstacleCpp from "../../../../../cpp/src/local_planning/velocity/velocity_obstacle.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Orca = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    VO and RVO describe the velocities that lead to a collision with cones and then sample a finite candidate
                    grid. Outside several cones the allowed region is nonconvex, which makes the closest allowed
                    point hard to compute directly. Sampling is a trade-off. A coarse grid is cheap but jitters, a
                    fine grid is smoother but costs more, and neither gives the exact answer. Optimal Reciprocal
                    Collision Avoidance (ORCA), published by Jur van den Berg, Stephen Guy, Ming Lin and Dinesh
                    Manocha in 2011, replaces each cone with one half-plane per obstacle, with the avoidance already
                    split between the two agents. The allowed region becomes convex, and a linear program solves the
                    problem exactly. ORCA is still a reactive method that chooses one velocity per tick. Planning the
                    full paths of a whole fleet in advance is the subject of a different
                    field, <strong>multi-agent planning</strong>.
                </p>}
                ko={<p>
                    VO와 RVO는 금지된 속도를 cone으로 나타낸 뒤 유한한 후보 grid를 sample로 뽑는다. 여러 cone을 제외하고 남은
                    영역은 nonconvex라, 그 안에서 가장 가까운 점을 바로 계산하기 어렵기 때문이다. sample을 쓰면 타협이
                    필요하다. grid가 성기면 계산은 싸지만 떨리고, 촘촘하면 매끄럽지만 비싸다. 어느 쪽도 정확한 답은 아니다.
                    Jur van den Berg, Stephen Guy, Ming Lin, Dinesh Manocha가 2011년에 발표한 Optimal Reciprocal
                    Collision Avoidance(ORCA)는 cone 대신 obstacle마다 half-plane을 하나씩 쓴다. 이 half-plane에는
                    두 agent가 회피를 나눠 맡는다는 전제가 이미 들어 있다. 허용 영역이 convex해지므로 linear program으로 정확한
                    해를 구할 수 있다. ORCA도 매 tick 속도 하나를 고르는 reactive 방법이다. 로봇 여러 대의 전체 경로를
                    미리 계획하는 문제는 <strong>multi-agent planning</strong>에서 다룬다.
                </p>}
            />

            <h2>{t("Half-Planes of Permitted Velocities", "허용 속도의 half-plane")}</h2>
            <T
                en={<p>
                    Work with the relative velocity <InlineMath math="v_A - v_B"/> instead of the absolute one. In
                    this space the truncated cone has its apex at the origin. Let <InlineMath math="u"/> be the
                    smallest change that moves the current relative velocity onto the boundary of the cone. The
                    nearest boundary point is either on one of the two tangent legs or on the truncation arc
                    at <InlineMath math="\tau"/>:
                </p>}
                ko={<p>
                    절대 속도 대신 상대 속도 <InlineMath math="v_A - v_B"/>로 생각하자. 이 공간에서 truncated cone의
                    apex는 원점에 있다. 현재 상대 속도를 cone의 경계로 옮기는 최소 변화량을{" "}
                    <InlineMath math="u"/>라고 하자. 가장 가까운 경계점은 두 접선 leg 중 하나에 있거나{" "}
                    <InlineMath math="\tau"/>에서 잘린 arc 위에 있다:
                </p>}
            />
            <BlockMath math="u = \operatorname*{arg\,min}_{w \in \partial\,VO_A^\tau(B)} \lVert w - (v_A - v_B) \rVert - \big(v_A - v_B\big)"/>
            <T
                en={<Terms items={[
                    ["u", "the smallest vector that moves the current relative velocity onto the boundary of the VO. If the velocity is inside the VO, u points out of it. If it is already outside, u points toward the boundary"],
                    ["VO_A^\\tau(B)", <>the truncated velocity obstacle from the VO page. In relative velocity its apex
                        is at 0, and its half-angle follows from <InlineMath math="r_A + r_B"/> and the
                        distance</>],
                    ["\\partial\\, VO_A^\\tau(B)", <>the boundary of the VO: the two tangent legs and the truncation arc
                        at <InlineMath math="\tau"/></>],
                    ["v_A,\\ v_B", "current absolute velocities of A and B"],
                ]}/>}
                ko={<Terms items={[
                    ["u", "현재 상대 속도를 VO의 경계로 옮기는 최소 벡터. 상대 속도가 VO 안에 있으면 바깥쪽을 향하고, 이미 밖에 있으면 경계 쪽을 향한다"],
                    ["VO_A^\\tau(B)", <>VO 페이지에서 본 truncated velocity obstacle. 상대 속도로 나타내면 apex가 0에 있고,
                        half-angle은 <InlineMath math="r_A + r_B"/>와 거리로 정해진다</>],
                    ["\\partial\\, VO_A^\\tau(B)", <>VO의 경계. 두 접선 leg와 <InlineMath math="\tau"/>에서 잘린
                        arc로 이루어진다</>],
                    ["v_A,\\ v_B", "A와 B의 현재 절대 속도"],
                ]}/>}
            />
            <T
                en={<p>
                    The normal of the half-plane is the outward normal of the VO boundary at that nearest point. The
                    reciprocal split is in the position of the plane. A does not take on all
                    of <InlineMath math="u"/>. The plane passes through the point halfway between A's current velocity
                    and its fully corrected one, so each side makes half of the correction. The generalized RVO has a share of the effort{" "}
                    <InlineMath math="\alpha"/> to choose. ORCA fixes it at one half:
                </p>}
                ko={<p>
                    half-plane의 법선은 이 최근접점에서 VO 경계의 바깥 방향 법선이다. 회피를 나누는 일은 평면의 위치에
                    반영된다. A가 <InlineMath math="u"/> 전체를 떠맡지 않고, 평면은 A의 현재 속도와 완전히 보정한 속도의
                    중간 지점을 지난다. 그래서 양쪽이 보정을 절반씩 맡는다. generalized RVO에는 share of the effort{" "}
                    <InlineMath math="\alpha"/>를 정하는 파라미터가 있지만 ORCA에서는 절반으로 고정된다:
                </p>}
            />
            <BlockMath math="ORCA_A^\tau(B) = \left\{\, v \;\middle|\; \big(v - (v_A + \tfrac{1}{2}u)\big) \cdot n \ge 0 \,\right\}"/>
            <T
                en={<Terms items={[
                    ["v", "a candidate absolute velocity for agent A"],
                    ["v_A", <>A's current absolute velocity. Like RVO's <InlineMath math="v_{\text{self}}"/>, it is
                        computed from forward speed and heading</>],
                    ["u", "the minimal correction to the boundary defined above"],
                    ["n", <>outward unit normal of the VO boundary at the nearest point. It has the same direction
                        as <InlineMath math="u"/> when the relative velocity is inside the VO, and the opposite
                        direction when it is outside</>],
                ]}/>}
                ko={<Terms items={[
                    ["v", "agent A의 후보 절대 속도"],
                    ["v_A", <>A의 현재 절대 속도. RVO의 <InlineMath math="v_{\text{self}}"/>처럼 전진 속력과 heading으로
                        계산한다</>],
                    ["u", "위에서 정의한, 경계까지의 최소 보정"],
                    ["n", <>최근접점에서 VO 경계의 바깥 방향 단위 법선. 상대 속도가 VO 안에 있으면{" "}
                        <InlineMath math="u"/>와 같은 방향이고, 밖에 있으면 반대 방향이다</>],
                ]}/>}
            />
            <T
                en={<p>
                    With one such half-plane per nearby obstacle, avoidance becomes a 2D linear program. Find the
                    point closest to <InlineMath math="v_{\text{pref}}"/> that lies inside the max-speed disc and
                    satisfies every half-plane. The incremental algorithm used in the RVO2 library adds the
                    half-planes one at a time and re-optimizes along each violated line. When there are too many
                    obstacles for any velocity to satisfy all half-planes, a second, 3D linear program finds the
                    velocity whose largest violation is smallest.
                </p>}
                ko={<p>
                    근처 obstacle마다 half-plane을 하나씩 만들면 회피는 2D linear program이 된다. max-speed 원판 안에서 모든
                    half-plane을 만족하면서 <InlineMath math="v_{\text{pref}}"/>에 가장 가까운 점을 찾는 문제다. RVO2
                    라이브러리가 쓰는 점증적 알고리즘은 half-plane을 하나씩 추가하며, 위반된 line이 있으면 그 line을 따라
                    다시 최적화한다. obstacle이 너무 많아 어떤 속도도 모든 half-plane을 만족하지 못할 때는 두 번째 단계인
                    3D linear program이 가장 큰 위반량을 최소로 하는 속도를 찾는다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Exact, not sampled.</strong> Given the half-planes, the linear program finds the
                        closest feasible point, or the minimum-violation point if none is feasible. There is no grid
                        resolution or candidate count to tune, and no jitter from the spacing of samples.</li>
                    <li><strong>Cost per tick for <InlineMath math="m"/> obstacles:{" "}
                        <InlineMath math="O(m)"/> to build the half-planes, and
                        expected <InlineMath math="O(m)"/> (worst case <InlineMath math="O(m^2)"/>) for the 2D linear
                        program.</strong> Each violated line requires a 1D subproblem against all earlier lines. The
                        expected bound assumes that the lines are processed in random order. This implementation
                        processes them in a fixed order.</li>
                    <li><strong>Always returns a velocity.</strong> When the half-planes cannot all be satisfied, the
                        3D step minimizes the largest violation and returns that velocity.</li>
                    <li><strong>Collision avoidance is proven under stated assumptions.</strong> Van den Berg et al.
                        show that any number of agents avoid collisions for at least <InlineMath math="\tau"/> if they
                        all run the same algorithm, observe each other's state exactly, and find a velocity that
                        satisfies all half-planes. The guarantee does not cover scenes so dense that the 3D step is
                        needed, sensing noise, or agents that behave differently.</li>
                    <li><strong>Assumes holonomic motion.</strong> Both the half-planes and the linear program assume
                        an agent that can switch instantly to any velocity in the disc. The Holonomic Assumption
                        section below explains what this means for a differential-drive robot.</li>
                </ul>}
                ko={<ul>
                    <li><strong>sample을 쓰지 않고 정확한 해를 구한다.</strong> half-plane이 주어지면 linear program은 가장 가까운
                        feasible 점을 찾고, feasible 점이 없으면 위반이 최소인 점을 찾는다. 튜닝할 grid 해상도나 후보
                        개수가 없고, sample 간격 때문에 생기는 jitter도 없다.</li>
                    <li><strong>obstacle이 <InlineMath math="m"/>개일 때 tick당 비용은 half-plane 구성에{" "}
                        <InlineMath math="O(m)"/>, 2D linear program에 기대 <InlineMath math="O(m)"/>, 최악{" "}
                        <InlineMath math="O(m^2)"/>이다.</strong>{" "}
                        위반된 line마다 그 이전의 모든 line과 1차원 부분문제를 풀어야 한다. 기대 비용은 line을 무작위
                        순서로 처리한다고 가정한 값이다. 이 구현은 고정된 순서로 처리한다.</li>
                    <li><strong>항상 속도를 반환한다.</strong> 모든 half-plane을 만족할 수 없으면 3D 단계가 가장 큰
                        위반량을 최소화하는 속도를 반환한다.</li>
                    <li><strong>정해진 가정 아래에서 충돌 회피가 증명돼 있다.</strong> van den Berg 등은 모든 agent가 같은
                        알고리즘을 쓰고, 서로의 상태를 정확히 관측하며, 모든 half-plane을 만족하는 속도를 찾으면 agent
                        수와 무관하게 적어도 <InlineMath math="\tau"/> 동안 충돌하지 않음을 보였다. 3D 단계가 필요할 만큼
                        밀집한 상황, 센싱 잡음, 다르게 행동하는 agent는 이 보장에 포함되지 않는다.</li>
                    <li><strong>holonomic 움직임을 가정한다.</strong> half-plane과 linear program은 모두 원판 안의 어떤 속도로든
                        즉시 바꿀 수 있는 agent를 전제로 한다. differential drive 로봇에서 어떤 문제가 생기는지는 아래 holonomic
                        가정의 한계 절에서 다룬다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Two groups of half-planes feed one linear program: moving neighbors with one time horizon, and
                    static cells with a separately configured one. The 3D step handles the infeasible case.
                </p>}
                ko={<p>
                    두 종류의 half-plane이 하나의 linear program에 들어간다. 움직이는 이웃과 정적 셀이며, time horizon은 각각 따로
                    설정한다. infeasible한 경우는 3D 단계가 처리한다.
                </p>}
            />
            <Pseudocode code={`statics ← occupied_cells_within(neighbor_dist) as velocity-0 obstacles     # 1
v_pref ← toward(goal), capped at max_speed, tapered near goal              # 2
v_self ← (v · cos(theta), v · sin(theta))                                  # 3
planes ← [orca_half_plane(o.pos − pos, v_self − o.velocity,                # 4
                           v_self, r_self + o.r, time_horizon, dt, 0.5)
          for o in neighbors if dist(o.pos, pos) < neighbor_dist + o.r]
planes += [orca_half_plane(o.pos − pos, v_self − o.velocity,               # 5
                            v_self, r_self + o.r, time_horizon_obst, dt, 1.0)
           for o in statics if dist(o.pos, pos) < neighbor_dist + o.r]
ok, v_new, fail ← linear_program_2d(planes, v_pref, max_speed)              # 6
if not ok:                                                                  # 7
    v_new ← linear_program_3d(planes, fail, v_pref, max_speed)              # 8
return velocity_to_command(v_new, theta, max_omega, heading_gain)           # 9`}/>
            <T
                en={<ol>
                    <li>As in VO and RVO, occupied cells within sensing range become zero-velocity obstacles.</li>
                    <li>The preferred velocity toward the goal is the same as in VO and RVO.</li>
                    <li>The robot's own velocity is computed from forward speed and heading, like
                        RVO's <InlineMath math="v_{\text{self}}"/>.</li>
                    <li>Build one half-plane per moving neighbor
                        with <InlineMath math="\text{time\_horizon}"/>, using the geometry above. The last argument is
                        the share of <InlineMath math="u"/> this robot takes, one half between two agents.</li>
                    <li>Build one half-plane per static obstacle cell with its own
                        horizon, <InlineMath math="\text{time\_horizon\_obst}"/>. It is a separate parameter because
                        the lookahead that suits a moving agent does not necessarily suit a wall. A wall does not avoid
                        anyone, so the robot takes all of <InlineMath math="u"/>.</li>
                    <li>Solve a single 2D linear program over both groups.</li>
                    <li><strong>Note:</strong> <InlineMath math="\text{ok}"/> must be checked. If the 2D program
                        fails, it returns the index of the line it failed on
                        (<InlineMath math="\text{fail}"/>) and a velocity that satisfies only the lines before it.
                        Executing that velocity would ignore the remaining obstacles.</li>
                    <li>The 3D step continues from the failing line and minimizes the largest violation, so a velocity
                        is returned however crowded the scene is.</li>
                    <li>The velocity is converted to a differential-drive command as in VO and RVO. The next section
                        discusses the error this introduces.</li>
                </ol>}
                ko={<ol>
                    <li>VO, RVO와 마찬가지로 감지 범위 안의 occupied cell을 속도가 0인 obstacle로 바꾼다.</li>
                    <li>goal을 향하는 preferred velocity는 VO, RVO와 같다.</li>
                    <li>로봇 자신의 속도는 RVO의 <InlineMath math="v_{\text{self}}"/>처럼 전진 속력과 heading으로
                        계산한다.</li>
                    <li>움직이는 이웃마다 <InlineMath math="\text{time\_horizon}"/>을 써서 half-plane을 하나씩 만든다.
                        위에서 본 기하를 그대로 쓴다. 마지막 인자는 <InlineMath math="u"/> 중 이 로봇이 맡는
                        몫이고, agent끼리는 절반이다.</li>
                    <li>정적 obstacle 셀마다 별도의 time horizon{" "}
                        <InlineMath math="\text{time\_horizon\_obst}"/>를 써서 half-plane을 하나씩 만든다. 움직이는
                        agent에 맞는 time horizon이 벽에도 맞는다는 법은 없어서 파라미터를 나눠 둔다. 벽은 피해 주지 않으므로{" "}
                        <InlineMath math="u"/> 전부를 로봇이 맡는다.</li>
                    <li>두 종류를 합쳐 하나의 2D linear program으로 푼다.</li>
                    <li><strong>주의할 점.</strong> <InlineMath math="\text{ok}"/>를 반드시 확인해야 한다. 2D 풀이가
                        실패하면 실패한 line의 번호(<InlineMath math="\text{fail}"/>)와 함께, 그 앞의 line만 만족하는
                        속도를 반환한다. 이 속도를 그대로 실행하면 나머지 obstacle을 무시하게 된다.</li>
                    <li>3D 단계는 실패한 line부터 이어서 가장 큰 위반량을 최소화한다. 그래서 아무리 붐비는 장면에서도
                        속도를 반환한다.</li>
                    <li>VO, RVO와 같은 방식으로 differential drive 명령으로 바꾼다. 이때 생기는 오차는 다음 절에서 다룬다.</li>
                </ol>}
            />
            <Proof title={t("Why the linear program always returns a velocity", "linear program이 항상 속도를 반환하는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> The 2D program processes the half-planes one at a time and keeps a
                            candidate <InlineMath math="v_i"/> that satisfies every line seen so far. When
                            line <InlineMath math="i"/> is violated, it re-optimizes along the boundary of that line.
                            This is a 1D subproblem on an
                            interval <InlineMath math="[t_{\text{left}}, t_{\text{right}}]"/> cut out by the max-speed
                            circle and every earlier line.
                        </p>
                        <BlockMath math="t_{\text{left}} > t_{\text{right}} \implies \text{line } i \text{ infeasible with lines } 0..i-1"/>
                        <Terms items={[
                            ["t_{\\text{left}},\\ t_{\\text{right}}", "ends of the feasible interval on line i's boundary after intersecting with the max-speed circle and every earlier constraint"],
                            ["i", "index of the half-plane currently being added"],
                        ]}/>
                        <p>
                            An empty interval is reported as a return
                            value <InlineMath math="(\text{false}, v_i)"/>, not as an exception. The 2D program then
                            stops and returns <InlineMath math="\text{fail\_index} = i"/> without
                            processing lines <InlineMath math="i{+}1 .. m{-}1"/>.
                        </p>
                        <p>
                            <strong>The 3D step.</strong> Starting from line <InlineMath math="i"/>, it keeps the
                            largest violation so far, <InlineMath math="\text{distance}"/>. When a line is violated by
                            more than that, it finds the velocity that violates this line least, on the condition that
                            no earlier line is violated by more than this one. This is again a 2D linear program, whose
                            constraints are obtained by combining the line with each earlier line. The violation of a
                            line is measured as follows, and it does not have to reach zero:
                        </p>
                        <BlockMath math="\text{distance}_{i} = -\big(v - p_i\big) \cdot n_i"/>
                        <Terms items={[
                            ["\\text{distance}_i", "signed penetration depth into half-plane i. It is positive when v violates the half-plane and zero or negative when v satisfies it"],
                            ["v", "the current result velocity"],
                            ["p_i,\\ n_i", "the point and normal defining half-plane i"],
                        ]}/>
                        <p>
                            In principle this inner program is always feasible, because the current result satisfies
                            it. Rounding errors can still make it report failure. In that case the previous result is
                            kept and processing continues. Every branch of both programs therefore ends by returning a
                            velocity. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>설정.</strong> 2D 풀이는 half-plane을 하나씩 처리하면서, 지금까지 본 모든 line을
                            만족하는 후보 <InlineMath math="v_i"/>를 유지한다. line <InlineMath math="i"/>가 위반되면
                            그 line의 경계를 따라 다시 최적화한다. 이는 max-speed 원과 이전의 모든 line으로 잘린 구간{" "}
                            <InlineMath math="[t_{\text{left}}, t_{\text{right}}]"/> 위의 1차원 부분문제다.
                        </p>
                        <BlockMath math="t_{\text{left}} > t_{\text{right}} \implies \text{line } i \text{는 line } 0..i-1\text{과 함께 만족할 수 없다}"/>
                        <Terms items={[
                            ["t_{\\text{left}},\\ t_{\\text{right}}", "max-speed 원 및 이전의 모든 제약과 교차한 뒤 line i의 경계 위에 남은 feasible 구간의 양 끝"],
                            ["i", "지금 추가하는 half-plane의 인덱스"],
                        ]}/>
                        <p>
                            구간이 비면 예외를 던지지 않고 <InlineMath math="(\text{false}, v_i)"/>를 반환한다. 2D
                            풀이는 여기서 멈추고 <InlineMath math="\text{fail\_index} = i"/>를 돌려준다. line{" "}
                            <InlineMath math="i{+}1 .. m{-}1"/>은 처리하지 않는다.
                        </p>
                        <p>
                            <strong>3D 단계.</strong> line <InlineMath math="i"/>부터 시작해 지금까지의 최대 위반량{" "}
                            <InlineMath math="\text{distance}"/>를 유지한다. 어떤 line의 위반이 이 값보다 크면, 이전의
                            어떤 line도 이 line보다 크게 위반되지 않는다는 조건 아래에서 이 line의 위반이 가장 작은 속도를
                            찾는다. 이 문제도 2D linear program이며, 제약은 이 line과 이전 line을 하나씩 짝지어 만든다. line의
                            위반량은 다음과 같이 재고, 0까지 줄어들 필요는 없다:
                        </p>
                        <BlockMath math="\text{distance}_{i} = -\big(v - p_i\big) \cdot n_i"/>
                        <Terms items={[
                            ["\\text{distance}_i", "half-plane i에 대한 부호 있는 침투 깊이. v가 half-plane을 위반하면 양수, 만족하면 0 이하다"],
                            ["v", "현재 결과 속도"],
                            ["p_i,\\ n_i", "half-plane i를 정의하는 점과 법선"],
                        ]}/>
                        <p>
                            원리적으로 이 안쪽 linear program은 항상 feasible하다. 현재 결과가 그 제약을 만족하기 때문이다. 다만
                            반올림 오차 때문에 실패가 보고될 수 있다. 그때는 이전 결과를 유지하고 계속 진행한다. 따라서 두
                            풀이의 모든 분기는 속도를 반환하며 끝난다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("The Holonomic Assumption", "holonomic 가정의 한계")}</h2>
            <T
                en={<p>
                    The derivation above assumes a robot that can take any velocity in the max-speed disc from the
                    next tick on, at no cost for changing direction. A differential-drive robot cannot do this. It
                    moves only along its current heading, and turning takes time limited
                    by <InlineMath math="\text{max\_omega}"/>. ORCA's velocity <InlineMath math="v_{\text{new}}"/> is
                    converted to a <InlineMath math="(v, \omega)"/> command with the same heading law as in VO and RVO.
                    The robot's actual velocity then differs from the exact solution of the linear program:
                </p>}
                ko={<p>
                    위의 유도는 다음 tick부터 max-speed 원판 안의 어떤 속도로든 움직일 수 있고 방향 전환에 비용이 들지 않는
                    로봇을 가정한다. differential drive 로봇은 그럴 수 없다. 현재 heading 방향으로만 이동하고, 회전에는{" "}
                    <InlineMath math="\text{max\_omega}"/>로 제한되는 시간이 걸린다. ORCA가 구한 속도{" "}
                    <InlineMath math="v_{\text{new}}"/>는 VO, RVO와 같은 조향 법칙을 거쳐{" "}
                    <InlineMath math="(v, \omega)"/> 명령으로 바뀐다. 그래서 로봇의 실제 속도는 linear program의 정확한 해와
                    달라진다:
                </p>}
            />
            <BlockMath math="v_{\text{actual}} = \lVert v_{\text{new}} \rVert \max(0, \cos\theta_{\text{err}})\, (\cos\theta,\ \sin\theta), \qquad \theta_{\text{err}} = \text{desired} - \theta"/>
            <T
                en={<Terms items={[
                    ["v_{\\text{actual}}", <>the robot's actual velocity at the start of the tick. It points along the
                        current heading <InlineMath math="\theta"/>, not along <InlineMath math="v_{\text{new}}"/></>],
                    ["v_{\\text{new}}", "the velocity computed by ORCA, assumed instantly achievable in the derivation above"],
                    ["\\theta", "the robot's current heading, before this tick's turn is applied"],
                    ["\\theta_{\\text{err}}", <>heading error between the direction
                        of <InlineMath math="v_{\text{new}}"/> (desired) and the robot's heading</>],
                ]}/>}
                ko={<Terms items={[
                    ["v_{\\text{actual}}", <>tick이 시작될 때 로봇의 실제 속도. <InlineMath math="v_{\text{new}}"/>의 방향이
                        아니라 현재 heading <InlineMath math="\theta"/> 방향이다</>],
                    ["v_{\\text{new}}", "ORCA가 구한 속도. 위 유도에서는 즉시 낼 수 있다고 가정한다"],
                    ["\\theta", "이번 tick의 회전을 적용하기 전 로봇의 현재 heading"],
                    ["\\theta_{\\text{err}}", <><InlineMath math="v_{\text{new}}"/>의 방향(desired)과 로봇 heading
                        사이의 오차</>],
                ]}/>}
            />
            <T
                en={<p>
                    The gap is large when <InlineMath math="\theta_{\text{err}}"/> is large, for example when several
                    half-planes together demand a sharp turn within a single tick. The{" "}
                    <InlineMath math="\cos"/> factor reduces the speed, and
                    near <InlineMath math="\theta_{\text{err}} = \pm\pi/2"/> the robot almost stops and turns in place.
                    The velocity ORCA computed is reached only after several ticks,
                    once <InlineMath math="\theta"/> has caught up. Meanwhile the other agents build their half-planes on
                    the assumption that this robot takes over its half of the avoidance immediately, which it does not.
                    ORCA therefore suits platforms that can move in any direction, such as quadrotors, omnidirectional
                    bases, or the point agents of a crowd simulation. For car-like or differential-drive robots, an
                    ORCA velocity is typically used as a reference for a separate tracking controller, or the
                    kinematics are handled by a planner that computes full paths in advance.
                </p>}
                ko={<p>
                    <InlineMath math="\theta_{\text{err}}"/>가 크면 차이도 커진다. 여러 half-plane이 겹쳐 한 tick에
                    급격한 회전을 요구하는 경우가 그렇다. <InlineMath math="\cos"/> 항이 속도를 줄이고,{" "}
                    <InlineMath math="\theta_{\text{err}} = \pm\pi/2"/> 근처에서는 로봇이 거의 멈춰 제자리에서 회전한다.
                    ORCA가 구한 속도는 <InlineMath math="\theta"/>가 따라잡는 몇 tick 뒤에야 실현된다. 그동안 다른
                    agent들은 이 로봇이 회피의 절반을 바로 맡는다고 가정하고 half-plane을 만들지만, 실제로는 그렇지
                    않다. 그래서 ORCA는 쿼드로터, 전방향 베이스, 군중 시뮬레이션의 점 agent처럼 어느 방향으로든 움직일 수
                    있는 대상에 잘 맞는다. 차량형이나 differential drive 로봇에서는 보통 ORCA 속도를 별도의 추종 제어기에 참조값으로
                    주거나, 전체 경로를 미리 계산하는 planner가 kinematics를 처리하게 한다.
                </p>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    Both presets reuse the scenarios from the RVO page. In head-on, the ego inset draws a half-plane
                    line instead of a cone, and once the constraint is active the chosen velocity lies on that line. In
                    circle swap, as with RVO, the lane offsets are enough for the four agents to pass without turning
                    at the default settings.
                </p>}
                ko={<p>
                    두 preset 모두 RVO 페이지의 시나리오를 다시 쓴다. head-on에서는 ego inset에 cone 대신 half-plane 경계선이
                    그려지고, 제약이 걸리면 선택된 속도가 그 선 위에 놓인다. circle swap에서는 RVO와 마찬가지로 기본 설정에서
                    lane offset만으로 네 agent가 방향을 틀지 않고 지나간다.
                </p>}
            />
            <OrcaSandbox/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    <InlineMath math="\text{orca.py}"/> and <InlineMath math="\text{orca.cpp}"/> build the two groups of
                    half-planes and call the 2D and 3D linear programs. The half-plane construction and both solvers are
                    in the module shared with VO and RVO. If two bodies already overlap, the tangent legs do not exist
                    and the derivation above no longer applies, so the module commands a standstill.
                </p>}
                ko={<p>
                    <InlineMath math="\text{orca.py}"/>와 <InlineMath math="\text{orca.cpp}"/>는 두 종류의 half-plane을
                    만들고 2D, 3D linear program을 호출한다. half-plane 구성과 두 solver는 VO, RVO와 공유하는 모듈에 있다. 두
                    물체가 이미 겹쳤으면 접선 leg가 없어 위 유도를 적용할 수 없으므로 정지를 명령한다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/local_planning/velocity/orca.py",
                                code: orcaPy,
                                href: `${REPO}/python/navigation/local_planning/velocity/orca.py`,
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
                                name: "cpp/include/navigation/local_planning/velocity/orca.hpp",
                                code: orcaHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/velocity/orca.hpp`,
                            },
                            {
                                name: "cpp/src/local_planning/velocity/orca.cpp",
                                code: orcaCpp,
                                href: `${REPO}/cpp/src/local_planning/velocity/orca.cpp`,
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
                    "The half-plane construction and the 2D/3D linear program, embedded from the repository sources",
                    "half-plane 구성과 2D/3D linear program. 저장소 소스를 그대로 불러온 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    J. van den Berg, S. J. Guy, M. Lin, D. Manocha,{" "}
                    <a href="https://doi.org/10.1007/978-3-642-19457-3_1" target="_blank" rel="noopener noreferrer">
                        <em>Reciprocal n-Body Collision Avoidance</em>
                    </a>, Robotics Research (ISRR 2009), Springer Tracts in Advanced Robotics, vol. 70, pp. 3–19, 2011.
                </li>
            </ol>
        </>
    )
}

export default Orca
