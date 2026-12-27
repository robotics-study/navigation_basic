import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import RvoSandbox from "../../../components/panels/local/rvo/RvoSandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import rvoPy from "../../../../../python/navigation/local_planning/velocity/rvo.py?raw";
import velocityObstaclePy from "../../../../../python/navigation/local_planning/velocity/_velocity_obstacle.py?raw";
import rvoHpp from "../../../../../cpp/include/navigation/local_planning/velocity/rvo.hpp?raw";
import rvoCpp from "../../../../../cpp/src/local_planning/velocity/rvo.cpp?raw";
import velocityObstacleHpp from "../../../../../cpp/include/navigation/local_planning/velocity/velocity_obstacle.hpp?raw";
import velocityObstacleCpp from "../../../../../cpp/src/local_planning/velocity/velocity_obstacle.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Rvo = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    VO places the apex of its cone at the obstacle's velocity and assumes that velocity stays
                    constant. This works for a wall. It does not work for another VO-driven agent that is
                    avoiding <em>this</em> robot at the same time. On a symmetric head-on course, two such
                    agents oscillate, because neither cone accounts for the fact that the other's
                    velocity was itself a reaction. The Reciprocal Velocity Obstacle (RVO), published by Jur van
                    den Berg, Ming Lin and Dinesh Manocha in 2008, keeps VO's truncated cone and candidate scan
                    and changes only the position of the apex.
                </p>}
                ko={<p>
                    VO는 cone의 apex를 obstacle의 속도에 두고, 그 속도가 변하지 않는다고 가정한다. 벽에는 잘 맞는
                    가정이다. 하지만 상대가 동시에 <em>이</em> 로봇을 피하고 있는 VO agent라면 맞지 않는다. 이런
                    agent 둘이 대칭인 정면 코스에서 만나면 oscillation이 생긴다. 상대의 속도가 자신에 대한
                    반응이었다는 사실을 어느 쪽 cone도 반영하지 못하기 때문이다. Jur van den Berg, Ming Lin,
                    Dinesh Manocha가 2008년에 발표한 Reciprocal Velocity Obstacle(RVO)은 VO의 truncated cone과
                    후보 스캔을 그대로 쓰고 apex의 위치만 바꾼다.
                </p>}
            />

            <h2>{t("Definition of the Reciprocal Velocity Obstacle", "Reciprocal Velocity Obstacle의 정의")}</h2>
            <T
                en={<p>
                    RVO does not place the apex at the obstacle's velocity alone. It shifts the apex toward this
                    robot's own velocity, to the midpoint of the two in the standard case:
                </p>}
                ko={<p>
                    RVO는 apex를 obstacle의 속도에 두지 않고 자기 속도 쪽으로 옮긴다. 기본 설정에서는 두 속도의
                    중점에 놓인다:
                </p>}
            />
            <BlockMath math="\text{apex} = (1 - \alpha)\, v_{\text{self}} + \alpha\, v_{\text{other}}"/>
            <T
                en={<Terms items={[
                    ["\\text{apex}", "the apex of the RVO cone. The axis, half-angle, and truncation are the same as in VO"],
                    ["v_{\\text{other}}", <>current velocity of the neighboring agent or static obstacle. This is VO's apex,
                        recovered at <InlineMath math="\alpha = 1"/></>],
                    ["v_{\\text{self}}", "this robot's current velocity, computed from its heading and speed (new in RVO)"],
                    ["\\alpha", <>share of the effort this robot takes to avoid the other agent (new in RVO). At 1 the apex is <InlineMath math="v_{\text{other}}"/>, which is
                        plain VO. At 0 the apex is <InlineMath math="v_{\text{self}}"/>, so the robot sees no need to
                        change its current velocity. The basic RVO of van den Berg et al. has 0.5,
                        which splits the effort evenly. Other values give their generalized RVO</>],
                ]}/>}
                ko={<Terms items={[
                    ["\\text{apex}", "RVO cone의 apex. 축, half-angle, truncation은 VO와 같다"],
                    ["v_{\\text{other}}", <>이웃 agent 또는 정적 obstacle의 현재 속도. VO의 apex이며{" "}
                        <InlineMath math="\alpha = 1"/>일 때의 apex와 같다</>],
                    ["v_{\\text{self}}", "이 로봇의 현재 속도. heading과 속력으로 계산한다 (RVO에서 새로 추가된 항)"],
                    ["\\alpha", <>share of the effort. 이 로봇이 상대를 피하려고 맡는 몫이다 (RVO에서 새로 추가된 항). 1이면 apex가{" "}
                        <InlineMath math="v_{\text{other}}"/>가 되어 VO와 같다. 0이면 apex가{" "}
                        <InlineMath math="v_{\text{self}}"/>가 되어 로봇은 현재 속도를 바꿀 필요가 없다고 본다. van den
                        Berg 등의 기본 RVO는 0.5이며 회피를 절반씩 나눈다. 다른 값을 쓰면 generalized RVO가 된다</>],
                ]}/>}
            />
            <T
                en={<p>
                    At <InlineMath math="\alpha = 0.5"/> the apex is the average of the two velocities. Each
                    agent's cone then reflects that it will do part of the avoiding <em>itself</em> and that the
                    other agent will do the rest. The cone shape, candidate scan, and cost function are the same
                    as in VO.
                </p>}
                ko={<p>
                    <InlineMath math="\alpha = 0.5"/>이면 apex는 두 속도의 평균에 놓인다. 이때 각 agent의 cone에는{" "}
                    <em>자신이</em> 회피의 일부를 맡고 나머지는 상대가 맡는다는 전제가 들어간다. cone의 모양, 후보
                    스캔, 비용 함수는 VO와 같다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Same cost as VO: <InlineMath math="O(m \cdot n_s)"/>.</strong>{" "}
                        Shifting the apex adds <InlineMath math="O(1)"/> work per obstacle.</li>
                    <li><strong><InlineMath math="v_{\text{self}}"/> is a nonholonomic
                        approximation.</strong> The original paper assumes holonomic agents that can take any 2D
                        velocity. A differential-drive robot cannot move sideways, so this implementation computes
                        its velocity from forward speed and heading,{" "}
                        <InlineMath math="(v\cos\theta,\ v\sin\theta)"/>.</li>
                    <li><strong>Removes the oscillation in the symmetric two-agent case.</strong> The proof below
                        shows that at <InlineMath math="\alpha=0.5"/> the apex stays at the same point whichever pair
                        of symmetric velocities the two agents take, so the head-on oscillation of VO does not
                        occur.</li>
                    <li><strong>Still heuristic beyond two agents.</strong> The argument for the reciprocal apex
                        considers one other agent at a time. When several cones are active at once, nothing in the
                        rule coordinates <em>which</em> way the agents should pass each other. See The Crowded
                        Deadlock below.</li>
                    <li><strong>No general guarantee.</strong> The original paper proves collision-free and
                        oscillation-free motion for two agents that choose to pass on the same side. This does not
                        extend to many agents or to a search over a finite velocity grid, and there is no
                        completeness guarantee.</li>
                </ul>}
                ko={<ul>
                    <li><strong>VO와 같은 비용 <InlineMath math="O(m \cdot n_s)"/>.</strong>{" "}
                        apex를 옮기는 데 obstacle당 <InlineMath math="O(1)"/>의 계산만 추가된다.</li>
                    <li><strong><InlineMath math="v_{\text{self}}"/>는 nonholonomic 근사다.</strong>{" "}
                        원 논문은 임의의 2D 속도를 낼 수 있는 holonomic agent를 가정한다. differential drive 로봇은 옆으로 움직일
                        수 없으므로, 이 구현은 전진 속력과 heading으로 속도{" "}
                        <InlineMath math="(v\cos\theta,\ v\sin\theta)"/>를 계산한다.</li>
                    <li><strong>대칭인 두 agent의 oscillation을 없앤다.</strong> 아래 증명에서 보듯{" "}
                        <InlineMath math="\alpha=0.5"/>이면 두 agent가 어떤 대칭 속도 쌍을 택하든 apex가 같은 점에
                        머문다. 그래서 VO의 head-on oscillation이 일어나지 않는다.</li>
                    <li><strong>agent가 셋 이상이면 여전히 heuristic이다.</strong> reciprocal apex의 근거는 상대
                        agent 하나만 고려한 것이다. cone 여러 개가 동시에 걸릴 때 agent들이 서로 <em>어느 쪽으로</em>{" "}
                        지나가야 하는지 조율하는 규칙은 없다. 아래 밀집 환경의 deadlock 절에서 다룬다.</li>
                    <li><strong>일반적인 보장은 없다.</strong> 원 논문은 두 agent가 같은 쪽으로 지나가기로 할 때 충돌과
                        oscillation이 없음을 증명한다. 이 결과는 agent가 많거나 유한한 속도 grid에서 탐색하는 경우까지 확장되지
                        않으며, completeness도 보장하지 않는다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The algorithm is the same as VO's except for how the apex passed to each cone is computed.
                </p>}
                ko={<p>
                    VO의 알고리즘과 같고, 각 cone에 넘기는 apex를 계산하는 방식만 다르다.
                </p>}
            />
            <Pseudocode code={`statics ← occupied_cells_within(neighbor_dist) as velocity-0 obstacles     # 1
obstacles ← neighbors + statics                                            # 2
v_pref ← toward(goal), capped at max_speed, tapered near goal              # 3
v_self ← (v · cos(theta), v · sin(theta))                                  # 4
cones ← [truncated_vo_cone(o.pos − pos, r_self + o.r,                      # 5
                            rvo_apex(v_self, o.velocity,
                                     alpha if o is an agent else 1), tau)
         for o in obstacles if dist(o.pos, pos) < neighbor_dist + o.r]
candidates ← [v_pref] + polar_grid(max_speed, speed_samples, angle_samples) # 6
best ← v_pref, best_cost ← ∞                                               # 7
for v in candidates:                                                        # 8
    violated ← any(in_velocity_obstacle(v, c) for c in cones)
    cost ← dist(v, v_pref) + (PENALTY if violated else 0)                  # 9
    if cost < best_cost: best, best_cost ← v, cost                         # 10
return velocity_to_command(best, theta, max_omega, heading_gain)           # 11`}/>
            <T
                en={<ol>
                    <li>Static obstacles become zero-velocity bodies, as in VO.</li>
                    <li>Neighbors and static obstacles are concatenated. The apex shift below applies to
                        neighbors only. A wall does not avoid anyone, so it uses <InlineMath math="\alpha = 1"/>{" "}
                        and its apex stays at zero velocity, as in VO.</li>
                    <li>The preferred velocity is the same as in VO. It points at the goal and decreases near
                        it.</li>
                    <li><strong>New in RVO.</strong> Compute the robot's own velocity from its forward speed and
                        heading. This is the nonholonomic approximation mentioned above.</li>
                    <li>The apex of each cone is <InlineMath math="\text{rvo\_apex}(v_{\text{self}},
                        o.\text{velocity}, \alpha)"/> instead of <InlineMath math="o.\text{velocity}"/>. The axis,
                        the half-angle, and the truncation at <InlineMath math="\tau"/> are the same as in VO.</li>
                    <li>The candidate grid is the same as in VO: <InlineMath math="v_{\text{pref}}"/>{" "}
                        first, then the fixed polar sweep.</li>
                    <li>The best cost starts at infinity. If <InlineMath math="v_{\text{pref}}"/> violates no cone
                        its cost is 0 and it wins.</li>
                    <li>Every candidate is checked against all cones.</li>
                    <li>The cost is the distance to <InlineMath math="v_{\text{pref}}"/>, plus a fixed penalty for
                        violating any cone. An admissible candidate therefore always beats a violating one.</li>
                    <li>The strict less-than keeps the earlier candidate when costs are equal.</li>
                    <li>The chosen velocity is converted to a differential-drive command, as in VO.</li>
                </ol>}
                ko={<ol>
                    <li>정적 obstacle은 VO와 마찬가지로 속도가 0인 물체로 바꾼다.</li>
                    <li>이웃과 정적 obstacle을 이어 붙인다. 아래의 apex 이동은 이웃에만 적용된다. 벽은 피해 주지 않으므로{" "}
                        <InlineMath math="\alpha = 1"/>로 두고, apex는 VO처럼 속도 0에 그대로 있다.</li>
                    <li>preferred velocity는 VO와 같다. goal을 향하고 goal 근처에서 줄어든다.</li>
                    <li><strong>RVO에서 추가된 단계.</strong> 전진 속력과 heading으로 로봇 자신의 속도를 계산한다.
                        위에서 말한 nonholonomic 근사다.</li>
                    <li>각 cone의 apex로 <InlineMath math="o.\text{velocity}"/> 대신{" "}
                        <InlineMath math="\text{rvo\_apex}(v_{\text{self}},
                        o.\text{velocity}, \alpha)"/>를 쓴다. 축과 half-angle, <InlineMath math="\tau"/>에서 자르는 방식은
                        VO와 같다.</li>
                    <li>후보 grid는 VO와 같다. <InlineMath math="v_{\text{pref}}"/>가 맨 앞이고, 그다음이 고정된
                        극좌표 grid다.</li>
                    <li>최소 비용은 무한대로 초기화한다. <InlineMath math="v_{\text{pref}}"/>가 어떤 cone도 위반하지
                        않으면 비용이 0이라 그대로 선택된다.</li>
                    <li>후보마다 모든 cone과 대조한다.</li>
                    <li>비용은 <InlineMath math="v_{\text{pref}}"/>까지의 거리이고, cone을 위반하면 고정 penalty를
                        더한다. 그래서 admissible한 후보는 항상 위반 후보를 이긴다.</li>
                    <li>부등호가 엄격하므로 비용이 같으면 먼저 나온 후보가 유지된다.</li>
                    <li>고른 속도를 VO와 같은 방식으로 differential drive 명령으로 바꾼다.</li>
                </ol>}
            />
            <Proof title={t("Why α = 0.5 removes the oscillation of two agents", "α = 0.5에서 두 agent의 oscillation이 없어지는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Take the symmetric two-agent course from the VO proof. A and B
                            are point-symmetric about the midpoint, and both use{" "}
                            <InlineMath math="\alpha = 0.5"/>. Suppose A moves at some
                            velocity <InlineMath math="v^*"/> and B, by symmetry, moves
                            at <InlineMath math="-v^*"/>.
                        </p>
                        <BlockMath math="\text{apex}_A = 0.5\, v_A + 0.5\, v_B = 0.5\, v^* + 0.5\,(-v^*) = 0"/>
                        <Terms items={[
                            ["\\text{apex}_A", "apex of A's cone in this state"],
                            ["v_A,\\ v_B", <>current velocities of A and B, equal to <InlineMath math="v^*"/>{" "}
                                and <InlineMath math="-v^*"/></>],
                        ]}/>
                        <p>
                            The same computation gives <InlineMath math="\text{apex}_B = 0"/>.
                            At <InlineMath math="\alpha = 0.5"/> the two terms cancel, so both apexes are at the
                            origin of velocity space whatever <InlineMath math="v^*"/> is. In VO, by
                            contrast, <InlineMath math="\text{apex}_A = v_B = -v^*"/> depends on the evasive velocity
                            B is currently using.
                        </p>
                        <p>
                            <strong>Consequence.</strong> The apexes do not move whichever symmetric
                            pair <InlineMath math="(v^*, -v^*)"/> is in use, so A's cone does not depend on B's
                            choice, and vice versa. The relative positions are also opposite
                            (<InlineMath math="\text{rel}_A = -\text{rel}_B"/>), so the two cones have the same
                            half-angle <InlineMath math="\phi"/> and opposite axes:
                        </p>
                        <BlockMath math="v^* \notin \text{cone}_A \iff -v^* \notin \text{cone}_B"/>
                        <p>
                            If A finds an admissible <InlineMath math="v^*"/> outside its cone, B's symmetric
                            choice <InlineMath math="-v^*"/> is outside B's cone as well. At the next tick the apexes
                            are still at the origin, so adopting these velocities does not make the previously
                            blocked <InlineMath math="v_{\text{pref}}"/> admissible again. The oscillation
                            seen in VO does not occur, and the pair is a fixed point as long as the relative position changes
                            little. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>설정.</strong> VO 증명에서 쓴 대칭인 두 agent 코스를 그대로 쓴다. A와 B는 중점에
                            대해 점대칭이고 둘 다 <InlineMath math="\alpha = 0.5"/>를 쓴다. A가 어떤 속도{" "}
                            <InlineMath math="v^*"/>로 움직이고, 대칭에 따라 B는 <InlineMath math="-v^*"/>로 움직인다고
                            하자.
                        </p>
                        <BlockMath math="\text{apex}_A = 0.5\, v_A + 0.5\, v_B = 0.5\, v^* + 0.5\,(-v^*) = 0"/>
                        <Terms items={[
                            ["\\text{apex}_A", "이 상태에서 A의 cone apex"],
                            ["v_A,\\ v_B", <>A와 B의 현재 속도. 각각 <InlineMath math="v^*"/>와{" "}
                                <InlineMath math="-v^*"/>다</>],
                        ]}/>
                        <p>
                            같은 계산으로 <InlineMath math="\text{apex}_B = 0"/>이다.{" "}
                            <InlineMath math="\alpha = 0.5"/>이면 두 항이 상쇄되므로, <InlineMath math="v^*"/>가
                            무엇이든 두 apex는 모두 속도 공간의 원점에 놓인다. 반면 VO에서는{" "}
                            <InlineMath math="\text{apex}_A = v_B = -v^*"/>라서 apex가 B의 현재 회피 속도에 따라
                            달라진다.
                        </p>
                        <p>
                            <strong>결론.</strong> 두 agent가 어떤 대칭 쌍 <InlineMath math="(v^*, -v^*)"/>를 쓰든
                            apex는 움직이지 않는다. 그래서 A의 cone은 B의 선택에 좌우되지 않고, 그 반대도 마찬가지다.
                            상대 위치도 부호가 반대이므로(<InlineMath math="\text{rel}_A =
                            -\text{rel}_B"/>) 두 cone은 half-angle <InlineMath math="\phi"/>가 같고 축이 반대다:
                        </p>
                        <BlockMath math="v^* \notin \text{cone}_A \iff -v^* \notin \text{cone}_B"/>
                        <p>
                            A가 자기 cone 밖에서 admissible한 <InlineMath math="v^*"/>를 찾으면, B의 대칭인 선택{" "}
                            <InlineMath math="-v^*"/>도 B의 cone 밖에 있다. 다음 tick에도 apex는 원점에 있으므로, 이
                            속도를 택했다고 해서 막혀 있던 <InlineMath math="v_{\text{pref}}"/>가 다시 admissible해지지
                            않는다. 따라서 VO에서 본 oscillation이 일어나지 않고, 상대 위치가 크게 변하지 않는 동안 이 속도 쌍은
                            고정점이 된다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Deadlock in Dense Scenes", "밀집 환경의 deadlock")}</h2>
            <T
                en={<p>
                    The proof above covers only two agents. The apex terms cancel because there is a single other
                    velocity to average with. With more agents around a shared crossing point there are more
                    cones, but each reciprocal apex still splits the responsibility between <em>this</em> robot
                    and one obstacle. Nothing decides which of several active cones the robot should leave first,
                    or in which rotational direction a whole group should pass.
                </p>}
                ko={<p>
                    위 증명은 agent가 둘일 때만 성립한다. apex의 두 항이 상쇄되는 것은 평균을 낼 상대 속도가 하나뿐이기
                    때문이다. 교차점 주변에 agent가 늘어나면 cone도 늘어나지만, 각 reciprocal apex는 여전히{" "}
                    <em>이</em> 로봇과 obstacle 하나 사이의 책임만 나눈다. 여러 cone이 동시에 걸렸을 때 어느 것부터
                    벗어나야 하는지, 전체가 어느 회전 방향으로 비켜 가야 하는지 정해 주는 규칙은 없다.
                </p>}
            />
            <T
                en={<p>
                    Consider several agents at the vertices of a regular polygon, each heading for the opposite
                    vertex through the shared center. Every agent now faces up
                    to <InlineMath math="n-1"/> cones at once. By rotational symmetry all agents see the same
                    geometry, rotated, so they all turn to the same relative side. With two agents this was
                    enough to pass. Here, each agent's avoidance can be blocked by its neighbor making the same move,
                    and the group can come to a near standstill instead of rotating around the center. The
                    circle-swap preset below avoids this situation. Its lanes are offset from the center, which
                    breaks the rotational symmetry.
                </p>}
                ko={<p>
                    agent 여럿을 정다각형의 꼭짓점에 놓고, 각자 공통의 중심을 지나 맞은편 꼭짓점으로 간다고 하자.
                    이제 각 agent는 최대 <InlineMath math="n-1"/>개의 cone을 동시에 마주한다. 회전 대칭이므로 모든
                    agent가 보는 기하는 회전만 다를 뿐 같고, 모두 자기 기준으로 같은 쪽으로 피한다. agent가 둘일 때는
                    이것으로 충분히 지나갈 수 있었다. 여기서는 똑같이 움직이는 옆 agent가 회피 경로를 막을 수 있다. 그러면
                    전체가 중심을 돌아 빠져나가지 못하고 거의 멈춘 상태가 된다. 아래 circle-swap preset은 이 상황을
                    피하도록 구성했다. lane을 중심에서 어긋나게 놓아 회전 대칭을 깼다.
                </p>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    Head-on is the same nearly symmetric course on which VO oscillated. Raise <InlineMath math="\alpha"/> toward 1
                    and the oscillation returns. At 0.5 both agents keep turning to one side and pass with a gap of
                    about 12 cm, compared with about 2 cm for VO. Circle swap sends four agents through a shared
                    crossing region on offset lanes. With the default settings the offsets alone are enough for all
                    four to pass without turning, and the deadlock described above does not occur.
                </p>}
                ko={<p>
                    head-on은 VO가 oscillation했던 거의 대칭인 코스다. <InlineMath math="\alpha"/>를 1 쪽으로 올리면 oscillation이 다시 나타난다.
                    0.5에서는 두 agent가 한 방향의 회피를 유지하며 약 12cm 간격으로 지나간다. VO에서는 약 2cm였다.
                    circle swap은 네 agent가 서로 어긋난 lane으로 같은 교차 영역을 지나가는 장면이다. 기본 설정에서는
                    이 offset만으로 충분해서 네 agent 모두 방향을 틀지 않고 지나가며, 위에서 설명한 deadlock은 생기지 않는다.
                </p>}
            />
            <RvoSandbox/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    <InlineMath math="\text{rvo.py}"/> and <InlineMath math="\text{rvo.cpp}"/> add the share of the effort{" "}
                    <InlineMath math="\alpha"/> and the apex shift. The cone geometry, candidate grid, and penalized scan come from the
                    module shared with VO. As in VO, once two bodies overlap there is no tangent and no admissible
                    velocity, so the module commands v = 0.
                </p>}
                ko={<p>
                    <InlineMath math="\text{rvo.py}"/>와 <InlineMath math="\text{rvo.cpp}"/>는 share of the effort{" "}
                    <InlineMath math="\alpha"/>와 apex 이동을 추가한다. cone 기하, 후보 grid, penalty 스캔은 VO와 공유하는 모듈의 것을 쓴다.
                    VO와 마찬가지로 두 물체가 이미 겹치면 접선도 admissible한 속도도 없으므로 v = 0을 명령한다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/local_planning/velocity/rvo.py",
                                code: rvoPy,
                                href: `${REPO}/python/navigation/local_planning/velocity/rvo.py`,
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
                                name: "cpp/include/navigation/local_planning/velocity/rvo.hpp",
                                code: rvoHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/velocity/rvo.hpp`,
                            },
                            {
                                name: "cpp/src/local_planning/velocity/rvo.cpp",
                                code: rvoCpp,
                                href: `${REPO}/cpp/src/local_planning/velocity/rvo.cpp`,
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
                    "The reciprocal apex shift on top of the cone and candidate code shared with VO, embedded from the repository sources",
                    "VO와 공유하는 cone·후보 코드에 더해진 reciprocal apex 이동. 저장소 소스를 그대로 불러온 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    J. van den Berg, M. Lin, D. Manocha,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.2008.4543489" target="_blank" rel="noopener noreferrer">
                        <em>Reciprocal Velocity Obstacles for Real-Time Multi-Agent Navigation</em>
                    </a>, Proceedings of IEEE International Conference on Robotics and Automation (ICRA), 2008, pp. 1928–1935.
                </li>
            </ol>
        </>
    )
}

export default Rvo
