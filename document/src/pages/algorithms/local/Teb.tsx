import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import TebSandbox from "../../../components/panels/local/teb/TebSandbox";
import TebHomotopyDemo from "../../../components/panels/local/teb/TebHomotopyDemo";
import TebOptimizationFigure from "../../../components/panels/local/teb/TebOptimizationFigure";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import tebPy from "../../../../../python/navigation/local_planning/band/teb.py?raw";
import tebHpp from "../../../../../cpp/include/navigation/local_planning/band/teb.hpp?raw";
import tebCpp from "../../../../../cpp/src/local_planning/band/teb.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 유도 블록. 다른 알고리즘 페이지와 같은 패턴(본문은 직관, 형식적 전개는 원할 때만 편다).
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Teb = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    An Elastic Band describes only a shape. It is a series of bubbles reshaped by a balance of
                    forces, and it does not say when the robot should be where along the band. The Timed Elastic
                    Band (TEB), introduced by Christoph Rösmann and collaborators in 2012 and extended through
                    2017, keeps the deformable band but makes it a sequence of poses and assigns a time interval to
                    every consecutive pair. A single optimization adjusts the poses and the intervals together. Its
                    cost function covers path tracking, clearance, speed, acceleration, and arrival time. TEB is
                    the method behind the widely used <code>teb_local_planner</code> ROS package.
                </p>}
                ko={<p>
                    Elastic Band가 나타내는 것은 모양뿐이다. 힘의 균형으로 변형되는 bubble 열이고, 로봇이 언제
                    어디에 있어야 하는지는 담고 있지 않다. Christoph Rösmann과 동료들이 2012년에 발표하고
                    2017년까지 확장한 Timed Elastic Band(TEB)는 변형 가능한 band라는 발상을 유지하되,
                    이를 pose sequence로 바꾸고 연속한 pose 쌍마다 시간 구간을 둔다. 하나의 최적화가 pose와 시간 구간을 함께
                    조정한다. 비용함수는 경로 추종, clearance, 속도, 가속도, 도착 시간을 모두 고려한다. 널리 쓰이는
                    ROS 패키지 <code>teb_local_planner</code>가 이 방법을 구현한 것이다.
                </p>}
            />

            <h2>{t("Adding Time to the Band", "band에 시간 간격을 추가한다")}</h2>
            <T
                en={<p>
                    The state is a pose sequence paired with per-segment durations:
                </p>}
                ko={<p>
                    상태는 pose sequence와 구간별 소요 시간을 짝지은 것이다:
                </p>}
            />
            <BlockMath math="\text{poses} = [s_0, \ldots, s_{n-1}],\quad s_i = (x_i, y_i, \theta_i); \qquad \text{dts} = [\Delta T_0, \ldots, \Delta T_{n-2}]"/>
            <T
                en={<Terms items={[
                    ["n", "number of poses currently in the sequence"],
                    ["s_i", "pose i in the sequence: 2D position plus heading"],
                    ["\\Delta T_i", <>time allotted for travel from <InlineMath math="s_i"/> to{" "}
                        <InlineMath math="s_{i+1}"/>, always at least <InlineMath math="\Delta T_{\min}"/></>],
                    ["s_0,\\ s_{n-1}", <>the two fixed endpoints. <InlineMath math="s_0"/> is the robot's executed
                        pose and <InlineMath math="s_{n-1}"/> is the local goal</>],
                ]}/>}
                ko={<Terms items={[
                    ["n", "현재 sequence에 있는 pose의 개수"],
                    ["s_i", "sequence의 i번째 pose. 2D 위치와 heading으로 이루어진다"],
                    ["\\Delta T_i", <><InlineMath math="s_i"/>에서 <InlineMath math="s_{i+1}"/>로 이동하는 데 배정된
                        시간. 항상 <InlineMath math="\Delta T_{\min}"/> 이상</>],
                    ["s_0,\\ s_{n-1}", <>고정된 양 끝점. <InlineMath math="s_0"/>는 로봇이 실제로 도달한 pose,{" "}
                        <InlineMath math="s_{n-1}"/>은 local goal</>],
                ]}/>}
            />
            <T
                en={<p>
                    Every interior pose and every <InlineMath math="\Delta T_i"/> is a free variable of the
                    optimization. The endpoints are fixed, as in Elastic Bands. The goal, however, is not the
                    final goal but a <strong>local goal</strong>. The reference path is clipped to a fixed horizon
                    ahead of the robot's progress along it, and the end of that piece is the local goal. Once the
                    remaining path is shorter than the horizon, the local goal is the final goal.
                </p>}
                ko={<p>
                    모든 내부 pose와 모든 <InlineMath math="\Delta T_i"/>는 최적화의 자유 변수다. 양 끝점은 Elastic
                    Bands와 마찬가지로 고정된다. 다만 끝점은 최종 goal이 아니라 <strong>local goal</strong>이다.
                    로봇이 참조 경로에서 이미 나아간 지점부터 고정된 horizon만큼 경로를 잘라내고, 그 조각의 끝점을
                    local goal로 삼는다. 남은 경로가 horizon보다 짧으면 최종 goal이 그대로 local goal이 된다.
                </p>}
            />

            <h2>{t("Cost Terms", "비용 항")}</h2>
            <T
                en={<p>
                    The cost is a weighted sum of six soft-constraint terms, minimized by gradient descent every
                    tick. The first term pulls the band toward the reference path. The point each pose is pulled
                    to is chosen from the pose's position at the start of the tick and stays fixed during the
                    optimization. If it were allowed to move, the term would never settle:
                </p>}
                ko={<p>
                    비용은 여섯 개의 soft-constraint 항을 각자의 가중치로 더한 값이고, 매 tick gradient descent로
                    최소화한다. 첫 항은 band를 참조 경로 쪽으로 당긴다. 각 pose를 당기는 기준점은 tick 시작 시점의
                    pose 위치로 정하고 최적화 동안 고정한다. 기준점이 함께 움직이면 이 항은 안정되지 않는다:
                </p>}
            />
            <T
                en={<p>
                    <strong>On the solver:</strong> the original TEB formulates this objective as a sparse factor
                    graph and solves it with the Levenberg-Marquardt algorithm. In g2o terms it is a hyper-graph,
                    because a single term can connect more than two variables. The acceleration term, for example,
                    involves three poses and two time intervals. This page's engine minimizes the same kinds of
                    terms with plain gradient descent instead, which is simpler and easy to visualize step by step.
                </p>}
                ko={<p>
                    <strong>solver에 대해.</strong> 원래 TEB는 이 목적함수를 sparse factor graph로 구성하고
                    Levenberg-Marquardt 알고리즘으로 푼다. g2o에서는 이를 hyper-graph라고 부른다. 항 하나가 변수를 셋
                    이상 연결할 수 있기 때문이다. 예를 들어 가속도 항에는 pose 세 개와 시간 구간 두 개가 들어간다. 이
                    페이지의 엔진은 같은 종류의 항들을 단순한 gradient descent로 최소화한다. 구현이 간단하고 단계별로
                    시각화하기 쉬워서다.
                </p>}
            />
            <BlockMath math="f_{\text{path}} = w_{\text{path}} \sum_{i=1}^{n-2} \lVert p_i - v_i \rVert^2"/>
            <T
                en={<Terms items={[
                    ["f_{\\text{path}}", "reference-tracking cost, summed over internal poses only"],
                    ["p_i", "the (x, y) position of interior pose i, a variable of the optimization"],
                    ["v_i", <>the anchor for pose i: the point on the clipped reference path nearest to{" "}
                        <InlineMath math="p_i"/> at the start of this tick's optimization, held fixed for the whole tick</>],
                    ["w_{\\text{path}}", "reference-tracking weight"],
                ]}/>}
                ko={<Terms items={[
                    ["f_{\\text{path}}", "참조 경로 추종 비용. 내부 pose에 대해서만 합산"],
                    ["p_i", "내부 pose i의 (x, y) 위치. 최적화 변수"],
                    ["v_i", <>pose i의 anchor. 이번 tick의 최적화를 시작할 때 <InlineMath math="p_i"/>에서 가장 가까운,
                        잘라낸 참조 경로 위의 점이며 tick 내내 고정된다</>],
                    ["w_{\\text{path}}", "참조 경로 추종 가중치"],
                ]}/>}
            />
            <T
                en={<p>
                    The second term keeps distance from obstacles. A gradient needs a distance that changes as{" "}
                    <InlineMath math="p_i"/> moves, and the grid-quantized clearance used for the bubble radii in
                    Elastic Bands does not. This term therefore uses the distance to the <em>center</em> of the
                    nearest occupied cell:
                </p>}
                ko={<p>
                    두 번째 항은 장애물과 거리를 두게 한다. gradient를 구하려면 <InlineMath math="p_i"/>가 움직일 때
                    함께 변하는 거리가 필요한데, Elastic Bands의 bubble 반경에 쓴 clearance는 grid로 양자화돼 있어
                    그렇지 않다. 그래서 가장 가까운 occupied cell의 <em>중심</em>까지 거리를 쓴다:
                </p>}
            />
            <BlockMath math="g_i = \max\big(0,\ d_{\min} - \tilde d_i\big), \qquad f_{\text{obs}} = w_{\text{obstacle}} \sum_{i=1}^{n-2} g_i^2"/>
            <T
                en={<Terms items={[
                    ["\\tilde d_i", <>continuous distance from <InlineMath math="p_i"/> to the nearest occupied cell
                        center. If there is none within <InlineMath math="d_{\min}"/>,{" "}
                        <InlineMath math="g_i = 0"/></>],
                    ["d_{\\min}", "activation distance. Obstacles at or beyond it contribute nothing"],
                    ["g_i", <>clearance violation at pose i, positive only when <InlineMath math="p_i"/> is closer
                        than <InlineMath math="d_{\min}"/> to an obstacle</>],
                    ["f_{\\text{obs}}", "obstacle-clearance cost"],
                    ["w_{\\text{obstacle}}", "obstacle-clearance weight"],
                ]}/>}
                ko={<Terms items={[
                    ["\\tilde d_i", <><InlineMath math="p_i"/>에서 가장 가까운 occupied cell 중심까지의 연속 거리.{" "}
                        <InlineMath math="d_{\min}"/> 안에 occupied cell이 없으면 <InlineMath math="g_i = 0"/></>],
                    ["d_{\\min}", "활성화 거리. 이 거리 이상 떨어진 장애물은 비용에 기여하지 않는다"],
                    ["g_i", <>pose i의 clearance 위반량. <InlineMath math="p_i"/>가 장애물에{" "}
                        <InlineMath math="d_{\min}"/>보다 가까울 때만 양수</>],
                    ["f_{\\text{obs}}", "장애물 clearance 비용"],
                    ["w_{\\text{obstacle}}", "장애물 clearance 가중치"],
                ]}/>}
            />
            <T
                en={<p>
                    The third and fourth terms are soft limits on the velocity and acceleration of each segment. The
                    state does not store speed directly, so it is computed as distance divided by time. In the
                    paper the penalty starts a margin <InlineMath math="\epsilon"/> before the limit. This
                    implementation applies <InlineMath math="\max(0, \cdot)^2"/> from the limit itself:
                </p>}
                ko={<p>
                    세 번째와 네 번째 항은 각 구간의 속도와 가속도에 대한 soft 한계다. 상태에는 속도가 직접 들어 있지
                    않으므로 거리를 시간으로 나눠 계산한다. 논문의 penalty는 한계보다 여유{" "}
                    <InlineMath math="\epsilon"/>만큼 앞에서부터 걸리지만, 이 구현은 한계를 넘는 순간부터{" "}
                    <InlineMath math="\max(0, \cdot)^2"/>을 적용한다:
                </p>}
            />
            <BlockMath math="\begin{gathered} v_i = \frac{\ell_i}{\Delta T_i},\quad \omega_i = \frac{\operatorname{wrap}(\theta_{i+1} - \theta_i)}{\Delta T_i}, \\[6pt] f_{\text{vel}} = w_{\text{velocity}} \sum_{i=0}^{n-2} \Big[ \max(0, v_i - v_{\max})^2 + \max(0, |\omega_i| - \omega_{\max})^2 \Big] \end{gathered}"/>
            <T
                en={<Terms items={[
                    ["\\ell_i", <>chord length <InlineMath math="\lVert p_{i+1} - p_i \rVert"/> of segment i</>],
                    ["v_i,\\ \\omega_i", <>linear and angular speed on segment i, computed from the two poses
                        and <InlineMath math="\Delta T_i"/></>],
                    ["v_{\\max},\\ \\omega_{\\max}", "the robot's speed and turn-rate limits"],
                    ["f_{\\text{vel}}", <>velocity-limit cost, zero when both <InlineMath math="v_i"/>{" "}
                        and <InlineMath math="\omega_i"/> are within their limits</>],
                    ["w_{\\text{velocity}}", "velocity-limit weight"],
                ]}/>}
                ko={<Terms items={[
                    ["\\ell_i", <>구간 i의 chord 길이 <InlineMath math="\lVert p_{i+1} - p_i \rVert"/></>],
                    ["v_i,\\ \\omega_i", <>구간 i의 translational velocity와 angular velocity. 두 pose와 <InlineMath math="\Delta T_i"/>로
                        계산한다</>],
                    ["v_{\\max},\\ \\omega_{\\max}", "로봇의 최고 속도와 최대 angular velocity"],
                    ["f_{\\text{vel}}", <>속도 한계 비용. <InlineMath math="v_i"/>와{" "}
                        <InlineMath math="\omega_i"/>가 모두 한계 안이면 0</>],
                    ["w_{\\text{velocity}}", "속도 한계 가중치"],
                ]}/>}
            />
            <BlockMath math="a_i = \frac{v_{i+1} - v_i}{0.5(\Delta T_i + \Delta T_{i+1})}, \qquad f_{\text{acc}} = w_{\text{acceleration}} \sum_{i=0}^{n-3} \max(0, |a_i| - a_{\max})^2"/>
            <T
                en={<Terms items={[
                    ["a_i", "translational acceleration between segments i and i+1"],
                    ["a_{\\max}", "the robot's acceleration limit"],
                    ["f_{\\text{acc}}", "acceleration-limit cost. This implementation covers translational acceleration only and leaves out rotational acceleration"],
                    ["w_{\\text{acceleration}}", "acceleration-limit weight"],
                ]}/>}
                ko={<Terms items={[
                    ["a_i", "구간 i와 i+1 사이의 translational 가속도"],
                    ["a_{\\max}", "로봇의 가속 한계"],
                    ["f_{\\text{acc}}", "가속 한계 비용. 이 구현은 translational 가속도만 다루고 회전 가속도 항은 뺐다"],
                    ["w_{\\text{acceleration}}", "가속 한계 가중치"],
                ]}/>}
            />
            <T
                en={<p>
                    The fifth term is what makes this a <em>timed</em> band. It penalizes the time intervals
                    directly, so the optimizer shortens them wherever no other term prevents it:
                </p>}
                ko={<p>
                    다섯 번째 항 때문에 이 방법을 <em>시간이 있는</em> band라고 부른다. 시간 구간 자체에 비용을 매겨,
                    다른 항이 막지 않는 한 더 빨리 움직이게 한다:
                </p>}
            />
            <BlockMath math="f_{\text{time}} = w_{\text{time}} \sum_{i=0}^{n-2} \Delta T_i"/>
            <T
                en={<Terms items={[
                    ["f_{\\text{time}}", "time-optimality cost, proportional to the total planned time"],
                    ["w_{\\text{time}}", <>time-optimality weight. Raising it shrinks <InlineMath math="\Delta T"/> as far
                        as the other five terms allow</>],
                ]}/>}
                ko={<Terms items={[
                    ["f_{\\text{time}}", "시간 최적성 비용. 계획한 전체 시간에 비례한다"],
                    ["w_{\\text{time}}", <>시간 최적성 가중치. 올릴수록 나머지 다섯 항이 허용하는 범위에서{" "}
                        <InlineMath math="\Delta T"/>가 줄어든다</>],
                ]}/>}
            />
            <T
                en={<p>
                    The original g2o edge minimizes the sum of <em>squared</em> intervals{" "}
                    <InlineMath math="\sum_k \Delta T_k^2"/> instead. The linear sum used here gives every segment the
                    same constant gradient regardless of the size of <InlineMath math="\Delta T_i"/>.
                </p>}
                ko={<p>
                    원래 TEB의 g2o edge는 구간 시간의 <em>제곱</em> 합 <InlineMath math="\sum_k \Delta T_k^2"/>을
                    최소화한다. 여기서 쓰는 선형 합은 <InlineMath math="\Delta T_i"/>의 크기와 무관하게 모든 구간에
                    같은 상수 gradient를 준다.
                </p>}
            />
            <T
                en={<p>
                    The sixth term has no counterpart in Elastic Bands. It accounts for a robot that cannot slide
                    sideways. Nothing so far stops the optimizer from moving <InlineMath math="p_i"/> in a direction
                    that disagrees with its heading <InlineMath math="\theta_i"/>. The{" "}
                    <strong>nonholonomic kinematics</strong> term, introduced by Rösmann et al. in the 2012 TEB paper,
                    penalizes this. It follows from a two-pose circular-arc model, derived below:
                </p>}
                ko={<p>
                    여섯 번째 항은 Elastic Bands에 없던 것으로, 옆으로 미끄러질 수 없는 로봇을 위한 항이다. 지금까지의
                    항만으로는 최적화가 <InlineMath math="p_i"/>를 그 pose의 heading{" "}
                    <InlineMath math="\theta_i"/>와 어긋나는 방향으로 옮겨도 막을 수 없다. Rösmann과 동료들이 2012년
                    TEB 논문에서 도입한 <strong>nonholonomic kinematics</strong> 항이 이런 이동에 penalty를 준다. 아래에서
                    two-pose arc 모델로 유도한다:
                </p>}
            />
            <BlockMath math="h_i = (\cos\theta_i + \cos\theta_{i+1})\, \Delta y_i - (\sin\theta_i + \sin\theta_{i+1})\, \Delta x_i, \qquad f_{\text{kin}} = w_{\text{kinematics}} \sum_{i=0}^{n-2} h_i^2"/>
            <T
                en={<Terms items={[
                    ["\\Delta x_i,\\ \\Delta y_i", <>components of the chord <InlineMath math="d_i = p_{i+1} - p_i"/></>],
                    ["h_i", <>two-pose arc residual. It is zero when <InlineMath math="s_i"/> and{" "}
                        <InlineMath math="s_{i+1}"/> lie on a common constant-curvature arc (Rösmann et al. 2012)</>],
                    ["f_{\\text{kin}}", "nonholonomic kinematics cost (Rösmann et al. 2012)"],
                    ["w_{\\text{kinematics}}", "kinematics weight. Usually the largest of the six, because a pose sequence the robot cannot follow makes the other terms meaningless"],
                ]}/>}
                ko={<Terms items={[
                    ["\\Delta x_i,\\ \\Delta y_i", <>chord <InlineMath math="d_i = p_{i+1} - p_i"/>의 성분</>],
                    ["h_i", <>two-pose arc 잔차. <InlineMath math="s_i"/>와 <InlineMath math="s_{i+1}"/>이 곡률이 일정한
                        같은 arc 위에 있으면 0이 된다 (Rösmann et al. 2012)</>],
                    ["f_{\\text{kin}}", "nonholonomic kinematics 비용 (Rösmann et al. 2012)"],
                    ["w_{\\text{kinematics}}", "kinematics 가중치. 보통 여섯 항 중 가장 크다. 로봇이 따라갈 수 없는 pose sequence라면 나머지 항을 줄여도 의미가 없기 때문이다"],
                ]}/>}
            />
            <TebOptimizationFigure/>

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li><strong>Cost: <InlineMath math="O(n)"/> per gradient iteration, with a fixed number of
                            iterations per tick.</strong> The gradient of every term touches only a constant number
                            of neighboring poses, so one pass is linear in the pose count. The pass runs a
                            fixed <InlineMath math="\text{iterations}"/> times with no early exit.</li>
                        <li><strong>Soft constraints only.</strong> Every limit above is a penalty, not a hard bound.
                            If other terms pull harder, a segment can end the tick slightly
                            over <InlineMath math="v_{\max}"/>. Command extraction clamps the final{" "}
                            <InlineMath math="v"/> and <InlineMath math="\omega"/>, so the executed command always
                            respects the speed and turn-rate limits. Clearance has no such final check and rests on
                            the penalty alone.</li>
                        <li><strong>No global optimality and no completeness.</strong> Gradient descent from a
                            warm-started band finds a nearby local optimum. The limitation is the same as in Elastic
                            Bands, over a larger space of position, heading, and time.</li>
                        <li><strong>Time-optimal only relative to the other five terms.</strong> Raising{" "}
                            <InlineMath math="w_{\text{time}}"/> shrinks <InlineMath math="\Delta T"/> as far as the
                            other terms allow. It does not solve a time-optimal control problem on its own.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>비용: gradient 반복 1회당 <InlineMath math="O(n)"/>, tick당 반복 횟수는
                            고정.</strong> 각 항의 gradient는 이웃한 pose 몇 개에만 걸리므로 한 번의 계산은 pose 수에
                            선형이다. 이 계산을 early termination 없이 고정된 <InlineMath math="\text{iterations}"/>회
                            반복한다.</li>
                        <li><strong>모든 제약이 soft constraint다.</strong> 위의 한계는 모두 penalty일 뿐 반드시 지켜야
                            하는 제약은 아니다. 다른 항이 더 세게 당기면 어떤 구간이 <InlineMath math="v_{\max}"/>를
                            조금 넘긴 채 tick이 끝날 수 있다. 명령을 뽑을 때 최종 <InlineMath math="v"/>와{" "}
                            <InlineMath math="\omega"/>를 clamp하므로, 실행되는 명령은 속도와 angular velocity 한계를 항상
                            지킨다. 하지만 clearance는 이런 최종 검사 없이 penalty에만 의존한다.</li>
                        <li><strong>global optimality도 completeness도 없다.</strong> warm start한 band에서 출발하는 gradient
                            descent는 근처의 local optimum해를 찾는다. Elastic Bands와 같은 한계이며, 탐색 공간만 위치,
                            heading, 시간을 합친 공간으로 커졌다.</li>
                        <li><strong>시간 최적성은 나머지 다섯 항에 상대적이다.</strong>{" "}
                            <InlineMath math="w_{\text{time}}"/>을 올리면 다른 항이 허용하는 범위에서{" "}
                            <InlineMath math="\Delta T"/>가 줄어든다. 시간 최적 제어 문제를 따로 푸는 것은
                            아니다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Every tick projects the robot onto the reference path, decides whether to rebuild the band or
                    continue from the last one, and resizes it to a suitable number of segments. It then runs a
                    fixed number of gradient steps and extracts a command from the first segment.
                </p>}
                ko={<p>
                    매 tick 로봇을 참조 경로에 사영하고, band를 새로 만들지 지난 tick의 band를 이어 쓸지 정한 다음,
                    구간 수가 적당하도록 resize한다. 이어서 고정된 횟수만큼 gradient step을 수행하고 첫 구간에서
                    명령을 뽑는다.
                </p>}
            />
            <Pseudocode code={`idx ← advance_closest_index(path, robot_xy, idx)                     # 1
origin ← closest_point_on_segment(robot_xy, path[idx], path[idx+1])
local_goal, clip ← clip_forward(path, idx, origin, horizon)          # 2
if band is empty or dist(band[-1], local_goal) > reinit_distance:    # 3
    band ← init_band(resample(clip, v_max * dt_ref))
else:
    while len(band) > 2 and segment_t(robot_xy, band[0], band[1]) >= 1:  # 4
        pop_front(band)
band[0] ← (x, y, theta)                                              # 5
band[-1] ← local_goal
if len(band) < 3:                                                    # 6
    return heading_control(local_goal)
resize(band)                                                          # 7
anchors ← [nearest_point_on(clip, p_i) for interior i]                # 8
for k in 1..iterations:                                               # 9
    g ← 0
    accumulate: path -> obstacle -> velocity -> acceleration -> kinematics -> time   # 10
    for i in interior poses:
        p_i ← p_i - clamp(step_alpha * g[p_i], max_step_xy, max_step_theta)
    for i in segments:
        dt_i ← max(dt_min, dt_i - clamp(step_alpha * g[dt_i], max_step_dt))          # 11
emit(band_updated)
v ← clamp(sign(d_0 . heading) * ell_0 / dt_0, v_max)                  # 12
omega ← clamp(wrap(theta_1 - theta_0) / dt_0, omega_max)
return (v, omega)`}/>
            <T
                en={<ol>
                    <li>Project the robot onto the reference path. The segment index only moves forward. It is
                        separate from the band's own warm-start check in step 4.</li>
                    <li>Clip the reference path from that projection out to a fixed horizon. The endpoint of the
                        clipped piece is this tick's local goal.</li>
                    <li>Rebuild from scratch if there is no band yet, or if the end of last tick's band is too far
                        from the current local goal. The local goal advances with the robot, and at a corner of the
                        path it can move away from the band's end quickly.</li>
                    <li>Otherwise warm-start by dropping the poses the robot has already passed. This is judged
                        against the band's <em>own</em> first segment. The closest-segment index from step 1 refers to the
                        undeformed reference path and does not apply here.</li>
                    <li>Re-pin both endpoints: the front to the executed pose, the end to the local goal.</li>
                    <li><strong>Degenerate case:</strong> if fewer than three poses are left, there is no interior
                        pose to optimize and the robot is practically at the local goal. Skip the solver and steer
                        straight at it with proportional heading control, as Elastic Bands does when extracting its
                        command.</li>
                    <li>Resize. Split any segment whose <InlineMath math="\Delta T"/> exceeds{" "}
                        <InlineMath math="1.5 \cdot \Delta T_{\text{ref}}"/> at a midpoint pose, averaging the headings
                        with angle wrapping. Merge any segment
                        below <InlineMath math="0.5 \cdot \Delta T_{\text{ref}}"/> with its neighbor. This keeps the
                        pose count stable as the band deforms tick after tick.</li>
                    <li>Fix the path anchor of every interior pose once, before the optimization moves anything. The
                        anchor is the point on the clipped reference path nearest to the pose's <em>current</em>{" "}
                        position. If anchors were recomputed during the optimization, the term would keep chasing a
                        moving target.</li>
                    <li>Run a fixed number of gradient steps, with no convergence check and no early exit.</li>
                    <li><strong>Pitfall:</strong> to make results reproducible, the gradients must always be
                        accumulated in the same order: path, obstacle, velocity, acceleration, kinematics, time, with
                        poses in ascending index within each term. Floating-point addition is not associative, so a
                        different order can change the last bit. After enough iterations that difference can flip a
                        discrete decision, such as which segment is split in the resize, and lead to a different
                        trajectory.</li>
                    <li><strong>Another pitfall:</strong> the <InlineMath math="\Delta T"/> update is bounded below
                        by <InlineMath math="\Delta T_{\min}"/>. Without this bound a large gradient step could
                        push <InlineMath math="\Delta T"/> to zero or below. The next iteration would then divide by
                        zero or flip the sign of a velocity, and the solution would diverge.</li>
                    <li>Only the first segment produces a command. The rest of the band determines where that segment
                        points and how much time it gets. If the optimized first step lies behind the robot's current
                        heading, the sign makes the robot reverse briefly.</li>
                </ol>}
                ko={<ol>
                    <li>로봇을 참조 경로에 사영한다. 세그먼트 index는 앞으로만 움직인다. 4단계에서 band를 warm start할
                        때 쓰는 기준과는 별개다.</li>
                    <li>그 사영점부터 고정 horizon까지 참조 경로를 잘라낸다. 잘라낸 조각의 끝점이 이번 tick의 local
                        goal이다.</li>
                    <li>band가 아직 없거나, 지난 tick band의 끝점이 지금의 local goal에서 너무 멀면 처음부터 다시
                        만든다. local goal은 로봇과 함께 앞으로 나아가며, 경로가 꺾이는 곳에서는 band 끝점과 금세 벌어질
                        수 있다.</li>
                    <li>그렇지 않으면 warm start한다. 로봇이 이미 지나친 pose를 버리되, band <em>자신의</em> 첫 구간을
                        기준으로 판단한다. 1단계의 closest-segment index는 변형되지 않은 참조 경로에 대한 값이라 여기에는 맞지
                        않는다.</li>
                    <li>양 끝점을 다시 고정한다. 앞쪽 끝은 로봇이 실제로 도달한 pose에, 뒤쪽 끝은 local goal에
                        고정한다.</li>
                    <li><strong>퇴화 케이스.</strong> pose가 셋 미만이면 최적화할 내부 pose가 없다. 로봇이 사실상 local
                        goal에 도달한 상태다. solver를 건너뛰고 비례 heading 제어로 local goal을 향해 간다. Elastic Bands가
                        명령을 뽑을 때 쓰는 방식과 같다.</li>
                    <li>Resize. <InlineMath math="\Delta T"/>가{" "}
                        <InlineMath math="1.5 \cdot \Delta T_{\text{ref}}"/>보다 큰 구간은 중간 pose를 넣어 둘로 나눈다.
                        중간 pose의 heading은 각도 wrap을 고려해 평균 낸다.{" "}
                        <InlineMath math="0.5 \cdot \Delta T_{\text{ref}}"/>보다 작은 구간은 이웃과 합친다. band가 tick마다
                        변형돼도 pose 수가 지나치게 늘거나 줄지 않게 한다.</li>
                    <li>최적화를 시작하기 전에 모든 내부 pose의 경로 추종 anchor를 한 번만 정한다. pose의{" "}
                        <em>현재</em> 위치에서 가장 가까운, 잘라낸 참조 경로 위의 점이다. 최적화 도중에 anchor를 다시
                        계산하면 이 항은 움직이는 목표를 계속 쫓게 된다.</li>
                    <li>고정된 횟수만큼 gradient step을 수행한다. 수렴 검사도 early termination도 없다.</li>
                    <li><strong>주의할 점.</strong> 결과를 재현하려면 gradient를 항상 같은 순서로 누적해야 한다. path,
                        obstacle, velocity, acceleration, kinematics, time 순서이고, 각 항 안에서는 pose index
                        오름차순이다. 부동소수점 덧셈은 결합법칙이 성립하지 않아 순서가 다르면 마지막 비트가 달라질 수
                        있다. 반복이 쌓이면 이 차이가 resize에서 어느 구간을 나눌지 같은 이산적인 결정을 바꿔 다른
                        trajectory로 이어질 수 있다.</li>
                    <li><strong>또 하나 주의할 점.</strong> <InlineMath math="\Delta T"/>를 갱신할 때{" "}
                        <InlineMath math="\Delta T_{\min}"/>을 하한으로 둔다. 하한이 없으면 큰 gradient step이{" "}
                        <InlineMath math="\Delta T"/>를 0이나 음수로 만들 수 있다. 그러면 다음 반복에서 속도를 계산할 때
                        0으로 나누거나 부호가 뒤집혀 해가 발산한다.</li>
                    <li>명령은 첫 구간에서만 나온다. 나머지 band는 첫 구간의 방향과 시간을 정하는 역할을 한다. 최적화된 첫
                        step이 로봇의 현재 heading 뒤쪽에 있으면 부호에 따라 짧게 후진한다.</li>
                </ol>}
            />

            <Proof title={t(
                "Derivation (the two-pose arc constraint)",
                "유도 (two-pose arc 제약)",
            )}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Assume poses <InlineMath math="s_i = (p_i, \theta_i)"/>{" "}
                            and <InlineMath math="s_{i+1} = (p_{i+1}, \theta_{i+1})"/> lie on a common arc of
                            constant curvature. This is the two-pose arc model. By the tangent-chord angle theorem,
                            the chord between two points on a circle makes equal angles with the tangents at those
                            points. The chord direction therefore bisects the two tangent
                            directions <InlineMath math="\theta_i"/> and <InlineMath math="\theta_{i+1}"/>.
                        </p>
                        <p>
                            The bisector can be written without averaging the angles explicitly. The sum of two unit
                            vectors points along the bisector of the angle between them, so the bisector direction is:
                        </p>
                        <BlockMath math="u_i = (\cos\theta_i + \cos\theta_{i+1},\ \sin\theta_i + \sin\theta_{i+1})"/>
                        <Terms items={[
                            ["u_i", "sum of the two heading unit vectors, pointing along their angle bisector"],
                            ["\\theta_i,\\ \\theta_{i+1}", "headings at the two poses"],
                        ]}/>
                        <p>
                            The two-pose arc assumption requires this bisector to be parallel to the chord{" "}
                            <InlineMath math="d_i = p_{i+1} - p_i"/>. Two 2D vectors{" "}
                            <InlineMath math="u = (u_x, u_y)"/> and <InlineMath math="w = (w_x, w_y)"/> are
                            parallel if and only if their cross product vanishes:
                        </p>
                        <BlockMath math="u_x w_y - u_y w_x = 0"/>
                        <Terms items={[
                            ["u_x w_y - u_y w_x", "2D cross product of u and w, zero if and only if the two vectors are parallel (or one of them is zero)"],
                        ]}/>
                        <p>
                            Substituting <InlineMath math="u = u_i"/> and <InlineMath math="w = d_i =
                            (\Delta x_i, \Delta y_i)"/>:
                        </p>
                        <BlockMath math="(\cos\theta_i + \cos\theta_{i+1})\, \Delta y_i - (\sin\theta_i + \sin\theta_{i+1})\, \Delta x_i = 0"/>
                        <Terms items={[
                            ["\\Delta x_i,\\ \\Delta y_i", <>components of the chord <InlineMath math="d_i = p_{i+1} - p_i"/></>],
                        ]}/>
                        <p>
                            The left-hand side is the <InlineMath math="h_i"/> of the cost term above, so every pose
                            pair that satisfies the two-pose arc assumption has <InlineMath math="h_i = 0"/>. Squaring
                            and weighting it turns the constraint into a soft penalty. Pose pairs that satisfy it cost
                            nothing, and the cost grows as the chord deviates from the bisector direction.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> pose <InlineMath math="s_i = (p_i, \theta_i)"/>와{" "}
                            <InlineMath math="s_{i+1} = (p_{i+1}, \theta_{i+1})"/>이 곡률이 일정한 같은 arc 위에
                            있다고 하자. 이것이 two-pose arc 모델이다. 접선과 현이 이루는 각에 관한 정리에 따르면 원
                            위의 두 점을 잇는 현은 각 점의 접선과 같은 각을 이룬다. 따라서 현의 방향은 두 접선 방향{" "}
                            <InlineMath math="\theta_i"/>와 <InlineMath math="\theta_{i+1}"/>을 이등분한다.
                        </p>
                        <p>
                            이등분선은 각도를 직접 평균 내지 않고도 쓸 수 있다. 두 단위 벡터의 합은 둘 사이 각의
                            이등분선 방향을 가리키므로, 이등분선 방향은 다음과 같다:
                        </p>
                        <BlockMath math="u_i = (\cos\theta_i + \cos\theta_{i+1},\ \sin\theta_i + \sin\theta_{i+1})"/>
                        <Terms items={[
                            ["u_i", "두 pose의 heading 단위벡터의 합. 그 둘의 각 이등분선 방향을 가리킨다"],
                            ["\\theta_i,\\ \\theta_{i+1}", "두 pose에서의 heading"],
                        ]}/>
                        <p>
                            two-pose arc 가정이 성립하려면 이 이등분선이 현 <InlineMath math="d_i = p_{i+1} -
                            p_i"/>와 평행해야 한다. 2D 벡터 <InlineMath math="u = (u_x, u_y)"/>와{" "}
                            <InlineMath math="w = (w_x, w_y)"/>가 평행할 필요충분조건은 외적이 0인 것이다:
                        </p>
                        <BlockMath math="u_x w_y - u_y w_x = 0"/>
                        <Terms items={[
                            ["u_x w_y - u_y w_x", "u와 w의 2D 외적. 두 벡터가 평행(또는 어느 하나가 영벡터)일 때만 0"],
                        ]}/>
                        <p>
                            <InlineMath math="u = u_i"/>, <InlineMath math="w = d_i = (\Delta x_i, \Delta
                            y_i)"/>를 대입하면:
                        </p>
                        <BlockMath math="(\cos\theta_i + \cos\theta_{i+1})\, \Delta y_i - (\sin\theta_i + \sin\theta_{i+1})\, \Delta x_i = 0"/>
                        <Terms items={[
                            ["\\Delta x_i,\\ \\Delta y_i", <>현 <InlineMath math="d_i = p_{i+1} - p_i"/>의 성분</>],
                        ]}/>
                        <p>
                            좌변은 위 비용 항의 <InlineMath math="h_i"/>다. 따라서 two-pose arc 가정을 만족하는 pose
                            쌍에서는 <InlineMath math="h_i = 0"/>이다. 이를 제곱해 가중치를 곱하면 제약이 soft penalty로
                            바뀐다. 가정을 만족하는 pose 쌍은 비용이 0이고, 현이 이등분선 방향에서 벗어날수록 비용이
                            커진다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Restriction to One Homotopy Class", "homotopy class를 벗어나지 못하는 한계")}</h2>
            <T
                en={<p>
                    Every optimization step moves each pose a small distance, so the band can slide along an
                    obstacle but does not jump <em>across</em> it. Whichever side of the obstacle the reference path
                    chose, the optimizer stays in that homotopy class and only improves the detour within it. In the
                    demo below, a straight corridor 2 m wide is open under the block, but the reference path goes
                    around the block from above. The band optimizes that detour and the robot travels about 19 m,
                    although the direct route is about 7.5 m. Later work addresses this by optimizing several TEBs in
                    parallel, one per distinct homotopy class, and switching to the one with the lowest cost
                    (Rösmann et al. 2017, in the references).
                </p>}
                ko={<p>
                    최적화 한 step은 각 pose를 조금씩만 옮긴다. 그래서 band는 장애물을 따라 미끄러질 수는 있어도
                    장애물을 <em>건너뛰지는</em> 못한다. reference path가 장애물의 어느 쪽을 지나든 최적화는 그 homotopy
                    class에 머물면서 우회로를 다듬을 뿐이다. 아래 데모에서는 블록 아래로 폭 2m의 직선 통로가 열려 있지만
                    reference path는 블록 위로 돌아간다. band는 이 우회로를 최적화하고, 직선으로 가면 약 7.5m인 길을
                    로봇은 약 19m 이동한다. 후속 연구는 서로 다른 homotopy class마다 TEB를 하나씩 병렬로 최적화하고 비용이
                    가장 낮은 것으로 전환해 이 문제를 해결한다(참고문헌의 Rösmann 외, 2017).
                </p>}
            />
            <TebHomotopyDemo/>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs TEB live in your browser. The pose sequence is drawn with segment thickness
                    proportional to its <InlineMath math="\Delta T"/>, so a thicker segment takes longer to cross.
                    Raise <InlineMath math="w_{\text{time}}"/> and the band cuts each corner more tightly. In the
                    sharp-corner preset, the turn-rate limit makes the robot slow down at the corner.
                </p>}
                ko={<p>
                    아래 sandbox는 브라우저에서 TEB를 직접 실행한다. pose sequence의 각 구간은{" "}
                    <InlineMath math="\Delta T"/>에 비례한 굵기로 그려진다. 굵은 구간일수록 지나는 데 오래 걸린다.{" "}
                    <InlineMath math="w_{\text{time}}"/>을 올리면 band가 코너를 더 바짝 돈다. sharp corner
                    preset에서는 angular velocity 한계 때문에 로봇이 코너에서 감속한다.
                </p>}
            />
            <TebSandbox/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation below follows the algorithm above: progress projection and clip, warm start or
                    reinitialization, resize, fixed-order gradient accumulation, and the clamped update. The code is
                    the repository source itself.
                </p>}
                ko={<p>
                    아래 구현은 위 알고리즘을 그대로 따른다. 참조 경로 사영과 clip, warm start와 재초기화 판정, resize, 고정
                    순서 gradient 누적, clamp 갱신으로 이루어진다. 코드는 저장소의 실제 소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/local_planning/band/teb.py",
                                code: tebPy,
                                href: `${REPO}/python/navigation/local_planning/band/teb.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/navigation/local_planning/band/teb.hpp",
                                code: tebHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/band/teb.hpp`,
                            },
                            {
                                name: "cpp/src/local_planning/band/teb.cpp",
                                code: tebCpp,
                                href: `${REPO}/cpp/src/local_planning/band/teb.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "Progress projection and clip, warm start versus reinitialization, resize, and the fixed-order gradient solver, embedded from the repository sources",
                    "참조 경로 사영과 clip, warm start와 재초기화 판정, resize, 고정 순서 gradient solver. 저장소 소스를 그대로 불러온 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    C. Rösmann, F. Feiten, T. Wösch, F. Hoffmann, T. Bertram,{" "}
                    <em>Trajectory Modification Considering Dynamic Constraints of Autonomous Robots</em>,
                    Proceedings of ROBOTIK 2012, 7th German Conference on Robotics.{" "}
                    <a href="https://ieeexplore.ieee.org/document/6309484" target="_blank"
                       rel="noopener noreferrer">
                        IEEE Xplore 6309484
                    </a>
                </li>
                <li>
                    C. Rösmann, F. Feiten, T. Wösch, F. Hoffmann, T. Bertram,{" "}
                    <a href="https://doi.org/10.1109/ECMR.2013.6698833" target="_blank" rel="noopener noreferrer">
                        <em>Efficient Trajectory Optimization Using a Sparse Model</em>
                    </a>, Proceedings of the European Conference on Mobile Robots (ECMR) 2013.
                </li>
                <li>
                    C. Rösmann, F. Hoffmann, T. Bertram,{" "}
                    <a href="https://doi.org/10.1016/j.robot.2016.11.007" target="_blank" rel="noopener noreferrer">
                        <em>Integrated Online Trajectory Planning and Optimization in Distinctive Topologies</em>
                    </a>, Robotics and Autonomous Systems, vol. 88, pp. 142–153, 2017.
                </li>
            </ol>
        </>
    )
}

export default Teb
