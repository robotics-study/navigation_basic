import {T, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import ArcCandidates from "../../components/panels/intro/ArcCandidates";
import LocalVelocityWindow from "../../components/panels/intro/LocalVelocityWindow";
import LocalPursuitGeometry from "../../components/panels/intro/LocalPursuitGeometry";

const LocalPlanning = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Local planning is the part of navigation that moves the robot. The global planner
                    computes a path on a map. The local planner turns that path into velocity commands,
                    taking into account the surroundings the sensors currently see.
                </p>}
                ko={<p>
                    Local planning은 navigation에서 로봇을 실제로 움직이는 부분이다. global planner가 지도
                    위에서 경로를 계산해 넘겨주면, local planner는 센서로 본 현재 주변 상황에 맞춰 그 경로를
                    속도 명령으로 바꾼다.
                </p>}
            />

            <h2>{t("Why a Second Planner", "왜 planner가 하나 더 필요한가")}</h2>
            <T
                en={<>
                    <p>
                        The global plan alone is not enough, for three reasons:
                    </p>
                    <ul>
                        <li><strong>The map goes out of date.</strong> People walk by, doors close, and
                            furniture moves. The world may have changed since the path was computed.</li>
                        <li><strong>The robot is not a point.</strong> Real platforms have velocity
                            and acceleration limits, and often nonholonomic constraints. A
                            differential-drive robot cannot slide sideways onto the path.</li>
                        <li><strong>Time.</strong> Control runs at 10–100 Hz. Replanning globally at
                            that rate is wasteful when most of the plan is still valid.</li>
                    </ul>
                    <p>
                        So the two roles are separated. The global planner runs rarely and looks far
                        ahead. The local planner runs every cycle and looks only a few seconds ahead.
                    </p>
                </>}
                ko={<>
                    <p>
                        global plan만으로는 부족한 이유가 세 가지 있다:
                    </p>
                    <ul>
                        <li><strong>지도는 현재와 다를 수 있다.</strong> 사람이 지나가고, 문이 닫히고, 가구가
                            옮겨진다. 경로를 계산한 뒤에 환경이 바뀔 수 있다.</li>
                        <li><strong>로봇은 점이 아니다.</strong> 실제 플랫폼에는 속도·가속 한계가
                            있고, nonholonomic 제약이 있는 경우도 많다. differential-drive 로봇은 옆으로
                            움직여 경로에 올라설 수 없다.</li>
                        <li><strong>시간.</strong> 제어는 10–100 Hz로 돈다. 계획 대부분이 아직 유효한데 그
                            주기로 global replanning을 하는 것은 낭비다.</li>
                    </ul>
                    <p>
                        그래서 역할을 둘로 나눈다. global planner는 가끔 실행되어 멀리까지 계획하고, local
                        planner는 매 주기 실행되어 몇 초 앞까지만 계획한다.
                    </p>
                </>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    Each control cycle starts from the current state (pose and velocity), the latest
                    sensor view of nearby obstacles, and a reference path. The planner chooses a
                    command <InlineMath math="(v, \omega)"/> that (1) makes progress along the path,
                    (2) avoids collision over a short horizon, and (3) respects the platform's
                    kinematic and dynamic limits. The answer has to be ready within the control period,
                    so a good command in time is worth more than an optimal one that arrives late.
                </p>}
                ko={<p>
                    매 제어 주기의 입력은 현재 상태(자세, 속도), 최신 센서로 본 주변 장애물, 참조 경로다.
                    planner는 여기서 명령 <InlineMath math="(v, \omega)"/>을 고른다. 이 명령은 (1) 경로를 따라
                    전진하고, (2) 짧은 horizon 안에서 충돌을 피하고, (3) 플랫폼의 kinematics·dynamics 한계를 지켜야
                    한다. 답은 제어 주기 안에 나와야 한다. 그래서 늦게 나오는 최적해보다 제때 나오는 충분히
                    좋은 명령이 낫다.
                </p>}
            />

            <h3>{t("The control loop", "제어 루프")}</h3>
            <T
                en={<>
                    <p>
                        With a control period <InlineMath math="\Delta t"/>, one cycle consists of the same
                        steps for every planner on this site:
                    </p>
                    <ol>
                        <li>Read the pose estimate, the measured velocity and the current obstacles.</li>
                        <li>Find the part of the reference path ahead of the robot.</li>
                        <li>Compute a command <InlineMath math="(v, \omega)"/>, using a prediction over a
                        horizon if the method has one.</li>
                        <li>Send the command. The robot holds it until the next cycle, and the loop starts
                        again with new measurements.</li>
                    </ol>
                    <p>
                        Only the first command of a prediction is executed. The rest is discarded and
                        computed again, so an error in the motion model or an obstacle that moved is
                        corrected after one period. This makes the planner a feedback law and not the
                        playback of a stored trajectory. The motion between two cycles follows the unicycle
                        model
                    </p>
                </>}
                ko={<>
                    <p>
                        제어 주기를 <InlineMath math="\Delta t"/>라 하면, 이 사이트의 모든 planner에서 한 주기는 같은 단계로 이루어진다.
                    </p>
                    <ol>
                        <li>자세 추정값, 측정한 속도, 현재 장애물을 읽는다.</li>
                        <li>참조 경로에서 로봇 앞쪽 부분을 찾는다.</li>
                        <li>명령 <InlineMath math="(v, \omega)"/>를 계산한다. horizon이 있는 방법은 그 구간의 예측을 이용한다.</li>
                        <li>명령을 보낸다. 로봇은 다음 주기까지 이 명령을 유지하고, 새 측정값으로 루프를 다시 시작한다.</li>
                    </ol>
                    <p>
                        예측한 명령 중 첫 번째만 실행한다. 나머지는 버리고 다시 계산하므로, 모션 모델의 오차나 장애물의 이동이 한 주기 뒤에 보정된다. 따라서
                        planner는 저장한 trajectory를 재생하는 것이 아니라 feedback 제어로 동작한다. 두 주기 사이의 움직임은 unicycle 모델을
                        따른다.
                    </p>
                </>}
            />
            <BlockMath math="\dot x = v\cos\theta, \qquad \dot y = v\sin\theta, \qquad \dot\theta = \omega, \qquad |v - v_c| \le a_v\,\Delta t, \quad |\omega - \omega_c| \le a_\omega\,\Delta t"/>
            <Terms items={[
                ["x,\\ y,\\ \\theta", t("robot position and heading", "로봇의 위치와 heading")],
                ["v,\\ \\omega", t("commanded translational and angular velocity", "명령한 translational velocity와 angular velocity")],
                ["v_c,\\ \\omega_c", t("velocities at the start of the cycle", "주기를 시작할 때의 속도")],
                ["a_v,\\ a_\\omega", t("translational and angular acceleration limits", "translational, angular 가속 한계")],
                ["\\Delta t", t("control period, 0.1 s in this repository", "제어 주기. 이 저장소에서는 0.1초다")],
            ]}/>
            <T
                en={<p>
                    The first two equations contain no sideways velocity, which is the nonholonomic
                    constraint mentioned above. The two inequalities say that a new command cannot be far
                    from the present velocity. The period also sets the reaction distance. At 0.77 m/s the
                    robot covers 0.077 m before a new observation can change its command. Braking at 1.92
                    m/s² then takes <InlineMath math="0.77^2 / (2 \cdot 1.92) = 0.154"/> m, so the robot
                    needs 0.231 m to stop. With a delay of 0.5 s in place of 0.1 s the distance would be
                    0.539 m, which is why a late answer is worse than an imperfect one.
                </p>}
                ko={<p>
                    앞의 두 식에는 옆 방향 속도가 없다. 위에서 말한 nonholonomic 제약이 이것이다. 두 부등식은 새 명령이 현재 속도에서 멀리 떨어질 수 없다는
                    뜻이다. 제어 주기는 반응 거리도 정한다. 0.77 m/s로 움직이는 로봇은 새 관측이 명령에 반영되기 전에 0.077 m를 간다. 그 뒤 1.92 m/s²로
                    제동하면 <InlineMath math="0.77^2 / (2 \cdot 1.92) = 0.154"/> m가 더 필요하므로 정지까지 0.231 m를 간다.
                    지연이 0.1초가 아니라 0.5초라면 이 거리는 0.539 m가 된다. 늦은 답이 완벽하지 않은 답보다 나쁜 이유가 여기에 있다.
                </p>}
            />

            <ArcCandidates/>

            <h2>{t("Families of Local Planners", "Local planner의 계열")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Sampling in command space</strong>: enumerate feasible commands,
                            forward-simulate each for a short horizon, score the trajectories
                            (progress, clearance, speed), and pick the best. DWA is the standard
                            example.
                        </li>
                        <li>
                            <strong>Geometric path tracking</strong>: assume the path is good and
                            chase a point on it. Pure Pursuit steers toward a lookahead point along a
                            single arc. This is simple and fast, but it does not see obstacles, so it is
                            used together with a layer that does.
                        </li>
                        <li>
                            <strong>Steering from a polar histogram</strong>: VFH builds a
                            polar obstacle density around the robot and steers into one of the candidate valleys.
                        </li>
                        <li>
                            <strong>Selection in velocity space</strong>: VO, RVO, and ORCA mark the
                            velocities that lead to a collision with a moving obstacle within a time horizon
                            and choose a velocity outside that set.
                        </li>
                        <li>
                            <strong>Optimization over trajectories</strong>: write progress,
                            clearance, and dynamics as costs or constraints and solve every cycle. MPC
                            solves a receding-horizon optimal control problem, and TEB deforms an elastic
                            band of poses in time. These methods can express the most requirements and
                            also cost the most computation.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>명령 공간 sampling</strong>: 실행 가능한 명령을 나열하고 각각을 짧은
                            horizon 동안 시뮬레이션한다. 그 trajectory를 전진 정도, clearance, 속도로 채점해 가장
                            좋은 것을 고른다. 대표적인 예가 DWA다.
                        </li>
                        <li>
                            <strong>기하학적 경로 추종</strong>: 경로가 괜찮다고 가정하고 그 위의 점을
                            쫓는다. Pure Pursuit은 lookahead 점을 향해 arc 하나로 조향한다. 단순하고
                            빠르지만 장애물을 보지 못하므로, 장애물을 보는 다른 계층과 함께 쓴다.
                        </li>
                        <li>
                            <strong>polar histogram 기반 조향</strong>: VFH는 로봇 주변의 장애물 밀도를
                            극좌표로 만들고 후보 valley 중 하나로 조향한다.
                        </li>
                        <li>
                            <strong>속도 공간에서의 선택</strong>: VO, RVO, ORCA는 움직이는 장애물과 정해진 시간 안에 충돌하게 되는 속도를
                            표시하고, 그 집합 밖의 속도를 고른다.
                        </li>
                        <li>
                            <strong>trajectory 최적화</strong>: 전진·clearance·dynamics를 비용이나 제약으로 나타내고
                            매 주기 푼다. MPC는 receding-horizon 최적 제어 문제를 풀고, TEB는 시간 간격까지
                            포함한 elastic band를 변형한다. 여러 요구를 함께 다룰 수 있지만 계산량이 가장
                            많다.
                        </li>
                    </ul>
                </>}
            />
            <h3>{t("Trackers and optimizers compared", "Tracker와 optimizer의 비교")}</h3>
            <T
                en={<p>
                    The amount of work follows from what each method predicts. The numbers are the defaults
                    of this repository.
                </p>}
                ko={<p>
                    계산량은 각 방법이 무엇을 예측하는지에 따라 정해진다. 숫자는 이 저장소의 기본값이다.
                </p>}
            />
            <table>
                <thead>
                <tr><th>{t("Method", "방법")}</th><th>{t("Unknown", "구하는 값")}</th><th>{t("Prediction", "예측")}</th><th>{t("Work per cycle", "한 주기의 계산")}</th><th>{t("Obstacles", "장애물")}</th><th>{t("Typical failure", "대표적인 실패")}</th></tr>
                </thead>
                <tbody>
                <tr><td>Pure Pursuit</td><td>{t("one curvature", "곡률 하나")}</td><td>{t("none", "없음")}</td><td>{t("one closed formula", "닫힌 식 하나")}</td><td>{t("ignored", "보지 않음")}</td><td>{t("cuts corners when the lookahead is long, oscillates when it is short", "lookahead가 길면 모서리를 가로지르고 짧으면 진동한다")}</td></tr>
                <tr><td>DWA</td><td>{t("one (v, ω), held constant", "일정하게 유지하는 (v, ω) 하나")}</td><td>1.66 s</td><td>{t("5 × 9 = 45 arcs, 12 poses each", "5 × 9 = 45개 arc, 각각 자세 12개")}</td><td>{t("collision test and clearance score", "충돌 검사와 clearance 점수")}</td><td>{t("cannot represent a turn followed by a counter-turn, stops in dead ends", "한 번 돌고 반대로 도는 움직임을 나타내지 못하고, 막다른 곳에서 멈춘다")}</td></tr>
                <tr><td>TEB</td><td>{t("poses and time intervals", "자세들과 시간 간격")}</td><td>{t("4 m of the path", "경로 4 m")}</td><td>{t("40 gradient iterations", "gradient 반복 40번")}</td><td>{t("penalty", "penalty")}</td><td>{t("local minimum on the wrong side of an obstacle", "장애물의 반대쪽을 지나는 local minimum")}</td></tr>
                <tr><td>MPC</td><td>{t("20 commands", "명령 20개")}</td><td>2 s</td><td>{t("10 gradient iterations", "gradient 반복 10번")}</td><td>{t("penalty", "penalty")}</td><td>{t("local minimum, depends on the initial guess", "local minimum. 초기값에 의존한다")}</td></tr>
                <tr><td>MPPI</td><td>{t("20 commands", "명령 20개")}</td><td>2 s</td><td>{t("200 rollouts of 20 steps", "20단계 rollout 200개")}</td><td>{t("penalty", "penalty")}</td><td>{t("no useful rollout among the samples", "sample 중에 쓸 만한 rollout이 없다")}</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        A tracker answers how to stay on a path. An optimizer answers which short trajectory
                        is best, and following the path is one term of its cost. If the global path is
                        replanned often and stays clear of obstacles, a tracker is sufficient and its
                        behavior is easy to predict. If obstacles appear between two global plans, the
                        planner itself has to leave the path. Regulated Pure Pursuit lies between the two.
                        It checks its arc for collision and slows down near obstacles, but it does not steer
                        around them.
                    </p>
                    <p>
                        No method in the table replaces the global planner. All of them look a few seconds
                        ahead at most, and a detour out of a U-shaped obstacle first increases the distance
                        to the goal for longer than that. A robot stuck in this way needs a new global path.
                        The simulator in this repository ends such a run as a failure: with the default
                        settings, moving less than 0.05 m in 20 cycles counts as a stall.
                    </p>
                </>}
                ko={<>
                    <p>
                        tracker는 경로 위에 머무는 방법을 계산한다. optimizer는 어떤 짧은 trajectory가 가장 좋은지를 계산하고, 경로 추종은 비용의 한
                        항이다. global path가 자주 갱신되고 장애물에서 떨어져 있다면 tracker로 충분하고, 동작을 예상하기도 쉽다. 두 global plan
                        사이에 장애물이 나타난다면 planner가 스스로 경로를 벗어날 수 있어야 한다. Regulated Pure Pursuit은 그 중간이다. 자신의
                        arc에 충돌이 있는지 검사하고 장애물 근처에서 속도를 줄이지만, 장애물을 돌아가지는 않는다.
                    </p>
                    <p>
                        표의 어떤 방법도 global planner를 대신하지 못한다. 모두 길어야 몇 초 앞을 본다. U자 장애물에서 나오려면 그보다 오래 목표에서 멀어져야
                        한다. 이렇게 갇힌 로봇에게는 새 global path가 필요하다. 이 저장소의 시뮬레이터는 이런 실행을 실패로 끝낸다. 기본 설정에서는 20주기 동안
                        0.05 m보다 적게 움직이면 stall로 판정한다.
                    </p>
                </>}
            />

            <h2>{t("Geometry of DWA and Pure Pursuit", "DWA와 Pure Pursuit의 기하")}</h2>
            <T
                en={<p>
                    The arc fan above is drawn in the <em>workspace</em>: it shows paths the robot could
                    trace on the floor. DWA chooses in <em>command</em> space, the plane of
                    velocities <InlineMath math="(v, \omega)"/>. It does not consider every velocity. In
                    one control cycle the robot can only reach a small box around its current velocity,
                    bounded by the acceleration limits. That box is
                    the <strong>dynamic window</strong>, and restricting the search to it keeps DWA fast
                    enough for real time.
                </p>}
                ko={<p>
                    위의 부채꼴 arc들은 <em>작업 공간</em>, 곧 로봇이 바닥에 그릴 수 있는 경로를 나타낸다.
                    DWA는 속도 <InlineMath math="(v, \omega)"/>의 평면인 <em>명령 공간</em>에서 고른다. 이때
                    모든 속도를 보지는 않는다. 한 제어 주기에 도달할 수 있는 속도는 현재 속도 주변의 작은
                    상자뿐이고, 그 크기는 가속 한계가 정한다. 이 상자가 <strong>dynamic window</strong>다. 탐색을
                    이 안으로 줄여서 DWA를 실시간으로 돌릴 수 있다.
                </p>}
            />
            <BlockMath math="V_d = \{\,(v,\omega) : v \in [v_c - a_v\Delta t,\; v_c + a_v\Delta t],\;\; \omega \in [\omega_c - a_\omega\Delta t,\; \omega_c + a_\omega\Delta t]\,\}"/>
            <Terms items={[
                ["V_d", t("the dynamic window: velocities reachable within one cycle",
                    "dynamic window, 한 주기에 도달 가능한 속도 집합")],
                ["v,\\ \\omega", t("a candidate translational / angular velocity",
                    "후보 translational velocity / angular velocity")],
                ["v_c,\\ \\omega_c", t("the robot's current translational / angular velocity",
                    "로봇의 현재 translational velocity / angular velocity")],
                ["a_v,\\ a_\\omega", t("translational / angular acceleration limits",
                    "translational / angular 가속 한계")],
                ["\\Delta t", t("one control cycle", "한 제어 주기")],
            ]}/>
            <T
                en={<p>
                    With <InlineMath math="v_c = 0.5"/> m/s, <InlineMath math="\omega_c = 0"/>, <InlineMath math="a_v = 1.92"/> m/s², <InlineMath math="a_\omega = 6.98"/> rad/s²
                    and <InlineMath math="\Delta t = 0.1"/> s, the window
                    is <InlineMath math="v \in [0.308, 0.692]"/> and <InlineMath math="\omega \in [-0.698, 0.698]"/>.
                    Inside the window, a velocity is <strong>admissible</strong> if the robot can stop
                    before the nearest obstacle on its arc. Braking from <InlineMath math="v"/> at the
                    constant rate <InlineMath math="a_v"/> takes the
                    distance <InlineMath math="v^2/(2a_v)"/>, and requiring this to be at most the free
                    distance gives
                </p>}
                ko={<p>
                    <InlineMath math="v_c = 0.5"/> m/s, <InlineMath math="\omega_c = 0"/>, <InlineMath math="a_v = 1.92"/> m/s², <InlineMath math="a_\omega = 6.98"/> rad/s², <InlineMath math="\Delta t = 0.1"/> s이면
                    window는 <InlineMath math="v \in [0.308, 0.692]"/>, <InlineMath math="\omega \in [-0.698, 0.698]"/>이다.
                    window 안에서 자신의 arc 위 가장 가까운 장애물 앞에서 멈출 수 있는 속도를 <strong>admissible</strong>하다고 한다.
                    속도 <InlineMath math="v"/>에서 일정한 <InlineMath math="a_v"/>로
                    제동하면 <InlineMath math="v^2/(2a_v)"/>만큼 간다. 이 거리가 비어 있는 거리를 넘지 않아야 하므로 다음을 얻는다.
                </p>}
            />
            <BlockMath math="v \le \sqrt{2\, a_v\, \mathrm{dist}(v, \omega)}"/>
            <Terms items={[
                ["\\mathrm{dist}(v, \\omega)", <T en={<><strong>new term</strong>: distance along the arc of (v, ω) to the closest obstacle</>} ko={<><strong>새로 추가된 항</strong>: (v, ω)의 arc를 따라 가장 가까운 장애물까지의 거리</>}/>],
                ["v,\\ \\omega", t("candidate velocity", "후보 속도")],
                ["a_v", t("translational deceleration limit, equal to the acceleration limit here", "translational 감속 한계. 여기서는 가속 한계와 같다")],
            ]}/>
            <T
                en={<p>
                    A free distance of 0.05 m allows at most 0.438 m/s, 0.1 m allows 0.620 m/s and 0.3 m
                    allows 1.073 m/s. For the window above, an obstacle at 0.05 m therefore removes all
                    candidates faster than 0.438 m/s, while one at 0.3 m removes none. If the obstacle is so
                    close that even the lowest speed in the window is too fast, no candidate is left and the
                    robot has to brake. The code in this repository uses the smallest clearance along the
                    simulated arc in place of the distance along the arc. The DWA page treats the same bound
                    for <InlineMath math="\omega"/> and the scoring of the remaining candidates.
                </p>}
                ko={<p>
                    비어 있는 거리가 0.05 m이면 최대 0.438 m/s, 0.1 m이면 0.620 m/s, 0.3 m이면 1.073 m/s까지 허용된다. 따라서 위의
                    window에서 0.05 m 앞의 장애물은 0.438 m/s보다 빠른 후보를 모두 제외하고, 0.3 m 앞의 장애물은 아무것도 제외하지 않는다. 장애물이 너무
                    가까워 window의 최저 속도조차 허용되지 않으면 후보가 남지 않고 로봇은 제동해야 한다. 이 저장소의 코드는 arc를 따라 잰 거리 대신 시뮬레이션한
                    arc 위의 최소 clearance를 쓴다. <InlineMath math="\omega"/>에 대한 같은 조건과 남은 후보의 채점은 DWA 페이지에서
                    다룬다.
                </p>}
            />
            <LocalVelocityWindow/>

            <T
                en={<p>
                    Pure Pursuit does not search. It assumes the reference path is good and only decides
                    how to steer toward it. Draw a circle of radius <InlineMath math="L_a"/> around the
                    robot and take the point where it crosses the path. The robot follows the one arc that
                    is tangent to its heading and passes through that point, so the output is a single
                    curvature. Put the robot at the origin with its heading along the x-axis. The center of
                    such a circle is <InlineMath math="(0, R)"/>, so its points
                    satisfy <InlineMath math="x^2 + (y-R)^2 = R^2"/>, that
                    is <InlineMath math="x^2 + y^2 = 2Ry"/>. At the lookahead point the left side
                    is <InlineMath math="L_a^2"/> and <InlineMath math="y = L_a \sin\alpha"/>,
                    hence <InlineMath math="R = L_a/(2\sin\alpha)"/>.
                </p>}
                ko={<p>
                    Pure Pursuit은 탐색을 하지 않는다. 참조 경로가 좋다고 가정하고, 그쪽으로 어떻게 조향할지만
                    정한다. 로봇을 중심으로 반경 <InlineMath math="L_a"/>의 원을 그려 경로와 만나는 점을 잡는다.
                    현재 heading에 접하면서 그 점을 지나는 arc는 하나뿐이고, 로봇은 그 arc를 따라간다. 따라서
                    출력은 곡률 하나로 정해진다. 로봇을 원점에 두고 heading을 x축으로 잡으면 이런 원의 중심은 <InlineMath math="(0, R)"/>이고 원의
                    식은 <InlineMath math="x^2 + (y-R)^2 = R^2"/>, 곧 <InlineMath math="x^2 + y^2 = 2Ry"/>다.
                    lookahead 점에서
                    좌변은 <InlineMath math="L_a^2"/>이고 <InlineMath math="y = L_a \sin\alpha"/>이므로 <InlineMath math="R = L_a/(2\sin\alpha)"/>다.
                </p>}
            />
            <BlockMath math="\kappa = \frac{2\,\sin\alpha}{L_a}, \qquad R = \frac{1}{\kappa}"/>
            <Terms items={[
                ["\\kappa", t("curvature of the arc the robot follows",
                    "로봇이 따라가는 arc의 곡률")],
                ["R", t("radius of that arc (= 1/κ)", "그 arc의 반경 (= 1/κ)")],
                ["L_a", t("lookahead distance, the radius of the lookahead circle",
                    "lookahead 거리, lookahead 원의 반경")],
                ["\\alpha", t("angle between the robot's heading and the lookahead point",
                    "로봇의 진행 방향과 lookahead 점 사이 각")],
            ]}/>
            <T
                en={<p>
                    For a lookahead point
                    at <InlineMath math="(0.24, 0.18)"/> m, <InlineMath math="L_a = 0.3"/> m
                    and <InlineMath math="\sin\alpha = 0.6"/>, so <InlineMath math="\kappa = 4"/> 1/m
                    and <InlineMath math="R = 0.25"/> m. At 0.8 m/s this arc
                    needs <InlineMath math="\omega = v\kappa = 3.2"/> rad/s, above the limit of 1.5 rad/s.
                    Limiting <InlineMath math="\omega"/> alone would change the radius
                    to <InlineMath math="0.8/1.5 = 0.53"/> m, and the robot would miss the point. The code
                    lowers the speed as well, to <InlineMath math="1.5/4 = 0.375"/> m/s, which keeps the
                    curvature.
                </p>}
                ko={<p>
                    lookahead
                    점이 <InlineMath math="(0.24, 0.18)"/> m이면 <InlineMath math="L_a = 0.3"/> m, <InlineMath math="\sin\alpha = 0.6"/>이므로 <InlineMath math="\kappa = 4"/> 1/m, <InlineMath math="R = 0.25"/> m다.
                    0.8 m/s로 이 arc를 돌려면 <InlineMath math="\omega = v\kappa = 3.2"/> rad/s가 필요한데 한계는 1.5
                    rad/s다. <InlineMath math="\omega"/>만 제한하면 반경이 <InlineMath math="0.8/1.5 = 0.53"/> m로 바뀌어
                    로봇이 그 점을 지나지 못한다. 저장소의 코드는 속도도 <InlineMath math="1.5/4 = 0.375"/> m/s로 낮추어 곡률을 유지한다.
                </p>}
            />
            <LocalPursuitGeometry/>

            <h2>{t("What Comes Next", "다음")}</h2>
            <T
                en={<p>
                    The pages that follow cover five groups. The reactive planners
                    are <strong>Potential Fields</strong>, <strong>VFH</strong>, and <strong>DWA</strong>.{" "}
                    <strong>VO</strong>, <strong>RVO</strong>, and <strong>ORCA</strong> avoid moving
                    obstacles in velocity space. The path
                    trackers are <strong>Pure Pursuit</strong>, <strong>Stanley</strong>,
                    and <strong>Regulated Pure Pursuit</strong>. <strong>Elastic Bands</strong>{" "}
                    and <strong>Timed Elastic Band</strong> deform a band, and <strong>MPC</strong>{" "}
                    and <strong>MPPI</strong> optimize a control sequence. Coordinating several robots is
                    outside the scope of this site and is covered in the sibling MRMP study.
                </p>}
                ko={<p>
                    이어지는 페이지는 다섯 묶음이다. reactive planner로 <strong>Potential Fields</strong>,{" "}
                    <strong>VFH</strong>, <strong>DWA</strong>를 다룬다. <strong>VO</strong>,{" "}
                    <strong>RVO</strong>, <strong>ORCA</strong>는 움직이는 장애물을 속도 공간에서 피한다. 경로
                    추종에는 <strong>Pure Pursuit</strong>, <strong>Stanley</strong>,{" "}
                    <strong>Regulated Pure Pursuit</strong>이 있다. <strong>Elastic Bands</strong>와{" "}
                    <strong>Timed Elastic Band</strong>는 band를 변형하고, <strong>MPC</strong>와{" "}
                    <strong>MPPI</strong>는 control sequence를 최적화한다. 여러 로봇의 조율은 이 사이트의 범위가 아니며,
                    자매 저장소 MRMP에서 다룬다.
                </p>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    D. Fox, W. Burgard, S. Thrun,{" "}
                    <a href="https://doi.org/10.1109/100.580977" target="_blank" rel="noopener noreferrer">
                        <em>The Dynamic Window Approach to Collision Avoidance</em>
                    </a>, IEEE Robotics &amp; Automation Magazine, vol. 4, no. 1, pp. 23–33, 1997.
                </li>
                <li>
                    R. C. Coulter,{" "}
                    <a href="https://www.ri.cmu.edu/pub_files/pub3/coulter_r_craig_1992_1/coulter_r_craig_1992_1.pdf"
                       target="_blank" rel="noopener noreferrer">
                        <em>Implementation of the Pure Pursuit Path Tracking Algorithm</em>
                    </a>, Carnegie Mellon University Robotics Institute, Technical Report CMU-RI-TR-92-01,
                    1992.
                </li>
                <li>
                    S. Quinlan, O. Khatib,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.1993.291936" target="_blank" rel="noopener noreferrer">
                        <em>Elastic Bands: Connecting Path Planning and Control</em>
                    </a>, Proceedings of IEEE International Conference on Robotics and Automation (ICRA),
                    1993, pp. 802–807.
                </li>
                <li>
                    D. Q. Mayne, J. B. Rawlings, C. V. Rao, P. O. M. Scokaert,{" "}
                    <a href="https://doi.org/10.1016/S0005-1098(99)00214-9" target="_blank" rel="noopener noreferrer">
                        <em>Constrained model predictive control: Stability and optimality</em>
                    </a>, Automatica, vol. 36, no. 6, pp. 789–814, 2000.
                </li>
            </ol>
        </>
    )
}

export default LocalPlanning
