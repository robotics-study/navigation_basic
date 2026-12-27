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

            <ArcCandidates/>

            <h2>{t("Families of Local Planners", "Local planner의 계열")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Sampling in command space</strong> — enumerate feasible commands,
                            forward-simulate each for a short horizon, score the trajectories
                            (progress, clearance, speed), and pick the best. DWA is the standard
                            example.
                        </li>
                        <li>
                            <strong>Geometric path tracking</strong> — assume the path is good and
                            chase a point on it. Pure Pursuit steers toward a lookahead point along a
                            single arc. This is simple and fast, but it does not see obstacles, so it is
                            used together with a layer that does.
                        </li>
                        <li>
                            <strong>Steering from a polar histogram</strong> — VFH builds a
                            polar obstacle density around the robot and steers into one of the candidate valleys.
                        </li>
                        <li>
                            <strong>Optimization over trajectories</strong> — write progress,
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
                            극좌표로 만들고 가장 좋은 열린 sector를 고른다.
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
            <LocalVelocityWindow/>

            <T
                en={<p>
                    Pure Pursuit does not search. It assumes the reference path is good and only decides
                    how to steer toward it. Draw a circle of radius <InlineMath math="L_a"/> around the
                    robot and take the point where it crosses the path. The robot follows the one arc that
                    is tangent to its heading and passes through that point, so the output is a single
                    curvature.
                </p>}
                ko={<p>
                    Pure Pursuit은 탐색을 하지 않는다. 참조 경로가 좋다고 가정하고, 그쪽으로 어떻게 조향할지만
                    정한다. 로봇을 중심으로 반경 <InlineMath math="L_a"/>의 원을 그려 경로와 만나는 점을 잡는다.
                    현재 heading에 접하면서 그 점을 지나는 arc는 하나뿐이고, 로봇은 그 arc를 따라간다. 따라서
                    출력은 곡률 하나로 정해진다.
                </p>}
            />
            <BlockMath math="\kappa = \frac{2\,\sin\alpha}{L_a}, \qquad R = \frac{1}{\kappa}"/>
            <Terms items={[
                ["\\kappa", t("curvature of the arc the robot follows",
                    "로봇이 따라가는 arc의 곡률")],
                ["R", t("radius of that arc (= 1/\\kappa)", "그 arc의 반경 (= 1/κ)")],
                ["L_a", t("lookahead distance, the radius of the lookahead circle",
                    "lookahead 거리, lookahead 원의 반경")],
                ["\\alpha", t("angle between the robot's heading and the lookahead point",
                    "로봇의 진행 방향과 lookahead 점 사이 각")],
            ]}/>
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
        </>
    )
}

export default LocalPlanning
