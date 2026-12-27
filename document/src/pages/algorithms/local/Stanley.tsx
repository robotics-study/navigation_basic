import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import StanleySandbox from "../../../components/panels/local/stanley/StanleySandbox";
import StanleyGeometryFigure from "../../../components/panels/local/stanley/StanleyGeometryFigure";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import stanleyPy from "../../../../../python/navigation/local_planning/tracking/stanley.py?raw";
import stanleyHpp from "../../../../../cpp/include/navigation/local_planning/tracking/stanley.hpp?raw";
import stanleyCpp from "../../../../../cpp/src/local_planning/tracking/stanley.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 유도/증명 블록. 본문 흐름은 직관 중심으로 유지하고, 형식적 전개는 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Stanley = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Pure Pursuit steers only by the direction to the lookahead point. It does not look
                    separately at the angle between the robot's heading and the path. Stanley steers on
                    both that angle and the robot's lateral offset. Gabriel Hoffmann, Sebastian Thrun and
                    colleagues developed it for Stanford's "Stanley" vehicle, which won the 2005 DARPA
                    Grand Challenge. Steering on two errors has since become a common design for path
                    trackers. It is a separate approach from Pure Pursuit's single arc, not a refinement
                    of it.
                </p>}
                ko={<p>
                    Pure Pursuit은 lookahead 점의 방향만으로 조향한다. 로봇 heading과 경로 사이의 각도는
                    따로 보지 않는다. Stanley는 그 각도와 로봇이 옆으로 벗어난 거리를 함께 보고 조향한다.
                    Gabriel Hoffmann, Sebastian Thrun을 비롯한 팀이 2005년 DARPA Grand Challenge에서
                    우승한 스탠퍼드의 차량 "Stanley"를 위해 만들었다. 두 오차를 함께 쓰는 설계는 이후 경로
                    추종에 널리 쓰였다. Pure Pursuit의 단일 arc를 다듬은 것이 아니라 별개의 접근이다.
                </p>}
            />

            <h2>{t("Heading and Crosstrack Errors", "heading 오차와 crosstrack 오차")}</h2>
            <T
                en={<>
                    <p>
                        At every control step, Stanley measures two things: the angle between the robot's
                        heading and the path tangent, and the lateral distance from the path. One steering
                        angle corrects both:
                    </p>
                    <BlockMath math="\delta = \psi + \arctan\!\left(\frac{k\,e}{v + k_{soft}}\right)"/>
                    <Terms items={[
                        ["\\delta", "commanded steering angle, the output of the law each tick"],
                        ["\\psi", <>heading error: the path tangent's bearing minus the robot's heading,
                            wrapped to <InlineMath math="(-\pi, \pi]"/></>],
                        ["e", <>crosstrack error: signed lateral distance from the path, measured at the
                            front axle. In this equation it is positive when the axle is to
                            the <em>right</em> of the path. The code and the derivation below use the
                            opposite sign, which gives the same steering angle</>],
                        ["k", "crosstrack gain, which sets how strongly lateral offset is steered out"],
                        ["k_{soft}", <>a small softening constant that keeps the arctan term finite as{" "}
                            <InlineMath math="v \to 0"/></>],
                        ["v", "current forward speed"],
                    ]}/>
                    <p>
                        The heading term <InlineMath math="\psi"/> alone would only turn the robot
                        parallel to the path, however far away it is. The crosstrack term alone would
                        steer toward the path but overshoot it, because the robot would still be pointing
                        across the path when it arrived. In the sum, the crosstrack term dominates while
                        the robot is far from the path, and the heading term takes over as it gets close
                        and lines up.
                    </p>
                </>}
                ko={<>
                    <p>
                        Stanley는 매 제어 스텝마다 두 가지를 잰다. 로봇의 heading과 경로 접선 사이의 각도,
                        그리고 경로에서 옆으로 벗어난 거리다. 조향각 하나로 둘을 함께 바로잡는다:
                    </p>
                    <BlockMath math="\delta = \psi + \arctan\!\left(\frac{k\,e}{v + k_{soft}}\right)"/>
                    <Terms items={[
                        ["\\delta", "명령 조향각. 이 법칙이 매 tick 내놓는 값"],
                        ["\\psi", <>heading 오차. 경로 접선의 방위에서 로봇 heading을 뺀 값을{" "}
                            <InlineMath math="(-\pi, \pi]"/>로 wrap</>],
                        ["e", <>crosstrack 오차. front axle에서 잰 경로까지의 부호 있는 횡방향 거리다. 이
                            식에서는 front axle이 경로 <em>오른쪽</em>에 있을 때 양수다. 아래의 코드와 유도는
                            반대 부호를 쓰지만 조향각은 같다</>],
                        ["k", "crosstrack gain. lateral offset을 얼마나 강하게 줄일지 정한다"],
                        ["k_{soft}", <><InlineMath math="v \to 0"/>에서 arctan 안의 분수가 발산하지 않게
                            하는 작은 softening 상수</>],
                        ["v", "현재 전진 속도"],
                    ]}/>
                    <p>
                        heading 항 <InlineMath math="\psi"/>만 있으면 로봇은 경로와 평행해질 뿐, 얼마나
                        떨어져 있는지는 반영되지 않는다. crosstrack 항만 있으면 경로 쪽으로 가지만, 경로에
                        닿는 순간에도 경로를 비스듬히 향하고 있어 지나쳐 버린다. 둘을 더하면 경로에서 멀 때는
                        crosstrack 항이 크게 작용하고, 가까워지며 방향이 맞춰지면 heading 항이 주로
                        작용한다.
                    </p>
                </>}
            />

            <h2>{t("From Bicycle to Unicycle", "bicycle model에서 differential drive로")}</h2>
            <T
                en={<>
                    <p>
                        Stanley was designed for a front-wheel-steered vehicle, so it outputs a steering
                        angle <InlineMath math="\delta"/>, not a turn rate. The robot in this demo is a
                        differential-drive unicycle without a steering wheel. To connect the two,
                        introduce a virtual wheelbase <InlineMath math="L"/> and treat the robot as a
                        kinematic bicycle referenced at the rear axle. The turn rate of that model is:
                    </p>
                    <BlockMath math="\omega = \frac{v \tan\delta}{L}"/>
                    <Terms items={[
                        ["\\omega", "angular velocity, the unicycle command this planner sends to the simulator"],
                        ["v", <>forward speed (after the clamp-recompute step below, if the clamp on{" "}
                            <InlineMath math="\omega"/> changed it)</>],
                        ["\\delta", "steering angle from the law above"],
                        ["L", "the virtual wheelbase, a parameter rather than a physical dimension of this robot"],
                    ]}/>
                    <p>
                        The conversion involves no approximation. A bicycle referenced at its rear axle
                        moves exactly like a unicycle whose turn rate is written through a steering angle.
                        Both errors are measured where the original paper measures them, at the front axle.
                        Here that is the point <InlineMath math="L"/> ahead of the robot's center along its
                        heading. The model covers kinematics only. It leaves out the dynamics of a real
                        steered vehicle, such as tire slip and actuator lag. The figure below shows where
                        each quantity in the steering law sits on the robot.
                    </p>
                </>}
                ko={<>
                    <p>
                        Stanley는 원래 전륜 조향 차량을 위한 법칙이라 angular velocity가 아니라 조향각{" "}
                        <InlineMath math="\delta"/>를 내놓는다. 이 데모의 로봇은 조향 바퀴가 없는 differential drive
                        unicycle이다. 둘을 잇기 위해 가상의 wheelbase <InlineMath math="L"/>을 두고, 로봇을
                        후륜축 기준 kinematic bicycle model로 취급한다. 그 모델의 angular velocity는 다음과 같다:
                    </p>
                    <BlockMath math="\omega = \frac{v \tan\delta}{L}"/>
                    <Terms items={[
                        ["\\omega", "angular velocity. 이 planner가 최종적으로 시뮬레이터에 넘기는 unicycle 명령"],
                        ["v", <>전진 속도. 아래 clamp-재계산 단계에서 <InlineMath math="\omega"/>가
                            clamp되면 그에 맞춰 다시 계산한 값</>],
                        ["\\delta", "위 조향 법칙이 내놓은 조향각"],
                        ["L", "가상 wheelbase. 이 로봇의 실제 치수가 아니라 파라미터다"],
                    ]}/>
                    <p>
                        이 변환에는 근사가 없다. 후륜축 기준 bicycle model은 angular velocity를 조향각으로 나타낸
                        unicycle 모델과 같은 운동을 한다. 두 오차는 원 논문과 같이 front axle에서 잰다. 여기서
                        front axle은 로봇 중심에서 heading 방향으로 <InlineMath math="L"/>만큼 앞선 점이다. 이
                        모델은 kinematics만 다룬다. 타이어 슬립이나 액추에이터 지연 같은 실제 조향 차량의
                        dynamics는 들어 있지 않다. 아래 그림은 조향 법칙의 각 항이 로봇의 어디에 해당하는지
                        보여준다.
                    </p>
                </>}
            />
            <StanleyGeometryFigure/>

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li><strong>Cost: <InlineMath math="O(\text{remaining path})"/> per tick, not{" "}
                            <InlineMath math="O(1)"/>.</strong> As in Pure Pursuit, the closest-segment index
                            only moves forward, so the part of the path already passed is not visited
                            again. Each tick still scans from that index to the end of the path for the
                            segment nearest the front axle, without stopping early. The cost is linear in
                            the path still ahead. The forward-only rule is there to keep tracking from
                            jumping back to an earlier part of a self-crossing path.</li>
                        <li><strong>It does not see obstacles.</strong> Like Pure Pursuit, Stanley tracks
                            the path it is given and never queries the map. If the path goes through a
                            wall, the robot drives into the wall.</li>
                        <li><strong>One gain sets the return speed.</strong> With a small{" "}
                            <InlineMath math="k"/> the crosstrack term is weak and the robot returns to the
                            path over a long distance. A larger <InlineMath math="k"/> brings it back
                            sooner. Hoffmann et al. (2007) prove global asymptotic stability of the
                            steering law for the kinematic model. The derivation below covers only the
                            simpler case after the heading has aligned (<InlineMath math="\psi"/> small),
                            where the crosstrack error decays monotonically at a rate that grows
                            with <InlineMath math="k"/>. On a real vehicle, steering lag and actuator
                            dynamics make too high a gain oscillate. The kinematic simulation here does not
                            model those effects.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>비용: tick당 <InlineMath math="O(1)"/>이 아니라{" "}
                            <InlineMath math="O(\text{남은 경로})"/>.</strong> Pure Pursuit처럼 progress
                            index는 앞으로만 움직이므로 이미 지난 구간은 다시 보지 않는다. 하지만 매 tick 그
                            index부터 경로 끝까지 훑어 front axle에 가장 가까운 구간을 찾는다. 그래서 비용은 남은
                            경로 길이에 비례한다. 앞으로만 움직이는 규칙은 자기 자신과 교차하는 경로에서
                            추종이 앞서 지나온 구간으로 되돌아가지 않게 하려는 것이다.</li>
                        <li><strong>장애물을 보지 못한다.</strong> Pure Pursuit과 같이 주어진 경로를 추종할
                            뿐 맵을 조회하지 않는다. 벽을 관통하는 경로를 주면 그대로 벽에 부딪힌다.</li>
                        <li><strong>gain 하나가 복귀 속도를 정한다.</strong> <InlineMath math="k"/>가 작으면
                            crosstrack 항이 약해 긴 거리에 걸쳐 천천히 경로로 돌아오고, 크면 더 빨리
                            돌아온다. Hoffmann et al.(2007)은 kinematics 모델에서 이 조향 법칙의
                            global asymptotic stability를 증명한다. 아래 유도는 heading이 정렬된 뒤(<InlineMath math="\psi"/>가
                            작을 때)의 더 단순한 경우만 다룬다. 이때 crosstrack 오차는 단조 감소하고, 감소율은{" "}
                            <InlineMath math="k"/>가 클수록 크다. 실제 차량에서는 조향 지연과 액추에이터
                            dynamics 때문에 gain이 너무 크면 oscillation한다. 여기서 쓰는 kinematics 시뮬레이션은 이런
                            효과를 다루지 않는다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Speed is set before steering, because the steering law divides by it. The only state
                    carried between ticks is the closest-segment index of the front axle. Everything else is
                    recomputed every tick.
                </p>}
                ko={<p>
                    조향 법칙이 속도로 나누므로 조향보다 속도를 먼저 정한다. tick 사이에 유지되는 상태는
                    front axle 기준 closest-segment index 하나뿐이고, 나머지는 매 tick 다시 계산한다.
                </p>}
            />
            <Pseudocode code={`v ← v_max * min(1, remaining_to_goal / slow_radius)              # 1
front ← (x + L cos(theta), y + L sin(theta))                       # 2
i ← advance_forward(path, i, front)                                 # 3
psi ← wrap(theta_path(i) - theta)                                    # 4
foot ← closest_point_on_segment(front, path[i], path[i+1])          # 5
e ← cross(tangent(i), front - foot)                                  # 6
delta ← psi - atan(k_gain * e / (k_soft + v))                        # 7
delta ← clamp(delta, -delta_max, delta_max)                          # 8
omega ← clamp(v * tan(delta) / L, -omega_max, omega_max)             # 9
if omega was clamped:                                                 # 10
    v ← omega * L / tan(delta)
return (v, omega)                                                     # 11`}/>
            <T
                en={<ol>
                    <li>Reduce the forward speed linearly within a given radius of the goal, as Pure
                        Pursuit does. This comes first because step 7 divides by the speed.</li>
                    <li>Find the front axle, a distance <InlineMath math="L"/> ahead of the robot along
                        its heading. Every error below is measured from this point rather than
                        from <InlineMath math="(x, y)"/>.</li>
                    <li>Update the closest-segment index to the path segment nearest the front axle, scanning
                        forward from its last value. As in Pure Pursuit, this keeps tracking from jumping
                        back on a self-crossing path.</li>
                    <li>Measure the heading error between the tangent of that segment and the robot's
                        current heading.</li>
                    <li>Project the front axle onto the segment to get the foot point, the closest point
                        on the path.</li>
                    <li>The crosstrack error is the signed perpendicular distance between the front axle
                        and the foot point. It is positive when the axle is to the left of the path.</li>
                    <li>Combine both errors into one steering angle. <InlineMath math="k_{soft}"/> keeps
                        the fraction inside the arctan finite as <InlineMath math="v \to 0"/>.</li>
                    <li>Clamp the steering angle to the range of the (virtual) front wheel.</li>
                    <li>Convert it to a turn rate through the bicycle–unicycle equivalence and clamp that
                        to the robot's angular speed limit.</li>
                    <li>If the second clamp changed <InlineMath math="\omega"/>, recompute{" "}
                        <InlineMath math="v"/> from the clamped <InlineMath math="\omega"/> and the{" "}
                        <em>already clamped</em> <InlineMath math="\delta"/>. This is the same step as in
                        Pure Pursuit. Without it, the robot traces a gentler arc
                        than <InlineMath math="\delta"/> asks for.</li>
                    <li>Return the command for the closed-loop simulator to integrate.</li>
                </ol>}
                ko={<ol>
                    <li>Pure Pursuit처럼 goal에서 일정 반경 안에 들어오면 전진 속도를 선형으로 줄인다. 7번
                        단계가 이 값으로 나누므로 먼저 정한다.</li>
                    <li>로봇 pose에서 heading 방향으로 <InlineMath math="L"/>만큼 앞선 front axle 지점을
                        구한다. 아래의 오차는 모두 <InlineMath math="(x, y)"/>가 아니라 이 점에서 잰다.</li>
                    <li>closest-segment index를 마지막 값부터 앞으로만 훑어, front axle에 가장 가까운 경로 구간으로
                        갱신한다. Pure Pursuit에서와 같이, 자기 자신과 교차하는 경로에서 추종이 되돌아가지
                        않게 하는 규칙이다.</li>
                    <li>그 구간의 접선과 현재 heading 사이의 오차를 잰다.</li>
                    <li>front axle을 그 구간에 정사영해 foot point, 즉 경로 위 최근접점을 구한다.</li>
                    <li>crosstrack 오차는 front axle과 foot point 사이의 부호 있는 수직 거리다. front axle이 경로
                        왼쪽에 있을 때 양수다.</li>
                    <li>두 오차를 조향각 하나로 합친다. <InlineMath math="k_{soft}"/>는{" "}
                        <InlineMath math="v \to 0"/>에서도 arctan 안의 분수를 유한하게 유지한다.</li>
                    <li>조향각을 (가상의) 전륜이 낼 수 있는 범위로 clamp한다.</li>
                    <li>bicycle-unicycle 등가 관계로 angular velocity로 바꾸고, 로봇의 angular velocity 한계로 다시
                        clamp한다.</li>
                    <li>두 번째 clamp로 <InlineMath math="\omega"/>가 바뀌었다면, clamp된{" "}
                        <InlineMath math="\omega"/>와 <em>이미 clamp된</em>{" "}
                        <InlineMath math="\delta"/>로 <InlineMath math="v"/>를 다시 계산한다. Pure
                        Pursuit과 같은 단계다. 건너뛰면 로봇이 <InlineMath math="\delta"/>가 요구한 것보다
                        완만한 arc를 그린다.</li>
                    <li>명령을 반환하고, closed loop 시뮬레이터가 이를 적분한다.</li>
                </ol>}
            />

            <h2>{t("Why the Crosstrack Error Converges", "Crosstrack 오차의 수렴 증명")}</h2>
            <Proof title={t(
                "Derivation (local exponential convergence of e)",
                "유도 (e의 local exponential convergence)",
            )}>
                <T
                    en={<>
                        <p>
                            <strong>Assumption.</strong> The heading term has already driven{" "}
                            <InlineMath math="\psi \to 0"/>, so the robot body is aligned with the path
                            tangent. The commanded steering angle then comes from the crosstrack term
                            alone:
                        </p>
                        <BlockMath math="\delta = \psi - \arctan\!\left(\frac{k e}{k_{soft} + v}\right) \;\xrightarrow{\ \psi \to 0\ }\; \delta = -\arctan\!\left(\frac{k e}{k_{soft} + v}\right)"/>
                        <Terms items={[
                            ["\\delta", "steering angle, in the sign convention of the code (e positive to the left)"],
                            ["\\psi", "heading error, assumed to be zero already"],
                            ["e", "crosstrack error (front-axle, left-positive)"],
                            ["k,\\ k_{soft},\\ v", "gain, softening constant, and speed, as defined above"],
                        ]}/>
                        <p>
                            The front axle moves in the direction its wheel points. Following Hoffmann et
                            al., let <InlineMath math="v"/> be the speed of the front wheel. The rate of
                            change of <InlineMath math="e"/> is the velocity component perpendicular to the
                            path, which is <InlineMath math="v"/> times the sine of the angle between the
                            wheel and the path. With the heading aligned (<InlineMath math="\psi \approx 0"/>),
                            that angle is the steering angle <InlineMath math="\delta"/>:
                        </p>
                        <BlockMath math="\dot e = v \sin\delta = -v \sin\!\left(\arctan\!\left(\frac{k e}{k_{soft} + v}\right)\right)"/>
                        <Terms items={[
                            ["\\dot e", "rate of change of the crosstrack error"],
                            ["v,\\ \\delta", "front-wheel speed and steering angle"],
                            ["k,\\ k_{soft},\\ e", "as above"],
                        ]}/>
                        <p>
                            If <InlineMath math="v"/> is measured at the rear axle instead, the front wheel
                            moves at <InlineMath math="v/\cos\delta"/>. The sign of{" "}
                            <InlineMath math="\dot e"/> and the linearization below stay the same.
                            Since <InlineMath math="\sin(\arctan z) = z/\sqrt{1+z^2}"/> has the sign
                            of <InlineMath math="z"/>, <InlineMath math="\dot e"/> always has the sign
                            opposite to <InlineMath math="e"/>:
                        </p>
                        <BlockMath math="\operatorname{sign}(\dot e) = -\operatorname{sign}(e) \quad\Longrightarrow\quad \frac{d}{dt}|e| \le 0 \ \text{ for all } e"/>
                        <Terms items={[
                            ["\\operatorname{sign}(\\cdot)", "sign function"],
                            ["|e|", "magnitude of the crosstrack error"],
                        ]}/>
                        <p>
                            So <InlineMath math="|e|"/> never increases. Near <InlineMath math="e = 0"/>{" "}
                            the argument <InlineMath math="z"/> is small
                            and <InlineMath math="\sin(\arctan z) \approx z"/>, so the dynamics linearize to
                            a first-order decay:
                        </p>
                        <BlockMath math="\dot e \approx -\frac{vk}{k_{soft}+v}\, e \quad\Longrightarrow\quad e(t) \approx e(0)\, \exp\!\left(-\frac{vk}{k_{soft}+v}\, t\right)"/>
                        <Terms items={[
                            ["e(t),\\ e(0)", "crosstrack error at time t and at the start of this local approximation"],
                            ["\\frac{vk}{k_{soft}+v}", "the local convergence rate. A larger gain k makes the decay faster, while the arctan and the max-steer clamp limit how strong the correction can be"],
                        ]}/>
                        <p>
                            <strong>Conclusion.</strong> Once the heading error is zero,{" "}
                            <InlineMath math="|e|"/> decreases monotonically, and near the origin it
                            converges to zero exponentially. The assumption holds only approximately, when{" "}
                            <InlineMath math="\psi"/> is small. This derivation therefore describes the
                            crosstrack term alone. For global stability of the full two-term law, see the
                            proof in Hoffmann et al. (2007).
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> heading 항이 이미 <InlineMath math="\psi \to 0"/>을
                            만들어 로봇 몸체가 경로 접선과 정렬되어 있다고 하자. 그러면 명령 조향각은
                            crosstrack 항만으로 정해진다:
                        </p>
                        <BlockMath math="\delta = \psi - \arctan\!\left(\frac{k e}{k_{soft} + v}\right) \;\xrightarrow{\ \psi \to 0\ }\; \delta = -\arctan\!\left(\frac{k e}{k_{soft} + v}\right)"/>
                        <Terms items={[
                            ["\\delta", "조향각. 코드와 같은 부호 규약(e는 왼쪽이 양수)"],
                            ["\\psi", "heading 오차. 이미 0이라고 가정"],
                            ["e", "crosstrack 오차 (front axle, 왼쪽이 양수)"],
                            ["k,\\ k_{soft},\\ v", "gain, softening 상수, 속도. 위와 동일"],
                        ]}/>
                        <p>
                            front axle은 바퀴가 가리키는 방향으로 움직인다. Hoffmann et al.을 따라{" "}
                            <InlineMath math="v"/>를 전륜의 속도라 하자. <InlineMath math="e"/>의 변화율은
                            속도에서 경로에 수직인 성분이므로, <InlineMath math="v"/>에 전륜과 경로 사이 각의
                            sine을 곱한 값이다. heading이 정렬된 상태(<InlineMath math="\psi \approx 0"/>)에서
                            그 각은 조향각 <InlineMath math="\delta"/>와 같다:
                        </p>
                        <BlockMath math="\dot e = v \sin\delta = -v \sin\!\left(\arctan\!\left(\frac{k e}{k_{soft} + v}\right)\right)"/>
                        <Terms items={[
                            ["\\dot e", "crosstrack 오차의 변화율"],
                            ["v,\\ \\delta", "전륜 속도와 조향각"],
                            ["k,\\ k_{soft},\\ e", "위와 동일"],
                        ]}/>
                        <p>
                            <InlineMath math="v"/>를 후륜축에서 재면 전륜의 속도는{" "}
                            <InlineMath math="v/\cos\delta"/>다. 이때도 <InlineMath math="\dot e"/>의 부호와
                            아래의 선형화 결과는 같다. <InlineMath math="\sin(\arctan z) = z/\sqrt{1+z^2}"/>는{" "}
                            <InlineMath math="z"/>와 부호가 같으므로, <InlineMath math="\dot e"/>는 항상{" "}
                            <InlineMath math="e"/>와 반대 부호다:
                        </p>
                        <BlockMath math="\operatorname{sign}(\dot e) = -\operatorname{sign}(e) \quad\Longrightarrow\quad \frac{d}{dt}|e| \le 0 \ \text{ (모든 } e \text{에 대해)}"/>
                        <Terms items={[
                            ["\\operatorname{sign}(\\cdot)", "부호 함수"],
                            ["|e|", "crosstrack 오차의 크기"],
                        ]}/>
                        <p>
                            따라서 <InlineMath math="|e|"/>는 늘지 않는다. <InlineMath math="e = 0"/> 근처에서는{" "}
                            <InlineMath math="z"/>가 작아 <InlineMath math="\sin(\arctan z) \approx z"/>이므로,
                            dynamics가 1차 감쇠로 선형화된다:
                        </p>
                        <BlockMath math="\dot e \approx -\frac{vk}{k_{soft}+v}\, e \quad\Longrightarrow\quad e(t) \approx e(0)\, \exp\!\left(-\frac{vk}{k_{soft}+v}\, t\right)"/>
                        <Terms items={[
                            ["e(t),\\ e(0)", "시각 t에서의 crosstrack 오차와, 이 국소 근사가 시작되는 시점의 값"],
                            ["\\frac{vk}{k_{soft}+v}", "국소 수렴률. gain k가 클수록 감쇠가 빠르다. 보정의 세기는 arctan과 max-steer clamp로 제한된다"],
                        ]}/>
                        <p>
                            <strong>결론.</strong> heading 오차가 0이면 <InlineMath math="|e|"/>는 단조
                            감소하고, 원점 근처에서 지수적으로 0에 수렴한다. 이 가정은{" "}
                            <InlineMath math="\psi"/>가 작을 때 근사적으로만 성립한다. 따라서 이 유도는
                            crosstrack 항의 거동만 설명한다. 두 항을 합친 법칙의 global stability는 Hoffmann et
                            al.(2007)의 증명을 참고한다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs Stanley live in your browser. The "weak k_gain" and "strong
                    k_gain" presets both start the robot 1.5 m to the side of the S-curve. With the weak
                    gain the robot moves about 4 m along the path before it gets back onto it. With the
                    strong gain it is back within the first metre. The final part of each return, once the
                    heading has aligned, is the monotone decay derived above. The first part, with a large
                    heading error, is outside the scope of that derivation. In the sharp-corner preset both
                    error terms steer the robot through a series of right angles.
                </p>}
                ko={<p>
                    아래 sandbox는 브라우저에서 Stanley를 실시간으로 실행한다. "약한 k_gain"과 "강한 k_gain"
                    preset은 모두 S-곡선에서 옆으로 1.5 m 벗어난 위치에서 시작한다. gain이 약하면 경로를 따라
                    4 m쯤 간 뒤에야 경로에 붙고, 강하면 1 m를 가기 전에 붙는다. heading이 정렬된 뒤의 마지막
                    구간이 위에서 유도한 단조 감쇠다. heading 오차가 큰 앞부분은 유도의 범위 밖이다. 급코너
                    preset에서는 두 오차 항이 함께 작용해 연속된 직각 코너를 돈다.
                </p>}
            />
            <StanleySandbox/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation below follows the algorithm above step by step. It sets the speed,
                    finds the front axle, updates the closest-segment index, combines the two errors, and converts
                    the result through the bicycle–unicycle equivalence with the same clamp-recompute step
                    as Pure Pursuit.
                </p>}
                ko={<p>
                    아래 구현은 위 알고리즘의 단계를 그대로 따른다. 속도를 정하고, front axle을 구하고, progress
                    index를 갱신하고, 두 오차를 합친다. 그다음 bicycle-unicycle 등가 관계로 변환하며, Pure
                    Pursuit과 같은 clamp-재계산 단계를 거친다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/local_planning/tracking/stanley.py",
                                code: stanleyPy,
                                href: `${REPO}/python/navigation/local_planning/tracking/stanley.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/navigation/local_planning/tracking/stanley.hpp",
                                code: stanleyHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/tracking/stanley.hpp`,
                            },
                            {
                                name: "cpp/src/local_planning/tracking/stanley.cpp",
                                code: stanleyCpp,
                                href: `${REPO}/cpp/src/local_planning/tracking/stanley.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "The two-error steering law and the bicycle–unicycle conversion, embedded from the repository sources",
                    "두 오차 조향 법칙과 bicycle-unicycle 변환. 저장소 소스를 그대로 불러왔다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    S. Thrun, M. Montemerlo, H. Dahlkamp, D. Stavens, A. Aron, J. Diebel, P. Fong,
                    J. Gale, M. Halpenny, G. Hoffmann, K. Lau, C. Oakley, M. Palatucci, V. Pratt,
                    P. Stang, S. Strohband, C. Dupont, L.-E. Jendrossek, C. Koelen, C. Markey,
                    C. Rummel, J. van Niekerk, E. Jensen, P. Alessandrini, G. Bradski, B. Davies,
                    S. Ettinger, A. Kaehler, A. Nefian, P. Mahoney,{" "}
                    <a href="https://doi.org/10.1002/rob.20147" target="_blank" rel="noopener noreferrer">
                        <em>Stanley: The Robot that Won the DARPA Grand Challenge</em>
                    </a>, Journal of Field Robotics, vol. 23, no. 9, pp. 661–692, 2006.
                </li>
                <li>
                    G. M. Hoffmann, C. J. Tomlin, M. Montemerlo, S. Thrun,{" "}
                    <a href="https://doi.org/10.1109/ACC.2007.4282788" target="_blank" rel="noopener noreferrer">
                        <em>Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller
                        Design, Experimental Validation and Racing</em>
                    </a>, American Control Conference, 2007.
                </li>
            </ol>
        </>
    )
}

export default Stanley
