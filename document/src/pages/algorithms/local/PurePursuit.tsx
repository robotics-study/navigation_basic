import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import PurePursuitSandbox from "../../../components/panels/local/pure_pursuit/PurePursuitSandbox";
import LookaheadGeometryFigure from "../../../components/panels/local/pure_pursuit/LookaheadGeometryFigure";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import purePursuitPy from "../../../../../python/navigation/local_planning/tracking/pure_pursuit.py?raw";
import geometryPy from "../../../../../python/navigation/local_planning/_geometry.py?raw";
import purePursuitCpp from "../../../../../cpp/src/local_planning/tracking/pure_pursuit.cpp?raw";
import geometryHpp from "../../../../../cpp/include/navigation/local_planning/geometry.hpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 유도/증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식적 전개는 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const PurePursuit = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Pure Pursuit picks a single point a fixed distance ahead on a given path and steers
                    along the circular arc that reaches it. It has no lateral-error term, no separate
                    heading-error term, and no gains to balance between them. The geometry of an arc
                    fixed by two constraints replaces all of that. R. Craig Coulter documented the
                    method in a 1992 Carnegie Mellon Robotics Institute report. By then the Institute
                    had used it for years on its outdoor vehicles, first Terragator and then NavLab.
                    The same construction is still used for path tracking today, from warehouse robots
                    to full-size autonomous cars.
                </p>}
                ko={<p>
                    Pure Pursuit은 주어진 경로 위에서 일정 거리 앞의 점 하나를 고르고, 그 점에 닿는
                    원호를 따라 조향한다. 횡방향 오차 항도, 별도의 heading 오차 항도, 둘 사이를 조율할
                    gain도 없다. 두 조건으로 정해지는 원호의 기하가 그 역할을 대신한다. R. Craig
                    Coulter가 1992년 Carnegie Mellon 로보틱스 연구소 리포트에서 이 방법을 정리했다.
                    연구소의 야외 주행 차량인 Terragator와 이후의 NavLab에서 이미 여러 해 쓰던
                    방법이었다. 지금도 창고 로봇부터 실제 크기의 자율주행차까지 경로 추종에 같은 구성을
                    쓴다.
                </p>}
            />

            <h2>{t("Chasing a Point on the Path", "경로 위의 점을 쫓는다")}</h2>
            <T
                en={<>
                    <p>
                        Fix a lookahead distance <InlineMath math="L_d"/>. At every control step, draw a
                        circle of radius <InlineMath math="L_d"/> centered on the robot and find where it
                        crosses the reference path:
                    </p>
                    <BlockMath math="\{\, p \in \text{path} \;:\; \lVert p - (x, y) \rVert = L_d \,\}"/>
                    <Terms items={[
                        ["x,\\ y", "robot's current position (world coordinates)"],
                        ["L_d", "lookahead distance, the main tuning parameter of this algorithm"],
                        ["p", "a point on the reference path"],
                    ]}/>
                    <p>
                        A path can cross that circle more than once, for example when it loops back
                        near itself. The rule is to walk forward along the path from where the search
                        ended last tick and take the <em>first</em> crossing. Crossings on parts of the
                        path already passed are not used. The chosen crossing is the{" "}
                        <strong>lookahead point</strong>. The steering command depends on the path only
                        through this one point.
                    </p>
                </>}
                ko={<>
                    <p>
                        lookahead 거리 <InlineMath math="L_d"/>를 하나 고정해 둔다. 매 제어 스텝마다
                        로봇 위치를 중심으로 반지름 <InlineMath math="L_d"/>인 원을 그리고, 그 원이
                        참조 경로와 만나는 점을 찾는다:
                    </p>
                    <BlockMath math="\{\, p \in \text{path} \;:\; \lVert p - (x, y) \rVert = L_d \,\}"/>
                    <Terms items={[
                        ["x,\\ y", "로봇의 현재 위치 (world 좌표)"],
                        ["L_d", "lookahead 거리. 이 알고리즘의 주된 튜닝 값"],
                        ["p", "참조 경로 위의 한 점"],
                    ]}/>
                    <p>
                        경로가 자기 자신 근처로 되돌아오면 이 원과 두 번 이상 만날 수 있다. 그래서 직전
                        tick에서 탐색이 끝난 지점부터 경로를 따라 앞으로 가면서 <em>처음</em> 만나는
                        교점을 취한다. 이미 지나온 구간의 교점은 쓰지 않는다. 이렇게 고른 교점이{" "}
                        <strong>lookahead 점</strong>이다. 한 tick의 조향 명령은 경로 가운데 이 점 하나에만
                        의존한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li><strong>Reactive, not a planner.</strong> Pure Pursuit neither searches for a
                            path nor perceives obstacles. It tracks the path it is given. If the path goes
                            through a wall, the robot drives into the wall.</li>
                        <li><strong>Corner-cutting is inherent.</strong> Before the robot reaches a
                            corner, the lookahead point has already moved past it onto the next stretch of
                            the path. The robot starts turning early and cuts the inside of the corner.
                            The deviation grows with <InlineMath math="L_d"/>. A larger lookahead distance
                            gives smoother, less oscillatory commands at the cost of tracking accuracy. A
                            small <InlineMath math="L_d"/> stays close to the path but reacts to every kink
                            and to sensor noise, so the robot can jitter.</li>
                        <li><strong>Convergence is known only for simple paths.</strong> Coulter (1992)
                            describes the behavior from geometry and field experience and gives no proof.
                            Ollero and Heredia (1995) analyzed stability for straight paths and paths of
                            constant curvature. The derivation below only constructs the arc through the
                            lookahead point and says nothing about long-run tracking error.</li>
                        <li><strong>Cost: <InlineMath math="O(\text{remaining path})"/> per tick, not{" "}
                            <InlineMath math="O(1)"/>.</strong> The progress index only moves forward, so
                            the controller does not re-examine the part of the path already passed. Within
                            one tick, however, it scans every segment <em>after</em> the index to find the
                            nearest one and does not stop early. The cost is linear in the path still to
                            come. The forward-only index is there for correctness, not speed. A global
                            nearest-point search could jump back to an earlier part of the route where the
                            path crosses itself, and this rule prevents that.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>planner가 아니라 반응형 추종기다.</strong> Pure Pursuit은 경로를
                            탐색하지도, 장애물을 인지하지도 않는다. 주어진 경로를 추종할 뿐이다. 벽을
                            관통하는 경로를 주면 그대로 벽에 부딪힌다.</li>
                        <li><strong>corner-cutting은 구조적으로 생긴다.</strong> 로봇이 코너에 닿기 전에
                            lookahead 점은 이미 코너를 지나 다음 구간으로 넘어간다. 그래서 로봇은 일찍 돌기
                            시작해 코너 안쪽을 자른다. 벗어나는 정도는 <InlineMath math="L_d"/>와 함께
                            커진다. lookahead 거리를 늘리면 명령이 매끄럽고 덜 진동하지만 추종 정확도가
                            떨어진다. <InlineMath math="L_d"/>가 작으면 경로에 바짝 붙는 대신 작은 꺾임과
                            센서 잡음에도 반응해 떨릴 수 있다.</li>
                        <li><strong>수렴은 단순한 경로에 대해서만 분석되어 있다.</strong> Coulter(1992)는
                            기하와 운용 경험으로 동작을 설명하고 증명은 하지 않는다. Ollero와
                            Heredia(1995)가 직선 경로와 곡률이 일정한 경로에 대해 안정성을 분석했다. 아래
                            유도는 lookahead 점을 지나는 원호를 구성할 뿐이며, 장기 추종 오차에 대해서는
                            말하지 않는다.</li>
                        <li><strong>비용: tick당 <InlineMath math="O(1)"/>이 아니라{" "}
                            <InlineMath math="O(\text{남은 경로})"/>.</strong> progress index는 앞으로만
                            움직이므로 이미 지나온 구간은 다시 보지 않는다. 하지만 한 tick 안에서는 인덱스{" "}
                            <em>이후</em>의 구간을 끝까지 훑어 가장 가까운 것을 찾는다. 그래서 비용은 남은
                            경로 길이에 비례한다. 인덱스를 앞으로만 움직이는 것은 속도가 아니라 올바른
                            동작을 위해서다. 전역 최근접점을 찾으면 경로가 자기 자신과 교차하는 곳에서
                            앞서 지나온 구간으로 되돌아갈 수 있는데, 이 규칙이 그것을 막는다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The only state carried between ticks is the <strong>progress index</strong>, the
                    path segment from which the search resumes. Everything else is recomputed every
                    tick.
                </p>}
                ko={<p>
                    tick 사이에 유지되는 상태는 탐색을 재개할 경로 구간을 가리키는{" "}
                    <strong>progress index</strong> 하나뿐이다. 나머지는 매 tick 처음부터 다시 계산한다.
                </p>}
            />
            <Pseudocode code={`i ← advance_forward(path, i, robot_xy)                       # 1
target ← lookahead_point(path, i, robot_xy, L_d)              # 2
alpha ← wrap(atan2(target_y - y, target_x - x) - theta)       # 3
kappa ← 2 sin(alpha) / L_d                                     # 4
v ← v_max * min(1, remaining_to_goal / slow_radius)           # 5
omega ← clamp(kappa * v, -omega_max, omega_max)                # 6
if omega was clamped:                                          # 7
    v ← omega / kappa
return (v, omega)                                               # 8`}/>
            <T
                en={<ol>
                    <li>Update the progress index to the path segment closest to the robot, scanning
                        forward from its last value and never backward. On a self-crossing path this keeps
                        the lookahead point from snapping back to a segment the robot has already
                        passed.</li>
                    <li>Find the lookahead point as in the previous section. Take the first segment at or
                        after the progress index that crosses the <InlineMath math="L_d"/>-circle, and if
                        it crosses twice, take the crossing further along the segment. If the remaining
                        path is shorter than <InlineMath math="L_d"/>, there is no crossing, so aim at the
                        last point of the path (the goal). The curvature is still divided by the
                        fixed <InlineMath math="L_d"/> in that case, although the goal is closer than{" "}
                        <InlineMath math="L_d"/>. As a
                        result <InlineMath math="\kappa = 2\sin\alpha / L_d"/> is smaller than the
                        curvature needed to reach the goal, and the robot understeers slightly on the
                        final stretch. The implementation accepts this as a simplification.</li>
                    <li>Measure the bearing of the lookahead point relative to the current heading,
                        wrapped to <InlineMath math="(-\pi, \pi]"/>. Positive <InlineMath math="\alpha"/>{" "}
                        means the point is to the left.</li>
                    <li>Convert that bearing into a curvature. The derivation follows below.</li>
                    <li>Reduce the forward speed linearly within a given radius of the goal, so that the
                        robot does not overshoot it at full speed.</li>
                    <li>Turn rate is speed times curvature. Clamp it to what the robot can physically
                        do.</li>
                    <li>If the clamp changed <InlineMath math="\omega"/>, recompute{" "}
                        <InlineMath math="v"/> from the clamped <InlineMath math="\omega"/> and the
                        <em> original</em> <InlineMath math="\kappa"/>. This is easy to forget. If only{" "}
                        <InlineMath math="\omega"/> is clamped and <InlineMath math="v"/> keeps its old
                        value, the executed <InlineMath math="(v, \omega)"/> traces a gentler arc than{" "}
                        <InlineMath math="\kappa"/>, and the robot understeers.</li>
                    <li>Return the command. The closed-loop simulator integrates it and calls the
                        controller again on the next tick.</li>
                </ol>}
                ko={<ol>
                    <li>progress index를 마지막 값부터 앞으로만 훑어, 로봇에 가장 가까운 경로 구간으로
                        갱신한다. 뒤로는 가지 않는다. 자기 자신과 교차하는 경로에서 lookahead 점이 이미
                        지나온 구간으로 되돌아가지 않게 하는 규칙이다.</li>
                    <li>앞 절과 같은 방식으로 lookahead 점을 찾는다. progress index 이후에서{" "}
                        <InlineMath math="L_d"/> 원과 만나는 첫 번째 구간을 찾고, 그 구간에 교점이 둘이면 더
                        앞선 쪽을 고른다. 남은 경로가 <InlineMath math="L_d"/>보다 짧으면 교점이 없으므로
                        경로의 마지막 점(goal)을 겨눈다. 이때 goal은 <InlineMath math="L_d"/>보다 가까운데도
                        곡률은 고정된 <InlineMath math="L_d"/>로 나눈다. 그래서{" "}
                        <InlineMath math="\kappa = 2\sin\alpha / L_d"/>는 goal에 닿는 데 필요한 곡률보다
                        작고, 로봇은 마지막 구간에서 조금 덜 돈다(understeer). 구현을 단순하게 하려고
                        받아들인 오차다.</li>
                    <li>현재 heading 대비 lookahead 점의 방위를 <InlineMath math="(-\pi, \pi]"/>로
                        wrap해 측정한다. <InlineMath math="\alpha"/>가 양수면 점이 왼쪽에 있다.</li>
                    <li>그 방위를 곡률로 바꾼다. 유도는 아래에 있다.</li>
                    <li>goal에서 일정 반경 안에 들어오면 전진 속도를 선형으로 줄여, 전속력으로 goal을
                        지나치지 않게 한다.</li>
                    <li>회전율은 속도와 곡률의 곱이다. 로봇이 물리적으로 낼 수 있는 값으로
                        클램프한다.</li>
                    <li>클램프로 <InlineMath math="\omega"/>가 바뀌었다면, 클램프된{" "}
                        <InlineMath math="\omega"/>와 <em>원래의</em> <InlineMath math="\kappa"/>로{" "}
                        <InlineMath math="v"/>를 다시 계산한다. 놓치기 쉬운 부분이다.{" "}
                        <InlineMath math="\omega"/>만 클램프하고 <InlineMath math="v"/>를 그대로 두면,
                        실행되는 <InlineMath math="(v, \omega)"/>가 <InlineMath math="\kappa"/>보다 완만한
                        원호를 그려 로봇이 덜 돈다.</li>
                    <li>명령을 반환한다. 폐루프 시뮬레이터가 이를 적분하고 다음 tick에 제어기를 다시
                        부른다.</li>
                </ol>}
            />

            <h2>{t("The Lookahead Circle", "Lookahead 원의 기하")}</h2>
            <T
                en={<p>
                    The formula <InlineMath math="\kappa = 2\sin\alpha / L_d"/> follows from one
                    geometric fact. Among all circles that pass through the robot's position tangent to
                    its current heading, only one also passes through the lookahead point. The arc of
                    that circle is what Pure Pursuit drives. The derivation below constructs it.
                </p>}
                ko={<p>
                    <InlineMath math="\kappa = 2\sin\alpha / L_d"/>는 기하 사실 하나에서 나온다.
                    로봇의 위치에서 현재 heading에 접하는 원들 가운데 lookahead 점까지 지나는 원은
                    하나뿐이다. Pure Pursuit은 그 원의 원호를 따라간다. 아래에서 이 원을 구성한다.
                </p>}
            />
            <LookaheadGeometryFigure/>
            <Proof title={t("Derivation (curvature of the pursuit arc)", "유도 (추종 원호의 곡률)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Let the robot sit at the origin, heading along the
                            tangent direction. Let the lookahead point be the far end of a chord of
                            length <InlineMath math="L_d"/> at bearing <InlineMath math="\alpha"/> from
                            that tangent. Consider the circle of radius <InlineMath math="R"/> through
                            the robot that is tangent to the heading there.
                        </p>
                        <p>
                            The <strong>tangent–chord angle theorem</strong> says the angle between a
                            tangent and a chord drawn from the point of tangency equals the inscribed
                            angle that same chord subtends from the far arc. So the tangent–chord angle{" "}
                            <InlineMath math="\alpha"/> at the robot equals the inscribed angle the chord{" "}
                            <InlineMath math="L_d"/> subtends elsewhere on the circle. Now take the
                            diameter that starts at the robot as the hypotenuse of an inscribed triangle:
                            by Thales' theorem its third vertex, placed at the lookahead point, carries a
                            right angle. In that right triangle the hypotenuse is <InlineMath math="2R"/>{" "}
                            and the chord <InlineMath math="L_d"/> lies opposite the inscribed angle{" "}
                            <InlineMath math="\alpha"/>, so:
                        </p>
                        <BlockMath math="L_d = 2R \sin\alpha"/>
                        <Terms items={[
                            ["L_d", <>chord length. The lookahead point lies on the robot-centered circle
                                of radius <InlineMath math="L_d"/> by construction, so this is the
                                lookahead distance</>],
                            ["R", "radius of the circle through the robot, tangent to its heading there"],
                            ["\\alpha", "tangent–chord angle: the bearing of the lookahead point relative to the current heading"],
                        ]}/>
                        <p>
                            <strong>Uniqueness.</strong> A circle is fixed by a point, the tangent
                            direction at that point, and one further point it passes through. The tangent
                            direction puts the center on the line through the robot perpendicular to the
                            heading. For <InlineMath math="\alpha \ne 0"/>, the lookahead point then
                            selects one location on that line, at distance <InlineMath math="R"/> from the
                            robot. So <InlineMath math="R"/> is the radius of the only circle that
                            satisfies both constraints. As <InlineMath math="\alpha \to 0"/> the arc
                            becomes a straight line with <InlineMath math="\kappa = 0"/>.
                        </p>
                        <p>
                            Curvature is the reciprocal of that radius:
                        </p>
                        <BlockMath math="\kappa = \frac{1}{R} = \frac{2\sin\alpha}{L_d}"/>
                        <Terms items={[
                            ["\\kappa", "signed curvature of the pursuit arc; positive turns left, matching the sign of \\alpha"],
                            ["R", "radius from the chord relation above"],
                            ["\\alpha,\\ L_d", "as above: tangent–chord angle and lookahead distance"],
                        ]}/>
                        <p>
                            This is the <InlineMath math="\kappa"/> the algorithm computes each tick.
                            Commanding it drives the robot along the arc that starts on the current
                            heading and reaches the lookahead point.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 로봇이 원점에서 접선 방향을 향해 있고, lookahead
                            점은 그 접선으로부터 방위 <InlineMath math="\alpha"/>, 길이{" "}
                            <InlineMath math="L_d"/>인 현(chord) 끝에 있다고 하자. 로봇을 지나면서
                            그 자리에서 heading에 접하는 반지름 <InlineMath math="R"/>인 원을 생각한다.
                        </p>
                        <p>
                            <strong>접선-현 각 정리(tangent–chord angle theorem)</strong>에 따르면
                            접점에서 그은 접선과 현 사이의 각은 그 현이 먼 쪽 호에서 만드는 원주각과
                            같다. 그래서 로봇에서의 접선-현 각 <InlineMath math="\alpha"/>는 현{" "}
                            <InlineMath math="L_d"/>가 원의 다른 점에서 만드는 원주각과 같다. 이제
                            로봇에서 시작하는 지름을 빗변으로 하는 삼각형을 원에 내접시키면, 탈레스
                            정리에 의해 나머지 꼭짓점을 lookahead 점에 두었을 때 그 점에서 직각이 된다.
                            이 직각삼각형에서 빗변은 <InlineMath math="2R"/>이고 현{" "}
                            <InlineMath math="L_d"/>는 원주각 <InlineMath math="\alpha"/>의 맞은편에
                            놓이므로:
                        </p>
                        <BlockMath math="L_d = 2R \sin\alpha"/>
                        <Terms items={[
                            ["L_d", <>현의 길이. lookahead 점은 로봇을 중심으로 하는 반지름{" "}
                                <InlineMath math="L_d"/>의 원 위에 있으므로, 이 길이가 곧 lookahead
                                거리다</>],
                            ["R", "로봇을 지나며 그 자리에서 heading에 접하는 원의 반지름"],
                            ["\\alpha", "접선-현 각. 현재 heading 대비 lookahead 점의 방위"],
                        ]}/>
                        <p>
                            <strong>유일성.</strong> 원은 한 점, 그 점에서의 접선 방향, 그리고 지나야 할
                            또 다른 점 하나로 정해진다. 접선 방향이 정해지면 중심은 로봇을 지나고
                            heading에 수직인 직선 위에 있다. <InlineMath math="\alpha \ne 0"/>일 때
                            lookahead 점이 그 직선 위의 위치를 하나로 정하고, 로봇에서 그 위치까지의
                            거리가 <InlineMath math="R"/>이다. 따라서 <InlineMath math="R"/>은 두 조건을
                            함께 만족하는 유일한 원의 반지름이다.{" "}
                            <InlineMath math="\alpha \to 0"/>이면 원호는 직선이 되고{" "}
                            <InlineMath math="\kappa = 0"/>이다.
                        </p>
                        <p>
                            곡률은 그 반지름의 역수다:
                        </p>
                        <BlockMath math="\kappa = \frac{1}{R} = \frac{2\sin\alpha}{L_d}"/>
                        <Terms items={[
                            ["\\kappa", "추종 원호의 부호 있는 곡률. 양수면 왼쪽으로 돈다(\\alpha의 부호와 일치)"],
                            ["R", "위 현 관계식에서 나온 반지름"],
                            ["\\alpha,\\ L_d", "위와 동일: 접선-현 각과 lookahead 거리"],
                        ]}/>
                        <p>
                            알고리즘이 매 tick 계산하는 <InlineMath math="\kappa"/>가 이 값이다. 이
                            곡률을 명령하면 로봇은 현재 heading에서 출발해 lookahead 점에 닿는 원호를
                            따라간다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs Pure Pursuit live in your browser along a zigzag path. The two
                    presets share that path and differ only in <InlineMath math="L_d"/>. With a short{" "}
                    <InlineMath math="L_d"/> the robot stays close to every corner but slows down sharply
                    in each one. With a long <InlineMath math="L_d"/> it keeps its speed and turns
                    smoothly, but leaves the path by up to about 0.7 m at the corners. The deviation here
                    is to the outside of the corner. This implementation keeps searching the current
                    segment until the robot reaches its end, so it starts turning late instead of cutting
                    the inside. Drag the robot off the path to watch it return, or move{" "}
                    <InlineMath math="L_d"/> between the two presets to compare values in between.
                </p>}
                ko={<p>
                    아래 sandbox는 지그재그 경로를 따라 브라우저에서 Pure Pursuit을 라이브로 실행한다. 두
                    프리셋은 같은 경로를 쓰고 <InlineMath math="L_d"/>만 다르다.{" "}
                    <InlineMath math="L_d"/>가 짧으면 코너마다 경로에 바짝 붙지만 크게 감속한다.{" "}
                    <InlineMath math="L_d"/>가 길면 속도를 유지하며 부드럽게 돌지만 코너에서 경로를 최대
                    0.7 m쯤 벗어난다. 이 데모에서는 코너 안쪽이 아니라 바깥쪽으로 벗어난다. 이 구현은
                    로봇이 현재 구간의 끝에 닿을 때까지 그 구간에서만 교점을 찾기 때문에, 안쪽을 자르는
                    대신 늦게 돌기 시작한다. 로봇을 경로 밖으로 끌면 다시 경로로 돌아오는 모습을 볼 수
                    있고, <InlineMath math="L_d"/>를 두 프리셋 사이에서 움직이면 중간값도 비교할 수 있다.
                </p>}
            />
            <PurePursuitSandbox/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation below follows the algorithm above closely: one forward-only scan
                    for the progress index, one circle–segment intersection for the lookahead point, and
                    the closed-form curvature.
                </p>}
                ko={<p>
                    아래 구현은 위 알고리즘을 거의 그대로 옮긴 것이다. progress index를 갱신하는 전진
                    스캔 한 번, lookahead 점을 찾는 원-선분 교차 계산, closed-form 곡률로 이루어진다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/local_planning/tracking/pure_pursuit.py",
                                code: purePursuitPy,
                                href: `${REPO}/python/navigation/local_planning/tracking/pure_pursuit.py`,
                            },
                            {
                                name: "python/navigation/local_planning/_geometry.py",
                                code: geometryPy,
                                href: `${REPO}/python/navigation/local_planning/_geometry.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/src/local_planning/tracking/pure_pursuit.cpp",
                                code: purePursuitCpp,
                                href: `${REPO}/cpp/src/local_planning/tracking/pure_pursuit.cpp`,
                            },
                            {
                                name: "cpp/include/navigation/local_planning/geometry.hpp",
                                code: geometryHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/geometry.hpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "The pursuit-point search and the closed-form curvature, embedded from the repository sources",
                    "lookahead 점 탐색과 closed-form 곡률. 저장소 소스를 그대로 불러왔다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    R. C. Coulter,{" "}
                    <a href="https://www.ri.cmu.edu/pub_files/pub3/coulter_r_craig_1992_1/coulter_r_craig_1992_1.pdf"
                       target="_blank" rel="noopener noreferrer">
                        <em>Implementation of the Pure Pursuit Path Tracking Algorithm</em>
                    </a>,
                    Carnegie Mellon University Robotics Institute, Technical Report CMU-RI-TR-92-01, 1992.
                </li>
                <li>
                    A. Ollero, G. Heredia,{" "}
                    <a href="https://doi.org/10.1109/IROS.1995.525925" target="_blank" rel="noopener noreferrer">
                        <em>Stability Analysis of Mobile Robot Path Tracking</em>
                    </a>,
                    IEEE/RSJ International Conference on Intelligent Robots and Systems, 1995.
                </li>
            </ol>
        </>
    )
}

export default PurePursuit
