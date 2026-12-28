import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import PrimitiveFan from "../../../../components/panels/global/hybrid_astar/PrimitiveFan";
import HybridSandbox from "../../../../components/panels/global/hybrid_astar/HybridSandbox";
import hybridPy from "../../../../../../python/navigation/global_planning/search/hybrid_astar.py?raw";
import hybridCpp from "../../../../../../cpp/src/global_planning/search/hybrid_astar.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const HybridAstar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The planners so far return a sequence of cells or points. A car has a heading
                    and a minimum turn radius, so it cannot follow a path that turns 90° on the
                    spot. Hybrid A* (Dolgov, Thrun, Montemerlo &amp; Diebel, 2008), built for
                    Stanford's entry in the DARPA Urban Challenge, searches the vehicle's continuous
                    pose space instead. Every edge it considers is an arc the car can drive.
                </p>}
                ko={<p>
                    지금까지의 planner는 셀이나 점의 나열을 경로로 내놓았다. 자동차에는 heading과
                    최소 회전 반경이 있어서, 제자리에서 90°로 꺾는 경로를 따라갈 수 없다. Hybrid
                    A*(Dolgov, Thrun, Montemerlo &amp; Diebel, 2008)는 Stanford 팀이 DARPA Urban
                    Challenge에 출전하면서 만든 알고리즘으로, 차량의 연속 pose 공간을 탐색한다.
                    탐색에서 고려하는 모든 edge는 차가 실제로 달릴 수 있는 arc다.
                </p>}
            />

            <h2>{t("Continuous States and Motion Primitives", "연속 상태와 motion primitive")}</h2>
            <T
                en={<>
                    <p>
                        The map gives the set of poses at which the vehicle's footprint does not
                        touch an obstacle. The vehicle starts at the pose{" "}
                        <InlineMath math="(x, y, \theta)"/> and has to reach a goal pose within
                        given tolerances. The path must be one that the vehicle can drive: at every
                        point it moves in the direction of its heading, forward or backward, and its
                        curvature does not exceed <InlineMath math="1/R_{\min}"/>. Among such paths
                        a short one is sought. A* on a grid cannot represent the problem, because
                        its state has no heading and its edges turn on the spot.
                    </p>
                    <p>
                        <strong>Where the arcs come from.</strong> The usual model of a car at low
                        speed is the kinematic bicycle model. The two front wheels are replaced by
                        one wheel with the steering angle <InlineMath math="\delta"/>, the two rear
                        wheels by one wheel, and no wheel slips sideways. With the position{" "}
                        <InlineMath math="(x, y)"/> taken at the rear axle and the distance driven{" "}
                        <InlineMath math="s"/> as the independent variable, the motion is
                    </p>
                </>}
                ko={<>
                    <p>
                        지도에서 차량의 footprint가 장애물에 닿지 않는 pose의 집합이 정해진다. 차량은 pose{" "}
                        <InlineMath math="(x, y, \theta)"/>에서 출발해 허용 오차 안에서 목표 pose에 도달해야 한다. 경로는
                        차량이 실제로 달릴 수 있어야 한다. 모든 점에서 heading 방향으로 전진하거나 후진하고, 곡률이{" "}
                        <InlineMath math="1/R_{\min}"/>을 넘지 않아야 한다. 이런 경로 중 짧은 것을 구한다. grid 위의 A*로는
                        이 문제를 표현할 수 없다. 상태에 heading이 없고 edge가 제자리에서 꺾이기 때문이다.
                    </p>
                    <p>
                        <strong>arc가 나오는 과정.</strong> 저속으로 달리는 자동차에는 보통 kinematic bicycle model을 쓴다.
                        앞바퀴 둘을 조향각이 <InlineMath math="\delta"/>인 바퀴 하나로, 뒷바퀴 둘을 바퀴 하나로 바꾸고, 바퀴가 옆으로
                        미끄러지지 않는다고 가정한다. 위치 <InlineMath math="(x, y)"/>를 뒤차축에서 잡고 달린 거리{" "}
                        <InlineMath math="s"/>를 독립 변수로 쓰면 운동은 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="\frac{dx}{ds} = \cos\theta, \qquad \frac{dy}{ds} = \sin\theta, \qquad \frac{d\theta}{ds} = \kappa = \frac{\tan\delta}{L}, \qquad |\kappa| \le \frac{\tan\delta_{\max}}{L} = \frac{1}{R_{\min}}"/>
            <Terms items={[
                ["(x, y),\\ \\theta", t("position of the rear axle and heading", "뒤차축의 위치와 heading")],
                ["s", t("signed distance driven, negative in reverse", "부호 있는 주행 거리. 후진이면 음수다")],
                ["\\delta,\\ \\delta_{\\max}", t("steering angle and its limit", "조향각과 그 한계")],
                ["L", t("wheelbase, the distance between the axles", "축간거리(wheelbase). 앞뒤 차축 사이의 거리")],
                ["\\kappa", t("curvature of the path, constant while the steering angle is held", "경로의 곡률. 조향각을 유지하는 동안 일정하다")],
                ["R_{\\min}", t("minimum turn radius", "최소 회전 반경")],
            ]}/>
            <T
                en={<>
                    <p>
                        If the steering is held constant over a distance <InlineMath math="\ell"/>,
                        the third equation gives <InlineMath math="\theta(s) = \theta + \kappa s"/>.
                        Inserting this in the first two and integrating gives, for{" "}
                        <InlineMath math="\kappa \ne 0"/>,
                    </p>
                </>}
                ko={<>
                    <p>
                        거리 <InlineMath math="\ell"/> 동안 조향을 일정하게 유지하면 셋째 식에서{" "}
                        <InlineMath math="\theta(s) = \theta + \kappa s"/>다. 이를 앞의 두 식에 넣고 적분하면{" "}
                        <InlineMath math="\kappa \ne 0"/>일 때 다음을 얻는다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{aligned} x' &= x + \int_0^{\ell} \cos(\theta + \kappa s)\, ds = x + \frac{\sin(\theta + \kappa\ell) - \sin\theta}{\kappa} \\[6pt] y' &= y + \int_0^{\ell} \sin(\theta + \kappa s)\, ds = y - \frac{\cos(\theta + \kappa\ell) - \cos\theta}{\kappa} \end{aligned}"/>
            <Terms items={[
                ["(x', y')", t("position after driving the arc", "arc를 달린 뒤의 위치")],
                ["\\ell", t("signed arc length", "부호 있는 arc 길이")],
                ["\\theta,\\ \\kappa", t("heading at the start of the arc, and the constant curvature", "arc를 시작할 때의 heading과 일정한 곡률")],
            ]}/>
            <T
                en={<>
                    <p>
                        As <InlineMath math="\kappa \to 0"/> both fractions tend to the straight
                        motion <InlineMath math="x' = x + \ell\cos\theta"/>,{" "}
                        <InlineMath math="y' = y + \ell\sin\theta"/>. The implementation treats this
                        case separately to avoid dividing by zero. These formulas are the motion
                        primitives of the search.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="\kappa \to 0"/>이면 두 분수는 직선 운동{" "}
                        <InlineMath math="x' = x + \ell\cos\theta"/>,{" "}
                        <InlineMath math="y' = y + \ell\sin\theta"/>로 수렴한다. 구현은 0으로 나누지 않으려고 이 경우를
                        따로 처리한다. 이 식이 탐색에서 쓰는 motion primitive다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        The state becomes a continuous pose{" "}
                        <InlineMath math="(x, y, \theta) \in SE(2)"/>, and successors are{" "}
                        <strong>motion primitives</strong>. These are constant-curvature arcs of a
                        fixed length, one per steering angle, with the curvature limited by the
                        minimum turn radius. Reverse arcs can be added as well. The end pose of an arc
                        has a closed form:
                    </p>
                    <BlockMath math="\theta' = \theta + \kappa \ell, \qquad x' = x + \tfrac{\sin\theta' - \sin\theta}{\kappa}, \qquad y' = y - \tfrac{\cos\theta' - \cos\theta}{\kappa}"/>
                    <Terms items={[
                        ["(x, y, \\theta)", <>the current pose, position plus heading; <InlineMath math="\theta"/> is <strong>the new state dimension</strong> that grid planners do not have</>],
                        ["\\kappa", <>curvature of the arc, set by the steering; bounded by <InlineMath math="|\kappa| \le 1/R_{\min}"/>, where <InlineMath math="R_{\min}"/> is the minimum turn radius. For <InlineMath math="\kappa = 0"/> the motion is a straight line of length <InlineMath math="\ell"/></>],
                        ["\\ell", "signed arc length driven along the primitive (negative = reverse)"],
                        ["(x', y', \\theta')", <>the pose after driving the arc, which is the successor state</>],
                    ]}/>
                    <p>
                        In a continuous space A*'s closed set does not work as is, because two poses
                        almost never coincide. Hybrid A* keeps costs and poses continuous but indexes
                        the closed set and the g-table by a discretized bin{" "}
                        <InlineMath math="(\lfloor x/\Delta_{xy} \rfloor, \lfloor y/\Delta_{xy} \rfloor, \lfloor \theta/\Delta_\theta \rfloor)"/>,
                        where <InlineMath math="\Delta_{xy}"/> and{" "}
                        <InlineMath math="\Delta_\theta"/> are the bin sizes. Each bin remembers the
                        best continuous state that reached it. This mix is the <em>hybrid</em> in the
                        name, and it keeps the search finite.
                    </p>
                </>}
                ko={<>
                    <p>
                        상태가 연속 pose <InlineMath math="(x, y, \theta) \in SE(2)"/>가 되고,
                        successor는 <strong>motion primitive</strong>다. 조향각마다 하나씩 있는 고정
                        길이의 일정 곡률 arc이고, 곡률은 최소 회전 반경으로 제한된다. 후진 arc를
                        추가할 수도 있다. arc의 끝 pose는 closed form으로 구한다:
                    </p>
                    <BlockMath math="\theta' = \theta + \kappa \ell, \qquad x' = x + \tfrac{\sin\theta' - \sin\theta}{\kappa}, \qquad y' = y - \tfrac{\cos\theta' - \cos\theta}{\kappa}"/>
                    <Terms items={[
                        ["(x, y, \\theta)", <>현재 pose. 위치에 heading이 더해진 것으로, <InlineMath math="\theta"/>가 grid planner에는 없던 <strong>새 상태 차원</strong>이다</>],
                        ["\\kappa", <>arc의 곡률. 조향으로 정해지며 <InlineMath math="|\kappa| \le 1/R_{\min}"/>로 제한된다 (<InlineMath math="R_{\min}"/>은 최소 회전 반경). <InlineMath math="\kappa = 0"/>이면 길이 <InlineMath math="\ell"/>만큼 직진한다</>],
                        ["\\ell", "primitive를 따라 달리는 부호 있는 arc 길이 (음수 = 후진)"],
                        ["(x', y', \\theta')", "arc를 달린 뒤의 pose, 곧 successor 상태"],
                    ]}/>
                    <p>
                        연속 공간에서는 두 pose가 똑같이 겹치는 일이 거의 없어서 A*의 closed set을
                        그대로 쓸 수 없다. Hybrid A*는 비용과 pose를 연속값으로 두고, closed set과
                        g 테이블은 이산화한 bin{" "}
                        <InlineMath math="(\lfloor x/\Delta_{xy} \rfloor, \lfloor y/\Delta_{xy} \rfloor, \lfloor \theta/\Delta_\theta \rfloor)"/>을
                        key로 관리한다. <InlineMath math="\Delta_{xy}"/>와{" "}
                        <InlineMath math="\Delta_\theta"/>는 bin의 크기다. 각 bin은 그 안에 도달한
                        최선의 연속 pose를 기억한다. 이름의 <em>hybrid</em>는 이렇게 연속과 이산을
                        섞은 데서 왔고, 덕분에 탐색이 유한해진다.
                    </p>
                </>}
            />

            <h2>{t("Discretisation and Pruning", "이산화와 pruning")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Why bins are needed.</strong> With five primitives the number of
                        distinct poses after <InlineMath math="n"/> arcs is up to{" "}
                        <InlineMath math="5^n"/>. After 20 arcs of 0.5 m, a distance of 10 m, that
                        is about <InlineMath math="10^{14}"/>. The bins limit the number of
                        expansions to the number of bins. A map of 10 m × 10 m with{" "}
                        <InlineMath math="\Delta_{xy} = 0.5"/> m and 72 heading bins of 5° has{" "}
                        <InlineMath math="20 \cdot 20 \cdot 72 = 28\,800"/> of them.
                    </p>
                    <p>
                        <strong>What pruning does.</strong> Two poses in the same bin are treated as
                        interchangeable, and only the cheaper one is kept. They are in fact
                        different. The kept pose may be a few centimetres closer to a wall or
                        rotated by a few degrees, and a continuation that is free from the discarded
                        pose may collide from the kept one. This single approximation is responsible
                        for the loss of both guarantees of A*:
                    </p>
                    <ul>
                        <li>
                            <em>Optimality is lost</em>, because the optimal path may pass through a
                            pose that was discarded in favour of a slightly cheaper one.
                        </li>
                        <li>
                            <em>Completeness is lost</em>, because the only feasible continuation
                            may start from a discarded pose. "No path found" therefore does not
                            prove that no path exists. A feasible path may also need an arc between
                            the available curvatures.
                        </li>
                    </ul>
                    <p>
                        Dolgov et al. state the first point explicitly and note that the resulting
                        path is nevertheless drivable, because every stored pose is the true end of
                        a chain of arcs.
                    </p>
                    <p>
                        <strong>The arc must leave its bin.</strong> When a pose is expanded, its
                        bin is closed. A child that falls into the same bin is discarded at once. A
                        steered arc changes the heading by <InlineMath math="|\kappa| \ell"/>, which
                        normally moves it to another heading bin, but a straight arc keeps the
                        heading bin and has to leave the position cell. For a straight arc at
                        heading <InlineMath math="\varphi"/> and a start position distributed
                        uniformly in the cell, the probability of staying is
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>bin이 필요한 이유.</strong> primitive가 다섯 개면 arc를 <InlineMath math="n"/>번
                        이은 뒤 생기는 서로 다른 pose는 최대 <InlineMath math="5^n"/>개다. 0.5 m arc를 20번, 거리로 10
                        m만 가도 약 <InlineMath math="10^{14}"/>개가 된다. bin을 쓰면 확장 횟수가 bin의 수 이하로 제한된다.
                        10 m × 10 m 지도에서 <InlineMath math="\Delta_{xy} = 0.5"/> m, heading bin이 5°
                        간격으로 72개이면 bin은 <InlineMath math="20 \cdot 20 \cdot 72 = 28\,800"/>개다.
                    </p>
                    <p>
                        <strong>pruning이 하는 일.</strong> 같은 bin에 있는 두 pose를 같은 것으로 보고 더 싼 쪽만 남긴다. 실제로
                        둘은 다르다. 남긴 pose가 벽에 몇 cm 더 가깝거나 몇 도 돌아가 있을 수 있고, 버린 pose에서는 free인 다음 arc가 남긴
                        pose에서는 충돌할 수 있다. A*의 두 가지 보장이 없어지는 원인은 이 근사 하나다.
                    </p>
                    <ul>
                        <li>
                            <em>최적성이 없어진다.</em> 최적 경로가 지나는 pose를 조금 더 싼 pose 때문에 버렸을 수 있다.
                        </li>
                        <li>
                            <em>완전성이 없어진다.</em> 이어 갈 수 있는 유일한 길이 버린 pose에서 시작할 수 있다. 그래서 경로를 찾지 못했다고
                            해서 경로가 없다는 뜻은 아니다. 실행 가능한 경로에 주어진 곡률들 사이의 값이 필요한 경우도 있다.
                        </li>
                    </ul>
                    <p>
                        Dolgov et al.은 첫째 사항을 명시하면서, 그래도 결과 경로는 주행 가능하다고 적었다. 저장된 pose가 모두 실제 arc를
                        이은 끝점이기 때문이다.
                    </p>
                    <p>
                        <strong>arc는 자기 bin을 벗어나야 한다.</strong> pose를 확장하면 그 bin은 닫힌다. 같은 bin에 떨어진
                        child는 바로 버려진다. 조향한 arc는 heading이 <InlineMath math="|\kappa| \ell"/>만큼 변해 대개
                        다른 heading bin으로 옮겨 간다. 직진 arc는 heading bin이 그대로이므로 위치 셀을 벗어나야 한다. heading이{" "}
                        <InlineMath math="\varphi"/>이고 출발 위치가 셀 안에 고르게 분포할 때, 직진 arc가 셀에 머무를 확률은 다음과
                        같다.
                    </p>
                </>}
            />
            <BlockMath math="P(\text{same cell}) \;=\; \Bigl(1 - \tfrac{\ell}{\Delta_{xy}}|\cos\varphi|\Bigr)\Bigl(1 - \tfrac{\ell}{\Delta_{xy}}|\sin\varphi|\Bigr), \qquad \ell \le \Delta_{xy}"/>
            <Terms items={[
                ["\\ell", t("length of the straight arc", "직진 arc의 길이")],
                ["\\Delta_{xy}", t("side of a position cell. Each factor is the probability that one coordinate stays in its interval", "위치 셀 한 변의 길이. 각 인수는 좌표 하나가 원래 구간에 머무를 확률이다")],
                ["\\varphi", t("heading of the arc", "arc의 heading")],
            ]}/>
            <T
                en={<>
                    <p>
                        With <InlineMath math="\ell = \Delta_{xy}"/>, the setting of this
                        repository, the probability is zero along the axes,{" "}
                        <InlineMath math="(1 - 1/\sqrt{2})^2 = 0.086"/> at 45°, and{" "}
                        <InlineMath math="1 - 3/\pi = 0.045"/> on average over all headings. About
                        one straight arc in 22 is therefore lost. An arc longer than the cell
                        diagonal, <InlineMath math="\ell > \sqrt{2}\,\Delta_{xy}"/>, always leaves
                        the cell.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 저장소의 설정인 <InlineMath math="\ell = \Delta_{xy}"/>에서 이 확률은 축 방향에서 0, 45°에서{" "}
                        <InlineMath math="(1 - 1/\sqrt{2})^2 = 0.086"/>이고, 모든 heading에 대해 평균하면{" "}
                        <InlineMath math="1 - 3/\pi = 0.045"/>다. 직진 arc 22개 중 하나꼴로 잃는 셈이다. arc가 셀의
                        대각선보다 길면, 즉 <InlineMath math="\ell > \sqrt{2}\,\Delta_{xy}"/>이면 언제나 셀을 벗어난다.
                    </p>
                </>}
            />

            <h2>{t("Heuristics, Analytic Expansion, and Smoothing in the Paper", "논문의 heuristic, analytic expansion, smoothing")}</h2>
            <T
                en={<>
                    <p>
                        Dolgov et al. (2008) add three components to the basic search. <em>None of
                        them is implemented in this repository</em>, which uses the Euclidean
                        distance as heuristic and returns the arcs as they are found. They are
                        described here because a planner for a real vehicle normally needs them.
                    </p>
                    <p>
                        <strong>Two heuristics.</strong> The Euclidean distance ignores both the
                        turning constraint and the obstacles. The paper computes one lower bound for
                        each:
                    </p>
                </>}
                ko={<>
                    <p>
                        Dolgov et al.(2008)은 기본 탐색에 세 가지 요소를 더한다. <em>이 저장소에는 셋 다 구현되어 있지 않다.</em>{" "}
                        저장소는 Euclidean 거리를 heuristic으로 쓰고 찾은 arc를 그대로 반환한다. 실제 차량의 planner에는 보통 이
                        요소들이 필요하므로 여기서 설명한다.
                    </p>
                    <p>
                        <strong>두 가지 heuristic.</strong> Euclidean 거리는 회전 제약과 장애물을 모두 무시한다. 논문은 각각에
                        대한 하한을 따로 계산한다.
                    </p>
                </>}
            />
            <BlockMath math="h(x, y, \theta) \;=\; \max\bigl(\, h_{\text{nh}}(x, y, \theta),\;\; h_{\text{obs}}(x, y) \,\bigr)"/>
            <Terms items={[
                ["h_{\\text{nh}}", <T en={<><strong>non-holonomic-without-obstacles</strong>: length of the shortest path with the turn radius <InlineMath math="R_{\min}"/> to the goal pose, ignoring obstacles. It depends only on the pose relative to the goal, so it is computed once offline and stored in a table</>} ko={<><strong>non-holonomic-without-obstacles</strong>: 장애물을 무시하고, 회전 반경 <InlineMath math="R_{\min}"/>을 지키며 목표 pose까지 가는 최단 경로의 길이. 목표에 대한 상대 pose에만 의존하므로 오프라인에서 한 번 계산해 표로 저장한다</>}/>],
                ["h_{\\text{obs}}", <T en={<><strong>holonomic-with-obstacles</strong>: length of the shortest 2D path to the goal around the obstacles, ignoring the heading. It is computed by dynamic programming on the grid for each new goal or map</>} ko={<><strong>holonomic-with-obstacles</strong>: heading을 무시하고, 장애물을 피해 목표까지 가는 2D 최단 경로의 길이. 목표나 지도가 바뀔 때마다 grid 위에서 dynamic programming으로 계산한다</>}/>],
                ["\\max", t("the larger of two lower bounds is still a lower bound", "두 하한 중 큰 값도 하한이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        Each term solves a relaxed problem, one without obstacles and one without
                        the turning constraint. Removing a constraint can only shorten the shortest
                        path, so both terms are admissible, provided that every arc costs at least
                        its length. One caveat concerns <InlineMath math="h_{\text{obs}}"/>:
                        distances computed on an 8-connected grid exceed Euclidean distances by up
                        to 8.2% (see the Theta* page), so the discretised value can slightly
                        overestimate.
                    </p>
                    <p>
                        The two terms help in different places. <InlineMath math="h_{\text{nh}}"/>{" "}
                        prevents the search from approaching the goal with the wrong heading, and{" "}
                        <InlineMath math="h_{\text{obs}}"/> keeps it out of dead ends. In the
                        paper's example the Euclidean heuristic leads to 21,515 expanded nodes and{" "}
                        <InlineMath math="h_{\text{nh}}"/> to 1,465. In a scene with dead ends{" "}
                        <InlineMath math="h_{\text{nh}}"/> alone expands 68,730 nodes and the
                        combination 10,588.
                    </p>
                    <p>
                        <strong>Analytic expansion.</strong> Arcs of fixed length and curvature do
                        not end exactly at a prescribed pose, and close to the goal the search
                        spends many expansions on correcting small errors. Without obstacles the
                        shortest path between two poses is known in closed form. For forward motion
                        it consists of at most three pieces, each an arc of radius{" "}
                        <InlineMath math="R_{\min}"/> or a straight segment (Dubins, 1957). Reeds
                        and Shepp (1990) give the corresponding result with reversing. For one out
                        of every <InlineMath math="N"/> expanded nodes, the paper computes the
                        Reeds–Shepp path from that node to the goal and checks it against the map.
                        If it is free, it is added as a child that ends exactly at the goal pose.{" "}
                        <InlineMath math="N"/> decreases with the heuristic distance to the goal,
                        because the attempt fails too often far away.
                    </p>
                    <p>
                        <strong>Smoothing.</strong> The path found by the search contains
                        unnecessary turns, since only a few curvatures are available. The paper
                        improves the vertices <InlineMath math="\mathbf{x}_i = (x_i, y_i)"/> of the
                        path by minimising
                    </p>
                </>}
                ko={<>
                    <p>
                        각 항은 제약을 하나씩 뺀 문제의 해다. 하나는 장애물이 없고 하나는 회전 제약이 없다. 제약을 빼면 최단 경로는 짧아지기만 하므로,
                        모든 arc의 비용이 그 길이 이상이면 두 항 모두 admissible이다. 다만{" "}
                        <InlineMath math="h_{\text{obs}}"/>에는 주의할 점이 있다. 8-connected grid에서 계산한 거리는
                        Euclidean 거리보다 최대 8.2% 길다(Theta* 페이지 참고). 그래서 이산화한 값은 조금 과대평가할 수 있다.
                    </p>
                    <p>
                        두 항이 도움을 주는 곳은 서로 다르다. <InlineMath math="h_{\text{nh}}"/>는 잘못된 heading으로 목표에
                        접근하는 탐색을 막고, <InlineMath math="h_{\text{obs}}"/>는 막다른 곳에 들어가지 않게 한다. 논문의 예에서
                        확장한 노드는 Euclidean heuristic이 21,515개, <InlineMath math="h_{\text{nh}}"/>가
                        1,465개다. 막다른 곳이 있는 장면에서는 <InlineMath math="h_{\text{nh}}"/>만 쓰면 68,730개, 둘을
                        함께 쓰면 10,588개다.
                    </p>
                    <p>
                        <strong>Analytic expansion.</strong> 길이와 곡률이 고정된 arc로는 정해진 pose에 정확히 도착하지
                        못한다. 그래서 목표 근처에서 작은 오차를 고치느라 확장을 많이 하게 된다. 장애물이 없으면 두 pose 사이의 최단 경로를 닫힌 형태로
                        구할 수 있다. 전진만 할 때는 반경 <InlineMath math="R_{\min}"/>인 arc나 직선 구간이 많아야 세 개 이어진
                        형태다(Dubins, 1957). 후진까지 허용할 때의 결과는 Reeds and Shepp(1990)이 제시했다. 논문은 확장하는 노드{" "}
                        <InlineMath math="N"/>개 중 하나에서 목표까지의 Reeds–Shepp 경로를 계산해 지도와 충돌하는지 검사한다.
                        free이면 목표 pose에서 정확히 끝나는 child로 추가한다. 목표에서 멀면 대부분 실패하므로,{" "}
                        <InlineMath math="N"/>은 heuristic 거리가 줄어들수록 작아지게 한다.
                    </p>
                    <p>
                        <strong>Smoothing.</strong> 쓸 수 있는 곡률이 몇 개뿐이라 탐색으로 찾은 경로에는 불필요한 조향이 섞인다. 논문은
                        경로의 꼭짓점 <InlineMath math="\mathbf{x}_i = (x_i, y_i)"/>를 다음 식을 최소화하도록 조정한다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} w_\rho \sum_{i=1}^{N} \rho_V(\mathbf{x}_i) \;+\; w_o \sum_{i=1}^{N} \sigma_o\bigl(|\mathbf{x}_i - \mathbf{o}_i| - d_{\max}\bigr) \\[6pt] +\; w_\kappa \sum_{i=1}^{N-1} \sigma_\kappa\!\left( \frac{\Delta\phi_i}{|\Delta \mathbf{x}_i|} - \kappa_{\max} \right) \;+\; w_s \sum_{i=1}^{N-1} \bigl(\Delta \mathbf{x}_{i+1} - \Delta \mathbf{x}_i\bigr)^2 \end{gathered}"/>
            <Terms items={[
                ["\\mathbf{x}_i", <T en={<><InlineMath math="i"/>-th vertex of the path. <InlineMath math="\Delta \mathbf{x}_i = \mathbf{x}_i - \mathbf{x}_{i-1}"/> is the displacement at the vertex</>} ko={<>경로의 <InlineMath math="i"/>번째 꼭짓점. <InlineMath math="\Delta \mathbf{x}_i = \mathbf{x}_i - \mathbf{x}_{i-1}"/>은 그 꼭짓점의 변위다</>}/>],
                ["\\rho_V", t("Voronoi field, a value between 0 and 1 that is 1 at an obstacle and 0 midway between obstacles. It guides the path away from obstacles without closing narrow passages", "Voronoi field. 장애물에서 1, 장애물 사이의 한가운데에서 0인 0과 1 사이의 값이다. 좁은 통로를 막지 않으면서 경로를 장애물에서 떨어뜨린다")],
                ["\\mathbf{o}_i,\\ d_{\\max}", t("obstacle nearest to the vertex, and the distance below which it is penalised", "꼭짓점에서 가장 가까운 장애물과, 벌점을 주기 시작하는 거리")],
                ["\\Delta\\phi_i", t("change of direction at the vertex. Divided by the segment length it approximates the curvature", "꼭짓점에서의 방향 변화. 구간 길이로 나누면 곡률의 근사값이 된다")],
                ["\\kappa_{\\max}", <T en={<>largest allowed curvature, <InlineMath math="1/R_{\min}"/></>} ko={<>허용되는 최대 곡률 <InlineMath math="1/R_{\min}"/></>}/>],
                ["\\sigma_o,\\ \\sigma_\\kappa", t("penalty functions, quadratic in the paper, applied when the distance or curvature limit is violated", "거리나 곡률의 한계를 어길 때 적용하는 벌점 함수. 논문에서는 이차 함수를 쓴다")],
                ["w_\\rho,\\ w_o,\\ w_\\kappa,\\ w_s", t("weights of the four terms. The last term penalises unequal successive displacements and makes the path smooth", "네 항의 weight. 마지막 항은 이어진 변위의 차이에 벌점을 주어 경로를 매끄럽게 한다")],
            ]}/>
            <T
                en={<>
                    <p>
                        The minimisation uses conjugate gradients, starting from the path found by
                        the search. It is a local method: it keeps the route around the obstacles
                        that the search has chosen. The curvature limit is a penalty and not a hard
                        constraint, so the result has to be checked for collisions and curvature
                        again. A second optimisation then interpolates between the vertices at a
                        finer resolution.
                    </p>
                </>}
                ko={<>
                    <p>
                        최소화에는 conjugate gradient를 쓰고, 탐색이 찾은 경로에서 시작한다. 국소적인 방법이라 장애물의 어느 쪽으로 돌지는
                        탐색이 정한 대로 유지된다. 곡률 한계는 반드시 지켜야 하는 제약이 아니라 벌점이다. 그러므로 결과의 충돌과 곡률을 다시 검사해야 한다.
                        그다음 두 번째 최적화에서 꼭짓점 사이를 더 촘촘한 해상도로 보간한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Kinematically feasible</strong>: every path segment respects the
                        turn radius. The goal has a heading and is reached within position and
                        heading tolerances.</li>
                    <li><strong>Limited by resolution</strong>: each bin keeps only one pose, so the
                        path is not guaranteed to be the continuous optimum. If the bins or the
                        primitives are too coarse, the search can miss a path that exists.</li>
                    <li><strong>What is implemented here</strong>: the basic search of Dolgov et al.
                        with a Euclidean heuristic. The paper's non-holonomic and obstacle-aware
                        heuristics and its analytic Reeds–Shepp expansion toward the goal, which speed
                        up the search, are left out.</li>
                    <li><strong>Cost</strong>: the state space is 3D
                        (<InlineMath math="x \times y \times \theta"/>), so the search expands far more
                        nodes than a 2D grid search on the same map.</li>
                </ul>}
                ko={<ul>
                    <li><strong>kinematics적으로 주행 가능하다</strong>: 모든 경로 구간이 회전 반경을
                        지킨다. goal에는 heading이 있고, 위치와 heading의 허용 오차 안에 들어오면
                        도달한 것으로 본다.</li>
                    <li><strong>해상도에 제한된다</strong>: bin마다 pose를 하나만 남기므로 연속
                        공간의 최적 경로를 보장하지 않는다. bin이나 primitive가 너무 거칠면 존재하는
                        경로를 놓칠 수도 있다.</li>
                    <li><strong>여기 구현의 범위</strong>: Dolgov et al.의 기본 탐색에 Euclidean
                        heuristic을 쓴다. 논문에서 탐색을 가속하는 non-holonomic heuristic, 장애물을
                        고려한 heuristic, goal로 바로 잇는 Reeds–Shepp analytic expansion은 넣지
                        않았다.</li>
                    <li><strong>비용</strong>: 상태 공간이 3차원
                        (<InlineMath math="x \times y \times \theta"/>)이라 같은 맵의 2D grid
                        탐색보다 확장 수가 훨씬 많다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The algorithm is A* over bins, where each bin also stores a continuous state.
                    Collision checking samples each arc densely enough that consecutive footprint
                    discs overlap:
                </p>}
                ko={<p>
                    bin 위에서 A*를 돌리되 bin마다 연속 pose를 함께 저장한다. collision checking은
                    footprint disc가 서로 겹칠 만큼 arc를 촘촘히 나눠서 한다:
                </p>}
            />
            <Pseudocode code={`g[bin(start)] ← 0;  pose_of[bin(start)] ← start;  push with key h(start)
while OPEN is not empty:
    b ← pop_min(OPEN);  skip if closed;  close b
    p ← pose_of[b]                                             # 1
    if p is within goal tolerances (position and heading):     # 2
        return densified arcs start → p
    for each primitive (κ, ℓ, reverse?):
        sub-sample the arc from p; discard if any pose collides  # 3
        child ← arc endpoint;  b' ← bin(child);  skip if b' is closed
        cost ← |ℓ|·(reverse penalty?) + steer_penalty·|κ|·|ℓ|    # 4
        if g[b] + cost < g[b']:
            g[b'] ← g[b] + cost;  pose_of[b'] ← child            # 5
            push b' with key g[b'] + euclidean(child, goal)`}/>
            <T
                en={<ol>
                    <li>Expand the bin's <em>best continuous state</em>, not the bin center. Each arc
                        then starts where the previous one ended, so the whole path stays
                        drivable.</li>
                    <li>Test the goal with tolerances. A finite set of arcs almost never lands on one
                        particular continuous state, so being close enough in position and heading
                        counts as arrival.</li>
                    <li>The sample spacing is at most the footprint radius, so consecutive discs
                        overlap and a thin wall between samples is not missed.</li>
                    <li>Driving in reverse and steering both cost extra, so the planner prefers to
                        drive straight ahead when it can.</li>
                    <li>A bin is updated only by a cheaper route, and it then stores that route's
                        end pose.</li>
                </ol>}
                ko={<ol>
                    <li>bin의 중심이 아니라 bin에 저장된 <em>최선의 연속 pose</em>를 확장한다.
                        그래야 각 arc가 앞 arc의 끝에서 시작해 경로 전체가 주행 가능하다.</li>
                    <li>goal 검사에는 허용 오차를 둔다. 유한한 개수의 arc가 특정한 연속 pose에 꼭
                        맞게 닿는 일은 거의 없으므로, 위치와 heading이 충분히 가까우면 도달한 것으로
                        본다.</li>
                    <li>sample 간격을 footprint 반지름 이하로 잡아 이웃한 disc가 겹치게 한다. sample
                        사이에 있는 얇은 벽을 놓치지 않기 위해서다.</li>
                    <li>후진과 조향에는 비용이 더 든다. 그래서 planner는 가능하면 곧게 전진하는
                        경로를 고른다.</li>
                    <li>더 싼 경로가 나올 때만 bin을 갱신하고, 그 경로의 끝 pose를 저장한다.</li>
                </ol>}
            />

            <h2>{t("Worked Example", "손으로 따라가는 예제")}</h2>
            <T
                en={<>
                    <p>
                        The first expansion on the map open01 is computed here with the default
                        configuration: <InlineMath math="R_{\min} = 1"/> m, five curvatures{" "}
                        <InlineMath math="\kappa \in \{-1, -0.5, 0, 0.5, 1\}"/> per metre,{" "}
                        <InlineMath math="\ell = 0.5"/> m, <InlineMath math="\Delta_{xy} = 0.5"/> m,
                        72 heading bins of 5°, a steering penalty of 0.1, and no reverse. The start
                        is <InlineMath math="(0.75, 0.75, 0)"/> and the goal position{" "}
                        <InlineMath math="(9.25, 9.25)"/>. The start lies in bin{" "}
                        <InlineMath math="(1, 1, 0)"/> with <InlineMath math="h = 12.021"/>.
                    </p>
                    <p>
                        For <InlineMath math="\kappa = 1"/> the new heading is{" "}
                        <InlineMath math="0 + 1 \cdot 0.5 = 0.5"/> rad, or 28.6°. The position is{" "}
                        <InlineMath math="x' = 0.75 + (\sin 0.5 - \sin 0)/1 = 1.229"/> and{" "}
                        <InlineMath math="y' = 0.75 - (\cos 0.5 - \cos 0)/1 = 0.872"/>. The cost is{" "}
                        <InlineMath math="\ell + 0.1 \cdot |\kappa| \cdot \ell = 0.55"/>. The
                        heading bin is <InlineMath math="\lfloor 28.6° / 5° \rfloor = 5"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        open01 맵에서 첫 확장을 기본 설정으로 계산한다. <InlineMath math="R_{\min} = 1"/> m, 곡률은{" "}
                        <InlineMath math="\kappa \in \{-1, -0.5, 0, 0.5, 1\}"/>(1/m)의 다섯 가지,{" "}
                        <InlineMath math="\ell = 0.5"/> m, <InlineMath math="\Delta_{xy} = 0.5"/> m,
                        heading bin은 5° 간격으로 72개, 조향 벌점은 0.1이고 후진은 쓰지 않는다. 시작 pose는{" "}
                        <InlineMath math="(0.75, 0.75, 0)"/>, 목표 위치는{" "}
                        <InlineMath math="(9.25, 9.25)"/>다. 시작 pose는 bin{" "}
                        <InlineMath math="(1, 1, 0)"/>에 있고 <InlineMath math="h = 12.021"/>이다.
                    </p>
                    <p>
                        <InlineMath math="\kappa = 1"/>이면 새 heading은{" "}
                        <InlineMath math="0 + 1 \cdot 0.5 = 0.5"/> rad, 즉 28.6°다. 위치는{" "}
                        <InlineMath math="x' = 0.75 + (\sin 0.5 - \sin 0)/1 = 1.229"/>,{" "}
                        <InlineMath math="y' = 0.75 - (\cos 0.5 - \cos 0)/1 = 0.872"/>다. 비용은{" "}
                        <InlineMath math="\ell + 0.1 \cdot |\kappa| \cdot \ell = 0.55"/>이고, heading
                        bin은 <InlineMath math="\lfloor 28.6° / 5° \rfloor = 5"/>다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th><InlineMath math="\kappa"/></th><th><InlineMath math="(x', y')"/></th><th><InlineMath math="\theta'"/></th><th>bin</th><th><InlineMath math="g"/></th><th><InlineMath math="h"/></th><th><InlineMath math="f"/></th></tr>
                </thead>
                <tbody>
                <tr><td><InlineMath math="1"/></td><td>(1.229, 0.872)</td><td>0.50</td><td>(2, 1, 5)</td><td>0.550</td><td>11.598</td><td>12.148</td></tr>
                <tr><td><InlineMath math="0.5"/></td><td>(1.245, 0.812)</td><td>0.25</td><td>(2, 1, 2)</td><td>0.525</td><td>11.631</td><td>12.156</td></tr>
                <tr><td><InlineMath math="0"/></td><td>(1.250, 0.750)</td><td>0</td><td>(2, 1, 0)</td><td>0.500</td><td>11.673</td><td>12.173</td></tr>
                <tr><td><InlineMath math="-0.5"/></td><td>(1.245, 0.688)</td><td>−0.25</td><td>(2, 1, 69)</td><td>0.525</td><td>11.722</td><td>12.247</td></tr>
                <tr><td><InlineMath math="-1"/></td><td>(1.229, 0.628)</td><td>−0.50</td><td>(2, 1, 66)</td><td>0.550</td><td>11.776</td><td>12.326</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        All five children lie in the same position cell (2, 1), within 25 cm of each
                        other. They survive only because the bin includes the heading. The left turn
                        has the smallest <InlineMath math="f"/> and is expanded next, since the goal
                        lies up and to the left of the driving direction. Every key is larger than
                        the start's 12.021 because the arcs do not point straight at the goal and
                        steering costs extra.
                    </p>
                </>}
                ko={<>
                    <p>
                        다섯 child는 모두 같은 위치 셀 (2, 1)에 있고 서로 25 cm 안에 모여 있다. bin에 heading이 들어 있기 때문에
                        모두 남는다. 목표가 진행 방향의 왼쪽 위에 있으므로 왼쪽으로 도는 arc의 <InlineMath math="f"/>가 가장 작고, 이
                        child가 다음에 확장된다. key가 모두 시작 pose의 12.021보다 큰 것은 arc가 목표를 똑바로 향하지 않고 조향에 비용이
                        더 들기 때문이다.
                    </p>
                </>}
            />

            <h2>{t("Choosing the Resolution", "해상도 선택")}</h2>
            <T
                en={<>
                    <p>
                        The table shows the repository's planner on two 10 m × 10 m maps when one
                        parameter at a time is changed from the default. The cost includes the
                        steering penalty.
                    </p>
                </>}
                ko={<>
                    <p>
                        10 m × 10 m 맵 두 개에서 기본값에서 파라미터를 하나씩 바꾸며 저장소의 planner를 실행한 결과다. 비용에는 조향 벌점이
                        들어 있다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("change", "변경")}</th><th>{t("open01 cost", "open01 비용")}</th><th>{t("open01 expansions", "open01 확장")}</th><th>{t("maze01 cost", "maze01 비용")}</th><th>{t("maze01 expansions", "maze01 확장")}</th></tr>
                </thead>
                <tbody>
                <tr><td>{t("default", "기본값")}</td><td>12.33</td><td>541</td><td>15.58</td><td>1138</td></tr>
                <tr><td><InlineMath math="\Delta_{xy} = 0.25"/> m</td><td>12.23</td><td>988</td><td>14.43</td><td>2786</td></tr>
                <tr><td><InlineMath math="\Delta_{xy} = 1"/> m</td><td>13.88</td><td>300</td><td>{t("no path", "경로 없음")}</td><td>330</td></tr>
                <tr><td>{t("3 curvatures", "곡률 3개")}</td><td>13.20</td><td>421</td><td>22.65</td><td>2130</td></tr>
                <tr><td>{t("9 curvatures", "곡률 9개")}</td><td>12.20</td><td>542</td><td>14.46</td><td>1893</td></tr>
                <tr><td>{t("18 heading bins", "heading bin 18개")}</td><td>12.73</td><td>419</td><td>{t("no path", "경로 없음")}</td><td>1922</td></tr>
                <tr><td><InlineMath math="\ell = 0.75"/> m</td><td>12.23</td><td>273</td><td>15.68</td><td>641</td></tr>
                <tr><td><InlineMath math="\ell = 1.5"/> m</td><td>17.25</td><td>510</td><td>24.15</td><td>1073</td></tr>
                <tr><td><InlineMath math="R_{\min} = 2"/> m</td><td>12.74</td><td>975</td><td>{t("no path", "경로 없음")}</td><td>1454</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <ul>
                        <li>
                            <em>Coarse bins fail in narrow places.</em> With{" "}
                            <InlineMath math="\Delta_{xy} = 1"/> m or with 18 heading bins of 20°,
                            the search on maze01 ends without a path, although the default finds one
                            with the same vehicle. These are failures of completeness caused by
                            pruning.
                        </li>
                        <li>
                            <em>The failure at <InlineMath math="R_{\min} = 2"/> m is of a different
                            kind.</em> The vehicle itself is less agile, and a path may not exist.
                            The planner's output does not distinguish the two cases.
                        </li>
                        <li>
                            <em>Finer bins cost time.</em> Halving <InlineMath math="\Delta_{xy}"/>{" "}
                            multiplies the number of bins by 4. The expansions here grow by a factor
                            of 1.8 to 2.5, and the path becomes shorter.
                        </li>
                        <li>
                            <em>The arc length should exceed the cell diagonal.</em> With{" "}
                            <InlineMath math="\ell = 0.75 > 0.5\sqrt{2} = 0.707"/> the search needs
                            about half the expansions of the default at nearly the same cost. Arcs
                            that are too long, here 1.5 m, cannot follow the corridors and lengthen
                            the path.
                        </li>
                    </ul>
                    <p>
                        A practical procedure is to fix <InlineMath math="R_{\min}"/> and the
                        footprint from the vehicle, to choose <InlineMath math="\Delta_{xy}"/> well
                        below the narrowest passage width, to set <InlineMath math="\ell"/> slightly
                        above <InlineMath math="\sqrt{2}\,\Delta_{xy}"/>, and to choose the heading
                        bins so that the smallest non-zero <InlineMath math="|\kappa|\,\ell"/>{" "}
                        exceeds one bin. If the planner reports failure in a scene that should be
                        solvable, <InlineMath math="\Delta_{xy}"/> and{" "}
                        <InlineMath math="\Delta_\theta"/> are the first parameters to refine.
                    </p>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <em>bin이 거칠면 좁은 곳에서 실패한다.</em> <InlineMath math="\Delta_{xy} = 1"/> m이거나
                            heading bin이 20° 간격으로 18개이면 maze01에서 경로를 찾지 못하고 끝난다. 같은 차량으로 기본값에서는 경로가
                            나온다. pruning 때문에 완전성이 깨진 경우다.
                        </li>
                        <li>
                            <em><InlineMath math="R_{\min} = 2"/> m에서의 실패는 성격이 다르다.</em> 차량 자체가 덜
                            민첩해졌으므로 경로가 실제로 없을 수 있다. planner의 출력만으로는 두 경우를 구분할 수 없다.
                        </li>
                        <li>
                            <em>bin을 잘게 나누면 시간이 든다.</em> <InlineMath math="\Delta_{xy}"/>를 절반으로 줄이면
                            bin은 4배가 된다. 여기서 확장은 1.8–2.5배로 늘고 경로는 짧아진다.
                        </li>
                        <li>
                            <em>arc는 셀의 대각선보다 긴 편이 좋다.</em> <InlineMath math="\ell = 0.75 > 0.5\sqrt{2} = 0.707"/>이면 기본값의 절반쯤 되는 확장으로 비용이 거의 같은 경로를 찾는다. 1.5 m처럼 너무
                            긴 arc는 통로를 따라가지 못해 경로가 길어진다.
                        </li>
                    </ul>
                    <p>
                        실제로는 먼저 차량에서 <InlineMath math="R_{\min}"/>과 footprint를 정하고,{" "}
                        <InlineMath math="\Delta_{xy}"/>를 가장 좁은 통로의 폭보다 충분히 작게 잡는다.{" "}
                        <InlineMath math="\ell"/>은 <InlineMath math="\sqrt{2}\,\Delta_{xy}"/>보다 조금
                        크게, heading bin은 0이 아닌 가장 작은 <InlineMath math="|\kappa|\,\ell"/>이 bin 하나보다
                        크도록 정한다. 풀릴 만한 장면에서 실패가 보고되면 <InlineMath math="\Delta_{xy}"/>와{" "}
                        <InlineMath math="\Delta_\theta"/>를 가장 먼저 줄여 본다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The first figure shows the successor set of one pose. A larger minimum turn
                    radius makes the fan narrower. In the parking sandbox below it, the car has to
                    enter the bay <em>facing up</em>, a condition that a planner over (x, y) cells
                    cannot express. Changing the turn radius changes the approach, and blocking the
                    way in forces a different route. In the default layout the path is the same with
                    or without reverse. Drag the start next to the right edge of the lot, and there is
                    no path unless reverse is allowed.
                </p>}
                ko={<p>
                    첫 번째 그림은 pose 하나의 successor 집합이다. 최소 회전 반경을 키우면 부채꼴이
                    좁아진다. 그 아래 주차 sandbox에서는 차가 <em>위를 향한 채</em> 베이에
                    들어가야 한다. (x, y) 셀만 다루는 planner로는 표현할 수 없는 조건이다. 회전
                    반경을 바꾸면 진입 trajectory가 달라지고, 진입로를 막으면 다른 길로 돌아간다. 기본
                    배치에서는 후진을 켜든 끄든 경로가 같다. 시작점을 주차장 오른쪽 끝으로 옮기면
                    후진을 허용해야만 경로가 나온다.
                </p>}
            />
            <PrimitiveFan/>
            <HybridSandbox/>
            <TraceReplay vehicle algo="hybrid_astar" maps={["open01", "maze01"]} label={t(
                "Traces recorded from the repository's Hybrid A* demo on the benchmark maps. Dots are poses and the lines between them are arcs",
                "저장소의 Hybrid A* demo를 벤치마크 맵에서 실행해 기록한 trace. 점은 pose, 점을 잇는 선은 arc다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner has its own vehicle model (the primitives) and indexes its tables by
                    pose bin. The map only answers footprint collision queries.
                </p>}
                ko={<p>
                    planner가 차량 모델(primitive)을 직접 갖고 있고, 테이블은 pose bin을 key로
                    쓴다. 맵은 footprint 충돌 query에만 답한다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/hybrid_astar.py",
                            code: hybridPy,
                            href: `${REPO}/python/navigation/global_planning/search/hybrid_astar.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/hybrid_astar.cpp",
                            code: hybridCpp,
                            href: `${REPO}/cpp/src/global_planning/search/hybrid_astar.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete Hybrid A* implementation",
                    "Hybrid A* 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel,{" "}
                    <a href="https://ai.stanford.edu/~ddolgov/papers/dolgov_gpp_stair08.pdf"
                       target="_blank" rel="noopener noreferrer">
                        <em>Practical Search Techniques in Path Planning for Autonomous
                            Driving</em>
                    </a>,
                    AAAI Workshop on Search Techniques in AI and Robotics, 2008.
                </li>
                <li>
                    D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel,{" "}
                    <a href="https://doi.org/10.1177/0278364909359210" target="_blank"
                       rel="noopener noreferrer">
                        <em>Path Planning for Autonomous Vehicles in Unknown Semi-structured
                            Environments</em>
                    </a>,
                    The International Journal of Robotics Research, 2010.
                </li>
                <li>
                    J. A. Reeds, L. A. Shepp,{" "}
                    <a href="https://doi.org/10.2140/pjm.1990.145.367" target="_blank"
                       rel="noopener noreferrer">
                        <em>Optimal Paths for a Car That Goes Both Forwards and Backwards</em>
                    </a>,
                    Pacific Journal of Mathematics, 1990.
                </li>
                <li>
                    L. E. Dubins,{" "}
                    <a href="https://doi.org/10.2307/2372560" target="_blank"
                       rel="noopener noreferrer">
                        <em>On Curves of Minimal Length with a Constraint on Average Curvature, and with
                            Prescribed Initial and Terminal Positions and Tangents</em>
                    </a>,
                    American Journal of Mathematics, 79(3):497–516, 1957.
                </li>
            </ol>
        </>
    )
}

export default HybridAstar
