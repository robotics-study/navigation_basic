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
            </ol>
        </>
    )
}

export default HybridAstar
