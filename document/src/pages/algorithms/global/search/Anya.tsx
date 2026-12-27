import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import CornerTurn from "../../../../components/panels/global/anya/CornerTurn";
import AnyaSandbox from "../../../../components/panels/global/anya/AnyaSandbox";
import {runAnyaFull} from "../../../../libs/algorithms/anya";
import anyaPy from "../../../../../../python/navigation/global_planning/search/anya.py?raw";
import anyaCpp from "../../../../../../cpp/src/global_planning/search/anya.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Anya = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Theta* and Visibility A* can both miss the true shortest path, because they only
                    turn at cell centres. Anya (Harabor, Grastien, Öz &amp; Aksakalli, 2016) removes
                    that restriction. Its turning points are <em>grid corners</em>, the lattice points
                    where obstacle boundaries bend. Instead of enumerating cells, it sweeps visible
                    intervals row by row. It returns the exact Euclidean shortest any-angle path.
                </p>}
                ko={<p>
                    Theta*와 Visibility A*는 셀 중심에서만 꺾이므로 실제 최단 경로를 놓칠 수 있다.
                    Anya(Harabor, Grastien, Öz &amp; Aksakalli, 2016)는 이 제약을 없앤다. turning
                    point를 장애물 경계가 꺾이는 grid point, 즉 <em>grid corner</em>에 둔다. 셀을 하나씩
                    열거하지 않고, 보이는 구간(interval)을 행 단위로 sweep 한다. 그 결과 유클리드
                    거리 기준으로 가장 짧은 any-angle 경로를 찾는다.
                </p>}
            />

            <h2>{t("Turning at Corners", "모서리에서 꺾는다")}</h2>
            <T
                en={<>
                    <p>
                        A path is <em>taut</em> when it cannot be shortened by straightening it at any of
                        its turning points. A shortest path is always taut, and a taut path turns only where
                        an obstacle blocks the straightening, that is, at <em>convex obstacle corners</em>. On a grid map those
                        corners are lattice points, integer <InlineMath math="(x, y)"/> vertices where
                        free and blocked cells meet. No cell centre sits on a corner, so a path limited
                        to cell centres is usually slightly longer.
                    </p>
                    <p>
                        The vertex set we need is therefore the start, the goal, and the obstacle
                        corners. Anya searches this set with A*, ordered by
                    </p>
                    <BlockMath math="f(r) \;=\; g(r) + \lVert r - \text{goal} \rVert"/>
                    <Terms items={[
                        ["r", <><strong>the new node type</strong>: a root, which is an obstacle corner (or the start) and not a cell</>],
                        ["g(r)", <>Euclidean length of the shortest start→<InlineMath math="r"/> polyline found so far</>],
                        ["\\lVert r - \\text{goal} \\rVert", "straight-line distance to the goal: admissible, since no path is shorter than the straight line"],
                    ]}/>
                    <p>
                        Anya differs from a plain corner-graph search in{" "}
                        <em>how successors are generated</em>. It does not test every pair of corners
                        for visibility. An expansion covers the region visible from the root one row at a time, as contiguous{" "}
                        <em>intervals</em>, projecting each interval to the next row and splitting it at
                        obstacle walls. Only corners inside these intervals become successors.
                    </p>
                </>}
                ko={<>
                    <p>
                        어느 turning point에서도 펴서 더 짧게 만들 수 없는 경로를 <em>taut</em> path라 한다. 최단 경로는 항상 taut하다.
                        taut path는 장애물 때문에 더 펴지지 않는 지점, 즉 <em>convex한 장애물 모서리</em>에서만 꺾인다. grid 맵에서 그
                        모서리는 free 셀과 blocked 셀이 만나는 정수 <InlineMath math="(x, y)"/>{" "}
                        grid point다. 셀 중심은 모서리 위에 있지 않으므로, 셀 중심만 쓰는 planner의 경로는
                        대개 조금 더 길다.
                    </p>
                    <p>
                        따라서 필요한 vertex는 시작, 목표, 장애물 모서리다. Anya는 이 집합을 A*로
                        탐색하며, 다음 값을 우선순위로 쓴다:
                    </p>
                    <BlockMath math="f(r) \;=\; g(r) + \lVert r - \text{goal} \rVert"/>
                    <Terms items={[
                        ["r", <><strong>새로운 노드 타입</strong>: root. 셀이 아니라 장애물 모서리(또는 시작점)다</>],
                        ["g(r)", <>지금까지 찾은 가장 짧은 시작→<InlineMath math="r"/> polyline의 유클리드 길이</>],
                        ["\\lVert r - \\text{goal} \\rVert", "목표까지의 직선거리. 직선보다 짧은 경로는 없으므로 admissible이다"],
                    ]}/>
                    <p>
                        Anya는 <em>successor를 만드는 방식</em>에서 단순한 corner graph 탐색과 다르다.
                        모든 모서리 쌍의 가시성을 검사하지 않는다. 확장할 때 root에서 보이는 영역을 행
                        단위의 연속된 <em>interval</em>로 sweep 한다. interval을 다음 행으로 projection하고
                        장애물 벽에서 나눈다. 이 interval 안에 있는 모서리만 successor가 된다.
                    </p>
                </>}
            />
            <CornerTurn/>

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Truly optimal</strong>: returns the Euclidean shortest any-angle path
                        (proof sketch below). It is the first planner in this section with that
                        guarantee. On every instance, Anya ≤ Visibility A* ≤ Theta* in path cost.</li>
                    <li><strong>Complete</strong>: the start's free component has finitely many
                        corners, and an unreachable goal is detected when the frontier empties.</li>
                    <li><strong>Cost</strong>: only corners are expanded, so expansions are few, but
                        each one runs an interval sweep across the map. As in Visibility A*, queue work
                        is replaced by geometric computation.</li>
                    <li><strong>No tuning parameter</strong>: the only parameter is a floating-point
                        tolerance for the corner test and the test for passing between two diagonal blocked cells. It is not meant to affect
                        optimality.</li>
                    <li>This repository uses corners as the search nodes and the interval sweep for
                        successor generation. The paper's Anya uses (interval, root) pairs as the nodes,
                        so it does not even need to enumerate all the corners a root can see.</li>
                </ul>}
                ko={<ul>
                    <li><strong>실제 최적</strong>: 유클리드 거리 기준으로 가장 짧은 any-angle 경로를
                        반환한다 (아래 증명 스케치). 이 섹션에서 이 보장이 있는 첫 planner다. 어떤
                        문제에서든 경로 비용은 Anya ≤ Visibility A* ≤ Theta*다.</li>
                    <li><strong>완전</strong>: 시작점이 속한 free 성분의 모서리는 유한하다. 도달할 수
                        없는 목표는 frontier가 비었을 때 알 수 있다.</li>
                    <li><strong>비용</strong>: 모서리만 확장하므로 확장 수가 적다. 대신 확장할 때마다
                        맵을 가로질러 interval sweep을 한다. Visibility A*처럼 큐 연산을 줄이고 기하
                        계산을 늘린 셈이다.</li>
                    <li><strong>튜닝할 파라미터가 없다</strong>: 유일한 파라미터는 모서리 판정과 대각으로 맞닿은 blocked 셀 사이의 통과 판정에 쓰는
                    부동소수점 허용오차다. 최적성에 영향을 주려고 둔 값이 아니다.</li>
                    <li>이 저장소의 구현은 모서리를 탐색 노드로 삼고, interval sweep은 successor를
                        만드는 데 쓴다. 논문의 Anya는 (interval, root) 쌍을 노드로 삼으므로, root에서
                        보이는 모서리를 모두 열거할 필요도 없다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The search is A* over corner roots. The main difference is the successor sweep,
                    which projects the visible intervals away from the root one row at a time:
                </p>}
                ko={<p>
                    corner root 위에서 A*를 돌린다. 특징은 successor sweep이다. root에서 보이는 interval을 한 행씩 바깥쪽으로
                    projection한다:
                </p>}
            />
            <Pseudocode code={`g[start] ← 0;  push start with key h(start)
while OPEN is not empty:
    r ← pop_min(OPEN);  skip if settled
    if f(r) ≥ best goal cost found:  return that path            # 1
    settle r
    if segment r → goal is clear:  update best goal cost         # 2
    for each sweep direction (up, down):
        I ← visible intervals of the adjacent row                # 3
        while I is not empty:
            collect obstacle corners inside I as successors      # 4
            project I to the next row; split at walls            # 5
    also walk r's own row to its flat corner successors          # 6
    for each successor corner c:
        relax g[c] ← min(g[c], g[r] + euclidean(r, c))`}/>
            <T
                en={<ol>
                    <li>The goal is not a corner. The loop stops when no root in the queue can beat the
                        best complete path found so far. This is the usual A* stopping rule, adapted to
                        a goal reached by a final straight segment.</li>
                    <li>If a settled corner can see the goal, one straight segment completes a
                        candidate path.</li>
                    <li>An interval is a maximal visible run of a row. The first intervals lie on the row
                    just above (or below) the root.</li>
                    <li>Only corners inside the visible region become successors. There is no need to
                        test line of sight for every pair of corners on the map.</li>
                    <li>The interval is projected to the next row along the rays from the root through
                        its endpoints. Walls split it, the parts hidden behind them are removed, and the
                        sweep ends when no interval is left.</li>
                    <li>Corners on the root's own row are reached by a horizontal segment, and the
                        row-by-row sweep does not cover them. They are found separately by walking along
                        the row.</li>
                </ol>}
                ko={<ol>
                    <li>목표는 모서리가 아니다. 그래서 큐에 남은 어떤 root도 지금까지 찾은 완성 경로보다
                        짧아질 수 없을 때 루프를 멈춘다. 일반적인 A* 종료 규칙을, 마지막에 직선 구간으로
                        목표에 닿는 경우에 맞춘 것이다.</li>
                    <li>settle 된 모서리에서 목표가 보이면 직선 구간 하나를 더해 후보 경로를
                        완성한다.</li>
                    <li>interval은 한 행에서 이어져 보이는 최대 구간이다. 첫 interval은 root 바로 위(또는 아래) 행에 있다.</li>
                    <li>보이는 영역 안의 모서리만 successor가 된다. 맵에 있는 모든 모서리 쌍의 line of
                        sight를 검사할 필요가 없다.</li>
                    <li>interval은 root에서 양 끝점으로 뻗은 광선을 따라 다음 행으로 projection된다. 벽을 만나면 나뉘고, 벽에 가려진 부분은 빠진다.
                    남은 interval이 없으면 sweep이 끝난다.</li>
                    <li>root와 같은 행에 있는 모서리는 수평 구간으로 닿으며, 행 단위 sweep에는 포함되지
                        않는다. 그래서 행을 따라가며 따로 찾는다.</li>
                </ol>}
            />
            <Proof title={t("Why corners suffice (taut-path argument)", "모서리만으로 충분한 이유 (taut path 논증)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Let <InlineMath math="\pi"/> be a shortest
                            path, and suppose it has an interior bend point <InlineMath math="b"/> that
                            is <em>not</em> a convex obstacle corner. Take points{" "}
                            <InlineMath math="u, v"/> on <InlineMath math="\pi"/> just before and
                            after <InlineMath math="b"/>.
                        </p>
                        <BlockMath math="\lVert u - v \rVert \;\overset{\triangle}{<}\; \lVert u - b \rVert + \lVert b - v \rVert \quad \text{and} \quad \overline{uv} \text{ is collision-free for } u, v \text{ close enough}"/>
                        <Terms items={[
                            ["\\pi,\\ b", <>a shortest path and one of its bend points; <InlineMath math="b"/> assumed <em>not</em> to be an obstacle corner</>],
                            ["u,\\ v", <>points of <InlineMath math="\pi"/> just before / after <InlineMath math="b"/></>],
                            ["\\overline{uv}", <>the straight shortcut replacing <InlineMath math="u \to b \to v"/>: nothing blocks it near a non-corner bend</>],
                        ]}/>
                        <p>
                            Replacing <InlineMath math="u \to b \to v"/> with{" "}
                            <InlineMath math="\overline{uv}"/> shortens <InlineMath math="\pi"/>, a
                            contradiction. So every bend of a shortest path is a convex obstacle
                            corner, and it is enough to search start ∪ corners ∪ goal.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 최단 경로 <InlineMath math="\pi"/>에 convex한 장애물
                            모서리가 <em>아닌</em> 내부 꺾임점 <InlineMath math="b"/>가 있다고 하자.{" "}
                            <InlineMath math="\pi"/> 위에서 <InlineMath math="b"/> 직전과 직후의
                            점 <InlineMath math="u, v"/>를 잡으면 다음이 성립한다.
                        </p>
                        <BlockMath math="\lVert u - v \rVert \;\overset{\triangle}{<}\; \lVert u - b \rVert + \lVert b - v \rVert \quad \text{이고} \quad u, v \text{가 충분히 가까우면 } \overline{uv} \text{는 충돌이 없다}"/>
                        <Terms items={[
                            ["\\pi,\\ b", <>최단 경로와 그 꺾임점. <InlineMath math="b"/>는 장애물 모서리가 <em>아니라고</em> 가정한다</>],
                            ["u,\\ v", <><InlineMath math="\pi"/> 위에서 <InlineMath math="b"/> 직전 / 직후의 점</>],
                            ["\\overline{uv}", <><InlineMath math="u \to b \to v"/>를 대신하는 직선. 모서리가 아닌 꺾임점 근처에는 이 직선을 막는 것이 없다</>],
                        ]}/>
                        <p>
                            <InlineMath math="u \to b \to v"/>를 <InlineMath math="\overline{uv}"/>로
                            바꾸면 <InlineMath math="\pi"/>가 짧아지므로 모순이다. 따라서 최단 경로는
                            convex한 장애물 모서리에서만 꺾이고, 시작 ∪ 모서리 ∪ 목표만 탐색하면
                            충분하다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The first figure compares turning at a corner with turning at a cell centre. In the
                    sandbox, the red path turns at the corners of the block, and the costs of the three
                    any-angle planners on the same problem are shown together. The replay below is the
                    repository demo on the benchmark maps. Anya expands 4 roots on open01 and 38 on
                    maze01, where A* expands 71 and 108 cells.
                </p>}
                ko={<p>
                    첫 번째 figure는 모서리에서 꺾을 때와 셀 중심에서 꺾을 때를 비교한다. sandbox에서는
                    빨간 경로가 블록의 모서리에서 꺾인다. 같은 문제에서 any-angle planner 세 가지의
                    비용도 함께 표시된다. 아래 replay는 저장소 demo를 벤치마크 맵에서 실행한 것이다.
                    Anya는 open01에서 root 4개, maze01에서 38개를 확장한다. 같은 맵에서 A*는 셀을 71개,
                    108개 확장한다.
                </p>}
            />
            <AnyaSandbox/>
            <TraceReplay algo="anya" maps={["open01", "maze01"]}
                         truePathOf={(map, start, goal, params) => runAnyaFull({
                             map, start, goal,
                             vertexEpsilon: typeof params?.vertex_epsilon === "number"
                                 ? params.vertex_epsilon : 1e-9,
                         }).geometry}
                         label={t(
                             "Traces recorded from the repository's Anya demo. Only the start and corner points are expanded, so few nodes are closed",
                             "저장소의 Anya demo를 실행해 기록한 trace. 시작점과 모서리 점만 확장하므로 closed 노드가 적다",
                         )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The corner geometry (segment clearance, interval projection, splitting) is implemented
                    alongside the A* loop. Occupancy is read only from the set of cells reachable from the
                    start.
                </p>}
                ko={<p>
                    corner 기하(선분 통과 검사, interval projection, 분할)를 A* 루프와 함께 구현했다.
                    occupancy는 시작점에서 도달할 수 있는 셀 집합으로만 판단한다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/anya.py",
                            code: anyaPy,
                            href: `${REPO}/python/navigation/global_planning/search/anya.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/anya.cpp",
                            code: anyaCpp,
                            href: `${REPO}/cpp/src/global_planning/search/anya.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete Anya implementation",
                    "Anya 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    D. Harabor, A. Grastien, D. Öz, V. Aksakalli,{" "}
                    <a href="https://doi.org/10.1613/jair.5007" target="_blank"
                       rel="noopener noreferrer">
                        <em>Optimal Any-Angle Pathfinding In Practice</em>
                    </a>,
                    Journal of Artificial Intelligence Research, 2016.
                </li>
                <li>
                    D. Harabor, A. Grastien,{" "}
                    <a href="https://doi.org/10.1609/icaps.v23i1.13609" target="_blank"
                       rel="noopener noreferrer">
                        <em>An Optimal Any-Angle Pathfinding Algorithm</em>
                    </a>,
                    International Conference on Automated Planning and Scheduling, 2013.
                </li>
                <li>
                    T. Lozano-Pérez, M. A. Wesley,{" "}
                    <a href="https://doi.org/10.1145/359156.359164" target="_blank"
                       rel="noopener noreferrer">
                        <em>An Algorithm for Planning Collision-Free Paths Among Polyhedral
                            Obstacles</em>
                    </a>,
                    Communications of the ACM, 1979.
                </li>
            </ol>
        </>
    )
}

export default Anya
