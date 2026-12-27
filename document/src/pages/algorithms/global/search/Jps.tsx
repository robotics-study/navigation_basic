import {T, useTr} from "../../../../libs/i18n";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import JpsSandbox from "../../../../components/panels/global/jps/JpsSandbox";
import jpsPy from "../../../../../../python/navigation/global_planning/search/jps.py?raw";
import jpsCpp from "../../../../../../cpp/src/global_planning/search/jps.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const Jps = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    On an open grid, much of what A* expands is redundant. Reordering the same moves
                    gives another path of identical cost, so the number of optimal staircase paths
                    between two points can grow exponentially with distance. A* expands nodes on many
                    of these equivalent paths. Jump Point Search (Harabor &amp; Grastien, 2011) removes
                    this symmetry using only the geometry of the grid. It needs no preprocessing and no
                    extra memory, finds paths of the same optimal cost, and often expands an order of
                    magnitude fewer nodes.
                </p>}
                ko={<p>
                    장애물이 드문 grid에서는 A* 확장의 상당 부분이 중복이다. 같은 이동의 순서만 바꿔도
                    비용이 똑같은 경로가 되므로, 두 점 사이의 최적 계단 경로는 거리에 따라 지수적으로
                    많아질 수 있다. A*는 이런 동치 경로 위의 노드를 여럿 확장한다. Jump Point
                    Search(Harabor &amp; Grastien, 2011)는 grid의 기하만 이용해 이 대칭을 없앤다.
                    전처리도 추가 메모리도 필요 없다. 최적 비용은 A*와 같고, 확장 수는 10분의 1
                    수준으로 줄어드는 경우가 많다.
                </p>}
            />

            <h2>{t("Path Symmetry", "Path symmetry")}</h2>
            <T
                en={<>
                    <p>
                        Among equivalent paths, JPS keeps only the <em>diagonal-first</em> path, which makes
                        its diagonal moves as early as possible. It prunes any neighbor that can be reached
                        from the parent without passing through the current node at no greater cost. The
                        neighbors that remain in open space are the <em>natural neighbors</em>. Next to an
                        obstacle corner, a neighbor that would otherwise be pruned must be kept, and it is
                        called a <em>forced neighbor</em>. The nodes where the search has to stop for this
                        reason are called <strong>jump points</strong>.
                    </p>
                    <p>
                        Instead of pushing eight neighbors, JPS <em>scans</em> each allowed direction in
                        a straight line. It skips over cells and stops only at the goal or at a cell
                        with a <em>forced neighbor</em>. This repository's grid forbids corner-cutting,
                        so a forced neighbor appears when an obstacle sits diagonally <em>behind</em> the
                        direction of travel and opens a side cell that can only be reached optimally by
                        turning here. A diagonal scan also probes both orthogonal directions after each
                        step. If either probe finds a jump point, the diagonal cell is itself a jump
                        point.
                    </p>
                </>}
                ko={<>
                    <p>
                        JPS는 동치 경로 가운데 대각 이동을 가능한 한 먼저 하는 <em>diagonal-first</em> path만 남긴다. 부모에서 현재 노드를 거치지
                        않고도 같거나 더 싼 비용으로 갈 수 있는 이웃은 pruning한다. 장애물이 없을 때 남는 이웃이 <em>natural neighbor</em>다.
                        장애물 모서리 옆에서는 원래 pruning될 이웃을 남겨야 하는 경우가 생기며, 이를 <em>forced neighbor</em>라 한다. 이 때문에
                        탐색이 멈춰야 하는 노드를 <strong>jump point</strong>라 부른다.
                    </p>
                    <p>
                        JPS는 이웃 여덟 개를 큐에 넣는 대신, 허용된 각 방향을 직선으로{" "}
                        <em>스캔</em>한다. 셀을 계속 건너뛰다가 목표나 <em>forced neighbor</em>가 있는
                        셀에서만 멈춘다. 이 저장소의 grid는 corner-cutting을 금지한다. 그래서 forced
                        neighbor는 진행 방향의 대각선 <em>뒤쪽</em>에 장애물이 있고, 여기서 꺾어야만
                        최적으로 갈 수 있는 옆 칸이 열릴 때 생긴다. 대각 스캔은 한 걸음마다 두 직교
                        방향도 스캔한다. 어느 쪽에서든 jump point가 나오면 그 대각 셀도 jump point가
                        된다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Same optimal cost as A*</strong>. Pruning removes only symmetric
                        duplicates, never every cheapest route (Harabor &amp; Grastien 2011 prove that
                        optimality is preserved).</li>
                    <li><strong>No preprocessing, no extra memory</strong>. Everything is derived
                        from single-cell occupancy checks at query time, so it works on maps that
                        change between queries.</li>
                    <li><strong>Far fewer expansions</strong>. The scans still visit cells, but
                        checking a cell is much cheaper than a queue insertion. In dense clutter the
                        advantage shrinks and expansions approach those of plain A*.</li>
                    <li><strong>Uniform-cost 8-connected grids only</strong>. The symmetry argument
                        does not hold with weighted cells or on arbitrary graphs.</li>
                </ul>}
                ko={<ul>
                    <li><strong>최적 비용이 A*와 같다.</strong> pruning은 대칭인 중복 경로만
                        제거하므로 최적 경로가 적어도 하나는 남는다 (Harabor &amp; Grastien 2011에
                        최적성 보존 증명이 있다).</li>
                    <li><strong>전처리도 추가 메모리도 없다.</strong> query할 때 셀 하나하나의 occupancy
                        만 확인하므로, query 사이에 바뀌는 맵에서도 동작한다.</li>
                    <li><strong>확장 수가 크게 준다.</strong> 스캔도 셀을 방문하지만, 셀 하나를
                        확인하는 비용은 큐 삽입보다 훨씬 싸다. 장애물이 빽빽하면 이점이 줄어 확장 수가
                        A*에 가까워진다.</li>
                    <li><strong>균일 비용 8-connected grid 전용</strong>이다. 셀마다 가중치가 있거나
                        일반 그래프이면 대칭 논증이 성립하지 않는다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The outer loop is the same as A*, and only the successor generation changes. The
                    start node has no incoming direction, so it scans all eight:
                </p>}
                ko={<p>
                    바깥 루프는 A*와 같고 successor를 만드는 부분만 다르다. 시작 노드는 들어온 방향이
                    없으므로 여덟 방향을 모두 스캔한다:
                </p>}
            />
            <Pseudocode code={`successors(u):
    for each direction d allowed by how u was reached:        # 1
        jp ← scan(u, d)                                       # 2
        if jp exists:  yield (jp, octile(u, jp))

scan(u, d):
    step from u along d while the move is legal:
        if cell = goal:  return cell                          # 3
        if straight d and an obstacle sits diagonally behind, # 4
           opening a free side cell:  return cell
        if diagonal d and (scan(cell, d_horizontal) or        # 5
                           scan(cell, d_vertical)):  return cell
    return none                                               # dead end`}/>
            <T
                en={<ol>
                    <li>Direction pruning. After a straight move, only the continuation and any forced
                    neighbors are allowed. After a diagonal move, the continuation and its
                        two orthogonal components are allowed. This keeps only diagonal-first paths.</li>
                    <li>One scan replaces many queue operations with a straight walk over cells.</li>
                    <li>The goal always ends a scan, because it must be reachable as a jump
                        target.</li>
                    <li>The forced-neighbor rule, in its no-corner-cutting variant. A turn is only
                        ever needed just past an obstacle corner.</li>
                    <li>Diagonal scans call straight scans, one level deep. A diagonal cell from which
                        a straight scan finds a jump point is where the path may have to branch.</li>
                </ol>}
                ko={<ol>
                    <li>방향 pruning. 직선 이동 뒤에는 같은 방향과 forced neighbor만 허용한다. 대각 이동
                        뒤에는 같은 방향과 두 직교 성분만 허용한다. 이 규칙으로 diagonal-first path만 남는다.</li>
                    <li>스캔 한 번이 여러 번의 큐 연산을 직선 순회로 대신한다.</li>
                    <li>목표에 닿으면 스캔은 항상 멈춘다. 목표도 jump 대상이 되어야 하기 때문이다.</li>
                    <li>forced neighbor 규칙(no-corner-cutting 변형). 꺾어야 하는 곳은 장애물
                        모서리를 막 지난 지점뿐이다.</li>
                    <li>대각 스캔은 직선 스캔을 한 단계만 호출한다. 직선 스캔에서 jump point가
                        발견되는 대각 셀이 경로가 갈라질 수 있는 지점이다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    An open hall has many symmetric paths. Turn on the overlay of A* expansions to compare. The gray
                    region is every cell A* expands, and the indigo dots are the cells JPS expands. The
                    long straight tree edges are jumps, and most of them end next to obstacle corners.
                    If you add more obstacles, the two counts get closer, because dense maps have
                    little symmetry.
                </p>}
                ko={<p>
                    넓은 홀에는 대칭 경로가 많다. A* 확장 영역 overlay를 켜서 비교할 수 있다. 회색 영역이 A*가
                    확장하는 셀이고 남색 점이 JPS가 확장하는 셀이다. 길게 뻗은 트리 선은 jump이며,
                    대부분 장애물 모서리 옆에서 끝난다. 장애물을 더 그리면 두 수치가 가까워진다.
                    빽빽한 맵에는 대칭 경로가 적기 때문이다.
                </p>}
            />
            <JpsSandbox/>
            <TraceReplay algo="jps" maps={["open01", "maze01"]} label={t(
                "Traces recorded from the repository's JPS demo. It expands 8 nodes on each map, where A* expands 71 (open01) and 108 (maze01)",
                "저장소의 JPS demo를 실행해 기록한 trace. 두 맵에서 각각 8개 노드를 확장한다. A*는 71개(open01), 108개(maze01)를 확장한다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation is the A* loop plus <code>scan</code> and the direction
                    pruning. The cost of a successor edge is the octile distance of the whole jump, not
                    of a single step.
                </p>}
                ko={<p>
                    구현은 A* 루프에 <code>scan</code>과 방향 pruning을 더한 것이다. successor edge의
                    비용은 한 스텝이 아니라 jump 전체의 octile 거리다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/jps.py",
                            code: jpsPy,
                            href: `${REPO}/python/navigation/global_planning/search/jps.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/jps.cpp",
                            code: jpsCpp,
                            href: `${REPO}/cpp/src/global_planning/search/jps.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete JPS implementation",
                    "JPS 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    D. Harabor, A. Grastien,{" "}
                    <a href="https://doi.org/10.1609/aaai.v25i1.7994" target="_blank"
                       rel="noopener noreferrer">
                        <em>Online Graph Pruning for Pathfinding on Grid Maps</em>
                    </a>,
                    AAAI Conference on Artificial Intelligence, 2011.
                </li>
                <li>
                    D. Harabor, A. Grastien,{" "}
                    <a href="https://cdn.aaai.org/ojs/13593/13593-52-17111-1-2-20201228.pdf"
                       target="_blank" rel="noopener noreferrer">
                        <em>Improving Jump Point Search</em>
                    </a>,
                    International Conference on Automated Planning and Scheduling (ICAPS), 2014.
                </li>
            </ol>
        </>
    )
}

export default Jps
