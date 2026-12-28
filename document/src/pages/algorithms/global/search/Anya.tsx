import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import ExampleGrid from "../../../../components/panels/global/ExampleGrid";
import Proof from "../../../../components/Proof";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import CornerTurn from "../../../../components/panels/global/anya/CornerTurn";
import AnyaSandbox from "../../../../components/panels/global/anya/AnyaSandbox";
import {runAnyaFull} from "../../../../libs/algorithms/anya";
import anyaPy from "../../../../../../python/navigation/global_planning/search/anya.py?raw";
import anyaCpp from "../../../../../../cpp/src/global_planning/search/anya.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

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
                        The map is a grid of free and blocked cells, and the plane is given
                        coordinates <InlineMath math="(x, y)"/> in which cell{" "}
                        <InlineMath math="(r, c)"/> is the square{" "}
                        <InlineMath math="[c, c+1] \times [r, r+1]"/>. The path is any continuous
                        curve from the centre of the start cell to the centre of the goal cell that
                        stays out of the interiors of blocked cells and does not pass between two
                        blocked cells that touch only at a corner. It may touch obstacle corners and
                        edges. The quantity to minimise is the Euclidean length. This is the
                        shortest-path problem in the plane, with no restriction to grid edges or
                        cell centres.
                    </p>
                </>}
                ko={<>
                    <p>
                        지도는 free 셀과 막힌 셀로 이루어진 grid다. 평면에 좌표 <InlineMath math="(x, y)"/>를 주어 셀{" "}
                        <InlineMath math="(r, c)"/>를 정사각형{" "}
                        <InlineMath math="[c, c+1] \times [r, r+1]"/>로 나타낸다. 경로는 시작 셀의 중심에서 목표 셀의
                        중심까지 가는 연속 곡선이면 된다. 막힌 셀의 내부에 들어가지 않고, 모서리만 맞닿은 두 막힌 셀 사이를 지나지 않아야 한다. 장애물의
                        모서리와 변에 닿는 것은 허용한다. 최소화할 값은 Euclidean 길이다. grid edge나 셀 중심이라는 제한이 없는, 평면의 최단
                        경로 문제 그대로다.
                    </p>
                </>}
            />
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

            <h2>{t("Intervals, Roots, and Projection", "Interval, root, projection")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Search nodes in the paper.</strong> A node of Anya is a pair{" "}
                        <InlineMath math="(I, r)"/>. The <em>interval</em> <InlineMath math="I"/> is
                        a set of contiguous points on one grid row, split so that obstacle corners
                        occur only at its endpoints. The <em>root</em> <InlineMath math="r"/> is the
                        last turning point of the path, and every point of <InlineMath math="I"/> is
                        visible from <InlineMath math="r"/>. One node thus stands for infinitely
                        many partial paths, one to each point <InlineMath math="p \in I"/>, all with
                        the same last turning point.
                    </p>
                    <p>
                        <strong>Projection.</strong> To move to the next row, the rays from{" "}
                        <InlineMath math="r"/> through the ends of the interval are extended. For{" "}
                        <InlineMath math="r = (r_x, r_y)"/> and a point{" "}
                        <InlineMath math="(x_0, y_0)"/> of the current row, similar triangles give
                        the point at which the ray meets the row <InlineMath math="y'"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>논문의 탐색 노드.</strong> Anya의 노드는 쌍 <InlineMath math="(I, r)"/>이다.{" "}
                        <em>interval</em> <InlineMath math="I"/>는 한 grid 행 위에서 이어진 점들의 집합이며, 장애물
                        모서리가 양 끝에만 오도록 나눈다. <em>root</em> <InlineMath math="r"/>은 경로가 마지막으로 꺾인 점이고,{" "}
                        <InlineMath math="I"/>의 모든 점은 <InlineMath math="r"/>에서 보인다. 따라서 노드 하나가 마지막
                        꺾임점이 같은 무한히 많은 부분 경로를 나타낸다. <InlineMath math="I"/>의 점{" "}
                        <InlineMath math="p"/>마다 경로가 하나씩 있다.
                    </p>
                    <p>
                        <strong>Projection.</strong> 다음 행으로 넘어갈 때는 <InlineMath math="r"/>에서
                        interval의 양 끝을 지나는 ray를 연장한다. <InlineMath math="r = (r_x, r_y)"/>이고 현재 행의 점이{" "}
                        <InlineMath math="(x_0, y_0)"/>일 때, ray가 행 <InlineMath math="y'"/>와 만나는 점은
                        삼각형의 닮음에서 나온다.
                    </p>
                </>}
            />
            <BlockMath math="x' \;=\; r_x + (x_0 - r_x)\,\frac{y' - r_y}{y_0 - r_y}"/>
            <Terms items={[
                ["x'", <T en={<><strong>new term:</strong> <InlineMath math="x"/> coordinate at which the ray from <InlineMath math="r"/> through <InlineMath math="(x_0, y_0)"/> meets the next row</>} ko={<><strong>새로 추가된 항.</strong> <InlineMath math="r"/>에서 <InlineMath math="(x_0, y_0)"/>을 지나는 ray가 다음 행과 만나는 <InlineMath math="x"/> 좌표</>}/>],
                ["r_x,\\ r_y", t("coordinates of the root", "root의 좌표")],
                ["x_0,\\ y_0", <T en={<>an endpoint of the interval on the current row, with <InlineMath math="y_0 \ne r_y"/></>} ko={<>현재 행에 있는 interval의 끝점. <InlineMath math="y_0 \ne r_y"/>다</>}/>],
                ["y'", <T en={<>the next row, <InlineMath math="y_0 + 1"/> or <InlineMath math="y_0 - 1"/> away from the root</>} ko={<>root에서 멀어지는 다음 행. <InlineMath math="y_0 + 1"/> 또는 <InlineMath math="y_0 - 1"/>이다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The projected range is intersected with the free cells between the two rows.
                        A blocked cell splits it, and the part whose rays pass through the blocked
                        cell is removed. Between two adjacent rows the only possible obstructions
                        are the vertical sides of blocked cells, so this step computes the visible
                        part of the next row exactly.
                    </p>
                    <p>
                        <strong>Successors.</strong> The points of the next row fall into two
                        groups.
                    </p>
                    <ul>
                        <li>
                            <em>Observable successors</em> are visible from <InlineMath math="r"/>{" "}
                            through <InlineMath math="I"/>. They keep the root:{" "}
                            <InlineMath math="(I', r)"/>.
                        </li>
                        <li>
                            <em>Non-observable successors</em> lie behind an obstacle corner. If an
                            endpoint <InlineMath math="b"/> of <InlineMath math="I"/> is an obstacle
                            corner, a taut path can turn there, and the points that become reachable
                            by this turn form an interval with the new root <InlineMath math="b"/>.
                            The cost of the new root is{" "}
                            <InlineMath math="g(b) = g(r) + \lVert r - b \rVert"/>.
                        </li>
                    </ul>
                    <p>
                        <strong>Evaluating a node.</strong> The value of a node must not exceed the
                        length of any path through it, so it is the minimum over the interval:
                    </p>
                </>}
                ko={<>
                    <p>
                        projection한 범위와 두 행 사이의 free 셀의 교집합을 구한다. 막힌 셀이 있으면 범위가 나뉘고, ray가 막힌 셀을 지나는
                        부분은 빠진다. 이웃한 두 행 사이에서 시야를 막을 수 있는 것은 막힌 셀의 세로 변뿐이므로, 이 과정으로 다음 행에서 보이는 부분을
                        정확히 구할 수 있다.
                    </p>
                    <p>
                        <strong>Successor.</strong> 다음 행의 점은 두 부류로 나뉜다.
                    </p>
                    <ul>
                        <li>
                            <em>observable successor</em>는 <InlineMath math="r"/>에서{" "}
                            <InlineMath math="I"/>를 통해 보이는 점들이다. root가 그대로 유지되어{" "}
                            <InlineMath math="(I', r)"/>이 된다.
                        </li>
                        <li>
                            <em>non-observable successor</em>는 장애물 모서리 뒤에 있는 점들이다.{" "}
                            <InlineMath math="I"/>의 끝점 <InlineMath math="b"/>가 장애물 모서리이면 taut path가
                            그곳에서 꺾일 수 있다. 이렇게 꺾어서 새로 갈 수 있는 점들이 새 root <InlineMath math="b"/>를 갖는
                            interval이 된다. 새 root의 비용은{" "}
                            <InlineMath math="g(b) = g(r) + \lVert r - b \rVert"/>다.
                        </li>
                    </ul>
                    <p>
                        <strong>노드의 평가.</strong> 노드의 값은 그 노드를 지나는 어떤 경로의 길이보다도 크지 않아야 하므로 interval
                        전체에 대한 최솟값으로 정한다.
                    </p>
                </>}
            />
            <BlockMath math="f(I, r) \;=\; g(r) + \min_{p \in I} \bigl( \lVert r - p \rVert + \lVert p - t \rVert \bigr)"/>
            <Terms items={[
                ["f(I, r)", <T en={<>lower bound on the length of every path that turns last at <InlineMath math="r"/> and crosses <InlineMath math="I"/></>} ko={<>마지막으로 <InlineMath math="r"/>에서 꺾고 <InlineMath math="I"/>를 지나는 모든 경로 길이의 하한</>}/>],
                ["g(r)", t("length of the path to the root", "root까지의 경로 길이")],
                ["p", t("a point of the interval", "interval의 점")],
                ["t", t("the goal point", "목표점")],
            ]}/>
            <T
                en={<>
                    <p>
                        The minimisation has a closed form (Harabor and Grastien, 2013, Lemmas 1 and
                        2). If the row of <InlineMath math="I"/> lies between <InlineMath math="r"/>{" "}
                        and <InlineMath math="t"/>, the sum is the length of a broken line from{" "}
                        <InlineMath math="r"/> to <InlineMath math="t"/>, which is smallest when it
                        is straight. The best <InlineMath math="p"/> is therefore the intersection
                        of the segment <InlineMath math="\overline{rt}"/> with the row if it lies in{" "}
                        <InlineMath math="I"/>, and otherwise the endpoint of <InlineMath math="I"/>{" "}
                        nearest to it, because the sum is a convex function of{" "}
                        <InlineMath math="p"/> along the row. If <InlineMath math="r"/> and{" "}
                        <InlineMath math="t"/> are on the same side of the row,{" "}
                        <InlineMath math="t"/> is first reflected across the row. For a row at
                        height <InlineMath math="y_I"/> the mirror image has the coordinate{" "}
                        <InlineMath math="2 y_I - t_y"/>, and it has the same distance to every
                        point of the row, so the first case applies to it.
                    </p>
                    <p>
                        <strong>What this repository implements.</strong> The repository uses the
                        projection step but not the interval nodes. Its search nodes are the roots
                        alone, ordered by <InlineMath math="f(r) = g(r) + \lVert r - t \rVert"/>,
                        and expanding a root sweeps all rows visible from it. This is A* on a
                        visibility graph of grid corners whose edges are generated on demand by
                        projection. The returned path length is the same. The difference is in the
                        work: the paper's method can stop extending an interval as soon as its{" "}
                        <InlineMath math="f"/> exceeds the current best, whereas the repository
                        always completes the sweep of an expanded root. The evaluation by Lemmas 1
                        and 2, the non-observable successors, and the additional pruning rules of
                        the 2016 paper are not implemented.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 최솟값은 닫힌 형태로 구해진다(Harabor and Grastien, 2013, Lemma 1과 2).{" "}
                        <InlineMath math="I"/>의 행이 <InlineMath math="r"/>과 <InlineMath math="t"/>{" "}
                        사이에 있으면 괄호 안의 합은 <InlineMath math="r"/>에서 <InlineMath math="t"/>까지 가는 꺾인 선의
                        길이이고, 곧을 때 가장 짧다. 따라서 가장 좋은 <InlineMath math="p"/>는 선분{" "}
                        <InlineMath math="\overline{rt}"/>와 행의 교점이다. 교점이 <InlineMath math="I"/> 밖에
                        있으면 <InlineMath math="I"/>의 끝점 중 교점에 가까운 쪽이 가장 좋다. 합이 행을 따라{" "}
                        <InlineMath math="p"/>의 볼록 함수이기 때문이다. <InlineMath math="r"/>과{" "}
                        <InlineMath math="t"/>가 행의 같은 쪽에 있으면 먼저 <InlineMath math="t"/>를 행에 대해 대칭
                        이동한다. 행의 높이가 <InlineMath math="y_I"/>이면 대칭점의 좌표는{" "}
                        <InlineMath math="2 y_I - t_y"/>다. 대칭점은 행의 모든 점과의 거리가 원래{" "}
                        <InlineMath math="t"/>와 같으므로 앞의 경우를 그대로 적용할 수 있다.
                    </p>
                    <p>
                        <strong>이 저장소가 구현한 부분.</strong> 저장소는 projection은 쓰지만 interval 노드는 쓰지 않는다. 탐색
                        노드는 root뿐이고 순서는 <InlineMath math="f(r) = g(r) + \lVert r - t \rVert"/>로 정하며,
                        root를 확장하면 거기서 보이는 행을 모두 sweep 한다. grid 모서리의 visibility graph 위에서 A*를 돌리되
                        edge를 projection으로 그때그때 만드는 방식이다. 반환하는 경로의 길이는 같고 계산량이 다르다. 논문의 방법은 어떤
                        interval의 <InlineMath math="f"/>가 지금까지의 최선보다 커지면 더 뻗어 나가지 않아도 된다. 저장소는 확장한
                        root의 sweep을 항상 끝까지 한다. Lemma 1과 2를 쓴 노드 평가, non-observable successor, 2016년
                        논문의 추가 pruning 규칙은 구현되어 있지 않다.
                    </p>
                </>}
            />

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
                            The shortcut is free because the free space close
                            to <InlineMath math="b"/> is convex in every remaining case: a full disc if{" "}
                            <InlineMath math="b"/> touches no obstacle, a half disc if it lies inside an
                            obstacle edge, and a sector of less than 180° at a reflex corner. The
                            Visibility A* page treats these cases one by one.
                        </p>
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
                            지름길이 free인 이유는 남은 모든 경우에 <InlineMath math="b"/> 가까이의 free
                            space가 볼록 집합이기 때문이다. <InlineMath math="b"/>가 장애물에 닿지 않으면
                            원판 전체, 장애물 변의 안쪽에 있으면 반원판, reflex 모서리이면 180°보다 작은
                            부채꼴이다. 각 경우는 Visibility A* 페이지에서 하나씩 다룬다.
                        </p>
                        <p>
                            <InlineMath math="u \to b \to v"/>를 <InlineMath math="\overline{uv}"/>로
                            바꾸면 <InlineMath math="\pi"/>가 짧아지므로 모순이다. 따라서 최단 경로는
                            convex한 장애물 모서리에서만 꺾이고, 시작 ∪ 모서리 ∪ 목표만 탐색하면
                            충분하다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <Proof title={t("Theorem (the returned path is the shortest path)", "정리 (반환된 경로는 최단 경로다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Assumptions.</strong> The set <InlineMath math="V"/> consists of the
                            start and all obstacle corners, the sweep from a root returns exactly the
                            corners visible from it, and{" "}
                            <InlineMath math="h(r) = \lVert r - t \rVert"/>. This is the variant
                            implemented in the repository.
                        </p>
                        <p>
                            <strong>Step 1: settled roots have the correct cost.</strong> For two
                            mutually visible points <InlineMath math="r"/> and <InlineMath math="r'"/>{" "}
                            the triangle inequality gives{" "}
                            <InlineMath math="h(r) \le \lVert r - r' \rVert + h(r')"/>, so{" "}
                            <InlineMath math="h"/> is consistent and the argument of the A* page
                            applies: <InlineMath math="g(r) = g^*(r)"/> when <InlineMath math="r"/> is
                            settled.
                        </p>
                        <p>
                            <strong>Step 2: the stopping rule is safe.</strong> Let{" "}
                            <InlineMath math="U"/> be the length of the best complete path found so far,
                            and suppose the loop stops, with <InlineMath math="f(r) \ge U"/> for every{" "}
                            <InlineMath math="r"/> in the queue, although the true optimum satisfies{" "}
                            <InlineMath math="C^* < U"/>. By the corner argument above, an optimal path has the form <InlineMath math="s = r_0, r_1, \dots, r_k, t"/> with all <InlineMath math="r_i \in V"/>. If all <InlineMath math="r_i"/> were settled, then settling <InlineMath math="r_k"/> would have produced a complete path of length <InlineMath math="g^*(r_k) + \lVert r_k - t \rVert = C^*"/>, so <InlineMath math="U \le C^*"/>. Hence some <InlineMath math="r_i"/> is not settled. Take the first one. Its predecessor is settled and has relaxed it, so it is in the queue with <InlineMath math="g(r_i) = g^*(r_i)"/> and
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 집합 <InlineMath math="V"/>는 시작점과 모든 장애물 모서리로 이루어진다.
                            root에서의 sweep은 거기서 보이는 모서리를 빠짐없이, 그리고 보이는 것만 반환한다.{" "}
                            <InlineMath math="h(r) = \lVert r - t \rVert"/>다. 저장소가 구현한 방식에 대한 증명이다.
                        </p>
                        <p>
                            <strong>1단계: settle 된 root의 비용은 정확하다.</strong> 서로 보이는 두 점{" "}
                            <InlineMath math="r"/>, <InlineMath math="r'"/>에 삼각 부등식을 적용하면{" "}
                            <InlineMath math="h(r) \le \lVert r - r' \rVert + h(r')"/>이다.{" "}
                            <InlineMath math="h"/>가 consistent이므로 A* 페이지의 논증에 따라 <InlineMath math="r"/>이
                            settle 될 때 <InlineMath math="g(r) = g^*(r)"/>이다.
                        </p>
                        <p>
                            <strong>2단계: 종료 규칙이 안전하다.</strong> 지금까지 찾은 완성 경로 중 가장 짧은 것의 길이를{" "}
                            <InlineMath math="U"/>라 하자. 큐에 남은 모든 <InlineMath math="r"/>에서{" "}
                            <InlineMath math="f(r) \ge U"/>여서 루프가 끝났는데 실제 최적값은{" "}
                            <InlineMath math="C^* < U"/>라고 가정한다. 앞의 모서리 논증에 의해 최적 경로는 <InlineMath math="s = r_0, r_1, \dots, r_k, t"/> 꼴이고 <InlineMath math="r_i"/>는 모두 <InlineMath math="V"/>에 있다. <InlineMath math="r_i"/>가 모두 settle 되었다면, <InlineMath math="r_k"/>를 settle 할 때 길이가 <InlineMath math="g^*(r_k) + \lVert r_k - t \rVert = C^*"/>인 완성 경로를 얻었을 것이므로 <InlineMath math="U \le C^*"/>다. 따라서 settle 되지 않은 <InlineMath math="r_i"/>가 있다. 그중 첫 번째를 고른다. 바로 앞의 root는 settle 되면서 <InlineMath math="r_i"/>를 relax 했으므로, <InlineMath math="r_i"/>는 <InlineMath math="g(r_i) = g^*(r_i)"/>로 큐에 있고 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="f(r_i) \;=\; g^*(r_i) + \lVert r_i - t \rVert \;\le\; C^* \;<\; U"/>
                <Terms items={[
                    ["r_i", t("first root on the optimal path that has not been settled", "최적 경로에서 settle 되지 않은 첫 root")],
                    ["g^*(r_i)", <T en={<>true shortest distance from the start to <InlineMath math="r_i"/></>} ko={<>시작점에서 <InlineMath math="r_i"/>까지의 실제 최단 거리</>}/>],
                    ["C^*", <T en={<>length of the shortest path. The straight line from <InlineMath math="r_i"/> to <InlineMath math="t"/> is no longer than the rest of that path</>} ko={<>최단 경로의 길이. <InlineMath math="r_i"/>에서 <InlineMath math="t"/>까지의 직선은 이 경로의 나머지보다 길지 않다</>}/>],
                    ["U", t("length of the best complete path found so far", "지금까지 찾은 완성 경로 중 가장 짧은 것의 길이")],
                ]}/>
                <T
                    en={<>
                        <p>
                            This contradicts the stopping condition <InlineMath math="f(r_i) \ge U"/>.
                            Hence <InlineMath math="U = C^*"/>. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <strong>The version in the paper.</strong> The proof for interval nodes has
                            the same structure. Follow the optimal path row by row. At every row it
                            crosses, the interval that contains the crossing point, together with the
                            last turning point, is a node generated from the previous one, as an
                            observable successor if the path stays straight and as a non-observable
                            successor if it turns. The value <InlineMath math="f(I, r)"/> of each such
                            node is a minimum over a set that contains the optimal path itself, so it is
                            at most <InlineMath math="C^*"/>. The queue therefore always holds a node
                            with <InlineMath math="f \le C^*"/>, and when a node that contains the goal
                            is expanded, its <InlineMath math="f"/> is the exact length of a path.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            이는 종료 조건 <InlineMath math="f(r_i) \ge U"/>에 모순이다. 따라서{" "}
                            <InlineMath math="U = C^*"/>다. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <strong>논문 방식의 증명.</strong> interval 노드를 쓸 때도 증명의 구조는 같다. 최적 경로를 행마다 따라간다.
                            경로가 지나는 행마다, 교차점을 포함하는 interval과 마지막 꺾임점의 쌍은 앞의 노드에서 생성되는 노드다. 경로가 곧게 이어지면
                            observable successor이고 꺾이면 non-observable successor다. 이런 노드의{" "}
                            <InlineMath math="f(I, r)"/>은 최적 경로를 포함한 집합에 대한 최솟값이므로{" "}
                            <InlineMath math="C^*"/> 이하다. 그래서 큐에는 항상 <InlineMath math="f \le C^*"/>인 노드가
                            있고, 목표를 포함하는 노드를 확장할 때 그 노드의 <InlineMath math="f"/>는 실제 경로의 정확한 길이다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Worked Example", "손으로 따라가는 예제")}</h2>
            <T
                en={<>
                    <p>
                        The map is again the one with (1, 3) blocked. In plane coordinates the start
                        is <InlineMath math="s = (4.5, 2.5)"/>, the goal is{" "}
                        <InlineMath math="t = (0.5, 0.5)"/>, and the blocked cell is the square{" "}
                        <InlineMath math="[3, 4] \times [1, 2]"/> with corners (3, 1), (4, 1), (3,
                        2), and (4, 2).
                    </p>
                </>}
                ko={<>
                    <p>
                        (1, 3)이 막힌 앞의 지도를 다시 쓴다. 평면 좌표로 시작점은 <InlineMath math="s = (4.5, 2.5)"/>,
                        목표는 <InlineMath math="t = (0.5, 0.5)"/>이고, 막힌 셀은 정사각형{" "}
                        <InlineMath math="[3, 4] \times [1, 2]"/>이다. 이 정사각형의 모서리는 (3, 1), (4, 1),
                        (3, 2), (4, 2)다.
                    </p>
                </>}
            />
            <ExampleGrid
                rows={[".....", "...#.", "....."]} start={[2, 4]} goal={[0, 0]}
                polylines={[
                    {points: [[4.5, 2.5], [3, 2], [0.5, 0.5]], tone: "path", label: t("Anya, 4.497", "Anya, 4.497")},
                    {points: [[4.5, 2.5], [4, 1], [11 / 3, 0]], tone: "accent2", dashed: true, label: t("ray through the corner (4, 1)", "모서리 (4, 1)을 지나는 ray")},
                    {points: [[4.5, 2.5], [0.5, 0.5]], tone: "muted", dashed: true, label: t("straight line, blocked", "직선, 막힘")},
                ]}
                caption={t("The shortest path touches the corner (x, y) = (3, 2)", "최단 경로는 모서리 (x, y) = (3, 2)에 닿는다")}/>
            <T
                en={<>
                    <p>
                        <strong>Sweep from the start, towards smaller{" "}
                        <InlineMath math="y"/>.</strong> The row <InlineMath math="y = 2"/> is the
                        lower side of the blocked cell, and all of <InlineMath math="[0, 5]"/> is
                        visible from <InlineMath math="s"/>. Between <InlineMath math="y = 2"/> and{" "}
                        <InlineMath math="y = 1"/> the free cells cover <InlineMath math="[0, 3]"/>{" "}
                        and <InlineMath math="[4, 5]"/>. The projection to{" "}
                        <InlineMath math="y = 1"/> is
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>시작점에서 <InlineMath math="y"/>가 작아지는 쪽으로 sweep.</strong> 행{" "}
                        <InlineMath math="y = 2"/>는 막힌 셀의 아래쪽 변이 있는 행이고, <InlineMath math="s"/>에서{" "}
                        <InlineMath math="[0, 5]"/> 전체가 보인다. <InlineMath math="y = 2"/>와{" "}
                        <InlineMath math="y = 1"/> 사이에서 free 셀이 차지하는 구간은{" "}
                        <InlineMath math="[0, 3]"/>과 <InlineMath math="[4, 5]"/>다.{" "}
                        <InlineMath math="y = 1"/>로의 projection은 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="x' = 4.5 + (x_0 - 4.5)\,\frac{1 - 2.5}{2 - 2.5} = 4.5 + 3\,(x_0 - 4.5): \qquad [4, 5] \mapsto [3, 6], \quad [0, 3] \mapsto [-9, 0]"/>
            <Terms items={[
                ["x_0", <T en={<><InlineMath math="x"/> coordinate on the row <InlineMath math="y = 2"/></>} ko={<>행 <InlineMath math="y = 2"/>에서의 <InlineMath math="x"/> 좌표</>}/>],
                ["x'", <T en={<><InlineMath math="x"/> coordinate on the row <InlineMath math="y = 1"/></>} ko={<>행 <InlineMath math="y = 1"/>에서의 <InlineMath math="x"/> 좌표</>}/>],
                ["4.5,\\ 2.5", <T en={<>coordinates of the root <InlineMath math="s"/></>} ko={<>root <InlineMath math="s"/>의 좌표</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        Intersected with the free ranges, the right piece gives{" "}
                        <InlineMath math="[4, 5]"/>, and the left piece gives only the boundary
                        point <InlineMath math="x = 0"/>. Continuing from{" "}
                        <InlineMath math="[4, 5]"/> to <InlineMath math="y = 0"/>, the factor is{" "}
                        <InlineMath math="2.5/1.5"/>, and the left end moves to{" "}
                        <InlineMath math="4.5 - 0.5 \cdot 2.5/1.5 = 3.667"/>, so{" "}
                        <InlineMath math="[3.667, 5]"/> is visible there. This is the dashed ray in
                        the figure.
                    </p>
                    <p>
                        <strong>Ordering the roots.</strong> Of the four corners of the blocked
                        cell, three are visible from <InlineMath math="s"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        free 구간과의 교집합을 구하면 오른쪽 조각은 <InlineMath math="[4, 5]"/>이고 왼쪽 조각은 경계점{" "}
                        <InlineMath math="x = 0"/>만 남는다. <InlineMath math="[4, 5]"/>에서{" "}
                        <InlineMath math="y = 0"/>으로 이어 가면 배율이 <InlineMath math="2.5/1.5"/>이고, 왼쪽 끝은{" "}
                        <InlineMath math="4.5 - 0.5 \cdot 2.5/1.5 = 3.667"/>로 옮겨진다. 이 행에서는{" "}
                        <InlineMath math="[3.667, 5]"/>가 보인다. 그림의 점선 ray가 이 경계다.
                    </p>
                    <p>
                        <strong>root의 순서.</strong> 막힌 셀의 모서리 네 개 중 <InlineMath math="s"/>에서 보이는 것은 세
                        개다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("corner", "모서리")}</th><th><InlineMath math="g = \lVert s - r \rVert"/></th><th><InlineMath math="\lVert r - t \rVert"/></th><th><InlineMath math="f"/></th></tr>
                </thead>
                <tbody>
                <tr><td>(3, 2)</td><td><InlineMath math="\sqrt{1.5^2 + 0.5^2} = 1.581"/></td><td><InlineMath math="\sqrt{2.5^2 + 1.5^2} = 2.915"/></td><td>4.497</td></tr>
                <tr><td>(4, 2)</td><td><InlineMath math="\sqrt{0.5^2 + 0.5^2} = 0.707"/></td><td><InlineMath math="\sqrt{3.5^2 + 1.5^2} = 3.808"/></td><td>4.515</td></tr>
                <tr><td>(4, 1)</td><td><InlineMath math="\sqrt{0.5^2 + 1.5^2} = 1.581"/></td><td><InlineMath math="\sqrt{3.5^2 + 0.5^2} = 3.536"/></td><td>5.117</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The start is settled first. The straight line to the goal has length{" "}
                        <InlineMath math="\sqrt{20} = 4.472"/> but is blocked. Next comes (3, 2),
                        which sees the goal, so <InlineMath math="U = 1.581 + 2.915 = 4.497"/>. The
                        next key in the queue, 4.515, is not smaller than <InlineMath math="U"/>,
                        and the search stops after settling two roots.
                    </p>
                    <p>
                        <strong>The same step with interval nodes.</strong> On the row{" "}
                        <InlineMath math="y = 2"/> the interval is split at the corners into{" "}
                        <InlineMath math="[0, 3]"/>, <InlineMath math="[3, 4]"/>, and{" "}
                        <InlineMath math="[4, 5]"/>. The segment <InlineMath math="\overline{st}"/>{" "}
                        crosses this row at <InlineMath math="x = 4.5 - 4 \cdot 0.5/2 = 3.5"/>. For{" "}
                        <InlineMath math="I = [0, 3]"/> the nearest point is the endpoint{" "}
                        <InlineMath math="p = (3, 2)"/>, with{" "}
                        <InlineMath math="f = 1.581 + 2.915 = 4.497"/>, which is already the length
                        of the optimal path. For <InlineMath math="[4, 5]"/> on the row{" "}
                        <InlineMath math="y = 1"/> the crossing is at <InlineMath math="x = 1.5"/>,
                        the nearest point is (4, 1), and <InlineMath math="f = 5.117"/>, so this
                        branch is never extended.
                    </p>
                    <p>
                        <strong>Comparison.</strong> On the same map the cell-centre planners return
                        4.606 (Visibility A*) and 4.828 (Theta*). On the benchmark maps the
                        repository's planners give:
                    </p>
                </>}
                ko={<>
                    <p>
                        시작점이 먼저 settle 된다. 목표까지의 직선은 길이가 <InlineMath math="\sqrt{20} = 4.472"/>지만 막혀
                        있다. 다음은 (3, 2)이고, 여기서는 목표가 보이므로{" "}
                        <InlineMath math="U = 1.581 + 2.915 = 4.497"/>이 된다. 큐에서 다음으로 작은 key 4.515가{" "}
                        <InlineMath math="U"/>보다 작지 않으므로 root 두 개를 settle 하고 탐색이 끝난다.
                    </p>
                    <p>
                        <strong>interval 노드로 본 같은 단계.</strong> 행 <InlineMath math="y = 2"/>의
                        interval은 모서리에서 <InlineMath math="[0, 3]"/>, <InlineMath math="[3, 4]"/>,{" "}
                        <InlineMath math="[4, 5]"/>로 나뉜다. 선분 <InlineMath math="\overline{st}"/>는 이
                        행을 <InlineMath math="x = 4.5 - 4 \cdot 0.5/2 = 3.5"/>에서 지난다.{" "}
                        <InlineMath math="I = [0, 3]"/>에서 가장 가까운 점은 끝점{" "}
                        <InlineMath math="p = (3, 2)"/>이고{" "}
                        <InlineMath math="f = 1.581 + 2.915 = 4.497"/>이다. 이미 최적 경로의 길이와 같다. 행{" "}
                        <InlineMath math="y = 1"/>의 <InlineMath math="[4, 5]"/>에서는 교점이{" "}
                        <InlineMath math="x = 1.5"/>이므로 가장 가까운 점이 (4, 1)이고{" "}
                        <InlineMath math="f = 5.117"/>이다. 이 가지는 끝까지 확장되지 않는다.
                    </p>
                    <p>
                        <strong>비교.</strong> 같은 지도에서 셀 중심 planner의 결과는 Visibility A*가 4.606, Theta*가
                        4.828이다. 벤치마크 맵에서 저장소 planner의 결과는 다음과 같다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("map", "맵")}</th><th>Theta*</th><th>Visibility A*</th><th>Anya</th><th>{t("roots expanded by Anya", "Anya가 확장한 root")}</th></tr>
                </thead>
                <tbody>
                <tr><td>open01</td><td>24.2405</td><td>24.2080</td><td>24.0916</td><td>4</td></tr>
                <tr><td>maze01</td><td>27.7478</td><td>27.7478</td><td>26.8023</td><td>38</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        As a check, the repository's Anya was compared with Dijkstra's algorithm on
                        the complete graph of visible corner pairs on 449 random maps, and the
                        lengths agreed in every case.
                    </p>
                </>}
                ko={<>
                    <p>
                        검증을 위해 무작위 지도 449개에서 저장소의 Anya를, 서로 보이는 모서리 쌍을 모두 이은 그래프에 Dijkstra를 돌린 결과와
                        비교했다. 길이는 모든 경우에 일치했다.
                    </p>
                </>}
            />

            <h2>{t("Limits of the Method", "방법의 한계")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Zero clearance.</strong> A shortest path touches obstacle corners by
                        construction. The map must therefore be inflated by at least the robot
                        radius, and in practice by an additional margin for tracking error. On a
                        costmap with graded costs the shortest path in Euclidean length is no longer
                        the cheapest path, and neither the taut-path argument nor the evaluation of
                        an interval applies.
                    </p>
                    <p>
                        <strong>Two dimensions only.</strong> The argument that turning points are
                        vertices fails in three dimensions, where shortest paths can also turn
                        inside an edge of a polyhedron.
                    </p>
                    <p>
                        <strong>Numerical decisions at corners.</strong> Projected endpoints are
                        rational numbers that often coincide exactly with grid corners. Rounding can
                        move such an endpoint slightly to either side, which would add or lose a
                        corner. The repository treats a coordinate within a small tolerance of an
                        integer as that integer. The tolerance must be far smaller than the spacing
                        between distinct projected coordinates, which shrinks as the map grows.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>여유 거리가 0이다.</strong> 최단 경로는 구조상 장애물의 모서리에 닿는다. 그러므로 지도를 적어도 로봇 반지름만큼
                        inflation 해야 하고, 실제로는 추종 오차를 고려한 여유를 더 둔다. 단계적인 비용이 있는 costmap에서는 Euclidean
                        길이가 가장 짧은 경로가 비용이 가장 작은 경로가 아니다. taut path 논증도 interval 평가도 적용할 수 없다.
                    </p>
                    <p>
                        <strong>2차원에만 쓸 수 있다.</strong> 꺾는 점이 꼭짓점이라는 논증은 3차원에서 성립하지 않는다. 3차원의 최단 경로는
                        다면체 모서리(edge)의 중간에서도 꺾일 수 있다.
                    </p>
                    <p>
                        <strong>모서리에서의 수치 판정.</strong> projection한 끝점은 유리수이고 grid 모서리와 정확히 일치하는 경우가
                        많다. 반올림 때문에 끝점이 한쪽으로 조금 밀리면 모서리가 더해지거나 빠질 수 있다. 저장소는 정수에서 작은 허용 오차 안에 있는 좌표를
                        그 정수로 취급한다. 허용 오차는 서로 다른 projection 좌표 사이의 간격보다 훨씬 작아야 하는데, 이 간격은 지도가 커질수록
                        줄어든다.
                    </p>
                </>}
            />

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
