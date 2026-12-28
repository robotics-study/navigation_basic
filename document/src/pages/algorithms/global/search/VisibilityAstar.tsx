import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import ExampleGrid from "../../../../components/panels/global/ExampleGrid";
import Proof from "../../../../components/Proof";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import VisibilityFan from "../../../../components/panels/global/visibility_astar/VisibilityFan";
import VisibilitySandbox from "../../../../components/panels/global/visibility_astar/VisibilitySandbox";
import visPy from "../../../../../../python/navigation/global_planning/search/visibility_astar.py?raw";
import visCpp from "../../../../../../cpp/src/global_planning/search/visibility_astar.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const VisibilityAstar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Theta* adds straight-line shortcuts to a grid search one at a time. Visibility A*
                    drops grid adjacency altogether and uses <em>line of sight itself</em> as the
                    successor relation. Every visible cell is a neighbor at straight-line cost, and
                    A* then returns the shortest polyline through cell centres. Theta* only
                    approximates this result. The idea comes from the visibility graph of Lozano-Pérez
                    &amp; Wesley (1979), here built on cell centres.
                </p>}
                ko={<p>
                    Theta*는 grid 탐색에 직선 shortcut을 하나씩 더한다. Visibility A*는 grid 인접 관계를
                    아예 쓰지 않고 <em>line of sight 자체</em>를 successor 관계로 삼는다. 보이는 모든
                    셀이 직선거리 비용의 이웃이 되고, 여기에 A*를 돌리면 셀 중심을 지나는 최단
                    polyline이 나온다. Theta*는 이 결과를 근사할 뿐이다. 이 방법은 Lozano-Pérez &amp;
                    Wesley(1979)의 visibility graph를 셀 중심 위에 만든 것이다.
                </p>}
            />

            <h2>{t("Shortest Paths Turn at Obstacle Vertices", "최단 경로는 장애물의 꼭짓점에서 꺾인다")}</h2>
            <T
                en={<>
                    <p>
                        Consider first the plane without any grid. The obstacles are disjoint
                        polygons with <InlineMath math="n"/> vertices in total, the robot is a
                        point, and the free space <InlineMath math="F"/> is everything outside the
                        interiors of the polygons. The path may touch a boundary. Given two points{" "}
                        <InlineMath math="s"/> and <InlineMath math="t"/> in <InlineMath math="F"/>,
                        a path of minimum Euclidean length is sought. There are infinitely many
                        candidate paths, and a graph search needs a finite set of points at which
                        the path may turn. The following theorem provides one.
                    </p>
                    <p>
                        A vertex of a polygon is <em>convex</em> if the interior angle there is less
                        than <InlineMath math="180°"/> and <em>reflex</em> if it is greater.
                    </p>
                </>}
                ko={<>
                    <p>
                        먼저 grid 없이 평면을 생각한다. 장애물은 서로 떨어진 다각형이고 꼭짓점은 모두 합해 <InlineMath math="n"/>개다.
                        로봇은 점이며, free space <InlineMath math="F"/>는 다각형 내부를 뺀 나머지 전체다. 경로가 경계에 닿는 것은
                        허용한다. <InlineMath math="F"/>의 두 점 <InlineMath math="s"/>와{" "}
                        <InlineMath math="t"/>가 주어질 때 Euclidean 길이가 가장 짧은 경로를 구한다. 후보 경로는 무한히 많은데,
                        그래프 탐색을 하려면 경로가 꺾일 수 있는 점을 유한개로 줄여야 한다. 다음 정리가 그 근거다.
                    </p>
                    <p>
                        다각형의 꼭짓점에서 내각이 <InlineMath math="180°"/>보다 작으면 <em>convex</em>, 크면{" "}
                        <em>reflex</em>라 한다.
                    </p>
                </>}
            />
            <Proof title={t("Theorem (turning points are convex obstacle vertices)", "정리 (꺾는 점은 장애물의 convex 꼭짓점이다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> A shortest path from <InlineMath math="s"/> to{" "}
                            <InlineMath math="t"/> consists of straight segments, and every point where
                            it turns, other than <InlineMath math="s"/> and <InlineMath math="t"/>, is a
                            convex vertex of an obstacle.
                        </p>
                        <p>
                            Let <InlineMath math="\sigma"/> be a shortest path and{" "}
                            <InlineMath math="b"/> a point on it, different from <InlineMath math="s"/>{" "}
                            and <InlineMath math="t"/>. Take a disc <InlineMath math="D"/> around{" "}
                            <InlineMath math="b"/> small enough to contain no obstacle vertex except
                            possibly <InlineMath math="b"/> itself and no obstacle that does not touch{" "}
                            <InlineMath math="b"/>. There are four cases for the free part{" "}
                            <InlineMath math="D \cap F"/>.
                        </p>
                        <ul>
                            <li>
                                <em><InlineMath math="b"/> is not on any obstacle.</em>{" "}
                                <InlineMath math="D \cap F"/> is the full disc.
                            </li>
                            <li>
                                <em><InlineMath math="b"/> lies inside an obstacle edge.</em>{" "}
                                <InlineMath math="D \cap F"/> is a half disc.
                            </li>
                            <li>
                                <em><InlineMath math="b"/> is a reflex vertex.</em>{" "}
                                <InlineMath math="D \cap F"/> is a sector with an angle of less than{" "}
                                <InlineMath math="180°"/>.
                            </li>
                            <li>
                                <em><InlineMath math="b"/> is a convex vertex.</em>{" "}
                                <InlineMath math="D \cap F"/> is a sector with an angle of more than{" "}
                                <InlineMath math="180°"/>.
                            </li>
                        </ul>
                        <p>
                            In the first three cases <InlineMath math="D \cap F"/> is convex. Let{" "}
                            <InlineMath math="u"/> and <InlineMath math="v"/> be points of{" "}
                            <InlineMath math="\sigma"/> in <InlineMath math="D"/> just before and after{" "}
                            <InlineMath math="b"/>. By convexity the segment{" "}
                            <InlineMath math="\overline{uv}"/> is free, and if{" "}
                            <InlineMath math="\sigma"/> turned at <InlineMath math="b"/>, then
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> <InlineMath math="s"/>에서 <InlineMath math="t"/>까지의 최단
                            경로는 직선 구간으로 이루어지고, <InlineMath math="s"/>와 <InlineMath math="t"/>를 제외한 꺾이는
                            점은 모두 장애물의 convex 꼭짓점이다.
                        </p>
                        <p>
                            최단 경로를 <InlineMath math="\sigma"/>, 그 위에 있고 <InlineMath math="s"/>,{" "}
                            <InlineMath math="t"/>와 다른 한 점을 <InlineMath math="b"/>라 하자.{" "}
                            <InlineMath math="b"/>를 중심으로 원판 <InlineMath math="D"/>를 잡는다.{" "}
                            <InlineMath math="b"/> 자신을 제외한 장애물 꼭짓점과 <InlineMath math="b"/>에 닿지 않는 장애물이
                            들어오지 않을 만큼 작게 잡는다. 원판의 free 부분 <InlineMath math="D \cap F"/>는 네 경우로 나뉜다.
                        </p>
                        <ul>
                            <li>
                                <em><InlineMath math="b"/>가 어떤 장애물에도 닿지 않는다.</em>{" "}
                                <InlineMath math="D \cap F"/>는 원판 전체다.
                            </li>
                            <li>
                                <em><InlineMath math="b"/>가 장애물 edge의 안쪽에 있다.</em>{" "}
                                <InlineMath math="D \cap F"/>는 반원판이다.
                            </li>
                            <li>
                                <em><InlineMath math="b"/>가 reflex 꼭짓점이다.</em>{" "}
                                <InlineMath math="D \cap F"/>는 각이 <InlineMath math="180°"/>보다 작은 부채꼴이다.
                            </li>
                            <li>
                                <em><InlineMath math="b"/>가 convex 꼭짓점이다.</em>{" "}
                                <InlineMath math="D \cap F"/>는 각이 <InlineMath math="180°"/>보다 큰 부채꼴이다.
                            </li>
                        </ul>
                        <p>
                            앞의 세 경우 <InlineMath math="D \cap F"/>는 볼록 집합이다. <InlineMath math="D"/> 안에서{" "}
                            <InlineMath math="b"/> 직전과 직후에 있는 <InlineMath math="\sigma"/>의 점을{" "}
                            <InlineMath math="u"/>, <InlineMath math="v"/>라 하자. 볼록성에 의해 선분{" "}
                            <InlineMath math="\overline{uv}"/>는 free다. <InlineMath math="\sigma"/>가{" "}
                            <InlineMath math="b"/>에서 꺾인다면 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="\lVert u - v \rVert \;<\; \lVert u - b \rVert + \lVert b - v \rVert \;\le\; \text{length of } \sigma \text{ between } u \text{ and } v"/>
                <Terms items={[
                    ["u,\\ v", <T en={<>points of <InlineMath math="\sigma"/> just before and just after <InlineMath math="b"/></>} ko={<><InlineMath math="\sigma"/> 위에서 <InlineMath math="b"/> 직전과 직후의 점</>}/>],
                    ["b", t("the assumed turning point", "꺾인다고 가정한 점")],
                    ["\\lVert \\cdot \\rVert", <T en={<>Euclidean length. The first inequality is strict because <InlineMath math="u"/>, <InlineMath math="b"/>, <InlineMath math="v"/> are not collinear</>} ko={<>Euclidean 길이. <InlineMath math="u"/>, <InlineMath math="b"/>, <InlineMath math="v"/>가 한 직선 위에 있지 않으므로 첫 부등호는 엄격하다</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            Replacing the part of <InlineMath math="\sigma"/> between{" "}
                            <InlineMath math="u"/> and <InlineMath math="v"/> by{" "}
                            <InlineMath math="\overline{uv}"/> gives a shorter free path, a
                            contradiction. So <InlineMath math="\sigma"/> is straight at{" "}
                            <InlineMath math="b"/> in the first three cases, and it can turn only in the
                            fourth, where the obstacle itself may block the shortcut. There are at most{" "}
                            <InlineMath math="n"/> such vertices, and a shortest path visits none of
                            them twice, so <InlineMath math="\sigma"/> is a polyline with finitely many
                            segments. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="u"/>와 <InlineMath math="v"/> 사이의{" "}
                            <InlineMath math="\sigma"/>를 <InlineMath math="\overline{uv}"/>로 바꾸면 더 짧은
                            free 경로가 되어 모순이다. 따라서 앞의 세 경우에 <InlineMath math="\sigma"/>는{" "}
                            <InlineMath math="b"/>에서 곧고, 네 번째 경우에만 꺾일 수 있다. 이때는 장애물 자체가 지름길을 막을 수 있기
                            때문이다. 이런 꼭짓점은 많아야 <InlineMath math="n"/>개이고 최단 경로는 같은 꼭짓점을 두 번 지나지 않으므로,{" "}
                            <InlineMath math="\sigma"/>는 유한개의 선분으로 된 polyline이다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The <em>visibility graph</em> follows directly. Its vertices are{" "}
                        <InlineMath math="s"/>, <InlineMath math="t"/>, and the obstacle vertices,
                        and two vertices are joined by an edge of Euclidean length when the segment
                        between them is free. By the theorem every shortest path is a path in this
                        graph, and every path in the graph is feasible, so the shortest path in the
                        graph is the shortest path in the plane. Lozano-Pérez and Wesley (1979) used
                        this construction for robot motion planning.
                    </p>
                    <p>
                        <strong>Construction cost.</strong> Testing each of the{" "}
                        <InlineMath math="O(n^2)"/> pairs against all <InlineMath math="n"/>{" "}
                        obstacle edges takes <InlineMath math="O(n^3)"/> time. For one vertex, the
                        others can be sorted by angle and visited with a rotating ray that keeps
                        track of the nearest edge, which lowers the total to{" "}
                        <InlineMath math="O(n^2 \log n)"/>. Welzl (1985) gives an{" "}
                        <InlineMath math="O(n^2)"/> algorithm, and Ghosh and Mount (1991) an
                        algorithm whose time <InlineMath math="O(E + n \log n)"/> depends on the
                        number of edges <InlineMath math="E"/> actually present. The graph can have{" "}
                        <InlineMath math="\Theta(n^2)"/> edges, so any method that stores it
                        completely needs quadratic space on open maps.
                    </p>
                    <p>
                        <strong>Three dimensions.</strong> The theorem holds only in the plane.
                        Among polyhedra a shortest path can also turn at an interior point of an
                        edge, so the vertices no longer suffice, and computing the exact shortest
                        path is NP-hard (Canny and Reif, 1987).
                    </p>
                </>}
                ko={<>
                    <p>
                        여기서 바로 <em>visibility graph</em>가 나온다. vertex는 <InlineMath math="s"/>,{" "}
                        <InlineMath math="t"/>와 장애물의 꼭짓점이다. 두 vertex를 잇는 선분이 free이면 Euclidean 길이를
                        비용으로 하는 edge로 잇는다. 정리에 의해 모든 최단 경로는 이 그래프의 경로이고, 그래프의 경로는 모두 실행 가능하다. 따라서
                        그래프의 최단 경로가 곧 평면의 최단 경로다. Lozano-Pérez and Wesley(1979)가 이 구성을 로봇 motion
                        planning에 사용했다.
                    </p>
                    <p>
                        <strong>구성 비용.</strong> <InlineMath math="O(n^2)"/>개의 쌍을 각각 장애물 edge{" "}
                        <InlineMath math="n"/>개와 비교하면 <InlineMath math="O(n^3)"/> 시간이 든다. 한 vertex에서
                        나머지를 각도로 정렬하고, 가장 가까운 edge를 추적하면서 ray를 한 바퀴 돌리면 전체가{" "}
                        <InlineMath math="O(n^2 \log n)"/>으로 줄어든다. Welzl(1985)은{" "}
                        <InlineMath math="O(n^2)"/> 알고리즘을, Ghosh and Mount(1991)는 실제로 있는 edge의 수{" "}
                        <InlineMath math="E"/>에 따라 시간이 정해지는 <InlineMath math="O(E + n \log n)"/>{" "}
                        알고리즘을 제시했다. edge가 <InlineMath math="\Theta(n^2)"/>개일 수 있으므로, 트인 맵에서 그래프를 통째로
                        저장하는 방법은 모두 제곱에 비례하는 메모리가 필요하다.
                    </p>
                    <p>
                        <strong>3차원.</strong> 이 정리는 평면에서만 성립한다. 다면체 사이의 최단 경로는 모서리(edge)의 중간에서도 꺾일 수
                        있으므로 꼭짓점만으로는 충분하지 않다. 정확한 최단 경로를 구하는 문제는 NP-hard다(Canny and Reif, 1987).
                    </p>
                </>}
            />

            <h2>{t("The Cell-Centre Visibility Graph", "셀 중심 visibility graph")}</h2>
            <T
                en={<>
                    <p>
                        Define the <em>cell-centre visibility graph</em>{" "}
                        <InlineMath math="G_{\text{vis}} = (V, E)"/>. Its vertices are the free cells
                        reachable from the start. There is an edge{" "}
                        <InlineMath math="(u, v) \in E"/> whenever the straight segment between
                        the two cell centres crosses only free cells, weighted by the Euclidean
                        distance <InlineMath math="\lVert u - v \rVert"/>. Theta* never builds
                        this graph. It walks the grid and tests one shortcut, to a single candidate
                        parent, at each relaxation. Whether it finds the turns of the best route
                        depends on which parent chain the search happened to follow.
                    </p>
                    <p>
                        Visibility A* searches <InlineMath math="G_{\text{vis}}"/> directly.
                        Expanding <InlineMath math="s"/> relaxes <em>every</em> cell visible
                        from it, so the frontier advances across the map in long straight lines
                        instead of cell by cell. It usually expands fewer nodes than Theta*, but each
                        expansion needs many line-of-sight tests. The implementation scans the visible
                        set row by row in maximal contiguous runs (intervals), and the trace records
                        the same intervals.
                    </p>
                </>}
                ko={<>
                    <p>
                        <em>셀 중심 visibility graph</em>{" "}
                        <InlineMath math="G_{\text{vis}} = (V, E)"/>를 정의하자. vertex는 시작점에서
                        도달할 수 있는 free 셀이다. 두 셀 중심을 잇는 선분이 free 셀만 지나면{" "}
                        <InlineMath math="(u, v) \in E"/>이고, weight는 유클리드 거리{" "}
                        <InlineMath math="\lVert u - v \rVert"/>다. Theta*는 이 그래프를 만들지
                        않는다. grid 위를 이동하면서 relaxation마다 부모 후보 하나로 가는 shortcut을
                        시험할 뿐이다. 그래서 최적 경로가 꺾이는 지점을 찾을지는 탐색이 어떤 parent
                        chain을 따라왔는지에 달려 있다.
                    </p>
                    <p>
                        Visibility A*는 <InlineMath math="G_{\text{vis}}"/>를 직접 탐색한다.{" "}
                        <InlineMath math="s"/>를 확장하면 거기서 보이는 <em>모든</em> 셀을 relax
                        하므로, frontier가 셀 단위로 번지지 않고 긴 직선으로 뻗어 나간다. 확장 수는 보통
                        Theta*보다 적지만, 확장할 때마다 line-of-sight 검사를 많이 해야 한다. 구현은
                        보이는 셀들을 행별 최대 연속 구간(interval)으로 훑고, trace에도 이 구간을
                        기록한다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        The repository applies the idea to the cell centres of an occupancy grid and
                        not to polygon vertices. The benefit is that the map needs no conversion to
                        polygons and that the result is directly comparable with A* and Theta* on
                        the same cells. The price is a larger vertex set and the restriction of the
                        turning points, which is examined below.
                    </p>
                </>}
                ko={<>
                    <p>
                        저장소는 이 방법을 다각형의 꼭짓점이 아니라 occupancy grid의 셀 중심에 적용한다. 지도를 다각형으로 바꿀 필요가 없고, 같은
                        셀 위에서 A*, Theta*와 결과를 바로 비교할 수 있다. 대신 vertex가 많아지고 꺾는 위치가 제한된다. 이 제한의 영향은
                        아래에서 살펴본다.
                    </p>
                </>}
            />
            <VisibilityFan/>

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Optimal on the cell-centre visibility graph</strong>: the
                        Euclidean heuristic is admissible and consistent there, so A* returns
                        the shortest cell-centre polyline. Weighting it by{" "}
                        <InlineMath math="w > 1"/> gives up that guarantee for speed
                        (Pohl, 1970).</li>
                    <li><strong>Never worse than Theta*</strong> on the same instance: any
                        Theta* output is itself a path in{" "}
                        <InlineMath math="G_{\text{vis}}"/> (proof below). The sandbox
                        shows a case where it is strictly shorter.</li>
                    <li><strong>Not the true Euclidean optimum</strong>: turning points are
                        restricted to cell centres. The real shortest route may turn at an
                        obstacle corner, where there is no cell centre.</li>
                    <li><strong>Cost</strong>: each expansion scans the whole component with one LOS
                        test per cell. That is <InlineMath math="O(|V|)"/> checks
                        of <InlineMath math="O(\text{segment length})"/> each. The sandbox shows the
                        total number of LOS checks.</li>
                </ul>}
                ko={<ul>
                    <li><strong>셀 중심 visibility graph 위에서 최적</strong>: 유클리드
                        heuristic이 이 그래프에서 admissible이고 consistent이므로 A*가 셀 중심을
                        지나는 최단 polyline을 반환한다. <InlineMath math="w > 1"/>로 가중하면
                        빨라지는 대신 이 보장을 잃는다 (Pohl, 1970).</li>
                    <li>같은 문제에서 <strong>Theta*보다 나쁠 수 없다</strong>: Theta*의 출력도{" "}
                        <InlineMath math="G_{\text{vis}}"/>의 경로이기 때문이다 (아래 증명).
                        sandbox에서 실제로 더 짧은 예를 볼 수 있다.</li>
                    <li><strong>실제 유클리드 최적은 아니다</strong>: 꺾는 지점이 셀 중심으로
                        제한된다. 실제 최단 경로는 셀 중심이 없는 장애물 모서리에서 꺾일 수
                        있다.</li>
                    <li><strong>비용</strong>: 확장할 때마다 연결 성분 전체를 훑으며 셀마다 LOS를
                        검사한다. 길이 <InlineMath math="O(\text{선분 길이})"/>의 검사를{" "}
                        <InlineMath math="O(|V|)"/>번 하는 셈이다. sandbox에 총 LOS 검사 횟수가
                        표시된다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    This is plain A* with a different successor loop. The candidate vertices are
                    found once, as the free cells connected to the start through grid
                    neighbors. Each expansion then scans this component row by row for visible
                    cells:
                </p>}
                ko={<p>
                    successor 루프만 다르고 나머지는 일반적인 A*다. 후보 vertex는 grid 이웃 관계로
                    시작점과 연결된 free 셀 전체이며, 처음에 한 번만 구한다. 이후 확장할 때마다 이 연결
                    성분을 행 단위로 훑어 보이는 셀을 찾는다:
                </p>}
            />
            <Pseudocode code={`component ← free cells reachable from start via grid neighbors   # 1
g[start] ← 0;  parent[start] ← start;  push start with key h(start)
while OPEN is not empty:
    s ← pop_min(OPEN);  skip if closed;  close s
    if s = goal:  return follow parent links from goal            # 2
    for each row of component (ascending):
        for each maximal visible run [lo, hi] in that row:        # 3
            for each cell c in [lo, hi] not closed:
                candidate ← g[s] + euclidean(s, c)                # 4
                if candidate < g[c]:
                    g[c] ← candidate;  parent[c] ← s              # 5
                    push c with key g[c] + h(c)`}/>
            <T
                en={<ol>
                    <li>Restricting vertices to the start's component loses nothing. Every
                        feasible path stays inside it, and a goal outside it is
                        unreachable.</li>
                    <li>Reconstruction follows parent links. Consecutive nodes may be far apart, and
                        each link is one straight segment of the polyline.</li>
                    <li>An interval is a maximal run of row-adjacent free cells all visible
                        from <InlineMath math="s"/>. The replayer uses these runs to draw the
                        visible fan.</li>
                    <li>The edge cost is the straight-line distance from{" "}
                        <InlineMath math="s"/> itself. Unlike in Theta*, there is no separate grid
                        step, only visibility-graph edges.</li>
                    <li>Standard relaxation. Every visible cell is offered the straight edge
                        from <InlineMath math="s"/>, so no Theta*-style second parent candidate is
                        needed.</li>
                </ol>}
                ko={<ol>
                    <li>vertex를 시작점의 연결 성분으로 제한해도 잃는 것이 없다. 가능한 경로는 모두 그
                        안에 있고, 성분 밖의 목표에는 어차피 도달할 수 없다.</li>
                    <li>경로는 부모 링크를 따라가며 복원한다. 이어진 두 노드가 멀리 떨어져 있을 수
                        있고, 링크 하나가 polyline의 직선 구간 하나다.</li>
                    <li>interval은 같은 행에서 이어져 있고 모두 <InlineMath math="s"/>에서 보이는
                        free 셀의 최대 구간이다. 재생 화면에서는 이 구간으로 부채꼴을 그린다.</li>
                    <li>edge 비용은 <InlineMath math="s"/>에서 셀까지의 직선거리다. Theta*와 달리 grid
                        스텝이 따로 없고 visibility graph의 edge만 쓴다.</li>
                    <li>일반적인 relaxation이다. 보이는 셀은 모두 <InlineMath math="s"/>에서 직선
                        edge로 이어 보므로, Theta*처럼 부모 후보를 하나 더 둘 필요가 없다.</li>
                </ol>}
            />
            <Proof title={t("Lemma (never worse than Theta*)", "보조정리 (Theta*보다 나쁠 수 없다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Let Theta* return the polyline{" "}
                            <InlineMath math="v_0, v_1, \dots, v_k"/> with cost{" "}
                            <InlineMath math="C_\Theta = \sum_i \lVert v_i - v_{i+1} \rVert"/>.
                            Every <InlineMath math="v_i"/> is a cell centre, and every
                            consecutive pair has line of sight, because Theta* only keeps parent
                            links with line of sight.
                        </p>
                        <BlockMath math="(v_i, v_{i+1}) \in E \;\;\forall i \;\Rightarrow\; v_0 \dots v_k \text{ is a path in } G_{\text{vis}} \;\Rightarrow\; \mathrm{opt}(G_{\text{vis}}) \le C_\Theta"/>
                        <Terms items={[
                            ["v_0, \\dots, v_k", "the vertices of the Theta* polyline, all cell centres, consecutive pairs mutually visible"],
                            ["E", <>edge set of the cell-centre visibility graph <InlineMath math="G_{\text{vis}}"/>: pairs of cells with line of sight, weighted by straight-line distance</>],
                            ["C_\\Theta", "total cost of the Theta* path"],
                            ["\\mathrm{opt}(G_{\\text{vis}})", <>cost of the shortest path in <InlineMath math="G_{\text{vis}}"/>, which is what Visibility A* returns</>],
                        ]}/>
                        <p>
                            A* with a consistent heuristic returns{" "}
                            <InlineMath math="\mathrm{opt}(G_{\text{vis}})"/>, so its cost is{" "}
                            <InlineMath math="\le C_\Theta"/>.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> Theta*가 비용이{" "}
                            <InlineMath math="C_\Theta = \sum_i \lVert v_i - v_{i+1} \rVert"/>인
                            polyline <InlineMath math="v_0, v_1, \dots, v_k"/>를 반환했다고 하자. 모든{" "}
                            <InlineMath math="v_i"/>는 셀 중심이다. Theta*는 line of sight가 있는 부모
                            링크만 남기므로, 이어진 두 점 사이에는 항상 line of sight가 있다.
                        </p>
                        <BlockMath math="(v_i, v_{i+1}) \in E \;\;\forall i \;\Rightarrow\; v_0 \dots v_k \text{ 는 } G_{\text{vis}} \text{ 의 경로} \;\Rightarrow\; \mathrm{opt}(G_{\text{vis}}) \le C_\Theta"/>
                        <Terms items={[
                            ["v_0, \\dots, v_k", "Theta* polyline의 꼭짓점들. 전부 셀 중심이고, 연속한 쌍은 서로 보인다"],
                            ["E", <>셀 중심 visibility graph <InlineMath math="G_{\text{vis}}"/>의 edge 집합. line of sight가 있는 셀 쌍이고 weight는 직선거리</>],
                            ["C_\\Theta", "Theta* 경로의 총비용"],
                            ["\\mathrm{opt}(G_{\\text{vis}})", <><InlineMath math="G_{\text{vis}}"/> 최단 경로의 비용. Visibility A*가 반환하는 값</>],
                        ]}/>
                        <p>
                            consistent heuristic을 쓴 A*는{" "}
                            <InlineMath math="\mathrm{opt}(G_{\text{vis}})"/>를 반환하므로 비용이{" "}
                            <InlineMath math="C_\Theta"/> 이하다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Worked Example", "손으로 따라가는 예제")}</h2>
            <T
                en={<>
                    <p>
                        The map is the 3 × 5 example on which Theta* returns 4.828: (1, 3) is
                        blocked, the start is (2, 4), and the goal is (0, 0).
                    </p>
                </>}
                ko={<>
                    <p>
                        Theta*가 4.828을 반환했던 3 × 5 지도를 쓴다. (1, 3)이 막혀 있고 시작은 (2, 4), 목표는 (0, 0)이다.
                    </p>
                </>}
            />
            <ExampleGrid
                rows={[".....", "...#.", "....."]} start={[2, 4]} goal={[0, 0]}
                polylines={[
                    {points: [[4.5, 2.5], [3.5, 2.5], [0.5, 0.5]], tone: "path", label: t("Visibility A*, 4.606", "Visibility A*, 4.606")},
                    {points: [[4.5, 2.5], [3, 2], [0.5, 0.5]], tone: "accent", dashed: true, label: t("true shortest path, 4.497", "실제 최단 경로, 4.497")},
                ]}
                caption={t("Turning at a cell centre and turning at the obstacle corner", "셀 중심에서 꺾는 경로와 장애물 모서리에서 꺾는 경로")}/>
            <table>
                <thead>
                <tr><th><T en={<>expanded <InlineMath math="s"/></>} ko={<>확장한 <InlineMath math="s"/></>}/></th><th><InlineMath math="f(s)"/></th><th><T en={<>visible cells relaxed, with <InlineMath math="f"/></>} ko={<>relax 한 보이는 셀과 <InlineMath math="f"/></>}/></th></tr>
                </thead>
                <tbody>
                <tr><td>(2,4)</td><td>4.472</td><td>{t("(2,3) 4.606, (2,2) 4.828, (1,0) 5.123, (1,4) 5.123, (2,1) 5.236, (0,4) 6.000, (2,0) 6.000", "(2,3) 4.606, (2,2) 4.828, (1,0) 5.123, (1,4) 5.123, (2,1) 5.236, (0,4) 6.000, (2,0) 6.000")}</td></tr>
                <tr><td>(2,3)</td><td>4.606</td><td><T en={<>(0,0) <InlineMath math="1 + \sqrt{13} = 4.606"/>, (1,1) <InlineMath math="1 + \sqrt{5} + \sqrt{2} = 4.650"/></>} ko={<>(0,0) <InlineMath math="1 + \sqrt{13} = 4.606"/>, (1,1) <InlineMath math="1 + \sqrt{5} + \sqrt{2} = 4.650"/></>}/></td></tr>
                <tr><td>(0,0)</td><td>4.606</td><td>{t("goal, stop", "목표, 종료")}</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        Three expansions suffice, against five for Theta*. The parent (2, 3) of the
                        goal is found because (2, 3) offers an edge to every cell it sees. The cost
                        is hidden in the first row: expanding the start tests every free cell of the
                        map.
                    </p>
                    <p>
                        On the benchmark maps the totals are as follows.
                    </p>
                </>}
                ko={<>
                    <p>
                        Theta*는 다섯 번, Visibility A*는 세 번 확장한다. (2, 3)이 자기가 보는 모든 셀에 edge를 제시하므로 목표의
                        부모로 (2, 3)이 발견된다. 비용은 첫 행에 숨어 있다. 시작점을 확장할 때 지도의 모든 free 셀을 검사하기 때문이다.
                    </p>
                    <p>
                        벤치마크 맵에서 측정한 결과는 다음과 같다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("map", "맵")}</th><th>{t("cost, Theta*", "비용, Theta*")}</th><th>{t("cost, Visibility A*", "비용, Visibility A*")}</th><th>{t("expansions, Theta*", "확장, Theta*")}</th><th>{t("expansions, Visibility A*", "확장, Visibility A*")}</th><th>{t("line-of-sight tests, Theta*", "line-of-sight 검사, Theta*")}</th><th>{t("line-of-sight tests, Visibility A*", "line-of-sight 검사, Visibility A*")}</th></tr>
                </thead>
                <tbody>
                <tr><td>open01</td><td>24.2405</td><td>24.2080</td><td>66</td><td>38</td><td>291</td><td>10,292</td></tr>
                <tr><td>maze01</td><td>27.7478</td><td>27.7478</td><td>104</td><td>95</td><td>367</td><td>27,772</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        On maze01 the additional tests, 76 times as many, buy nothing, because
                        Theta* had already found the optimal cell-centre polyline. The planner is
                        therefore useful mainly as a reference against which any-angle planners are
                        measured, and on small maps. In the worst case every free cell is expanded,
                        which costs <InlineMath math="O(|V|^2 L)"/> cell reads for a longest segment
                        of <InlineMath math="L"/> cells.
                    </p>
                </>}
                ko={<>
                    <p>
                        maze01에서는 검사를 76배 더 했지만 얻은 것이 없다. Theta*가 이미 셀 중심 기준의 최적 polyline을 찾았기 때문이다.
                        그래서 이 planner는 주로 any-angle planner의 결과를 비교하는 기준으로, 또는 작은 맵에서 쓴다. 최악의 경우
                        free 셀을 모두 확장하며, 가장 긴 선분이 셀 <InlineMath math="L"/>개를 지날 때 셀을{" "}
                        <InlineMath math="O(|V|^2 L)"/>번 읽는다.
                    </p>
                </>}
            />

            <h2>{t("Gap to the True Shortest Path", "실제 최단 경로와의 차이")}</h2>
            <T
                en={<>
                    <p>
                        The classical graph turns at obstacle corners and this one at cell centres.
                        Two different effects make its result longer.
                    </p>
                    <p>
                        <strong>Displaced turning points.</strong> Suppose the true shortest path
                        turns at the corners <InlineMath math="b_1, \dots, b_k"/>, and suppose each
                        corner can be replaced by a free cell centre <InlineMath math="v_i"/> next
                        to it such that consecutive centres still see each other. The nearest
                        centres are half a cell diagonal away. Applying the triangle inequality to
                        both segments at each turn gives
                    </p>
                </>}
                ko={<>
                    <p>
                        고전적인 그래프는 장애물의 모서리에서, 이 그래프는 셀 중심에서 꺾는다. 결과가 길어지는 원인은 두 가지이고 성질이 서로 다르다.
                    </p>
                    <p>
                        <strong>꺾는 점의 이동.</strong> 실제 최단 경로가 모서리{" "}
                        <InlineMath math="b_1, \dots, b_k"/>에서 꺾인다고 하자. 각 모서리를 바로 옆 free 셀의 중심{" "}
                        <InlineMath math="v_i"/>로 바꾸어도 이어진 중심끼리 여전히 서로 보인다고 가정한다. 가장 가까운 셀 중심은 셀
                        대각선의 절반만큼 떨어져 있다. 꺾을 때마다 양쪽 구간에 삼각 부등식을 적용하면 다음을 얻는다.
                    </p>
                </>}
            />
            <BlockMath math="\mathrm{opt}(G_{\text{vis}}) \;\le\; L^* + 2k \cdot \frac{\sqrt{2}}{2}\,\rho \;=\; L^* + \sqrt{2}\,k\,\rho"/>
            <Terms items={[
                ["\\mathrm{opt}(G_{\\text{vis}})", t("length of the shortest cell-centre polyline", "셀 중심을 지나는 가장 짧은 polyline의 길이")],
                ["L^*", <T en={<><strong>new term:</strong> length of the true shortest path</>} ko={<><strong>새로 추가된 항.</strong> 실제 최단 경로의 길이</>}/>],
                ["k", t("number of turns of the true shortest path", "실제 최단 경로가 꺾이는 횟수")],
                ["\\rho", t("cell size of the map", "지도의 셀 크기")],
            ]}/>
            <T
                en={<>
                    <p>
                        This part vanishes as the resolution increases. The table refines the
                        example map by replacing each cell with <InlineMath math="m \times m"/>{" "}
                        smaller ones, and lengths are given in original cells.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 차이는 해상도를 높이면 사라진다. 아래 표는 예제 지도의 셀을 각각 <InlineMath math="m \times m"/>개로
                        나누어 계산한 결과이고, 길이는 원래 셀 단위다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("cells per original cell", "원래 셀당 셀 수")}</th><th>A*</th><th>Theta*</th><th>Visibility A*</th><th>{t("true shortest path (Anya)", "실제 최단 경로 (Anya)")}</th></tr>
                </thead>
                <tbody>
                <tr><td><InlineMath math="1 \times 1"/></td><td>4.828</td><td>4.828</td><td>4.606</td><td>4.497</td></tr>
                <tr><td><InlineMath math="3 \times 3"/></td><td>4.828</td><td>4.512</td><td>4.512</td><td>4.497</td></tr>
                <tr><td><InlineMath math="5 \times 5"/></td><td>4.828</td><td>4.534</td><td>4.505</td><td>4.497</td></tr>
                <tr><td><InlineMath math="7 \times 7"/></td><td>4.828</td><td>4.522</td><td>4.502</td><td>4.497</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The A* column does not change, because the restriction to 45° directions is
                        independent of the cell size.
                    </p>
                    <p>
                        <strong>Routes that exist in one model only.</strong> The assumption that
                        the centres see each other can fail. The line-of-sight test forbids cutting
                        an obstacle corner, and the path of the classical graph touches it. Take a
                        map of 2 × 2 cells with only (0, 1) blocked, the start at (0, 0), and the
                        goal at (1, 1). The straight segment touches the corner of the blocked cell.
                        In the plane it is a valid path of length <InlineMath math="\sqrt{2}"/>, and
                        the cell-centre graph has to go through (1, 0) at length{" "}
                        <InlineMath math="2"/>. If a passage is open only to a path that touches a
                        corner, the cell-centre planner has to go around the whole obstacle, and the
                        ratio has no fixed bound. On a random 7 × 8 map the two lengths were 11.71
                        and 1.41. Refinement does remove this difference in the limit, because a
                        finer grid opens cells beside the corner, but at a given resolution it is
                        not small.
                    </p>
                    <p>
                        For a robot this second difference is a matter of definition. A path that
                        touches a corner has zero clearance, and both models rely on obstacles
                        having been inflated by the robot radius beforehand.
                    </p>
                    <p>
                        Anya, the next algorithm, uses the obstacle corners as turning points while
                        still working on the grid, and it returns the shortest path of the plane.
                    </p>
                </>}
                ko={<>
                    <p>
                        A* 열은 변하지 않는다. 45° 방향으로 제한되는 데서 오는 손실은 셀 크기와 관계가 없기 때문이다.
                    </p>
                    <p>
                        <strong>한 모형에만 있는 경로.</strong> 셀 중심끼리 서로 보인다는 가정이 깨질 수 있다. line-of-sight 검사는
                        장애물 모서리를 스치는 선분을 허용하지 않는데, 고전적인 그래프의 경로는 모서리에 닿는다. 2 × 2 지도에서 (0, 1)만 막혀 있고
                        시작이 (0, 0), 목표가 (1, 1)이라 하자. 두 점을 잇는 선분은 막힌 셀의 모서리에 닿는다. 평면에서는 길이가{" "}
                        <InlineMath math="\sqrt{2}"/>인 유효한 경로지만, 셀 중심 그래프에서는 (1, 0)을 거쳐야 하므로 길이가{" "}
                        <InlineMath math="2"/>다. 모서리에 닿아야만 지날 수 있는 통로라면 셀 중심 planner는 장애물 전체를 돌아가야
                        하고, 두 길이의 비율에는 정해진 한계가 없다. 무작위로 만든 7 × 8 지도에서 두 길이가 11.71과 1.41인 경우가 있었다.
                        grid를 잘게 나누면 모서리 옆에 지나갈 셀이 생기므로 극한에서는 이 차이도 없어지지만, 정해진 해상도에서는 작다고 할 수 없다.
                    </p>
                    <p>
                        로봇에게 이 두 번째 차이는 정의의 문제다. 모서리에 닿는 경로는 여유 거리가 0이고, 두 모형 모두 장애물을 로봇 반지름만큼 미리
                        inflation 했다고 전제한다.
                    </p>
                    <p>
                        다음 알고리즘인 Anya는 grid 위에서 장애물의 모서리를 꺾는 점으로 써서 평면의 최단 경로를 반환한다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    In the sandbox, the best route passes between two staggered slabs. Visibility A*
                    finds it in 9 expansions with cost 18.44. The dashed Theta* path turns at a worse
                    cell and costs 18.69, after 38 expansions. The replay below
                    shows the repository demo on the benchmark maps. A single expansion can cover a
                    large part of the map.
                </p>}
                ko={<p>
                    sandbox에는 엇갈린 슬래브 두 개가 있고, 최적 경로는 그 사이를 지난다. Visibility
                    A*는 9번의 확장으로 비용 18.44인 경로를 찾는다. 점선으로 겹친 Theta*는 38번
                    확장하고, 덜 좋은 셀에서 꺾어 비용이 18.69다. 아래 replay는
                    저장소 demo를 벤치마크 맵에서 실행한 것이다. 확장 한 번이 맵의 넓은 영역을
                    덮는다.
                </p>}
            />
            <VisibilitySandbox/>
            <TraceReplay algo="visibility_astar" maps={["open01", "maze01"]} label={t(
                "Traces recorded from the repository's Visibility A* demo. Each expansion relaxes every cell it can see. It expands 38 nodes on open01 and 95 on maze01, against 66 and 104 for Theta*",
                "저장소의 Visibility A* demo를 실행해 기록한 trace. 확장할 때마다 보이는 모든 셀을 relax 한다. 확장 수는 open01에서 38개, maze01에서 95개다 (Theta*는 66개, 104개)",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The successor loop scans the start's component for visible intervals, and the rest is
                    the same A* as before.
                </p>}
                ko={<p>
                    successor 루프에서 시작점의 연결 성분을 훑어 보이는 interval을 찾고, 나머지는 앞에서
                    본 A*와 같다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/visibility_astar.py",
                            code: visPy,
                            href: `${REPO}/python/navigation/global_planning/search/visibility_astar.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/visibility_astar.cpp",
                            code: visCpp,
                            href: `${REPO}/cpp/src/global_planning/search/visibility_astar.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete Visibility A* implementation",
                    "Visibility A* 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    T. Lozano-Pérez, M. A. Wesley,{" "}
                    <a href="https://doi.org/10.1145/359156.359164" target="_blank"
                       rel="noopener noreferrer">
                        <em>An Algorithm for Planning Collision-Free Paths Among Polyhedral
                            Obstacles</em>
                    </a>,
                    Communications of the ACM, 1979.
                </li>
                <li>
                    K. Daniel, A. Nash, S. Koenig, A. Felner,{" "}
                    <a href="https://doi.org/10.1613/jair.2994" target="_blank"
                       rel="noopener noreferrer">
                        <em>Theta*: Any-Angle Path Planning on Grids</em>
                    </a>,
                    Journal of Artificial Intelligence Research, 2010.
                </li>
                <li>
                    I. Pohl,{" "}
                    <a href="https://doi.org/10.1016/0004-3702(70)90007-X" target="_blank"
                       rel="noopener noreferrer">
                        <em>Heuristic Search Viewed as Path Finding in a Graph</em>
                    </a>,
                    Artificial Intelligence, 1970.
                </li>
                <li>
                    E. Welzl,{" "}
                    <a href="https://doi.org/10.1016/0020-0190(85)90044-4" target="_blank"
                       rel="noopener noreferrer">
                        <em>Constructing the Visibility Graph for n-Line Segments in O(n²) Time</em>
                    </a>,
                    Information Processing Letters, 20(4):167–171, 1985.
                </li>
                <li>
                    S. K. Ghosh, D. M. Mount,{" "}
                    <a href="https://doi.org/10.1137/0220055" target="_blank"
                       rel="noopener noreferrer">
                        <em>An Output-Sensitive Algorithm for Computing Visibility Graphs</em>
                    </a>,
                    SIAM Journal on Computing, 20(5):888–910, 1991.
                </li>
                <li>
                    J. Canny, J. Reif,{" "}
                    <a href="https://doi.org/10.1109/SFCS.1987.42" target="_blank"
                       rel="noopener noreferrer">
                        <em>New Lower Bound Techniques for Robot Motion Planning Problems</em>
                    </a>,
                    IEEE Symposium on Foundations of Computer Science (FOCS), 1987.
                </li>
            </ol>
        </>
    )
}

export default VisibilityAstar
