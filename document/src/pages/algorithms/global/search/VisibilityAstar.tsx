import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import VisibilityFan from "../../../../components/panels/global/visibility_astar/VisibilityFan";
import VisibilitySandbox from "../../../../components/panels/global/visibility_astar/VisibilitySandbox";
import visPy from "../../../../../../python/navigation/global_planning/search/visibility_astar.py?raw";
import visCpp from "../../../../../../cpp/src/global_planning/search/visibility_astar.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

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
                        <InlineMath math="(u, v) \in E"/>이고, 가중치는 유클리드 거리{" "}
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
                            ["E", <>셀 중심 visibility graph <InlineMath math="G_{\text{vis}}"/>의 edge 집합. line of sight가 있는 셀 쌍이고 가중치는 직선거리</>],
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

            <h2>{t("Gap to the True Shortest Path", "실제 최단 경로와의 차이")}</h2>
            <T
                en={<>
                    <p>
                        The classical visibility graph places vertices at <em>obstacle
                        corners</em>, because a shortest path in the plane only turns
                        there. Cell centres stand in for those corners and are off by up to half
                        a cell diagonal per turn, so the cell-centre optimum can be longer than the
                        true one. The gap is small and shrinks with the grid resolution, but more
                        search does not remove it, because the right turning point is not in the
                        vertex set.
                    </p>
                    <p>
                        Anya, the next algorithm, closes this gap while still working on the grid. It
                        searches over contiguous <em>row intervals</em> instead of cells and places
                        the turning points at obstacle corners, which gives the true Euclidean
                        optimum.
                    </p>
                </>}
                ko={<>
                    <p>
                        고전적인 visibility graph는 vertex를 <em>장애물 모서리</em>에 둔다. 평면의
                        최단 경로는 그곳에서만 꺾이기 때문이다. 셀 중심은 이 모서리를 대신하는
                        점이라, 꺾을 때마다 최대 셀 대각선의 절반만큼 어긋난다. 그래서 셀 중심
                        최적은 실제 최적보다 길 수 있다. 차이는 작고 grid 해상도를 높이면 줄어든다.
                        하지만 올바른 꺾임 지점이 vertex 집합에 없으므로 탐색을 더 해도 없어지지는
                        않는다.
                    </p>
                    <p>
                        다음 알고리즘인 Anya는 grid 위에서 이 차이를 없앤다. 셀 대신 행 위의 연속된{" "}
                        <em>interval</em>을 탐색하고, 꺾는 지점을 장애물 모서리에 둔다. 그 결과 실제
                        유클리드 최적을 찾는다.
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
            </ol>
        </>
    )
}

export default VisibilityAstar
