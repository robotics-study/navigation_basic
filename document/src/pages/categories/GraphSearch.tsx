import {T, useTr} from "../../libs/i18n";
import Terms from "../../components/math/Terms";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import GridAsGraph from "../../components/panels/intro/GridAsGraph";
import DijkstraVsAstarLive from "../../components/panels/intro/DijkstraVsAstarLive";

const GraphSearch = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Graph search is the older of the two global-planning families. It discretizes the
                    world into a graph and then searches that graph systematically. Thirteen planners on
                    this site belong to it. They share the same basic loop and differ mainly in what they
                    give up for speed.
                </p>}
                ko={<p>
                    Graph search는 global planning의 두 계열 중 더 오래된 쪽이다. 세계를 그래프로 이산화한 뒤 그
                    그래프를 체계적으로 탐색한다. 이 사이트의 planner 열세 개가 여기에 속한다. 기본 루프는 모두
                    같고, 속도를 위해 무엇을 포기하는지가 주로 다르다.
                </p>}
            />

            <h2>{t("What Graph Search Is", "Graph Search란")}</h2>
            <T
                en={<p>
                    Two decisions turn an occupancy grid into a graph: which cells
                    are <em>vertices</em> (the free ones), and which pairs are <em>edges</em>{" "}
                    (4- or 8-connected neighbors, with costs 1 and <InlineMath math="\sqrt{2}"/>).
                    "Find a path for the robot" then becomes "find a least-cost path in a graph", a
                    problem studied since the 1950s. Discretization has its limits. The quality of the
                    answer depends on the resolution, and the graph grows exponentially with the dimension
                    of the state.
                </p>}
                ko={<p>
                    occupancy grid는 두 가지를 정하면 그래프가 된다. 하나는 어떤 셀을{" "}
                    <em>vertex</em>로 볼지(자유 셀)이고, 다른 하나는 어떤 쌍을 <em>edge</em>로 이을지(4- 또는
                    8-connected 이웃, 비용은 1과 <InlineMath math="\sqrt{2}"/>)다. 그러면 로봇의 경로를 찾는
                    문제가 그래프에서 최소 비용 경로를 찾는 문제가 된다. 1950년대부터 연구된 문제다. 이산화에는
                    한계도 있다. 답의 품질은 해상도에 따라 달라지고, 그래프 크기는 상태 차원에 따라 지수적으로
                    커진다.
                </p>}
            />

            <GridAsGraph/>

            <h2>{t("The Search Model", "탐색 모델")}</h2>
            <T
                en={<>
                    <p>
                        The algorithms in this category see the map through a small interface.{" "}
                        <code>neighbors(state)</code> lists the neighbors with their edge costs, and{" "}
                        <code>heuristic(a, b)</code> estimates the cost between two states. They also share
                        one skeleton: keep a frontier of discovered states, repeatedly take the one with
                        the best priority, and relax its outgoing edges. The priority usually has this
                        form:
                    </p>
                    <BlockMath math="f(n) = g(n) + w \cdot h(n)"/>
                    <Terms items={[
                        ["f(n)", <>priority of node <InlineMath math="n"/> in the frontier. The smallest pops first</>],
                        ["g(n)", <>actual cost of the cheapest path found so far from the start to <InlineMath math="n"/></>],
                        ["h(n)", <>heuristic estimate of the remaining cost from <InlineMath math="n"/> to the goal</>],
                        ["w", <>heuristic weight: <InlineMath math="w = 0"/> is Dijkstra, <InlineMath math="w = 1"/> is A*, <InlineMath math="w > 1"/> is greedier weighted A*</>],
                    ]}/>
                    <p>
                        The choice of the priority <InlineMath math="f"/> determines the algorithm. BFS uses
                        the hop count, Dijkstra uses <InlineMath math="g"/> alone, A* adds an admissible{" "}
                        <InlineMath math="h"/>, and weighted A* inflates it. Most of the other algorithms
                        add one idea to this skeleton.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 카테고리의 알고리즘은 간단한 인터페이스로 지도를 본다.{" "}
                        <code>neighbors(state)</code>는 이웃과 edge 비용을 나열하고,{" "}
                        <code>heuristic(a, b)</code>는 두 상태 사이의 비용을 추정한다. 뼈대도 같다. 발견한
                        상태를 frontier에 두고, 우선순위가 가장 좋은 것을 꺼내 나가는 edge를 relax하는 일을
                        반복한다. 우선순위는 보통 다음과 같다:
                    </p>
                    <BlockMath math="f(n) = g(n) + w \cdot h(n)"/>
                    <Terms items={[
                        ["f(n)", <>frontier에서 노드 <InlineMath math="n"/>의 우선순위. 가장 작은 것부터 꺼낸다</>],
                        ["g(n)", <>시작에서 <InlineMath math="n"/>까지 지금까지 찾은 가장 싼 경로의 실제 비용</>],
                        ["h(n)", <><InlineMath math="n"/>에서 목표까지 남은 비용의 heuristic 추정치</>],
                        ["w", <>heuristic 가중치. <InlineMath math="w = 0"/>이면 Dijkstra, <InlineMath math="w = 1"/>이면 A*, <InlineMath math="w > 1"/>이면 더 greedy인 weighted A*</>],
                    ]}/>
                    <p>
                        우선순위 <InlineMath math="f"/>에 따라 알고리즘이 달라진다. BFS는 hop 수를, Dijkstra는{" "}
                        <InlineMath math="g"/>만 쓴다. A*는 admissible <InlineMath math="h"/>를 더하고,
                        weighted A*는 그 비중을 키운다. 나머지 알고리즘은 대부분 이 뼈대에 아이디어 하나를 더한
                        것이다.
                    </p>
                </>}
            />

            <T
                en={<p>
                    The figure below shows the effect of <InlineMath math="w"/>. Both runs share the map,
                    the start, and the goal. Dijkstra (<InlineMath math="w = 0"/>) has no heuristic, so it
                    expands in every direction. The gray area marks every cell it touched.
                    A* (<InlineMath math="w = 1"/>) adds an estimate of the remaining distance and
                    concentrates its expansion toward the goal. Both return a path of the same least cost,
                    but A* examines a smaller part of the graph.
                </p>}
                ko={<p>
                    아래 그림은 <InlineMath math="w"/>의 효과를 보여준다. 두 실행은 맵, 시작, 목표가 같다.
                    Dijkstra(<InlineMath math="w = 0"/>)는 heuristic이 없어 사방으로 확장한다. 회색 영역이
                    탐색한 셀이다. A*(<InlineMath math="w = 1"/>)는 남은 거리의 추정치를 더해 목표 쪽을 집중적으로
                    확장한다. 둘이 반환하는 경로의 비용은 같지만, A*는 그래프의 더 작은 부분만 본다.
                </p>}
            />
            <DijkstraVsAstarLive/>

            <h2>{t("Guarantees", "보장")}</h2>
            <T
                en={<ul>
                    <li><strong>Completeness</strong>: on a finite graph, if a path exists it is
                        found.</li>
                    <li><strong>Optimality</strong>: Dijkstra and A* (admissible{" "}
                        <InlineMath math="h"/>) return least-cost paths <em>on the graph</em>. Any-angle
                        variants narrow the gap between the graph optimum and the true shortest path.</li>
                    <li><strong>Cost</strong>: the graph grows exponentially with the state dimension, and
                        in practice memory for the frontier and closed set often runs out first. Anytime
                        variants address limited planning time, and incremental variants reuse earlier
                        search results when the map changes.</li>
                </ul>}
                ko={<ul>
                    <li><strong>completeness</strong>: 유한 그래프에서 경로가 존재하면 반드시 찾는다.</li>
                    <li><strong>최적성</strong>: Dijkstra와 A*(admissible <InlineMath math="h"/>)는{" "}
                        <em>그래프 위에서</em> 최소 비용 경로를 반환한다. any-angle 변형은 그래프 위의 최적
                        경로와 실제 최단 경로의 차이를 줄인다.</li>
                    <li><strong>비용</strong>: 그래프 크기는 상태 차원에 지수적으로 커진다. 실제로는 frontier와
                        closed 집합의 메모리가 먼저 부족해지는 경우가 많다. anytime 변형은 계획 시간이 제한될 때
                        쓰고, incremental 변형은 지도가 바뀌었을 때 이전 탐색 결과를 재사용한다.</li>
                </ul>}
            />

            <h2>{t("Overview of the Algorithms", "알고리즘 분류")}</h2>
            <T
                en={<ul>
                    <li><strong>Foundations</strong> — BFS (uniform hops), Dijkstra (weighted costs),
                        A* (heuristic guidance). The rest build on these.</li>
                    <li><strong>Anytime &amp; incremental</strong> — ARA* (start greedy, tighten the
                        bound), LPA* and D* Lite (repair the plan when the map changes), AD* (both at
                        once).</li>
                    <li><strong>Any-angle</strong> — Theta* and Lazy Theta* (shortcut parents during
                        search), Visibility A* (plan on the visibility graph), Anya (optimal
                        any-angle search over intervals).</li>
                    <li><strong>Structure exploitation</strong> — Jump Point Search prunes the grid's
                        symmetric paths and expands far fewer nodes.</li>
                    <li><strong>Kinematics-aware</strong> — Hybrid A* searches over continuous
                        headings with motion primitives and produces paths a car can follow.</li>
                </ul>}
                ko={<ul>
                    <li><strong>기초</strong>: BFS(균일 hop), Dijkstra(균일하지 않은 비용),
                        A*(heuristic 유도). 나머지는 이 셋을 바탕으로 한다.</li>
                    <li><strong>Anytime &amp; incremental</strong>: ARA*(greedy로 시작해 suboptimality bound를 점차
                        줄인다), LPA*와 D* Lite(지도가 바뀌면 계획을 수정한다), AD*(둘을 함께 한다).</li>
                    <li><strong>Any-angle</strong>: Theta*와 Lazy Theta*(탐색 중 부모를 shortcut으로
                        잇는다), Visibility A*(visibility graph 위에서 계획한다), Anya(interval 단위로 탐색해
                        최적 any-angle 경로를 찾는다).</li>
                    <li><strong>구조 활용</strong>: Jump Point Search는 grid의 대칭 경로를 pruning해 훨씬
                        적은 노드를 확장한다.</li>
                    <li><strong>kinematics 고려</strong>: Hybrid A*는 motion primitive로 연속 heading을 탐색해,
                        차량이 따라갈 수 있는 경로를 만든다.</li>
                </ul>}
            />
        </>
    )
}

export default GraphSearch
