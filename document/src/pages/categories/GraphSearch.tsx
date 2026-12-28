import {T, useTr} from "../../libs/i18n";
import Terms from "../../components/math/Terms";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Pseudocode from "../../components/Pseudocode";
import Proof from "../../components/Proof";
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
            <T
                en={<>
                    <p>
                        <strong>The problem on the graph.</strong> Let{" "}
                        <InlineMath math="G = (V, E)"/> be the graph,{" "}
                        <InlineMath math="c(u, v) \ge 0"/> the cost of edge{" "}
                        <InlineMath math="(u, v)"/>, <InlineMath math="s"/> the start, and{" "}
                        <InlineMath math="t"/> the goal. A path is a sequence of vertices joined by
                        edges, and its cost is the sum of the edge costs. The search has to return a
                        path of minimum cost,
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>그래프 위의 문제.</strong> 그래프를 <InlineMath math="G = (V, E)"/>, edge{" "}
                        <InlineMath math="(u, v)"/>의 비용을 <InlineMath math="c(u, v) \ge 0"/>, 시작점을{" "}
                        <InlineMath math="s"/>, 목표를 <InlineMath math="t"/>라 하자. 경로는 edge로 이어진
                        vertex의 나열이고, 비용은 edge 비용의 합이다. 탐색은 비용이 최소인 경로를 반환해야 한다.
                    </p>
                </>}
            />
            <BlockMath math="C^* \;=\; \min_{\substack{v_0, v_1, \dots, v_k \\ v_0 = s,\; v_k = t}} \; \sum_{i=1}^{k} c(v_{i-1}, v_i)"/>
            <Terms items={[
                ["C^*", <T en={<>cost of a cheapest path from the start to the goal, <InlineMath math="\infty"/> if none exists</>} ko={<>시작점에서 목표까지의 최소 비용. 경로가 없으면 <InlineMath math="\infty"/>다</>}/>],
                ["v_0, \\dots, v_k", <T en={<>vertices of the path. The number of edges <InlineMath math="k"/> is free</>} ko={<>경로의 vertex. edge의 수 <InlineMath math="k"/>는 정해져 있지 않다</>}/>],
                ["c(v_{i-1}, v_i)", <T en={<>cost of the <InlineMath math="i"/>-th edge. On the grid it is <InlineMath math="1"/> or <InlineMath math="\sqrt{2}"/>, in cells</>} ko={<><InlineMath math="i"/>번째 edge의 비용. grid에서는 셀 단위로 <InlineMath math="1"/> 또는 <InlineMath math="\sqrt{2}"/>다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Size of the graph.</strong> Each cell of an 8-connected grid has at
                        most 8 neighbours, and each edge is shared by two cells, so{" "}
                        <InlineMath math="|E| \le 4|V|"/>. A building of 20 m × 20 m at a resolution
                        of 5 cm has <InlineMath math="400^2 = 160\,000"/> cells and at most 640,000
                        edges. Adding a heading in steps of 5° multiplies the number of vertices by
                        72, which gives 11.5 million. A six-joint arm with 100 steps per joint would
                        have <InlineMath math="100^6 = 10^{12}"/> vertices and cannot be searched
                        this way. For this reason the edges are not stored. They are generated when
                        a vertex is expanded.
                    </p>
                    <p>
                        <strong>Discretisation error.</strong> The minimum is taken over grid paths
                        only. In open space an 8-connected path is up to 8.2% longer than the
                        straight line, whatever the resolution. The derivation is on the Theta*
                        page. A passage narrower than one cell can also disappear when a partly
                        covered cell is marked as blocked. The search is exact on the graph, and
                        these errors are introduced before it starts.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>그래프의 크기.</strong> 8-connected grid에서 셀의 이웃은 많아야 8개이고 edge 하나를 두 셀이
                        공유하므로 <InlineMath math="|E| \le 4|V|"/>다. 20 m × 20 m 건물을 5 cm 해상도로 나타내면 셀이{" "}
                        <InlineMath math="400^2 = 160\,000"/>개, edge는 많아야 64만 개다. 5° 간격의 heading을
                        더하면 vertex가 72배가 되어 1,150만 개가 된다. 관절이 여섯 개인 팔을 관절마다 100단계로 나누면 vertex가{" "}
                        <InlineMath math="100^6 = 10^{12}"/>개라 이 방식으로는 탐색할 수 없다. 이런 이유로 edge는 저장하지
                        않고 vertex를 확장할 때 생성한다.
                    </p>
                    <p>
                        <strong>이산화 오차.</strong> 최솟값은 grid 경로 중에서만 찾는다. 장애물이 없는 곳에서 8-connected 경로는
                        해상도와 상관없이 직선보다 최대 8.2% 길다. 유도 과정은 Theta* 페이지에 있다. 셀보다 좁은 통로는 일부만 가려진 셀이 막힌
                        것으로 표시되면서 사라질 수도 있다. 탐색 자체는 그래프 위에서 정확하며, 이 오차들은 탐색을 시작하기 전에 생긴다.
                    </p>
                </>}
            />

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
                        ["w", <>heuristic weight. <InlineMath math="w = 0"/>이면 Dijkstra, <InlineMath math="w = 1"/>이면 A*, <InlineMath math="w > 1"/>이면 더 greedy인 weighted A*</>],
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
            <T
                en={<>
                    <p>
                        The common skeleton can be written down once. The pages of this category
                        state what they change in it.
                    </p>
                </>}
                ko={<>
                    <p>
                        공통 뼈대는 한 번만 적어 두면 된다. 이 카테고리의 각 페이지는 여기서 무엇을 바꾸는지 설명한다.
                    </p>
                </>}
            />
            <Pseudocode code={`g[s] ← 0;  g[v] ← ∞ for all other v;  insert s into OPEN     # 1
while OPEN is not empty:
    u ← vertex in OPEN with the smallest f                    # 2
    if u = t:  return the path given by the parents           # 3
    remove u from OPEN
    for each neighbor v of u:
        if g[u] + c(u, v) < g[v]:                             # 4
            g[v] ← g[u] + c(u, v);  parent[v] ← u
            insert v into OPEN with key f(v) = g[v] + w·h(v)  # 5
return failure`}/>
            <T
                en={<>
                    <ol>
                        <li>
                            OPEN is the frontier: vertices that have been discovered and whose edges
                            have not been relaxed with their current cost.
                        </li>
                        <li>
                            The choice of <InlineMath math="f"/> decides the order. Any-angle
                            planners keep this line and change the parents.
                        </li>
                        <li>
                            The goal is tested when it is removed from OPEN and not when it is
                            discovered. A cheaper path to it may still be found in between.
                        </li>
                        <li>
                            This step is the <em>relaxation</em>. It keeps <InlineMath math="g(v)"/>{" "}
                            equal to the cost of the best path found so far.
                        </li>
                        <li>
                            A vertex whose cost drops after its expansion enters OPEN again. With a
                            consistent heuristic and <InlineMath math="w = 1"/> this never happens,
                            and a closed set can be used to skip expanded vertices. ARA* postpones
                            such vertices to the next iteration.
                        </li>
                    </ol>
                </>}
                ko={<>
                    <ol>
                        <li>
                            OPEN이 frontier다. 발견했지만 현재 비용으로 edge를 아직 relax하지 않은 vertex가 들어 있다.
                        </li>
                        <li>
                            <InlineMath math="f"/>를 어떻게 정하느냐에 따라 순서가 달라진다. any-angle planner는 이 줄을
                            그대로 두고 부모를 바꾼다.
                        </li>
                        <li>
                            목표는 발견할 때가 아니라 OPEN에서 꺼낼 때 검사한다. 그 사이에 더 싼 경로가 발견될 수 있기 때문이다.
                        </li>
                        <li>
                            이 단계가 <em>relaxation</em>이다. <InlineMath math="g(v)"/>를 지금까지 찾은 가장 싼 경로의
                            비용으로 유지한다.
                        </li>
                        <li>
                            확장한 뒤에 비용이 줄어든 vertex는 OPEN에 다시 들어간다. heuristic이 consistent하고{" "}
                            <InlineMath math="w = 1"/>이면 이런 일은 생기지 않으므로 closed set으로 확장한 vertex를 건너뛸
                            수 있다. ARA*는 이런 vertex의 처리를 다음 반복으로 미룬다.
                        </li>
                    </ol>
                </>}
            />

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
            <T
                en={<>
                    <p>
                        Optimality and bounded suboptimality follow from one argument. Let{" "}
                        <InlineMath math="h^*(n)"/> be the true remaining cost from{" "}
                        <InlineMath math="n"/> to the goal. A heuristic is <em>admissible</em> if{" "}
                        <InlineMath math="h(n) \le h^*(n)"/> for every <InlineMath math="n"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        최적성과 suboptimality bound는 같은 논증에서 나온다. <InlineMath math="n"/>에서 목표까지 실제로 남은
                        비용을 <InlineMath math="h^*(n)"/>이라 하자. 모든 <InlineMath math="n"/>에서{" "}
                        <InlineMath math="h(n) \le h^*(n)"/>이면 heuristic이 <em>admissible</em>하다고 한다.
                    </p>
                </>}
            />
            <Proof title={t("Theorem (the returned path costs at most w C*)", "정리 (반환된 경로의 비용은 w C* 이하다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Assumptions.</strong> Edge costs are non-negative,{" "}
                            <InlineMath math="h"/> is admissible, <InlineMath math="w \ge 1"/>, vertices
                            re-enter OPEN when their cost drops, and the goal is reachable.
                        </p>
                        <p>
                            <strong>Step 1.</strong> At every iteration OPEN contains a vertex{" "}
                            <InlineMath math="n"/> on a cheapest path with{" "}
                            <InlineMath math="g(n) = g^*(n)"/>, where <InlineMath math="g^*"/> is the
                            true cost from the start. At the beginning this is the start. Later, let{" "}
                            <InlineMath math="v_0, \dots, v_k"/> be a cheapest path and{" "}
                            <InlineMath math="v_i"/> its first vertex that is not both optimal in{" "}
                            <InlineMath math="g"/> and already relaxed with that value. If{" "}
                            <InlineMath math="i = 0"/>, it is the start, still in OPEN. Otherwise{" "}
                            <InlineMath math="v_{i-1}"/> has been relaxed with{" "}
                            <InlineMath math="g(v_{i-1}) = g^*(v_{i-1})"/>, which gave{" "}
                            <InlineMath math="g(v_i) \le g^*(v_{i-1}) + c(v_{i-1}, v_i) = g^*(v_i)"/>.
                            So <InlineMath math="g(v_i)"/> is optimal and not yet relaxed, which means
                            that <InlineMath math="v_i"/> is in OPEN.
                        </p>
                        <p>
                            <strong>Step 2.</strong> When the goal is removed from OPEN, its key is at
                            most the key of that vertex <InlineMath math="n"/>. Since{" "}
                            <InlineMath math="h(t) = 0"/>,
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> edge 비용은 음수가 아니고, <InlineMath math="h"/>는 admissible이며{" "}
                            <InlineMath math="w \ge 1"/>이다. 비용이 줄어든 vertex는 OPEN에 다시 들어가고, 목표에 도달할 수 있다.
                        </p>
                        <p>
                            <strong>1단계.</strong> 매 반복에서 OPEN에는 최소 비용 경로 위에 있고{" "}
                            <InlineMath math="g(n) = g^*(n)"/>인 vertex <InlineMath math="n"/>이 있다.{" "}
                            <InlineMath math="g^*"/>는 시작점에서의 실제 비용이다. 처음에는 시작점이 그런 vertex다. 그 뒤에는 최소 비용
                            경로를 <InlineMath math="v_0, \dots, v_k"/>라 하고, 최적인 <InlineMath math="g"/>로 이미
                            relax를 마친 상태가 아닌 첫 vertex를 <InlineMath math="v_i"/>라 한다.{" "}
                            <InlineMath math="i = 0"/>이면 아직 OPEN에 있는 시작점이다. 그렇지 않으면{" "}
                            <InlineMath math="v_{i-1}"/>이{" "}
                            <InlineMath math="g(v_{i-1}) = g^*(v_{i-1})"/>로 relax를 마쳤으므로{" "}
                            <InlineMath math="g(v_i) \le g^*(v_{i-1}) + c(v_{i-1}, v_i) = g^*(v_i)"/>다.
                            따라서 <InlineMath math="g(v_i)"/>는 최적이고 아직 relax하지 않았다. 즉{" "}
                            <InlineMath math="v_i"/>는 OPEN에 있다.
                        </p>
                        <p>
                            <strong>2단계.</strong> 목표를 OPEN에서 꺼낼 때 목표의 key는 이 vertex{" "}
                            <InlineMath math="n"/>의 key 이하다. <InlineMath math="h(t) = 0"/>이므로 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="g(t) = f(t) \;\le\; f(n) = g^*(n) + w\,h(n) \;\le\; w\,\bigl(g^*(n) + h^*(n)\bigr) \;=\; w\,C^*"/>
                <Terms items={[
                    ["t", t("the goal", "목표")],
                    ["n", t("vertex of step 1, on a cheapest path and in OPEN", "1단계의 vertex. 최소 비용 경로 위에 있고 OPEN에 들어 있다")],
                    ["g^*(n),\\ h^*(n)", <T en={<>true cost from the start to <InlineMath math="n"/> and from <InlineMath math="n"/> to the goal. They add up to <InlineMath math="C^*"/> on a cheapest path</>} ko={<>시작점에서 <InlineMath math="n"/>까지, <InlineMath math="n"/>에서 목표까지의 실제 비용. 최소 비용 경로 위에서는 합이 <InlineMath math="C^*"/>다</>}/>],
                    ["w", <T en={<>heuristic weight. The second inequality uses <InlineMath math="h \le h^*"/> and <InlineMath math="w \ge 1"/></>} ko={<>heuristic weight. 둘째 부등식은 <InlineMath math="h \le h^*"/>와 <InlineMath math="w \ge 1"/>을 쓴다</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            With <InlineMath math="w = 1"/> the path is optimal (Hart, Nilsson, and
                            Raphael, 1968), and <InlineMath math="h = 0"/> gives Dijkstra's algorithm.
                            With <InlineMath math="w > 1"/> the cost is within a factor{" "}
                            <InlineMath math="w"/> of the optimum (Pohl, 1970, introduced the
                            weighting). <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="w = 1"/>이면 경로가 최적이고(Hart, Nilsson, and Raphael, 1968),{" "}
                            <InlineMath math="h = 0"/>이면 Dijkstra 알고리즘이 된다. <InlineMath math="w > 1"/>이면
                            비용이 최적의 <InlineMath math="w"/>배 이내다(가중 방식은 Pohl, 1970).{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        <strong>Example of a bound.</strong> With <InlineMath math="w = 2.5"/> and
                        an optimal cost of 11.41, the returned path may cost up to 28.5. On the
                        repository's map wastar_greedy01, where the optimum is 11.41, the search
                        with <InlineMath math="w = 2.5"/> returns 14.24. The bound is a guarantee
                        for the worst case and is usually far from tight.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>한계의 예.</strong> <InlineMath math="w = 2.5"/>이고 최적 비용이 11.41이면 반환된
                        경로의 비용은 28.5까지 될 수 있다. 최적 비용이 11.41인 저장소의 맵 wastar_greedy01에서{" "}
                        <InlineMath math="w = 2.5"/>로 탐색한 결과는 14.24다. 한계는 최악의 경우에 대한 보장이고, 실제 결과는 대개
                        이보다 훨씬 좋다.
                    </p>
                </>}
            />

            <h2>{t("Overview of the Algorithms", "알고리즘 분류")}</h2>
            <T
                en={<ul>
                    <li><strong>Foundations</strong>: BFS (uniform hops), Dijkstra (weighted costs),
                        A* (heuristic guidance). The rest build on these.</li>
                    <li><strong>Anytime &amp; incremental</strong>: ARA* (start greedy, tighten the
                        bound), LPA* and D* Lite (repair the plan when the map changes), AD* (both at
                        once).</li>
                    <li><strong>Any-angle</strong>: Theta* and Lazy Theta* (shortcut parents during
                        search), Visibility A* (plan on the visibility graph), Anya (optimal
                        any-angle search over intervals).</li>
                    <li><strong>Structure exploitation</strong>: Jump Point Search prunes the grid's
                        symmetric paths and expands far fewer nodes.</li>
                    <li><strong>Kinematics-aware</strong>: Hybrid A* searches over continuous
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

            <h2>{t("The Planners on the Same Maps", "같은 맵에서 비교")}</h2>
            <T
                en={<>
                    <p>
                        The table was produced with the repository's Python planners in their
                        default configuration on two maps of 20 × 20 cells. Costs are in cells. The
                        cost of the path and the number of expansions have to be read together with
                        the last column, because the work per expansion differs greatly.
                    </p>
                </>}
                ko={<>
                    <p>
                        저장소의 Python planner를 기본 설정으로 20 × 20 셀 맵 두 개에서 실행한 결과다. 비용은 셀 단위다. 확장 한 번에
                        드는 일이 알고리즘마다 크게 다르므로, 경로 비용과 확장 수를 마지막 열과 함께 읽어야 한다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("planner", "planner")}</th><th>{t("open01 cost", "open01 비용")}</th><th>{t("open01 expansions", "open01 확장")}</th><th>{t("maze01 cost", "maze01 비용")}</th><th>{t("maze01 expansions", "maze01 확장")}</th><th>{t("work per expansion", "확장당 작업")}</th></tr>
                </thead>
                <tbody>
                <tr><td>BFS</td><td>25.213</td><td>267</td><td>28.728</td><td>221</td><td>{t("8 neighbours, FIFO queue", "이웃 8개, FIFO 큐")}</td></tr>
                <tr><td>Dijkstra</td><td>25.213</td><td>267</td><td>28.728</td><td>211</td><td>{t("8 neighbours, heap", "이웃 8개, heap")}</td></tr>
                <tr><td>A*</td><td>25.213</td><td>71</td><td>28.728</td><td>108</td><td><T en={<>8 neighbours, heap, <InlineMath math="h"/></>} ko={<>이웃 8개, heap, <InlineMath math="h"/></>}/></td></tr>
                <tr><td>JPS</td><td>25.213</td><td>8</td><td>28.728</td><td>8</td><td>{t("scans along rows, columns, and diagonals", "행, 열, 대각선 방향 스캔")}</td></tr>
                <tr><td>ARA*</td><td>{t("25.213 (final)", "25.213 (최종)")}</td><td>64</td><td>{t("28.728 (final)", "28.728 (최종)")}</td><td>99</td><td>{t("as A*, with several publications", "A*와 같음, 경로를 여러 번 발표")}</td></tr>
                <tr><td>Theta*</td><td>24.241</td><td>66</td><td>27.748</td><td>104</td><td>{t("up to 8 line-of-sight tests", "line-of-sight 검사 최대 8번")}</td></tr>
                <tr><td>Lazy Theta*</td><td>24.241</td><td>57</td><td>27.757</td><td>105</td><td>{t("1 line-of-sight test", "line-of-sight 검사 1번")}</td></tr>
                <tr><td>Visibility A*</td><td>24.208</td><td>38</td><td>27.748</td><td>95</td><td>{t("a line-of-sight test to every cell", "모든 셀에 대한 line-of-sight 검사")}</td></tr>
                <tr><td>Anya</td><td>24.092</td><td>4</td><td>26.802</td><td>38</td><td>{t("projection over all visible rows", "보이는 모든 행의 projection")}</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        All planners that move along grid edges with an optimality guarantee return
                        the same cost. BFS matches it on these two maps by coincidence, since its
                        paths happen to have the least cost. The any-angle planners go below the
                        grid optimum, and Anya gives the shortest path in the plane. On maze01 the
                        grid path is 7.2% longer than it.
                    </p>
                </>}
                ko={<>
                    <p>
                        grid edge를 따라 움직이면서 최적성을 보장하는 planner는 모두 같은 비용을 반환한다. 이 두 맵에서 BFS의 비용이 같은
                        것은 우연이다. any-angle planner의 비용은 grid 최적보다 작고, Anya의 값이 평면의 최단 경로다. maze01에서
                        grid 경로는 이보다 7.2% 길다.
                    </p>
                </>}
            />

            <h2>{t("Choosing an Algorithm", "알고리즘 선택")}</h2>
            <table>
                <thead>
                <tr><th>{t("situation", "상황")}</th><th>{t("choice", "선택")}</th><th>{t("reason", "이유")}</th></tr>
                </thead>
                <tbody>
                <tr><td>{t("cells with graded costs (costmap)", "셀마다 비용이 다른 costmap")}</td><td>A*</td><td>{t("optimal for any non-negative cost. JPS and Anya assume uniform cost", "음수가 아닌 비용이면 최적이다. JPS와 Anya는 균일 비용을 전제한다")}</td></tr>
                <tr><td>{t("one goal, many starts", "목표 하나에 시작점이 여럿")}</td><td>Dijkstra</td><td>{t("one backward search gives the cost-to-goal of every cell", "거꾸로 한 번 탐색하면 모든 셀에서 목표까지의 비용이 나온다")}</td></tr>
                <tr><td>{t("large binary map, static", "크고 변하지 않는 이진 지도")}</td><td>JPS</td><td>{t("same cost as A* with few queue operations", "큐 연산이 적고 비용은 A*와 같다")}</td></tr>
                <tr><td>{t("short paths with few turns", "짧고 회전이 적은 경로")}</td><td>Theta*, Lazy Theta*, Anya</td><td>{t("segments in any direction", "구간의 방향이 자유롭다")}</td></tr>
                <tr><td>{t("map changes while driving", "주행 중에 지도가 바뀜")}</td><td>D* Lite</td><td>{t("repairs the previous search", "이전 탐색을 repair한다")}</td></tr>
                <tr><td>{t("fixed planning deadline", "계획 시간이 정해져 있음")}</td><td>{t("ARA*, and AD* if the map also changes", "ARA*, 지도도 바뀌면 AD*")}</td><td>{t("early path with a known bound", "한계를 아는 경로가 일찍 나온다")}</td></tr>
                <tr><td>{t("car-like vehicle", "자동차형 차량")}</td><td>Hybrid A*</td><td>{t("respects the turn radius", "회전 반경을 지킨다")}</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        If the state has more than about four dimensions, the grid becomes too large
                        and the sampling-based planners of the next category are the usual choice.
                    </p>
                </>}
                ko={<>
                    <p>
                        상태가 네 차원 정도를 넘으면 grid가 너무 커지므로, 보통 다음 카테고리의 sampling 기반 planner를 쓴다.
                    </p>
                </>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    P. E. Hart, N. J. Nilsson, B. Raphael,{" "}
                    <a href="https://doi.org/10.1109/TSSC.1968.300136" target="_blank"
                       rel="noopener noreferrer">
                        <em>A Formal Basis for the Heuristic Determination of Minimum Cost Paths</em>
                    </a>,
                    IEEE Transactions on Systems Science and Cybernetics, 1968.
                </li>
                <li>
                    E. W. Dijkstra,{" "}
                    <a href="https://doi.org/10.1007/BF01386390" target="_blank"
                       rel="noopener noreferrer">
                        <em>A Note on Two Problems in Connexion with Graphs</em>
                    </a>,
                    Numerische Mathematik, 1959.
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

export default GraphSearch
