import {T, useTr} from "../../../../libs/i18n";
import {InlineMath} from "../../../../components/math/Tex";
import BfsSandbox from "../../../../components/panels/global/bfs/BfsSandbox";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import CodeTabs from "../../../../components/CodeTabs";
import Pseudocode from "../../../../components/Pseudocode";
import bfsPy from "../../../../../../python/navigation/global_planning/search/bfs.py?raw";
import bfsCpp from "../../../../../../cpp/src/global_planning/search/bfs.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const Bfs = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Breadth-first search (BFS) is the starting point of graph search. It has no
                    priority queue, no costs, and no heuristic, only a FIFO queue and one invariant.
                    That simplicity makes it a good algorithm to study first. Most planners in this
                    section can be read as BFS with one or more of those missing pieces added.
                </p>}
                ko={<p>
                    Breadth-first search(BFS)는 graph search의 출발점이다. priority queue도, 비용도,
                    heuristic도 없고 FIFO 큐와 불변식 하나만 쓴다. 단순해서 처음 공부하기에 좋다. 이
                    섹션의 planner는 대부분 BFS에 이 빠진 요소를 하나 이상 더한 것으로 볼 수 있다.
                </p>}
            />

            <h2>{t("The Idea", "아이디어")}</h2>
            <T
                en={<>
                    <p>
                        BFS explores the graph in order of hop count. It first visits everything one edge away
                        from the start, then everything two edges away, and so on. This follows from
                        the FIFO queue: nodes discovered earlier are expanded earlier, so the hop
                        counts in the frontier never differ by more than one.
                    </p>
                    <p>
                        Correctness rests on one invariant: <strong>when a node is first
                        discovered, the path that discovered it is a fewest-edge path</strong>. So
                        each node's parent is fixed once, at discovery. There is no relaxation, and
                        no better path turns up later. This is also why BFS is cheap: each node
                        enters and leaves the queue once, and each edge costs one set lookup.
                    </p>
                </>}
                ko={<>
                    <p>
                        BFS는 그래프를 hop 수가 작은 노드부터 탐색한다. 시작점에서 edge 하나만큼 떨어진 곳을
                        모두 방문하고, 다음은 둘, 그다음은 셋만큼 떨어진 곳으로 넘어간다. 이 순서는
                        FIFO 큐에서 나온다. 먼저 발견된 노드가 먼저 확장되므로, frontier에 있는
                        노드들의 hop 수는 많아야 1 차이 난다.
                    </p>
                    <p>
                        BFS의 정확성은 다음 불변식에서 나온다. <strong>노드가 처음 발견될 때, 그
                        노드를 발견한 경로가 최소 edge 경로다</strong>. 그래서 부모는 발견 시점에 한
                        번 정해지고 바뀌지 않는다. relaxation이 없고, 나중에 더 나은 길이 발견되는
                        일도 없다. BFS가 가벼운 이유이기도 하다. 노드마다 큐에 한 번 들어갔다
                        나오고, edge마다 집합 조회를 한 번 할 뿐이다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Complete</strong> on finite graphs.</li>
                    <li><strong>Optimal in hop count</strong>. Cost optimality is guaranteed only
                        when all edges cost the same.</li>
                    <li><strong>Time</strong> <InlineMath math="O(V + E)"/>,{" "}
                        <strong>memory</strong> <InlineMath math="O(V)"/>. With no priority queue,
                        there is no log factor.</li>
                    <li>Each node is enqueued at most once and never re-expanded.</li>
                </ul>}
                ko={<ul>
                    <li>유한 그래프에서 <strong>완전</strong>하다.</li>
                    <li><strong>hop 수 기준 최적</strong>이다. 비용 기준 최적은 모든 edge 비용이
                        같을 때만 보장된다.</li>
                    <li><strong>시간</strong> <InlineMath math="O(V + E)"/>,{" "}
                        <strong>메모리</strong> <InlineMath math="O(V)"/>. priority queue를 쓰지
                        않으므로 log 항이 없다.</li>
                    <li>각 노드는 큐에 최대 한 번 들어가고, 재확장되지 않는다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    BFS uses two data structures: a FIFO <em>queue</em> holding the frontier, and
                    a <em>discovered</em> set that guarantees each node enters the queue at most
                    once. Each iteration pops the front node, checks whether it is the goal, and
                    enqueues every neighbor seen for the first time. The neighbor's parent is fixed
                    at that moment.
                </p>}
                ko={<p>
                    자료구조는 두 개를 쓴다. FIFO <em>queue</em>는 frontier를 담고,{" "}
                    <em>discovered</em> 집합은 각 노드가 큐에 최대 한 번만 들어가도록 보장한다. 매
                    반복에서 큐의 맨 앞 노드를 꺼내고, 목표인지 확인하고, 처음 보는 이웃을 큐에
                    넣는다. 이웃의 부모는 이때 정해진다.
                </p>}
            />
            <Pseudocode code={`queue ← FIFO [start];  discovered ← {start}   # 1
while queue is not empty:
    n ← pop_front(queue)                          # 2
    if n = goal:                                  # 3
        return reconstruct(parent, goal)
    for each neighbor n' of n:
        if n' not in discovered:                  # 4
            discovered ← discovered ∪ {n'};  parent[n'] ← n
            push_back(queue, n')
return failure`}/>
            <T
                en={<ol>
                    <li>Start with the start node in the queue, marked discovered.</li>
                    <li>Pop the <em>front</em> node. It is the oldest in the queue, and therefore
                        the shallowest, so the search proceeds level by level in hop count.</li>
                    <li>Check the goal. When the goal is popped, its path has the fewest
                        edges.</li>
                    <li>Enqueue each neighbor seen for the first time and fix its parent. Because
                        of the FIFO order, that first discovery is already a fewest-edge route.</li>
                </ol>}
                ko={<ol>
                    <li>시작 노드를 큐에 넣고 발견 표시를 한다.</li>
                    <li>큐의 <em>맨 앞</em> 노드를 꺼낸다. 가장 오래되었고, 따라서 hop 깊이가 가장
                        얕은 노드다. 탐색이 hop 동심원을 그리며 진행되는 이유다.</li>
                    <li>목표인지 확인한다. 목표가 꺼내졌을 때의 경로가 최소 edge 경로다.</li>
                    <li>처음 보는 이웃을 큐 뒤에 넣고 부모를 정한다. FIFO 순서 덕분에 처음 발견한
                        경로가 이미 최소 edge 경로다.</li>
                </ol>}
            />
            <T
                en={<p>
                    Edge costs never influence the order. A node's position in the queue depends
                    only on when it was discovered, which follows its hop depth.
                </p>}
                ko={<p>
                    edge 비용은 순서에 전혀 영향을 주지 않는다. 큐에서의 위치는 노드가 언제
                    발견됐는지로만 정해지고, 이 순서는 hop 깊이를 따른다.
                </p>}
            />

            <h2>{t("Minimum Hops vs. Minimum Cost", "최소 hop이 최단이 아닐 때")}</h2>
            <T
                en={<>
                    <p>
                        BFS returns a path with the fewest edges. On a 4-connected grid where every
                        step costs 1, the fewest-edge path is also the cheapest, so BFS is as optimal
                        as Dijkstra. This breaks when edge costs differ, for example when diagonal
                        steps cost <InlineMath math="\sqrt{2}"/>, or when terrain weights or turn
                        penalties are added. The fewest-edge path may then not be the cheapest, and
                        BFS has no way to tell.
                    </p>
                    <p>
                        The map below shows such a case. BFS and Dijkstra both return paths with 12
                        edges, but the BFS path takes more diagonal steps, so it costs 14.90 against
                        13.24 for Dijkstra. Play both and compare the reported path costs.
                    </p>
                </>}
                ko={<>
                    <p>
                        BFS는 edge 수가 가장 적은 경로를 반환한다. 모든 스텝의 비용이 1인
                        4-connected grid에서는 최소 edge 경로가 최소 비용 경로이기도 하므로, BFS도
                        Dijkstra처럼 최적이다. 대각 스텝의 비용이 <InlineMath math="\sqrt{2}"/>이거나
                        지형 가중치, 회전 penalty가 붙어 edge 비용이 서로 달라지면 이 관계가 깨진다.
                        이때는 edge 수가 가장 적은 경로가 가장 싸다는 보장이 없는데, BFS는 비용을
                        보지 않으므로 이를 구분하지 못한다.
                    </p>
                    <p>
                        아래 맵이 그런 예다. BFS와 Dijkstra가 찾은 경로는 둘 다 edge가 12개지만, BFS
                        경로에는 대각 스텝이 더 많다. 그래서 비용은 BFS가 14.90, Dijkstra가
                        13.24다. 둘 다 재생해서 path cost를 비교할 수 있다.
                    </p>
                </>}
            />
            <TraceReplay algo="bfs" maps={["bfs_hopcost01"]} label={t(
                "BFS on the counterexample map: fewest edges, but not the lowest cost",
                "반례 맵에서 실행한 BFS. edge 수는 최소지만 비용은 최소가 아니다",
            )}/>
            <TraceReplay algo="dijkstra" maps={["bfs_hopcost01"]} label={t(
                "Dijkstra on the same map returns the lowest-cost path",
                "같은 맵에서 실행한 Dijkstra. 최소 비용 경로를 반환한다",
            )}/>

            <h2>Demo</h2>
            <T
                en={<p>
                    The frontier grows evenly in all directions around the start, regardless of where the
                    goal is. Compare this shape with Dijkstra's cost contours and the narrow region A*
                    expands toward the goal on their pages. The loop is almost the same, and the main difference is the
                    queue.
                </p>}
                ko={<p>
                    frontier는 목표의 위치와 상관없이 시작점을 중심으로 모든 방향으로 고르게 커진다. 이 모양을 Dijkstra 페이지의 비용 등고선, A* 페이지에서
                    목표 쪽으로 좁게 확장된 영역과 비교할 수 있다. 루프의 뼈대는 거의 같고, 큐가 다르다.
                </p>}
            />
            <BfsSandbox/>
            <TraceReplay algo="bfs" maps={["maze01", "open01"]} label={t(
                "Traces recorded from the repository's BFS demo on the benchmark maps",
                "저장소의 BFS demo를 벤치마크 맵에서 실행해 기록한 trace",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    BFS has its own loop and does not use the best-first core that Dijkstra and A*
                    share, because a FIFO queue needs no priority ordering. The code below is the
                    repository source.
                </p>}
                ko={<p>
                    BFS는 Dijkstra와 A*가 공유하는 best-first 코어를 쓰지 않고 자체 루프로
                    구현했다. FIFO 큐에는 우선순위 정렬이 필요 없기 때문이다. 아래 코드는 저장소의
                    소스 그대로다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/bfs.py",
                            code: bfsPy,
                            href: `${REPO}/python/navigation/global_planning/search/bfs.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/bfs.cpp",
                            code: bfsCpp,
                            href: `${REPO}/cpp/src/global_planning/search/bfs.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete BFS implementation",
                    "BFS 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    E. F. Moore, <em>The Shortest Path Through a Maze</em>, Proceedings of the
                    International Symposium on the Theory of Switching, 1959.
                </li>
                <li>
                    C. Y. Lee,{" "}
                    <a href="https://doi.org/10.1109/TEC.1961.5219222" target="_blank"
                       rel="noopener noreferrer">
                        <em>An Algorithm for Path Connections and Its Applications</em>
                    </a>,
                    IRE Transactions on Electronic Computers, 1961.
                </li>
                <li>
                    T. H. Cormen, C. E. Leiserson, R. L. Rivest, C. Stein,{" "}
                    <a href="https://mitpress.mit.edu/9780262046305/introduction-to-algorithms/"
                       target="_blank" rel="noopener noreferrer">
                        <em>Introduction to Algorithms</em>
                    </a>, MIT Press, chapter on elementary graph algorithms.
                </li>
            </ol>
        </>
    )
}

export default Bfs
