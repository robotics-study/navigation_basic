import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import DijkstraSandbox from "../../../../components/panels/global/dijkstra/DijkstraSandbox";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import Proof from "../../../../components/Proof";
import CodeTabs from "../../../../components/CodeTabs";
import Pseudocode from "../../../../components/Pseudocode";
import dijkstraPy from "../../../../../../python/navigation/global_planning/search/dijkstra.py?raw";
import bestFirstPy from "../../../../../../python/navigation/global_planning/search/_bestfirst.py?raw";
import dijkstraCpp from "../../../../../../cpp/src/global_planning/search/dijkstra.cpp?raw";
import discreteSearchHpp from "../../../../../../cpp/include/navigation/global_planning/search/discrete_search.hpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const Dijkstra = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Dijkstra's algorithm extends BFS with edge costs. Published in 1959 in "A Note on
                    Two Problems in Connexion with Graphs", it answers a question BFS cannot: what is
                    the <em>cheapest</em> path when edges have different costs? More than sixty years
                    later it is still a foundation of routing. In this section it is the step between
                    BFS and A*.
                </p>}
                ko={<p>
                    Dijkstra 알고리즘은 BFS에 edge 비용을 더해 확장한 것이다. 1959년 논문 "A Note on
                    Two Problems in Connexion with Graphs"로 발표되었다. BFS로는 풀 수 없는 문제,
                    즉 edge 비용이 서로 다를 때 <em>가장 싼</em> 경로를 찾는 문제를 푼다. 60년이 넘은
                    지금도 라우팅의 기반으로 쓰인다. 이 섹션에서는 BFS와 A* 사이를 잇는 단계다.
                </p>}
            />

            <h2>{t("Expansion in Order of Path Cost", "경로 비용 순서의 확장")}</h2>
            <T
                en={<>
                    <p>
                        The input is a directed graph <InlineMath math="G = (V, E)"/> with a cost{" "}
                        <InlineMath math="c(u, v) \ge 0"/> on every edge, a start{" "}
                        <InlineMath math="s"/>, and a goal. An undirected map is the special case in
                        which every edge exists in both directions with the same cost. The cost of a
                        path is the sum of its edge costs, and the quantity sought is the smallest
                        such sum:
                    </p>
                </>}
                ko={<>
                    <p>
                        입력은 방향 그래프 <InlineMath math="G = (V, E)"/>, 각 edge의 비용{" "}
                        <InlineMath math="c(u, v) \ge 0"/>, 시작점 <InlineMath math="s"/>, 목표다. 방향이 없는
                        지도는 모든 edge가 양방향으로 같은 비용을 갖는 특수한 경우다. 경로의 비용은 edge 비용의 합이고, 구하려는 값은 그 합의
                        최솟값이다.
                    </p>
                </>}
            />
            <BlockMath math="\delta(s, v) \;=\; \min_{\text{paths } s \to v} \sum_{(x, y) \in \text{path}} c(x, y)"/>
            <Terms items={[
                ["\\delta(s, v)", <T en={<>true shortest-path cost from the start to <InlineMath math="v"/>, and <InlineMath math="\infty"/> if <InlineMath math="v"/> cannot be reached</>} ko={<>시작점에서 <InlineMath math="v"/>까지의 실제 최단 경로 비용. 갈 수 없으면 <InlineMath math="\infty"/>다</>}/>],
                ["s", t("the start node", "시작 노드")],
                ["c(x, y)", <T en={<><strong>new term:</strong> the non-negative cost of the edge from <InlineMath math="x"/> to <InlineMath math="y"/>. BFS implicitly sets every cost to 1</>} ko={<><strong>새로 추가된 항.</strong> <InlineMath math="x"/>에서 <InlineMath math="y"/>로 가는 edge의 비용이며 음수가 아니다. BFS는 모든 edge의 비용을 1로 둔 것과 같다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        BFS cannot compute this, because it fixes a node's path at first discovery
                        and orders nodes by edge count. Dijkstra's algorithm stores a{" "}
                        <em>tentative</em> cost <InlineMath math="g(v)"/> for each node: the cost of
                        the cheapest path found so far, initially <InlineMath math="\infty"/> except{" "}
                        <InlineMath math="g(s) = 0"/>. When a node <InlineMath math="u"/> is
                        expanded, each outgoing edge is <em>relaxed</em>, meaning that the route
                        through <InlineMath math="u"/> is compared with the stored one:
                    </p>
                </>}
                ko={<>
                    <p>
                        BFS로는 이 값을 구할 수 없다. 노드의 경로를 처음 발견할 때 고정하고, 노드를 edge 수로 정렬하기 때문이다. Dijkstra
                        알고리즘은 노드마다 <em>임시</em> 비용 <InlineMath math="g(v)"/>를 저장한다. 지금까지 찾은 가장 싼 경로의
                        비용이며, 처음에는 <InlineMath math="g(s) = 0"/>이고 나머지는{" "}
                        <InlineMath math="\infty"/>다. 노드 <InlineMath math="u"/>를 확장할 때 나가는 edge를 하나씩{" "}
                        <em>relax</em> 한다. <InlineMath math="u"/>를 거치는 경로와 저장된 경로를 비교한다는 뜻이다.
                    </p>
                </>}
            />
            <BlockMath math="g(v) \;\leftarrow\; \min\bigl(\, g(v),\;\; g(u) + c(u, v) \,\bigr)"/>
            <Terms items={[
                ["g(v)", <T en={<>tentative cost of <InlineMath math="v"/>. It never falls below <InlineMath math="\delta(s, v)"/>, because it is always the cost of some real path</>} ko={<><InlineMath math="v"/>의 임시 비용. 항상 실제로 존재하는 어떤 경로의 비용이므로 <InlineMath math="\delta(s, v)"/>보다 작아지지 않는다</>}/>],
                ["g(u) + c(u, v)", <T en={<>cost of the path that reaches <InlineMath math="u"/> and then takes the edge to <InlineMath math="v"/>. If it is smaller, the parent of <InlineMath math="v"/> becomes <InlineMath math="u"/></>} ko={<><InlineMath math="u"/>까지 간 뒤 <InlineMath math="v"/>로 가는 edge를 지나는 경로의 비용. 이 값이 더 작으면 <InlineMath math="v"/>의 부모를 <InlineMath math="u"/>로 바꾼다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The remaining question is the order of expansion. A node should be expanded
                        only once, so it must be expanded when <InlineMath math="g(u)"/> can no
                        longer decrease. Dijkstra always takes the unexpanded node with the smallest{" "}
                        <InlineMath math="g"/>. With non-negative costs its value is final at that
                        moment, and the node is then called <em>settled</em>. A priority queue
                        replaces the FIFO queue of BFS to provide this order. If every cost is 1,
                        the order is the hop order and the algorithm behaves as BFS.
                    </p>
                </>}
                ko={<>
                    <p>
                        남은 문제는 확장 순서다. 노드를 한 번씩만 확장하려면 <InlineMath math="g(u)"/>가 더 줄어들 수 없을 때 확장해야
                        한다. Dijkstra는 확장하지 않은 노드 중 <InlineMath math="g"/>가 가장 작은 것을 고른다. 비용이 음수가 아니면
                        그 순간의 값이 확정된 값이고, 이때 노드가 <em>settle</em> 되었다고 한다. 이 순서를 얻으려고 BFS의 FIFO 큐 대신
                        priority queue를 쓴다. 모든 비용이 1이면 hop 순서와 같아져 BFS처럼 동작한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Complete</strong> on finite graphs; <strong>optimal</strong> for
                        non-negative edge costs.</li>
                    <li><strong>Time</strong> <InlineMath math="O((V + E)\log V)"/> with a binary
                        heap. <strong>Memory</strong> <InlineMath math="O(V)"/> for the node data,
                        plus <InlineMath math="O(E)"/> heap entries when stale entries are left in
                        the queue. The table below compares the queue structures.</li>
                    <li>Expands nodes in non-decreasing <InlineMath math="g"/>, so the frontier spreads
                        in every direction along cost contours. A* adds a heuristic to reduce this
                        undirected search.</li>
                    <li>Solves the one-to-all problem. Run it until the queue is empty and you get
                        shortest paths to <em>every</em> node. Costmap potentials are built this
                        way.</li>
                </ul>}
                ko={<ul>
                    <li>유한 그래프에서 <strong>완전</strong>하고, edge 비용이 음수가 아니면{" "}
                        <strong>최적</strong>이다.</li>
                    <li><strong>시간</strong>은 binary heap을 쓰면{" "}
                        <InlineMath math="O((V + E)\log V)"/>다. <strong>메모리</strong>는 노드 정보에{" "}
                        <InlineMath math="O(V)"/>가 들고, stale 항목을 큐에 남겨 두면 heap 항목이{" "}
                        <InlineMath math="O(E)"/>개까지 늘어난다. 큐 자료구조별 비용은 아래 표에서
                        비교한다.</li>
                    <li>노드를 <InlineMath math="g"/>가 감소하지 않는 순서로 확장한다. 그래서
                        frontier가 비용 등고선을 따라 사방으로 퍼진다. A*는 heuristic을 더해 이
                        방향성 없는 탐색을 줄인다.</li>
                    <li>one-to-all 문제를 푼다. 큐가 빌 때까지 돌리면 <em>모든</em> 노드로 가는 최단
                        경로가 나온다. costmap potential도 이렇게 만든다.</li>
                </ul>}
            />
            <T
                en={<>
                    <p>
                        The cost of the algorithm is the cost of its queue operations. Each node is
                        removed once, which gives <InlineMath math="V"/> operations of type
                        extract-min. Each edge is relaxed once, which gives at most{" "}
                        <InlineMath math="E"/> operations that lower a key.
                    </p>
                </>}
                ko={<>
                    <p>
                        알고리즘의 비용은 큐 연산의 비용으로 정해진다. 노드는 한 번씩 꺼내므로 extract-min이{" "}
                        <InlineMath math="V"/>번이고, edge는 한 번씩 relax 하므로 key를 낮추는 연산이 많아야{" "}
                        <InlineMath math="E"/>번이다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("queue", "큐")}</th><th>extract-min</th><th>{t("lower a key", "key 낮추기")}</th><th>{t("total", "합계")}</th></tr>
                </thead>
                <tbody>
                <tr><td>{t("unsorted array", "정렬하지 않은 배열")}</td><td><InlineMath math="O(V)"/></td><td><InlineMath math="O(1)"/></td><td><InlineMath math="O(V^2 + E) = O(V^2)"/></td></tr>
                <tr><td>{t("binary heap with decrease-key", "decrease-key가 있는 binary heap")}</td><td><InlineMath math="O(\log V)"/></td><td><InlineMath math="O(\log V)"/></td><td><InlineMath math="O((V + E)\log V)"/></td></tr>
                <tr><td>{t("binary heap with duplicate entries (this repository)", "중복 항목을 허용하는 binary heap (이 저장소)")}</td><td><InlineMath math="O(\log E)"/></td><td><InlineMath math="O(\log E)"/></td><td><InlineMath math="O(E \log E) = O(E \log V)"/></td></tr>
                <tr><td>Fibonacci heap</td><td><T en={<><InlineMath math="O(\log V)"/> amortized</>} ko={<><InlineMath math="O(\log V)"/> amortized</>}/></td><td><T en={<><InlineMath math="O(1)"/> amortized</>} ko={<><InlineMath math="O(1)"/> amortized</>}/></td><td><InlineMath math="O(E + V \log V)"/></td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The equality in the third row holds because <InlineMath math="E \le V^2"/>{" "}
                        gives <InlineMath math="\log E \le 2 \log V"/>, and it assumes that the
                        graph is connected so that <InlineMath math="E \ge V - 1"/>. On an
                        8-connected grid of <InlineMath math="200 \times 200"/> cells,{" "}
                        <InlineMath math="V = 40\,000"/> and there are about{" "}
                        <InlineMath math="320\,000"/> directed edges. The array needs on the order
                        of <InlineMath math="V^2 = 1.6 \times 10^9"/> steps, and the binary heap
                        about <InlineMath math="(V + E) \log_2 V \approx 5.5 \times 10^6"/>. The
                        array wins only on dense graphs, where <InlineMath math="E"/> is close to{" "}
                        <InlineMath math="V^2"/>. The Fibonacci heap (Fredman and Tarjan, 1987) has
                        the best bound but larger constant factors, and on a grid{" "}
                        <InlineMath math="E"/> is proportional to <InlineMath math="V"/>, so its
                        bound is of the same order as that of the binary heap.
                    </p>
                </>}
                ko={<>
                    <p>
                        셋째 행의 등호는 <InlineMath math="E \le V^2"/>에서{" "}
                        <InlineMath math="\log E \le 2 \log V"/>이기 때문에 성립하고, 그래프가 연결되어{" "}
                        <InlineMath math="E \ge V - 1"/>이라고 가정한다.{" "}
                        <InlineMath math="200 \times 200"/> 셀의 8-connected grid라면{" "}
                        <InlineMath math="V = 40\,000"/>이고 방향 edge는 약{" "}
                        <InlineMath math="320\,000"/>개다. 배열은{" "}
                        <InlineMath math="V^2 = 1.6 \times 10^9"/> 정도의 연산이 필요하고, binary heap은 약{" "}
                        <InlineMath math="(V + E) \log_2 V \approx 5.5 \times 10^6"/>이면 된다. 배열이 유리한
                        것은 <InlineMath math="E"/>가 <InlineMath math="V^2"/>에 가까운 dense graph뿐이다.
                        Fibonacci heap(Fredman and Tarjan, 1987)은 한계가 가장 좋지만 상수가 크다. grid에서는{" "}
                        <InlineMath math="E"/>가 <InlineMath math="V"/>에 비례하므로 한계의 차수도 binary heap과
                        같다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state is a min-heap <InlineMath math="Q"/> keyed by{" "}
                    <InlineMath math="g"/>, plus a <InlineMath math="g"/> value and a parent for each
                    node. Each iteration pops the cheapest node and settles it, which makes its cost
                    final. It then checks the goal and <em>relaxes</em> every outgoing edge. If a
                    cheaper route to a neighbor appears, it is recorded and the neighbor is pushed.
                </p>}
                ko={<p>
                    상태는 <InlineMath math="g"/>를 key로 하는 min-heap <InlineMath math="Q"/>와
                    노드별 <InlineMath math="g"/> 값, 부모로 이루어진다. 매 반복에서 가장 싼 노드를
                    꺼내 settle 한다. 이때 그 노드의 비용이 확정된다. 이어서 목표인지 확인하고,
                    나가는 edge를 모두 <em>relax</em> 한다. 이웃으로 가는 더 싼 길이 나오면 기록하고
                    그 이웃을 push 한다.
                </p>}
            />
            <Pseudocode code={`Q ← min-heap keyed by g;  g[start] ← 0;  push (0, start)   # 1
while Q is not empty:
    n ← pop_min(Q)                                           # 2
    if n is settled: continue                                # 3
    settle n
    if n = goal:                                             # 4
        return reconstruct(parent, goal)
    for each neighbor n' with edge cost c(n, n'):
        if g[n] + c(n, n') < g[n']:                          # 5
            g[n'] ← g[n] + c(n, n');  parent[n'] ← n
            push (g[n'], n') into Q
return failure`}/>
            <T
                en={<ol>
                    <li>Put the start in the heap with cost 0.</li>
                    <li>Pop the cheapest frontier node. By the theorem below, its{" "}
                        <InlineMath math="g"/> is now the true shortest distance.</li>
                    <li>Skip stale entries. The same node may sit in the heap several times with
                        outdated costs. This is called <em>lazy deletion</em>, and it needs no
                        decrease-key.</li>
                    <li>Check the goal at pop time. A popped node is settled, so the path is
                        optimal.</li>
                    <li>Relax every outgoing edge: if going through <InlineMath math="n"/> is
                        cheaper than the best known route to <InlineMath math="n'"/>, record the
                        improvement and push <InlineMath math="n'"/> (again).</li>
                </ol>}
                ko={<ol>
                    <li>시작 노드를 비용 0으로 heap에 넣는다.</li>
                    <li>frontier에서 가장 싼 노드를 꺼낸다. 아래 정리에 의해 이때의{" "}
                        <InlineMath math="g"/>가 실제 최단 거리다.</li>
                    <li>stale 항목은 건너뛴다. 같은 노드가 갱신 전 비용으로 heap에 여러 번
                        들어 있을 수 있다. 이 방식을 <em>lazy deletion</em>이라 하며, decrease-key가
                        필요 없다.</li>
                    <li>목표 검사는 pop 시점에 한다. 꺼낸 노드는 settle 되므로 이때의 경로가
                        최적이다.</li>
                    <li>나가는 edge를 모두 relax 한다. <InlineMath math="n"/>을 거치는 길이{" "}
                        <InlineMath math="n'"/>까지 지금까지 알려진 가장 싼 길보다 더 싸면,
                        기록하고 <InlineMath math="n'"/>을 (다시) push 한다.</li>
                </ol>}
            />
            <T
                en={<p>
                    This repository uses lazy deletion. Instead of a structure that supports
                    decrease-key, it pushes duplicates and skips stale entries when they are popped
                    (the settled check). The queue holds a few extra entries, and the implementation
                    is much simpler.
                </p>}
                ko={<p>
                    이 저장소도 lazy deletion을 쓴다. decrease-key를 지원하는 자료구조 대신 중복해서
                    push 하고, stale 항목은 꺼낼 때 settle 여부를 검사해 건너뛴다. 큐 항목이 조금
                    늘지만 구현은 훨씬 단순해진다.
                </p>}
            />

            <h2>{t("Why the Greedy Choice Is Correct", "Greedy 선택이 옳은 이유")}</h2>
            <T
                en={<p>
                    Settling the cheapest frontier node is a greedy choice, and greedy choices often
                    fail to give an optimal answer. It works here because{" "}
                    <strong>edge costs are non-negative</strong>. Any better path to the node being
                    settled would have to pass through some other frontier node, and every frontier
                    node already costs at least as much. The formal proof is folded below.
                </p>}
                ko={<p>
                    가장 싼 frontier 노드를 settle 하는 것은 greedy 선택이다. greedy는 최적성을 보장하지
                    못하는 경우가 많지만, 여기서는{" "}
                    <strong>edge 비용이 음수가 아니기 때문에</strong> 성립한다. settle 되는 노드로 가는
                    더 싼 경로가 있다면 다른 frontier 노드를 거쳐야 한다. 그런데 frontier 노드의 비용은
                    모두 이미 그 이상이다. 엄밀한 증명은 아래에 접어 두었다.
                </p>}
            />
            <Proof title={t("Theorem (settled means final)", "정리 (settle = 확정)")}>
                <T
                    en={<>
                        <p>
                            <strong>Assumptions.</strong> Every edge cost is non-negative, and the node
                            popped is always the one with the smallest <InlineMath math="g"/> among the
                            nodes not yet settled. The claim is that{" "}
                            <InlineMath math="g(n) = \delta(s, n)"/> whenever a node{" "}
                            <InlineMath math="n"/> is popped.
                        </p>
                        <p>
                            <strong>Step 1: <InlineMath math="g"/> is an upper bound.</strong> A finite{" "}
                            <InlineMath math="g(v)"/> is always the cost of an actual path, obtained by
                            following parents back to <InlineMath math="s"/>. Hence{" "}
                            <InlineMath math="g(v) \ge \delta(s, v)"/> at all times.
                        </p>
                        <p>
                            <strong>Step 2: a contradiction.</strong> The start is popped with{" "}
                            <InlineMath math="g(s) = 0 = \delta(s, s)"/>. Suppose the claim fails, and
                            let <InlineMath math="n"/> be the first node popped with{" "}
                            <InlineMath math="g(n) > \delta(s, n)"/>. Take a shortest path to{" "}
                            <InlineMath math="n"/>. It starts in the settled set and ends outside it, so
                            it has a first edge <InlineMath math="(u, v)"/> with <InlineMath math="u"/>{" "}
                            settled and <InlineMath math="v"/> not settled (<InlineMath math="v"/> may
                            be <InlineMath math="n"/> itself). Because <InlineMath math="u"/> was popped
                            before <InlineMath math="n"/>, <InlineMath math="g(u) = \delta(s, u)"/>, and
                            the edge <InlineMath math="(u, v)"/> was relaxed at that time. Therefore
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 모든 edge 비용은 음수가 아니고, 꺼내는 노드는 항상 settle 되지 않은 노드 중{" "}
                            <InlineMath math="g"/>가 가장 작은 것이다. 증명할 것은 노드 <InlineMath math="n"/>을 꺼낼 때마다{" "}
                            <InlineMath math="g(n) = \delta(s, n)"/>이라는 사실이다.
                        </p>
                        <p>
                            <strong>1단계: <InlineMath math="g"/>는 상한이다.</strong> 유한한{" "}
                            <InlineMath math="g(v)"/>는 부모를 따라 <InlineMath math="s"/>까지 되짚은 실제 경로의 비용이다.
                            따라서 언제나 <InlineMath math="g(v) \ge \delta(s, v)"/>다.
                        </p>
                        <p>
                            <strong>2단계: 모순.</strong> 시작점은 <InlineMath math="g(s) = 0 = \delta(s, s)"/>로
                            꺼내진다. 주장이 틀렸다고 하고, <InlineMath math="g(n) > \delta(s, n)"/>인 채 처음으로 꺼내진 노드를{" "}
                            <InlineMath math="n"/>이라 하자. <InlineMath math="n"/>으로 가는 최단 경로는 settle 집합
                            안에서 시작해 밖에서 끝난다. 그러므로 <InlineMath math="u"/>는 settle 되었고{" "}
                            <InlineMath math="v"/>는 아직 아닌 첫 edge <InlineMath math="(u, v)"/>가
                            있다(<InlineMath math="v"/>가 <InlineMath math="n"/>일 수도 있다).{" "}
                            <InlineMath math="u"/>는 <InlineMath math="n"/>보다 먼저 꺼내졌으므로{" "}
                            <InlineMath math="g(u) = \delta(s, u)"/>이고, 그때 edge{" "}
                            <InlineMath math="(u, v)"/>도 relax 되었다. 따라서 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="g(v) \;\overset{\text{(a)}}{\le}\; \delta(s, u) + c(u, v) \;\overset{\text{(b)}}{=}\; \delta(s, v) \;\overset{\text{(c)}}{\le}\; \delta(s, n) \;<\; g(n)"/>
                <Terms items={[
                    ["\\delta(s, x)", <T en={<>true shortest-path cost from the start to <InlineMath math="x"/></>} ko={<>시작점에서 <InlineMath math="x"/>까지의 실제 최단 비용</>}/>],
                    ["(u, v)", t("first edge of the shortest path that leaves the settled set", "최단 경로가 settle 집합을 처음 벗어나는 edge")],
                    ["g(\\cdot)", <T en={<>tentative cost at the moment <InlineMath math="n"/> is popped</>} ko={<><InlineMath math="n"/>을 꺼내는 순간의 임시 비용</>}/>],
                    ["\\text{(a)}", <T en={<><InlineMath math="(u, v)"/> was relaxed when <InlineMath math="u"/> was settled with its final cost</>} ko={<><InlineMath math="u"/>가 확정된 비용으로 settle 될 때 <InlineMath math="(u, v)"/>를 relax 했다</>}/>],
                    ["\\text{(b)}", <T en={<>a prefix of a shortest path is itself a shortest path. Otherwise a cheaper prefix would give a cheaper path to <InlineMath math="n"/></>} ko={<>최단 경로의 앞부분도 최단 경로다. 더 싼 앞부분이 있다면 <InlineMath math="n"/>으로 가는 더 싼 경로가 생기기 때문이다</>}/>],
                    ["\\text{(c)}", <T en={<>the rest of the path, from <InlineMath math="v"/> to <InlineMath math="n"/>, has non-negative cost</>} ko={<><InlineMath math="v"/>에서 <InlineMath math="n"/>까지 남은 구간의 비용이 음수가 아니다</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            If <InlineMath math="v = n"/>, the chain says{" "}
                            <InlineMath math="g(n) < g(n)"/>. If <InlineMath math="v \ne n"/>, then <InlineMath math="v"/> was unsettled with a smaller key than <InlineMath math="n"/>, so <InlineMath math="v"/> would have been popped instead. Both are impossible, so the claim holds. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <strong>Corollary.</strong> Nodes are popped in non-decreasing{" "}
                            <InlineMath math="g"/>. After <InlineMath math="n"/> is popped, every key in
                            the queue is at least <InlineMath math="g(n)"/>, and every key pushed while
                            expanding <InlineMath math="n"/> is <InlineMath math="g(n) + c \ge g(n)"/>.
                            The search can therefore stop as soon as the goal is popped, and all nodes
                            with{" "}
                            <InlineMath math="\delta(s, v) < \delta(s, \text{goal})"/> have been expanded by then.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="v = n"/>이면{" "}
                            <InlineMath math="g(n) < g(n)"/>이 되어 모순이다. <InlineMath math="v \ne n"/>이면 <InlineMath math="v"/>는 settle 되지 않았으면서 key가 <InlineMath math="n"/>보다 작으므로 <InlineMath math="n"/> 대신 꺼내졌어야 한다. 둘 다 불가능하므로 주장이 성립한다. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <strong>따름정리.</strong> 노드는 <InlineMath math="g"/>가 감소하지 않는 순서로 꺼내진다.{" "}
                            <InlineMath math="n"/>을 꺼낸 뒤 큐에 남은 key는 모두 <InlineMath math="g(n)"/> 이상이고,{" "}
                            <InlineMath math="n"/>을 확장하면서 넣는 key도{" "}
                            <InlineMath math="g(n) + c \ge g(n)"/>이다. 그래서 목표를 꺼내는 순간 탐색을 끝낼 수 있다. 그때까지{" "}
                            <InlineMath math="\delta(s, v) < \delta(s, \text{goal})"/>인 노드는 모두 확장된다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Worked Example", "손으로 따라가는 예제")}</h2>
            <T
                en={<>
                    <p>
                        The graph has five nodes and seven directed edges: S→A costs 4, S→B 1, B→A
                        2, B→C 6, A→C 3, A→G 9, and C→G 2. The start is S and the goal is G. Entries
                        are written as node:cost, and duplicates stay in the queue as in the
                        repository's implementation.
                    </p>
                </>}
                ko={<>
                    <p>
                        노드 다섯 개와 방향 edge 일곱 개로 된 그래프다. 비용은 S→A가 4, S→B가 1, B→A가 2, B→C가 6, A→C가 3,
                        A→G가 9, C→G가 2다. 시작은 S, 목표는 G다. 큐 항목은 노드:비용으로 적고, 저장소 구현처럼 중복 항목을 큐에 그대로 둔다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("pop", "꺼낸 항목")}</th><th>{t("action", "처리")}</th><th>{t("queue afterwards", "처리 뒤의 큐")}</th></tr>
                </thead>
                <tbody>
                <tr><td>S:0</td><td>{t("A ← 0 + 4 = 4, B ← 0 + 1 = 1", "A ← 0 + 4 = 4, B ← 0 + 1 = 1")}</td><td>B:1, A:4</td></tr>
                <tr><td>B:1</td><td>{t("A: 1 + 2 = 3 < 4, updated. C ← 1 + 6 = 7", "A: 1 + 2 = 3 < 4이므로 갱신. C ← 1 + 6 = 7")}</td><td>A:3, A:4, C:7</td></tr>
                <tr><td>A:3</td><td>{t("C: 3 + 3 = 6 < 7, updated. G ← 3 + 9 = 12", "C: 3 + 3 = 6 < 7이므로 갱신. G ← 3 + 9 = 12")}</td><td>A:4, C:6, C:7, G:12</td></tr>
                <tr><td>A:4</td><td>{t("stale, A is already settled at 3", "stale. A는 이미 3으로 settle 됨")}</td><td>C:6, C:7, G:12</td></tr>
                <tr><td>C:6</td><td>{t("G: 6 + 2 = 8 < 12, updated", "G: 6 + 2 = 8 < 12이므로 갱신")}</td><td>C:7, G:8, G:12</td></tr>
                <tr><td>C:7</td><td>{t("stale", "stale")}</td><td>G:8, G:12</td></tr>
                <tr><td>G:8</td><td>{t("goal settled, stop", "목표가 settle 되어 종료")}</td><td>G:12</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The parents give the path S → B → A → C → G with cost{" "}
                        <InlineMath math="1 + 2 + 3 + 2 = 8"/>. The goal was already in the queue
                        with cost 12 when A was expanded. Stopping at that moment, on discovery and
                        not on removal, would have returned a path that is 50% too expensive. BFS
                        returns S → A → G, the path with two edges, at cost 13. The popped costs 0,
                        1, 3, 6, 8 (stale entries aside) are non-decreasing, as the corollary
                        states.
                    </p>
                </>}
                ko={<>
                    <p>
                        부모를 따라가면 경로 S → B → A → C → G가 나오고 비용은{" "}
                        <InlineMath math="1 + 2 + 3 + 2 = 8"/>이다. A를 확장했을 때 목표는 이미 비용 12로 큐에 들어 있었다.
                        꺼낼 때가 아니라 발견한 그 순간에 멈췄다면 50% 더 비싼 경로를 반환했을 것이다. BFS는 edge가 두 개인 S → A → G를
                        비용 13으로 반환한다. stale 항목을 빼면 꺼낸 비용은 0, 1, 3, 6, 8로, 따름정리대로 감소하지 않는다.
                    </p>
                </>}
            />

            <h2>{t("Zero and Negative Edge Costs", "비용이 0이거나 음수인 edge")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Zero costs are allowed.</strong> Step (c) of the proof needs only{" "}
                        <InlineMath math="c \ge 0"/>. A zero-cost edge produces a node with the same
                        key as its parent, and the pop order stays non-decreasing. Zero-cost cycles
                        do no harm, because an update requires a strict improvement and a settled
                        node is never changed.
                    </p>
                    <p>
                        <strong>One negative edge is enough to break the algorithm.</strong> Take
                        S→A with cost 2, S→B with cost 3, B→A with cost <InlineMath math="-2"/>, and
                        A→C with cost 1. The true optimum is S → B → A → C with cost{" "}
                        <InlineMath math="3 - 2 + 1 = 2"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>비용 0은 허용된다.</strong> 증명의 (c) 단계에는 <InlineMath math="c \ge 0"/>만
                        필요하다. 비용이 0인 edge로 이어진 노드는 부모와 key가 같고, 꺼내는 순서는 여전히 감소하지 않는다. 비용이 0인 cycle도
                        문제가 없다. 갱신은 값이 엄격히 작아질 때만 일어나고, settle 된 노드는 바뀌지 않기 때문이다.
                    </p>
                    <p>
                        <strong>음수 edge는 하나만 있어도 알고리즘이 틀린다.</strong> S→A의 비용이 2, S→B가 3, B→A가{" "}
                        <InlineMath math="-2"/>, A→C가 1이라 하자. 실제 최적 경로는 S → B → A → C이고 비용은{" "}
                        <InlineMath math="3 - 2 + 1 = 2"/>다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("pop", "꺼낸 항목")}</th><th>{t("action", "처리")}</th><th>{t("queue afterwards", "처리 뒤의 큐")}</th></tr>
                </thead>
                <tbody>
                <tr><td>S:0</td><td>{t("A ← 2, B ← 3", "A ← 2, B ← 3")}</td><td>A:2, B:3</td></tr>
                <tr><td>A:2</td><td>{t("A is settled at 2. C ← 3", "A가 2로 settle 됨. C ← 3")}</td><td>B:3, C:3</td></tr>
                <tr><td>B:3</td><td>{t("A would become 3 − 2 = 1, but A is already settled", "A가 3 − 2 = 1이 되어야 하지만 이미 settle 됨")}</td><td>C:3</td></tr>
                <tr><td>C:3</td><td>{t("stop with cost 3 instead of 2", "2가 아닌 3으로 종료")}</td><td>{t("empty", "비어 있음")}</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The node A was settled at cost 2 although a cheaper route led through B,
                        which was still in the queue with a larger key. This is the case that
                        inequality (c) excludes.
                    </p>
                    <p>
                        Adding a constant to every edge to make all costs non-negative does not
                        repair the result. With <InlineMath math="+2"/> on each edge, S → A → C
                        costs <InlineMath math="4 + 3 = 7"/> and S → B → A → C costs{" "}
                        <InlineMath math="5 + 0 + 3 = 8"/>, so the wrong path still wins. A path
                        with <InlineMath math="k"/> edges is charged <InlineMath math="2k"/> extra,
                        and the two paths have different <InlineMath math="k"/>. Negative edges call
                        for a method that revisits nodes, such as the dynamic-programming iteration
                        of Bellman (1958), at <InlineMath math="O(VE)"/> time. If a cycle has
                        negative total cost, no shortest path exists, since going around the cycle
                        once more always lowers the cost.
                    </p>
                    <p>
                        In navigation the condition is easy to satisfy. A costmap planner charges
                        each step its length multiplied by a factor that grows with the cell cost,
                        and such a cost is positive. Rewards, for example a bonus for driving
                        through a preferred lane, must be expressed as a lower positive cost and not
                        as a negative one.
                    </p>
                    <p>
                        <strong>Floating-point ties.</strong> Sums of <InlineMath math="1"/> and{" "}
                        <InlineMath math="\sqrt{2}"/> depend on the order of addition. Three
                        straight and three diagonal steps give 7.242640687119286 or
                        7.242640687119285 in double precision, depending on the order. Two paths of
                        equal length can therefore be ranked by rounding error. The cost is
                        unaffected at any useful precision, but the returned path can differ between
                        implementations, and tests should compare costs with a tolerance.
                    </p>
                </>}
                ko={<>
                    <p>
                        B를 거치는 더 싼 길이 있는데도 A가 비용 2로 settle 되었다. B는 key가 더 커서 아직 큐에 남아 있었다. 부등식 (c)가
                        배제하는 경우가 바로 이것이다.
                    </p>
                    <p>
                        모든 edge에 상수를 더해 음수를 없애도 해결되지 않는다. edge마다 2를 더하면 S → A → C는{" "}
                        <InlineMath math="4 + 3 = 7"/>, S → B → A → C는{" "}
                        <InlineMath math="5 + 0 + 3 = 8"/>이 되어 여전히 틀린 경로가 선택된다. edge가{" "}
                        <InlineMath math="k"/>개인 경로에는 <InlineMath math="2k"/>가 더해지는데 두 경로의{" "}
                        <InlineMath math="k"/>가 다르기 때문이다. 음수 edge가 있으면 노드를 다시 방문하는 방법이 필요하다.
                        Bellman(1958)의 dynamic programming 반복이 그런 방법이고 시간은{" "}
                        <InlineMath math="O(VE)"/>다. 비용의 합이 음수인 cycle이 있으면 최단 경로 자체가 없다. cycle을 한 번
                        더 돌 때마다 비용이 줄어들기 때문이다.
                    </p>
                    <p>
                        navigation에서는 이 조건을 지키기 쉽다. costmap planner는 스텝의 길이에 셀 비용에 따라 커지는 계수를 곱하므로
                        비용이 항상 양수다. 선호하는 차로를 지나면 보상을 주는 식의 설계는 음수 비용이 아니라 더 작은 양수 비용으로 표현해야 한다.
                    </p>
                    <p>
                        <strong>부동소수점 동률.</strong> <InlineMath math="1"/>과{" "}
                        <InlineMath math="\sqrt{2}"/>의 합은 더하는 순서에 따라 달라진다. 직선 세 번과 대각 세 번의 합은 배정밀도에서
                        순서에 따라 7.242640687119286 또는 7.242640687119285가 된다. 그래서 길이가 같은 두 경로의 우열이 반올림
                        오차로 갈릴 수 있다. 비용은 실용적인 정밀도에서 차이가 없지만 반환되는 경로는 구현마다 다를 수 있다. 테스트에서는 허용 오차를 두고
                        비용을 비교해야 한다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox solves the same problem with BFS and with Dijkstra. The grid is
                    8-connected, so diagonal steps cost <InlineMath math="\sqrt{2}"/>. Switch the queue
                    type and compare. The frontier then follows contours of path cost and not of hop count, and the
                    reported path cost goes down. A path with the fewest edges is not necessarily the
                    cheapest.
                </p>}
                ko={<p>
                    sandbox는 같은 문제를 BFS와 Dijkstra로 각각 푼다. 8-connected grid라 대각 스텝의
                    비용은 <InlineMath math="\sqrt{2}"/>다. 큐 종류를 바꿔 가며 비교할 수 있다. frontier가
                    hop 동심원에서 비용 등고선으로 바뀌고, path cost가 내려간다. edge 수가 최소라고
                    해서 비용도 최소인 것은 아니다.
                </p>}
            />
            <DijkstraSandbox/>
            <TraceReplay algo="dijkstra" maps={["maze01", "open01"]} label={t(
                "Traces recorded from the repository's Dijkstra demo on the benchmark maps",
                "저장소의 Dijkstra demo를 벤치마크 맵에서 실행해 기록한 trace",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    In this repository Dijkstra and A* share one best-first core. Dijkstra is the same
                    loop with the heuristic switched off (<InlineMath math="f = g"/>), so the subclass
                    below is nearly empty.
                </p>}
                ko={<p>
                    이 저장소에서 Dijkstra와 A*는 하나의 best-first 코어를 공유한다. Dijkstra는 같은
                    루프에서 heuristic을 끈 것이다 (<InlineMath math="f = g"/>). 그래서 아래 subclass는
                    거의 비어 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/global_planning/search/dijkstra.py",
                                code: dijkstraPy,
                                href: `${REPO}/python/navigation/global_planning/search/dijkstra.py`,
                            },
                            {
                                name: "python/navigation/global_planning/search/_bestfirst.py",
                                code: bestFirstPy,
                                href: `${REPO}/python/navigation/global_planning/search/_bestfirst.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/src/global_planning/search/dijkstra.cpp",
                                code: dijkstraCpp,
                                href: `${REPO}/cpp/src/global_planning/search/dijkstra.cpp`,
                            },
                            {
                                name: "cpp/include/navigation/global_planning/search/discrete_search.hpp",
                                code: discreteSearchHpp,
                                href: `${REPO}/cpp/include/navigation/global_planning/search/discrete_search.hpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "The Dijkstra subclass and the best-first core it shares with A*",
                    "Dijkstra subclass와, A*와 공유하는 best-first 코어",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    E. W. Dijkstra,{" "}
                    <a href="https://doi.org/10.1007/BF01386390" target="_blank"
                       rel="noopener noreferrer">
                        <em>A Note on Two Problems in Connexion with Graphs</em>
                    </a>,
                    Numerische Mathematik, 1959.
                </li>
                <li>
                    M. L. Fredman, R. E. Tarjan,{" "}
                    <a href="https://doi.org/10.1145/28869.28874" target="_blank"
                       rel="noopener noreferrer">
                        <em>Fibonacci Heaps and Their Uses in Improved Network Optimization
                            Algorithms</em>
                    </a>,
                    Journal of the ACM, 1987.
                </li>
                <li>
                    R. Bellman,{" "}
                    <a href="https://doi.org/10.1090/qam/102435" target="_blank"
                       rel="noopener noreferrer">
                        <em>On a Routing Problem</em>
                    </a>,
                    Quarterly of Applied Mathematics, 16(1):87–90, 1958.
                </li>
            </ol>
        </>
    )
}

export default Dijkstra
