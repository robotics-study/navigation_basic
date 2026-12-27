import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import DijkstraSandbox from "../../../../components/panels/global/dijkstra/DijkstraSandbox";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import CodeTabs from "../../../../components/CodeTabs";
import Pseudocode from "../../../../components/Pseudocode";
import dijkstraPy from "../../../../../../python/navigation/global_planning/search/dijkstra.py?raw";
import bestFirstPy from "../../../../../../python/navigation/global_planning/search/_bestfirst.py?raw";
import dijkstraCpp from "../../../../../../cpp/src/global_planning/search/dijkstra.cpp?raw";
import discreteSearchHpp from "../../../../../../cpp/include/navigation/global_planning/search/discrete_search.hpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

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
                        BFS expands nodes in the order they were <em>discovered</em>, which is also the
                        order of hop count. Dijkstra changes one thing. It expands nodes in order of
                        their <em>cost from the start</em>:
                    </p>
                    <BlockMath math="g(n) = \min_{\text{paths } s \to n} \sum_{\text{edges}} c(e)"/>
                    <Terms items={[
                        ["g(n)", <>cost of the cheapest start→<InlineMath math="n"/> path found so far. When the node is settled, it equals the true minimum</>],
                        ["s", "the start node"],
                        ["c(e)", <><strong>the new term</strong>: the non-negative cost of edge <InlineMath math="e"/>. In BFS every edge implicitly costs 1</>],
                    ]}/>
                    <p>
                        To keep this order, Dijkstra uses a priority queue instead of a FIFO queue. BFS
                        fixes a node's parent at first discovery, but Dijkstra keeps <em>relaxing</em>:
                        whenever a cheaper way to a discovered node appears, its{" "}
                        <InlineMath math="g"/> and parent are updated. A node's cost becomes final only
                        when it is popped, that is, <em>settled</em>. No cheaper path to it can appear
                        after that.
                    </p>
                </>}
                ko={<>
                    <p>
                        BFS는 노드를 <em>발견한 순서</em>대로 확장하고, 이 순서는 hop 수 순서와 같다.
                        Dijkstra는 이 기준 하나만 바꿔, <em>시작점부터의 비용</em>이 작은 순서로
                        확장한다:
                    </p>
                    <BlockMath math="g(n) = \min_{\text{paths } s \to n} \sum_{\text{edges}} c(e)"/>
                    <Terms items={[
                        ["g(n)", <>지금까지 찾은 시작→<InlineMath math="n"/> 경로의 최소 비용. settle 될 때 실제 최솟값과 같아진다</>],
                        ["s", "시작 노드"],
                        ["c(e)", <><strong>새로 추가된 항</strong>: edge <InlineMath math="e"/>의 비용(음수 아님). BFS는 모든 edge의 비용을 암묵적으로 1로 본 셈이다</>],
                    ]}/>
                    <p>
                        이 순서를 유지하려고 FIFO 큐 대신 priority queue를 쓴다. BFS는 처음 발견할 때
                        부모를 고정하지만, Dijkstra는 계속 <em>relax</em> 한다. 이미 발견된 노드로 가는
                        더 싼 길이 나타날 때마다 <InlineMath math="g"/>와 부모를 갱신한다. 노드의
                        비용은 큐에서 꺼내질 때, 즉 <em>settle</em> 될 때 확정된다. 그 뒤로는 더 싼 길이
                        나올 수 없다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Complete</strong> on finite graphs; <strong>optimal</strong> for
                        non-negative edge costs.</li>
                    <li><strong>Time</strong> <InlineMath math="O((V + E)\log V)"/> with a binary
                        heap. A Fibonacci heap gives <InlineMath math="O(E + V\log V)"/>, which is
                        mostly of theoretical interest. <strong>Memory</strong>{" "}
                        <InlineMath math="O(V)"/>.</li>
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
                        <InlineMath math="O((V + E)\log V)"/>다. Fibonacci heap을 쓰면{" "}
                        <InlineMath math="O(E + V\log V)"/>지만 주로 이론적인 의미가 있다.{" "}
                        <strong>메모리</strong>는 <InlineMath math="O(V)"/>다.</li>
                    <li>노드를 <InlineMath math="g"/>가 감소하지 않는 순서로 확장한다. 그래서
                        frontier가 비용 등고선을 따라 사방으로 퍼진다. A*는 heuristic을 더해 이
                        방향성 없는 탐색을 줄인다.</li>
                    <li>one-to-all 문제를 푼다. 큐가 빌 때까지 돌리면 <em>모든</em> 노드로 가는 최단
                        경로가 나온다. costmap potential도 이렇게 만든다.</li>
                </ul>}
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
                            <strong>Setup.</strong> Edge costs <InlineMath math="\ge 0"/>; induction
                            on pop order, so every settled <InlineMath math="u"/> already has{" "}
                            <InlineMath math="g(u) = \delta(s, u)"/>. Suppose <InlineMath math="n"/>{" "}
                            pops with <InlineMath math="g(n) > \delta(s, n)"/>.
                        </p>
                        <p>
                            Take a shortest path <InlineMath math="\sigma"/> to{" "}
                            <InlineMath math="n"/>; let <InlineMath math="(u, v)"/> be its first
                            edge leaving the settled set. Then:
                        </p>
                        <BlockMath math="g(v) \;\overset{\text{relaxed}}{\le}\; \delta(s, u) + c(u, v) \;\overset{c\,\ge\,0}{\le}\; \delta(s, n) \;<\; g(n)"/>
                        <Terms items={[
                            ["\\delta(s, x)", <>true shortest-path cost from the start to <InlineMath math="x"/></>],
                            ["(u, v)", <>the first edge of the shortest path <InlineMath math="\sigma"/> that leaves the settled set: <InlineMath math="u"/> settled, <InlineMath math="v"/> not yet</>],
                            ["g(\\cdot)", "cheapest cost found so far; relaxing (u, v) already offered v the value δ(s,u) + c(u,v)"],
                        ]}/>
                        <p>
                            So <InlineMath math="v"/> would have been popped before{" "}
                            <InlineMath math="n"/>, a contradiction. A negative edge breaks the middle
                            inequality. Graphs with negative edges need an algorithm such as
                            Bellman–Ford. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> edge 비용은 <InlineMath math="\ge 0"/>이다. 꺼낸
                            순서에 대한 귀납법을 쓴다. 이미 settle 된 모든 <InlineMath math="u"/>는{" "}
                            <InlineMath math="g(u) = \delta(s, u)"/>를 만족한다. 이제{" "}
                            <InlineMath math="n"/>이 <InlineMath math="g(n) > \delta(s, n)"/>인
                            상태로 꺼내졌다고 하자.
                        </p>
                        <p>
                            <InlineMath math="n"/>으로 가는 최단 경로 <InlineMath math="\sigma"/>에서
                            settle 집합을 처음 벗어나는 edge를 <InlineMath math="(u, v)"/>라 하면
                            다음이 성립한다.
                        </p>
                        <BlockMath math="g(v) \;\overset{\text{relaxed}}{\le}\; \delta(s, u) + c(u, v) \;\overset{c\,\ge\,0}{\le}\; \delta(s, n) \;<\; g(n)"/>
                        <Terms items={[
                            ["\\delta(s, x)", <>시작→<InlineMath math="x"/>의 실제 최단 비용</>],
                            ["(u, v)", <>최단 경로 <InlineMath math="\sigma"/>가 settle 집합을 처음 벗어나는 edge. <InlineMath math="u"/>는 settle 되었고 <InlineMath math="v"/>는 아직 아니다</>],
                            ["g(\\cdot)", "지금까지 찾은 최소 비용. (u, v)를 relax 할 때 g(v)는 이미 δ(s,u) + c(u,v) 이하가 되었다"],
                        ]}/>
                        <p>
                            따라서 <InlineMath math="v"/>가 <InlineMath math="n"/>보다 먼저 꺼내졌어야
                            하므로 모순이다. 음수 edge가 있으면 가운데 부등호가 깨진다. 그런
                            그래프에는 Bellman–Ford 같은 알고리즘이 필요하다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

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
            </ol>
        </>
    )
}

export default Dijkstra
