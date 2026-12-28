import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Proof from "../../../../components/Proof";
import ExampleGrid from "../../../../components/panels/global/ExampleGrid";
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
                        The map is given as a graph <InlineMath math="G = (V, E)"/>. A vertex is a place
                        the robot can occupy, here a free cell, and an edge joins two vertices when the
                        robot can move between them in one step. A <em>path</em> of{" "}
                        <InlineMath math="k"/> edges is a sequence of vertices{" "}
                        <InlineMath math="v_0, v_1, \dots, v_k"/> in which every consecutive pair is an
                        edge. BFS takes a start <InlineMath math="s"/> and a goal, and returns a path with
                        as few edges as possible. The number of edges on the best such path is the{" "}
                        <em>hop distance</em>:
                    </p>
                </>}
                ko={<>
                    <p>
                        지도는 그래프 <InlineMath math="G = (V, E)"/>로 주어진다. vertex는 로봇이 있을 수
                        있는 곳(여기서는 free 셀)이고, 한 스텝에 오갈 수 있는 두 vertex를 edge로 잇는다.
                        이웃한 쌍이 모두 edge인 vertex의 나열{" "}
                        <InlineMath math="v_0, v_1, \dots, v_k"/>를 edge가 <InlineMath math="k"/>개인{" "}
                        <em>경로</em>라 한다. BFS는 시작점 <InlineMath math="s"/>와 목표를 받아 edge 수가
                        가장 적은 경로를 반환한다. 그 경로의 edge 수가 <em>hop 거리</em>다.
                    </p>
                </>}
            />
            <BlockMath math="d(v) \;=\; \min_{\text{paths } s \to v} (\text{number of edges}), \qquad L_k \;=\; \{\, v \in V : d(v) = k \,\}"/>
            <Terms items={[
                ["d(v)", <T en={<>hop distance from the start <InlineMath math="s"/> to <InlineMath math="v"/>; <InlineMath math="d(s) = 0"/>, and <InlineMath math="d(v) = \infty"/> when no path exists</>}
                            ko={<>시작점 <InlineMath math="s"/>에서 <InlineMath math="v"/>까지의 hop 거리. <InlineMath math="d(s) = 0"/>이고, 경로가 없으면 <InlineMath math="d(v) = \infty"/>다</>}/>],
                ["L_k", <T en={<>the <InlineMath math="k"/>-th layer: all vertices at hop distance exactly <InlineMath math="k"/></>}
                           ko={<><InlineMath math="k"/>번째 층(layer). hop 거리가 정확히 <InlineMath math="k"/>인 vertex 전체</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        An edge changes the hop distance by at most one, so a vertex
                        of <InlineMath math="L_k"/> has neighbours only
                        in <InlineMath math="L_{k-1}"/>, <InlineMath math="L_k"/>,
                        and <InlineMath math="L_{k+1}"/>. If all of <InlineMath math="L_k"/> is known, then{" "}
                        <InlineMath math="L_{k+1}"/> is exactly the set of neighbours
                        of <InlineMath math="L_k"/> that have not been seen yet. BFS builds the layers one
                        after another with this rule.
                    </p>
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
                        edge 하나를 지날 때 hop 거리는 많아야 1 변한다. 그래서{" "}
                        <InlineMath math="L_k"/>에 속한 vertex의 이웃은 <InlineMath math="L_{k-1}"/>,{" "}
                        <InlineMath math="L_k"/>, <InlineMath math="L_{k+1}"/>에만 있다.{" "}
                        <InlineMath math="L_k"/>를 모두 알고 있으면, <InlineMath math="L_{k+1}"/>은{" "}
                        <InlineMath math="L_k"/>의 이웃 가운데 아직 보지 않은 vertex 전체와 같다. BFS는 이
                        규칙으로 층을 차례로 만들어 간다.
                    </p>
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
                    <li>On a grid <InlineMath math="E \le 8V/2 = 4V"/> for 8-connected motion, so both
                        bounds are linear in the number of cells. The nodes popped before the goal
                        include every cell in the layers <InlineMath math="L_0, \dots, L_{d-1}"/>, where{" "}
                        <InlineMath math="d"/> is the hop distance of the goal. On maze01 the repository's
                        BFS expands 221 cells and A* expands 108.</li>
                </ul>}
                ko={<ul>
                    <li>유한 그래프에서 <strong>완전</strong>하다.</li>
                    <li><strong>hop 수 기준 최적</strong>이다. 비용 기준 최적은 모든 edge 비용이
                        같을 때만 보장된다.</li>
                    <li><strong>시간</strong> <InlineMath math="O(V + E)"/>,{" "}
                        <strong>메모리</strong> <InlineMath math="O(V)"/>. priority queue를 쓰지
                        않으므로 log 항이 없다.</li>
                    <li>각 노드는 큐에 최대 한 번 들어가고, 재확장되지 않는다.</li>
                    <li>8-connected grid에서는 <InlineMath math="E \le 8V/2 = 4V"/>이므로 두 한계 모두 셀
                        수에 비례한다. 목표보다 먼저 꺼내는 노드에는 층{" "}
                        <InlineMath math="L_0, \dots, L_{d-1}"/>의 셀이 모두 들어간다.{" "}
                        <InlineMath math="d"/>는 목표의 hop 거리다. 저장소 구현은 maze01에서 BFS로 221개, A*로
                        108개 셀을 확장한다.</li>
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

            <T
                en={<p>
                    Two details of the implementation matter. A node must be marked as discovered when
                    it is <em>pushed</em>. Marking it when it is popped still gives a correct answer, but
                    the same node can then enter the queue once per incoming edge, and the queue grows
                    to <InlineMath math="O(E)"/>. The goal test may be moved forward to the moment of
                    discovery, because a node's hop distance is already final there. That saves part of
                    the last layer. The same shortcut is wrong for Dijkstra and A*, where a node's cost
                    can still drop after it is discovered. The repository tests at pop time in all three
                    so that their expansion counts are comparable.
                </p>}
                ko={<p>
                    구현할 때 주의할 점이 두 가지 있다. 발견 표시는 큐에 <em>넣을 때</em> 해야 한다. 꺼낼 때
                    표시해도 답은 맞지만, 같은 노드가 들어오는 edge마다 한 번씩 큐에 들어가 큐의 크기가{" "}
                    <InlineMath math="O(E)"/>로 커진다. 목표 검사는 발견 시점으로 앞당길 수 있다. BFS에서는
                    발견할 때 hop 거리가 이미 확정되기 때문이고, 마지막 층의 확장 일부를 아낀다. Dijkstra와
                    A*에서는 발견한 뒤에도 비용이 줄어들 수 있으므로 이렇게 앞당기면 안 된다. 저장소는 확장
                    수를 비교할 수 있도록 세 알고리즘 모두 pop 시점에 검사한다.
                </p>}
            />

            <h2>{t("Why the First Discovery Is Final", "처음 발견한 경로가 최소 edge 경로인 이유")}</h2>
            <T
                en={<p>
                    Write <InlineMath math="\ell(v)"/> for the hop count that BFS assigns
                    to <InlineMath math="v"/>, that is, <InlineMath math="\ell(\text{parent}(v)) + 1"/>, and{" "}
                    <InlineMath math="\ell(v) = \infty"/> if <InlineMath math="v"/> is never discovered. The
                    claim is <InlineMath math="\ell(v) = d(v)"/> for every vertex. It follows from a property
                    of the queue.
                </p>}
                ko={<p>
                    BFS가 <InlineMath math="v"/>에 매기는 hop 수{" "}
                    <InlineMath math="\ell(\text{parent}(v)) + 1"/>을 <InlineMath math="\ell(v)"/>라 하고,
                    끝까지 발견되지 않은 vertex는 <InlineMath math="\ell(v) = \infty"/>로 둔다. 증명할 것은
                    모든 vertex에서 <InlineMath math="\ell(v) = d(v)"/>라는 사실이다. 큐의 성질 하나에서
                    따라 나온다.
                </p>}
            />
            <Proof title={t("Lemma (the queue spans at most two layers)", "보조정리 (큐에는 많아야 두 층이 들어 있다)")}>
                <T
                    en={<p>
                        Let <InlineMath math="v_1, \dots, v_r"/> be the queue contents, front to back. At
                        every moment
                    </p>}
                    ko={<p>
                        큐의 내용을 앞에서부터 <InlineMath math="v_1, \dots, v_r"/>라 하면 항상 다음이
                        성립한다.
                    </p>}
                />
                <BlockMath math="\ell(v_1) \le \ell(v_2) \le \dots \le \ell(v_r) \le \ell(v_1) + 1"/>
                <Terms items={[
                    ["v_1, \\dots, v_r", t("queue contents from the front (next to be popped) to the back", "큐의 내용. v₁이 다음에 꺼낼 맨 앞 노드다")],
                    ["\\ell(v)", t("hop count assigned when v was discovered", "v를 발견할 때 매긴 hop 수")],
                ]}/>
                <T
                    en={<p>
                        The start alone in the queue satisfies it. <strong>Pop.</strong> After{" "}
                        <InlineMath math="v_1"/> is removed the order is unchanged
                        and <InlineMath math="\ell(v_r) \le \ell(v_1) + 1 \le \ell(v_2) + 1"/>.{" "}
                        <strong>Push.</strong> While <InlineMath math="v_1"/> is being expanded, a new node gets{" "}
                        <InlineMath math="\ell = \ell(v_1) + 1"/>, which is at
                        least <InlineMath math="\ell(v_r)"/> and at most <InlineMath math="\ell(v_2) + 1"/>.
                        Both operations preserve the chain. In particular nodes are popped in
                        non-decreasing <InlineMath math="\ell"/>. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        큐에 시작점만 있을 때는 성립한다. <strong>pop.</strong>{" "}
                        <InlineMath math="v_1"/>을 빼도 나머지 순서는 그대로이고{" "}
                        <InlineMath math="\ell(v_r) \le \ell(v_1) + 1 \le \ell(v_2) + 1"/>이다.{" "}
                        <strong>push.</strong> <InlineMath math="v_1"/>을 확장하면서 넣는 노드의 hop 수는{" "}
                        <InlineMath math="\ell(v_1) + 1"/>이다. 이 값은 <InlineMath math="\ell(v_r)"/> 이상이고{" "}
                        <InlineMath math="\ell(v_2) + 1"/> 이하다. 두 연산 모두 부등식을 유지한다. 따라서
                        노드는 <InlineMath math="\ell"/>이 감소하지 않는 순서로 꺼내진다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <Proof title={t("Theorem (BFS computes hop distances)", "정리 (BFS는 hop 거리를 계산한다)")}>
                <T
                    en={<>
                        <p>
                            <strong><InlineMath math="\ell(v) \ge d(v)"/>.</strong> The parent links
                            of <InlineMath math="v"/> form a path with <InlineMath math="\ell(v)"/> edges, and
                            no path has fewer than <InlineMath math="d(v)"/>.
                        </p>
                        <p>
                            <strong><InlineMath math="\ell(v) \le d(v)"/>.</strong> Suppose some vertex has{" "}
                            <InlineMath math="\ell(v) > d(v)"/>, and choose one with the
                            smallest <InlineMath math="d(v)"/>. It is not the start. Let{" "}
                            <InlineMath math="u"/> be the vertex before <InlineMath math="v"/> on a
                            fewest-edge path, so <InlineMath math="d(u) = d(v) - 1"/>. By the choice
                            of <InlineMath math="v"/>, <InlineMath math="\ell(u) = d(u)"/>, so{" "}
                            <InlineMath math="u"/> is discovered and later popped. When it is popped there are
                            two cases:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong><InlineMath math="\ell(v) \ge d(v)"/>.</strong>{" "}
                            <InlineMath math="v"/>에서 부모 링크를 따라가면 edge가{" "}
                            <InlineMath math="\ell(v)"/>개인 경로가 된다. 어떤 경로도 edge가{" "}
                            <InlineMath math="d(v)"/>개보다 적을 수 없다.
                        </p>
                        <p>
                            <strong><InlineMath math="\ell(v) \le d(v)"/>.</strong>{" "}
                            <InlineMath math="\ell(v) > d(v)"/>인 vertex가 있다고 가정하고, 그중{" "}
                            <InlineMath math="d(v)"/>가 가장 작은 것을 고른다. 시작점은 아니다. 최소 edge
                            경로에서 <InlineMath math="v"/> 바로 앞의 vertex를 <InlineMath math="u"/>라 하면{" "}
                            <InlineMath math="d(u) = d(v) - 1"/>이다. <InlineMath math="v"/>를 고른 방법에 의해{" "}
                            <InlineMath math="\ell(u) = d(u)"/>이므로 <InlineMath math="u"/>는 발견되고, 언젠가
                            꺼내진다. 그때 가능한 경우는 두 가지다.
                        </p>
                    </>}
                />
                <BlockMath math="\begin{aligned} v \text{ undiscovered:} \quad & \ell(v) = \ell(u) + 1 = d(v) \\ v \text{ discovered from } w\text{:} \quad & \ell(v) = \ell(w) + 1 \le \ell(u) + 1 = d(v) \end{aligned}"/>
                <Terms items={[
                    ["d(v)", t("true hop distance", "실제 hop 거리")],
                    ["\\ell(v)", t("hop count assigned by BFS", "BFS가 매긴 hop 수")],
                    ["u", t("vertex before v on a fewest-edge path", "최소 edge 경로에서 v 바로 앞의 vertex")],
                    ["w", t("the node that discovered v; it was popped before u, so ℓ(w) ≤ ℓ(u) by the lemma", "v를 발견한 노드. u보다 먼저 꺼내졌으므로 보조정리에 의해 ℓ(w) ≤ ℓ(u)다")],
                ]}/>
                <T
                    en={<p>
                        Both contradict <InlineMath math="\ell(v) > d(v)"/>. Hence{" "}
                        <InlineMath math="\ell = d"/>. A vertex left undiscovered when the queue empties
                        has <InlineMath math="d(v) = \infty"/>, which is why BFS can report failure
                        correctly. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        둘 다 <InlineMath math="\ell(v) > d(v)"/>에 모순이므로{" "}
                        <InlineMath math="\ell = d"/>다. 큐가 빌 때까지 발견되지 않은 vertex는{" "}
                        <InlineMath math="d(v) = \infty"/>이다. BFS가 경로 없음을 올바르게 보고할 수 있는
                        근거다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>

            <h2>{t("Worked Example", "손으로 따라가는 예제")}</h2>
            <T
                en={<p>
                    The map has 3 rows and 4 columns, motion is 4-connected, and neighbours are generated in
                    the repository's order: up, down, left, right. The start is (1, 0) and the goal is
                    (1, 3), written as (row, column). The small numbers are the hop counts BFS assigns.
                </p>}
                ko={<p>
                    3행 4열 지도에서 4-connected로 움직이고, 이웃은 저장소와 같은 순서인 위, 아래, 왼쪽,
                    오른쪽으로 생성한다. 좌표는 (row, col)로 쓰며 시작점은 (1, 0), 목표는 (1, 3)이다. 작은
                    숫자는 BFS가 매긴 hop 수다.
                </p>}
            />
            <ExampleGrid
                rows={["....", ".##.", "...."]} start={[1, 0]} goal={[1, 3]}
                cellText={{"0,0": "1", "2,0": "1", "0,1": "2", "2,1": "2", "0,2": "3", "2,2": "3", "0,3": "4", "2,3": "4", "1,3": "5"}}
                polylines={[{points: [[0.5, 1.5], [0.5, 0.5], [3.5, 0.5], [3.5, 1.5]], tone: "path", label: t("BFS path, 5 edges", "BFS 경로, edge 5개")}]}
                caption={t("Hop counts on the 3 × 4 example map", "3 × 4 예제 지도의 hop 수")}/>
            <table>
                <thead>
                <tr>
                    <th>{t("pop", "꺼낸 노드")}</th>
                    <th>ℓ</th>
                    <th>{t("newly discovered", "새로 발견한 노드")}</th>
                    <th>{t("queue afterwards, node:ℓ", "처리 뒤의 큐, 노드:ℓ")}</th>
                </tr>
                </thead>
                <tbody>
                <tr><td>(1,0)</td><td>0</td><td>(0,0), (2,0)</td><td>(0,0):1, (2,0):1</td></tr>
                <tr><td>(0,0)</td><td>1</td><td>(0,1)</td><td>(2,0):1, (0,1):2</td></tr>
                <tr><td>(2,0)</td><td>1</td><td>(2,1)</td><td>(0,1):2, (2,1):2</td></tr>
                <tr><td>(0,1)</td><td>2</td><td>(0,2)</td><td>(2,1):2, (0,2):3</td></tr>
                <tr><td>(2,1)</td><td>2</td><td>(2,2)</td><td>(0,2):3, (2,2):3</td></tr>
                <tr><td>(0,2)</td><td>3</td><td>(0,3)</td><td>(2,2):3, (0,3):4</td></tr>
                <tr><td>(2,2)</td><td>3</td><td>(2,3)</td><td>(0,3):4, (2,3):4</td></tr>
                <tr><td>(0,3)</td><td>4</td><td>(1,3)</td><td>(2,3):4, (1,3):5</td></tr>
                <tr><td>(2,3)</td><td>4</td><td>{t("none", "없음")}</td><td>(1,3):5</td></tr>
                <tr><td>(1,3)</td><td>5</td><td>{t("goal", "목표")}</td><td>{t("empty", "비어 있음")}</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    Every row of the last column holds at most two consecutive hop counts, as the lemma
                    states. The routes above and below the wall have the same length. The goal is
                    discovered from (0, 3), which was generated first, and (2, 3) then finds it already
                    discovered. Ties are therefore decided by the order in which neighbours are generated.
                </p>}
                ko={<p>
                    마지막 열의 각 행에는 보조정리대로 연속한 두 hop 수만 들어 있다. 벽의 위와 아래로 도는
                    경로는 길이가 같다. 목표는 먼저 생성된 (0, 3)에서 발견되고, (2, 3)을 확장할 때는 이미
                    발견된 상태다. 동률인 경로 중 무엇이 선택되는지는 이웃을 생성하는 순서로 정해진다.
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
                        How much worse the result can be is bounded by the spread of the edge costs. Let
                        every edge cost lie in <InlineMath math="[c_{\min}, c_{\max}]"/>{" "}
                        with <InlineMath math="c_{\min} > 0"/>. The BFS path
                        has <InlineMath math="d"/> edges, and the cheapest path, with
                        cost <InlineMath math="C^*"/>, has at least as many. Therefore
                    </p>
                    <BlockMath math="C_{\text{BFS}} \;\le\; c_{\max}\, d \;\le\; c_{\max}\, \frac{C^*}{c_{\min}}"/>
                    <Terms items={[
                        ["C_{\\text{BFS}},\\ C^*", "cost of the path BFS returns, and cost of the cheapest path"],
                        ["c_{\\min},\\ c_{\\max}", "smallest and largest edge cost in the graph"],
                        ["d", <>hop distance of the goal; the cheapest path has at least <InlineMath math="d"/> edges, each costing at least <InlineMath math="c_{\min}"/></>],
                    ]}/>
                    <p>
                        On the 8-connected grid the factor is <InlineMath math="\sqrt{2}"/>. A straight run
                        shows that it can be reached: (0, 0) → (0, 1) → (0, 2) costs 2,
                        while (0, 0) → (1, 1) → (0, 2) also has two edges and
                        costs <InlineMath math="2\sqrt{2}"/>, and BFS regards them as equal. With arbitrary
                        weights the factor has no fixed limit. For edges S–G of cost 100 and S–A–G of cost 1
                        each, BFS returns the direct edge at cost 100 instead of 2.
                    </p>
                    <p>
                        If all costs are small integers, an edge of cost <InlineMath math="k"/> can be
                        replaced by <InlineMath math="k"/> unit edges in series, and BFS on the enlarged
                        graph then finds the cheapest path. The graph grows with the size of the weights,
                        and real-valued costs cannot be split this way. Dijkstra's algorithm, on the next
                        page, orders the queue by cost instead.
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
                        지형 weight, 회전 penalty가 붙어 edge 비용이 서로 달라지면 이 관계가 깨진다.
                        이때는 edge 수가 가장 적은 경로가 가장 싸다는 보장이 없는데, BFS는 비용을
                        보지 않으므로 이를 구분하지 못한다.
                    </p>
                    <p>
                        얼마나 나빠질 수 있는지는 edge 비용의 범위로 제한된다. 모든 edge 비용이{" "}
                        <InlineMath math="[c_{\min}, c_{\max}]"/>에 있고{" "}
                        <InlineMath math="c_{\min} > 0"/>이라 하자. BFS 경로의 edge는{" "}
                        <InlineMath math="d"/>개이고, 비용이 <InlineMath math="C^*"/>인 최소 비용 경로의 edge는
                        그 이상이다. 따라서 다음이 성립한다.
                    </p>
                    <BlockMath math="C_{\text{BFS}} \;\le\; c_{\max}\, d \;\le\; c_{\max}\, \frac{C^*}{c_{\min}}"/>
                    <Terms items={[
                        ["C_{\\text{BFS}},\\ C^*", "BFS가 반환하는 경로의 비용과 최소 비용 경로의 비용"],
                        ["c_{\\min},\\ c_{\\max}", "그래프에서 가장 작은 edge 비용과 가장 큰 edge 비용"],
                        ["d", <>목표의 hop 거리. 최소 비용 경로의 edge는 <InlineMath math="d"/>개 이상이고 각각 <InlineMath math="c_{\min}"/> 이상이다</>],
                    ]}/>
                    <p>
                        8-connected grid에서 이 배수는 <InlineMath math="\sqrt{2}"/>다. 직선 구간만 보아도 이
                        값에 닿을 수 있다. (0, 0) → (0, 1) → (0, 2)의 비용은 2이고, (0, 0) → (1, 1) → (0, 2)도
                        edge가 두 개지만 비용은 <InlineMath math="2\sqrt{2}"/>다. BFS는 둘을 같게 본다. weight가
                        임의이면 이 배수에 정해진 한계가 없다. S–G의 비용이 100이고 S–A, A–G의 비용이 각각 1이면
                        BFS는 비용 2인 경로 대신 비용 100인 직접 edge를 반환한다.
                    </p>
                    <p>
                        비용이 모두 작은 정수라면 비용 <InlineMath math="k"/>인 edge를 단위 edge{" "}
                        <InlineMath math="k"/>개로 나눌 수 있고, 이렇게 늘린 그래프에서는 BFS가 최소 비용 경로를
                        찾는다. 하지만 그래프가 weight의 크기에 비례해 커지고, 실수 비용은 이렇게 나눌 수 없다.
                        다음 페이지의 Dijkstra 알고리즘은 그 대신 큐를 비용 순으로 정렬한다.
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

            <T
                en={<>
                    <p>
                        <strong>Where BFS is still used in navigation.</strong> Two tasks need only
                        connectivity or hop counts. The first is a reachability test: a BFS from the
                        start visits exactly the connected component of the start, so a goal that is
                        not visited cannot be reached by any planner on that grid. The Visibility A*
                        and Anya implementations of this repository begin with such a pass. The
                        second is a distance map. If all blocked cells are put into the queue at the
                        start with hop count 0, a single BFS on the 4-connected grid labels every
                        free cell with its Manhattan distance to the nearest obstacle in{" "}
                        <InlineMath math="O(V)"/> time. The proof above carries over, because the
                        initial queue contains a single layer. The hop count is only an
                        approximation of the Euclidean distance, and it overestimates it by a factor
                        of up to <InlineMath math="\sqrt{2}"/> along diagonals.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>navigation에서 BFS를 쓰는 곳.</strong> 연결 여부나 hop 수만 필요한 일이 두 가지 있다. 첫째는
                        도달 가능성 검사다. 시작점에서 BFS를 하면 시작점이 속한 연결 성분을 빠짐없이 방문한다. 방문하지 않은 목표에는 그 grid 위의
                        어떤 planner도 도달할 수 없다. 이 저장소의 Visibility A*와 Anya 구현도 이 과정으로 시작한다. 둘째는 거리
                        지도다. 막힌 셀을 모두 hop 수 0으로 큐에 넣고 4-connected grid에서 BFS를 한 번 하면, 모든 free 셀에 가장
                        가까운 장애물까지의 Manhattan 거리가 <InlineMath math="O(V)"/> 시간에 매겨진다. 처음 큐에 한 층만 들어
                        있으므로 위 증명이 그대로 적용된다. hop 수는 Euclidean 거리의 근사일 뿐이고, 대각선 방향에서는 최대{" "}
                        <InlineMath math="\sqrt{2}"/>배까지 크다.
                    </p>
                </>}
            />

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
