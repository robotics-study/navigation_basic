import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import AStarSandbox from "../../../../components/panels/global/astar/AStarSandbox";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import CodeTabs from "../../../../components/CodeTabs";
import Pseudocode from "../../../../components/Pseudocode";
import astarPy from "../../../../../../python/navigation/global_planning/search/astar.py?raw";
import bestFirstPy from "../../../../../../python/navigation/global_planning/search/_bestfirst.py?raw";
import astarCpp from "../../../../../../cpp/src/global_planning/search/astar.cpp?raw";
import discreteSearchHpp from "../../../../../../cpp/include/navigation/global_planning/search/discrete_search.hpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Astar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A* is the standard algorithm for pathfinding. Given a graph, a start, and a goal, it
                    returns a least-cost path while expanding as few nodes as it can. Hart, Nilsson, and
                    Raphael published it in 1968 as part of the Shakey robot project. More than half a
                    century later it is still the default choice for shortest-path problems, from game
                    maps to robot occupancy grids.
                </p>}
                ko={<p>
                    A*는 pathfinding의 표준 알고리즘이다. 그래프와 시작, 목표를 주면 최소 비용 경로를
                    찾는데, 그 과정에서 확장하는 노드 수를 되도록 줄인다. 1968년 Hart, Nilsson,
                    Raphael이 Shakey 로봇 프로젝트에서 발표했다. 반세기가 넘은 지금도 게임 맵부터
                    로봇 occupancy grid까지 최단 경로 문제에 기본으로 쓰인다.
                </p>}
            />

            <h2>{t("The Evaluation Function f = g + h", "평가 함수 f = g + h")}</h2>
            <T
                en={<>
                    <p>
                        Start with Dijkstra's algorithm. It grows a frontier outward from the start,
                        always expanding the node whose cost-from-start <InlineMath math="g(n)"/> is
                        smallest. This is provably optimal, but the search has no sense of direction.
                        The frontier spreads in all directions and spends as much effort on nodes that
                        lead <em>away</em> from the goal, because the ordering contains no information
                        about where the goal is.
                    </p>
                    <p>
                        A* adds that information. Suppose that for every node we also had an
                        estimate <InlineMath math="h(n)"/> of the cost still remaining to the goal.
                        Then we can order nodes by the estimated cost of the whole path through each
                        node, not just by the cost so far:
                    </p>
                    <BlockMath math="f(n) \;=\; \underbrace{g(n)}_{\text{cost from start}} \;+\; \underbrace{h(n)}_{\text{estimated cost to goal}}"/>
                    <Terms items={[
                        ["f(n)", <>priority of <InlineMath math="n"/> in the frontier: the estimated total cost of the cheapest start→goal path through <InlineMath math="n"/></>],
                        ["g(n)", <>actual cost of the cheapest path found <em>so far</em> from the start to <InlineMath math="n"/> (same quantity Dijkstra sorts by)</>],
                        ["h(n)", <><strong>the new term</strong>: a heuristic estimate of the cost still remaining from <InlineMath math="n"/> to the goal</>],
                    ]}/>
                    <p>
                        A* is Dijkstra with the frontier ordered by <InlineMath math="f"/> instead
                        of <InlineMath math="g"/>. Two extreme cases show what <InlineMath math="h"/>{" "}
                        does. With <InlineMath math="h \equiv 0"/> the ordering is the same as
                        Dijkstra's. With a perfect estimate <InlineMath math="h = h^*"/> (the true
                        remaining cost), every node on an optimal path has the
                        same <InlineMath math="f"/>, and the search goes straight to the goal while
                        expanding almost nothing else. Practical heuristics fall between the two. As
                        long as <InlineMath math="h"/> stays below <InlineMath math="h^*"/>, the closer
                        it gets, the smaller the searched region.
                    </p>
                </>}
                ko={<>
                    <p>
                        Dijkstra 알고리즘에서 출발하자. Dijkstra는 시작점에서 frontier를 바깥으로
                        키워 가며, 항상 시작점부터의 비용 <InlineMath math="g(n)"/>이 가장 작은
                        노드를 확장한다. 최적성은 증명되어 있지만 탐색에 방향이 없다. frontier가 모든
                        방향으로 퍼지면서 목표에서 <em>멀어지는</em> 노드도 똑같이 확장한다. 정렬
                        기준에 목표의 위치에 대한 정보가 없기 때문이다.
                    </p>
                    <p>
                        A*는 이 정보를 더한다. 각 노드에서 목표까지 남은 비용의 추정치{" "}
                        <InlineMath math="h(n)"/>도 알고 있다고 하자. 그러면 지금까지 든 비용만 보지
                        않고, 이 노드를 지나는 전체 경로의 예상 비용으로 노드를 정렬할 수 있다:
                    </p>
                    <BlockMath math="f(n) \;=\; \underbrace{g(n)}_{\text{시작점부터의 비용}} \;+\; \underbrace{h(n)}_{\text{목표까지의 추정 비용}}"/>
                    <Terms items={[
                        ["f(n)", <>frontier에서 <InlineMath math="n"/>의 우선순위. <InlineMath math="n"/>을 지나는 가장 싼 시작→목표 경로의 총비용 추정치</>],
                        ["g(n)", <>지금까지 찾은 시작→<InlineMath math="n"/> 경로의 최소 실제 비용 (Dijkstra의 정렬 기준과 같은 값)</>],
                        ["h(n)", <><strong>새로 추가된 항</strong>: <InlineMath math="n"/>에서 목표까지 남은 비용의 heuristic 추정치</>],
                    ]}/>
                    <p>
                        A*는 frontier를 <InlineMath math="g"/> 대신 <InlineMath math="f"/>로
                        정렬한 Dijkstra다. 두 극단을 보면 <InlineMath math="h"/>의 역할을 알 수 있다.{" "}
                        <InlineMath math="h \equiv 0"/>이면 Dijkstra와 같아진다. 추정치가 완벽해서{" "}
                        <InlineMath math="h = h^*"/>(실제 남은 비용)이면 최적 경로 위의 모든 노드가
                        같은 <InlineMath math="f"/> 값을 갖고, 탐색은 다른 곳을 거의 확장하지 않은 채
                        목표까지 곧장 나아간다. 실제로 쓰는 heuristic은 둘 사이에 있다.{" "}
                        <InlineMath math="h"/>가 <InlineMath math="h^*"/>를 넘지 않으면서{" "}
                        <InlineMath math="h^*"/>에 가까울수록 탐색 영역이 좁아진다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li><strong>Complete</strong> on finite graphs: if a path exists, A* finds one.</li>
                        <li><strong>Optimal</strong> with an admissible <InlineMath math="h"/>. If
                            expanded nodes are never reopened, <InlineMath math="h"/> must also be
                            consistent. With weight <InlineMath math="w > 1"/> the cost is at
                            most <InlineMath math="w \cdot C^*"/>.</li>
                        <li><strong>Optimally efficient</strong>: with a consistent heuristic, no other
                            optimal algorithm using the same heuristic information expands fewer nodes,
                            up to tie-breaking (Dechter &amp; Pearl, 1985).</li>
                        <li><strong>Cost</strong>: worst-case time and memory are{" "}
                            <InlineMath math="O(b^d)"/> in branching factor <InlineMath math="b"/> and
                            solution depth <InlineMath math="d"/>. A good heuristic greatly reduces the
                            number of expansions in practice but does not change this worst case. Memory
                            usually runs out first. Variants that return an answer within a time limit
                            (ARA*) or reuse earlier search results (D* Lite) are covered in later
                            pages.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>completeness</strong>: 유한 그래프에서 경로가 존재하면 반드시 찾는다.</li>
                        <li><strong>최적성</strong>: <InlineMath math="h"/>가 admissible이면 최적이다.
                            한번 확장한 노드를 다시 열지 않는 구현이라면 consistent이기도 해야 한다.
                            가중치 <InlineMath math="w > 1"/>에서는 비용이 최대{" "}
                            <InlineMath math="w \cdot C^*"/>다.</li>
                        <li><strong>최적 효율성</strong>: consistent heuristic에서는, 같은 heuristic
                            정보를 쓰는 어떤 최적 알고리즘도 tie-breaking 차이를 빼면 A*보다 적은
                            노드를 확장할 수 없다 (Dechter &amp; Pearl, 1985).</li>
                        <li><strong>비용</strong>: 최악의 경우 시간과 메모리 모두 branching factor{" "}
                            <InlineMath math="b"/>와 해 깊이 <InlineMath math="d"/>에 대해{" "}
                            <InlineMath math="O(b^d)"/>다. 좋은 heuristic은 실제 확장 수를 크게 줄이지만
                            이 최악의 경우를 바꾸지는 못한다. 보통 메모리가 먼저 바닥난다. 제한 시간
                            안에 답을 내는 변형(ARA*)과 이전 탐색 결과를 재사용하는 변형(D* Lite)은 뒤
                            페이지에서 다룬다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    A* maintains two data structures. <strong>OPEN</strong> is a priority queue of
                    discovered but unexpanded nodes, keyed by <InlineMath math="f"/>.{" "}
                    <strong>CLOSED</strong> is the set of nodes already expanded. Each node stores
                    its best-known <InlineMath math="g"/> and its parent, and the final path is
                    reconstructed by following the parents.
                </p>}
                ko={<p>
                    A*는 자료구조 두 개를 유지한다. <strong>OPEN</strong>은 발견했지만 아직 확장하지
                    않은 노드를 <InlineMath math="f"/> 순으로 담는 priority queue이고,{" "}
                    <strong>CLOSED</strong>는 이미 확장한 노드의 집합이다. 각 노드는 지금까지 알려진
                    가장 작은 <InlineMath math="g"/> 값과 부모를 저장한다. 최종 경로는 부모를
                    거슬러 올라가 복원한다.
                </p>}
            />
            <Pseudocode code={`OPEN ← min-heap keyed by f;  g[start] ← 0;  push (h(start), start)   # 1
while OPEN is not empty:
    n ← pop_min(OPEN);  move n to CLOSED                               # 2
    if n = goal:                                                       # 3
        return reconstruct(parent, goal)
    for each neighbor n' with edge cost c(n, n'):
        if g[n] + c(n, n') < g[n']:                                    # 4
            g[n'] ← g[n] + c(n, n');  parent[n'] ← n                   # 5
            f[n'] ← g[n'] + h(n')
            push (f[n'], n') into OPEN
return failure`}/>
            <T
                en={<ol>
                    <li>Put the start in OPEN. Its <InlineMath math="g"/> is 0, so its priority is
                        just the estimate <InlineMath math="f = h(\text{start})"/>.</li>
                    <li>Pop the node with the smallest <InlineMath math="f"/>, the one with the lowest
                        estimated total cost, and move it to CLOSED so it is never expanded again.
                        This is safe with a consistent <InlineMath math="h"/>, because its{" "}
                        <InlineMath math="g"/> is already final.</li>
                    <li>Check the goal <em>at pop time</em>. Checking when the goal is generated
                        would return the first path found, which may not be the cheapest. This is a
                        common way to lose optimality.</li>
                    <li>Compare going through <InlineMath math="n"/> against the best known route
                        to each neighbor (relaxation). If it is not an improvement, skip it.</li>
                    <li>Record the better <InlineMath math="g"/> and parent, recompute{" "}
                        <InlineMath math="f"/>, and push the neighbor again. The stale queue entry
                        is skipped when it is popped.</li>
                </ol>}
                ko={<ol>
                    <li>시작 노드를 OPEN에 넣는다. <InlineMath math="g"/>가 0이므로 우선순위는
                        추정치만 남은 <InlineMath math="f = h(\text{start})"/>다.</li>
                    <li><InlineMath math="f"/>가 가장 작은 노드, 즉 예상 총비용이 가장 작은 노드를
                        꺼내 CLOSED로 옮긴다. 이 노드는 다시 확장하지 않는다. consistent{" "}
                        <InlineMath math="h"/>에서는 이때의 <InlineMath math="g"/>가 이미 확정된
                        값이므로 안전하다.</li>
                    <li>목표 검사는 <em>pop 시점에</em> 한다. 목표가 생성될 때 검사하면 처음 찾은
                        경로를 반환하게 되고, 그 경로가 가장 싸다는 보장이 없다. 최적성을 잃는 흔한
                        실수다.</li>
                    <li>각 이웃에 대해, <InlineMath math="n"/>을 거쳐 가는 길과 지금까지 알려진 가장
                        싼 길을 비교한다 (relaxation). 더 싸지 않으면 넘어간다.</li>
                    <li>더 싸면 <InlineMath math="g"/>와 부모를 갱신하고, <InlineMath math="f"/>를
                        다시 계산해 push 한다. stale 항목은 나중에 꺼낼 때 건너뛴다.</li>
                </ol>}
            />
            <T
                en={<p>
                    In practice, <strong>tie-breaking</strong> also matters. On a uniform-cost grid
                    many nodes share the same <InlineMath math="f"/>, and a queue that ignores this may
                    expand all of them. Preferring the node with the larger <InlineMath math="g"/>{" "}
                    (farther along its path) among equal <InlineMath math="f"/> avoids most of that
                    work. The sandbox below uses this rule.
                </p>}
                ko={<p>
                    구현할 때는 <strong>tie-breaking</strong>도 중요하다. 균일 비용 grid에서는 많은
                    노드가 같은 <InlineMath math="f"/>를 갖는다. 이를 고려하지 않으면 동률인 노드를
                    전부 확장할 수 있다. <InlineMath math="f"/>가 같을 때 <InlineMath math="g"/>가 큰
                    노드, 즉 경로를 따라 더 멀리 간 노드를 우선하면 이 낭비를 대부분 피한다. 아래
                    sandbox가 이 규칙을 쓴다.
                </p>}
            />

            <h2>{t("Heuristics", "Heuristic")}</h2>
            <T
                en={<>
                    <p>
                        The guarantees of A* depend on what we require
                        of <InlineMath math="h"/>. Two properties matter:
                    </p>
                    <ul>
                        <li>
                            <strong>Admissible</strong>: <InlineMath math="h(n) \le h^*(n)"/> for every
                            node. The estimate never exceeds the true remaining cost. This is what
                            makes the path A* returns optimal.
                        </li>
                        <li>
                            <strong>Consistent</strong> (monotone):{" "}
                            <InlineMath math="h(n) \le c(n, n') + h(n')"/> for every edge, a triangle
                            inequality. If <InlineMath math="h"/> is 0 at the goal, consistency implies
                            admissibility. It also guarantees that once a node is expanded its{" "}
                            <InlineMath math="g"/> is final, so no node needs re-expansion.
                        </li>
                    </ul>
                    <p>
                        The standard choices on grids are each admissible for their motion model:
                        Manhattan distance for 4-connected motion, <em>octile</em> distance for
                        8-connected motion, and Euclidean distance for any-angle motion. Euclidean
                        distance is also admissible for the first two, but it is a looser bound there.
                        Octile distance is
                    </p>
                    <BlockMath math="h_{\text{octile}}(n) = \max(\Delta r, \Delta c) + (\sqrt{2} - 1)\,\min(\Delta r, \Delta c)"/>
                    <Terms items={[
                        ["\\Delta r,\\ \\Delta c", <>row / column distance from <InlineMath math="n"/> to the goal (absolute values)</>],
                        ["\\max(\\Delta r, \\Delta c)", "number of steps needed on an empty grid, set by the longer axis"],
                        ["(\\sqrt{2}-1)\\min(\\Delta r, \\Delta c)", <>extra cost of the <InlineMath math="\min(\Delta r, \Delta c)"/> diagonal steps: each costs <InlineMath math="\sqrt 2"/> instead of 1</>],
                    ]}/>
                    <p>
                        Multiplying an admissible heuristic by a weight gives{" "}
                        <strong>weighted A*</strong> (Pohl, 1970). The frontier is ordered
                        by <InlineMath math="f = g + w\,h"/> with <InlineMath math="w > 1"/>. The
                        search becomes greedier and usually expands fewer nodes. Optimality is lost, but
                        the returned path costs at most <InlineMath math="w"/> times the optimum. At{" "}
                        <InlineMath math="w = 0"/> the search is Dijkstra, and as{" "}
                        <InlineMath math="w"/> grows it approaches greedy best-first search. In this
                        repository the weight is the <code>heuristic_weight</code> parameter.
                    </p>
                </>}
                ko={<>
                    <p>
                        A*의 보장은 <InlineMath math="h"/>가 어떤 조건을 만족하느냐에 달려 있다.
                        중요한 성질은 두 가지다:
                    </p>
                    <ul>
                        <li>
                            <strong>Admissible</strong>: 모든 노드에서{" "}
                            <InlineMath math="h(n) \le h^*(n)"/>이다. 추정치가 실제 남은 비용을 넘지
                            않는다는 뜻이다. A*가 반환하는 경로가 최적인 것은 이 성질 덕분이다.
                        </li>
                        <li>
                            <strong>Consistent</strong> (monotone): 모든 edge에서{" "}
                            <InlineMath math="h(n) \le c(n, n') + h(n')"/>이다. 일종의 삼각 부등식이다.
                            목표에서 <InlineMath math="h"/>가 0이면 consistency는 admissibility를
                            함의한다. 또한 한번 확장된 노드의 <InlineMath math="g"/>가 최종값임을
                            보장하므로 재확장이 필요 없다.
                        </li>
                    </ul>
                    <p>
                        grid에서 흔히 쓰는 heuristic은 각자의 이동 모델에서 admissible이다. 4-connected
                        이동에는 Manhattan 거리, 8-connected 이동에는 <em>octile</em> 거리, any-angle
                        이동에는 Euclidean 거리를 쓴다. Euclidean 거리는 앞의 두 이동에서도
                        admissible이지만 더 느슨하다. octile 거리는 다음과 같다:
                    </p>
                    <BlockMath math="h_{\text{octile}}(n) = \max(\Delta r, \Delta c) + (\sqrt{2} - 1)\,\min(\Delta r, \Delta c)"/>
                    <Terms items={[
                        ["\\Delta r,\\ \\Delta c", <><InlineMath math="n"/>에서 목표까지의 row / column 거리 (절댓값)</>],
                        ["\\max(\\Delta r, \\Delta c)", "빈 grid에서 필요한 스텝 수. 긴 축이 결정한다"],
                        ["(\\sqrt{2}-1)\\min(\\Delta r, \\Delta c)", <>대각 스텝 <InlineMath math="\min(\Delta r, \Delta c)"/>개의 추가 비용. 각각 1 대신 <InlineMath math="\sqrt 2"/>가 든다</>],
                    ]}/>
                    <p>
                        admissible heuristic에 가중치를 곱하면 <strong>weighted A*</strong>(Pohl,
                        1970)가 된다. frontier를 <InlineMath math="f = g + w\,h"/>
                        (<InlineMath math="w > 1"/>)로 정렬한다. 탐색은 greedy해지고 보통 확장
                        노드가 줄어든다. 최적성은 잃지만, 반환 경로의 비용은 최적의{" "}
                        <InlineMath math="w"/>배를 넘지 않는다. <InlineMath math="w = 0"/>이면
                        Dijkstra이고, <InlineMath math="w"/>가 커질수록 greedy best-first에 가까워진다.
                        이 저장소에서는 <code>heuristic_weight</code> parameter가 이 가중치다.
                    </p>
                </>}
            />

            <h2>{t("Why A* Is Optimal", "A*는 왜 최적인가")}</h2>
            <T
                en={<p>
                    With an admissible heuristic, the path A* has when it first pops the goal from OPEN
                    is optimal. If a cheaper path existed, some node on it would still be in OPEN with
                    an <InlineMath math="f"/> value no larger than that path's cost, so it would have
                    been popped before the goal. The formal proofs are folded below.
                </p>}
                ko={<p>
                    heuristic이 admissible이면, A*가 목표를 OPEN에서 처음 꺼낼 때의 경로가 최적이다. 더
                    싼 경로가 있었다면 그 경로 위의 어떤 노드가 그 경로의 비용 이하인{" "}
                    <InlineMath math="f"/> 값으로 OPEN에 남아 있었을 것이고, 목표보다 먼저 꺼내졌을
                    것이다. 엄밀한 증명은 아래에 접어 두었다.
                </p>}
            />
            <Proof title={t("Theorem (optimality of A*)", "정리 (A*의 최적성)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> <InlineMath math="h"/> is admissible and edge costs
                            are positive. Nodes are reopened when a cheaper path to them is found; with
                            a consistent <InlineMath math="h"/> this never happens. Suppose the goal pops
                            with <InlineMath math="g(\text{goal}) > C^*"/>.
                        </p>
                        <p>
                            Take an optimal path <InlineMath math="\sigma"/>. Before the goal is popped,
                            some node of it is always in OPEN. Let <InlineMath math="n"/> be the first
                            such node along <InlineMath math="\sigma"/>. Everything before{" "}
                            <InlineMath math="n"/> has been expanded with its optimal cost,
                            so <InlineMath math="g(n) = g^*(n)"/> and:
                        </p>
                        <BlockMath math="f(n) = g^*(n) + h(n) \;\overset{\text{admissible}}{\le}\; g^*(n) + h^*(n) \;=\; C^* \;<\; g(\text{goal}) = f(\text{goal})"/>
                        <Terms items={[
                            ["g^*(n)", <>true optimal cost from the start to <InlineMath math="n"/></>],
                            ["h^*(n)", <>true optimal remaining cost from <InlineMath math="n"/> to the goal (admissibility says <InlineMath math="h \le h^*"/>)</>],
                            ["C^*", "cost of the optimal start→goal path"],
                            ["f,\\ g,\\ h", <>the A* quantities: <InlineMath math="f = g + h"/>, <InlineMath math="g"/> = cheapest path found so far, <InlineMath math="h"/> = heuristic estimate</>],
                        ]}/>
                        <p>
                            So <InlineMath math="n"/> would have been popped before the goal, a
                            contradiction. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> <InlineMath math="h"/>는 admissible이고 edge 비용은
                            양수다. 더 싼 경로가 발견된 노드는 다시 연다고 하자 (consistent{" "}
                            <InlineMath math="h"/>에서는 이런 일이 생기지 않는다). 귀류법으로 목표가{" "}
                            <InlineMath math="g(\text{goal}) > C^*"/>인 상태로 꺼내졌다고 하자.
                        </p>
                        <p>
                            최적 경로 <InlineMath math="\sigma"/>를 하나 잡는다. 목표가 꺼내지기 전까지{" "}
                            <InlineMath math="\sigma"/> 위의 노드 중 하나는 항상 OPEN에 있다. 그중
                            첫 노드를 <InlineMath math="n"/>이라 하면, <InlineMath math="n"/> 앞의
                            노드는 모두 최적 비용으로 확장되었으므로{" "}
                            <InlineMath math="g(n) = g^*(n)"/>이고 다음이 성립한다.
                        </p>
                        <BlockMath math="f(n) = g^*(n) + h(n) \;\overset{\text{admissible}}{\le}\; g^*(n) + h^*(n) \;=\; C^* \;<\; g(\text{goal}) = f(\text{goal})"/>
                        <Terms items={[
                            ["g^*(n)", <>시작→<InlineMath math="n"/>의 실제 최적 비용</>],
                            ["h^*(n)", <><InlineMath math="n"/>→목표의 실제 최적 비용 (admissible은 <InlineMath math="h \le h^*"/>라는 뜻)</>],
                            ["C^*", "최적 시작→목표 경로의 비용"],
                            ["f,\\ g,\\ h", <>A*에서 쓰는 값: <InlineMath math="f = g + h"/>, <InlineMath math="g"/> = 지금까지 찾은 최소 비용, <InlineMath math="h"/> = heuristic 추정치</>],
                        ]}/>
                        <p>
                            따라서 <InlineMath math="n"/>이 목표보다 먼저 꺼내졌어야 하므로 모순이다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Lemma (consistency ⇒ no re-expansion)", "보조정리 (consistency ⇒ 재확장 불필요)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Consistency:{" "}
                            <InlineMath math="h(n) \le c(n, n') + h(n')"/> on every edge. Then along
                            any expansion:
                        </p>
                        <BlockMath math="f(n') = g(n) + c(n, n') + h(n') \;\overset{\text{consistency}}{\ge}\; g(n) + h(n) = f(n)"/>
                        <Terms items={[
                            ["n,\\ n'", <>an expansion step: <InlineMath math="n"/> is popped and its neighbor <InlineMath math="n'"/> is relaxed through it</>],
                            ["c(n, n')", "cost of the edge between them"],
                            ["f(\\cdot)", <>frontier priority <InlineMath math="g + h"/>. The inequality uses <InlineMath math="h(n) \le c(n, n') + h(n')"/></>],
                        ]}/>
                        <p>
                            So <InlineMath math="f"/> never decreases along explored paths, and nodes are
                            expanded in non-decreasing order of <InlineMath math="f"/>. It follows that a
                            node already has its optimal <InlineMath math="g"/> at its first expansion.
                            Nothing needs to be reopened, and a plain CLOSED set is enough.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 모든 edge에서 consistency{" "}
                            <InlineMath math="h(n) \le c(n, n') + h(n')"/>이 성립한다. 그러면 임의의
                            확장에서 다음이 성립한다.
                        </p>
                        <BlockMath math="f(n') = g(n) + c(n, n') + h(n') \;\overset{\text{consistency}}{\ge}\; g(n) + h(n) = f(n)"/>
                        <Terms items={[
                            ["n,\\ n'", <>확장 한 스텝: <InlineMath math="n"/>이 꺼내지고, 이웃 <InlineMath math="n'"/>이 <InlineMath math="n"/>을 거쳐 relax 된다</>],
                            ["c(n, n')", "두 노드를 잇는 edge의 비용"],
                            ["f(\\cdot)", <>frontier 우선순위 <InlineMath math="g + h"/>. 부등식은 <InlineMath math="h(n) \le c(n, n') + h(n')"/>에서 나온다</>],
                        ]}/>
                        <p>
                            따라서 <InlineMath math="f"/>는 탐색 경로를 따라 감소하지 않고, 노드는{" "}
                            <InlineMath math="f"/>가 감소하지 않는 순서로 확장된다. 그러므로 노드는 처음
                            확장될 때 이미 최적 <InlineMath math="g"/>를 갖는다. 노드를 다시 열 필요가
                            없고, 단순한 CLOSED 집합이면 충분하다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs A* live in your browser. Drag on the grid to draw or erase
                    walls, drag the two endpoints to move start and goal, and change the weight{" "}
                    <InlineMath math="w"/>. As <InlineMath math="w"/> grows, the searched region (indigo)
                    changes shape. At <InlineMath math="w = 0"/> it spreads evenly in all directions. With
                    a large <InlineMath math="w"/> the search goes into the U-shaped pocket and returns a
                    longer path. On the default map the cost is 29.90 at the optimum and 30.73
                    at <InlineMath math="w = 3"/>.
                </p>}
                ko={<p>
                    아래 sandbox는 브라우저에서 A*를 실시간으로 실행한다. grid를 드래그해 벽을
                    그리거나 지우고, 두 끝점을 끌어 시작과 목표를 옮기고, 가중치{" "}
                    <InlineMath math="w"/>를 바꿀 수 있다. <InlineMath math="w"/>가 커질수록 탐색
                    영역(남색)의 모양이 달라진다. <InlineMath math="w = 0"/>이면 모든 방향으로 고르게
                    퍼진다. <InlineMath math="w"/>가 크면 U자 pocket 안으로 들어갔다가 더 긴 경로를
                    반환한다. 기본 맵에서 최적 비용은 29.90이고, <InlineMath math="w = 3"/>이면
                    30.73이다.
                </p>}
            />
            <AStarSandbox/>
            <T
                en={<p>
                    The player below replays <em>recorded traces</em>. The repository's
                    implementations emit them while running on the benchmark maps. Every algorithm in the
                    repository emits the same JSON event stream (<code>node_expanded</code>,{" "}
                    <code>edge_added</code>, <code>path_found</code>, …), so this one player can replay any
                    of them without knowing the algorithm's internals.
                </p>}
                ko={<p>
                    아래 플레이어는 <em>기록된 trace</em>를 재생한다. 이 저장소의 구현을 벤치마크 맵에서
                    실행해 기록한 것이다. 저장소의 모든 알고리즘은 같은 형식의 JSON 이벤트
                    스트림(<code>node_expanded</code>, <code>edge_added</code>, <code>path_found</code>,
                    …)을 방출한다. 그래서 이 플레이어 하나로, 알고리즘 내부를 모르고도 무엇이든 재생할
                    수 있다.
                </p>}
            />
            <TraceReplay algo="astar" maps={["maze01", "open01"]} label={t(
                "Traces recorded from the repository's A* demo on the benchmark maps",
                "저장소의 A* demo를 벤치마크 맵에서 실행해 기록한 trace",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    Dijkstra and A* share one best-first loop (lazy priority queue, edge relaxation,
                    trace emission) in this repository. A* is a small subclass that turns the heuristic
                    on and reads the weight <InlineMath math="w"/> from its parameters. The code below
                    is the full source.
                </p>}
                ko={<p>
                    이 저장소에서 Dijkstra와 A*는 하나의 best-first 루프(lazy priority queue, edge
                    relaxation, trace 방출)를 공유한다. A*는 heuristic을 켜고 parameter에서 가중치{" "}
                    <InlineMath math="w"/>를 읽어 오는 작은 subclass다. 아래 코드는 전체 소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/global_planning/search/astar.py",
                                code: astarPy,
                                href: `${REPO}/python/navigation/global_planning/search/astar.py`,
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
                                name: "cpp/src/global_planning/search/astar.cpp",
                                code: astarCpp,
                                href: `${REPO}/cpp/src/global_planning/search/astar.cpp`,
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
                    "The shared best-first core and the A* subclass",
                    "공유 best-first 코어와 A* subclass",
                )}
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
                    I. Pohl,{" "}
                    <a href="https://doi.org/10.1016/0004-3702(70)90007-X" target="_blank"
                       rel="noopener noreferrer">
                        <em>Heuristic Search Viewed as Path Finding in a Graph</em>
                    </a>,
                    Artificial Intelligence, 1970.
                </li>
                <li>
                    R. Dechter, J. Pearl,{" "}
                    <a href="https://doi.org/10.1145/3828.3830" target="_blank"
                       rel="noopener noreferrer">
                        <em>Generalized Best-First Search Strategies and the Optimality of A*</em>
                    </a>,
                    Journal of the ACM, 1985.
                </li>
            </ol>
        </>
    )
}

export default Astar
