import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import LpaStarSandbox from "../../../../components/panels/global/lpa_star/LpaStarSandbox";
import lpaPy from "../../../../../../python/navigation/global_planning/search/lpa_star.py?raw";
import lpaCpp from "../../../../../../cpp/src/global_planning/search/lpa_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const LpaStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A* assumes that the map is known and fixed. LPA* (Koenig &amp; Likhachev, 2001,
                    published as <em>Incremental A*</em>; journal version Koenig, Likhachev &amp;
                    Furcy, 2004) keeps the first assumption and drops the second. The planner knows
                    the whole map from round 0, but edge costs can change between planning rounds. A
                    door closes or a corridor opens, and the planner is told about it. Re-running A*
                    after every change repeats a search whose results are mostly still valid. LPA*
                    keeps its g/rhs estimates between rounds and repairs only the vertices that the
                    change affects.
                </p>}
                ko={<p>
                    A*는 지도를 알고 있고 그 지도가 변하지 않는다고 가정한다. LPA*(Koenig &amp;
                    Likhachev 2001 논문 <em>Incremental A*</em>, 저널 버전은 Koenig, Likhachev &amp;
                    Furcy 2004)는 앞의 가정만 유지한다. planner는 round 0부터 지도 전체를 알지만,
                    계획과 계획 사이에 edge 비용이 바뀔 수 있다. 문이 닫히거나 통로가 열리면 그
                    사실이 planner에게 전달된다. 이때마다 A*를 다시 돌리면 대부분 여전히 유효한 탐색
                    결과를 버리게 된다. LPA*는 g/rhs 추정치를 다음 계획까지 남겨 두고, 변경의 영향을
                    받은 vertex만 repair한다.
                </p>}
            />

            <h2>{t("When the Known Map Changes", "알고 있는 지도가 바뀔 때")}</h2>
            <T
                en={<>
                    <p>
                        Consider a facility that has already been mapped. The robot knows every wall
                        from the first round and has nothing to sense. Occupancy changes, and the
                        change is reported from outside: a warehouse aisle closes for maintenance, or
                        a door opens. Re-running A* on the new map gives the right answer. But
                        changing one cell invalidates only the estimates that depended on that cell,
                        and the rest of the previous search can be reused.
                    </p>
                    <p>
                        Changing a cell changes only the costs of the edges incident to it, so at
                        first only the lookahead values of nearby vertices can change. LPA* puts the
                        vertices that became inconsistent in a queue and propagates the change from
                        there. Both endpoints stay fixed, and the search runs forward from the start
                        to the goal. When the robot moves and the start of the path moves with it, D*
                        Lite, covered on the next page, is the variant to use.
                    </p>
                </>}
                ko={<>
                    <p>
                        이미 지도를 만들어 둔 시설을 생각하자. 로봇은 첫 라운드부터 모든 벽을 알고
                        있어 새로 감지할 것이 없다. 바뀌는 것은 occupancy이고, 그 변경은 외부에서
                        전달된다. 정비 때문에 창고 통로가 막히거나 문이 열리는 식이다. 바뀐 지도에서
                        A*를 다시 돌려도 옳은 답이 나온다. 하지만 셀 하나가 바뀌면 그 셀에 의존하던
                        추정치만 무효가 되고, 이전 탐색의 나머지는 다시 쓸 수 있다.
                    </p>
                    <p>
                        셀 하나가 바뀌면 그 셀에 붙은 edge의 비용만 달라진다. 따라서 처음에는 주변
                        vertex의 lookahead만 바뀔 수 있다. LPA*는 그중 inconsistent해진 vertex를 큐에
                        넣고 거기서부터 변경을 전파한다. start와 goal은 고정되어 있고, 탐색은
                        start에서 goal 방향으로 진행한다. 로봇이 이동해 경로의 출발점이 계속 바뀌는
                        경우는 다음 페이지의 D* Lite가 다룬다.
                    </p>
                </>}
            />

            <h2>{t("Forward Search and the g/rhs Pair", "Forward search와 g/rhs")}</h2>
            <T
                en={<p>
                    LPA* searches forward from the fixed start. <InlineMath math="g(s)"/> estimates
                    the cost from the start to <InlineMath math="s"/>, as in A*. LPA* adds a second
                    estimate, <InlineMath math="rhs(s)"/>, computed from the{" "}
                    <InlineMath math="g"/> values of the predecessors of <InlineMath math="s"/>:
                </p>}
                ko={<p>
                    LPA*는 고정된 start에서 forward로 탐색한다. <InlineMath math="g(s)"/>는 A*에서처럼
                    start에서 <InlineMath math="s"/>까지 비용의 추정치다. LPA*는 여기에{" "}
                    <InlineMath math="s"/>의 predecessor들이 가진 <InlineMath math="g"/>로 계산하는
                    두 번째 추정치 <InlineMath math="rhs(s)"/>를 더한다.
                </p>}
            />
            <BlockMath math="rhs(s) \;=\; \min_{p \in pred(s)}\bigl(c(p, s) + g(p)\bigr), \qquad rhs(\text{start}) = 0"/>
            <Terms items={[
                ["g(s)", <T
                    en={<>estimated cost from the start to <InlineMath math="s"/>, set when <InlineMath math="s"/> was last expanded</>}
                    ko={<>start에서 <InlineMath math="s"/>까지 비용의 추정치. <InlineMath math="s"/>를 마지막으로 확장할 때 정해진 값이다</>}
                />],
                ["rhs(s)", <T
                    en={<><strong>new term</strong>: one-step lookahead, the best cost through any predecessor. It is recomputed as soon as an edge into <InlineMath math="s"/> or a predecessor's <InlineMath math="g"/> changes</>}
                    ko={<><strong>새로 추가된 항</strong>: one-step lookahead. predecessor를 거치는 비용 중 최솟값이다. <InlineMath math="s"/>로 들어오는 edge나 predecessor의 <InlineMath math="g"/>가 바뀌면 바로 다시 계산한다</>}
                />],
                ["pred(s)", <T
                    en={<>predecessors of <InlineMath math="s"/>. On the undirected grid these are its passable neighbors, the same set as its successors</>}
                    ko={<><InlineMath math="s"/>의 predecessor. grid는 무향이므로 통과 가능한 이웃이며 successor와 같은 집합이다</>}
                />],
                ["c(p, s)", <T
                    en={<>cost of the edge from <InlineMath math="p"/> to <InlineMath math="s"/> (∞ if either cell is blocked)</>}
                    ko={<><InlineMath math="p"/>에서 <InlineMath math="s"/>로 가는 edge의 비용 (어느 한쪽 셀이 막히면 ∞)</>}
                />],
            ]}/>
            <T
                en={<>
                    <p>
                        A vertex is <em>consistent</em> when <InlineMath math="g(s) = rhs(s)"/>. When a
                        cell changes, the <InlineMath math="rhs"/> of each affected vertex is
                        recomputed. The vertices whose <InlineMath math="rhs"/> no longer matches{" "}
                        <InlineMath math="g"/> become inconsistent, and only inconsistent vertices are
                        queued for repair.
                    </p>
                    <p>
                        The heuristic is measured to the fixed goal, so keys computed in different
                        rounds can be compared directly. D* Lite searches backward from the goal and
                        measures its heuristic to the robot, which moves. That is why it needs the key
                        offset <InlineMath math="k_m"/>, and LPA* does not.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="g(s) = rhs(s)"/>인 vertex를 <em>consistent</em>하다고 한다.
                        셀이 바뀌면 영향받는 vertex의 <InlineMath math="rhs"/>를 다시 계산한다. 그
                        결과 <InlineMath math="g"/>와 값이 달라진 vertex는 inconsistent해지고, repair
                        큐에는 inconsistent한 vertex만 들어간다.
                    </p>
                    <p>
                        heuristic은 고정된 goal까지의 거리로 계산한다. 그래서 서로 다른 라운드에서
                        계산한 key도 그대로 비교할 수 있다. D* Lite는 goal에서 backward로 탐색하고
                        heuristic을 움직이는 로봇까지의 거리로 계산한다. 그래서 key offset{" "}
                        <InlineMath math="k_m"/>이 필요하지만 LPA*에는 필요 없다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Optimal in every round</strong>: when a repair ends,{" "}
                        <InlineMath math="g(\text{goal})"/> equals the shortest distance on the current
                        map, the same cost a fresh A* search would return.</li>
                    <li><strong>Incremental</strong>: the repair work depends on how many estimates the
                        change affects. Each repair expands a vertex at most twice (Koenig, Likhachev
                        &amp; Furcy, 2004). When a change affects most of the search, LPA* can expand
                        more vertices than A* run from scratch.</li>
                    <li><strong>Known map</strong>: cost changes are reported to the planner, so each
                        round's path is optimal on the actual map. In D* Lite's usual setting the robot
                        senses obstacles as it moves, and a path is optimal only with respect to what
                        has been discovered so far.</li>
                    <li><strong>Memory</strong>: <InlineMath math="O(V)"/> for <InlineMath math="g"/>{" "}
                        and <InlineMath math="rhs"/>. The queue holds only inconsistent vertices.</li>
                </ul>}
                ko={<ul>
                    <li><strong>매 라운드 최적</strong>: repair가 끝나면{" "}
                        <InlineMath math="g(\text{goal})"/>은 현재 지도에서의 최단 거리와 같다. A*를
                        처음부터 다시 돌려 얻는 비용과 같은 값이다.</li>
                    <li><strong>Incremental</strong>: repair에 드는 계산량은 변경이 영향을 준 추정치의
                        수에 달려 있다. repair 한 번에 각 vertex는 최대 두 번 확장된다(Koenig, Likhachev
                        &amp; Furcy 2004). 변경이 탐색 대부분에 영향을 주면 A*를 처음부터 돌릴 때보다
                        더 많이 확장할 수도 있다.</li>
                    <li><strong>알려진 지도</strong>: 비용 변경이 planner에게 전달되므로 매 라운드의
                        경로는 실제 지도에서 최적이다. D* Lite가 주로 쓰이는 상황에서는 로봇이
                        이동하며 장애물을 감지하고, 경로는 그때까지 발견한 정보에 대해서만
                        최적이다.</li>
                    <li><strong>메모리</strong>: <InlineMath math="g"/>와 <InlineMath math="rhs"/>에{" "}
                        <InlineMath math="O(V)"/>가 든다. 큐에는 inconsistent한 vertex만 들어간다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state consists of <InlineMath math="g"/> and <InlineMath math="rhs"/>, a
                    priority queue <InlineMath math="U"/> of inconsistent vertices, and the fixed
                    endpoints. The algorithm has three routines. One computes the key that orders the
                    queue, one updates a vertex and its place in the queue, and one expands vertices
                    until the goal is settled. The main loop waits for cost changes, updates the
                    affected vertices and repairs the search:
                </p>}
                ko={<p>
                    상태는 <InlineMath math="g"/>와 <InlineMath math="rhs"/>, inconsistent한 vertex를
                    담는 우선순위 큐 <InlineMath math="U"/>, 고정된 start와 goal로 이루어진다. 루틴은
                    세 개다. 하나는 큐의 순서를 정하는 key를 계산하고, 하나는 vertex와 큐를 갱신하며,
                    하나는 goal의 값이 확정될 때까지 vertex를 확장한다. 메인 루프는 비용 변경을
                    기다렸다가 영향받는 vertex를 갱신하고 탐색을 repair한다.
                </p>}
            />
            <Pseudocode code={`key(s) = [min(g[s], rhs[s]) + h(s, goal),  min(g[s], rhs[s])]      # 1

update_vertex(u):                                                   # 2
    if u ≠ start:  rhs[u] ← min over predecessors p of (c(p, u) + g[p])
    remove u from U
    if g[u] ≠ rhs[u]:  insert u into U with key(u)

compute_shortest_path():                                            # 3
    while top_key(U) < key(goal)  or  rhs[goal] ≠ g[goal]:
        u ← pop_min(U)
        if g[u] > rhs[u]:  g[u] ← rhs[u];  update_vertex(each successor of u)
        else:              g[u] ← ∞;       update_vertex(u and each successor)

main:                                                               # 4
    seed the model from the known map;  rhs[start] ← 0;  insert start
    compute_shortest_path()
    forever, on each reported change of cell u:                     # 5
        freed:   update_vertex(u)
        blocked: remove u from U
        update_vertex(each passable neighbor of u);  compute_shortest_path()`}/>
            <T
                en={<ol>
                    <li>The first component plays the role of A*'s <InlineMath math="f"/>: the
                        estimated total cost through <InlineMath math="s"/>, with the heuristic
                        measured to the goal. Ties are broken by the second component. Keys are
                        compared lexicographically.</li>
                    <li>Recompute the one-step lookahead over the passable predecessors. If it differs
                        from <InlineMath math="g"/>, the vertex goes into the queue. If they are equal,
                        it stays out.</li>
                    <li>Expand in key order until the goal is consistent and no key in the queue is
                        smaller than <InlineMath math="\text{key}(\text{goal})"/>. An over-consistent
                        vertex (<InlineMath math="g > rhs"/>) takes the lower value. An
                        under-consistent one (<InlineMath math="g < rhs"/>) is first reset to{" "}
                        <InlineMath math="\infty"/>, so that vertices relying on the old value are
                        re-evaluated.</li>
                    <li>Initialization happens once. Every <InlineMath math="g"/> starts at{" "}
                        <InlineMath math="\infty"/>, the start's <InlineMath math="rhs"/> is 0, and the
                        model is filled in from the known map. Later rounds start from the values left
                        by the previous one.</li>
                    <li>A reported change is applied to the model first. A freed cell is updated along
                        with its passable neighbors, because their predecessor sets changed. A newly
                        blocked cell is removed from the queue and only its neighbors are updated. Its
                        old values remain stored but are not read while it is blocked, because{" "}
                        <InlineMath math="rhs"/> is computed over passable predecessors only.</li>
                </ol>}
                ko={<ol>
                    <li>첫 성분은 A*의 <InlineMath math="f"/>에 해당한다. <InlineMath math="s"/>를
                        지나는 경로의 총 비용 추정치이고, heuristic은 goal까지의 거리로 계산한다. 첫
                        성분이 같으면 둘째 성분으로 순서를 정한다. 즉 key는 lexicographic order로 비교한다.</li>
                    <li>통과 가능한 predecessor에 대해 one-step lookahead를 다시 계산한다.{" "}
                        <InlineMath math="g"/>와 다르면 큐에 넣고, 같으면 큐에서 뺀다.</li>
                    <li>goal이 consistent하고 큐에 <InlineMath math="\text{key}(\text{goal})"/>보다
                        작은 key가 없을 때까지 key 순서로 확장한다. over-consistent(
                        <InlineMath math="g > rhs"/>)한 vertex는 더 작은 값을 받아들인다.
                        under-consistent(<InlineMath math="g < rhs"/>)한 vertex는 먼저{" "}
                        <InlineMath math="\infty"/>로 되돌려, 옛 값에 의존하던 vertex들을 다시 계산하게
                        한다.</li>
                    <li>초기화는 한 번만 한다. 모든 <InlineMath math="g"/>는{" "}
                        <InlineMath math="\infty"/>, start의 <InlineMath math="rhs"/>는 0으로 두고
                        알려진 지도로 모델을 채운다. 이후 라운드는 직전 라운드가 남긴 값에서
                        시작한다.</li>
                    <li>전달받은 변경은 먼저 모델에 반영한다. 셀이 열리면 그 셀과 통과 가능한 이웃을
                        갱신한다. 이들의 predecessor 집합이 바뀌었기 때문이다. 셀이 막히면 그 셀을
                        큐에서 빼고 이웃만 갱신한다. 막힌 셀의 옛 값은 남아 있지만,{" "}
                        <InlineMath math="rhs"/>는 통과 가능한 predecessor로만 계산하므로 막혀 있는
                        동안에는 읽히지 않는다.</li>
                </ol>}
            />
            <T
                en={<p>
                    The implementation below also checks whether a popped key is out of date. That check
                    comes from D* Lite and never fires in LPA*. The goal is fixed, and a vertex gets a
                    new key whenever its <InlineMath math="g"/> or <InlineMath math="rhs"/> changes.
                </p>}
                ko={<p>
                    아래 구현에는 꺼낸 key가 낡았는지 확인하는 분기가 하나 더 있다. D* Lite에서 온
                    검사이고 LPA*에서는 실행되지 않는다. goal이 고정되어 있고,{" "}
                    <InlineMath math="g"/>나 <InlineMath math="rhs"/>가 바뀔 때마다 key도 새로 계산하기
                    때문이다.
                </p>}
            />

            <h2>{t("Why the Repaired g Is Optimal", "repair된 g가 최적인 이유")}</h2>
            <Proof title={t("Invariant (queue = inconsistent set)", "불변식 (큐 = inconsistent 집합)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> All edge costs are positive and the heuristic is
                            consistent. Whenever <InlineMath math="g"/> or <InlineMath math="rhs"/> of a
                            passable vertex changes, the queue is updated so that
                        </p>
                        <BlockMath math="u \in U \;\Longleftrightarrow\; g(u) \ne rhs(u)"/>
                        <Terms items={[
                            ["U", "priority queue"],
                            ["g(u),\\ rhs(u)", <>estimated cost from the start and its one-step lookahead. <InlineMath math="u"/> is consistent when they are equal</>],
                        ]}/>
                        <p>
                            At termination the goal is consistent and no key in <InlineMath math="U"/> is
                            smaller than <InlineMath math="\text{key}(\text{goal}) = (g(\text{goal}), g(\text{goal}))"/>.
                            Let <InlineMath math="d^{*}"/> be the true shortest distance from the start
                            to the goal.
                        </p>
                        <p>
                            <strong>Step 1: <InlineMath math="g(\text{goal}) \le d^{*}"/>.</strong>{" "}
                            Suppose <InlineMath math="g(\text{goal}) > d^{*}"/> and take a shortest path{" "}
                            <InlineMath math="P = v_0, \dots, v_k"/> with{" "}
                            <InlineMath math="v_0 = \text{start}"/> and{" "}
                            <InlineMath math="v_k = \text{goal}"/>. Let <InlineMath math="v_i"/> be the
                            first vertex on it with <InlineMath math="g(v_i) > d(v_i)"/>. It exists
                            because the goal satisfies the inequality. If <InlineMath math="i = 0"/>,{" "}
                            <InlineMath math="rhs(v_0) = 0 = d(v_0)"/>. Otherwise{" "}
                            <InlineMath math="g(v_{i-1}) \le d(v_{i-1})"/>, and so
                        </p>
                        <BlockMath math="rhs(v_i) \;\le\; c(v_{i-1}, v_i) + g(v_{i-1}) \;\le\; c(v_{i-1}, v_i) + d(v_{i-1}) \;=\; d(v_i) \;<\; g(v_i)"/>
                        <Terms items={[
                            ["d(v)", <>true shortest distance from the start to <InlineMath math="v"/>, with <InlineMath math="d(\text{goal}) = d^{*}"/></>],
                            ["c(v_{i-1}, v_i)", <>cost of the edge between consecutive vertices of <InlineMath math="P"/></>],
                        ]}/>
                        <p>
                            In both cases <InlineMath math="v_i"/> is inconsistent, so it is in{" "}
                            <InlineMath math="U"/>. The first component of its key satisfies
                        </p>
                        <BlockMath math="\min\bigl(g(v_i), rhs(v_i)\bigr) + h(v_i, \text{goal}) \;\le\; d(v_i) + h(v_i, \text{goal}) \;\le\; d^{*} \;<\; g(\text{goal})"/>
                        <Terms items={[
                            ["h(v_i, \\text{goal})", <>octile heuristic. It never exceeds the remaining distance from <InlineMath math="v_i"/> to the goal along <InlineMath math="P"/></>],
                        ]}/>
                        <p>
                            This key is smaller than <InlineMath math="\text{key}(\text{goal})"/>, which
                            contradicts termination.
                        </p>
                        <p>
                            <strong>Step 2: <InlineMath math="g(\text{goal}) \ge d^{*}"/>.</strong>{" "}
                            If <InlineMath math="g(\text{goal}) = \infty"/> there is nothing to show.
                            Otherwise walk back from the goal. At a consistent vertex{" "}
                            <InlineMath math="u \ne \text{start}"/>, choose the predecessor{" "}
                            <InlineMath math="p"/> that attains <InlineMath math="rhs(u)"/>:
                        </p>
                        <BlockMath math="\begin{gathered} g(p) = g(u) - c(p, u) < g(u) \\ g(p) + h(p, \text{goal}) \;\le\; g(u) + h(u, \text{goal}) \;\le\; g(\text{goal}) \end{gathered}"/>
                        <Terms items={[
                            ["p", <>predecessor of <InlineMath math="u"/> with <InlineMath math="c(p, u) + g(p) = rhs(u) = g(u)"/></>],
                            ["h(\\cdot, \\text{goal})", <>consistent heuristic, so <InlineMath math="h(p, \text{goal}) \le c(p, u) + h(u, \text{goal})"/></>],
                        ]}/>
                        <p>
                            If <InlineMath math="p"/> were inconsistent, it would be in{" "}
                            <InlineMath math="U"/> with a key smaller than{" "}
                            <InlineMath math="\text{key}(\text{goal})"/>: the first component is at most{" "}
                            <InlineMath math="g(\text{goal})"/> and the second is below it. So{" "}
                            <InlineMath math="p"/> is consistent and the walk continues. Since{" "}
                            <InlineMath math="g"/> decreases at every step, no vertex repeats and the walk
                            ends at the start, where <InlineMath math="g = rhs = 0"/>. Adding up the edge
                            costs gives a path of cost <InlineMath math="g(\text{goal})"/>, which cannot be
                            shorter than <InlineMath math="d^{*}"/>. Hence{" "}
                            <InlineMath math="g(\text{goal}) = d^{*}"/>, and the same walk extracts the
                            shortest path. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 모든 edge 비용은 양수이고 heuristic은 consistent하다.
                            통과 가능한 vertex의 <InlineMath math="g"/>나 <InlineMath math="rhs"/>가 바뀔
                            때마다 큐를 갱신해 다음 관계를 유지한다.
                        </p>
                        <BlockMath math="u \in U \;\Longleftrightarrow\; g(u) \ne rhs(u)"/>
                        <Terms items={[
                            ["U", "우선순위 큐"],
                            ["g(u),\\ rhs(u)", <>start부터의 비용 추정치와 그 one-step lookahead. 두 값이 같으면 <InlineMath math="u"/>는 consistent하다</>],
                        ]}/>
                        <p>
                            종료 시점에 goal은 consistent하고, <InlineMath math="U"/>에는{" "}
                            <InlineMath math="\text{key}(\text{goal}) = (g(\text{goal}), g(\text{goal}))"/>보다
                            작은 key가 없다. start에서 goal까지의 실제 최단 거리를{" "}
                            <InlineMath math="d^{*}"/>라 하자.
                        </p>
                        <p>
                            <strong>1단계: <InlineMath math="g(\text{goal}) \le d^{*}"/>.</strong>{" "}
                            <InlineMath math="g(\text{goal}) > d^{*}"/>라고 가정하고 최단 경로{" "}
                            <InlineMath math="P = v_0, \dots, v_k"/>를 하나 잡는다(
                            <InlineMath math="v_0 = \text{start}"/>,{" "}
                            <InlineMath math="v_k = \text{goal}"/>). 이 경로에서{" "}
                            <InlineMath math="g(v_i) > d(v_i)"/>인 첫 vertex를 <InlineMath math="v_i"/>라
                            하자. goal이 이 부등식을 만족하므로 그런 vertex는 반드시 있다.{" "}
                            <InlineMath math="i = 0"/>이면 <InlineMath math="rhs(v_0) = 0 = d(v_0)"/>이다.
                            그렇지 않으면 <InlineMath math="g(v_{i-1}) \le d(v_{i-1})"/>이므로 다음이
                            성립한다.
                        </p>
                        <BlockMath math="rhs(v_i) \;\le\; c(v_{i-1}, v_i) + g(v_{i-1}) \;\le\; c(v_{i-1}, v_i) + d(v_{i-1}) \;=\; d(v_i) \;<\; g(v_i)"/>
                        <Terms items={[
                            ["d(v)", <>start에서 <InlineMath math="v"/>까지의 실제 최단 거리. <InlineMath math="d(\text{goal}) = d^{*}"/>이다</>],
                            ["c(v_{i-1}, v_i)", <><InlineMath math="P"/>에서 이웃한 두 vertex 사이 edge의 비용</>],
                        ]}/>
                        <p>
                            두 경우 모두 <InlineMath math="v_i"/>는 inconsistent하므로{" "}
                            <InlineMath math="U"/>에 들어 있다. 그 key의 첫 성분은 다음을 만족한다.
                        </p>
                        <BlockMath math="\min\bigl(g(v_i), rhs(v_i)\bigr) + h(v_i, \text{goal}) \;\le\; d(v_i) + h(v_i, \text{goal}) \;\le\; d^{*} \;<\; g(\text{goal})"/>
                        <Terms items={[
                            ["h(v_i, \\text{goal})", <>octile heuristic. <InlineMath math="P"/>를 따라 <InlineMath math="v_i"/>에서 goal까지 남은 거리보다 크지 않다</>],
                        ]}/>
                        <p>
                            이 key는 <InlineMath math="\text{key}(\text{goal})"/>보다 작으므로 종료 조건에
                            모순이다.
                        </p>
                        <p>
                            <strong>2단계: <InlineMath math="g(\text{goal}) \ge d^{*}"/>.</strong>{" "}
                            <InlineMath math="g(\text{goal}) = \infty"/>이면 자명하다. 그렇지 않으면
                            goal에서 거꾸로 거슬러 간다. consistent한 vertex{" "}
                            <InlineMath math="u \ne \text{start}"/>에서 <InlineMath math="rhs(u)"/>의
                            최솟값을 주는 predecessor <InlineMath math="p"/>를 고르면 다음이 성립한다.
                        </p>
                        <BlockMath math="\begin{gathered} g(p) = g(u) - c(p, u) < g(u) \\ g(p) + h(p, \text{goal}) \;\le\; g(u) + h(u, \text{goal}) \;\le\; g(\text{goal}) \end{gathered}"/>
                        <Terms items={[
                            ["p", <><InlineMath math="c(p, u) + g(p) = rhs(u) = g(u)"/>를 만족하는 <InlineMath math="u"/>의 predecessor</>],
                            ["h(\\cdot, \\text{goal})", <>consistent한 heuristic. 따라서 <InlineMath math="h(p, \text{goal}) \le c(p, u) + h(u, \text{goal})"/>이다</>],
                        ]}/>
                        <p>
                            <InlineMath math="p"/>가 inconsistent하다면{" "}
                            <InlineMath math="\text{key}(\text{goal})"/>보다 작은 key로{" "}
                            <InlineMath math="U"/>에 들어 있어야 한다. 첫 성분은{" "}
                            <InlineMath math="g(\text{goal})"/> 이하이고 둘째 성분은 그보다 작기 때문이다.
                            이는 종료 조건에 모순이므로 <InlineMath math="p"/>는 consistent하고, 같은
                            과정을 계속할 수 있다. <InlineMath math="g"/>가 매번 줄어들어 같은 vertex를
                            다시 지나지 않으므로, <InlineMath math="g = rhs = 0"/>인 start에서 끝난다.
                            지나온 edge 비용을 더하면 비용이 <InlineMath math="g(\text{goal})"/>인 경로가
                            되고, 이 값은 <InlineMath math="d^{*}"/>보다 작을 수 없다. 따라서{" "}
                            <InlineMath math="g(\text{goal}) = d^{*}"/>이고, 같은 방법으로 최단 경로를
                            추출할 수 있다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox map is fully known from round 0. Click a cell to report a change in its
                    occupancy. The change appears at that point in the replay, followed by the repair.
                    The first search expands 13 vertices, the same as A*. Blocking a cell far from the
                    path costs no expansions, while A* run again expands 13. Blocking the cell
                    where the path crosses the lower gate costs 17 against 14 for A*, and freeing it again costs 6
                    against 13. The counter shows the totals over all rounds. In the trace below, the
                    whole lower gate is blocked at once and most of the search has to be redone, so the
                    repair costs slightly more than A* (114 against 109).
                </p>}
                ko={<p>
                    sandbox의 지도는 round 0부터 전부 알려져 있다. 셀을 클릭하면 occupancy가 바뀌었다는
                    사실이 planner에게 전달된다. 재생에서는 그 시점에 변경이 나타나고 이어서 repair가
                    진행된다. 첫 탐색은 A*와 똑같이 vertex 13개를 확장한다. 경로에서 먼 셀을 막으면
                    LPA*는 하나도 확장하지 않지만, A*를 다시 돌리면 13개를 확장한다. 아래쪽 통로에서
                    경로가 지나는 셀을 막으면 LPA*는 17개, A*는 14개를 확장하고, 그 셀을 다시 열면
                    6개와 13개다. 카운터는 모든 라운드의 합계를 보여 준다. 그 아래 trace에서는 아래쪽
                    통로 전체가 한꺼번에 막혀 탐색을 대부분 다시 해야 하고, repair 비용이 A*보다 조금
                    크다(114개 대 109개).
                </p>}
            />
            <LpaStarSandbox/>
            <TraceReplay algo="lpa_star" maps={["lpa_replan01"]} label={t(
                "Recorded trace of the LPA* demo. Round 0 passes through the lower gate, revision 1 blocks that gate and the path moves to the upper one, and revision 2 reopens one cell and restores the straight path",
                "LPA* demo의 실제 trace. round 0에서는 아래쪽 통로로 지나간다. revision 1이 그 통로를 막으면 경로가 위쪽 통로로 옮겨 가고, revision 2가 셀 하나를 다시 열면 직선 경로로 돌아온다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    LPA* does not use the best-first core shared by Dijkstra and A*, because its search
                    state has to survive between plan() calls. The model is filled in from the map once,
                    and later cost changes arrive through apply_revision(). The Python and C++ versions
                    expand the same vertices in the same order.
                </p>}
                ko={<p>
                    LPA*는 Dijkstra와 A*가 공유하는 best-first 코어를 쓰지 않는다. 탐색 상태가 plan()
                    호출 사이에 남아 있어야 하기 때문이다. 모델은 처음에 한 번 지도로 채우고, 이후의
                    비용 변경은 apply_revision()으로 전달한다. Python과 C++ 구현은 같은 vertex를 같은
                    순서로 확장한다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/lpa_star.py",
                            code: lpaPy,
                            href: `${REPO}/python/navigation/global_planning/search/lpa_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/lpa_star.cpp",
                            code: lpaCpp,
                            href: `${REPO}/cpp/src/global_planning/search/lpa_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete LPA* implementation",
                    "LPA* 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    S. Koenig, M. Likhachev,{" "}
                    <a href="https://proceedings.neurips.cc/paper/2001/hash/a591024321c5e2bdbd23ed35f0574dde-Abstract.html"
                       target="_blank" rel="noopener noreferrer">
                        <em>Incremental A*</em>
                    </a>,
                    Advances in Neural Information Processing Systems (NIPS), 2001.
                </li>
                <li>
                    S. Koenig, M. Likhachev, D. Furcy,{" "}
                    <a href="https://doi.org/10.1016/j.artint.2003.12.001" target="_blank"
                       rel="noopener noreferrer">
                        <em>Lifelong Planning A*</em>
                    </a>,
                    Artificial Intelligence, 2004.
                </li>
            </ol>
        </>
    )
}

export default LpaStar
