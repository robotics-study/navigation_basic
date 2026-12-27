import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import EitStarSandbox from "../../../../components/panels/global/eit_star/EitStarSandbox";
import eitStarPy from "../../../../../../python/navigation/global_planning/sampling/eit_star.py?raw";
import eitStarCpp from "../../../../../../cpp/src/global_planning/sampling/eit_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const EitStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    AIT* guides a forward search with a reverse cost-to-go heuristic that follows
                    detours around obstacles. In high-dimensional spaces, or where validation is
                    expensive, most of the runtime goes to collision checking rather than graph
                    search. EIT* (Strub &amp; Gammell, 2022) keeps a cost heuristic of this kind and
                    also estimates the remaining <strong>validation effort</strong>, roughly the
                    number of collision checks the rest of the path will need. The original
                    algorithm uses the effort estimate to find a first solution quickly and then
                    relies on the cost estimates to improve it. The version in this repository
                    orders candidates by cost first and uses effort only to break ties.
                </p>}
                ko={<p>
                    AIT*는 장애물을 우회하는 reverse cost-to-go heuristic으로 forward search를 이끈다. 그런데
                    차원이 높거나 검증이 비싼 공간에서는 그래프 탐색보다 collision checking에 대부분의 시간이
                    든다. EIT*(Strub &amp; Gammell, 2022)는 이런 비용 heuristic에 더해 남은{" "}
                    <strong>검증 effort</strong>, 곧 나머지 경로에 필요한 collision checking 횟수도 추정한다. 원
                    알고리즘은 effort 추정으로 첫 해를 빨리 찾고, 그 뒤에는 비용 추정으로 해를 개선한다.
                    이 저장소의 구현은 후보를 비용 순으로 정렬하고 effort는 비용이 같을 때만 비교한다.
                </p>}
            />

            <h2>{t("The Effort Heuristic", "effort heuristic")}</h2>
            <T
                en={<>
                    <p>
                        The AIT* implementation runs one reverse search over the sample graph, a
                        Dijkstra from the goal with Euclidean distance as the edge weight. It gives a
                        cost-to-go <InlineMath math="\hat h(x)"/> that already accounts for known
                        obstacles. EIT* keeps that search and runs a second one over the same graph
                        with <strong>effort</strong> as the edge weight. Effort is the number of
                        fixed-step sub-segments a discrete collision checker would test along the
                        edge. The result is an effort-to-go <InlineMath math="\hat e(x)"/>, measured
                        in collision checks instead of metres.
                    </p>
                    <BlockMath math="e(u, v) \;=\; \max\!\left(1,\; \operatorname{round}\!\left(\frac{\lVert u - v \rVert}{\eta}\right)\right)"/>
                    <Terms items={[
                        ["e(u, v)", <><strong>the new term</strong>: the <strong>effort</strong> of an edge, the number of <InlineMath math="\eta"/>-sized sub-segments a discrete validator checks along <InlineMath math="(u, v)"/></>],
                        ["\\lVert u - v \\rVert", <>Euclidean length of the edge between samples <InlineMath math="u"/> and <InlineMath math="v"/></>],
                        ["\\eta", <><strong>the new term</strong>: <code>step_size</code>, the discretization interval of the collision checker (metres per sub-segment)</>],
                        ["\\operatorname{round}(\\cdot)", <>nearest integer. The <InlineMath math="\max(1, \cdot)"/> makes every edge cost at least one check</>],
                    ]}/>
                    <p>
                        Effort needs no extra information from the map, only the distance function the
                        planner already uses. It is roughly proportional to length, but not identical
                        to it. Every edge costs at least one check even when it is very short, so a
                        route made of many short hops has a higher effort than its length suggests.
                        The minimum-effort route can therefore differ from the shortest one and tends
                        to use fewer, longer edges.
                    </p>
                    <p>
                        The forward search combines both heuristics in a lexicographic key. Cost comes
                        first, so EIT* returns the same cost as AIT* on the same samples. Effort comes
                        second and breaks ties in favor of the candidate that is cheaper to
                        collision-check.
                    </p>
                    <BlockMath math="k(v) \;=\; \big(\; g(v) + \hat h(v),\;\; \varepsilon(v) + \hat e(v) \;\big)"/>
                    <Terms items={[
                        ["k(v)", <>the priority key of vertex <InlineMath math="v"/> in the forward queue. Keys compare <strong>lexicographically</strong>: cost first, and effort only when the costs are equal</>],
                        ["g(v)", <>cost-to-come: the cost of the current forward-tree path from the start to <InlineMath math="v"/></>],
                        ["\\hat h(v)", <>reverse cost-to-go at <InlineMath math="v"/> from the distance Dijkstra, the same estimate AIT* uses</>],
                        ["\\varepsilon(v)", <><strong>the new term</strong>: the accumulated effort, i.e. the number of collision-check segments of the forward-tree path to <InlineMath math="v"/></>],
                        ["\\hat e(v)", <><strong>the new term</strong>: reverse effort-to-go at <InlineMath math="v"/> from the effort Dijkstra, the estimated number of checks left to the goal</>],
                    ]}/>
                    <p>
                        This is a simplified EIT*. In the paper the effort estimate matters most
                        before the first solution, when the forward search picks the edge with the
                        least remaining effort. Its reverse search also computes cost and effort in a
                        single search, performs sparse collision checks, and is repaired when an
                        invalid edge is found. Here each batch recomputes two independent Dijkstra
                        passes from scratch, and effort is only a tie-break. Exact ties between
                        real-valued costs are rare on continuous samples, so effort seldom changes
                        the returned path. The page shows how the effort estimate is computed, but
                        not the savings in validation time reported in the paper.
                    </p>
                </>}
                ko={<>
                    <p>
                        AIT* 구현은 sample 그래프 위에서 reverse search를 한 번 돌린다. edge 가중치를 유클리드
                        거리로 두고 goal에서 시작하는 Dijkstra이며, 알려진 장애물이 반영된 cost-to-go{" "}
                        <InlineMath math="\hat h(x)"/>를 준다. EIT*는 이 탐색을 유지하면서 같은 그래프
                        위에서 탐색을 하나 더 돌린다. 이번에는 edge 가중치가 <strong>effort</strong>다.
                        effort는 collision checker가 edge를 고정 간격으로 나눠 검사할 때의 sub-segment 수다. 그
                        결과인 effort-to-go <InlineMath math="\hat e(x)"/>는 미터가 아니라 collision checking 횟수로
                        잰 값이다.
                    </p>
                    <BlockMath math="e(u, v) \;=\; \max\!\left(1,\; \operatorname{round}\!\left(\frac{\lVert u - v \rVert}{\eta}\right)\right)"/>
                    <Terms items={[
                        ["e(u, v)", <><strong>새로 추가된 항</strong>. edge의 <strong>effort</strong>. edge <InlineMath math="(u, v)"/>를 따라 검사하는 <InlineMath math="\eta"/> 크기 sub-segment의 수다</>],
                        ["\\lVert u - v \\rVert", <>sample <InlineMath math="u"/>와 <InlineMath math="v"/> 사이 edge의 유클리드 길이</>],
                        ["\\eta", <><strong>새로 추가된 항</strong>. <code>step_size</code>, collision checker의 이산화 간격(sub-segment 하나의 길이, 미터)</>],
                        ["\\operatorname{round}(\\cdot)", <>가장 가까운 정수. <InlineMath math="\max(1, \cdot)"/>이 있어 모든 edge는 검사를 한 번 이상 한 것으로 센다</>],
                    ]}/>
                    <p>
                        effort를 구하는 데 맵의 정보가 더 필요하지는 않다. planner가 이미 쓰는 거리 함수만
                        있으면 된다. effort는 대체로 길이에 비례하지만 길이와 같지는 않다. 아무리 짧은
                        edge도 검사가 한 번은 들기 때문에, 짧은 edge가 많은 경로는 길이에 비해 effort가
                        크다. 그래서 effort가 가장 작은 경로는 최단 경로와 다를 수 있고, 긴 edge를 적게 쓰는
                        쪽이 된다.
                    </p>
                    <p>
                        forward search는 두 heuristic을 lexicographic key로 묶어 쓴다. 비용을 먼저 비교하므로 같은
                        sample에서는 AIT*와 같은 비용을 반환한다. 비용이 같으면 effort를 비교해 collision checking이 적게
                        드는 후보를 고른다.
                    </p>
                    <BlockMath math="k(v) \;=\; \big(\; g(v) + \hat h(v),\;\; \varepsilon(v) + \hat e(v) \;\big)"/>
                    <Terms items={[
                        ["k(v)", <>forward 큐에서 vertex <InlineMath math="v"/>의 우선순위 key. <strong>lexicographic order</strong>로 비교한다. 비용이 먼저이고, effort는 비용이 같을 때만 본다</>],
                        ["g(v)", <>cost-to-come. 시작점에서 <InlineMath math="v"/>까지 현재 forward 트리 경로의 비용</>],
                        ["\\hat h(v)", <><InlineMath math="v"/>에서의 reverse cost-to-go. 거리 Dijkstra로 구하며 AIT*가 쓰는 추정과 같다</>],
                        ["\\varepsilon(v)", <><strong>새로 추가된 항</strong>. 누적 effort. 시작점에서 <InlineMath math="v"/>까지 forward 트리 경로의 누적 collision checking segment 수</>],
                        ["\\hat e(v)", <><strong>새로 추가된 항</strong>. <InlineMath math="v"/>에서의 reverse effort-to-go. effort Dijkstra로 구한, goal까지 남은 검사 횟수의 추정치</>],
                    ]}/>
                    <p>
                        이 구현은 EIT*를 단순화한 것이다. 논문에서 effort 추정은 첫 해를 찾기 전에 가장 크게
                        작용한다. 이때 forward search는 남은 effort가 가장 작은 edge를 고른다. 또 reverse search
                        한 번으로 비용과 effort를 함께 계산하고, 성긴 collision checking을 하며, 무효 edge가 발견되면
                        탐색 결과를 고친다. 여기서는 batch마다 독립적인 Dijkstra 두 번을 처음부터 다시 돌리고,
                        effort는 비용이 같을 때만 비교한다. 연속 공간의 sample에서는 실수 비용이 똑같은 경우가
                        드물어 effort가 반환 경로를 바꾸는 일은 거의 없다. 그래서 이 페이지는 effort를 추정하는
                        방법까지만 보여 주고, 논문이 보고한 검증 시간 절감은 재현하지 않는다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Almost-surely asymptotically optimal</strong>: the cost part of
                        the key uses the admissible <InlineMath math="\hat h"/>, so each batch finds
                        the graph optimum. That cost converges to the true optimum as{" "}
                        <InlineMath math="n \to \infty"/> when the RGG radius{" "}
                        <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/> is above the threshold,
                        as for AIT* and BIT*.</li>
                    <li><strong>Effort as a tie-break</strong>: among candidates of equal cost the
                        forward search prefers the one that is cheaper to validate, using the
                        effort-to-go from the second reverse search.</li>
                    <li><strong>Both heuristics account for obstacles</strong>: both reverse searches
                        follow the graph's connectivity, so where an obstacle blocks the direct line,{" "}
                        <InlineMath math="\hat h"/> and <InlineMath math="\hat e"/> are larger than
                        their straight-line values. The demo prints both.</li>
                    <li><strong>Adaptive</strong>: invalid edges found by the forward search persist
                        across batches and are removed from <em>both</em> reverse graphs, so the
                        cost-to-go and effort-to-go estimates both improve.</li>
                    <li><strong>Anytime</strong> and <strong>probabilistically complete</strong>: the
                        best cost found so far never increases, and the informed ellipse restricts
                        later samples to the region that can still improve it. As in the AIT*
                        implementation, the best path is stored and returned, because the last
                        batch's tree can hold a longer one.</li>
                    <li><strong>Cost</strong>: per batch, <em>two</em> reverse Dijkstra passes and one
                        forward search, each <InlineMath math="O(m \log n)"/> over the{" "}
                        <InlineMath math="m = \Theta(n \log n)"/> radius-graph edges. Building the
                        radius graph by brute force takes <InlineMath math="O(n^2)"/> distance
                        computations, and each batch recomputes all three searches without reusing
                        the previous batch's work.</li>
                </ul>}
                ko={<ul>
                    <li><strong>거의 확실히 asymptotically optimal</strong>: key의 비용 부분이 admissible한{" "}
                        <InlineMath math="\hat h"/>를 쓰므로 batch마다 그래프 위의 최적 비용을 찾는다. RGG
                        반경 <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/>의 계수가 threshold보다 크면
                        이 비용은 <InlineMath math="n \to \infty"/>에서 실제 최적으로 수렴한다. AIT*,
                        BIT*와 같다.</li>
                    <li><strong>effort로 tie-break</strong>: 비용이 같은 후보가 있으면 두 번째 reverse
                        search의 effort-to-go를 써서 검증이 덜 드는 쪽을 고른다.</li>
                    <li><strong>두 heuristic 모두 장애물을 반영</strong>: 두 reverse search가 모두 그래프의
                        연결 관계를 따르므로, 장애물이 직선을 막는 곳에서는{" "}
                        <InlineMath math="\hat h"/>와 <InlineMath math="\hat e"/>가 직선으로 잰 값보다
                        크다. demo에서 두 값을 모두 표시한다.</li>
                    <li><strong>Adaptive</strong>: forward search가 찾은 무효 edge는 batch가 바뀌어도 남아{" "}
                        <em>두</em> reverse 그래프에서 모두 제외된다. 그래서 cost-to-go와 effort-to-go
                        추정이 함께 정확해진다.</li>
                    <li><strong>anytime</strong>, <strong>probabilistically complete</strong>: 지금까지 찾은 최선 비용은
                        늘지 않고, informed 타원이 이후 sample을 해를 개선할 수 있는 영역으로 제한한다. AIT*
                        구현과 마찬가지로 마지막 batch의 트리에는 더 긴 경로가 남을 수 있어서 최선 경로를
                        따로 보관했다가 반환한다.</li>
                    <li><strong>비용</strong>: batch마다 reverse Dijkstra <em>두 번</em>과 forward search 한 번이
                        각각 <InlineMath math="m = \Theta(n \log n)"/>개의 radius graph edge 위에서{" "}
                        <InlineMath math="O(m \log n)"/>이다. radius graph는 모든 쌍을 비교해 만들므로{" "}
                        <InlineMath math="O(n^2)"/>번의 거리 계산이 들고, 세 탐색은 이전 batch의 결과를
                        재사용하지 않고 매번 다시 계산한다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The same three things persist across batches as in AIT*: the growing sample
                    array, the best cost <InlineMath math="c_{\text{best}}"/> that sets the informed
                    ellipse (with its path), and the set of edges already found invalid. Each batch draws samples,
                    builds the radius graph, and runs <em>two</em> reverse Dijkstra passes over it,
                    one on distance and one on effort. The forward search then orders its queue by
                    the lexicographic (cost, effort) key and validates each edge as it relaxes it.
                </p>}
                ko={<p>
                    batch 사이에 유지되는 상태는 AIT*와 같다. 계속 늘어나는 sample 배열, informed 타원을
                    정하는 최선 비용 <InlineMath math="c_{\text{best}}"/>와 그 경로, 무효로 드러난 edge 집합이다.
                    batch마다 sample을 뽑아 radius graph를 만들고, 그 위에서 reverse Dijkstra를 거리와 effort로
                    한 번씩 <em>두 번</em> 돌린다. 그다음 forward search가 (비용, effort)의 lexicographic key로 큐를
                    정렬하고, relax하는 edge마다 충돌을 검사한다.
                </p>}
            />
            <Pseudocode code={`V ← [start, goal];  E_inv ← ∅;  c_best ← ∞
for each batch:
    V ← V + m samples (informed ellipse once c_best < ∞)   # 1
    r ← γ · (log |V| / |V|)^(1/d);  build RGG neighbors     # 2
    ĥ ← reverse Dijkstra from goal, edge weight ‖u−v‖      # 3
    ê ← reverse Dijkstra from goal, edge weight e(u,v)     # 4
    forward best-first, key (g + ĥ, ε + ê):                # 5
        pop v with the smallest key (cost, then effort)
        for each neighbor x of v:
            if motion v → x collides:                       # 6
                add (v, x) to E_inv;  continue
            if (g[v]+d, ε[v]+e) < (g[x], ε[x]):  relax x    # 7
            if x = goal and improved: c_best ← g[goal]      # 8
return best path to goal across all batches`}/>
            <T
                en={<ol>
                    <li>Grow the graph. Before a solution exists the samples are uniform. After that
                        they are drawn from the informed ellipse with foci at the start and goal and
                        major-axis length <InlineMath math="c_{\text{best}}"/>, as in Informed RRT*,
                        BIT*, and AIT*.</li>
                    <li>Compute the RGG radius once per batch from the current sample count, with
                        the same formula as PRM*, FMT*, BIT*, and AIT*.</li>
                    <li>The first reverse search is a Dijkstra from the goal weighted by distance,
                        over the RGG without the known-invalid edges and without collision checks.
                        This is the heuristic <InlineMath math="\hat h"/> of the AIT*
                        implementation.</li>
                    <li>The second reverse search is what EIT* adds. The same Dijkstra, weighted by
                        effort <InlineMath math="e(u, v)"/>, gives <InlineMath math="\hat e"/>, the
                        estimated number of collision-check segments left to the goal.</li>
                    <li>Run the forward search on the lexicographic pair. Cost decides the order, and
                        effort matters only when two candidates have equal cost.</li>
                    <li>Validate lazily. The forward search collision-checks each edge it would
                        relax. An invalid edge is added to the persistent set, so <em>both</em>{" "}
                        reverse searches of the next batch route around it.</li>
                    <li>Relax lexicographically: accept the edge when it lowers the cost, or when it
                        ties the cost and lowers the accumulated effort.</li>
                    <li>Reaching the goal at a lower cost updates the best cost, which shrinks the
                        informed ellipse for the next batch's samples.</li>
                </ol>}
                ko={<ol>
                    <li>그래프를 키운다. 해가 없을 때는 sample을 균일하게 뽑고, 해가 생기면 start와 goal을
                        초점으로 하고 장축 길이가 <InlineMath math="c_{\text{best}}"/>인 informed 타원에서
                        뽑는다. Informed RRT*, BIT*, AIT*와 같은 방식이다.</li>
                    <li>RGG 반경을 batch마다 현재 sample 수로 한 번 계산한다. PRM*, FMT*, BIT*, AIT*와 같은
                        공식이다.</li>
                    <li>첫 번째 reverse search다. 무효로 알려진 edge를 뺀 RGG 위에서 거리를 가중치로 goal부터
                        Dijkstra를 돌린다. collision checking은 하지 않는다. AIT* 구현의 heuristic{" "}
                        <InlineMath math="\hat h"/>와 같다.</li>
                    <li>두 번째 reverse search는 EIT*가 추가한 것이다. 같은 Dijkstra를 effort{" "}
                        <InlineMath math="e(u, v)"/>를 가중치로 돌려, goal까지 남은 collision checking segment 수의
                        추정치 <InlineMath math="\hat e"/>를 얻는다.</li>
                    <li>(비용, effort) 쌍을 lexicographic key로 forward search를 돌린다. 순서는 비용이 정하고, effort는
                        두 후보의 비용이 같을 때만 비교한다.</li>
                    <li>edge를 lazy하게 검증한다. forward search는 relax하려는 edge마다 collision checking을 하고, 무효면
                        유지되는 집합에 넣는다. 다음 batch에서는 <em>두</em> reverse search가 모두 그 edge를
                        우회한다.</li>
                    <li>relax도 lexicographic order로 판단한다. 비용이 낮아지거나, 비용은 같고 누적 effort가 낮아질 때
                        edge를 채택한다.</li>
                    <li>더 낮은 비용으로 goal에 닿으면 최선 비용을 갱신한다. 다음 batch의 sample을 뽑을 informed
                        타원이 그만큼 줄어든다.</li>
                </ol>}
            />
            <Proof title={t(
                "Why adding effort keeps the cost optimal",
                "effort를 더해도 비용이 최적으로 남는 이유",
            )}>
                <T
                    en={<>
                        <p>
                                <strong>Claim.</strong> The lexicographic key returns the same optimal
                                cost as a cost-only search over the collision-free sample graph. Effort
                                only chooses among paths of equal cost.
                        </p>
                        <p>
                                <strong>Assumptions.</strong> The distance reverse search runs over a
                                graph that still contains every collision-free edge, so its estimate never
                                overestimates the true cost-to-go. This is the admissibility result shown
                                for AIT*:
                        </p>
                        <BlockMath math="\hat h(x) \;\le\; c^*(x)."/>
                        <Terms items={[
                            ["\\hat h(x)", <>reverse cost-to-go at <InlineMath math="x"/>: the shortest distance-weighted path cost to the goal in the reverse-search graph</>],
                            ["c^*(x)", <><strong>the true cost-to-go</strong>: the shortest collision-free path cost from <InlineMath math="x"/> to the goal over the samples</>],
                        ]}/>
                        <p>
                                <strong>Argument.</strong> The forward key compares lexicographically, so
                                its first component is the admissible key of a cost-only A*. Relaxation
                                accepts an edge only when
                        </p>
                        <BlockMath math="\big(g(v)+d,\; \varepsilon(v)+e\big) \;<\; \big(g(x),\; \varepsilon(x)\big),"/>
                        <Terms items={[
                            ["g(v),\\; g(x)", <>cost-to-come of <InlineMath math="v"/> and <InlineMath math="x"/> in the forward tree</>],
                            ["d", <>edge cost <InlineMath math="\lVert v - x \rVert"/></>],
                            ["\\varepsilon(v),\\; \\varepsilon(x)", <>accumulated effort of the forward-tree paths to <InlineMath math="v"/> and <InlineMath math="x"/> (collision-check segments)</>],
                            ["e", <>edge effort <InlineMath math="e(v, x)"/>, the new tie-break term</>],
                        ]}/>
                        <p>
                                and the comparison is lexicographic, so it can only <em>lower or tie</em>{" "}
                                <InlineMath math="g(x)"/>. It never raises the cost to reduce effort:
                        </p>
                        <BlockMath math="g(v) + d \;\le\; g(x) \quad\text{whenever the edge is accepted.}"/>
                        <Terms items={[
                            ["g(v) + d", <>the cost-to-come <InlineMath math="x"/> would receive through <InlineMath math="v"/></>],
                            ["g(x)", <>the current cost-to-come of <InlineMath math="x"/></>],
                        ]}/>
                        <p>
                                <strong>Conclusion.</strong> Every accepted relaxation either lowers the
                                cost, which a cost-only search would also accept, or keeps the cost equal
                                with lower effort. The final <InlineMath math="g"/> values and the
                                returned cost therefore match the cost-optimal search over the
                                collision-free graph, as in AIT*. Effort only decides which of the
                                equal-cost paths is kept. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                                <strong>주장.</strong> lexicographic key를 써도 충돌 없는 sample 그래프 위에서 비용만
                                보는 탐색과 같은 최적 비용을 반환한다. effort는 비용이 같은 경로 중에서 고를
                                때만 쓰인다.
                        </p>
                        <p>
                                <strong>가정.</strong> 거리로 도는 reverse search의 그래프에는 충돌 없는 edge가
                                모두 남아 있다. 그래서 그 추정은 실제 cost-to-go를 과대평가하지 않는다. AIT*에서
                                보인 admissibility와 같다.
                        </p>
                        <BlockMath math="\hat h(x) \;\le\; c^*(x)."/>
                        <Terms items={[
                            ["\\hat h(x)", <><InlineMath math="x"/>에서의 reverse cost-to-go. reverse search 그래프에서 goal까지 거리 가중 최단 경로 비용이다</>],
                            ["c^*(x)", <><strong>실제 cost-to-go</strong>. sample 그래프에서 <InlineMath math="x"/>부터 goal까지 충돌 없는 최단 경로 비용이다</>],
                        ]}/>
                        <p>
                                <strong>논증.</strong> forward key는 lexicographic order로 비교하므로 첫 번째 성분은 비용만
                                보는 A*의 admissible key와 같다. relax는 다음이 성립할 때만 edge를 채택한다.
                        </p>
                        <BlockMath math="\big(g(v)+d,\; \varepsilon(v)+e\big) \;<\; \big(g(x),\; \varepsilon(x)\big),"/>
                        <Terms items={[
                            ["g(v),\\; g(x)", <>forward 트리에서 <InlineMath math="v"/>와 <InlineMath math="x"/>의 cost-to-come</>],
                            ["d", <>edge 비용 <InlineMath math="\lVert v - x \rVert"/></>],
                            ["\\varepsilon(v),\\; \\varepsilon(x)", <><InlineMath math="v"/>와 <InlineMath math="x"/>까지 forward 트리 경로의 누적 effort(collision checking segment 수)</>],
                            ["e", <>edge effort <InlineMath math="e(v, x)"/>. 새로 들어온 tie-break 항이다</>],
                        ]}/>
                        <p>
                                비교가 lexicographic order므로 <InlineMath math="g(x)"/>는 <em>낮아지거나 그대로</em>다.
                                effort를 줄이려고 비용을 올리는 일은 없다.
                        </p>
                        <BlockMath math="g(v) + d \;\le\; g(x) \quad\text{(edge를 채택할 때마다)}."/>
                        <Terms items={[
                            ["g(v) + d", <><InlineMath math="v"/>를 거쳐 <InlineMath math="x"/>가 받을 cost-to-come</>],
                            ["g(x)", <><InlineMath math="x"/>의 현재 cost-to-come</>],
                        ]}/>
                        <p>
                                <strong>결론.</strong> 채택된 relax는 비용이 낮아지는 경우이거나, 비용은 같고
                                effort가 낮아지는 경우다. 앞의 경우는 비용만 보는 탐색도 채택한다. 그래서 최종{" "}
                                <InlineMath math="g"/> 값과 반환 비용은 AIT*처럼 충돌 없는 그래프 위의 최적
                                비용과 같다. effort는 비용이 같은 경로 중 어느 것을 남길지만 정한다.{" "}
                                <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox runs EIT* around a thick horizontal shelf that separates top from
                    bottom and is open only at its right end. The start is above the shelf and the
                    goal below it, both on the left, so the straight line between them crosses the
                    shelf and the real path has to go around the open end. Two reverse heuristics are
                    printed for the start: the cost-to-go <InlineMath math="\hat h"/> in metres, which
                    is the AIT* estimate, and the effort-to-go <InlineMath math="\hat e"/> in
                    collision-check segments. Both go around the right end of the shelf, so both are
                    larger than their straight-line values. Add batches to see how the estimates
                    change as the graph gets denser and invalid edges are removed. The replay below
                    shows the repository demo on the benchmark maps.
                </p>}
                ko={<p>
                    sandbox는 위아래를 가르고 오른쪽 끝만 열린 두꺼운 가로 선반이 있는 맵에서 EIT*를
                    돌린다. start는 선반 위, goal은 선반 아래에 있고 둘 다 왼쪽이다. 둘을 잇는 직선은
                    선반을 가로지르므로 실제 경로는 오른쪽 끝을 돌아야 한다. 시작점의 reverse heuristic 두
                    개를 함께 표시한다. 미터로 잰 cost-to-go <InlineMath math="\hat h"/>는 AIT*의 추정과
                    같고, effort-to-go <InlineMath math="\hat e"/>는 collision checking segment 수로 잰 값이다. 둘
                    다 선반 오른쪽 끝을 도는 값이라 직선으로 잰 값보다 크다. batch를 늘리면 그래프가
                    촘촘해지고 무효 edge가 빠지면서 추정이 어떻게 바뀌는지 볼 수 있다. 아래 replay는
                    벤치마크 맵에서 저장소 demo를 실행한 기록이다.
                </p>}
            />
            <EitStarSandbox/>
            <TraceReplay algo="eit_star" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's EIT* demo. Each batch draws informed samples, two reverse searches build the cost-to-go and effort-to-go heuristics, and the forward search extends the tree while validating edges",
                "저장소 EIT* demo의 trace. batch마다 informed sample을 뽑고, 두 reverse search로 cost-to-go와 effort-to-go heuristic을 만든 뒤, forward search가 edge를 검증하면서 트리를 넓힌다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The informed sampler, the shrinking radius, and the radius graph are shared with
                    the other batch planners. The EIT* file contains the two reverse Dijkstra passes,
                    the forward search with its (cost, effort) key and lazy validation, and the
                    persistent invalid-edge set. The full source follows.
                </p>}
                ko={<p>
                    informed sampling, 줄어드는 반경, radius graph는 다른 batch planner들과 공유한다. EIT*
                    파일에는 reverse Dijkstra 두 번, (비용, effort) key로 edge를 lazy하게 검증하는 forward search,
                    batch 사이에 유지되는 무효 edge 집합이 들어 있다. 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/eit_star.py",
                            code: eitStarPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/eit_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/eit_star.cpp",
                            code: eitStarCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/eit_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete EIT* implementation, embedded from the repository sources",
                    "EIT* 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    M. P. Strub, J. D. Gammell,{" "}
                    <a href="https://doi.org/10.1177/02783649211069572" target="_blank"
                       rel="noopener noreferrer">
                        <em>Adaptively Informed Trees (AIT*) and Effort Informed Trees (EIT*):
                            Asymmetric bidirectional sampling-based path planning</em>
                    </a>,
                    The International Journal of Robotics Research, 2022.
                </li>
                <li>
                    M. P. Strub, J. D. Gammell,{" "}
                    <a href="https://doi.org/10.1109/ICRA40945.2020.9197338" target="_blank"
                       rel="noopener noreferrer">
                        <em>Adaptively Informed Trees (AIT*): Fast Asymptotically Optimal Path Planning
                            through Adaptive Heuristics</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation (ICRA), 2020.
                </li>
                <li>
                    J. D. Gammell, T. D. Barfoot, S. S. Srinivasa,{" "}
                    <a href="https://doi.org/10.1177/0278364919890396" target="_blank"
                       rel="noopener noreferrer">
                        <em>Batch Informed Trees (BIT*): Informed asymptotically optimal anytime
                            search</em>
                    </a>,
                    The International Journal of Robotics Research, 2020.
                </li>
                <li>
                    J. D. Gammell, S. S. Srinivasa, T. D. Barfoot,{" "}
                    <a href="https://doi.org/10.1109/IROS.2014.6942976" target="_blank"
                       rel="noopener noreferrer">
                        <em>Informed RRT*: Optimal Sampling-based Path Planning Focused via Direct
                            Sampling of an Admissible Ellipsoidal Heuristic</em>
                    </a>,
                    IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), 2014.
                </li>
                <li>
                    S. Karaman, E. Frazzoli,{" "}
                    <a href="https://doi.org/10.1177/0278364911406761" target="_blank"
                       rel="noopener noreferrer">
                        <em>Sampling-based Algorithms for Optimal Motion Planning</em>
                    </a>,
                    The International Journal of Robotics Research, 2011.
                </li>
            </ol>
        </>
    )
}

export default EitStar
