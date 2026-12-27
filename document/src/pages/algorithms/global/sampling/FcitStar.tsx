import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import FcitStarSandbox from "../../../../components/panels/global/fcit_star/FcitStarSandbox";
import fcitStarPy from "../../../../../../python/navigation/global_planning/sampling/fcit_star.py?raw";
import fcitStarCpp from "../../../../../../cpp/src/global_planning/sampling/fcit_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const FcitStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    BIT* and AIT* limit the number of candidate edges by connecting each sample
                    only to neighbors within a shrinking radius <InlineMath math="r_n"/>. The
                    limit keeps the number of collision checks down, but it also means that two
                    distant samples can never be joined directly, even when the straight motion
                    between them is free. FCIT* (Wilson et al., 2025) starts from the observation
                    that SIMD-parallel collision checking has made edge evaluation much cheaper.
                    It extends BIT* by dropping the radius and searching the{" "}
                    <em>fully connected</em> graph, in which every sample is paired with every
                    other. The version in this repository applies the same idea to its AIT*
                    implementation, so it also keeps the obstacle-aware reverse heuristic and the
                    persistent set of blocked edges.
                </p>}
                ko={<p>
                    BIT*와 AIT*는 각 sample을 줄어드는 반경 <InlineMath math="r_n"/> 안의 이웃과만 이어 후보
                    edge 수를 제한한다. collision checking 횟수는 줄지만, 멀리 떨어진 두 sample은 그 사이가 비어 있어도
                    바로 이을 수 없다. FCIT*(Wilson et al., 2025)는 SIMD 병렬 collision checking으로 edge 검사가 훨씬
                    싸졌다는 점에서 출발한다. BIT*에서 반경을 없애고, 모든 sample을 서로 짝지은{" "}
                    <em>fully connected</em> 그래프를 탐색한다. 이 저장소는 같은 아이디어를 AIT* 구현에
                    적용했다. 그래서 장애물을 반영하는 reverse heuristic과 막힌 edge 집합도 함께 쓴다.
                </p>}
            />

            <h2>{t("The Fully Connected Graph", "fully connected graph")}</h2>
            <T
                en={<>
                    <p>
                        The batch planners on the earlier pages build a random geometric graph over
                        the current samples <InlineMath math="V"/>, joining a pair only when it lies
                        within the radius <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/>.
                        Shrinking that radius with <InlineMath math="n"/> keeps the edge count at{" "}
                        <InlineMath math="\Theta(n \log n)"/>. FCIT* replaces the radius graph with
                        the fully connected graph:
                    </p>
                    <BlockMath math="E \;=\; \bigl\{\, (u, v) : u, v \in V,\; u \neq v \,\bigr\} \;\setminus\; E_{\text{inv}}."/>
                    <Terms items={[
                        ["V", <>the accumulated sample set, index 0 the start and index 1 the goal</>],
                        ["E_{\\text{inv}}", <>the persistent set of edges already found in collision by the forward search, carried across every batch</>],
                        ["E", <><strong>the new term</strong>: the candidate edge set, every pair of samples except those already known to be blocked. No radius is involved</>],
                    ]}/>
                    <p>
                        The rest is the same as the AIT* implementation. A reverse Dijkstra from the
                        goal over <InlineMath math="E"/> gives an obstacle-aware cost-to-go{" "}
                        <InlineMath math="\hat h"/>. A forward A* keyed on{" "}
                        <InlineMath math="g + \hat h"/> extends the tree and collision-checks an edge
                        only when it would improve a vertex. Every blocked motion is added to{" "}
                        <InlineMath math="E_{\text{inv}}"/>, so the next batch's reverse search routes
                        around it.
                    </p>
                    <p>
                        Because <InlineMath math="E"/> contains every within-radius pair and every
                        longer pair, a radius graph on the same samples is a subgraph of it. Any path
                        a radius planner could find is still available to FCIT*. FCIT* can also join
                        two distant samples with a single edge where a radius graph needs a chain of
                        intermediate samples. In the demo the blocks cut the direct line from start to
                        goal, so the path needs a few bends, but the long free stretches between them
                        are covered by single edges and the first batch is already close to the
                        optimum.
                    </p>
                    <p>
                        This implementation differs from the paper in several ways. The paper builds
                        on BIT*, uses an a priori heuristic without a reverse search, and keeps a
                        separate edge queue for each vertex so that sorting stays cheap on the dense
                        graph. Here the reverse search is added, and the heuristic,{" "}
                        <InlineMath math="g"/>, parents, and open heap are rebuilt in every batch.
                        Only the samples, <InlineMath math="c_{\text{best}}"/> with its path, and{" "}
                        <InlineMath math="E_{\text{inv}}"/> persist. The edge queues and SIMD collision
                        checks are not implemented, and because the fully connected graph has{" "}
                        <InlineMath math="O(n^2)"/> edges the number of samples is kept small.
                    </p>
                </>}
                ko={<>
                    <p>
                        앞에서 본 batch planner들은 현재 sample <InlineMath math="V"/> 위에 random geometric
                        graph를 만든다. 두 점의 거리가 반경{" "}
                        <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/> 이내일 때만 잇고, 이 반경을{" "}
                        <InlineMath math="n"/>에 따라 줄여 edge 수를{" "}
                        <InlineMath math="\Theta(n \log n)"/>으로 유지한다. FCIT*는 radius graph 대신 완전
                        그래프를 쓴다.
                    </p>
                    <BlockMath math="E \;=\; \bigl\{\, (u, v) : u, v \in V,\; u \neq v \,\bigr\} \;\setminus\; E_{\text{inv}}."/>
                    <Terms items={[
                        ["V", <>누적된 sample 집합. index 0이 start, index 1이 goal이다</>],
                        ["E_{\\text{inv}}", <>forward search에서 충돌로 드러난 edge의 집합. batch가 바뀌어도 유지된다</>],
                        ["E", <><strong>새로 추가된 항</strong>. 후보 edge 집합. 막힌 것으로 아는 edge만 뺀 모든 sample 쌍이며, 반경 조건이 없다</>],
                    ]}/>
                    <p>
                        나머지는 AIT* 구현과 같다. <InlineMath math="E"/> 위에서 goal부터 reverse Dijkstra를
                        돌려 장애물이 반영된 cost-to-go <InlineMath math="\hat h"/>를 얻는다. 그리고{" "}
                        <InlineMath math="g + \hat h"/>를 key로 쓰는 forward A*가 트리를 넓히면서, vertex의 비용을
                        낮출 수 있는 edge만 collision checking을 한다. 막힌 edge는{" "}
                        <InlineMath math="E_{\text{inv}}"/>에 들어가고, 다음 batch의 reverse search는 그 edge를
                        우회한다.
                    </p>
                    <p>
                        <InlineMath math="E"/>에는 반경 안의 쌍도 그보다 먼 쌍도 모두 들어 있으므로, 같은
                        sample로 만든 radius graph는 그 subgraph다. 반경 planner가 찾을 수 있는 경로는
                        FCIT*도 모두 쓸 수 있다. 여기에 더해, radius graph라면 중간 sample을 여러 개 거쳐야 하는
                        먼 두 sample을 edge 하나로 잇는다. demo에서는 블록이 start와 goal을 잇는 직선을 막고
                        있어 경로가 몇 번 꺾이지만, 블록 사이의 긴 빈 구간은 edge 하나로 지나간다. 그래서 첫
                        batch의 비용이 이미 최적에 가깝다.
                    </p>
                    <p>
                        이 구현은 논문과 몇 가지가 다르다. 논문의 FCIT*는 BIT*를 확장한 것으로, reverse search
                        없이 미리 정한 heuristic을 쓰고, edge가 많은 그래프에서 정렬 비용을 줄이려고 vertex마다
                        edge 큐를 따로 둔다. 여기서는 reverse search를 더했고, heuristic과{" "}
                        <InlineMath math="g"/>, parent, open heap을 batch마다 새로 만든다. batch 사이에는 sample,{" "}
                        <InlineMath math="c_{\text{best}}"/>와 그 경로, <InlineMath math="E_{\text{inv}}"/>만
                        남는다. vertex별 edge 큐와 SIMD collision checking은 구현하지 않았고, fully connected graph의 edge가{" "}
                        <InlineMath math="O(n^2)"/>개라 sample 수를 작게 잡았다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Probabilistically complete, anytime, asymptotically optimal</strong>:
                        the fully connected graph contains the RGG on the same samples, so the convergence
                        guarantees of the radius planners still hold. The returned cost never
                        increases across batches.</li>
                    <li><strong>No worse than a radius graph on the same samples</strong>: over a
                        fixed sample set the fully connected graph offers every path the radius graph
                        offers and more, so its best solution cannot cost more. The demo compares
                        the result with AIT*.</li>
                    <li><strong>Long direct edges</strong>: two distant samples can be joined by one
                        edge when the motion is free, so a near-optimal path can be found with few
                        samples.</li>
                    <li><strong>Obstacle-aware and adaptive</strong>: as in the AIT* implementation,
                        the reverse heuristic routes around known obstacles and improves as invalid
                        edges accumulate in <InlineMath math="E_{\text{inv}}"/>.</li>
                    <li><strong>Admissible</strong>: the reverse search runs over a graph that still
                        contains every collision-free edge, so <InlineMath math="\hat h"/> never
                        overestimates and the forward A* stays optimal on the validated graph.</li>
                    <li><strong>Cost</strong>: the fully connected graph has <InlineMath math="O(n^2)"/>{" "}
                        edges, compared with <InlineMath math="\Theta(n \log n)"/> for the radius
                        graph. This repository also rebuilds the adjacency, the reverse Dijkstra, and
                        the forward A* in every batch, which is why the sample count is kept small.</li>
                </ul>}
                ko={<ul>
                    <li><strong>probabilistically complete, anytime, asymptotically optimal</strong>: fully connected graph는 같은 sample의 RGG를
                        포함하므로 반경 planner의 수렴 보장이 그대로 성립한다. 반환 비용은 batch가 늘어도
                        커지지 않는다.</li>
                    <li><strong>같은 sample에서 radius graph보다 나쁘지 않다</strong>: sample 집합이 같으면 완전
                        그래프에는 radius graph의 경로가 모두 들어 있고 다른 경로도 더 있다. 그래서 가장 좋은
                        해의 비용이 더 클 수 없다. demo에서 AIT*와 비교한다.</li>
                    <li><strong>긴 직행 edge</strong>: 사이가 비어 있으면 먼 두 sample도 edge 하나로 잇는다.
                        적은 sample로도 최적에 가까운 경로를 찾을 수 있다.</li>
                    <li><strong>장애물 반영, adaptive</strong>: AIT* 구현과 마찬가지로 reverse heuristic이
                        알려진 장애물을 우회하고, <InlineMath math="E_{\text{inv}}"/>에 무효 edge가
                        쌓일수록 정확해진다.</li>
                    <li><strong>Admissible</strong>: reverse search가 도는 그래프에는 충돌 없는 edge가 모두
                        남아 있어 <InlineMath math="\hat h"/>가 과대평가하지 않는다. 그래서 forward A*는
                        검증된 그래프 위에서 최적이다.</li>
                    <li><strong>비용</strong>: fully connected graph의 edge는 <InlineMath math="O(n^2)"/>개로, 반경
                        그래프의 <InlineMath math="\Theta(n \log n)"/>개보다 많다. 이 저장소는 인접 목록,
                        reverse Dijkstra, forward A*도 batch마다 처음부터 다시 만들기 때문에 sample 수를 작게
                        잡는다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Three things persist across batches: the growing sample array, the best cost{" "}
                    <InlineMath math="c_{\text{best}}"/> that sets the informed ellipse (with its
                    path), and the invalid-edge set <InlineMath math="E_{\text{inv}}"/>. Each batch
                    draws samples, builds the adjacency of the fully connected graph without{" "}
                    <InlineMath math="E_{\text{inv}}"/>, runs the reverse Dijkstra for the
                    heuristic, then runs a forward A* that extends the tree and validates edges. The
                    invalid edges it finds are used in the next batch's reverse search.
                </p>}
                ko={<p>
                    batch 사이에 유지되는 상태는 세 가지다. 계속 늘어나는 sample 배열, informed 타원을 정하는
                    최선 비용 <InlineMath math="c_{\text{best}}"/>와 그 경로, 무효 edge 집합{" "}
                    <InlineMath math="E_{\text{inv}}"/>다. batch마다 sample을 뽑고,{" "}
                    <InlineMath math="E_{\text{inv}}"/>를 뺀 fully connected graph의 인접 목록을 만들고, reverse
                    Dijkstra로 heuristic을 얻는다. 그다음 forward A*로 트리를 넓히면서 edge를 검증한다. 이때
                    찾은 무효 edge는 다음 batch의 reverse search에 쓰인다.
                </p>}
            />
            <Pseudocode code={`V ← [start, goal];  E_inv ← ∅;  c_best ← ∞
for each batch:
    V ← V + m samples (informed ellipse once c_best < ∞)   # 1
    build fully connected adjacency over V, minus E_inv    # 2
    ĥ ← reverse Dijkstra from goal over that adjacency      # 3
    forward A* from start, key g[v] + ĥ[v]:                # 4
        pop cheapest v; stop this batch when v = goal
        for each other sample x with g[v]+‖v−x‖ < g[x]:     # 5
            if (v, x) ∈ E_inv: continue
            if motion v → x collides:                       # 6
                add (v, x) to E_inv;  continue
            relax g[x] through v
            if x = goal and improved: c_best ← g[goal]      # 7
return best path to goal across all batches`}/>
            <T
                en={<ol>
                    <li>Grow the sample set. Before a solution exists the samples are uniform. After
                        that they are drawn from the informed ellipse with foci at the start and goal
                        and major-axis length <InlineMath math="c_{\text{best}}"/> (Gammell et al.,
                        2014), as in BIT* and AIT*.</li>
                    <li>Build the candidate graph. Every pair of samples is a candidate edge except
                        those already in <InlineMath math="E_{\text{inv}}"/>. There is no radius or
                        distance threshold, and this is the main difference from the AIT*
                        implementation.</li>
                    <li>Run Dijkstra from the goal over that fully connected graph, with <em>no</em>{" "}
                        collision checks. The resulting <InlineMath math="\hat h(x)"/> is the graph
                        cost-to-go, which already avoids the obstacles discovered so far.</li>
                    <li>Run a forward A* keyed on <InlineMath math="g + \hat h"/>. It settles each
                        vertex once, in increasing key order, and ends the batch when the goal is
                        settled with its final cost for this batch's graph.</li>
                    <li>A candidate is considered only when going through <InlineMath math="v"/>{" "}
                        would strictly lower the cost-to-come of <InlineMath math="x"/>. Edges
                        already known invalid are skipped.</li>
                    <li>Validate lazily. The forward search collision-checks each improving edge. An
                        invalid edge is added to the persistent set, so the next batch's reverse
                        search routes around it, and <InlineMath math="x"/> has to be reached through
                        another edge.</li>
                    <li>Reaching the goal at a lower cost updates the best cost, which shrinks the
                        informed ellipse for the next batch's samples.</li>
                </ol>}
                ko={<ol>
                    <li>sample을 늘린다. 해가 없을 때는 균일하게 뽑고, 해가 생기면 start와 goal을 초점으로
                        하고 장축 길이가 <InlineMath math="c_{\text{best}}"/>인 informed 타원에서
                        뽑는다(Gammell et al., 2014). BIT*, AIT*와 같은 방식이다.</li>
                    <li>후보 그래프를 만든다. <InlineMath math="E_{\text{inv}}"/>에 있는 것을 빼고 모든 sample
                        쌍이 후보 edge다. 반경이나 거리 조건은 없으며, 이 점이 AIT* 구현과의 가장 큰
                        차이다.</li>
                    <li>이 fully connected graph 위에서 goal부터 Dijkstra를 돌린다. collision checking은 하지 <em>않는다</em>.
                        이렇게 얻은 <InlineMath math="\hat h(x)"/>는 지금까지 발견한 장애물을 우회하는
                        그래프 cost-to-go다.</li>
                    <li><InlineMath math="g + \hat h"/>를 key로 forward A*를 돌린다. vertex를 key가 작은 순서로 한
                        번씩 확정하고, 이번 batch의 그래프에서 goal의 비용이 확정되면 batch를 끝낸다.</li>
                    <li><InlineMath math="v"/>를 거칠 때 <InlineMath math="x"/>의 cost-to-come이 더 작아지는
                        경우만 후보로 본다. 이미 무효로 아는 edge는 건너뛴다.</li>
                    <li>edge를 lazy하게 검증한다. forward search는 비용을 낮추는 edge마다 collision checking을 하고, 무효면
                        유지되는 집합에 넣는다. 다음 batch의 reverse search는 그 edge를 우회하고,{" "}
                        <InlineMath math="x"/>는 다른 edge로 닿아야 한다.</li>
                    <li>더 낮은 비용으로 goal에 닿으면 최선 비용을 갱신한다. 다음 batch의 sample을 뽑을 informed
                        타원이 그만큼 줄어든다.</li>
                </ol>}
            />
            <Proof title={t(
                "Why FCIT* is never worse than a radius graph at equal samples",
                "같은 sample에서 FCIT*가 radius graph보다 나쁘지 않은 이유",
            )}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Over one fixed sample set, the cost FCIT*
                            returns is no larger than the cost any radius-graph planner returns from
                            the same samples.
                        </p>
                        <p>
                                <strong>Assumptions.</strong> Let <InlineMath math="V"/> be the samples.
                                The radius planner may use only edges with{" "}
                                <InlineMath math="\lVert u - v \rVert \le r_n"/>, while FCIT* may use any
                                pair. Every within-radius edge is also an FCIT* edge, so the radius graph
                                is a subgraph of the fully connected graph and
                        </p>
                        <BlockMath math="\Pi_r(V) \;\subseteq\; \Pi_c(V)."/>
                        <Terms items={[
                            ["\\Pi_r(V)", <>set of collision-free start-to-goal paths using only edges within radius <InlineMath math="r_n"/></>],
                            ["\\Pi_c(V)", <>set of collision-free start-to-goal paths over the fully connected graph, <strong>the new term</strong>, which contains every radius path and additionally every path using a longer direct edge</>],
                        ]}/>
                        <p>
                                because keeping more edges can only add paths. Minimizing over a larger
                                set can only lower the minimum, so
                        </p>
                        <BlockMath math="c_c(V) \;=\; \min_{\pi \in \Pi_c(V)} \operatorname{cost}(\pi) \;\le\; \min_{\pi \in \Pi_r(V)} \operatorname{cost}(\pi) \;=\; c_r(V)."/>
                        <Terms items={[
                            ["c_c(V)", <>the best path cost FCIT* can return over the fully connected graph on samples <InlineMath math="V"/></>],
                            ["c_r(V)", <>the best path cost a radius-graph planner can return over the same samples</>],
                            ["\\operatorname{cost}(\\pi)", <>summed Euclidean length of the edges of path <InlineMath math="\pi"/></>],
                        ]}/>
                        <p>
                                <strong>Conclusion.</strong> <InlineMath math="c_c \le c_r"/> for any
                                fixed sample set. The difference comes from direct edges longer than{" "}
                                <InlineMath math="r_n"/>, which only the fully connected graph contains. For
                                example, when the straight line from start to goal is collision-free,{" "}
                                <InlineMath math="c_c"/> equals the straight-line distance from the first
                                batch. If <InlineMath math="r_n"/> is shorter than that line,{" "}
                                <InlineMath math="c_r"/> has to go through intermediate samples and only
                                approaches it as <InlineMath math="n"/> grows.{" "}
                                <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                                <strong>주장.</strong> sample 집합이 같으면 FCIT*가 반환하는 비용은 어떤 반경
                                그래프 planner가 반환하는 비용보다도 크지 않다.
                        </p>
                        <p>
                                <strong>가정.</strong> <InlineMath math="V"/>를 sample 집합이라 하자. 반경
                                planner는 <InlineMath math="\lVert u - v \rVert \le r_n"/>인 edge만 쓰고,
                                FCIT*는 모든 쌍을 쓸 수 있다. 반경 안의 edge는 모두 FCIT*의 edge이기도 하므로
                                radius graph는 fully connected graph의 subgraph이고
                        </p>
                        <BlockMath math="\Pi_r(V) \;\subseteq\; \Pi_c(V)."/>
                        <Terms items={[
                            ["\\Pi_r(V)", <>반경 <InlineMath math="r_n"/> 안의 edge만 쓰는, start에서 goal까지의 충돌 없는 경로 집합</>],
                            ["\\Pi_c(V)", <><strong>새로 추가된 항</strong>. fully connected graph에서 start부터 goal까지의 충돌 없는 경로 집합. radius graph의 경로를 모두 포함하고, 더 긴 직행 edge를 쓰는 경로도 들어 있다</>],
                        ]}/>
                        <p>
                                edge를 더 남기면 경로가 늘어날 뿐 없어지지 않기 때문이다. 더 큰 집합 위에서
                                최소화하면 최솟값은 같거나 작아지므로
                        </p>
                        <BlockMath math="c_c(V) \;=\; \min_{\pi \in \Pi_c(V)} \operatorname{cost}(\pi) \;\le\; \min_{\pi \in \Pi_r(V)} \operatorname{cost}(\pi) \;=\; c_r(V)."/>
                        <Terms items={[
                            ["c_c(V)", <>sample <InlineMath math="V"/>의 fully connected graph에서 FCIT*가 얻을 수 있는 가장 작은 경로 비용</>],
                            ["c_r(V)", <>같은 sample의 radius graph에서 planner가 얻을 수 있는 가장 작은 경로 비용</>],
                            ["\\operatorname{cost}(\\pi)", <>경로 <InlineMath math="\pi"/>를 이루는 edge의 유클리드 길이 합</>],
                        ]}/>
                        <p>
                                <strong>결론.</strong> sample 집합이 고정되어 있으면 항상{" "}
                                <InlineMath math="c_c \le c_r"/>이다. 차이는 <InlineMath math="r_n"/>보다 긴
                                직행 edge에서 나오며, 이런 edge는 fully connected graph에만 있다. 예를 들어 start와 goal을
                                잇는 직선에 장애물이 없으면 <InlineMath math="c_c"/>는 첫 batch부터 직선거리와
                                같다. <InlineMath math="r_n"/>이 그 거리보다 짧으면 <InlineMath math="c_r"/>는
                                중간 sample을 거쳐야 하고, <InlineMath math="n"/>이 커지면서 직선거리에
                                가까워진다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox runs FCIT* on a map with three staggered blocks. The blocks cover the
                    diagonal from start to goal, so the shortest path bends slightly around them.
                    FCIT* covers the long free stretches with single edges and its first batch is
                    already close to the optimum. For comparison, AIT* runs with the same number of
                    samples. Its edges are limited by the radius, so it connects more intermediate
                    samples and catches up as batches accumulate. Paint walls to see how both paths
                    change. The replay below shows the repository demo on the benchmark maps.
                </p>}
                ko={<p>
                    sandbox는 블록 세 개가 엇갈려 놓인 맵에서 FCIT*를 돌린다. 블록이 start와 goal을 잇는
                    대각선을 막고 있어 최단 경로는 블록을 따라 조금씩 꺾인다. FCIT*는 긴 빈 구간을 edge
                    하나로 지나가므로 첫 batch부터 최적에 가깝다. 비교를 위해 sample 수가 같은 AIT*도 함께
                    돌린다. AIT*는 edge 길이가 반경으로 제한되어 중간 sample을 더 거치고, batch가 쌓이면서
                    비용이 비슷해진다. 벽을 칠하면 두 경로가 어떻게 바뀌는지 볼 수 있다. 아래 replay는
                    벤치마크 맵에서 저장소 demo를 실행한 기록이다.
                </p>}
            />
            <FcitStarSandbox/>
            <TraceReplay algo="fcit_star" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's FCIT* demo. Each batch draws informed samples, a reverse search over the fully connected graph builds the heuristic, and the forward search adds long direct edges, validating them lazily",
                "저장소 FCIT* demo의 trace. batch마다 informed sample을 뽑고, fully connected 그래프 위의 reverse search로 heuristic을 만든 뒤, forward search가 긴 직행 edge를 lazy하게 검증하면서 잇는다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The informed sampler is shared with the other batch planners. The FCIT* file
                    contains the adjacency of the fully connected graph, the reverse Dijkstra, the forward A* with lazy
                    validation, and the persistent invalid-edge set. The full source follows.
                </p>}
                ko={<p>
                    informed sampling은 다른 batch planner들과 공유한다. FCIT* 파일에는 fully connected graph의 인접
                    목록, reverse Dijkstra, edge를 lazy하게 검증하는 forward A*, batch 사이에 유지되는 무효 edge
                    집합이 들어 있다. 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/fcit_star.py",
                            code: fcitStarPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/fcit_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/fcit_star.cpp",
                            code: fcitStarCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/fcit_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete FCIT* implementation, embedded from the repository sources",
                    "FCIT* 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    T. S. Wilson, W. Thomason, Z. Kingston, L. E. Kavraki, J. D. Gammell,{" "}
                    <a href="https://arxiv.org/abs/2411.17902" target="_blank"
                       rel="noopener noreferrer">
                        <em>Nearest-Neighbourless Asymptotically Optimal Motion Planning with Fully
                            Connected Informed Trees (FCIT*)</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation (ICRA), 2025.
                </li>
                <li>
                    M. P. Strub, J. D. Gammell,{" "}
                    <a href="https://doi.org/10.1109/ICRA40945.2020.9197338" target="_blank"
                       rel="noopener noreferrer">
                        <em>Adaptively Informed Trees (AIT*): Fast Asymptotically Optimal Path
                            Planning through Adaptive Heuristics</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation (ICRA), 2020.
                </li>
                <li>
                    J. D. Gammell, T. D. Barfoot, S. S. Srinivasa,{" "}
                    <a href="https://doi.org/10.1177/0278364919890396" target="_blank"
                       rel="noopener noreferrer">
                        <em>Batch Informed Trees (BIT*): Informed Asymptotically Optimal Anytime
                            Search</em>
                    </a>,
                    The International Journal of Robotics Research, 2020.
                </li>
                <li>
                    J. D. Gammell, S. S. Srinivasa, T. D. Barfoot,{" "}
                    <a href="https://doi.org/10.1109/IROS.2014.6942976" target="_blank"
                       rel="noopener noreferrer">
                        <em>Informed RRT*: Optimal Sampling-based Path Planning Focused via
                            Direct Sampling of an Admissible Ellipsoidal Heuristic</em>
                    </a>,
                    IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), 2014.
                </li>
            </ol>
        </>
    )
}

export default FcitStar
