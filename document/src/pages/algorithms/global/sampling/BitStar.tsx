import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import BitStarSandbox from "../../../../components/panels/global/bit_star/BitStarSandbox";
import bitStarPy from "../../../../../../python/navigation/global_planning/sampling/bit_star.py?raw";
import bitStarCpp from "../../../../../../cpp/src/global_planning/sampling/bit_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const BitStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Informed RRT* stops wasting samples once a path exists. FMT* avoids rewiring
                    by processing one batch in cost order. BIT* (Gammell, Srinivasa &amp;
                    Barfoot, 2015) combines the two and orders the search by <em>edges</em>{" "}
                    instead of vertices. It draws a batch of informed samples and treats them
                    as an implicit random geometric graph. A priority queue then expands this
                    graph best-first, keyed on the estimated solution cost through each
                    candidate edge. This amounts to running A* over the batch. An edge is
                    collision-checked only when it is dequeued. Each new batch can improve the
                    solution, so the answer gets better the longer it runs.
                </p>}
                ko={<p>
                    Informed RRT*는 경로가 생긴 뒤의 sample 낭비를 막는다. FMT*는 한 batch를 cost
                    순으로 처리해 rewire를 없앤다. BIT*(Gammell, Srinivasa &amp; Barfoot, 2015)는
                    둘을 합치고, 탐색 순서를 vertex가 아니라 <em>edge</em> 단위로 정한다. 먼저
                    informed sample 한 batch를 뽑아 implicit random geometric graph로 본다. 그다음
                    후보 edge를 지나는 해의 추정 비용을 key로 하는 priority queue로 이 그래프를
                    best-first로 확장한다. batch 위에서 A*를 돌리는 것과 같다. collision checking은 edge를
                    큐에서 꺼낼 때만 한다. batch를 더할 때마다 해가 개선될 수 있으므로 오래
                    돌릴수록 답이 좋아진다.
                </p>}
            />

            <h2>{t("From Informed Samples to an Edge Queue", "informed sample에서 edge 큐로")}</h2>
            <T
                en={<>
                    <p>
                        BIT* inherits three pieces. From PRM* and FMT* it takes the{" "}
                        <em>batch</em> of samples and the shrinking connection radius{" "}
                        <InlineMath math="r_n"/>, which together give asymptotic optimality.
                        From Informed RRT* it takes the <em>ellipse</em>: once a solution of
                        cost <InlineMath math="c_{\text{best}}"/> exists, later samples are
                        drawn only from the states that could still beat it. The new part is{" "}
                        <em>how the graph is searched</em>.
                    </p>
                    <p>
                        PRM* connects every feasible neighbor pair, then searches the dense
                        roadmap. FMT* processes vertices in cost-to-come order. BIT* keeps a{" "}
                        <strong>queue of edges</strong>, each scored by the estimated cost of
                        the whole solution it would complete:
                    </p>
                    <BlockMath math="\text{key}(v, x) \;=\; g_t(v) \;+\; \hat{c}(v, x) \;+\; \hat{h}(x)."/>
                    <Terms items={[
                        ["g_t(v)", <>cost-to-come of tree vertex <InlineMath math="v"/>: the length of its tree path back to the start</>],
                        ["\\hat{c}(v, x)", <>the edge-cost estimate <InlineMath math="\|v - x\|"/>, the straight-line distance from <InlineMath math="v"/> to the unconnected sample <InlineMath math="x"/></>],
                        ["\\hat{h}(x)", <>the cost-to-go estimate <InlineMath math="\|x - \text{goal}\|"/>, the straight-line distance from <InlineMath math="x"/> to the goal</>],
                        ["\\text{key}(v, x)", <><strong>the new term</strong>: a lower bound on the cost of any solution that follows the current tree to <InlineMath math="v"/> and then takes edge <InlineMath math="(v, x)"/></>],
                    ]}/>
                    <p>
                        This is the A* value <InlineMath math="f = g + h"/>, attached to an
                        edge instead of a node. Popping edges in increasing key order expands
                        the graph toward the goal, so BIT* touches only a cost-ordered band of
                        edges instead of PRM*'s dense roadmap. Because the key is a lower
                        bound, once an edge connects the goal and passes its collision check,
                        edges with a larger key cannot improve on it.
                    </p>
                    <p>
                        Collision checking is <strong>lazy</strong>, as in FMT*. An edge is
                        checked when it reaches the front of the queue, not when it is
                        enqueued. Most edges never get there, because the goal is connected
                        before the queue drains. The expensive checks are spent only on edges
                        with a low key.
                    </p>
                </>}
                ko={<>
                    <p>
                        BIT*는 세 가지를 물려받는다. PRM*와 FMT*에서는 sample <em>batch</em>와
                        줄어드는 연결 반경 <InlineMath math="r_n"/>을 가져온다. 이 둘이 asymptotic
                        optimality를 준다. Informed RRT*에서는 <em>타원</em>을 가져온다. 비용{" "}
                        <InlineMath math="c_{\text{best}}"/>인 해가 생기면, 이후 sample은 그보다
                        나은 해가 지날 수 있는 상태에서만 뽑는다. 새로운 부분은{" "}
                        <em>그래프를 탐색하는 방식</em>이다.
                    </p>
                    <p>
                        PRM*는 실행 가능한 이웃 쌍을 모두 이은 뒤 빽빽한 roadmap을 탐색한다.
                        FMT*는 vertex를 cost-to-come 순으로 처리한다. BIT*는{" "}
                        <strong>edge 큐</strong>를 둔다. 각 edge의 점수는 그 edge로 완성될 해
                        전체의 추정 비용이다:
                    </p>
                    <BlockMath math="\text{key}(v, x) \;=\; g_t(v) \;+\; \hat{c}(v, x) \;+\; \hat{h}(x)."/>
                    <Terms items={[
                        ["g_t(v)", <>트리 vertex <InlineMath math="v"/>의 cost-to-come. 시작점까지 트리 경로의 길이다</>],
                        ["\\hat{c}(v, x)", <>edge 비용 추정 <InlineMath math="\|v - x\|"/>. <InlineMath math="v"/>에서 아직 연결되지 않은 sample <InlineMath math="x"/>까지의 직선 거리다</>],
                        ["\\hat{h}(x)", <>cost-to-go 추정 <InlineMath math="\|x - \text{goal}\|"/>. <InlineMath math="x"/>에서 goal까지의 직선 거리다</>],
                        ["\\text{key}(v, x)", <><strong>새로 추가된 항</strong>: 현재 트리를 따라 <InlineMath math="v"/>까지 간 뒤 edge <InlineMath math="(v, x)"/>를 지나는 해의 비용 하한</>],
                    ]}/>
                    <p>
                        A*의 <InlineMath math="f = g + h"/> 값을 노드 대신 edge에 붙인 것이다.
                        key가 작은 edge부터 꺼내면 그래프가 goal 쪽으로 확장된다. 그래서 BIT*는
                        PRM*처럼 roadmap 전체를 만들지 않고 cost 순으로 앞에 있는 edge만 다룬다.
                        key는 하한이므로, 어떤 edge가 goal을 잇고 collision checking을 통과하면 key가 더 큰
                        edge는 그 해를 개선할 수 없다.
                    </p>
                    <p>
                        collision checking은 FMT*처럼 <strong>lazy</strong>하게 한다. edge를 큐에 넣을
                        때가 아니라 큐 맨 앞에서 꺼낼 때 검사한다. 큐가 비기 전에 goal이
                        연결되므로 대부분의 edge는 검사까지 가지 않는다. 비싼 collision checking은 key가
                        작은 edge에만 쓰인다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Almost-surely asymptotically optimal</strong>: the shrinking
                        radius <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/> and informed
                        sampling give the same convergence guarantee as PRM*/Informed RRT* as{" "}
                        <InlineMath math="n \to \infty"/>.</li>
                    <li><strong>Anytime</strong>: the returned cost never increases from one
                        batch to the next. Stopping after any batch gives a valid path no
                        worse than the previous one (proof below).</li>
                    <li><strong>Ordered like A*</strong>: the edge-queue key is{" "}
                        <InlineMath math="g + h"/> on the implicit graph, so the search
                        advances toward the goal and checks collisions in cost order instead
                        of for every feasible pair. It usually needs far fewer samples than
                        Informed RRT*, which makes one steered extension per sample.</li>
                    <li><strong>Suboptimality within a batch</strong>: a blocked edge is
                        simply discarded and other edges to the same sample stay in the
                        queue, so lazy checking does not cause the loss seen in FMT*. In this
                        implementation, however, rewiring a vertex lowers the cost of its
                        descendants without expanding them again in the same batch. A batch can
                        therefore miss a slightly cheaper connection, which later batches can
                        pick up.</li>
                    <li><strong>Cost, paper version</strong>: BIT* is designed to{" "}
                        <em>reuse</em> the graph and earlier search results across batches and
                        to prune the tree. This incremental work makes it fast on large
                        problems.</li>
                    <li><strong>Cost, this repository</strong>: for clarity the implementation
                        rebuilds the radius graph (<InlineMath math="O(n^2)"/> distance checks)
                        and both queues in every batch. It prunes only unconnected samples
                        outside the ellipse, never tree vertices. The search order follows the
                        algorithm, but each batch does more work.</li>
                </ul>}
                ko={<ul>
                    <li><strong>거의 확실히 asymptotically optimal</strong>: 줄어드는 반경{" "}
                        <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/>과 informed sample이{" "}
                        <InlineMath math="n \to \infty"/>에서 PRM*/Informed RRT*와 같은 수렴
                        보장을 준다.</li>
                    <li><strong>Anytime</strong>: 반환 비용은 batch가 늘어도 커지지 않는다. 어느
                        batch 뒤에 멈춰도 직전보다 나쁘지 않은 유효한 경로를 얻는다 (아래
                        증명).</li>
                    <li><strong>A*와 같은 순서</strong>: edge 큐의 key가 implicit 그래프 위의{" "}
                        <InlineMath math="g + h"/>다. 탐색은 goal 쪽으로 나아가고, collision checking은
                        모든 쌍이 아니라 cost 순으로 앞선 edge에만 한다. sample마다 한 번
                        steer하는 Informed RRT*보다 대체로 훨씬 적은 sample로 해를 찾는다.</li>
                    <li><strong>batch 안에서의 suboptimal</strong>: 막힌 edge는 버려지지만 같은
                        sample로 가는 다른 edge가 큐에 남아 있다. 그래서 lazy 검사 때문에
                        FMT*와 같은 손실이 생기지는 않는다. 다만 이 구현은 vertex를 rewire해
                        자손의 비용이 낮아져도 그 batch 안에서 자손을 다시 확장하지 않는다.
                        그 때문에 조금 더 싼 연결을 놓칠 수 있고, 이는 다음 batch에서 다시
                        찾을 수 있다.</li>
                    <li><strong>비용, 논문 버전</strong>: BIT*는 그래프와 이전 탐색 결과를 batch
                        사이에 <em>재사용</em>하고 트리를 pruning하도록 설계됐다. 이런
                        incremental한 처리 덕분에 큰 문제에서 빠르다.</li>
                    <li><strong>비용, 이 저장소</strong>: 구현은 알아보기 쉽도록 batch마다 반경
                        그래프(<InlineMath math="O(n^2)"/> 거리 계산)와 두 큐를 처음부터 다시
                        만든다. pruning은 타원 밖에 있는 미연결 sample에만 하고 트리 vertex는
                        남겨 둔다. 탐색 순서는 알고리즘을 따르지만 batch당 작업량은 더
                        많다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state is a growing sample array with a cost-to-come, a parent, and an{" "}
                    <em>in-tree</em> flag per sample, plus the best cost so far,{" "}
                    <InlineMath math="c_{\text{best}}"/>. Each batch rebuilds the radius graph
                    and runs two queues over it. The <em>vertex</em> queue{" "}
                    <InlineMath math="Q_V"/> holds tree vertices to expand, keyed{" "}
                    <InlineMath math="g_t(v) + \hat{h}(v)"/>. The <em>edge</em> queue{" "}
                    <InlineMath math="Q_E"/> holds candidate connections with the key above.
                    The two are interleaved so that edges leave the queue in key order.
                </p>}
                ko={<p>
                    상태는 계속 커지는 sample 배열과 현재 최선 비용{" "}
                    <InlineMath math="c_{\text{best}}"/>다. sample마다 cost-to-come, parent,{" "}
                    <em>in-tree</em> 플래그를 둔다. batch마다 radius graph를 다시 만들고 그 위에서
                    두 큐를 돌린다. <em>vertex</em> 큐 <InlineMath math="Q_V"/>에는 확장할 트리
                    vertex가 <InlineMath math="g_t(v) + \hat{h}(v)"/>를 key로 들어간다.{" "}
                    <em>edge</em> 큐 <InlineMath math="Q_E"/>에는 후보 연결이 위의 key로 들어간다.
                    둘을 번갈아 처리해 edge가 key 순서대로 나오게 한다.
                </p>}
            />
            <Pseudocode code={`c_best ← ∞
for each batch:
    prune samples with ĝ(x) + ĥ(x) ≥ c_best          # 1
    add batch of informed samples (ellipse if c_best < ∞)   # 2
    r ← γ · (log|V| / |V|)^(1/d);  build radius graph  # 3
    Q_V ← tree vertices keyed g_t(v)+ĥ(v);  Q_E ← ∅
    loop:
        while best Q_V key ≤ best Q_E key:            # 4
            pop v; for near x: push edge (v,x) to Q_E # 5
        if Q_E empty: end batch
        (v,x) ← pop min-key edge from Q_E
        if key(v,x) ≥ c_best: end batch               # 6
        if g_t(v)+‖v−x‖ < g_t(x) and motion v→x free: # 7
            connect or rewire x under v; propagate    # 8
            push x to Q_V
            if g_t(goal) < c_best:                     # 9
                c_best ← g_t(goal)`}/>
            <T
                en={<ol>
                    <li>Prune first. An unconnected sample whose optimistic start-to-goal
                        cost <InlineMath math="\hat{g}(x) + \hat{h}(x)"/> is already at least{" "}
                        <InlineMath math="c_{\text{best}}"/> cannot improve the solution, so it
                        is dropped.</li>
                    <li>Draw the batch. Before any solution the samples are uniform. Once{" "}
                        <InlineMath math="c_{\text{best}} < \infty"/> they come from the informed
                        ellipse with foci at start and goal and major axis{" "}
                        <InlineMath math="c_{\text{best}}"/> (Gammell et al., 2014).</li>
                    <li>The connection radius is recomputed from the current sample count with
                        the PRM* formula, and the radius graph over all samples is
                        rebuilt.</li>
                    <li>The interleave rule. If a tree vertex's key{" "}
                        <InlineMath math="g_t(v) + \hat{h}(v)"/> is no larger than the best
                        queued edge, expanding it might produce an even cheaper edge. Expanding
                        it first keeps edges leaving <InlineMath math="Q_E"/> in increasing key
                        order.</li>
                    <li>Expanding a vertex enqueues its candidate edges: connections to nearby
                        unconnected samples, and rewirings of nearby tree vertices that{" "}
                        <InlineMath math="v"/> could reach more cheaply. Edges that cannot beat{" "}
                        <InlineMath math="c_{\text{best}}"/> even by the optimistic estimate{" "}
                        <InlineMath math="\hat{g}(v) + \hat{c}(v, x) + \hat{h}(x)"/> are not
                        enqueued.</li>
                    <li>Batch termination. Edges leave in key order, so if the best remaining
                        edge cannot beat <InlineMath math="c_{\text{best}}"/>, no other can. The
                        batch ends and the next one is drawn.</li>
                    <li>The lazy collision check. The edge is accepted only if it strictly
                        lowers the cost-to-come of <InlineMath math="x"/> <em>and</em> the
                        motion is free. A colliding edge is discarded, and{" "}
                        <InlineMath math="x"/> waits for another one.</li>
                    <li>An accepted edge connects a new sample or moves an existing vertex
                        under <InlineMath math="v"/>. The cost change is propagated down the
                        subtree of <InlineMath math="x"/> so that every descendant's{" "}
                        <InlineMath math="g_t"/> stays correct. <InlineMath math="x"/> then
                        re-enters <InlineMath math="Q_V"/> to be expanded.</li>
                    <li>When an accepted edge lowers the goal's cost-to-come,{" "}
                        <InlineMath math="c_{\text{best}}"/> is updated. It changes only here,
                        and only downward.</li>
                </ol>}
                ko={<ol>
                    <li>먼저 pruning한다. 아직 연결되지 않은 sample의 낙관적 시작–목표 비용{" "}
                        <InlineMath math="\hat{g}(x) + \hat{h}(x)"/>이 이미{" "}
                        <InlineMath math="c_{\text{best}}"/> 이상이면 해를 개선할 수 없으므로
                        버린다.</li>
                    <li>batch를 뽑는다. 해가 없을 때는 균일하게 뽑는다.{" "}
                        <InlineMath math="c_{\text{best}} < \infty"/>가 되면 시작과 goal을
                        초점으로 하고 장축 길이가 <InlineMath math="c_{\text{best}}"/>인 informed
                        타원에서 뽑는다(Gammell et al., 2014).</li>
                    <li>현재 sample 수로 연결 반경을 다시 계산하고(PRM* 공식), 모든 sample에 대한
                        radius graph를 다시 만든다.</li>
                    <li>두 큐를 번갈아 처리하는 규칙이다. 트리 vertex의 key{" "}
                        <InlineMath math="g_t(v) + \hat{h}(v)"/>가 큐의 최선 edge보다 크지
                        않으면, 그 vertex를 확장했을 때 더 싼 edge가 나올 수 있다. 그런 vertex를
                        먼저 확장해야 edge가 <InlineMath math="Q_E"/>에서 key가 커지는 순서로
                        나온다.</li>
                    <li>vertex를 확장하면 후보 edge가 큐에 들어간다. 가까운 미연결 sample로 가는
                        연결과, <InlineMath math="v"/>를 거치면 더 싸지는 가까운 트리 vertex의
                        rewire가 후보다. 낙관적 추정{" "}
                        <InlineMath math="\hat{g}(v) + \hat{c}(v, x) + \hat{h}(x)"/>으로도{" "}
                        <InlineMath math="c_{\text{best}}"/>보다 나을 수 없는 edge는 넣지
                        않는다.</li>
                    <li>batch 종료 조건이다. edge는 key 순서로 나오므로, 남은 최선 edge가{" "}
                        <InlineMath math="c_{\text{best}}"/>보다 나을 수 없으면 나머지도
                        마찬가지다. batch를 끝내고 다음 batch를 뽑는다.</li>
                    <li>lazy collision checking이다. <InlineMath math="x"/>의 cost-to-come을 실제로 낮추고{" "}
                        <em>동시에</em> 충돌이 없는 edge만 채택한다. 충돌하면 그 edge를
                        버리고 <InlineMath math="x"/>는 다른 edge를 기다린다.</li>
                    <li>채택한 edge는 새 sample을 연결하거나 기존 vertex를{" "}
                        <InlineMath math="v"/> 아래로 옮긴다. 바뀐 비용을{" "}
                        <InlineMath math="x"/>의 부분 트리에 전파해 모든 자손의{" "}
                        <InlineMath math="g_t"/>를 맞춘다. <InlineMath math="x"/>는 다시{" "}
                        <InlineMath math="Q_V"/>에 들어가 확장된다.</li>
                    <li>채택한 edge가 goal의 cost-to-come을 낮추면{" "}
                        <InlineMath math="c_{\text{best}}"/>를 갱신한다. 이 값은 여기서만
                        바뀌고, 항상 작아지는 쪽으로만 바뀐다.</li>
                </ol>}
            />
            <Proof title={t("Why BIT* is anytime: the incumbent never rises", "BIT*가 anytime인 이유: 최선 비용은 커지지 않는다")}>
                <T
                    en={<>
                        <p>
                            <strong>Assumptions.</strong> The best cost{" "}
                            <InlineMath math="c_{\text{best}}"/> starts at{" "}
                            <InlineMath math="\infty"/> and is written only in step 9, when an
                            accepted edge makes <InlineMath math="g_t(\text{goal})"/> strictly
                            smaller. An edge is accepted (step 7) only when it strictly lowers a
                            vertex's <InlineMath math="g_t"/> and its motion is collision-free.
                            A batch <em>adds</em> samples and edges. A tree edge is replaced only
                            by rewiring, which never raises a cost.
                        </p>
                        <p>
                            Let <InlineMath math="c_k"/> be the best cost at the end of batch{" "}
                            <InlineMath math="k"/>. Any write during batch{" "}
                            <InlineMath math="k+1"/> replaces it by some{" "}
                            <InlineMath math="g_t(\text{goal})"/> that passed the step-9 test, so
                        </p>
                        <BlockMath math="c_{k+1} \;=\; \min\bigl(c_k,\; \min_j g_t^{(j)}(\text{goal})\bigr) \;\le\; c_k,"/>
                        <Terms items={[
                            ["c_k", <>the best cost at the end of batch <InlineMath math="k"/></>],
                            ["c_{k+1}", <>the best cost at the end of the next batch</>],
                            ["g_t^{(j)}(\\text{goal})", <><strong>the new term</strong>: the goal's tree cost-to-come at the <InlineMath math="j"/>-th acceptance in batch <InlineMath math="k+1"/>, written only when it is below the current best cost</>],
                        ]}/>
                        <p>
                            where the inner <InlineMath math="\min"/> is over every acceptance in
                            the batch. The pruning in step 1 removes only samples with{" "}
                            <InlineMath math="\hat{g}(x) + \hat{h}(x) \ge c_{\text{best}}"/>, and
                            none of them can lie on a cheaper path.
                        </p>
                        <p>
                            <strong>Conclusion.</strong> The sequence{" "}
                            <InlineMath math="c_0 \ge c_1 \ge c_2 \ge \cdots"/> is
                            non-increasing, so stopping after any batch returns a path no worse
                            than every earlier one. This is the anytime property. With the
                            shrinking radius, the sequence also converges to the optimum almost
                            surely. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 최선 비용{" "}
                            <InlineMath math="c_{\text{best}}"/>는 <InlineMath math="\infty"/>에서
                            시작한다. 이 값은 스텝 9에서만, 채택된 edge가{" "}
                            <InlineMath math="g_t(\text{goal})"/>을 실제로 줄일 때만 갱신된다.
                            edge는 스텝 7에서 어떤 vertex의 <InlineMath math="g_t"/>를 실제로
                            낮추고 충돌이 없을 때만 채택된다. batch는 sample과 edge를{" "}
                            <em>더한다</em>. 트리 edge가 바뀌는 것은 rewire할 때뿐이고, 이때
                            비용이 커지는 일은 없다.
                        </p>
                        <p>
                            batch <InlineMath math="k"/>가 끝났을 때의 최선 비용을{" "}
                            <InlineMath math="c_k"/>라 하자. batch <InlineMath math="k+1"/>{" "}
                            도중의 갱신은 모두 스텝 9의 검사를 통과한{" "}
                            <InlineMath math="g_t(\text{goal})"/>로 값을 바꾸므로 다음이
                            성립한다.
                        </p>
                        <BlockMath math="c_{k+1} \;=\; \min\bigl(c_k,\; \min_j g_t^{(j)}(\text{goal})\bigr) \;\le\; c_k"/>
                        <Terms items={[
                            ["c_k", <>batch <InlineMath math="k"/>가 끝났을 때의 최선 비용</>],
                            ["c_{k+1}", <>다음 batch가 끝났을 때의 최선 비용</>],
                            ["g_t^{(j)}(\\text{goal})", <><strong>새로 추가된 항</strong>: batch <InlineMath math="k+1"/>에서 <InlineMath math="j"/>번째로 edge를 채택했을 때 goal의 트리 cost-to-come. 현재 최선 비용보다 낮을 때만 기록된다</>],
                        ]}/>
                        <p>
                            안쪽 <InlineMath math="\min"/>은 batch 안의 모든 채택에 대해 취한다.
                            스텝 1의 pruning은{" "}
                            <InlineMath math="\hat{g}(x) + \hat{h}(x) \ge c_{\text{best}}"/>인
                            sample만 지운다. 이런 sample은 더 싼 경로 위에 있을 수 없다.
                        </p>
                        <p>
                            <strong>결론.</strong> 수열{" "}
                            <InlineMath math="c_0 \ge c_1 \ge c_2 \ge \cdots"/>은 증가하지
                            않는다. 따라서 어느 batch 뒤에 멈춰도 그 이전보다 나쁘지 않은 경로를
                            얻는다. 이것이 anytime 성질이다. 줄어드는 반경을 쓰면 이 수열은 거의
                            확실히 최적으로 수렴한다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox runs BIT* through a field of nine pillars and lets you add
                    batches one at a time. The first batch already returns a path with some
                    bends. Each further batch adds informed samples, and the path shortens
                    until it hugs the pillar corners. Informed RRT* runs on the same sample
                    budget for comparison and has often not found a path yet, because BIT*'s
                    edge queue reaches the goal with far fewer samples. The replay below is the
                    repository demo on the benchmark maps.
                </p>}
                ko={<p>
                    sandbox는 기둥 아홉 개가 있는 맵에서 BIT*를 돌리고, batch를 하나씩 늘릴 수
                    있다. 첫 batch만으로도 조금 꺾인 경로가 나온다. batch를 더하면 informed sample이
                    추가되고, 경로는 기둥 모서리에 붙을 만큼 짧아진다. 비교를 위해 같은 sample
                    예산으로 Informed RRT*도 돌린다. 이쪽은 아직 경로를 못 찾은 경우가 많다.
                    BIT*는 edge 큐 덕분에 훨씬 적은 sample로 goal에 닿는다. 아래 replay는 벤치마크
                    맵에서 돌린 저장소 demo다.
                </p>}
            />
            <BitStarSandbox/>
            <TraceReplay algo="bit_star" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's BIT* demo. Informed batches are drawn, then the edge queue connects edges in cost order and the goal cost drops batch by batch",
                "저장소 BIT* demo의 trace. informed batch를 뽑은 뒤 edge 큐가 cost 순으로 edge를 잇고, batch마다 goal 비용이 내려간다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The informed ellipse and the shrinking-radius graph are shared with the
                    other batch planners. The BIT* file contains the two-queue loop, with one
                    lazy collision check per dequeued edge. The full source follows.
                </p>}
                ko={<p>
                    informed 타원과 줄어드는 radius graph는 다른 batch planner들과 공유한다. BIT*
                    파일에는 두 큐를 돌리는 루프가 있고, 꺼낸 edge마다 collision checking을 lazy하게 한 번
                    한다. 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/bit_star.py",
                            code: bitStarPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/bit_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/bit_star.cpp",
                            code: bitStarCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/bit_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete BIT* implementation, embedded from the repository sources",
                    "BIT* 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    J. D. Gammell, S. S. Srinivasa, T. D. Barfoot,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2015.7139620" target="_blank"
                       rel="noopener noreferrer">
                        <em>Batch Informed Trees (BIT*): Sampling-based Optimal Planning via the
                            Heuristically Guided Search of Implicit Random Geometric Graphs</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation (ICRA), 2015.
                </li>
                <li>
                    J. D. Gammell, T. D. Barfoot, S. S. Srinivasa,{" "}
                    <a href="https://doi.org/10.1177/0278364919890396" target="_blank"
                       rel="noopener noreferrer">
                        <em>Batch Informed Trees (BIT*): Informed Asymptotically Optimal
                            Anytime Search</em>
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

export default BitStar
