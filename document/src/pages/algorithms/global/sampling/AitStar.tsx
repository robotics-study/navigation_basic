import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import AitStarSandbox from "../../../../components/panels/global/ait_star/AitStarSandbox";
import aitStarPy from "../../../../../../python/navigation/global_planning/sampling/ait_star.py?raw";
import aitStarCpp from "../../../../../../cpp/src/global_planning/sampling/ait_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const AitStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    BIT* orders its edge queue by <InlineMath math="g + \hat h"/>, where{" "}
                    <InlineMath math="\hat h(x) = \lVert x - x_{\text{goal}} \rVert"/> is the
                    straight-line distance to the goal. That estimate ignores obstacles. When a wall
                    sits between a state and the goal, it points through the wall and draws the
                    search toward it. AIT* (Strub &amp; Gammell, 2020) keeps the batch sampling of
                    BIT* and replaces the heuristic with a cost-to-go computed by a{" "}
                    <em>reverse search over the same sample graph</em> the forward search explores,
                    so the estimate follows detours around obstacles. Every edge the forward search
                    finds blocked is reported back to the reverse search, and the heuristic becomes
                    more accurate as obstacles are discovered.
                </p>}
                ko={<p>
                    BIT*는 edge 큐를 <InlineMath math="g + \hat h"/>로 정렬한다. 여기서{" "}
                    <InlineMath math="\hat h(x) = \lVert x - x_{\text{goal}} \rVert"/>는 goal까지의
                    직선거리다. 이 추정은 장애물을 고려하지 않는다. 상태와 goal 사이에 벽이 있으면
                    벽을 관통하는 거리를 내놓고, 탐색도 벽 쪽으로 쏠린다. AIT*(Strub &amp; Gammell,
                    2020)는 BIT*의 batch sampling을 유지하고 heuristic을 바꾼다. forward search가 쓰는
                    것과 같은 sample 그래프 위에서 <em>reverse search</em>를 돌려 cost-to-go를 계산하므로
                    장애물을 우회하는 비용이 추정에 반영된다. forward search에서 막힌 것으로 드러난 edge는
                    reverse search에 다시 반영되고, 장애물이 발견될수록 heuristic이 정확해진다.
                </p>}
            />

            <h2>{t("From a Straight Line to a Reverse Search", "직선에서 reverse search로")}</h2>
            <T
                en={<>
                    <p>
                        A heuristic guides A* well when it is close to the true cost-to-go. The
                        straight-line estimate is admissible, so it does not break optimality, but
                        near obstacles it is loose. It reports the distance through the wall while
                        the real path goes around. AIT* computes a tighter estimate with a{" "}
                        <strong>lazy reverse search</strong>. In this implementation that is a
                        Dijkstra from the goal over the current random geometric graph (RGG), so the
                        estimate <InlineMath math="\hat h(x)"/> follows the connectivity of the graph
                        instead of a straight line.
                    </p>
                    <p>
                        The reverse search is <em>optimistic</em>: it does not collision-check its
                        edges. Validating them is left to the forward search, which checks each edge
                        as it relaxes it. An edge found <strong>invalid</strong> is recorded once and
                        permanently excluded from the graph the reverse search runs over, so in the
                        next batch the reverse heuristic routes around the newly discovered obstacle.
                        This feedback from the forward search to the heuristic is the{" "}
                        <em>adaptive</em> part of AIT* (Strub &amp; Gammell, 2020).
                    </p>
                    <p>
                        This repository simplifies how the searches are updated. The original
                        algorithm uses an incremental reverse search (LPA*-based) that repairs its
                        tree whenever an invalid edge is found, within the same batch. Here each batch
                        recomputes the reverse heuristic and the forward tree from scratch over all
                        accumulated samples. The incremental reuse is lost, but the forward search is
                        still guided by an obstacle-aware reverse heuristic that adapts to the invalid
                        edges found so far.
                    </p>
                </>}
                ko={<>
                    <p>
                        heuristic이 실제 cost-to-go에 가까울수록 A*를 잘 이끈다. 직선거리 추정은
                        admissible이라 최적성을 깨지는 않지만 장애물 근처에서는 느슨하다. 실제 경로는
                        벽을 돌아가는데 벽을 관통하는 거리를 내놓기 때문이다. AIT*는{" "}
                        <strong>lazy reverse search</strong>로 더 tight한 추정을 만든다. 이 구현에서는 현재
                        random geometric graph(RGG) 위에서 goal을 시작점으로 Dijkstra를 돌린다. 그래서{" "}
                        <InlineMath math="\hat h(x)"/>는 직선이 아니라 그래프의 연결 관계를 따른 비용이
                        된다.
                    </p>
                    <p>
                        reverse search는 <em>낙관적</em>이다. edge의 collision checking을 하지 않고, 검증은 forward search에
                        맡긴다. forward search는 edge를 relax할 때마다 collision checking을 한다.{" "}
                        <strong>무효</strong>로 드러난 edge는 한 번 기록되면 reverse search가 쓰는 그래프에서
                        계속 제외된다. 그래서 다음 batch의 reverse heuristic은 새로 발견된 장애물을 우회한다.
                        forward search의 결과가 heuristic에 반영되는 이 과정이 AIT*의 <em>adaptive</em>한
                        부분이다(Strub &amp; Gammell, 2020).
                    </p>
                    <p>
                        이 저장소는 탐색을 갱신하는 방식을 단순화했다. 원 알고리즘은 LPA* 기반의 incremental
                        reverse search를 써서, 무효 edge가 발견되면 같은 batch 안에서 reverse 트리를 고친다.
                        여기서는 batch마다 reverse heuristic과 forward 트리를 누적된 전체 sample 위에서 처음부터
                        다시 계산한다. 이전 계산을 재사용하는 이점은 없지만, 지금까지 발견한 무효 edge가
                        반영된 reverse heuristic으로 forward search를 이끈다는 점은 같다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Almost-surely asymptotically optimal</strong>: with the RGG
                        radius <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/> above the
                        threshold, the returned cost converges to the optimum as{" "}
                        <InlineMath math="n \to \infty"/>. This is the same guarantee as BIT*.</li>
                    <li><strong>Probabilistically complete</strong> and <strong>anytime</strong>:
                        the best cost found so far never increases, and the informed ellipse
                        restricts later samples to the region that can still improve it. The
                        radius shrinks between batches, so the last batch's tree can hold a
                        longer path than an earlier one. The best path is therefore stored and
                        returned.</li>
                    <li><strong>Obstacle-aware heuristic</strong>: the reverse-graph estimate
                        follows detours around walls, so where an obstacle blocks the direct line
                        it is tighter than the straight-line distance. The demo shows both values.</li>
                    <li><strong>Admissible</strong>: the reverse search runs over a graph that
                        still contains every collision-free edge, so it never overestimates and
                        the forward search stays optimal on the validated graph.</li>
                    <li><strong>Adaptive</strong>: invalid edges persist across batches and are
                        removed from the reverse graph, which raises the heuristic toward the true
                        cost-to-go.</li>
                    <li><strong>Cost</strong>: per batch, a reverse Dijkstra and a forward A*,
                        each <InlineMath math="O(m \log n)"/> over the{" "}
                        <InlineMath math="m = \Theta(n \log n)"/> radius-graph edges. Building the
                        radius graph by brute force takes <InlineMath math="O(n^2)"/> distance
                        computations, and each batch recomputes both searches without reusing the
                        previous batch's work.</li>
                </ul>}
                ko={<ul>
                    <li><strong>거의 확실히 asymptotically optimal</strong>: RGG 반경{" "}
                        <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/>의 계수가 threshold보다 크면{" "}
                        <InlineMath math="n \to \infty"/>에서 반환 비용이 최적으로 수렴한다. BIT*와 같은
                        보장이다.</li>
                    <li><strong>probabilistically complete</strong>, <strong>anytime</strong>: 지금까지 찾은 최선 비용은
                        늘지 않고, informed 타원이 이후 sample을 해를 개선할 수 있는 영역으로 제한한다. batch마다
                        반경이 줄어들기 때문에 마지막 batch의 트리에는 이전보다 긴 경로가 남을 수 있다.
                        그래서 최선 경로를 따로 보관했다가 반환한다.</li>
                    <li><strong>장애물을 반영하는 heuristic</strong>: reverse 그래프 추정은 벽을 돌아가는
                        비용을 담으므로, 장애물이 직선을 막는 곳에서는 직선거리보다 tight하다. demo에서
                        두 값을 함께 보여 준다.</li>
                    <li><strong>Admissible</strong>: reverse search가 도는 그래프에는 충돌 없는 edge가 모두
                        남아 있어 과대평가하지 않는다. 그래서 forward search는 검증된 그래프 위에서 최적이다.</li>
                    <li><strong>Adaptive</strong>: 무효 edge는 batch가 바뀌어도 남아 reverse 그래프에서
                        제외된다. 그만큼 heuristic이 실제 cost-to-go 쪽으로 올라간다.</li>
                    <li><strong>비용</strong>: batch마다 reverse Dijkstra와 forward A*가 각각{" "}
                        <InlineMath math="m = \Theta(n \log n)"/>개의 radius graph edge 위에서{" "}
                        <InlineMath math="O(m \log n)"/>이다. radius graph는 모든 쌍을 비교해 만들므로{" "}
                        <InlineMath math="O(n^2)"/>번의 거리 계산이 들고, 두 탐색은 이전 batch의 결과를
                        재사용하지 않고 매번 다시 계산한다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Three things persist across batches: the growing sample array, the best cost{" "}
                    <InlineMath math="c_{\text{best}}"/> (which sets the informed ellipse) with its
                    path, and the set of edges already found invalid. Each batch draws samples, builds the radius
                    graph, runs the reverse search to get the heuristic, then runs a forward A* that
                    extends the tree and validates edges. The invalid edges found by the forward
                    search are used in the next batch's reverse search.
                </p>}
                ko={<p>
                    batch 사이에 유지되는 상태는 세 가지다. 계속 늘어나는 sample 배열, informed 타원을 정하는
                    최선 비용 <InlineMath math="c_{\text{best}}"/>와 그 경로, 무효로 드러난 edge 집합이다. batch마다
                    sample을 뽑아 radius graph를 만들고, reverse search로 heuristic을 얻은 뒤, forward A*로
                    트리를 넓히면서 edge를 검증한다. forward search가 찾은 무효 edge는 다음 batch의 reverse
                    search에 쓰인다.
                </p>}
            />
            <Pseudocode code={`V ← [start, goal];  E_inv ← ∅;  c_best ← ∞
for each batch:
    V ← V + m samples (informed ellipse once c_best < ∞)   # 1
    r ← γ · (log |V| / |V|)^(1/d);  build RGG neighbors     # 2
    ĥ ← reverse Dijkstra from goal over (RGG minus E_inv)  # 3
    forward A* from start, key g[v] + ĥ[v]:                # 4
        pop cheapest v
        for each neighbor x of v:
            if (v, x) ∈ E_inv: continue                     # 5
            if motion v → x collides:                       # 6
                add (v, x) to E_inv;  continue
            relax g[x] through v
            if x = goal and improved: c_best ← g[goal]      # 7
return best path to goal across all batches`}/>
            <T
                en={<ol>
                    <li>Grow the graph. Before a solution exists the samples are uniform. After
                        that they are drawn from the informed ellipse with foci at the start and
                        goal and major-axis length <InlineMath math="c_{\text{best}}"/>, as in
                        Informed RRT* and BIT*.</li>
                    <li>Compute the RGG radius once per batch from the current sample count, with
                        the same formula as PRM*, FMT*, and BIT*.</li>
                    <li>Run Dijkstra from the goal over the RGG without the known-invalid edges,
                        with <em>no</em> collision checks. The resulting{" "}
                        <InlineMath math="\hat h(x)"/> is the graph cost-to-go, which already
                        avoids the obstacles discovered so far.</li>
                    <li>Run a forward A* keyed on <InlineMath math="g + \hat h"/>. Because{" "}
                        <InlineMath math="\hat h"/> accounts for known obstacles, the search
                        follows the detour instead of heading into the wall.</li>
                    <li>Edges already known invalid are skipped. This is the same set the reverse
                        search excludes.</li>
                    <li>Validate lazily. The forward search collision-checks each edge it would
                        relax. An invalid edge is added to the persistent set, so the next batch's
                        reverse search routes around it.</li>
                    <li>Reaching the goal at a lower cost updates the best cost, which shrinks
                        the informed ellipse for the next batch's samples.</li>
                </ol>}
                ko={<ol>
                    <li>그래프를 키운다. 해가 없을 때는 sample을 균일하게 뽑고, 해가 생기면 start와 goal을
                        초점으로 하고 장축 길이가 <InlineMath math="c_{\text{best}}"/>인 informed
                        타원에서 뽑는다. Informed RRT*, BIT*와 같은 방식이다.</li>
                    <li>RGG 반경을 batch마다 현재 sample 수로 한 번 계산한다. PRM*, FMT*, BIT*와 같은
                        공식이다.</li>
                    <li>무효로 알려진 edge를 뺀 RGG 위에서 goal부터 Dijkstra를 돌린다. collision checking은 하지{" "}
                        <em>않는다</em>. 이렇게 얻은 <InlineMath math="\hat h(x)"/>는 지금까지 발견한
                        장애물을 우회하는 그래프 cost-to-go다.</li>
                    <li><InlineMath math="g + \hat h"/>를 key로 forward A*를 돌린다.{" "}
                        <InlineMath math="\hat h"/>에 알려진 장애물이 반영되어 있어, 탐색이 벽으로 향하지
                        않고 우회로를 따라간다.</li>
                    <li>이미 무효로 아는 edge는 건너뛴다. reverse search에서 제외하는 것과 같은 집합이다.</li>
                    <li>edge를 lazy하게 검증한다. forward search는 relax하려는 edge마다 collision checking을 하고, 무효면
                        유지되는 집합에 넣는다. 다음 batch의 reverse search는 그 edge를 우회한다.</li>
                    <li>더 낮은 비용으로 goal에 닿으면 최선 비용을 갱신한다. 다음 batch의 sample을 뽑을
                        informed 타원이 그만큼 줄어든다.</li>
                </ol>}
            />
            <Proof title={t(
                "Why the reverse heuristic keeps the forward search optimal",
                "reverse heuristic이 forward search를 최적으로 유지하는 이유",
            )}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> The reverse heuristic never overestimates the
                            true cost-to-go over the collision-free sample graph, so A* keyed on{" "}
                            <InlineMath math="g + \hat h"/> returns that graph's optimal cost.
                        </p>
                        <p>
                            <strong>Assumptions.</strong> Let <InlineMath math="G_{\text{free}}"/>{" "}
                            be the sample graph keeping only collision-free RGG edges, and{" "}
                            <InlineMath math="G_{\text{rev}}"/> the graph the reverse search runs
                            over: the RGG minus the edges already found invalid. A collision-free
                            edge is never found invalid, so it is never removed. Hence
                        </p>
                        <BlockMath math="\Pi_{\text{free}}(x) \subseteq \Pi_{\text{rev}}(x),"/>
                        <Terms items={[
                            ["\\Pi_{\\text{free}}(x)", <>set of paths from <InlineMath math="x"/> to the goal in <InlineMath math="G_{\text{free}}"/> (collision-free edges only)</>],
                            ["\\Pi_{\\text{rev}}(x)", <>set of paths from <InlineMath math="x"/> to the goal in <InlineMath math="G_{\text{rev}}"/>, <strong>the reverse-search graph</strong>, which still contains every not-yet-invalidated edge</>],
                        ]}/>
                        <p>
                            because removing only invalid edges cannot delete a collision-free
                            path. Minimizing a path cost over a superset can only lower the
                            minimum, so
                        </p>
                        <BlockMath math="\hat h(x) \;=\; \min_{\pi \in \Pi_{\text{rev}}(x)} \operatorname{cost}(\pi) \;\le\; \min_{\pi \in \Pi_{\text{free}}(x)} \operatorname{cost}(\pi) \;=\; c^*(x)."/>
                        <Terms items={[
                            ["\\hat h(x)", <>reverse-search estimate at <InlineMath math="x"/>: the shortest path cost in <InlineMath math="G_{\text{rev}}"/></>],
                            ["\\operatorname{cost}(\\pi)", <>summed Euclidean length of the edges of path <InlineMath math="\pi"/></>],
                            ["c^*(x)", <><strong>the true cost-to-go</strong>: the shortest collision-free path cost from <InlineMath math="x"/> to the goal over the samples</>],
                        ]}/>
                        <p>
                                <strong>Conclusion.</strong> <InlineMath math="\hat h \le c^*"/> is
                                the definition of admissibility, so the forward A* returns the optimal
                                cost over <InlineMath math="G_{\text{free}}"/>. For a fixed sample
                                graph, each newly found invalid edge moves{" "}
                                <InlineMath math="G_{\text{rev}}"/> closer to{" "}
                                <InlineMath math="G_{\text{free}}"/> and can only raise{" "}
                                <InlineMath math="\hat h"/> toward <InlineMath math="c^*"/>, so the
                                estimate gets tighter while staying admissible.{" "}
                                <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                                <strong>주장.</strong> reverse heuristic은 충돌 없는 sample 그래프 위의 실제
                                cost-to-go를 과대평가하지 않는다. 그래서 <InlineMath math="g + \hat h"/>를
                                key로 쓰는 A*는 그 그래프의 최적 비용을 반환한다.
                        </p>
                        <p>
                                <strong>가정.</strong> <InlineMath math="G_{\text{free}}"/>는 RGG에서 충돌
                                없는 edge만 남긴 sample 그래프이고, <InlineMath math="G_{\text{rev}}"/>는
                                reverse search가 도는 그래프, 곧 RGG에서 무효로 드러난 edge를 뺀 것이다. 충돌
                                없는 edge는 무효로 판정되지 않으므로 제거되지 않는다. 따라서
                        </p>
                        <BlockMath math="\Pi_{\text{free}}(x) \subseteq \Pi_{\text{rev}}(x),"/>
                        <Terms items={[
                            ["\\Pi_{\\text{free}}(x)", <><InlineMath math="G_{\text{free}}"/>에서 <InlineMath math="x"/>부터 goal까지의 경로 집합 (충돌 없는 edge만)</>],
                            ["\\Pi_{\\text{rev}}(x)", <><InlineMath math="G_{\text{rev}}"/>에서 <InlineMath math="x"/>부터 goal까지의 경로 집합. <strong>reverse search 그래프</strong>에는 아직 무효로 드러나지 않은 edge가 모두 들어 있다</>],
                        ]}/>
                        <p>
                                무효 edge만 지우면 충돌 없는 경로는 없어지지 않기 때문이다. 더
                                큰 집합 위에서 최소화하면 최솟값은 같거나 작아지므로
                        </p>
                        <BlockMath math="\hat h(x) \;=\; \min_{\pi \in \Pi_{\text{rev}}(x)} \operatorname{cost}(\pi) \;\le\; \min_{\pi \in \Pi_{\text{free}}(x)} \operatorname{cost}(\pi) \;=\; c^*(x)."/>
                        <Terms items={[
                            ["\\hat h(x)", <><InlineMath math="x"/>에서의 reverse search 추정. <InlineMath math="G_{\text{rev}}"/> 위 최단 경로 비용이다</>],
                            ["\\operatorname{cost}(\\pi)", <>경로 <InlineMath math="\pi"/>를 이루는 edge의 유클리드 길이 합</>],
                            ["c^*(x)", <><strong>실제 cost-to-go</strong>. sample 그래프에서 <InlineMath math="x"/>부터 goal까지 충돌 없는 최단 경로 비용이다</>],
                        ]}/>
                        <p>
                                <strong>결론.</strong> <InlineMath math="\hat h \le c^*"/>는
                                admissibility의 정의이므로 forward A*는 <InlineMath math="G_{\text{free}}"/>{" "}
                                위의 최적 비용을 반환한다. sample 그래프가 고정되어 있으면, 무효 edge가 새로
                                발견될 때마다 <InlineMath math="G_{\text{rev}}"/>가{" "}
                                <InlineMath math="G_{\text{free}}"/>에 가까워지고{" "}
                                <InlineMath math="\hat h"/>는 <InlineMath math="c^*"/> 쪽으로 오르기만 한다.
                                추정은 점점 tight해지면서도 admissible로 남는다.{" "}
                                <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox runs AIT* on a map with a thick wall and a single gate at the top.
                    It prints two cost-to-go estimates for the start. The straight-line heuristic
                    passes through the wall and underestimates the cost. AIT*'s reverse-graph
                    heuristic goes through the gate and stays close to the cost of the path found.
                    The estimate changes as batches are added, and the path changes when a
                    shorter one is found. Erase the wall and
                    the two estimates become nearly equal, because nothing blocks the direct
                    line. The replay below shows the repository demo on the benchmark maps.
                </p>}
                ko={<p>
                    sandbox는 위쪽에만 문이 난 두꺼운 벽이 있는 맵에서 AIT*를 돌리고, 시작점의
                    cost-to-go 추정 두 개를 표시한다. 직선거리 heuristic은 벽을 관통하므로 비용을 낮게
                    잡는다. AIT*의 reverse 그래프 heuristic은 문을 지나는 비용이라 실제로 찾은 경로 비용에
                    가깝다. batch를 늘리면 추정이 바뀌고, 더 짧은 경로를 찾으면 경로도 바뀐다. 벽을 지우면 직선을 막는 것이 없어 두
                    추정이 거의 같아진다. 아래 replay는 벤치마크 맵에서 저장소 demo를 실행한 기록이다.
                </p>}
            />
            <AitStarSandbox/>
            <TraceReplay algo="ait_star" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's AIT* demo. Each batch draws informed samples, a reverse search builds the obstacle-aware heuristic, and the forward search extends the tree while validating edges",
                "저장소 AIT* demo의 trace. batch마다 informed sample을 뽑고, reverse search로 heuristic을 만든 뒤, forward search가 edge를 검증하면서 트리를 넓힌다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The informed sampler, the shrinking radius, and the radius graph are shared with
                    the other batch planners. The AIT* file contains the reverse search, the forward
                    A* with lazy validation, and the persistent invalid-edge set. The full source
                    follows.
                </p>}
                ko={<p>
                    informed sampling, 줄어드는 반경, radius graph는 다른 batch planner들과 공유한다.
                    AIT* 파일에는 reverse search, edge를 lazy하게 검증하는 forward A*, batch 사이에 유지되는 무효
                    edge 집합이 들어 있다. 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/ait_star.py",
                            code: aitStarPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/ait_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/ait_star.cpp",
                            code: aitStarCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/ait_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete AIT* implementation, embedded from the repository sources",
                    "AIT* 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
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
                    M. P. Strub, J. D. Gammell,{" "}
                    <a href="https://doi.org/10.1177/02783649211069572" target="_blank"
                       rel="noopener noreferrer">
                        <em>Adaptively Informed Trees (AIT*) and Effort Informed Trees (EIT*):
                            Asymmetric bidirectional sampling-based path planning</em>
                    </a>,
                    The International Journal of Robotics Research, 2022.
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

export default AitStar
