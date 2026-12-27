import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import AbitStarSandbox from "../../../../components/panels/global/abit_star/AbitStarSandbox";
import abitStarPy from "../../../../../../python/navigation/global_planning/sampling/abit_star.py?raw";
import abitStarCpp from "../../../../../../cpp/src/global_planning/sampling/abit_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const AbitStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    BIT* processes the edges of a batch strictly in order of an admissible cost
                    estimate. The first solution it reports is therefore close to the best the
                    current samples allow, but reaching it can mean working through many edges
                    that make little progress toward the goal. ABIT* (Strub &amp; Gammell, 2020)
                    keeps BIT*'s search and adds two factors. <em>Inflation</em> of the heuristic
                    drives early batches greedily to a first solution. <em>Truncation</em> ends a
                    batch once the remaining edges can no longer improve the solution much. Both
                    factors decrease to 1 over the batches, so the last batch is plain BIT* and
                    asymptotic optimality is kept.
                </p>}
                ko={<p>
                    BIT*는 batch의 edge를 admissible 비용 추정 순서대로 처리한다. 그래서 처음
                    내놓는 해가 현재 sample로 얻을 수 있는 최선에 가깝다. 대신 거기까지 가는 동안
                    goal에 별로 가까워지지 않는 edge도 많이 처리해야 할 수 있다. ABIT*(Strub
                    &amp; Gammell, 2020)는 BIT*의 탐색에 계수 두 개를 더한다.{" "}
                    <em>inflation</em>은 heuristic을 inflate해 초반 batch가 greedy하게 첫 해를 찾게
                    한다. <em>truncation</em>은 남은 edge가 해를 크게 개선할 수 없을 때 batch를
                    일찍 끝낸다. 두 계수는 batch가 진행되면서 1로 줄어든다. 마지막 batch는 BIT*와
                    같아지고 asymptotic optimality도 유지된다.
                </p>}
            />

            <h2>{t("Inflation and Truncation", "inflation과 truncation")}</h2>
            <T
                en={<>
                    <p>
                        BIT* orders its edge queue by a lower bound on the solution through
                        each edge. The bound adds up the tree cost-to-come{" "}
                        <InlineMath math="g_T(v)"/> of the edge's start, the edge length, and an
                        admissible estimate <InlineMath math="\hat h(x)"/> of the cost from the
                        far end to the goal. Admissible means <em>never an overestimate</em>.
                        Because of this, BIT* has to process every edge with a smaller bound
                        before it settles on a solution.
                    </p>
                    <p>
                        The <strong>inflation</strong> factor relaxes this. ABIT* multiplies
                        the cost-to-go term by <InlineMath math="\varepsilon_{\text{infl}} \ge 1"/>{" "}
                        in the queue key only, so edges that lead toward the goal move to the
                        front. It is the weighted-A*/ARA* idea (Likhachev, Gordon &amp; Thrun,
                        2003) applied to BIT*'s implicit graph. An early batch reaches a first
                        solution after far fewer edges, but that solution may cost more than the
                        optimum by up to a bounded factor.
                    </p>
                    <p>
                        The <strong>truncation</strong> factor cuts the end of a batch. Suppose
                        the current solution costs <InlineMath math="c_{\text{best}}"/>. An edge
                        whose admissible estimate is at least{" "}
                        <InlineMath math="c_{\text{best}} / \varepsilon_{\text{trunc}}"/> can
                        improve it by at most a factor of{" "}
                        <InlineMath math="\varepsilon_{\text{trunc}}"/>, yet testing it still
                        takes a full collision check. ABIT* stops the batch when it dequeues such
                        an edge. Over the batches,{" "}
                        <InlineMath math="\varepsilon_{\text{infl}}"/> decreases to its final
                        value and <InlineMath math="\varepsilon_{\text{trunc}}"/> to 1. The
                        search starts greedy and cheap, and ends with BIT*'s admissible order.
                    </p>
                </>}
                ko={<>
                    <p>
                        BIT*는 각 edge를 지나는 해의 하한으로 edge 큐를 정렬한다. 하한은 edge
                        시작점의 트리 cost-to-come <InlineMath math="g_T(v)"/>, edge 길이, edge
                        끝점에서 goal까지의 admissible 추정 <InlineMath math="\hat h(x)"/>를
                        더한 값이다. admissible은 <em>과대평가하지 않는다</em>는 뜻이다. 그래서
                        BIT*는 하한이 더 작은 edge를 모두 처리한 뒤에야 해를 확정한다.
                    </p>
                    <p>
                        <strong>inflation</strong> 계수는 이 조건을 완화한다. ABIT*는 큐
                        키에서만 cost-to-go 항에{" "}
                        <InlineMath math="\varepsilon_{\text{infl}} \ge 1"/>을 곱해, goal로
                        향하는 edge가 앞에 오게 한다. weighted-A*/ARA*의 방법(Likhachev, Gordon
                        &amp; Thrun, 2003)을 BIT*의 implicit 그래프에 적용한 것이다. 초반 batch는
                        훨씬 적은 edge만 처리하고 첫 해를 찾는다. 대신 그 해의 비용은 최적보다
                        정해진 배수까지 클 수 있다.
                    </p>
                    <p>
                        <strong>truncation</strong> 계수는 batch의 뒷부분을 잘라 낸다. 현재 해의
                        비용이 <InlineMath math="c_{\text{best}}"/>라 하자. admissible 추정이{" "}
                        <InlineMath math="c_{\text{best}} / \varepsilon_{\text{trunc}}"/> 이상인
                        edge는 비용을 많아야 <InlineMath math="\varepsilon_{\text{trunc}}"/>배
                        줄일 수 있는데, collision checking은 똑같이 한 번 해야 한다. ABIT*는 이런 edge를
                        꺼내면 batch를 끝낸다. batch가 진행되면{" "}
                        <InlineMath math="\varepsilon_{\text{infl}}"/>은 최종값으로,{" "}
                        <InlineMath math="\varepsilon_{\text{trunc}}"/>는 1로 줄어든다. 탐색은
                        greedy하고 싸게 시작해서 BIT*의 admissible 순서로 끝난다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Almost-sure asymptotic optimality</strong>: the acceptance
                        tests are never inflated, and the last batch runs at{" "}
                        <InlineMath math="\varepsilon_{\text{infl}} = \varepsilon_{\text{trunc}} = 1"/>.
                        ABIT* then reduces to BIT* and inherits its convergence as{" "}
                        <InlineMath math="n \to \infty"/>.</li>
                    <li><strong>Anytime with a bounded gap</strong>: the solution at the end of
                        a batch costs at most{" "}
                        <InlineMath math="\varepsilon_{\text{infl}} \cdot \varepsilon_{\text{trunc}}"/>{" "}
                        times the optimum on that batch's graph. The gap closes as the factors
                        decrease.</li>
                    <li><strong>Faster first solution</strong>: the inflated key reaches a first
                        feasible path after far fewer edges than BIT*'s admissible order.</li>
                    <li><strong>Fewer collision checks per batch</strong>: truncation skips the
                        checks on edges that cannot bring the cost below{" "}
                        <InlineMath math="c_{\text{best}} / \varepsilon_{\text{trunc}}"/>. The
                        sandbox shows the resulting edge counts.</li>
                    <li><strong>Informed sampling</strong>: as in BIT* and Informed RRT*, once a
                        solution exists new samples come only from the start–goal ellipse of
                        cost <InlineMath math="c_{\text{best}}"/>. Samples that can no longer
                        improve it are pruned before each batch.</li>
                    <li><strong>Cost</strong>: the search is BIT*'s heap-driven search over the{" "}
                        <InlineMath math="\Theta(n \log n)"/> radius-graph edges. This
                        repository rebuilds the radius graph in every batch with{" "}
                        <InlineMath math="O(n^2)"/> distance checks.</li>
                </ul>}
                ko={<ul>
                    <li><strong>거의 확실한 asymptotic optimality</strong>: 채택 검사에는 inflation을
                        쓰지 않고, 마지막 batch는{" "}
                        <InlineMath math="\varepsilon_{\text{infl}} = \varepsilon_{\text{trunc}} = 1"/>로
                        돈다. 이때 ABIT*는 BIT*와 같아지므로{" "}
                        <InlineMath math="n \to \infty"/>에서의 수렴 성질도 그대로 갖는다.</li>
                    <li><strong>차이의 상한이 있는 anytime</strong>: 한 batch가 끝났을 때 해의 비용은
                        그 batch 그래프의 최적보다 많아야{" "}
                        <InlineMath math="\varepsilon_{\text{infl}} \cdot \varepsilon_{\text{trunc}}"/>배
                        크다. 계수가 줄면서 차이도 작아진다.</li>
                    <li><strong>더 빠른 첫 해</strong>: inflated key를 쓰면 BIT*의 admissible
                        순서보다 훨씬 적은 edge만 처리하고 첫 실행 가능 경로를 찾는다.</li>
                    <li><strong>batch당 collision checking이 적다</strong>: truncation은 비용을{" "}
                        <InlineMath math="c_{\text{best}} / \varepsilon_{\text{trunc}}"/> 아래로
                        낮출 수 없는 edge의 검사를 건너뛴다. 그 결과로 줄어든 edge 수를
                        sandbox에서 볼 수 있다.</li>
                    <li><strong>Informed sample</strong>: BIT*·Informed RRT*처럼, 해가 생기면 새
                        sample은 비용 <InlineMath math="c_{\text{best}}"/>의 start–goal 타원
                        안에서만 뽑는다. 해를 더 개선할 수 없는 sample은 batch를 시작하기 전에
                        버린다.</li>
                    <li><strong>비용</strong>: edge가 <InlineMath math="\Theta(n \log n)"/>개인
                        radius graph 위에서 BIT*와 같은 heap 기반 탐색을 한다. 이 저장소는 batch마다{" "}
                        <InlineMath math="O(n^2)"/> 거리 계산으로 radius graph를 다시 만든다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Each batch draws informed samples, rebuilds the radius graph, and runs
                    BIT*'s vertex and edge queues. Every queue key multiplies its cost-to-go
                    term by <InlineMath math="\varepsilon_{\text{infl}}"/>. The edge loop stops
                    early when a dequeued edge can no longer beat{" "}
                    <InlineMath math="c_{\text{best}} / \varepsilon_{\text{trunc}}"/>. The
                    enqueue and accept tests use the <em>un-inflated</em> estimate, so
                    inflation changes the order of work but never lets in a worse edge.
                </p>}
                ko={<p>
                    batch마다 informed sample을 뽑고 radius graph를 다시 만든 뒤 BIT*의 vertex 큐와
                    edge 큐를 돌린다. 큐 키에서는 cost-to-go 항에{" "}
                    <InlineMath math="\varepsilon_{\text{infl}}"/>을 곱한다. edge 루프는 꺼낸
                    edge가{" "}
                    <InlineMath math="c_{\text{best}} / \varepsilon_{\text{trunc}}"/>보다 나을 수
                    없으면 일찍 끝난다. 큐에 넣는 검사와 채택 검사는{" "}
                    <em>inflation을 적용하지 않은</em> 추정을 쓴다. 그래서 inflation은 처리 순서만 바꾸고 더
                    나쁜 edge를 받아들이지 않는다.
                </p>}
            />
            <Pseudocode code={`for batch = 0 … B−1:
    ε_infl ← schedule(batch → ε_final);  ε_trunc ← schedule(batch → 1)   # 1
    prune samples with ĝ(x) + ĥ(x) ≥ c_best;  draw a new informed batch  # 2
    r ← γ · (log|V| / |V|)^(1/d);  rebuild radius graph
    Q_v ← tree vertices, keyed g_T(v) + ε_infl · ĥ(v)                    # 3
    loop:
        while best Q_v key ≤ best Q_e key: expand vertex → enqueue edges  # 4
        (v, x) ← pop Q_e                                                  # 5
        if g_T(v) + ‖v−x‖ + ĥ(x) ≥ c_best / ε_trunc: break               # 6  truncation
        if g_T(v) + ‖v−x‖ < g_T(x) and motion v→x collision-free:        # 7
            connect/rewire x under v;  g_T(x) ← g_T(v) + ‖v−x‖
            if x reaches goal and g_T(goal) < c_best: c_best ← g_T(goal)  # 8`}/>
            <T
                en={<ol>
                    <li>A linear schedule sets both factors for this batch.{" "}
                        <InlineMath math="\varepsilon_{\text{infl}}"/> decreases to its final
                        value and <InlineMath math="\varepsilon_{\text{trunc}}"/> to 1, so the
                        last batch is admissible and untruncated.</li>
                    <li>Unconnected samples whose un-inflated bound is already at least{" "}
                        <InlineMath math="c_{\text{best}}"/> are discarded, then a new batch is
                        drawn from the informed ellipse. The prune bound is not inflated, so a
                        later batch can still use samples that this one passed over.</li>
                    <li>The vertex queue starts with all tree vertices, keyed by the inflated
                        estimate. Inflation appears only in the key, not in the acceptance test
                        of step 7.</li>
                    <li>Vertices are expanded into candidate edges as long as the best queued
                        vertex could still beat the best queued edge, as in BIT*. With
                        inflation, both orders favor the goal direction.</li>
                    <li>Edges leave the queue in inflated-key order, so goal-directed edges are
                        tried first. This gives the fast first solution.</li>
                    <li>The truncation test uses the <em>admissible</em> estimate. If the
                        dequeued edge cannot bring the cost below{" "}
                        <InlineMath math="c_{\text{best}} / \varepsilon_{\text{trunc}}"/>, the
                        batch ends and the remaining collision checks are skipped.</li>
                    <li>The acceptance test is not inflated. An edge connects or rewires{" "}
                        <InlineMath math="x"/> only when it lowers the cost-to-come of{" "}
                        <InlineMath math="x"/> and passes its collision check.</li>
                    <li>Reaching the goal more cheaply lowers{" "}
                        <InlineMath math="c_{\text{best}}"/>, which tightens both the prune
                        bound and the truncation threshold.</li>
                </ol>}
                ko={<ol>
                    <li>이 batch에서 쓸 두 계수를 선형 스케줄로 정한다.{" "}
                        <InlineMath math="\varepsilon_{\text{infl}}"/>은 최종값으로,{" "}
                        <InlineMath math="\varepsilon_{\text{trunc}}"/>는 1로 줄어든다. 마지막
                        batch는 admissible하고 truncation이 없다.</li>
                    <li>inflation이 없는 하한이 이미 <InlineMath math="c_{\text{best}}"/> 이상인
                        미연결 sample을 버리고, informed 타원에서 새 batch를 뽑는다. pruning
                        기준은 inflation을 적용하지 않으므로, 이번에 지나친 sample도 다음 batch에서 쓸 수
                        있다.</li>
                    <li>vertex 큐에는 모든 트리 vertex가 inflated 추정을 key로 들어간다. inflation은
                        키에만 적용되고 7번 채택 검사에는 들어가지 않는다.</li>
                    <li>BIT*처럼 번갈아 처리한다. 큐의 최선 vertex가 최선 edge보다 나을 수 있는
                        동안 vertex를 후보 edge로 확장한다. inflation 때문에 두 큐 모두 goal
                        방향을 우선한다.</li>
                    <li>edge는 inflated key 순서로 나오므로 goal로 향하는 edge를 먼저 시도한다.
                        첫 해를 빨리 찾는 이유다.</li>
                    <li>truncation 검사는 <em>admissible</em> 추정으로 한다. 꺼낸 edge가 비용을{" "}
                        <InlineMath math="c_{\text{best}} / \varepsilon_{\text{trunc}}"/> 아래로
                        낮출 수 없으면 batch를 끝내고, 남은 collision checking은 하지 않는다.</li>
                    <li>채택 검사는 inflation을 적용하지 않는다. <InlineMath math="x"/>의 cost-to-come을
                        실제로 낮추고 collision checking을 통과한 edge만 연결이나 rewire에 쓴다.</li>
                    <li>goal에 더 싸게 닿으면 <InlineMath math="c_{\text{best}}"/>가 낮아지고,
                        pruning 기준과 truncation threshold도 함께 낮아진다.</li>
                </ol>}
            />
            <T
                en={<p>
                    The two differences from BIT* are the queue key and the stop test. The
                    queue key inflates the cost-to-go term,
                </p>}
                ko={<p>
                    BIT*와 다른 점은 큐 key와 정지 검사 두 가지다. 큐 key는 cost-to-go 항을
                    inflate한다.
                </p>}
            />
            <BlockMath math="\operatorname{key}(v, x) = g_T(v) + \|v - x\| + \varepsilon_{\text{infl}}\,\hat h(x),"/>
            <Terms items={[
                ["g_T(v)", <T en={<>tree cost-to-come of the edge's start vertex <InlineMath math="v"/>: the length of its current tree path back to the start</>} ko={<>edge 시작 vertex <InlineMath math="v"/>의 트리 cost-to-come. 시작점까지 현재 트리 경로의 길이다</>}/>],
                ["\\|v - x\\|", <T en={<>the Euclidean length of the candidate edge from <InlineMath math="v"/> to its far end <InlineMath math="x"/></>} ko={<><InlineMath math="v"/>에서 끝점 <InlineMath math="x"/>까지 후보 edge의 유클리드 길이</>}/>],
                ["\\hat h(x)", <T en={<>admissible cost-to-go: the straight-line distance from <InlineMath math="x"/> to the goal, never an overestimate</>} ko={<>admissible cost-to-go. <InlineMath math="x"/>에서 goal까지 직선 거리이며 과대평가하지 않는다</>}/>],
                ["\\varepsilon_{\\text{infl}}", <T en={<><strong>the new term</strong>: an inflation factor <InlineMath math="\ge 1"/> on the cost-to-go. It is applied only in the key and decreases to its final value across batches</>} ko={<><strong>새로 추가된 항</strong>. cost-to-go에 곱하는 <InlineMath math="\ge 1"/>의 inflation factor. 키에만 적용되며 batch를 거치며 최종값으로 줄어든다</>}/>],
            ]}/>
            <T
                en={<p>and the batch stops as soon as a dequeued edge's admissible estimate
                    reaches the truncation threshold,</p>}
                ko={<p>그리고 꺼낸 edge의 admissible 추정이 truncation threshold에 이르면 batch를
                    멈춘다.</p>}
            />
            <BlockMath math="g_T(v) + \|v - x\| + \hat h(x) \;\ge\; \frac{c_{\text{best}}}{\varepsilon_{\text{trunc}}} \;\Longrightarrow\; \text{stop the batch.}"/>
            <Terms items={[
                ["g_T(v)", <T en={<>tree cost-to-come of the edge's start vertex <InlineMath math="v"/></>} ko={<>edge 시작 vertex <InlineMath math="v"/>의 트리 cost-to-come</>}/>],
                ["\\|v - x\\|", <T en={<>Euclidean length of the candidate edge to <InlineMath math="x"/></>} ko={<><InlineMath math="x"/>까지 후보 edge의 유클리드 길이</>}/>],
                ["\\hat h(x)", <T en={<>admissible cost-to-go from <InlineMath math="x"/> to the goal, <em>not inflated</em> here</>} ko={<><InlineMath math="x"/>에서 goal까지의 admissible cost-to-go. 여기서는 <em>inflation을 적용하지 않는다</em></>}/>],
                ["c_{\\text{best}}", <T en={<>cost of the current best solution, or <InlineMath math="\infty"/> before the first path</>} ko={<>현재 최선 해의 비용. 첫 경로가 나오기 전에는 <InlineMath math="\infty"/>다</>}/>],
                ["\\varepsilon_{\\text{trunc}}", <T en={<><strong>the new term</strong>: a truncation factor <InlineMath math="\ge 1"/> that decreases to 1 across batches. At 1 the threshold equals <InlineMath math="c_{\text{best}}"/> and the batch runs to BIT*'s stopping point</>} ko={<><strong>새로 추가된 항</strong>. batch를 거치며 1로 줄어드는 <InlineMath math="\ge 1"/>의 truncation factor. 1이면 threshold가 <InlineMath math="c_{\text{best}}"/>와 같아져 batch가 BIT*와 같은 지점까지 돈다</>}/>],
            ]}/>
            <Proof title={t("Why inflation never costs optimality", "inflation이 최적성을 해치지 않는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Assumptions.</strong> An edge{" "}
                            <InlineMath math="(v, x)"/> is accepted only when its un-inflated
                            cost-to-come is a strict improvement and its lazy collision check
                            passes,
                        </p>
                        <BlockMath math="g_T(v) + \|v - x\| \;<\; g_T(x),"/>
                        <Terms items={[
                            ["g_T(v)", <T en={<>tree cost-to-come of the accepted edge's start</>} ko={<>채택 edge 시작점의 트리 cost-to-come</>}/>],
                            ["\\|v - x\\|", <T en={<>Euclidean length of the accepted edge</>} ko={<>채택 edge의 유클리드 길이</>}/>],
                            ["g_T(x)", <T en={<>the far end's current cost-to-come, before this edge (<InlineMath math="\infty"/> if unconnected)</>} ko={<>이 edge를 채택하기 전 끝점의 cost-to-come. 미연결이면 <InlineMath math="\infty"/></>}/>],
                        ]}/>
                        <p>
                            and the inflation factor{" "}
                            <InlineMath math="\varepsilon_{\text{infl}}"/> appears only in the
                            queue key, never in this test. Let{" "}
                            <InlineMath math="g_T(x)"/> and <InlineMath math="g_T'(x)"/> be the
                            cost-to-come before and after acceptance.
                        </p>
                        <p>Then every acceptance strictly lowers a cost-to-come,</p>
                        <BlockMath math="g_T'(x) \;=\; g_T(v) + \|v - x\| \;<\; g_T(x),"/>
                        <Terms items={[
                            ["g_T'(x)", <T en={<><strong>the new term</strong>: <InlineMath math="x"/>'s cost-to-come immediately after this edge is accepted</>} ko={<><strong>새로 추가된 항</strong>. 이 edge가 채택된 직후 <InlineMath math="x"/>의 cost-to-come</>}/>],
                            ["g_T(x)", <T en={<>its cost-to-come just before</>} ko={<>채택 직전의 cost-to-come</>}/>],
                            ["g_T(v) + \\|v - x\\|", <T en={<>the route through the accepted parent <InlineMath math="v"/></>} ko={<>채택된 부모 <InlineMath math="v"/>를 경유하는 경로</>}/>],
                        ]}/>
                        <p>
                            so when <InlineMath math="x"/> is the goal, the best cost{" "}
                            <InlineMath math="c_{\text{best}} = g_T(\text{goal})"/> never
                            increases. Inflation changed only the <em>order</em> in which edges
                            were tried, not the test they must pass.
                        </p>
                        <p>
                            <strong>Conclusion.</strong> No accepted edge can raise a cost,
                            whatever <InlineMath math="\varepsilon_{\text{infl}}"/> was. In the
                            final batch both factors are 1, so the key equals the admissible key
                            and the truncation threshold equals{" "}
                            <InlineMath math="c_{\text{best}}"/>. The queue order and stopping
                            rule are then the same as BIT*'s. ABIT* therefore keeps BIT*'s
                            almost-sure convergence to the optimum as{" "}
                            <InlineMath math="n \to \infty"/>.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> edge <InlineMath math="(v, x)"/>는 부풀리지
                            않은 cost-to-come을 실제로 낮추고 lazy collision checking을 통과할 때만
                            채택된다.
                        </p>
                        <BlockMath math="g_T(v) + \|v - x\| \;<\; g_T(x),"/>
                        <Terms items={[
                            ["g_T(v)", <T en={<>tree cost-to-come of the accepted edge's start</>} ko={<>채택 edge 시작점의 트리 cost-to-come</>}/>],
                            ["\\|v - x\\|", <T en={<>Euclidean length of the accepted edge</>} ko={<>채택 edge의 유클리드 길이</>}/>],
                            ["g_T(x)", <T en={<>the far end's current cost-to-come, before this edge (<InlineMath math="\infty"/> if unconnected)</>} ko={<>이 edge를 채택하기 전 끝점의 cost-to-come. 미연결이면 <InlineMath math="\infty"/></>}/>],
                        ]}/>
                        <p>
                            inflation factor <InlineMath math="\varepsilon_{\text{infl}}"/>은 큐
                            키에만 나타나고 이 검사에는 없다. 채택 전후의 cost-to-come을 각각{" "}
                            <InlineMath math="g_T(x)"/>, <InlineMath math="g_T'(x)"/>라 하자.
                        </p>
                        <p>그러면 edge를 채택할 때마다 cost-to-come이 낮아진다.</p>
                        <BlockMath math="g_T'(x) \;=\; g_T(v) + \|v - x\| \;<\; g_T(x),"/>
                        <Terms items={[
                            ["g_T'(x)", <T en={<><strong>the new term</strong>: <InlineMath math="x"/>'s cost-to-come immediately after this edge is accepted</>} ko={<><strong>새로 추가된 항</strong>. 이 edge가 채택된 직후 <InlineMath math="x"/>의 cost-to-come</>}/>],
                            ["g_T(x)", <T en={<>its cost-to-come just before</>} ko={<>채택 직전의 cost-to-come</>}/>],
                            ["g_T(v) + \\|v - x\\|", <T en={<>the route through the accepted parent <InlineMath math="v"/></>} ko={<>채택된 부모 <InlineMath math="v"/>를 경유하는 경로</>}/>],
                        ]}/>
                        <p>
                            따라서 <InlineMath math="x"/>가 goal일 때 최선 비용{" "}
                            <InlineMath math="c_{\text{best}} = g_T(\text{goal})"/>은 증가하지
                            않는다. inflation은 edge를 시도하는 <em>순서</em>만 바꾸고, 통과해야
                            하는 검사는 바꾸지 않는다.
                        </p>
                        <p>
                            <strong>결론.</strong>{" "}
                            <InlineMath math="\varepsilon_{\text{infl}}"/> 값이 무엇이든 채택된
                            edge가 비용을 올리는 일은 없다. 마지막 batch에서는 두 계수가 모두
                            1이다. 이때 key는 admissible key와 같고 truncation threshold는{" "}
                            <InlineMath math="c_{\text{best}}"/>와 같으므로, 큐 순서와 정지
                            규칙이 BIT*와 같아진다. 따라서 ABIT*는{" "}
                            <InlineMath math="n \to \infty"/>에서 거의 확실히 최적으로 수렴하는
                            BIT*의 성질을 유지한다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox runs ABIT* and an un-inflated BIT* baseline with the same seed
                    and batch size. The costs end up nearly the same, but ABIT* builds fewer
                    edges. In our runs the difference was about 20% at 4 batches and 30% at 8.
                    Every edge built is one that passed a collision check. The replay below is
                    the repository demo on the benchmark maps, where inflation decreases over
                    fifteen batches to 1.
                </p>}
                ko={<p>
                    sandbox는 같은 seed와 batch 크기로 ABIT*와 inflation이 없는 BIT*를 돌린다. 두
                    비용은 거의 같지만 ABIT*가 만드는 edge가 더 적다. 실측에서는 4batch일 때 약
                    20%, 8batch일 때 약 30% 적었다. edge 하나는 collision checking을 통과한 연결 하나다.
                    아래 replay는 벤치마크 맵에서 돌린 저장소 demo다. 여기서는 inflation이 열다섯
                    batch에 걸쳐 1까지 줄어든다.
                </p>}
            />
            <AbitStarSandbox/>
            <TraceReplay algo="abit_star" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's ABIT* demo. The inflated, goal-directed search finds an early solution, and later informed batches improve it toward the optimum",
                "저장소 ABIT* demo의 trace. inflated heuristic으로 goal 쪽을 먼저 탐색해 이른 해를 찾고, 이후 informed batch가 해를 최적 쪽으로 개선한다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    Informed sampling and the radius graph are shared with the other batch
                    planners. ABIT* adds the per-batch schedule, the inflated keys, and the
                    truncation test to BIT*'s two-queue loop. The full source follows.
                </p>}
                ko={<p>
                    informed sampling과 radius graph는 다른 batch planner들과 공유한다. ABIT*는
                    BIT*의 두 큐 루프에 batch별 스케줄, inflated key, truncation 검사를 더한다. 전체
                    코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/abit_star.py",
                            code: abitStarPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/abit_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/abit_star.cpp",
                            code: abitStarCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/abit_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete ABIT* implementation, embedded from the repository sources",
                    "ABIT* 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    M. P. Strub, J. D. Gammell,{" "}
                    <a href="https://doi.org/10.1109/ICRA40945.2020.9196580" target="_blank"
                       rel="noopener noreferrer">
                        <em>Advanced BIT* (ABIT*): Sampling-Based Planning with Advanced
                            Graph-Search Techniques</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation (ICRA), 2020.
                </li>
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
                    M. Likhachev, G. Gordon, S. Thrun,{" "}
                    <a href="https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html"
                       target="_blank" rel="noopener noreferrer">
                        <em>ARA*: Anytime A* with Provable Bounds on Sub-Optimality</em>
                    </a>,
                    Advances in Neural Information Processing Systems (NeurIPS), 2003.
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

export default AbitStar
