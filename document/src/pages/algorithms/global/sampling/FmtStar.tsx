import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import FmtStarSandbox from "../../../../components/panels/global/fmt_star/FmtStarSandbox";
import fmtStarPy from "../../../../../../python/navigation/global_planning/sampling/fmt_star.py?raw";
import fmtStarCpp from "../../../../../../cpp/src/global_planning/sampling/fmt_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const FmtStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    RRT* reaches optimality by repeatedly choosing cheaper parents and rewiring
                    neighbors, and it collision-checks every candidate edge. FMT* (Janson,
                    Schmerling, Clark &amp; Pavone, 2015) also converges to the optimum but
                    needs no rewiring. It fixes one batch of samples and grows a single tree
                    outward from the start in order of cost-to-come. When a node joins the
                    tree, only one edge is collision-checked, the locally cheapest connection.
                    One pass is enough, with a fraction of the collision checks.
                </p>}
                ko={<p>
                    RRT*는 더 싼 부모를 고르고 이웃을 rewire하는 일을 되풀이해 최적성을 얻는다.
                    이때 후보 edge를 모두 collision checking한다. FMT*(Janson, Schmerling, Clark &amp;
                    Pavone, 2015)는 rewire 없이도 최적으로 수렴한다. sample 한 batch를 고정해 두고,
                    시작점에서 cost-to-come이 작은 순서로 트리 하나를 바깥으로 넓혀 간다. 노드가
                    트리에 들어올 때는 neighborhood에서 가장 싼 연결 하나만 collision checking한다. 한 번만 훑으면
                    되고, collision checking 횟수도 훨씬 적다.
                </p>}
            />

            <h2>{t("Lazy Dynamic Programming Recursion", "lazy dynamic programming recursion")}</h2>
            <T
                en={<>
                    <p>
                        FMT* takes two things from PRM*: a single batch of samples and the
                        shrinking connection radius. Instead of building the full graph and then
                        searching it, FMT* expands the tree in order of cost-to-come, as Dijkstra does. The
                        frontier consists of <em>open</em> nodes. The lowest-cost open node{" "}
                        <InlineMath math="z"/> is processed first, and each of its unconnected
                        neighbors joins the tree through that neighbor's own cheapest open
                        connection. Because nodes are processed in order of cost, a node's
                        cost-to-come is never revised after it joins. The name{" "} <em>fast marching</em> refers
                        to this expansion in order of cost.
                    </p>
                    <p>
                        The speed comes from <strong>lazy</strong> collision checking. When a
                        neighbor <InlineMath math="x"/> is about to join, FMT* finds its
                        cheapest open connection while <em>ignoring obstacles</em>, then
                        collision-checks only that edge. RRT* and PRM* test every neighbor edge
                        instead. The cheapest edge is usually free, and when it is not,{" "}
                        <InlineMath math="x"/> waits for a later <InlineMath math="z"/>. This
                        reduces the number of collision checks from{" "}
                        <InlineMath math="\Theta(n \log n)"/> to roughly one per node.
                    </p>
                </>}
                ko={<>
                    <p>
                        FMT*는 PRM*에서 sample 한 batch와 줄어드는 연결 반경을 가져온다. 다만
                        그래프를 다 만든 뒤 탐색하는 대신, Dijkstra처럼 cost-to-come 순서로 트리를 바로 확장한다. frontier는 <em>open</em> 노드들로
                        이루어진다. 그중
                        비용이 가장 낮은 노드 <InlineMath math="z"/>를 먼저 처리한다.{" "}
                        <InlineMath math="z"/>의 이웃 가운데 아직 연결되지 않은 노드는 각자
                        가장 싼 open 노드를 통해 트리에 들어온다. 비용 순서대로 처리하므로 한
                        번 들어온 노드의 cost-to-come은 다시 바뀌지 않는다.{" "}
                        <em>fast marching</em>이라는 이름은 이렇게 비용 순서로 확장하는 방식을 가리킨다.
                    </p>
                    <p>
                        빠른 이유는 <strong>lazy</strong> collision checking에 있다. 이웃{" "}
                        <InlineMath math="x"/>가 들어올 때, FMT*는 우선{" "}
                        <em>장애물을 무시하고</em> 가장 싼 open 연결을 찾는다. 그리고 그 edge
                        하나만 collision checking한다. RRT*와 PRM*는 이웃 edge를 모두 검사한다. 가장 싼
                        edge는 대개 충돌이 없다. 충돌하면 <InlineMath math="x"/>는 다음{" "}
                        <InlineMath math="z"/>를 기다린다. 그 결과 collision checking 횟수가{" "}
                        <InlineMath math="\Theta(n \log n)"/>에서 노드당 약 한 번으로 줄어든다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Asymptotically optimal</strong>: the radius has the same form{" "}
                        <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/> as in PRM*. With{" "}
                        <InlineMath math="\gamma"/> above the threshold, the returned cost
                        converges to the optimum <em>in probability</em> as{" "}
                        <InlineMath math="n \to \infty"/>. This is a weaker notion than the
                        almost-sure convergence shown for PRM*.</li>
                    <li><strong>Probabilistically complete</strong>: the probability of finding
                        an existing solution goes to 1 as <InlineMath math="n"/> grows. A given
                        batch can still miss it.</li>
                    <li><strong>Single-query</strong>, unlike PRM*: the tree is rooted at the
                        start and answers one start–goal pair. A new query re-runs the
                        algorithm.</li>
                    <li><strong>Far fewer collision checks</strong>: roughly one per connected
                        node instead of one per neighbor edge. This is the practical advantage
                        over PRM* and RRT*. The sandbox shows it through the edge counts.</li>
                    <li><strong>Suboptimal connections from lazy checking</strong>: only the cheapest edge is tested,
                        so when it collides a node may end up on a costlier route. The gap
                        vanishes as <InlineMath math="n \to \infty"/>, but at finite{" "}
                        <InlineMath math="n"/> the result is not guaranteed to match the
                        optimum on the sample graph.</li>
                    <li><strong>Cost</strong>: the search itself is Dijkstra-like,{" "}
                        <InlineMath math="O(n \log n)"/> over the{" "}
                        <InlineMath math="\Theta(n \log n)"/> radius-graph edges. This
                        repository builds the radius graph with{" "}
                        <InlineMath math="O(n^2)"/> distance checks.</li>
                </ul>}
                ko={<ul>
                    <li><strong>asymptotically optimal</strong>: 반경은 PRM*와 같은 꼴인{" "}
                        <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/>이다.{" "}
                        <InlineMath math="\gamma"/>가 threshold를 넘으면{" "}
                        <InlineMath math="n \to \infty"/>에서 반환 비용이 최적으로{" "}
                        <em>확률 수렴</em>한다. PRM*에서 증명된 거의 확실한 수렴보다는
                        약한 개념이다.</li>
                    <li><strong>probabilistically complete</strong>: 해가 존재하면 찾을 확률이{" "}
                        <InlineMath math="n"/>이 커질수록 1로 간다. 특정 batch에서는 놓칠 수
                        있다.</li>
                    <li>PRM*와 달리 <strong>single-query</strong>다. 트리가 시작점에서 뻗어
                        나오므로 시작–목표 쌍 하나에만 답한다. query가 바뀌면 다시 실행해야
                        한다.</li>
                    <li><strong>collision checking이 훨씬 적다</strong>: 이웃 edge마다가 아니라 연결된
                        노드마다 약 한 번이다. PRM*와 RRT*에 비해 실용적인 장점이고, sandbox에서
                        edge 수로 확인할 수 있다.</li>
                    <li><strong>lazy collision checking 때문에 최적이 아닐 수 있다</strong>: 가장 싼 edge만 검사하므로, 그 edge가
                        막히면 노드가 더 비싼 경로로 연결될 수 있다. 이 격차는{" "}
                        <InlineMath math="n \to \infty"/>에서 사라진다. 유한한{" "}
                        <InlineMath math="n"/>에서는 sample 그래프 위의 최적과 일치한다는 보장이
                        없다.</li>
                    <li><strong>비용</strong>: 탐색 자체는 Dijkstra와 비슷하다. edge가{" "}
                        <InlineMath math="\Theta(n \log n)"/>개인 radius graph 위에서{" "}
                        <InlineMath math="O(n \log n)"/>이 든다. 이 저장소는 radius graph를
                        만드는 데 거리 계산을 <InlineMath math="O(n^2)"/>번 한다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state is four arrays over the sample set (cost-to-come, parent, an{" "}
                    <em>open</em> flag, and a visited flag) plus a min-heap of open nodes keyed
                    on cost. Each outer step grows the tree from the cheapest open node{" "}
                    <InlineMath math="z"/> into its unvisited neighbors, then closes{" "}
                    <InlineMath math="z"/> and moves on to the next.
                </p>}
                ko={<p>
                    상태는 sample 집합 위의 배열 네 개(cost-to-come, parent, <em>open</em> 플래그,
                    visited 플래그)와, 비용을 key로 하는 open 노드 min-heap이다. 바깥 루프의
                    스텝마다 가장 싼 open 노드 <InlineMath math="z"/>에서 미방문 이웃으로 트리를
                    키운다. 그다음 <InlineMath math="z"/>를 닫고 다음 노드로 넘어간다.
                </p>}
            />
            <Pseudocode code={`V ← [start, goal] + n free samples
r ← γ · (log |V| / |V|)^(1/d)                     # 1  batch radius (same as PRM*)
cost[start] ← 0;  Open ← {start};  z ← start
loop:
    for each unvisited x with ‖x − z‖ ≤ r:        # 2
        y* ← argmin over open y (‖y−x‖ ≤ r) of cost[y] + ‖y − x‖   # 3
        if y* exists and motion y* → x is collision-free:          # 4
            cost[x] ← cost[y*] + ‖y* − x‖;  parent[x] ← y*;  add x to Open
    remove z from Open                            # 5
    if Open is empty: return failure              # 6
    z ← lowest-cost node in Open
    if z = goal: return path(goal)                # 7`}/>
            <T
                en={<ol>
                    <li>The connection radius is computed once, from the final sample count
                        including start and goal, with the PRM* formula. This works because all
                        samples are drawn in one batch.</li>
                    <li>Only neighbors that are still <em>unvisited</em> are considered. Each
                        sample therefore enters the tree at most once and is never
                        rewired.</li>
                    <li>The dynamic-programming step: among the neighbors of{" "}
                        <InlineMath math="x"/> in <em>Open</em>, pick the one that gives the
                        lowest cost-to-come. With no obstacles this is the optimal cost of{" "}
                        <InlineMath math="x"/> on the sample graph.</li>
                    <li>The lazy collision check. Only the locally cheapest edge is tested. If
                        it collides, <InlineMath math="x"/> stays unvisited and may connect
                        from a later, higher-cost <InlineMath math="z"/>. This is the suboptimal connection
                        described above.</li>
                    <li>Close <InlineMath math="z"/>, then pop the least-cost open node, as in
                        Dijkstra. Popped costs never decrease and settled costs are never
                        lowered, so one pass suffices.</li>
                    <li>An empty frontier means no path was found on this sample set. Raise{" "}
                        <InlineMath math="n"/> and re-run.</li>
                    <li>The goal is detected when it is <em>popped</em> from Open, not when it
                        is first connected. Dijkstra and A* use the same test. The cost is
                        final at that point.</li>
                </ol>}
                ko={<ol>
                    <li>연결 반경은 시작·목표를 포함한 최종 sample 수로 한 번만 계산한다. 공식은
                        PRM*와 같다. sample을 한 batch로 모두 뽑아 두기 때문에 가능하다.</li>
                    <li>아직 <em>미방문</em>인 이웃만 본다. 그래서 각 sample은 트리에 많아야 한
                        번 들어오고, 이후 rewire되지 않는다.</li>
                    <li>dynamic programming 단계다. <InlineMath math="x"/>의 이웃 중 <em>Open</em>에 있는
                        노드 가운데 cost-to-come을 가장 낮게 만드는 것을 고른다. 장애물이
                        없다면 이 값이 sample 그래프에서 <InlineMath math="x"/>의 최적
                        비용이다.</li>
                    <li>lazy collision checking이다. neighborhood에서 가장 싼 edge 하나만 검사한다. 막히면{" "}
                        <InlineMath math="x"/>는 미방문으로 남고, 나중에 비용이 더 큰{" "}
                        <InlineMath math="z"/>에서 연결될 수 있다. 위에서 말한 최적이 아닌 연결이 여기서 생긴다.</li>
                    <li><InlineMath math="z"/>를 닫고, Dijkstra처럼 비용이 가장 작은 open
                        노드를 꺼낸다. 꺼내는 비용은 줄어들지 않고 확정된 비용이 낮아지는 일도
                        없으므로 한 번만 훑으면 된다.</li>
                    <li>frontier가 비면 이 sample 집합에서는 경로를 찾지 못한 것이다.{" "}
                        <InlineMath math="n"/>을 키워 다시 실행한다.</li>
                    <li>목표는 처음 연결될 때가 아니라 Open에서 <em>꺼낼</em> 때 판정한다.
                        Dijkstra·A*와 같은 방식이고, 이 시점에는 비용이 확정되어 있다.</li>
                </ol>}
            />
            <Proof title={t("Why the march needs no rewiring", "rewire가 필요 없는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Assumptions.</strong> Edge weights are Euclidean, so{" "}
                            <InlineMath math="\|y - x\| \ge 0"/>. FMT* pops open nodes in
                            nondecreasing cost and never re-opens a closed node. Let{" "}
                            <InlineMath math="z"/> be the node just popped, with cost-to-come{" "}
                            <InlineMath math="g(z)"/>.
                        </p>
                        <p>
                            Any node <InlineMath math="x"/> still open satisfies
                        </p>
                        <BlockMath math="g(x) \;\ge\; g(z),"/>
                        <Terms items={[
                            ["g(z)", <>cost-to-come of the popped node <InlineMath math="z"/>: the length of its tree path back to the start</>],
                            ["g(x)", <>cost-to-come of any other open node <InlineMath math="x"/></>],
                        ]}/>
                        <p>
                            because the heap returns the minimum. Any future edge into{" "}
                            <InlineMath math="z"/> would route through some open node{" "}
                            <InlineMath math="y"/> with <InlineMath math="g(y) \ge g(z)"/>, so
                            its candidate cost is
                        </p>
                        <BlockMath math="g(y) + \|y - z\| \;\ge\; g(z) + 0 \;=\; g(z)."/>
                        <Terms items={[
                            ["g(y)", <>cost-to-come of a possible later parent <InlineMath math="y"/>, itself still open</>],
                            ["\\|y - z\\|", <>the Euclidean length of the new edge, which is nonnegative</>],
                            ["g(z)", "cost-to-come of the popped node, fixed at this moment"],
                        ]}/>
                        <p>
                            <strong>Conclusion.</strong> No later connection can lower{" "}
                            <InlineMath math="g(z)"/>, so it is final at pop time, and a
                            rewiring pass over the remaining open nodes would not improve it.
                            This is Dijkstra's argument. It says nothing about edges that the
                            lazy check skipped earlier, so the suboptimal connections described above can
                            still occur. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> edge 가중치는 유클리드 거리라{" "}
                            <InlineMath math="\|y - x\| \ge 0"/>이다. FMT*는 open 노드를 비용
                            비감소 순으로 꺼내고, 닫힌 노드를 다시 열지 않는다. 방금 꺼낸
                            노드를 <InlineMath math="z"/>, 그 cost-to-come을{" "}
                            <InlineMath math="g(z)"/>라 하자.
                        </p>
                        <p>
                            아직 open인 임의의 노드 <InlineMath math="x"/>는
                        </p>
                        <BlockMath math="g(x) \;\ge\; g(z),"/>
                        <Terms items={[
                            ["g(z)", <>꺼낸 노드 <InlineMath math="z"/>의 cost-to-come. 시작점까지 트리 경로의 길이다</>],
                            ["g(x)", <>다른 임의의 open 노드 <InlineMath math="x"/>의 cost-to-come</>],
                        ]}/>
                        <p>
                            을 만족한다. heap이 최솟값을 돌려주기 때문이다. 앞으로{" "}
                            <InlineMath math="z"/>로 들어올 edge는{" "}
                            <InlineMath math="g(y) \ge g(z)"/>인 어떤 open 노드{" "}
                            <InlineMath math="y"/>를 거친다. 그 후보 비용은
                        </p>
                        <BlockMath math="g(y) + \|y - z\| \;\ge\; g(z) + 0 \;=\; g(z)."/>
                        <Terms items={[
                            ["g(y)", <>나중에 부모가 될 수 있는 <InlineMath math="y"/>의 cost-to-come. <InlineMath math="y"/>도 아직 open이다</>],
                            ["\\|y - z\\|", <>새 edge의 유클리드 길이. 음수가 아니다</>],
                            ["g(z)", "꺼낸 노드의 cost-to-come. 이 순간 고정된다"],
                        ]}/>
                        <p>
                            <strong>결론.</strong> 이후의 어떤 연결도{" "}
                            <InlineMath math="g(z)"/>를 낮출 수 없으므로 pop 시점에 비용이
                            확정된다. 남은 open 노드로 rewire를 해도 나아지지 않는다.
                            Dijkstra의 논증과 같다. 다만 lazy 검사가 앞서 건너뛴 edge에 대해서는
                            말해 주는 것이 없으므로, 위에서 말한 최적이 아닌 연결은 여전히 생길 수 있다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox runs FMT* and PRM* on the <em>same samples</em> through an
                    S-shaped corridor. Both reach the same cost, but the edge counts differ.
                    FMT* builds one edge per node (a tree), while PRM* connects every feasible
                    neighbor pair, roughly ten times as many edges or more. The gap widens with
                    more samples. The replay below is the repository demo on the benchmark
                    maps.
                </p>}
                ko={<p>
                    sandbox는 S자 통로에서 <em>같은 sample</em>로 FMT*와 PRM*를 돌린다. 비용은
                    같지만 edge 수가 다르다. FMT*는 노드마다 edge 하나를 만들어 트리를 이룬다.
                    PRM*는 실행 가능한 이웃 쌍을 모두 이어 edge가 열 배 안팎 또는 그 이상 많다.
                    sample 수를 올리면 격차가 벌어진다. 아래 replay는 벤치마크 맵에서 돌린 저장소
                    demo다.
                </p>}
            />
            <FmtStarSandbox/>
            <TraceReplay algo="fmt_star" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's FMT* demo. After the samples are drawn, one pass in cost order connects each node through a single lazily checked edge",
                "저장소 FMT* demo의 trace. sample을 뽑은 뒤 cost 순서로 한 번 훑으며, 각 노드를 lazy 검사한 edge 하나로 연결한다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The radius graph and the shrinking-radius formula are shared with the other
                    batch planners. The FMT* file contains the main loop with its lazy collision
                    check. The full source follows.
                </p>}
                ko={<p>
                    radius graph와 줄어드는 반경 공식은 다른 batch planner들과 공유한다. FMT*
                    파일에는 lazy collision checking이 들어 있는 본 루프가 있다. 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/fmt_star.py",
                            code: fmtStarPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/fmt_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/fmt_star.cpp",
                            code: fmtStarCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/fmt_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete FMT* implementation, embedded from the repository sources",
                    "FMT* 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    L. Janson, E. Schmerling, A. Clark, M. Pavone,{" "}
                    <a href="https://doi.org/10.1177/0278364915577958" target="_blank"
                       rel="noopener noreferrer">
                        <em>Fast Marching Tree: A Fast Marching Sampling-Based Method for
                            Optimal Motion Planning in Many Dimensions</em>
                    </a>,
                    The International Journal of Robotics Research, 2015.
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

export default FmtStar
