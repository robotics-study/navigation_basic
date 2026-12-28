import {T, useTr} from "../../../../libs/i18n";
import Proof from "../../../../components/Proof";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import FmtStarSandbox from "../../../../components/panels/global/fmt_star/FmtStarSandbox";
import fmtStarPy from "../../../../../../python/navigation/global_planning/sampling/fmt_star.py?raw";
import fmtStarCpp from "../../../../../../cpp/src/global_planning/sampling/fmt_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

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
                    One pass is enough, with a fraction of the collision checks. The price is that the tree is not always the
best one on the given samples. This page states when it is, works through a case where it is not, and
compares the numbers of checks.
                </p>}
                ko={<p>
                    RRT*는 더 싼 부모를 고르고 이웃을 rewire하는 일을 되풀이해 최적성을 얻는다.
                    이때 후보 edge를 모두 collision checking한다. FMT*(Janson, Schmerling, Clark &amp;
                    Pavone, 2015)는 rewire 없이도 최적으로 수렴한다. sample 한 batch를 고정해 두고,
                    시작점에서 cost-to-come이 작은 순서로 트리 하나를 바깥으로 넓혀 간다. 노드가
                    트리에 들어올 때는 neighborhood에서 가장 싼 연결 하나만 collision checking한다. 한 번만 훑으면
                    되고, collision checking 횟수도 훨씬 적다. 그 대신 주어진 sample에서 항상 가장 좋은 트리가 나오지는 않는다. 이 페이지에서는 언제 가장 좋은 트리가 되는지 증명하고,
그렇지 않은 경우를 직접 계산하고, 검사 횟수를 비교한다.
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
                        <InlineMath math="\Theta(n \log n)"/> to <InlineMath math="O(n)"/> (Janson et al.,
                        2015).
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
                        <InlineMath math="\Theta(n \log n)"/>에서 <InlineMath math="O(n)"/>으로 줄어든다(Janson et al., 2015).
                    </p>
                </>}
            />
            <T
                en={<p>The value given to a node that joins while <InlineMath math="z"/> is processed is</p>}
                ko={<p><InlineMath math="z"/>를 처리하는 동안 트리에 들어오는 노드의 비용은 다음과 같다.</p>}
            />
            <BlockMath math="c(x) = \min_{\substack{y \in V_{\text{open}} \\ \lVert y - x \rVert \le r_n}} \bigl( c(y) + \lVert y - x \rVert \bigr), \qquad r_n = \gamma\left(\frac{\log n}{n}\right)^{1/d}"/>
            <Terms items={[
                ["c(x)", t("cost-to-come of the unvisited sample x, before the collision check", "아직 방문하지 않은 sample x의 cost-to-come. collision checking 전의 값이다")],
                ["V_{\\text{open}}", <T en={<><strong>new term</strong>: the frontier, nodes in the tree that have not been expanded yet</>} ko={<><strong>새로 추가된 항</strong>: frontier. 트리에 있지만 아직 확장하지 않은 노드의 집합</>}/>],
                ["r_n,\\ \\gamma", t("connection radius and its constant, as in PRM*", "PRM*와 같은 연결 반경과 그 상수")],
                ["n,\\ d", t("number of samples and dimension", "sample 수와 차원")],
            ]}/>
            <T
                en={<p>
                    This is the Bellman equation of the shortest-path problem, with two changes: the minimum
                    runs over the open nodes only, and obstacles are left out until the minimizer is known.
                    The first change is harmless, as the theorem below shows. The second one is not always
                    harmless.
                </p>}
                ko={<p>
                    최단 경로 문제의 Bellman 방정식에서 두 가지를 바꾼 것이다. 최솟값을 open 노드에서만 찾고, 최소가 되는 노드를 정한 뒤에야 장애물을 본다. 첫째
                    변경은 아래 정리에서 보이듯 결과에 영향을 주지 않는다. 둘째 변경은 영향을 줄 때가 있다.
                </p>}
            />
            <h3>{t("A case where the lazy check errs", "Lazy 검사가 최적을 놓치는 예")}</h3>
            <T
                en={<p>
                    Let the start be <InlineMath math="s = (0,0)"/>, the
                    samples <InlineMath math="u_1 = (1,1)"/>, <InlineMath math="u_2 = (2,0)"/>, <InlineMath math="w = (2,-1.1)"/>,
                    the goal <InlineMath math="x = (3,0)"/> and the radius 2.3. One obstacle
                    occupies <InlineMath math="[2.4, 2.6] \times [-0.2, 0.1]"/>,
                    between <InlineMath math="u_2"/> and <InlineMath math="x"/>.
                    Processing <InlineMath math="z = s"/> connects the three samples with costs 1.414, 2 and
                    2.283. The goal is too far from <InlineMath math="s"/>. The next steps are:
                </p>}
                ko={<p>
                    시작은 <InlineMath math="s = (0,0)"/>,
                    sample은 <InlineMath math="u_1 = (1,1)"/>, <InlineMath math="u_2 = (2,0)"/>, <InlineMath math="w = (2,-1.1)"/>,
                    목표는 <InlineMath math="x = (3,0)"/>, 반경은 2.3이라 하자. 장애물
                    하나가 <InlineMath math="u_2"/>와 <InlineMath math="x"/> 사이의 <InlineMath math="[2.4, 2.6] \times [-0.2, 0.1]"/>을
                    차지한다. <InlineMath math="z = s"/>를 처리하면 세 sample이 비용 1.414, 2, 2.283으로 연결된다.
                    목표는 <InlineMath math="s"/>에서 너무 멀다. 다음 단계는 이렇다.
                </p>}
            />
            <table>
                <thead>
                <tr><th>z</th><th>{t("c(y) + ‖y − x‖ over open y", "open y에 대한 c(y) + ‖y − x‖")}</th><th>{t("Edge tested", "검사한 edge")}</th><th>{t("Result", "결과")}</th></tr>
                </thead>
                <tbody>
                <tr><td>u₁ (1.414)</td><td>u₁: 3.650, u₂: 3.000, w: 3.769</td><td>u₂–x</td><td>{t("blocked, x stays unvisited, u₁ is closed", "막힘. x는 미방문으로 남고 u₁이 닫힌다")}</td></tr>
                <tr><td>u₂ (2.000)</td><td>u₂: 3.000, w: 3.769</td><td>u₂–x</td><td>{t("blocked again, u₂ is closed", "다시 막힘. u₂가 닫힌다")}</td></tr>
                <tr><td>w (2.283)</td><td>w: 3.769</td><td>w–x</td><td>{t("free, c(x) = 3.769", "충돌 없음. c(x) = 3.769")}</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    The edge <InlineMath math="u_1"/>–<InlineMath math="x"/> is free and would give 3.650,
                    which is what PRM* returns on the same samples. FMT* never tests it,
                    because <InlineMath math="u_1"/> was closed while the
                    shorter-looking <InlineMath math="u_2"/> hid it. The paper shows that such an error
                    needs four conditions at once. While the best parent <InlineMath math="u_1"/> is the
                    lowest-cost open node, there must be an open <InlineMath math="u_2"/> that (a) lies
                    within <InlineMath math="r_n"/> of <InlineMath math="x"/>, (b) has a higher cost
                    than <InlineMath math="u_1"/>, (c) would give <InlineMath math="x"/> a lower cost if
                    obstacles were ignored, and (d) is blocked from <InlineMath math="x"/>. If (b)
                    fails, <InlineMath math="u_2"/> is closed first and <InlineMath math="x"/> connects
                    to <InlineMath math="u_1"/> later. All four together require <InlineMath math="x"/> to
                    be within <InlineMath math="r_n"/> of an obstacle, and the share of such samples
                    vanishes as <InlineMath math="n"/> grows.
                </p>}
                ko={<p>
                    edge <InlineMath math="u_1"/>–<InlineMath math="x"/>에는 충돌이 없고 비용은 3.650이다. 같은 sample에서
                    PRM*는 이 값을 반환한다. FMT*는 이 edge를 검사하지 않는다. 더 짧아 보이는 <InlineMath math="u_2"/>에 가려진
                    채 <InlineMath math="u_1"/>이 닫혔기 때문이다. 논문은 이런 오류가 네 조건이 동시에 성립할 때만 생긴다는 것을 보인다. 가장 좋은
                    부모 <InlineMath math="u_1"/>이 비용이 가장 낮은 open 노드일 때, 다음을 만족하는 open
                    노드 <InlineMath math="u_2"/>가 있어야 한다.
                    (a) <InlineMath math="x"/>에서 <InlineMath math="r_n"/> 이내에 있다.
                    (b) <InlineMath math="u_1"/>보다 비용이 크다. (c) 장애물을 무시하면 <InlineMath math="x"/>의 비용을 더 낮춘다.
                    (d) <InlineMath math="x"/>로 가는 길이 막혀 있다. (b)가 성립하지 않으면 <InlineMath math="u_2"/>가 먼저
                    닫히고 <InlineMath math="x"/>는 나중에 <InlineMath math="u_1"/>과 연결된다. 네 조건이 모두
                    성립하려면 <InlineMath math="x"/>가 장애물에서 <InlineMath math="r_n"/> 이내에 있어야 하고, 그런 sample의
                    비율은 <InlineMath math="n"/>이 커지면 0으로 간다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Asymptotically optimal</strong>: the radius has the same form{" "}
                        <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/> as in PRM*. With{" "}
                        <InlineMath math="\gamma"/> above the threshold, the returned cost
                        converges to the optimum <em>in probability</em> as{" "}
                        <InlineMath math="n \to \infty"/>. This is a weaker notion than the
                        almost-sure convergence shown for PRM*, and it needs a smaller
                        constant, <InlineMath math="\gamma > 2(1/d)^{1/d}(\mu(C_{\text{free}})/\zeta_d)^{1/d}"/>,
                        where <InlineMath math="\mu(C_{\text{free}})"/> and <InlineMath math="\zeta_d"/> are
                        the volumes of the free space and the unit ball. On 100 m² in the plane this is
                        7.98, or on average <InlineMath math="2 \ln n"/> neighbors, against 13.82
                        and <InlineMath math="6 \ln n"/> for PRM*. The PRM* page derives both constants. The
                        default here is 30.</li>
                    <li><strong>Probabilistically complete</strong>: the probability of finding
                        an existing solution goes to 1 as <InlineMath math="n"/> grows. A given
                        batch can still miss it.</li>
                    <li><strong>Single-query</strong>, unlike PRM*: the tree is rooted at the
                        start and answers one start–goal pair. A new query re-runs the
                        algorithm.</li>
                    <li><strong>Far fewer collision checks</strong>: <InlineMath math="O(n)"/> in expectation instead
of <InlineMath math="\Theta(n \log n)"/>. The table below gives measured counts. This is the practical
advantage over PRM* and RRT* when collision checking dominates the running time.</li>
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
                        <em>확률 수렴</em>한다. PRM*에서 증명된 확률 1 수렴보다는
                        약한 개념이고, 필요한
                        상수도 <InlineMath math="\gamma > 2(1/d)^{1/d}(\mu(C_{\text{free}})/\zeta_d)^{1/d}"/>로
                        더 작다. <InlineMath math="\mu(C_{\text{free}})"/>와 <InlineMath math="\zeta_d"/>는 free
                        공간과 단위 공의 부피다. 평면의 100 m²에서는 7.98이고 평균 이웃은 <InlineMath math="2 \ln n"/>개다. PRM*는
                        13.82와 <InlineMath math="6 \ln n"/>개다. 두 상수의 유도는 PRM* 페이지에 있다. 이 저장소의 기본값은
                        30이다.</li>
                    <li><strong>probabilistically complete</strong>: 해가 존재하면 찾을 확률이{" "}
                        <InlineMath math="n"/>이 커질수록 1로 간다. 특정 batch에서는 놓칠 수
                        있다.</li>
                    <li>PRM*와 달리 <strong>single-query</strong>다. 트리가 시작점에서 뻗어
                        나오므로 시작–목표 쌍 하나에만 답한다. query가 바뀌면 다시 실행해야
                        한다.</li>
                    <li><strong>collision checking이 훨씬 적다</strong>: 기댓값이 <InlineMath math="\Theta(n \log n)"/>이
아니라 <InlineMath math="O(n)"/>이다. 측정한 횟수는 아래 표에 있다. collision checking이 실행 시간의 대부분을 차지할 때 PRM*와 RRT*보다 유리한
점이다.</li>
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
            <T
                en={<p>
                    Calls to the collision checker of the repository's Python planners on the map open01
                    (<InlineMath math="\gamma = 30"/>, mean of seeds 1 to 3):
                </p>}
                ko={<p>
                    저장소의 Python planner가 open01 맵에서 collision checker를 호출한
                    횟수다(<InlineMath math="\gamma = 30"/>, seed 1–3의 평균).
                </p>}
            />
            <table>
                <thead>
                <tr><th>n</th><th>FMT*</th><th>PRM*</th><th>{t("FMT* checks per sample", "FMT*의 sample당 검사")}</th><th>{t("PRM* checks per sample", "PRM*의 sample당 검사")}</th></tr>
                </thead>
                <tbody>
                <tr><td>375</td><td>3,228</td><td>23,793</td><td>8.6</td><td>63</td></tr>
                <tr><td>750</td><td>4,281</td><td>58,874</td><td>5.7</td><td>79</td></tr>
                <tr><td>1500</td><td>7,084</td><td>147,104</td><td>4.7</td><td>98</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    The number per sample falls for FMT* and grows for PRM*, as the
                    orders <InlineMath math="O(n)"/> and <InlineMath math="\Theta(n\log n)"/> predict. It is
                    above one because a sample near an obstacle is tried again at
                    every <InlineMath math="z"/> that reaches it. The paper stores the result of every check
                    so that no pair is tested twice. The code here does not store it, so repeated tests such
                    as <InlineMath math="u_2"/>–<InlineMath math="x"/> in the example are counted twice.
                </p>}
                ko={<p>
                    sample당 횟수는 FMT*에서는 줄고 PRM*에서는 늘어난다.
                    차수 <InlineMath math="O(n)"/>과 <InlineMath math="\Theta(n\log n)"/>에서 예상되는 대로다. FMT*의 값이
                    1보다 큰 이유는 장애물 근처의 sample이 자신에게 닿는 <InlineMath math="z"/>마다 다시 시도되기 때문이다. 논문은 검사 결과를 저장해
                    같은 쌍을 두 번 검사하지 않는다. 이 저장소의 코드는 저장하지 않으므로,
                    예의 <InlineMath math="u_2"/>–<InlineMath math="x"/>처럼 반복된 검사가 두 번으로 세어진다.
                </p>}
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
            <T
                en={<p>
                    In the paper, samples connected while <InlineMath math="z"/> is processed enter Open
                    only after all neighbors of <InlineMath math="z"/> have been considered. The code here
                    adds them at once, so a sample can choose a parent that was connected in the same step.
                    Every edge is still collision-checked and every cost is still the length of a tree path.
                    The theorem below covers both versions.
                </p>}
                ko={<p>
                    논문에서는 <InlineMath math="z"/>를 처리하는 동안 연결된 sample을 <InlineMath math="z"/>의 이웃을 모두 본 다음에
                    Open에 넣는다. 이 저장소의 코드는 바로 넣으므로, 같은 단계에서 방금 연결된 sample을 부모로 고를 수 있다. 그래도 모든 edge는
                    collision checking을 거치고 비용은 트리 경로의 길이와 같다. 아래 정리는 두 경우에 모두 성립한다.
                </p>}
            />
            <Proof title={t("Without obstacles FMT* finds shortest paths, so no rewiring is needed", "장애물이 없으면 FMT*는 최단 경로를 찾으므로 rewire가 필요 없다")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Let <InlineMath math="d(x)"/> be the length of a
                            shortest path from the start to <InlineMath math="x"/> in the graph that joins
                            all samples at distance at most <InlineMath math="r_n"/>. If there are no
                            obstacles, every sample that joins the tree
                            gets <InlineMath math="c(x) = d(x)"/>.
                        </p>
                        <p>
                            <strong>Induction.</strong> Assume the claim for all samples connected
                            before <InlineMath math="x"/>, and let <InlineMath math="x"/> be connected
                            while <InlineMath math="z"/> is processed. Since <InlineMath math="c(x)"/> is
                            the length of a path in the graph, <InlineMath math="c(x) \ge d(x)"/>. Take a
                            shortest path <InlineMath math="P"/> to <InlineMath math="x"/> and
                            let <InlineMath math="w"/> be its first node that is not closed.
                        </p>
                        <ol>
                            <li><InlineMath math="w"/> is open. If it is not the start itself, its
                            predecessor on <InlineMath math="P"/> is closed. When that predecessor was
                            expanded, <InlineMath math="w"/> was within <InlineMath math="r_n"/> of it and,
                            without obstacles, was connected if it had not been before.</li>
                            <li><InlineMath math="w \ne x"/>, because <InlineMath math="x"/> is still
                            unvisited. By induction <InlineMath math="c(w) = d(w)"/>.</li>
                            <li>If <InlineMath math="\lVert w - x \rVert \le r_n"/>,
                            then <InlineMath math="w"/> is a candidate parent and</li>
                        </ol>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 거리가 <InlineMath math="r_n"/> 이하인 sample을 모두 이은 그래프에서
                            시작점부터 <InlineMath math="x"/>까지의 최단 경로 길이를 <InlineMath math="d(x)"/>라 하자. 장애물이
                            없으면 트리에 들어오는 모든 sample은 <InlineMath math="c(x) = d(x)"/>를 갖는다.
                        </p>
                        <p>
                            <strong>귀납.</strong> <InlineMath math="x"/>보다 먼저 연결된 모든 sample에 대해 주장이
                            성립하고, <InlineMath math="x"/>는 <InlineMath math="z"/>를 처리하는 동안 연결된다고
                            하자. <InlineMath math="c(x)"/>는 그래프 안 어떤 경로의
                            길이이므로 <InlineMath math="c(x) \ge d(x)"/>다. <InlineMath math="x"/>까지의 최단
                            경로 <InlineMath math="P"/>를 잡고, 그 위에서 닫히지 않은 첫 노드를 <InlineMath math="w"/>라 하자.
                        </p>
                        <ol>
                            <li><InlineMath math="w"/>는 open이다. <InlineMath math="w"/>가 시작점이
                            아니라면 <InlineMath math="P"/>에서 바로 앞의 노드는 닫혀 있다. 그 노드를 확장할
                            때 <InlineMath math="w"/>는 <InlineMath math="r_n"/> 안에 있었고, 장애물이 없으므로 그 전에 연결되지
                            않았다면 그때 연결되었다.</li>
                            <li><InlineMath math="x"/>는 아직 미방문이므로 <InlineMath math="w \ne x"/>다. 귀납 가정에
                            따라 <InlineMath math="c(w) = d(w)"/>다.</li>
                            <li><InlineMath math="\lVert w - x \rVert \le r_n"/>이면 <InlineMath math="w"/>는
                            부모 후보이고 다음이 성립한다.</li>
                        </ol>
                    </>}
                />
                <BlockMath math="c(x) \le c(w) + \lVert w - x \rVert \le d(w) + \mathrm{len}_P(w, x) = d(x)"/>
                <Terms items={[
                    ["w", t("first node of the shortest path P that is not closed", "최단 경로 P에서 닫히지 않은 첫 노드")],
                    ["\\mathrm{len}_P(w, x)", t("length of the part of P between w and x, at least the straight distance", "P에서 w와 x 사이 구간의 길이. 직선거리보다 짧지 않다")],
                    ["d(\\cdot),\\ c(\\cdot)", t("shortest-path length in the graph, and cost in the FMT* tree", "그래프의 최단 경로 길이와 FMT* 트리의 비용")],
                ]}/>
                <T
                    en={<>
                        <ol start={4}>
                            <li>The case <InlineMath math="\lVert w - x \rVert > r_n"/> cannot occur.
                            Since <InlineMath math="z"/> has the lowest cost among the open nodes and is
                            within <InlineMath math="r_n"/> of <InlineMath math="x"/>,</li>
                        </ol>
                    </>}
                    ko={<>
                        <ol start={4}>
                            <li><InlineMath math="\lVert w - x \rVert > r_n"/>인 경우는 생기지
                            않는다. <InlineMath math="z"/>는 open 노드 중 비용이 가장
                            낮고 <InlineMath math="x"/>에서 <InlineMath math="r_n"/> 이내에 있으므로</li>
                        </ol>
                    </>}
                />
                <BlockMath math="d(x) \ge d(w) + \lVert w - x \rVert > c(z) + r_n \ge c(z) + \lVert z - x \rVert \ge d(x)"/>
                <Terms items={[
                    ["z", t("node being processed, with c(z) ≤ c(w) = d(w)", "처리 중인 노드. c(z) ≤ c(w) = d(w)")],
                    ["r_n", t("connection radius", "연결 반경")],
                    ["w,\\ d(\\cdot)", t("as above", "위와 같다")],
                ]}/>
                <T
                    en={<p>
                        is a contradiction. Hence <InlineMath math="c(x) = d(x)"/>, and since costs are
                        already shortest when they are assigned, there is nothing left to
                        rewire. <InlineMath math="\blacksquare"/> Obstacles break point 1: an expanded
                        predecessor does not guarantee that <InlineMath math="w"/> was connected. In the
                        example, <InlineMath math="P = (s, u_1, x)"/>, and <InlineMath math="u_1"/> was
                        closed while <InlineMath math="x"/> stayed unvisited.
                    </p>}
                    ko={<p>
                        이는 모순이다. 따라서 <InlineMath math="c(x) = d(x)"/>이고, 비용이 정해지는 순간 이미 최단이므로 rewire할 것이
                        없다. <InlineMath math="\blacksquare"/> 장애물이 있으면 1이 깨진다. 앞 노드를 확장했다고
                        해서 <InlineMath math="w"/>가 연결되었다는 보장이 없다. 위
                        예에서 <InlineMath math="P = (s, u_1, x)"/>인데, <InlineMath math="x"/>가 미방문으로 남은
                        채 <InlineMath math="u_1"/>이 닫혔다.
                    </p>}
                />
            </Proof>

            <h2>{t("Batch Size and Radius", "Batch 크기와 반경")}</h2>
            <T
                en={<p>
                    FMT* is not anytime. It returns nothing until the goal is popped, and if the result is
                    too expensive the whole run has to be repeated with a larger <InlineMath math="n"/>. The
                    radius then has to be recomputed, so the old tree cannot be extended. BIT*, on a
                    later page, addresses this. The constant <InlineMath math="\gamma"/> balances two
                    effects. A larger radius gives each sample more possible parents and longer edges, and
                    longer edges are blocked more often, so more samples fall under condition (d) above and
                    more checks are repeated. A radius below the threshold leaves samples without open
                    neighbors, and the frontier runs empty before the goal is reached. The latter is a
                    failure of the batch and not a proof that no path exists.
                </p>}
                ko={<p>
                    FMT*는 anytime 알고리즘이 아니다. goal을 꺼내기 전에는 아무것도 반환하지 않고, 결과의 비용이 너무 크면 더
                    큰 <InlineMath math="n"/>으로 처음부터 다시 실행해야 한다. 이때 반경도 다시 계산하므로 이전 트리를 이어서 쓸 수 없다. 뒤에 나오는
                    BIT*가 이 문제를 다룬다. 상수 <InlineMath math="\gamma"/>는 두 효과 사이의 절충이다. 반경이 크면 부모 후보가 많아지고 edge가
                    길어진다. 긴 edge는 더 자주 막히므로 위의 조건 (d)에 해당하는 sample과 반복되는 검사가 늘어난다. 반경이 threshold보다 작으면 open
                    이웃이 없는 sample이 생기고, goal에 닿기 전에 frontier가 빈다. 이것은 그 batch가 실패했다는 뜻이지 경로가 없다는 증명이 아니다.
                </p>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox runs FMT* and PRM* on the <em>same samples</em> through an
                    S-shaped corridor. On most seeds both reach the same cost. Over seeds 1 to 20 at 150, 300 and 600 samples,
FMT* was more expensive in 15 of the 60 runs, by at most 0.81 on a cost of about 31. The edge counts always
differ.
                    FMT* builds one edge per node (a tree), while PRM* connects every feasible
                    neighbor pair, 10 times as many edges at 150 samples and 16 times as many at 600. The replay below is the repository demo on the benchmark
                    maps.
                </p>}
                ko={<p>
                    sandbox는 S자 통로에서 <em>같은 sample</em>로 FMT*와 PRM*를 돌린다. 대부분의 seed에서 비용이 같다. sample 150, 300, 600개를 seed 1–20으로 돌린 60번 중
15번은 FMT*의 비용이 더 컸고, 약 31인 비용에서 차이는 최대 0.81이었다. edge 수는 항상 다르다. FMT*는 노드마다 edge 하나를 만들어 트리를 이룬다.
                    PRM*는 실행 가능한 이웃 쌍을 모두 이으므로 edge가 sample 150개에서 10배, 600개에서 16배 많다. 아래 replay는 벤치마크 맵에서 돌린 저장소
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
