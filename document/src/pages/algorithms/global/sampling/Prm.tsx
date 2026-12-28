import {T, useTr} from "../../../../libs/i18n";
import Proof from "../../../../components/Proof";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import PrmSandbox from "../../../../components/panels/global/prm/PrmSandbox";
import prmPy from "../../../../../../python/navigation/global_planning/sampling/prm.py?raw";
import roadmapPy from "../../../../../../python/navigation/global_planning/sampling/_roadmap.py?raw";
import prmCpp from "../../../../../../cpp/src/global_planning/sampling/prm.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const Prm = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The planners so far searched a structure built from the map: a lattice of
                    cells, or the corners of obstacles. PRM (Kavraki, Švestka, Latombe &amp;
                    Overmars, 1996) belongs to the sampling-based family. It{" "}
                    <em>draws random points</em> in free space, connects the pairs that can see
                    each other, and leaves the rest to graph search. It needs no grid, so it
                    also applies to high-dimensional spaces. Once built, the roadmap can answer
                    many start–goal queries. The input is a sampler and a collision checker for the free
                    space <InlineMath math="C_{\text{free}}"/>, a start and a goal, and the output is a
                    collision-free polyline or a failure report. A failure report does not prove that no
                    path exists, so this page also derives how the failure probability depends on the number
                    of samples.
                </p>}
                ko={<p>
                    지금까지의 planner는 맵에서 만든 구조물, 곧 셀 grid나 장애물 모서리 위를
                    탐색했다. PRM(Kavraki, Švestka, Latombe &amp; Overmars, 1996)은 sampling
                    기반 계열에 속한다. free 공간에서 <em>무작위 점을 뽑고</em>, 서로 보이는
                    점끼리 잇고, 나머지는 그래프 탐색에 맡긴다. grid가 필요 없어서 고차원
                    공간에도 쓸 수 있다. 한 번 만든 roadmap은 여러 시작–목표 query에 재사용할 수
                    있다. 입력은 free 공간 <InlineMath math="C_{\text{free}}"/>의 sampler와 collision checker, 그리고
                    시작과 목표다. 출력은 충돌 없는 polyline이거나 실패 보고다. 실패했다고 해서 경로가 없다는 뜻은 아니다. 그래서 이 페이지에서는 실패 확률이
                    sample 수에 따라 어떻게 달라지는지도 유도한다.
                </p>}
            />

            <h2>{t("Sample, Connect, Query", "sampling, 연결, query")}</h2>
            <T
                en={<>
                    <p>
                        PRM has three phases. <strong>Sample</strong>: draw uniform
                        random states, keep the collision-free ones as roadmap nodes.{" "}
                        <strong>Connect</strong>: for each node, try a straight collision-free
                        motion to every earlier node within a fixed{" "}
                        <InlineMath math="r"/>; feasible pairs become undirected edges weighted
                        by Euclidean length. <strong>Query</strong>: insert start and goal as
                        nodes, then run Dijkstra over the roadmap.
                    </p>
                    <p>
                        Because the samples are random, whether the roadmap connects two rooms
                        depends on whether samples happened to land on both sides of the
                        doorway:
                    </p>
                    <BlockMath math="\Pr[\text{no node in region } V] \;=\; \left(1 - \frac{\mu(V)}{\mu(C_{\text{free}})}\right)^{\!n}"/>
                    <Terms items={[
                        ["V", "the region that must be hit for connectivity, e.g. the neighborhood of a narrow doorway"],
                        ["\\mu(\\cdot)", "area (volume) of a region"],
                        ["C_{\\text{free}}", "the collision-free part of the state space, where samples are drawn uniformly"],
                        ["n", "number of samples in the roadmap"],
                    ]}/>
                    <p>
                        This probability decays exponentially in <InlineMath math="n"/>. The decay rate is
                        proportional to the volume of <InlineMath math="V"/>, so PRM struggles with narrow
                        passages. The sandbox below is built around one.
                    </p>
                </>}
                ko={<>
                    <p>
                        PRM은 세 단계로 이루어진다. <strong>Sample</strong>: 균일 무작위
                        상태를 뽑아 충돌 없는 것만 roadmap 노드로 남긴다.{" "}
                        <strong>Connect</strong>: 각 노드를 고정 반경 <InlineMath math="r"/>{" "}
                        안에 있는 앞선 노드들과 직선으로 이어 보고 충돌을 검사한다. 통과한
                        쌍은 유클리드 길이를 weight로 갖는 무향 edge가 된다.{" "}
                        <strong>Query</strong>: 시작과 목표를 노드로 넣고 roadmap 위에서
                        Dijkstra를 돌린다.
                    </p>
                    <p>
                        sample이 무작위이므로, roadmap이 두 방을 이어 주는지는 sample이 문 양쪽에
                        떨어졌는지에 달려 있다:
                    </p>
                    <BlockMath math="\Pr[\text{영역 } V \text{에 노드 없음}] \;=\; \left(1 - \frac{\mu(V)}{\mu(C_{\text{free}})}\right)^{\!n}"/>
                    <Terms items={[
                        ["V", "연결되려면 sample이 꼭 떨어져야 하는 영역. 예를 들어 좁은 문 주변"],
                        ["\\mu(\\cdot)", "영역의 넓이(부피)"],
                        ["C_{\\text{free}}", "상태 공간의 충돌 없는 부분. sample은 여기서 균일하게 뽑힌다"],
                        ["n", "roadmap의 sample 수"],
                    ]}/>
                    <p>
                        이 확률은 <InlineMath math="n"/>에 대해 지수적으로 줄어든다. 감쇠율이 <InlineMath math="V"/>의 부피에 비례하므로
                        PRM은 좁은 통로에 약하다. 아래 sandbox는 좁은 통로가 하나 있는 맵이다.
                    </p>
                </>}
            />
            <h3>{t("A roadmap worked by hand", "손으로 만드는 roadmap")}</h3>
            <T
                en={<>
                    <p>
                        Let the start be <InlineMath math="s=(0,0)"/>, the
                        goal <InlineMath math="g=(4,0)"/>, and let one square obstacle
                        occupy <InlineMath math="[1.5, 2.5] \times [-0.5, 0.5]"/>. Suppose the three free
                        samples
                        are <InlineMath math="a=(1,1)"/>, <InlineMath math="b=(3,1)"/> and <InlineMath math="c=(2,-1)"/>.
                        The candidate pairs are:
                    </p>
                </>}
                ko={<>
                    <p>
                        시작은 <InlineMath math="s=(0,0)"/>, 목표는 <InlineMath math="g=(4,0)"/>이고, 정사각형 장애물
                        하나가 <InlineMath math="[1.5, 2.5] \times [-0.5, 0.5]"/>를 차지한다. free sample 세
                        개가 <InlineMath math="a=(1,1)"/>, <InlineMath math="b=(3,1)"/>, <InlineMath math="c=(2,-1)"/>로
                        뽑혔다고 하자. 후보 쌍은 다음과 같다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("Pair", "쌍")}</th><th>{t("Length", "길이")}</th><th>{t("Straight motion", "직선 이동")}</th><th>r = 2.1</th><th>r = 2.3</th></tr>
                </thead>
                <tbody>
                <tr><td>s–a, b–g</td><td>√2 = 1.414</td><td>{t("free", "충돌 없음")}</td><td>edge</td><td>edge</td></tr>
                <tr><td>a–b</td><td>2.000</td><td>{t("free, passes at y = 1", "충돌 없음, y = 1로 지난다")}</td><td>edge</td><td>edge</td></tr>
                <tr><td>s–c, c–g</td><td>√5 = 2.236</td><td>{t("free, y = −0.75 beside the obstacle corner", "충돌 없음, 장애물 모서리 옆을 y = −0.75로 지난다")}</td><td>–</td><td>edge</td></tr>
                <tr><td>a–c, b–c</td><td>√5 = 2.236</td><td>{t("blocked", "막힘")}</td><td>–</td><td>–</td></tr>
                <tr><td>s–b, a–g, s–g</td><td>3.162, 3.162, 4</td><td>–</td><td>–</td><td>–</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    With <InlineMath math="r = 2.1"/> the only route is <InlineMath math="s, a, b, g"/> with
                    length <InlineMath math="1.414 + 2 + 1.414 = 4.828"/>.
                    With <InlineMath math="r = 2.3"/> Dijkstra also sees <InlineMath math="s, c, g"/> with
                    length <InlineMath math="2(2.236) = 4.472"/> and returns it. The true optimum touches
                    two corners of the obstacle and has
                    length <InlineMath math="2\sqrt{1.5^2 + 0.5^2} + 1 = 4.162"/>. Two facts are visible
                    here. A larger <InlineMath math="r"/> only adds edges, so on the same samples the
                    returned cost can never increase. The remaining gap of 0.310 comes from the samples, and
                    only more samples can close it.
                </p>}
                ko={<p>
                    <InlineMath math="r = 2.1"/>이면 길은 <InlineMath math="s, a, b, g"/> 하나이고
                    길이는 <InlineMath math="1.414 + 2 + 1.414 = 4.828"/>이다. <InlineMath math="r = 2.3"/>이면
                    길이가 <InlineMath math="2(2.236) = 4.472"/>인 <InlineMath math="s, c, g"/>도 생기므로 Dijkstra는
                    이 경로를 반환한다. 실제 최적 경로는 장애물의 두 모서리에 닿으며
                    길이는 <InlineMath math="2\sqrt{1.5^2 + 0.5^2} + 1 = 4.162"/>다. 여기서 두 가지를 알 수
                    있다. <InlineMath math="r"/>을 키우면 edge가 추가될 뿐이므로, 같은 sample에서 반환 비용이 늘어나는 일은 없다. 남은 차이
                    0.310은 sample 때문에 생긴 것이어서 sample을 늘려야만 줄어든다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Probabilistically complete</strong>: if a path exists, the
                        probability of finding one goes to 1 as <InlineMath math="n"/> grows, provided that some path has positive
clearance. A finite roadmap can still miss it (try resampling in the
                        sandbox).</li>
                    <li><strong>Not optimal for finite <InlineMath math="n"/></strong>: the
                        answer is the shortest path <em>in the roadmap</em>, a polyline
                        through random points. The version here connects every pair within a
                        fixed <InlineMath math="r"/>, and its cost does converge to the optimum
                        as <InlineMath math="n"/> grows (Karaman &amp; Frazzoli, 2011, who call
                        it sPRM). The original 1996 algorithm skips edges inside an
                        already-connected component and lacks this property.</li>
                    <li><strong>Multi-query</strong>: sampling and connection do not depend
                        on start or goal, so one roadmap can serve many queries. The RRT
                        family is single-query.</li>
                    <li><strong>Cost</strong>: naive connection takes{" "}
                        <InlineMath math="O(n^2)"/> distance computations plus a collision
                        test per near pair. With a fixed <InlineMath math="r"/> the number of
                        edges also grows as <InlineMath math="\Theta(n^2)"/>, which PRM* (next
                        page) reduces by shrinking the radius. The query is a plain
                        Dijkstra.</li>
                </ul>}
                ko={<ul>
                    <li><strong>probabilistically complete</strong>: clearance가 양수인 경로가 존재하면 찾을 확률이{" "}
                        <InlineMath math="n"/>이 커질수록 1로 간다. 유한한 roadmap은 여전히
                        놓칠 수 있다 (sandbox에서 sample을 다시 뽑을 수 있다).</li>
                    <li><strong>유한한 <InlineMath math="n"/>에서는 최적이 아니다</strong>:
                        답은 <em>roadmap 안에서의</em> 최단 경로, 곧 무작위 점을 지나는
                        polyline이다. 여기 구현은 고정 반경 <InlineMath math="r"/> 안의 모든
                        쌍을 잇기 때문에, <InlineMath math="n"/>이 커지면 비용이 최적으로
                        수렴한다 (Karaman &amp; Frazzoli, 2011. 이 논문은 이 변형을 sPRM이라
                        부른다). 1996년의 원래 알고리즘은 이미 연결된 성분 안의 edge를
                        생략하므로 이 성질이 없다.</li>
                    <li><strong>Multi-query</strong>: sampling과 연결은 시작·목표와
                        무관하므로 roadmap 하나를 여러 query에 쓸 수 있다. RRT 계열은
                        single-query다.</li>
                    <li><strong>비용</strong>: 단순한 연결 방식은 거리 계산이{" "}
                        <InlineMath math="O(n^2)"/>이고, 가까운 쌍마다 collision checking이 붙는다.{" "}
                        <InlineMath math="r"/>이 고정이면 edge 수도{" "}
                        <InlineMath math="\Theta(n^2)"/>으로 는다. 다음 페이지의 PRM*는 반경을
                        줄여 edge를 줄인다. query 자체는 평범한 Dijkstra다.</li>
                </ul>}
            />
            <h3>{t("A bound on the failure probability", "실패 확률의 상한")}</h3>
            <T
                en={<p>
                    <strong>Theorem.</strong> Suppose a path <InlineMath math="\sigma"/> of
                    length <InlineMath math="L"/> joins start and goal and keeps distance at
                    least <InlineMath math="\delta"/> from the obstacles. Then the roadmap built
                    from <InlineMath math="n"/> independent uniform samples
                    of <InlineMath math="C_{\text{free}}"/> fails to connect start and goal with probability
                    at most
                </p>}
                ko={<p>
                    <strong>정리.</strong> 시작과 목표를 잇는 길이 <InlineMath math="L"/>의
                    경로 <InlineMath math="\sigma"/>가 있고, 이 경로가 장애물과 <InlineMath math="\delta"/> 이상 떨어져 있다고
                    하자. 그러면 <InlineMath math="C_{\text{free}}"/>에서 균일하게 독립으로 뽑은
                    sample <InlineMath math="n"/>개로 만든 roadmap이 시작과 목표를 잇지 못할 확률은 다음 값을 넘지 않는다.
                </p>}
            />
            <BlockMath math={t(
                "\\Pr[\\text{failure}] \\;\\le\\; \\left(\\left\\lceil \\frac{2L}{\\rho} \\right\\rceil - 1\\right)\\left(1 - \\frac{\\zeta_d\\,(\\rho/2)^d}{\\mu(C_{\\text{free}})}\\right)^{\\!n}, \\qquad \\rho = \\min\\left\\{\\delta,\\ \\tfrac{2}{3}r\\right\\}",
                "\\Pr[\\text{실패}] \\;\\le\\; \\left(\\left\\lceil \\frac{2L}{\\rho} \\right\\rceil - 1\\right)\\left(1 - \\frac{\\zeta_d\\,(\\rho/2)^d}{\\mu(C_{\\text{free}})}\\right)^{\\!n}, \\qquad \\rho = \\min\\left\\{\\delta,\\ \\tfrac{2}{3}r\\right\\}",
            )}/>
            <Terms items={[
                ["L,\\ \\delta", t("length and clearance of some feasible path σ. The algorithm does not need to know them", "어떤 실행 가능 경로 σ의 길이와 clearance. 알고리즘은 이 값을 알 필요가 없다")],
                ["r", t("connection radius", "연결 반경")],
                ["\\rho", t("the ball scale used in the proof: limited by the clearance, and by the radius when r is small", "증명에서 쓰는 공의 크기. clearance로 제한되고, r이 작으면 r로 제한된다")],
                ["\\zeta_d", t("volume of the unit ball in d dimensions, π for d = 2", "d차원 단위 공의 부피. d = 2이면 π")],
                ["\\mu(C_{\\text{free}})", t("volume of the free space", "free 공간의 부피")],
                ["n", t("number of samples", "sample 수")],
            ]}/>
            <T
                en={<>
                    <p>
                        Kavraki, Kolountzakis and Latombe (1998) proved the planar case without a connection
                        radius, where <InlineMath math="\rho = \delta"/> and the factor in front
                        is <InlineMath math="2L/\delta"/>. The proof below follows the same covering
                        argument and adds the radius.
                    </p>
                    <p>
                        <strong>Reading the
                        bound.</strong> Take <InlineMath math="L = 12"/> m, <InlineMath math="\delta = 0.5"/> m, <InlineMath math="\mu(C_{\text{free}}) = 80"/> m²
                        and <InlineMath math="r = 2"/> m. Then <InlineMath math="\rho = 0.5"/>, there
                        are <InlineMath math="48 - 1 = 47"/> balls, and one sample hits a given ball with
                        probability <InlineMath math="\pi(0.25)^2/80 = 0.002454"/>. The bound is 1.18
                        at <InlineMath math="n = 1500"/>, which says nothing, 0.0295
                        at <InlineMath math="n = 3000"/>, and falls below 1%
                        at <InlineMath math="n = 3441"/>. With half the
                        clearance, <InlineMath math="\delta = 0.25"/>, the same 1%
                        needs <InlineMath math="n = 14923"/>. The path length enters only through the
                        logarithm of the required <InlineMath math="n"/>, while the clearance enters
                        as <InlineMath math="\delta^{-d}"/>.
                    </p>
                    <p>
                        The bound is conservative, because it asks for a sample in every ball of one
                        particular chain although many other chains would do. In the sandbox map the
                        diagonal has <InlineMath math="L = 18.4"/> and <InlineMath math="\delta = 1.41"/>,
                        and the bound reaches 1% only near <InlineMath math="n = 1900"/>. Over seeds 1 to 20
                        with <InlineMath math="r = 2.5"/> the sandbox engine actually connects 0, 6, 15, 18
                        and 20 of 20 roadmaps
                        at <InlineMath math="n = 80, 120, 160, 200"/> and <InlineMath math="300"/>. The
                        bound explains the shape of the decay and the influence of the clearance, but it is
                        not a rule for choosing <InlineMath math="n"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        Kavraki, Kolountzakis, Latombe(1998)는 연결 반경이 없는 평면의 경우를 증명했다.
                        그때는 <InlineMath math="\rho = \delta"/>이고 앞의 계수가 <InlineMath math="2L/\delta"/>다. 아래
                        증명은 같은 covering 논증을 따르면서 반경을 추가한다.
                    </p>
                    <p>
                        <strong>상한을 읽는
                        법.</strong> <InlineMath math="L = 12"/> m, <InlineMath math="\delta = 0.5"/> m, <InlineMath math="\mu(C_{\text{free}}) = 80"/> m², <InlineMath math="r = 2"/> m라고
                        하자. <InlineMath math="\rho = 0.5"/>이고 공은 <InlineMath math="48 - 1 = 47"/>개이며, sample
                        하나가 정해진 공에 떨어질 확률은 <InlineMath math="\pi(0.25)^2/80 = 0.002454"/>다.
                        상한은 <InlineMath math="n = 1500"/>에서 1.18이어서 아무 정보도 주지
                        않고, <InlineMath math="n = 3000"/>에서 0.0295이며, <InlineMath math="n = 3441"/>에서 1% 아래로
                        내려간다. clearance가 절반인 <InlineMath math="\delta = 0.25"/>이면 같은
                        1%에 <InlineMath math="n = 14923"/>이 필요하다. 필요한 <InlineMath math="n"/>에 경로 길이는 로그로만
                        들어가지만 clearance는 <InlineMath math="\delta^{-d}"/>으로 들어간다.
                    </p>
                    <p>
                        이 상한은 보수적이다. 다른 공의 열로도 연결될 수 있는데 특정한 열의 모든 공에 sample이 있기를 요구하기 때문이다. sandbox 맵에서 대각선
                        경로는 <InlineMath math="L = 18.4"/>, <InlineMath math="\delta = 1.41"/>이고
                        상한은 <InlineMath math="n = 1900"/> 근처에서야 1%가 된다. 실제로 sandbox
                        엔진을 <InlineMath math="r = 2.5"/>, seed 1–20으로
                        돌리면 <InlineMath math="n = 80, 120, 160, 200, 300"/>에서 roadmap 20개 중 0, 6, 15, 18,
                        20개가 연결된다. 이 상한은 감쇠의 형태와 clearance의 영향을 설명하지만, <InlineMath math="n"/>을 정하는 규칙은 아니다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The single-query form used in this repository (start and goal join the
                    roadmap before connection, so one pass answers one query):
                </p>}
                ko={<p>
                    이 저장소는 single-query 형태를 쓴다. 시작·목표를 연결 전에 roadmap에
                    넣으므로 한 번 실행하면 query 하나에 답한다:
                </p>}
            />
            <Pseudocode code={`nodes ← [start, goal]
repeat until n free samples collected:                       # 1
    q ← uniform random state
    if q is collision-free:  append q to nodes
for each node v (in insertion order):                        # 2
    for each earlier node u with ‖u − v‖ ≤ r:                # 3
        if straight motion u → v is collision-free:
            add undirected edge (u, v) with weight ‖u − v‖
return dijkstra(nodes, edges, start, goal)                   # 4`}/>
            <T
                en={<ol>
                    <li>Rejection sampling: draw, test, keep. A cap on attempts prevents an
                        endless loop on a nearly full map.</li>
                    <li>Connecting each node only to <em>earlier</em> ones adds every
                        undirected edge once.</li>
                    <li>Every node uses the same fixed radius <InlineMath math="r"/>. PRM*
                        replaces this constant with a radius that shrinks with{" "}
                        <InlineMath math="n"/>.</li>
                    <li>The query is ordinary graph search, so any shortest-path algorithm
                        from the Graph Search section works.</li>
                </ol>}
                ko={<ol>
                    <li>rejection sampling이다. 상태를 뽑아 검사하고, 충돌이 없으면 남긴다.
                        시도 횟수에 상한을 두어, 거의 가득 찬 맵에서 무한 루프에 빠지지 않게
                        한다.</li>
                    <li>각 노드를 <em>앞선</em> 노드와만 이으면 무향 edge가 한 번씩만
                        들어간다.</li>
                    <li>모든 노드에 같은 고정 반경 <InlineMath math="r"/>을 쓴다. PRM*는 이
                        상수를 <InlineMath math="n"/>에 따라 줄어드는 반경으로 바꾼다.</li>
                    <li>query는 평범한 그래프 탐색이다. Graph Search 섹션의 어떤 최단 경로
                        알고리즘을 써도 된다.</li>
                </ol>}
            />
            <T
                en={<p>
                    The 1996 paper separates a learning phase, which builds the roadmap once, from a query
                    phase. Its learning phase also contains an expansion step that adds nodes in regions
                    where connection is difficult, and it skips an edge when both ends already lie in the
                    same component. This repository implements neither: it adds every collision-free edge
                    within <InlineMath math="r"/> and rebuilds the roadmap for each query.
                </p>}
                ko={<p>
                    1996년 논문은 roadmap을 한 번 만드는 learning phase와 query phase를 나눈다. learning phase에는 연결이 어려운
                    영역에 노드를 더하는 expansion step도 있고, 양 끝이 이미 같은 성분에 있으면 edge를 생략한다. 이 저장소는 둘 다 구현하지
                    않는다. <InlineMath math="r"/> 안의 충돌 없는 edge를 모두 넣고, query마다 roadmap을 새로 만든다.
                </p>}
            />
            <Proof title={t("Proof of the bound (covering the path with balls)",
                "상한의 증명 (경로를 공으로 덮기)")}>
                <T
                    en={<p>
                        <strong>Step 1, the
                        balls.</strong> Let <InlineMath math="k = \lceil 2L/\rho \rceil"/> and place
                        points <InlineMath math="x_0 = q_s, x_1, \dots, x_k = q_g"/> on <InlineMath math="\sigma"/> so
                        that consecutive points are at most <InlineMath math="\rho/2"/> apart along the
                        path. Let <InlineMath math="B_j"/> be the open ball of
                        radius <InlineMath math="\rho/2"/> around <InlineMath math="x_j"/>.
                        Since <InlineMath math="\rho/2 < \delta"/>, every ball lies
                        in <InlineMath math="C_{\text{free}}"/>.
                    </p>}
                    ko={<p>
                        <strong>1단계, 공 배치.</strong> <InlineMath math="k = \lceil 2L/\rho \rceil"/>라
                        하고, <InlineMath math="\sigma"/> 위에
                        점 <InlineMath math="x_0 = q_s, x_1, \dots, x_k = q_g"/>를 이웃한 점 사이의 경로
                        길이가 <InlineMath math="\rho/2"/> 이하가 되도록
                        놓는다. <InlineMath math="B_j"/>는 <InlineMath math="x_j"/>를 중심으로 하는
                        반지름 <InlineMath math="\rho/2"/>의 열린 공이다. <InlineMath math="\rho/2 < \delta"/>이므로 모든
                        공은 <InlineMath math="C_{\text{free}}"/> 안에 있다.
                    </p>}
                />
                <T
                    en={<p>
                        <strong>Step 2, one sample per ball
                        suffices.</strong> Choose <InlineMath math="y_j \in B_j"/> for <InlineMath math="0 < j < k"/>,
                        with <InlineMath math="y_0 = q_s"/> and <InlineMath math="y_k = q_g"/>. By the
                        triangle inequality,
                    </p>}
                    ko={<p>
                        <strong>2단계, 공마다 sample 하나면 충분하다.</strong> <InlineMath math="0 < j < k"/>에
                        대해 <InlineMath math="y_j \in B_j"/>를
                        고르고 <InlineMath math="y_0 = q_s"/>, <InlineMath math="y_k = q_g"/>라 하자. 삼각부등식에서 다음이
                        성립한다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \lVert y_j - y_{j+1} \rVert &\le \lVert y_j - x_j \rVert + \lVert x_j - x_{j+1} \rVert + \lVert x_{j+1} - y_{j+1} \rVert < \tfrac{\rho}{2} + \tfrac{\rho}{2} + \tfrac{\rho}{2} = \tfrac{3}{2}\rho \le r \\ \lVert y_{j+1} - x_j \rVert &\le \lVert y_{j+1} - x_{j+1} \rVert + \lVert x_{j+1} - x_j \rVert < \rho \le \delta \end{aligned}"/>
                <Terms items={[
                    ["x_j", t("centre of ball j, a point of the path σ", "j번째 공의 중심. 경로 σ 위의 점이다")],
                    ["y_j", t("the sample chosen in ball j", "j번째 공에서 고른 sample")],
                    ["\\rho", t("min{δ, 2r/3}, twice the radius of the balls", "min{δ, 2r/3}. 공 반지름의 두 배다")],
                    ["\\delta,\\ r", t("clearance of σ and connection radius", "σ의 clearance와 연결 반경")],
                ]}/>
                <T
                    en={<p>
                        The first line shows that PRM tries the pair. The second shows that both ends lie in
                        the open ball of radius <InlineMath math="\delta"/> around <InlineMath math="x_j"/>.
                        That ball is free and convex, so the segment between them is free and the edge is
                        added. The edges join <InlineMath math="q_s"/> to <InlineMath math="q_g"/>.
                    </p>}
                    ko={<p>
                        첫 줄은 PRM이 이 쌍을 시도한다는 뜻이다. 둘째 줄은 두 끝점이 모두 <InlineMath math="x_j"/>를 중심으로 하는
                        반지름 <InlineMath math="\delta"/>의 열린 공 안에 있다는 뜻이다. 이 공은 free이고 볼록하므로 두 점을 잇는 선분도
                        free이고 edge가 추가된다. 이 edge들이 <InlineMath math="q_s"/>와 <InlineMath math="q_g"/>를 잇는다.
                    </p>}
                />
                <T
                    en={<p>
                        <strong>Step 3, the probability.</strong> Failure requires at least one of
                        the <InlineMath math="k-1"/> intermediate balls to be empty. The union bound, then
                        independence and uniformity of the samples, give
                    </p>}
                    ko={<p>
                        <strong>3단계, 확률.</strong> 실패하려면 중간의 공 <InlineMath math="k-1"/>개 중 적어도 하나가 비어 있어야 한다.
                        union bound를 쓴 다음 sample이 독립이고 균일하다는 가정을 쓰면 다음을 얻는다.
                    </p>}
                />
                <BlockMath math={t(
                    "\\Pr[\\text{failure}] \\le \\sum_{j=1}^{k-1} \\Pr[B_j \\text{ empty}] = (k-1)\\left(1 - \\frac{\\zeta_d (\\rho/2)^d}{\\mu(C_{\\text{free}})}\\right)^{\\!n} \\xrightarrow[n \\to \\infty]{} 0",
                    "\\Pr[\\text{실패}] \\le \\sum_{j=1}^{k-1} \\Pr[B_j \\text{가 빔}] = (k-1)\\left(1 - \\frac{\\zeta_d (\\rho/2)^d}{\\mu(C_{\\text{free}})}\\right)^{\\!n} \\xrightarrow[n \\to \\infty]{} 0",
                )}/>
                <Terms items={[
                    ["B_j", t("ball of radius ρ/2 around the j-th point of the path", "경로 위 j번째 점을 중심으로 하는 반지름 ρ/2의 공")],
                    ["k-1", t("number of intermediate balls", "중간에 있는 공의 수")],
                    ["\\zeta_d(\\rho/2)^d", t("volume of one ball, fixed and positive", "공 하나의 부피. 고정된 양수다")],
                    ["\\mu(C_{\\text{free}})", t("volume of the free space", "free 공간의 부피")],
                    ["n", t("number of samples", "sample 수")],
                ]}/>
                <T
                    en={<p>
                        The base of the power is below 1 and does not depend on <InlineMath math="n"/>, so
                        the bound decays exponentially. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        거듭제곱의 밑은 1보다 작고 <InlineMath math="n"/>과 무관하므로 상한은 지수적으로
                        줄어든다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>

            <h2>{t("Choosing r and n", "r과 n의 선택")}</h2>
            <T
                en={<>
                    <p>
                        The theorem separates two regimes.
                        While <InlineMath math="r < \tfrac{3}{2}\delta"/>, the radius
                        limits <InlineMath math="\rho"/>, and a larger <InlineMath math="r"/> lowers the
                        number of samples needed. Once <InlineMath math="r \ge \tfrac{3}{2}\delta"/> the
                        clearance is the limit, and a larger <InlineMath math="r"/> buys only straighter
                        paths at the price of more edges. The number of near pairs is
                        about <InlineMath math="\tfrac{1}{2} n^2 \zeta_d r^d / \mu(C_{\text{free}})"/>. With
                        the repository
                        defaults <InlineMath math="n = 1500"/> and <InlineMath math="r = 2"/> m on 100 m² of
                        free space this is about 141,000 pairs, each with a collision check.
                    </p>
                    <p>
                        A narrow passage makes <InlineMath math="\delta"/> small, and no choice
                        of <InlineMath math="r"/> repairs that, because the balls inside the passage keep
                        their small volume. A door of half the width needs
                        about <InlineMath math="2^d"/> times as many uniform samples. The remedies change
                        the sampling distribution, for example by drawing more samples near obstacles. They
                        are not part of this implementation.
                    </p>
                </>}
                ko={<>
                    <p>
                        정리에 따르면 두 경우가 나뉜다. <InlineMath math="r < \tfrac{3}{2}\delta"/>인 동안에는
                        반경이 <InlineMath math="\rho"/>를 제한하므로 <InlineMath math="r"/>을 키우면 필요한 sample이
                        줄어든다. <InlineMath math="r \ge \tfrac{3}{2}\delta"/>가 되면 clearance가 한계가
                        되고, <InlineMath math="r"/>을 더 키우면 경로가 곧아지는 대신 edge가 늘어난다. 가까운 쌍의 수는
                        대략 <InlineMath math="\tfrac{1}{2} n^2 \zeta_d r^d / \mu(C_{\text{free}})"/>이다. 저장소
                        기본값 <InlineMath math="n = 1500"/>, <InlineMath math="r = 2"/> m를 free 넓이 100 m²에 쓰면
                        약 141,000쌍이고, 쌍마다 collision checking이 붙는다.
                    </p>
                    <p>
                        좁은 통로에서는 <InlineMath math="\delta"/>가 작다. 통로 안의 공은 여전히 부피가
                        작으므로 <InlineMath math="r"/>을 어떻게 골라도 해결되지 않는다. 문의 폭이 절반이면 균일 sample이
                        약 <InlineMath math="2^d"/>배 필요하다. 해결책은 장애물 근처에서 더 많이 뽑는 것처럼 sampling 분포를 바꾸는 것이다. 이
                        구현에는 들어 있지 않다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox puts a narrow doorway between start and goal. At 60 samples
                    the rooms almost never connect, and at 300 they almost always do. In
                    between, the resample button shows that the outcome depends on the draw.
                    The replay below is the repository demo on the benchmark maps. It shows the
                    three phases in order: dots, edges, then Dijkstra over the roadmap.
                </p>}
                ko={<p>
                    sandbox는 시작과 목표 사이에 좁은 문이 있는 맵이다. sample이 60개면 두 방이
                    거의 이어지지 않고, 300개면 거의 항상 이어진다. 그 사이에서는 뽑힌 sample에
                    따라 결과가 갈린다. 다시 뽑기 버튼으로 확인할 수 있다. 아래 replay는 벤치마크
                    맵에서 돌린 저장소 demo다. 점, edge, roadmap 위의 Dijkstra 순서로 세 단계가
                    나타난다.
                </p>}
            />
            <PrmSandbox/>
            <TraceReplay algo="prm" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's PRM demo. Samples are drawn, the roadmap is connected, then Dijkstra answers the query over it",
                "저장소 PRM demo의 trace. sample을 뽑고, roadmap을 연결하고, 그 위에서 Dijkstra가 query에 답한다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The roadmap container, connection step, and Dijkstra query are shared with
                    PRM*. PRM itself is the sampling loop plus a connection pass with a fixed
                    radius. The full source follows.
                </p>}
                ko={<p>
                    roadmap 컨테이너, 연결 단계, Dijkstra query는 PRM*와 공유하는 모듈에 있다.
                    PRM 자체는 sampling 루프와 고정 반경 연결로 이루어진다. 전체 코드는 아래에
                    있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/global_planning/sampling/prm.py",
                                code: prmPy,
                                href: `${REPO}/python/navigation/global_planning/sampling/prm.py`,
                            },
                            {
                                name: "python/navigation/global_planning/sampling/_roadmap.py",
                                code: roadmapPy,
                                href: `${REPO}/python/navigation/global_planning/sampling/_roadmap.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/prm.cpp",
                            code: prmCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/prm.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete PRM implementation, embedded from the repository sources",
                    "PRM 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    L. E. Kavraki, P. Švestka, J.-C. Latombe, M. H. Overmars,{" "}
                    <a href="https://doi.org/10.1109/70.508439" target="_blank"
                       rel="noopener noreferrer">
                        <em>Probabilistic Roadmaps for Path Planning in High-Dimensional
                            Configuration Spaces</em>
                    </a>,
                    IEEE Transactions on Robotics and Automation, 1996.
                </li>
                <li>
                    L. E. Kavraki, M. N. Kolountzakis, J.-C. Latombe,{" "}
                    <a href="https://doi.org/10.1109/70.660866" target="_blank" rel="noopener noreferrer">
                        <em>Analysis of Probabilistic Roadmaps for Path Planning</em>
                    </a>,
                    IEEE Transactions on Robotics and Automation 14(1):166–171, 1998.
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

export default Prm
